#!/usr/bin/env python3
"""Small-envelope NERO/Quest bring-up. Preview is the default.

Normal stopping retains position control. Never automatically disable/reset:
the manufacturer's documentation says those operations can cause a raised arm
to fall. This software is not a safety-rated emergency stop.
"""
import argparse
from collections import OrderedDict
import fcntl
from contextlib import contextmanager
from datetime import datetime, timezone
from dataclasses import dataclass, asdict
import json
import math
import os
import re
from itertools import product
from pathlib import Path
import signal
import struct
import sys
import threading
import time

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT/"scripts"))
from nero_feedback import FeedbackGate, FollowClutch, REQUIRED_IDS, SOFT_LIMITS, HARD_LIMIT_S, JOINT_IDS, STATUS_ID
from nero_faults import DriverFaultMonitor, DriveFault, motion_inhibit_reason
from nero_gripper import (GripperSettings, GripperPlanner, ToggleGripperPlanner, GripperFaultMonitor,
                          GRIPPER_ID, StaleGripperFeedback, TOGGLE_GRIPPER_SPEED_MM_S,
                          DEVICE_ENDPOINT_MARGIN_M, DEVICE_100MM_OPEN_MARGIN_M,
                          checked_gripper_width, trigger_value)
# Keep the pose helpers available to existing scripts that import this module.
from quest_stance import fixed_target, head_relative_grip, map_translation, operator_basis

# User-editable control limits. Restart the controller after changing these.
MAX_TCP_WORKSPACE_MM = 300             # maximum accepted --workspace-mm
EXTENDED_JOINT_OFFSET_RAD = math.radians(30)  # joint displacement for >5mm profile
JOINT_SPEED_LIMIT_RAD_S = .01745       # approximately 1 degree/s
JOINT_ACCEL_LIMIT_RAD_S2 = .0873       # approximately 5 degrees/s^2
TCP_SPEED_LIMIT_M_S = .003             # 3mm/s
CONTROLLER_SPEED_PERCENT = 3           # SDK/controller speed percentage
HAND_TRANSLATION_GAIN = .15            # hand10cm -> nominal TCP1.5cm
INPUT_RECEIVE_TIMEOUT = .30
CONTROL_PERIOD_S = .02
CONTROL_MIN_WAIT_S = .002
RIGHT_SUBMIT_PHASE_MS = 10.
PREVIEW_FEEDBACK_LEAD_RESERVE_DEG = .01
JOINT_MARGIN_RAD = .003
TCP_OFFSET_M = (.1755,0.,-.0235)
TCP_LEVER_M = math.hypot(*TCP_OFFSET_M)
DEVICE_FOLLOW_LIMIT_RESERVE_DEG = 5.
DEVICE_FOLLOW_LIMIT_ROTATION_SCALE = .25
DEVICE_FOLLOW_LIMIT_CENTERING_GAIN = 12.


def next_control_tick(scheduled, actual, now):
    """Keep the monotonic phase through small wakes and rebase after an overrun."""
    nominal = (actual if scheduled is None else scheduled) + CONTROL_PERIOD_S
    earliest = max(actual + CONTROL_PERIOD_S - CONTROL_MIN_WAIT_S, now + CONTROL_MIN_WAIT_S)
    if nominal < earliest:
        return max(actual + CONTROL_PERIOD_S, now + CONTROL_MIN_WAIT_S), True
    return nominal, False


@dataclass(frozen=True)
class ControlSettings:
    """Per-session limits; human-friendly CLI units, independent executors."""
    workspace_mm: int = 5
    joint_range_deg: float | None = None
    tcp_speed_mm_s: float = TCP_SPEED_LIMIT_M_S * 1000
    tcp_accel_mm_s2: float | None = None
    orientation_range_deg: float = 5.
    joint_speed_deg_s: float = math.degrees(JOINT_SPEED_LIMIT_RAD_S)
    joint_accel_deg_s2: float = math.degrees(JOINT_ACCEL_LIMIT_RAD_S2)
    controller_speed_percent: int = CONTROLLER_SPEED_PERCENT
    translation_gain: float = HAND_TRANSLATION_GAIN
    input_timeout_ms: float = INPUT_RECEIVE_TIMEOUT * 1000
    headset_mode: str = 'worn'

    def __post_init__(self):
        if not isinstance(self.workspace_mm, int) or not 5 <= self.workspace_mm <= MAX_TCP_WORKSPACE_MM:
            raise ValueError(f'workspace-mm must be 5..{MAX_TCP_WORKSPACE_MM}')
        for name, value, minimum, maximum in [
            ('tcp-speed-mm-s', self.tcp_speed_mm_s, .1, 100.),
            ('joint-speed-deg-s', self.joint_speed_deg_s, .01, 30.),
            ('joint-accel-deg-s2', self.joint_accel_deg_s2, .1, 150.),
            ('translation-gain', self.translation_gain, .01, 1.),
            ('input-timeout-ms', self.input_timeout_ms, 50., 300.),
        ]:
            if not math.isfinite(value) or not minimum <= value <= maximum:
                raise ValueError(f'{name} must be finite and in {minimum:g}..{maximum:g}')
        if (not isinstance(self.controller_speed_percent, int)
                or not 1 <= self.controller_speed_percent <= 100):
            raise ValueError('controller-speed-percent must be an integer in1..100')
        maximum_range = 1. if self.workspace_mm == 5 else math.degrees(EXTENDED_JOINT_OFFSET_RAD)
        if self.joint_range_deg is not None and (not math.isfinite(self.joint_range_deg)
                or not .1 <= self.joint_range_deg <= maximum_range):
            raise ValueError(f'joint-range-deg must be finite and in0.1..{maximum_range:g}')
        if self.tcp_accel_mm_s2 is not None and (not math.isfinite(self.tcp_accel_mm_s2) or not .1<=self.tcp_accel_mm_s2<=1000):
            raise ValueError('tcp-accel-mm-s2 must be finite and in0.1..1000')
        if not math.isfinite(self.orientation_range_deg) or not 0<=self.orientation_range_deg<=180:
            raise ValueError('orientation-range-deg must be0..180;0 disables the extra envelope')
        if self.headset_mode not in ('desktop', 'worn'):
            raise ValueError('headset-mode must be desktop or worn')

    @property
    def joint_range_rad(self):
        if self.joint_range_deg is not None:
            return math.radians(self.joint_range_deg)
        return EXTENDED_JOINT_OFFSET_RAD if self.workspace_mm > 5 else .01745

    @property
    def joint_speed_rad_s(self):
        return math.radians(self.joint_speed_deg_s)

    @property
    def joint_accel_rad_s2(self):
        return math.radians(self.joint_accel_deg_s2)

    @property
    def tcp_speed_m_s(self):
        return self.tcp_speed_mm_s / 1000

    @property
    def tcp_accel_m_s2(self):
        return None if self.tcp_accel_mm_s2 is None else self.tcp_accel_mm_s2 / 1000

    @property
    def orientation_range_rad(self):
        return None if self.orientation_range_deg == 0 else math.radians(self.orientation_range_deg)

    @property
    def input_timeout_s(self):
        return self.input_timeout_ms / 1000

    def as_dict(self):
        return {**asdict(self), 'effective_joint_range_deg': math.degrees(self.joint_range_rad),
                'joint_speed_rad_s': self.joint_speed_rad_s,
                'joint_accel_rad_s2': self.joint_accel_rad_s2,
                'tcp_speed_m_s': self.tcp_speed_m_s, 'tcp_accel_m_s2': self.tcp_accel_m_s2, 'orientation_range_rad': self.orientation_range_rad, 'input_timeout_s': self.input_timeout_s}

    def require_automatic_baseline(self):
        if self.tcp_accel_mm_s2 is not None:
            raise ValueError('automatic replay/return retains original acceleration profile')
        # Faster settings apply only to explicit live Quest control. Finite
        # synthetic replay/return retains its previously validated speed profile.
        for actual, baseline in [(self.tcp_speed_m_s, .003), (self.joint_speed_rad_s, .01745),
                (self.joint_accel_rad_s2, .0873), (self.translation_gain, .15)]:
            if not math.isclose(actual, baseline, rel_tol=.001, abs_tol=1e-12):
                raise ValueError('automatic replay/return requires the original low-speed defaults; omit custom speed/gain options')
        if self.controller_speed_percent != 3:
            raise ValueError('automatic replay/return requires controller-speed-percent3')


def input_is_fresh(age, app_active, timeout_s=INPUT_RECEIVE_TIMEOUT):
    return bool(app_active and math.isfinite(age) and 0 <= age < timeout_s)


class MotionRejected(RuntimeError):
    pass


class WorkspaceBoundary(MotionRejected):
    """A session boundary rejects a target, not the live input connection."""

class FollowInterruption(MotionRejected):
    """Stop at fresh measured feedback and require a new clutch."""


class PassiveInput:
    def packet(self):
        return {}, {}, 0, 0., 0

    def get_stream_status(self):
        return dict(packet_sequence=0, raw_packets=0, invalid_packets=0, stream_restarts=0, stream_error=None)

    def stop(self):
        pass


class ReplaySource:
    """Explicit bring-up input: one 10 mm hand excursion and return, no loop."""
    def __init__(self, tcp_rotation, hand='right', clock=time.monotonic):
        self.clock, self.started, self.hand = clock, clock(), hand
        # With 0.15 translation gain, request 1.5 mm along model-base +Y.
        self.direction = np.asarray(tcp_rotation).T @ np.array([0., .01, 0.])

    def get_transformations_and_buttons(self):
        t = self.clock() - self.started
        if t < 2:
            fraction = 0.
        elif t < 6:
            fraction = .5 - .5 * math.cos(math.pi * (t - 2) / 4)
        elif t < 8:
            fraction = 1.
        elif t < 12:
            fraction = .5 + .5 * math.cos(math.pi * (t - 8) / 4)
        else:
            fraction = 0.
        hand = np.eye(4)
        hand[:3, 3] = self.direction * fraction
        button = 'A' if self.hand == 'right' else 'X'
        stop = 'B' if self.hand == 'right' else 'Y'
        key = 'r' if self.hand == 'right' else 'l'
        return {key: hand}, {button: 1. <= t < 14., stop: False}

    def get_data_age(self):
        return 0.

    def get_packet_sequence(self):
        return int((self.clock() - self.started) / .02)

    def stop(self):
        pass


class ReturnSource(ReplaySource):
    """Finite synthetic gate for an explicit joint return, never a Quest sample."""
    def __init__(self, tcp_rotation, hand='right', clock=time.monotonic, hold_until=14.):
        super().__init__(tcp_rotation, hand, clock)
        self.hold_until = hold_until

    def get_transformations_and_buttons(self):
        t = self.clock() - self.started
        button = 'A' if self.hand == 'right' else 'X'
        stop = 'B' if self.hand == 'right' else 'Y'
        key = 'r' if self.hand == 'right' else 'l'
        return {key: np.eye(4)}, {button: 1. <= t < self.hold_until, stop: False}


def vector7(value):
    q = np.asarray(value, dtype=float)
    if q.shape != (7,) or not np.isfinite(q).all():
        raise MotionRejected('seven finite joint values required')
    return q


def resume_origin(record, channel, observed, max_joint_delta=.01745):
    """Keep the original motion boundary across explicit HOLD continuations."""
    if record.get('channel') != channel or not record.get('enabled_by_this_session'):
        raise MotionRejected('record does not prove ownership of this enabled arm')
    origin = vector7(record.get('envelope_origin_joints_rad', record['initial_joints_rad']))
    if not math.isfinite(max_joint_delta) or not 0 < max_joint_delta <= EXTENDED_JOINT_OFFSET_RAD:
        raise MotionRejected('invalid explicit resume joint boundary')
    if np.max(np.abs(origin - vector7(observed))) > max_joint_delta:
        raise MotionRejected('held arm is outside preceding session boundary')
    return origin.copy()


def translation_signs():
    path = ROOT/'config/quest_translation.json'
    values = json.loads(path.read_text())
    axes = ('left_right','up_down','forward_back')
    if (not isinstance(values,dict) or set(values)!=set(axes) or
            any(type(values[key]) is not int or values[key] not in (-1,1) for key in axes)):
        raise ValueError(f'{path}: each translation axis must be 1 or -1')
    return np.array([values[key] for key in axes])


class ClutchReference:
    def __init__(self, hand, tcp, basis, rotate, translation_basis=None, *, return_softening=(0.,0.),
                 directional_return=0.):
        self.start_hand = self.hand = hand.copy()
        self.start_tcp = self.tcp = tcp.copy()
        self.nominal_hand,self.nominal_tcp=self.start_hand,self.start_tcp
        self.projected=False
        self.basis = basis
        self.translation_basis = translation_basis
        self.rotate = rotate
        self.return_softening = return_softening
        if not 0.<=directional_return<=1.:
            raise ValueError('directional return must be a fraction')
        self.directional_return = directional_return

    @staticmethod
    def _return_fraction(before,now,residual,softening=0.):
        if before<1e-12 or residual<1e-12:return 0.
        inward = max(0.,before-now)
        fraction = min(1.,inward*min(1./before,.4/residual))
        if softening:
            ratio = min(1.,inward/softening)
            fraction *= ratio*ratio*(3.-2.*ratio)
        return fraction

    @staticmethod
    def _directional_fraction(step,residual,softening=0.):
        magnitude = np.linalg.norm(residual)
        if magnitude<1e-12:
            return 0.
        inward = max(0.,-float(step@residual)/magnitude)
        fraction = min(1.,.4*inward/magnitude)
        if softening:
            ratio = min(1.,inward/softening)
            fraction *= ratio*ratio*(3.-2.*ratio)
        return fraction

    def targets(self, hand):
        ideal = fixed_target(self.start_hand, hand, self.start_tcp, self.basis, 1., self.rotate, self.translation_basis)
        if self.hand is self.start_hand:
            return ideal, ideal
        local=fixed_target(self.hand, hand, self.tcp, self.basis, 1., self.rotate, self.translation_basis)
        if self.projected:
            nominal=(ideal if self.nominal_hand is self.start_hand else
                     fixed_target(self.nominal_hand,hand,self.nominal_tcp,self.basis,1.,self.rotate,self.translation_basis))
            # Restore lost displacement only while the operator travels inward.
            # Correction is at most 40% of that input travel in each modality.
            # A stationary hand therefore cannot generate a delayed catch-up.
            origin=self.nominal_hand[:3,3]
            before=np.linalg.norm(self.hand[:3,3]-origin)
            now=np.linalg.norm(hand[:3,3]-origin)
            slip=nominal.translation-local.translation
            frac=self._return_fraction(before,now,np.linalg.norm(slip),self.return_softening[0])
            if self.directional_return:
                along=self._directional_fraction(local.translation-self.tcp.translation,slip,self.return_softening[0])
                frac+=self.directional_return*(along-frac)
            local.translation=local.translation+frac*slip
            from scipy.spatial.transform import Rotation
            if self.rotate:
                origin_r=self.nominal_hand[:3,:3].T
                before=Rotation.from_matrix(origin_r@self.hand[:3,:3]).magnitude()
                now=Rotation.from_matrix(origin_r@hand[:3,:3]).magnitude()
            else:
                # Translation-only: restore the fixed wrist using inward travel,
                # independent of how the operator holds the controller.
                before,now=before/TCP_LEVER_M,now/TCP_LEVER_M
            error=Rotation.from_matrix(nominal.rotation@local.rotation.T).as_rotvec()
            frac=self._return_fraction(before,now,np.linalg.norm(error),self.return_softening[1])
            if self.directional_return and self.rotate:
                turn = Rotation.from_matrix(local.rotation@self.tcp.rotation.T).as_rotvec()
                along=self._directional_fraction(turn,error,self.return_softening[1])
                frac+=self.directional_return*(along-frac)
            if frac:local.rotation=Rotation.from_rotvec(frac*error).as_matrix()@local.rotation
        return ideal,local

    def reanchor(self, hand, accepted_tcp):
        self.hand = hand.copy()
        self.tcp = accepted_tcp.copy()
        self.nominal_hand,self.nominal_tcp=self.hand,self.tcp
        self.projected=False

    def commit(self,hand,target,accepted_tcp,limited,*,limited_modalities=None):
        if limited or self.projected:
            self.hand=hand.copy()
            self.tcp=(accepted_tcp if limited else target).copy()
            if limited and limited_modalities is not None:
                if not limited_modalities[0]:
                    self.tcp.translation = target.translation
                if not limited_modalities[1]:
                    self.tcp.rotation = target.rotation
            self.projected=True


class GripFilter:
    """Speed-adaptive low pass on same-frame head-relative position and SO(3)."""
    MIN_HZ = 6.
    MAX_HZ = 22.
    SPEED_HZ = 6.
    POSITION_BETA = 45.     # Hz per m/s
    ROTATION_BETA = 5.      # Hz per rad/s

    def __init__(self, pin, hand, stamp, max_gap=INPUT_RECEIVE_TIMEOUT):
        self.pin = pin
        self.max_gap = max_gap
        self.reset(hand,stamp)

    def reset(self, hand, stamp):
        self.raw = self.filtered = hand.copy()
        self.stamp = stamp
        self.speed = np.zeros(2)

    @staticmethod
    def weight(hz, dt):
        tau = 2*math.pi*hz*dt
        return tau/(1+tau)

    def sample(self, hand, stamp):
        dt=stamp-self.stamp
        if dt==0:return self.filtered
        if not 0 < dt <= self.max_gap:
            raise FollowInterruption('gap in hand samples; release to re-anchor')
        pin=self.pin
        step=np.linalg.norm(hand[:3,3]-self.raw[:3,3])
        turn=np.linalg.norm(pin.log3(self.raw[:3,:3].T@hand[:3,:3]))
        self.speed+=self.weight(self.SPEED_HZ,dt)*(np.array([step,turn])/dt-self.speed)
        hz=np.minimum(self.MAX_HZ,self.MIN_HZ+self.speed*[self.POSITION_BETA,self.ROTATION_BETA])
        pos,rot=self.weight(hz,dt)
        result=self.filtered.copy()
        result[:3,3]+=pos*(hand[:3,3]-result[:3,3])
        result[:3,:3]=result[:3,:3]@pin.exp3(rot*pin.log3(result[:3,:3].T@hand[:3,:3]))
        self.raw,self.filtered,self.stamp=hand.copy(),result,stamp
        return result


def load_site_rotation(channel):
    path = ROOT/'config/quest_axes.json'
    if not path.exists():
        raise ValueError('no measured base alignment: run scripts/quest_session.sh calibrate')
    import hashlib
    config = json.loads(path.read_text())
    if (config.get('method') not in ('dual_nero_three_strokes_v1','dual_nero_gravity_chest_span_v1') or config.get('input_frame')!='webxr_local_floor'
            or config.get('mount_sha256') != hashlib.sha256((ROOT/'config/dual_nero.xacro').read_bytes()).hexdigest()):
        raise ValueError('mount or calibration changed; run scripts/quest_session.sh calibrate')
    # An explicit forward stroke measures operator yaw directly. The old chest-span
    # correction in the calibration file applies only to headings inferred from a span.
    base = np.asarray(config['base_from_operator'][channel],dtype=float)
    if (base.shape != (3,3) or not np.isfinite(base).all()
            or not np.allclose(base.T @ base,np.eye(3),atol=1e-5)
            or not np.isclose(np.linalg.det(base),1.,atol=1e-5)):
        raise ValueError('invalid base alignment in '+str(path))
    return base



class VerticalCheck:
    """Bounds used only for the supervised table-up test, checked after joint planning."""
    def __init__(self,origin,up,maximum_mm):
        self.origin=np.array(origin,copy=True)
        self.up=np.array(up,copy=True)
        self.maximum_m=maximum_mm*.001

    def target(self,pose):
        height=self.up @ (pose.translation-self.origin)
        out=pose.copy()
        out.translation=self.origin+self.up*np.clip(height,0.,self.maximum_m-.001)
        return out

    def contains(self,position,measured=False):
        delta=position-self.origin
        height=float(self.up@delta)
        lateral=np.linalg.norm(delta-self.up*height)
        tol=.0015 if measured else .0005
        return -tol<=height<=self.maximum_m and lateral<=tol

    def joint_path(self,model,start,end):
        count=max(1,math.ceil(np.max(np.abs(end-start))/.003))
        return all(self.contains(model.pose(start+(end-start)*i/count).translation)
                   for i in range(1,count+1))


class HorizontalCheck(VerticalCheck):
    """Short supervised test in the plane perpendicular to the calibrated up axis."""
    def target(self,pose):
        delta = pose.translation-self.origin
        horizontal = delta-self.up*(self.up@delta)
        radius = self.maximum_m-.001
        out = pose.copy()
        out.translation = self.origin+horizontal*min(1.,radius/max(1e-12,np.linalg.norm(horizontal)))
        return out

    def contains(self,position,measured=False):
        delta = position-self.origin
        return (abs(self.up@delta) <= (.0015 if measured else .0005)
                and np.linalg.norm(delta) <= self.maximum_m)


class CommandGuard:
    """Allow only a scoped, exact target or capped ordinary-J setup/enable."""
    def __init__(self, sender, audit, max_speed=CONTROLLER_SPEED_PERCENT, gripper_settings=None, before_scope=None,
                 timing_audit=False, clock_ns=None):
        self.sender, self.audit, self.max_speed = sender, audit, max_speed
        self.gripper_settings = gripper_settings
        self.before_scope = before_scope
        self.timing_audit = timing_audit
        self.clock_ns = time.monotonic_ns if clock_ns is None else clock_ns
        self.lock = threading.RLock()
        self.operation = None
        self.expected = {}
        self.first_send_deadline_ns = None

    @contextmanager
    def scope(self, operation, target=None, width=None, *, first_send_deadline_ns=None):
        with self.lock:
            if self.before_scope:
                self.before_scope(operation)
            self.operation = operation
            self.expected = {}
            if target is not None:
                q = vector7(target)
                # Match the SDK's operation order at half-millidegree boundaries.
                values = [round(float(v) * (180.0 / math.pi) * 1e3) for v in q]
                self.expected = {aid: struct.pack('>ii', *values[i:i+2])
                                 for aid, i in [(0x155, 0), (0x156, 2), (0x157, 4)]}
                self.expected[0x170] = struct.pack('>i', values[6]) + b'\0' * 4
            if operation in ('gripper','gripper_hold'):
                if (self.gripper_settings is None or not self.gripper_settings.enabled or width is None
                        or not math.isfinite(width) or not 0<=width<=self.gripper_settings.max_width_mm/1000):
                    raise MotionRejected('gripper scope disabled or width outside configured range')
                self.expected = {0x159: struct.pack('>iHBB',round(width*1e6),
                                      round(self.gripper_settings.force_n*1000),1,0)}
            self.first_send_deadline_ns = first_send_deadline_ns
            try:
                yield
            finally:
                self.operation = None
                self.expected = {}
                self.first_send_deadline_ns = None

    def __call__(self, frame, timeout=None):
        with self.lock:
            aid, payload = frame.arbitration_id, bytes(frame.data)
            ordinary = not (frame.is_extended_id or frame.is_remote_frame or
                            frame.is_error_frame or frame.is_fd)
            mode = (len(payload) == 8 and aid == 0x151 and payload[0] == 1
                    and payload[1] in (1, 255) and 1 <= payload[2] <= self.max_speed
                    and payload[3:6] == b'\0\0\0' and payload[6] in (0, 1)
                    and payload[7] == 0)
            allowed = ordinary and (
                (self.operation in ('setup', 'enable', 'target', 'hold') and mode)
                or (self.operation == 'enable' and aid == 0x471
                    and payload == b'\x08\x02' + b'\0' * 6)
                or (self.operation in ('target', 'hold') and aid in self.expected
                    and payload == self.expected[aid])
                or (self.operation in ('gripper','gripper_hold') and aid == 0x159
                    and payload == self.expected.get(0x159)))
            if not allowed:
                self.audit('blocked_frame', id=hex(aid), data=payload.hex())
                raise MotionRejected(f'blocked CAN frame {aid:#x}: {payload.hex()}')
            record = dict(operation=self.operation, id=hex(aid), data=payload.hex())
            if self.timing_audit or self.first_send_deadline_ns is not None:
                now = self.clock_ns()
                if self.first_send_deadline_ns is not None and now > self.first_send_deadline_ns:
                    raise TargetStartExpired(self.first_send_deadline_ns, now)
                if self.timing_audit:
                    record['send_start_ns'] = now
            # After transmission starts, let the ordinary guarded SDK sequence
            # finish. Dropping a later frame would leave a partial MOVE_J.
            self.sender(frame, timeout=.05 if timeout is None else min(timeout, .05))
            self.first_send_deadline_ns = None
            if self.timing_audit:
                record['send_return_ns'] = self.clock_ns()
            self.audit('sent_frame', **record)


class TargetStartExpired(MotionRejected):
    """The first CAN frame was never presented to the sender."""

    def __init__(self, deadline_ns, checked_ns):
        super().__init__('waypoint expired before first MOVE_J frame')
        self.deadline_ns = deadline_ns
        self.checked_ns = checked_ns


def submit_move_j(arm, guard, target, deadline_ns, stages=None):
    with guard.scope('target', target, first_send_deadline_ns=deadline_ns):
        if stages is not None:
            stages['sdk_start_ns'] = guard.clock_ns()
        try:
            arm.move_j(target.tolist())
        except RuntimeError as error:
            # pyAgxArm wraps errors from comm.send. Preserve the distinction
            # between a rejected first frame and a transport exception.
            expiry = error if isinstance(error, TargetStartExpired) else error.__cause__
            if not isinstance(expiry, TargetStartExpired):
                raise
            if stages is not None:
                stages['first_frame_deadline_check_ns'] = expiry.checked_ns
            if expiry is error:
                raise
            raise expiry from None
        if stages is not None:
            stages['sdk_end_ns'] = guard.clock_ns()
    return guard.clock_ns()


class CollisionClearanceReuse:
    """Reuse per-pair separation only within a conservative joint-space bound."""

    SLACK_M = .00025

    def __init__(self, robot, *, refresh_on_miss=False):
        self.robot = robot
        self.refresh_on_miss = refresh_on_miss
        self.active = np.flatnonzero(robot.geometry_data.activeCollisionPairs)
        self.radius = np.zeros((len(self.active), robot.model.nq))
        self.enabled = np.zeros(len(self.active), dtype=bool)
        self.anchor = np.zeros_like(self.radius)
        self.budget = np.zeros(len(self.active))
        self.hits = np.zeros(len(self.active),dtype=np.int64)
        self.queries = np.zeros_like(self.hits)
        self.fallbacks = np.zeros_like(self.hits)
        revolute = ('JointModelRX','JointModelRY','JointModelRZ')
        if any(joint.shortname() not in revolute or joint.nq!=1 for joint in list(robot.model.joints)[1:]):
            return

        radii = [self.geometry_radii(shape) for shape in robot.geom.geometryObjects]
        for row,index in enumerate(self.active):
            pair = robot.geom.collisionPairs[int(index)]
            first,second = radii[pair.first],radii[pair.second]
            request = robot.geometry_data.distanceRequests[int(index)]
            collision = robot.geometry_data.collisionRequests[int(index)]
            if (first is None or second is None or float(collision.security_margin)!=0.
                    or request.rel_err!=0. or request.abs_err!=0.
                    or not 0.<=request.gjk_tolerance<=self.SLACK_M/10):
                continue
            # Shared joints rigidly move both meshes. Only the non-shared
            # joints can decrease their mutual distance.
            first_radius,first_mask = first
            second_radius,second_mask = second
            self.radius[row] = (first_radius+second_radius)*(first_mask ^ second_mask)
            self.enabled[row] = True

    def geometry_radii(self, shape):
        model = self.robot.model
        shape.geometry.computeLocalAABB()
        box = shape.geometry.aabb_local
        lower,upper = np.asarray(box.min_),np.asarray(box.max_)
        if not (np.isfinite(lower).all() and np.isfinite(upper).all() and np.all(lower<=upper)):
            return None
        radius = max(np.linalg.norm(shape.placement.act(np.asarray(corner)))
                     for corner in product(*zip(lower,upper)))
        distances = np.zeros(model.nq)
        ancestors = np.zeros(model.nq,dtype=bool)
        joint = shape.parentJoint
        while joint:
            index = model.idx_qs[joint]
            distances[index] = radius
            ancestors[index] = True
            radius += np.linalg.norm(model.jointPlacements[joint].translation)
            joint = model.parents[joint]
        return distances,ancestors

    def remember(self, row, q):
        robot = self.robot
        if not self.enabled[row]:
            return False
        self.queries[row] += 1
        try:
            distance = robot.pin.computeDistance(robot.geom,robot.geometry_data,int(self.active[row])).min_distance
        except ValueError:
            self.enabled[row] = False
            return False
        if not math.isfinite(distance) or distance<=self.SLACK_M:
            return False
        self.anchor[row] = q
        self.budget[row] = distance-self.SLACK_M
        return True

    def seed_at(self, q):
        robot = self.robot
        robot.pin.updateGeometryPlacements(robot.model,robot.data,robot.geom,robot.geometry_data,q)
        for row in range(len(self.active)):
            self.remember(row,q)

    def collides(self, q):
        robot = self.robot
        displacement = np.einsum('ij,ij->i',np.abs(self.anchor-q),self.radius)
        proven = self.enabled & (displacement<self.budget)
        self.hits += proven
        needs_check = np.flatnonzero(~proven)
        if not len(needs_check):
            return False
        robot.pin.updateGeometryPlacements(robot.model,robot.data,robot.geom,robot.geometry_data,q)
        for row in needs_check:
            index = int(self.active[row])
            if self.refresh_on_miss and self.remember(row,q):
                continue
            self.fallbacks[row] += 1
            if robot.pin.computeCollision(robot.geom,robot.geometry_data,index):
                return True
        return False

    def statistics(self):
        return [dict(pair_index=int(index),certificate_hits=int(self.hits[row]),distance_queries=int(self.queries[row]),
                     exact_collision_fallbacks=int(self.fallbacks[row]))
                for row,index in enumerate(self.active)]


class Model:
    clearance_reuse = None

    def __init__(self):
        import pinocchio as pin
        from ament_index_python.packages import get_package_share_directory
        self.pin = pin
        package = Path(get_package_share_directory('agx_arm_description'))
        urdf = package/'agx_arm_urdf/nero/urdf/nero_with_gripper_description.urdf'
        full = pin.RobotWrapper.BuildFromURDF(str(urdf), package_dirs=[str(package)])
        names = [n for n in ['gripper', 'gripper_joint1', 'gripper_joint2']
                 if full.model.getJointId(n) < full.model.njoints]
        self.robot = full.buildReducedRobot(names, np.zeros(full.model.nq))
        self.model = self.robot.model
        if self.model.nq != 7 or list(self.model.names)[1:] != [f'joint{i}' for i in range(1, 8)]:
            raise MotionRejected('unexpected model joint count/order')
        self.tool = pin.SE3(np.eye(3), np.array(TCP_OFFSET_M))
        self.model.addFrame(pin.Frame('safe_tcp', self.model.getJointId('joint7'),
                                     self.tool, pin.FrameType.OP_FRAME))
        self.data = self.model.createData()
        self.frame = self.model.getFrameId('safe_tcp')
        self.geom = self.robot.collision_model
        # These are the official example's configured collision pairs.
        for a, b in [(3, 2), (5, 0), (5, 1), (6, 0), (6, 1)]:
            self.geom.addCollisionPair(pin.CollisionPair(a, b))
        self.geometry_data = pin.GeometryData(self.geom)
        # Only the collision predicate is consumed. Stop subdividing disjoint
        # bounding volumes as soon as their clearance exceeds the security margin.
        for req in self.geometry_data.collisionRequests:
            req.break_distance = req.security_margin
        self.lower, self.upper = self.model.lowerPositionLimit, self.model.upperPositionLimit
        self.collision_cache = None

    def certify_adjacent_clearance(self):
        """Certify always-separated adjacent pairs over the URDF joint interval."""
        certified = []
        axes = {'JointModelRX':0, 'JointModelRY':1, 'JointModelRZ':2}
        for index,pair in enumerate(self.geom.collisionPairs):
            first,second = (self.geom.geometryObjects[i] for i in (pair.first,pair.second))
            if self.model.parents[second.parentJoint]==first.parentJoint:
                first,second = second,first
            child = first.parentJoint
            if child==0 or self.model.parents[child]!=second.parentJoint:
                continue
            joint = self.model.joints[child]
            axis = axes.get(joint.shortname())
            if axis is None or joint.nq!=1:
                continue
            q_index = int(self.model.idx_qs[child])
            low,high = (float(bounds[q_index]) for bounds in
                        (self.model.lowerPositionLimit,self.model.upperPositionLimit))
            request = self.geometry_data.distanceRequests[index]
            security = float(self.geometry_data.collisionRequests[index].security_margin)
            slack = .00025
            if not (math.isfinite(low) and math.isfinite(high) and 0<high-low<=2*math.pi
                    and request.rel_err==request.abs_err==0. and security==0.
                    and 0.<=request.gjk_tolerance<=slack/10):
                continue
            first.geometry.computeLocalAABB()
            box = first.geometry.aabb_local
            lower,upper = np.asarray(box.min_),np.asarray(box.max_)
            if not (np.isfinite(lower).all() and np.isfinite(upper).all() and np.all(lower<=upper)):
                continue
            perpendicular = [i for i in range(3) if i!=axis]
            radius = max(np.linalg.norm(first.placement.act(np.asarray(corner))[perpendicular])
                         for corner in product(*zip(lower,upper)))
            count = math.ceil((high-low)/.02)
            # Motion of a mesh point about this one joint is bounded by its
            # perpendicular radius times the angle. A common ancestor motion
            # does not change relative distance. Each angle has a sample at
            # most half a cell away, with another 0.25 mm held in reserve.
            half_cell_travel = radius*(high-low)/(2*count)
            neutral = self.pin.neutral(self.model)
            distances = []
            for angle in np.linspace(low,high,count+1):
                neutral[q_index] = angle
                self.pin.updateGeometryPlacements(self.model,self.data,self.geom,self.geometry_data,neutral)
                distances.append(float(self.pin.computeDistance(self.geom,self.geometry_data,index).min_distance))
            if not all(math.isfinite(value) for value in distances):
                continue
            lower_bound = min(distances)-half_cell_travel-slack
            if lower_bound<=0.:
                continue
            certified.append(dict(pair_index=index,geometry=[first.name,second.name],joint=self.model.names[child],
                                  sweep_rad=[low,high],sample_count=count+1,radius_m=float(radius),
                                  sampled_min_distance_m=min(distances),distance_lower_bound_m=float(lower_bound)))
        for certificate in certified:
            self.geometry_data.deactivateCollisionPair(certificate['pair_index'])
        return certified

    def pose(self, q):
        self.pin.framesForwardKinematics(self.model, self.data, vector7(q))
        return self.data.oMf[self.frame].copy()

    def validate(self, q, *, measured=False):
        q = vector7(q)
        margin = 0. if measured else JOINT_MARGIN_RAD
        outside = (q < self.lower + margin) | (q > self.upper - margin)
        if np.any(outside):
            j = int(np.flatnonzero(outside)[0])
            kind = 'measured hard' if measured else 'command'
            raise MotionRejected(f'{kind} joint limit: J{j+1}={q[j]:.6f} rad, '
                                 f'allowed [{self.lower[j]+margin:.6f}, {self.upper[j]-margin:.6f}]')
        # Geometry is fixed for this model. Cache only exact successful joint
        # vectors, after evaluating the current measured/command limits.
        key = q.tobytes() if self.collision_cache is not None else None
        if key is not None and key in self.collision_cache:
            self.collision_cache.move_to_end(key)
            return q
        if self.clearance_reuse is None:
            self.pin.forwardKinematics(self.model, self.data, q)
            self.pin.updateGeometryPlacements(self.model, self.data, self.geom, self.geometry_data)
            collision = self.pin.computeCollisions(self.geom, self.geometry_data, True)
        else:
            collision = self.clearance_reuse.collides(q)
        if collision:
            raise MotionRejected('configured self-collision pair')
        if key is not None:
            self.collision_cache[key] = None
            if len(self.collision_cache)>32:
                self.collision_cache.popitem(last=False)
        return q

    def solve(self, target, seed, iterations=8):
        q = vector7(seed).copy()
        for _ in range(iterations):
            current = self.pose(q)
            error = self.pin.log6(current.inverse() * target).vector
            if np.linalg.norm(error) < 1e-5:
                break
            jac = self.pin.computeFrameJacobian(self.model, self.data, q, self.frame,
                                               self.pin.ReferenceFrame.LOCAL)
            dq = jac.T @ np.linalg.solve(jac @ jac.T + 1e-4 * np.eye(6), error)
            scale = min(1., .02 / max(float(np.max(np.abs(dq))), 1e-12))
            q += dq * scale
            self.validate(q)
        return q


def validate_observed_pose(model, envelope, q, active):
    # A disabled arm may be repositioned or settle under gravity. It has no
    # commanded session reference yet; validate only its mechanical model.
    if isinstance(envelope, DeviceEnvelope):
        model.validate(q, measured=True)
    elif active:
        envelope.check(q)
    else:
        model.validate(q)


def follow_requested(mode, clutch, buttons, start, stop, ready):
    if mode == 'none':
        return bool(ready and not buttons.get(stop, False))
    return clutch.sample(bool(buttons.get(start, False)),bool(buttons.get(stop, False)),ready=ready)


def enable_current_position_hold(arm, guard, settings, check, capture, mark_enabled):
    """Enable once, then HOLD the measured post-enable pose; no trajectory."""
    check()
    if any(arm.get_joints_enable_status_list()):
        raise MotionRejected('expected disabled arm before startup enable')
    capture()  # Validate measured pose before any enable frame.
    with guard.scope('setup'):
        arm.set_speed_percent(settings.controller_speed_percent)
        arm.set_motion_mode('j')
    mark_enabled()
    with guard.scope('enable'):
        arm.enable(timeout=1.5)
    check()
    if not all(arm.get_joints_enable_status_list()):
        raise MotionRejected('all-seven-joint enable not confirmed; HOLD')
    q=capture()
    with guard.scope('setup'):
        arm.set_speed_percent(settings.controller_speed_percent)
        arm.set_motion_mode('j')
    arm.set_auto_set_motion_mode_enabled(False)
    with guard.scope('hold',q):
        arm.move_j(q.tolist())
    deadline=time.monotonic()+.8
    while True:
        check()
        status=arm.get_arm_status()
        if status is not None and int(status.msg.arm_status)==0:
            return q
        if time.monotonic()>deadline:
            raise MotionRejected('enabled arm did not reach normal status; HOLD')
        time.sleep(.02)


class Envelope:
    def __init__(self, model, origin, max_joint_delta=.01745, max_tcp_delta=.005, settings=None):
        self.settings = settings or ControlSettings()
        self.model, self.origin = model, vector7(origin).copy()
        self.last = self.origin.copy()
        self.velocity = np.zeros(7)
        self.tcp_velocity = np.zeros(3)
        self.start_pose = model.pose(self.origin)
        self.max_joint_delta, self.max_tcp_delta = max_joint_delta, max_tcp_delta

    def check(self, q):
        q = self.model.validate(q)
        if np.max(np.abs(q - self.origin)) > self.max_joint_delta:
            raise WorkspaceBoundary('session joint envelope')
        pose = self.model.pose(q)
        if np.linalg.norm(pose.translation - self.start_pose.translation) > self.max_tcp_delta:
            raise WorkspaceBoundary('session TCP envelope')
        if (self.settings.orientation_range_rad is not None and
                np.linalg.norm(self.model.pin.log3(self.start_pose.rotation.T @ pose.rotation)) > self.settings.orientation_range_rad):
            raise WorkspaceBoundary('session orientation envelope')

    def step(self, desired, observed, dt):
        desired, observed = vector7(desired), vector7(observed)
        self.model.validate(desired)
        # The ideal IK solution is not a command. Saturate it inside the
        # session envelope; every actual output still passes the hard checks.
        offset = desired - self.origin
        scale = min(1., .9 * self.max_joint_delta / max(float(np.max(np.abs(offset))), 1e-12))
        desired = self.origin + offset * scale
        def inside_command_margin(q):
            pose = self.model.pose(q)
            return (np.linalg.norm(pose.translation-self.start_pose.translation) <= .9*self.max_tcp_delta
                    and (self.settings.orientation_range_rad is None or
                         np.linalg.norm(self.model.pin.log3(self.start_pose.rotation.T@pose.rotation)) <= .9*self.settings.orientation_range_rad))
        if not inside_command_margin(desired):
            # Preserve the reachable fraction of a large goal. Repeated halving
            # unnecessarily reduced a 90mm request to about 59mm in a linear
            # model, even though a valid 90mm endpoint existed.
            lower, upper = 0., 1.
            offset = desired-self.origin
            for _ in range(14):
                fraction = (lower+upper)*.5
                if inside_command_margin(self.origin+offset*fraction):lower=fraction
                else:upper=fraction
            desired = self.origin+offset*lower
        self.check(desired)
        if np.max(np.abs(observed - self.last)) > .035:
            raise MotionRejected('joint tracking error > 2 degrees')
        dt = min(max(dt, .005), .04)
        error = desired - self.last
        # Start braking before the goal, rather than requesting full speed up
        # to its final sample and then overshooting the workspace boundary.
        accel = self.settings.joint_accel_rad_s2
        arrival_speed = np.sqrt((accel*dt)**2 + 2*accel*np.abs(error)) - accel*dt
        velocity = np.sign(error) * np.minimum(np.abs(error)/dt,
            np.minimum(self.settings.joint_speed_rad_s, arrival_speed))
        if self.settings.tcp_accel_m_s2 is not None:
            tcp_error = np.linalg.norm(self.model.pose(desired).translation - self.model.pose(self.last).translation)
            a = self.settings.tcp_accel_m_s2
            arrival = math.sqrt((a*dt)**2 + 2*a*tcp_error) - a*dt
            proposed_speed = np.linalg.norm(self.model.pose(self.last+velocity*dt).translation-self.model.pose(self.last).translation)/dt
            if proposed_speed > arrival:
                velocity *= arrival / max(proposed_speed, 1e-12)
        velocity = np.clip(velocity, self.velocity - accel * dt, self.velocity + accel * dt)
        # Satisfy the TCP cap without scaling outside the joint-acceleration
        # box. Scaling a newly clipped velocity toward zero can over-decelerate
        # an individual joint whose prior velocity was already nonzero.
        start_position = self.model.pose(self.last).translation.copy()

        def tcp_travel(v):
            return float(np.linalg.norm(self.model.pose(self.last + v * dt).translation - start_position))

        if tcp_travel(velocity) > self.settings.tcp_speed_m_s * dt:
            peak = float(np.max(np.abs(self.velocity)))
            braking_scale = max(0., 1. - self.settings.joint_accel_rad_s2 * dt / max(peak, 1e-12))
            anchor = self.velocity * braking_scale
            if tcp_travel(anchor) > self.settings.tcp_speed_m_s * dt:
                raise MotionRejected('TCP speed and joint acceleration constraints have no braking anchor')
            # Both endpoints are in the joint velocity/acceleration box.
            # Keep a verified feasible endpoint throughout the bisection.
            feasible, blocked = 0., 1.
            wanted = velocity.copy()
            for _ in range(18):
                fraction = (feasible + blocked) * .5
                trial = anchor + fraction * (wanted - anchor)
                if tcp_travel(trial) <= self.settings.tcp_speed_m_s * dt:
                    feasible = fraction
                else:
                    blocked = fraction
            velocity = anchor + feasible * (wanted - anchor)
        if self.settings.tcp_accel_m_s2 is not None:
            def cartesian_velocity(v):
                return (self.model.pose(self.last + v*dt).translation-start_position)/dt

            def feasible(v):
                cart = cartesian_velocity(v)
                return (np.linalg.norm(cart)<=self.settings.tcp_speed_m_s+1e-12 and
                        np.linalg.norm(cart-self.tcp_velocity)<=self.settings.tcp_accel_m_s2*dt+1e-12)

            if not feasible(velocity):
                # Preserve the joint acceleration box. Choose the closest
                # verified braking anchor on the prior-velocity segment.
                anchor=self.velocity.copy()
                if np.linalg.norm(cartesian_velocity(anchor))>self.settings.tcp_speed_m_s:
                    peak=float(np.max(np.abs(self.velocity)))
                    scale=max(0.,1.-self.settings.joint_accel_rad_s2*dt/max(peak,1e-12))
                    low=self.velocity*scale
                    if np.linalg.norm(cartesian_velocity(low))>self.settings.tcp_speed_m_s:
                        raise MotionRejected('TCP acceleration has no speed-feasible braking anchor')
                    lower,upper=0.,1.
                    for _ in range(18):
                        fraction=(lower+upper)*.5
                        trial=low+fraction*(self.velocity-low)
                        if np.linalg.norm(cartesian_velocity(trial))<=self.settings.tcp_speed_m_s:lower=fraction
                        else:upper=fraction
                    anchor=low+lower*(self.velocity-low)
                if not feasible(anchor):
                    raise MotionRejected('TCP acceleration and joint limits have no verified braking anchor')
                lower,upper=0.,1.;wanted=velocity.copy()
                for _ in range(18):
                    fraction=(lower+upper)*.5;trial=anchor+fraction*(wanted-anchor)
                    if feasible(trial):lower=fraction
                    else:upper=fraction
                velocity=anchor+lower*(wanted-anchor)
            if not feasible(velocity):raise MotionRejected('TCP acceleration constraint')
        candidate = self.last + velocity * dt
        for fraction in (.25, .5, .75, 1.):
            self.check(self.last + fraction * (candidate - self.last))
        self.tcp_velocity = (self.model.pose(candidate).translation-start_position)/dt
        self.last, self.velocity = candidate.copy(), velocity
        return candidate


def plan_live_target(envelope, target, observed, dt):
    """Reject only the proposed trajectory; keep consuming the live stream.

    Observed hardware/geometry faults are checked by the caller. A measured
    tracking error still fails the session, independently of goal reachability.
    """
    if np.max(np.abs(vector7(observed)-envelope.last)) > .035:
        raise MotionRejected('joint tracking error > 2 degrees')
    try:
        desired = envelope.model.solve(target, envelope.last)
        command = envelope.step(desired, observed, dt)
        return command, None
    except MotionRejected as error:
        # No rejected candidate was committed. Retain the last valid position;
        # a subsequent inward/reachable hand target is accepted in this same
        # clutch reference. Trigger input is handled independently below.
        envelope.velocity = np.zeros(7)
        envelope.tcp_velocity = np.zeros(3)
        return envelope.last.copy(), str(error)


def radial_segment_bound(first, last, curvature):
    """Largest bound along an endpoint chord with bounded second derivative."""
    worst_at = np.clip(.5 + (last-first)/max(curvature,1e-16),0.,1.)
    return (1.-worst_at)*first + worst_at*last + .5*curvature*worst_at*(1.-worst_at)


class LinkTravelLimit:
    """Bound the travel of corresponding points on modeled links from the session origin."""

    def __init__(self, model, origin, radius_m):
        revolute = ('JointModelRX','JointModelRY','JointModelRZ')
        if any(joint.shortname() not in revolute for joint in list(model.model.joints)[1:]):
            raise MotionRejected('link workspace requires a revolute arm model')
        self.model = model
        self.geometry_data = model.pin.GeometryData(model.geom)
        self.radius_m = radius_m
        corners = []
        longest_point_offset = 0.
        for obj in model.geom.geometryObjects:
            obj.geometry.computeLocalAABB()
            bounds = obj.geometry.aabb_local
            points = np.array(list(product(*zip(bounds.min_,bounds.max_))))
            if points.shape != (8,3) or not np.isfinite(points).all():
                raise MotionRejected(f'invalid geometry bounds for {obj.name}')
            corners.append(points)
            in_parent = points@obj.placement.rotation.T+obj.placement.translation
            longest_point_offset = max(longest_point_offset,np.linalg.norm(in_parent,axis=1).max())
        if not corners:
            raise MotionRejected('missing link geometry for follow workspace')
        self.corners = np.array(corners)
        self.chain_length_m = (longest_point_offset +
                               sum(np.linalg.norm(p.translation) for p in model.model.jointPlacements))
        self.origin_points = self.world_points(origin)
        self.recent = OrderedDict()

    def world_points(self, q):
        model = self.model
        model.pin.updateGeometryPlacements(model.model,model.data,model.geom,self.geometry_data,q)
        rotations = np.array([pose.rotation for pose in self.geometry_data.oMg])
        translations = np.array([pose.translation for pose in self.geometry_data.oMg])
        return self.corners@rotations.transpose(0,2,1)+translations[:,None,:]

    def displacement(self, q):
        key = q.tobytes()
        if key not in self.recent:
            self.recent[key] = np.linalg.norm(self.world_points(q)-self.origin_points,axis=2)
            if len(self.recent)>6:
                self.recent.popitem(last=False)
        return self.recent[key]

    def check_segment(self, start, end):
        first = self.displacement(start)
        last = self.displacement(end)
        # The point displacement is affine over each mesh's bounding box at
        # any fixed time. Its norm is convex, so the eight corners enclose it.
        # Each fixed offset along the revolute chain has a curvature bound
        # of its length times the square of the total joint turn.
        curvature = self.chain_length_m * np.abs(end-start).sum()**2
        if np.any(radial_segment_bound(first,last,curvature) > np.maximum(self.radius_m,first)+1e-10):
            raise WorkspaceBoundary('session link workspace boundary')


class DeviceEnvelope(Envelope):
    """Short joint waypoints with a bounded differential IK warm-started at the last command."""
    PROJECTED = 'reachable portion of hand motion'
    DAMPING = .010
    SINGULAR_DAMPING = .060
    SINGULAR_SCALE = .060
    POSTURE_GAIN = .75
    LIMIT_AVOIDANCE_MARGIN_RAD = math.radians(10.)
    LIMIT_TRANSLATION_START_M_S = .04
    LIMIT_TRANSLATION_FULL_M_S = .16
    EXCURSION_SCALE_RAD = 1.05
    IK_ITERATIONS = 3
    record_projection_modalities = False
    LEAD_COMPARISON_TOL_RAD = 1e-10
    def __init__(self, model, origin, *args, posture_window_deg=0, step_speed_limits=None,
                 feedback_lead_taper=None, feedback_lead_reserve_rad=0., soft_joint_margin_deg=0.,
                 mixed_rotation_scale=1., synchronized_task_step=False, limit_rotation_scale=1.,
                 limit_centering_gain=0.,
                 workspace_radius_m=None, link_workspace_radius_m=None, joint_limit_reserve_deg=0., **kwargs):
        from scipy.optimize import lsq_linear
        self.box_solve = lsq_linear
        self.limited_joints = ()
        super().__init__(model, origin, *args, **kwargs)
        self.last = self.hold_at(origin)
        self.posture_window = math.radians(posture_window_deg)
        self.step_speed_limits = step_speed_limits
        self.feedback_lead_taper = feedback_lead_taper
        self.feedback_lead_reserve_rad = feedback_lead_reserve_rad
        self.soft_joint_margin = math.radians(soft_joint_margin_deg)
        self.mixed_rotation_scale = mixed_rotation_scale
        self.synchronized_task_step = synchronized_task_step
        self.limit_rotation_scale = limit_rotation_scale
        self.limit_centering_gain = limit_centering_gain
        self.workspace_radius_m = workspace_radius_m
        self.workspace_limited = False
        self.joint_limit_reserve = math.radians(joint_limit_reserve_deg)
        self.link_workspace = (LinkTravelLimit(model,self.origin,link_workspace_radius_m)
                               if link_workspace_radius_m is not None else None)
        if workspace_radius_m is not None:
            # The TCP is a fixed frame on the last link of the revolute chain.
            self.tcp_chain_length_m = (np.linalg.norm(model.tool.translation) +
                                       sum(np.linalg.norm(p.translation) for p in model.model.jointPlacements))

    def hold_at(self, measured):
        self.model.validate(measured, measured=True)
        # A feedback sample may enter the command reserve. Move only inward
        # by the minimum needed to issue a valid stationary waypoint.
        hold = np.clip(measured, self.model.lower + JOINT_MARGIN_RAD, self.model.upper - JOINT_MARGIN_RAD)
        self.check(hold)
        return hold

    def check(self, q):
        self.model.validate(q)

    def joint_bounds(self, start):
        low = self.model.lower + JOINT_MARGIN_RAD
        high = self.model.upper - JOINT_MARGIN_RAD
        if self.joint_limit_reserve:
            reserve = np.minimum(self.joint_limit_reserve, (self.model.upper-self.model.lower)/4.)
            low = np.maximum(low, np.minimum(start, self.model.lower+reserve))
            high = np.minimum(high, np.maximum(start, self.model.upper-reserve))
        if self.posture_window:
            # Stay or move inward if a measured hold is already outside the
            # software window. Never move to a limit solely to enter the box.
            low = np.maximum(low, np.minimum(start, self.origin-self.posture_window))
            high = np.minimum(high, np.maximum(start, self.origin+self.posture_window))
        return low,high

    def _path(self, start, end, measured):
        if self.workspace_radius_m is not None or self.joint_limit_reserve:
            low,high = self.joint_bounds(start)
            if np.any(end<low-1e-10) or np.any(end>high+1e-10):
                raise WorkspaceBoundary('session soft joint boundary')
        if self.workspace_radius_m is not None and not np.array_equal(start,end):
            center = self.start_pose.translation
            first = np.linalg.norm(self.model.pose(start).translation-center)
            last = np.linalg.norm(self.model.pose(end).translation-center)
            allowed = max(self.workspace_radius_m,first)
            # The deviation of TCP motion from the endpoint chord is
            # bounded by M*t*(1-t)/2 for this revolute joint segment.
            curvature = self.tcp_chain_length_m * np.abs(end-start).sum()**2
            if radial_segment_bound(first,last,curvature) > allowed + 1e-10:
                raise WorkspaceBoundary('session TCP workspace boundary')
        if self.link_workspace is not None and not np.array_equal(start,end):
            self.link_workspace.check_segment(start,end)
        count = math.ceil(np.max(np.abs(end-start)) / .02)
        # The observed endpoint is checked on receipt. Convex interpolation
        # goes inward through any command reserve and stays inside hard bounds.
        for step in range(1, count):
            self.model.validate(start + (end-start)*(step/count), measured=measured)

    def feedback_lead_bounds(self, observed, previous=None):
        lead = self.model.joint_speed*(2*CONTROL_PERIOD_S)
        lower,upper = observed-lead,observed+lead
        if previous is not None and self.feedback_lead_reserve_rad:
            # A new target leaves space for the next encoder sample. If the
            # reserve was consumed, allow holding the prior target inside the
            # hard bounds and accepting inward motion.
            reserve = np.minimum(lead,self.feedback_lead_reserve_rad)
            lower = np.maximum(lower,np.minimum(lower+reserve,previous))
            upper = np.minimum(upper,np.maximum(upper-reserve,previous))
        return lower,upper

    def feedback_lead_excess(self, command, observed):
        # Use the same additive bounds as the planner. Subtracting observed
        # from a waypoint on an accepted bound can round past the lead.
        lower,upper = self.feedback_lead_bounds(observed)
        return np.maximum(lower-command,command-upper)

    def outside_feedback_lead(self, command, observed):
        return np.any(self.feedback_lead_excess(command,observed)>self.LEAD_COMPARISON_TOL_RAD)

    def step_speeds(self):
        speed,tcp_speed = self.model.joint_speed,self.model.linear_speed
        if self.step_speed_limits is not None:
            joint_limit,tcp_limit = self.step_speed_limits
            speed,tcp_speed = np.minimum(speed,joint_limit),min(tcp_speed,tcp_limit)
        return speed,tcp_speed

    def fit_latest_feedback(self, start, candidate, observed, dt):
        """Shorten this same planned segment if a newer encoder sample moved its lead box."""
        if self.outside_feedback_lead(start,observed):
            return None
        delta=candidate-start
        moving=np.abs(delta)>1e-12
        if not np.any(moving):return None
        lower,upper = self.feedback_lead_bounds(observed,start)
        edge = np.where(delta>0,upper,lower)
        fraction=np.clip(np.min(((edge-start)[moving])/delta[moving]),0.,1.)
        goal=start+fraction*delta
        if self.outside_feedback_lead(goal,observed):return None
        max_tcp=self.step_speeds()[1]*min(max(0.,dt),CONTROL_PERIOD_S)
        if np.linalg.norm(self.model.pose(goal).translation-self.model.pose(start).translation)>max_tcp+1e-10:
            return None
        try:
            self.check(goal)
            self._path(start,goal,measured=False)
            self._path(observed,goal,measured=True)
        except MotionRejected:
            return None
        return goal

    def ramp_velocity(self, travel, interval):
        dv = self.model.joint_acc*interval
        return self.velocity+np.clip(travel/interval-self.velocity,-dv,dv)

    def plan(self, target, observed, dt, *, cpu_timing=None):
        if cpu_timing is not None:
            phase_start = time.thread_time_ns()
        self.limited_joints = ()
        self.limited_modalities = (True,True)
        self.workspace_limited = False
        speed = self.model.joint_speed
        interval = min(max(dt, 0.), CONTROL_PERIOD_S)
        step_speed,tcp_speed = self.step_speeds()
        step = step_speed * interval
        max_travel = tcp_speed * interval
        backward_step = forward_step = step
        if self.feedback_lead_taper is not None:
            # Near the feedback boundary, taper the remaining outward step.
            # Inward travel retains its existing speed and geometry checks.
            lead = speed * (2 * CONTROL_PERIOD_S)
            error = self.last-observed
            ratio = np.clip((lead-np.abs(error))/(lead*(1.-self.feedback_lead_taper)),0.,1.)
            outward = step*ratio*ratio*(3.-2.*ratio)
            backward_step = np.where(error<0,outward,step)
            forward_step = np.where(error>0,outward,step)
        lead_lower,lead_upper = self.feedback_lead_bounds(observed,self.last)
        joint_low,joint_high = self.joint_bounds(self.last)
        low = np.maximum.reduce((joint_low, self.last-backward_step, lead_lower))
        high = np.minimum.reduce((joint_high, self.last+forward_step, lead_upper))
        if np.any(low > high):
            # Abnormal command/encoder separation needs a fresh measured clutch.
            raise FollowInterruption('joint command separated from feedback')

        q = self.last.copy()
        pin = self.model.pin
        start_pose = self.model.pose(q)
        start_xyz = start_pose.translation.copy()
        waypoint = target.copy()
        if self.workspace_radius_m is not None:
            center = self.start_pose.translation
            radial = waypoint.translation-center
            requested = np.linalg.norm(radial)
            allowed = max(self.workspace_radius_m,np.linalg.norm(start_xyz-center))
            if requested > allowed:
                waypoint.translation = center + radial*(allowed/requested)
                self.workspace_limited = True
        delta = waypoint.translation-start_xyz
        distance = np.linalg.norm(delta)
        if distance > max_travel:
            fraction = max_travel/distance
            waypoint.translation = start_xyz + delta*fraction
            if self.synchronized_task_step:
                relative = start_pose.rotation.T@target.rotation
                waypoint.rotation = start_pose.rotation@pin.exp3(fraction*pin.log3(relative))
        # Express rotation in equivalent TCP displacement using the actual tool offset.
        tool_lever = np.linalg.norm(self.model.tool.translation)
        lever = tool_lever
        if self.mixed_rotation_scale < 1. and max_travel>0.:
            load = np.clip(2.*distance/max_travel-1.,0.,1.)
            lever *= 1.-(1.-self.mixed_rotation_scale)*load
        if self.limit_rotation_scale < 1. and interval>0.:
            # When moving near a joint bound, favor the requested translation
            # over the competing wrist rotation. Keep ordinary wrist tracking
            # for stationary and slow translations.
            clearance = float(np.minimum(q-joint_low,joint_high-q).min())
            proximity = float(np.clip(1.-clearance/self.LIMIT_AVOIDANCE_MARGIN_RAD,0.,1.))
            onset = self.LIMIT_TRANSLATION_START_M_S
            ramp = self.LIMIT_TRANSLATION_FULL_M_S-onset
            moving = float(np.clip((distance/interval-onset)/ramp,0.,1.))
            lever *= 1.-(1.-self.limit_rotation_scale)*proximity**2*moving
        if cpu_timing is not None:
            now = time.thread_time_ns()
            cpu_timing['constraints_ns'] = now-phase_start
            cpu_timing['bvls_ns'] = 0
            cpu_timing['bvls_calls'] = 0
            phase_start = now
        for iteration in range(self.IK_ITERATIONS):
            current = self.model.pose(q)
            linear = current.rotation.T @ (waypoint.translation-current.translation)
            angular = pin.log3(current.rotation.T @ waypoint.rotation)
            if np.linalg.norm(linear) < 1e-5 and np.linalg.norm(angular) < 1e-4:
                break
            jac = pin.computeFrameJacobian(self.model.model, self.model.data, q, self.model.frame,
                                           pin.ReferenceFrame.LOCAL)
            jac[3:] *= lever
            if iteration==0:
                # Bias only the redundant direction toward the session posture.
                # Freeze that preference for the tick, including all IK iterations.
                _,singular,vt=np.linalg.svd(jac,full_matrices=True)
                null=vt[-1]
                motion=np.linalg.norm(np.r_[linear/tool_lever,angular])
                offset=self.origin-self.last
                weights=1+(offset/self.EXCURSION_SCALE_RAD)**2
                if self.limit_centering_gain:
                    # Pull away from close bounds only in the redundant
                    # direction. The box and joint-path checks still apply.
                    margin=np.minimum(self.LIMIT_AVOIDANCE_MARGIN_RAD,(joint_high-joint_low)/4.)
                    inside=np.clip(q,joint_low+margin,joint_high-margin)
                    offset+=self.limit_centering_gain*(inside-q)
                if self.soft_joint_margin:
                    reserve = np.minimum(q-self.model.lower,self.model.upper-q)-JOINT_MARGIN_RAD
                    proximity_to_limit = np.clip(1.-reserve/self.soft_joint_margin,0.,1.)
                    weights *= 1.+3.*proximity_to_limit**2
                null_offset=((weights*null)@offset)/(weights@(null**2))
                correction=null_offset*(-math.expm1(-self.POSTURE_GAIN*interval))
                preferred=self.last+null*np.clip(correction,-motion,motion)
                proximity=max(0.,1.-singular[-1]/self.SINGULAR_SCALE)
                damping=(self.DAMPING+self.SINGULAR_DAMPING*proximity**2)*np.sqrt(weights)
            # Select posture on the first step. Correct the remaining TCP
            # error locally without applying the posture task three times.
            regularization=damping if iteration==0 else .4*damping
            system = np.vstack((jac, np.diag(regularization)))
            error = np.r_[linear, lever*angular, regularization*(preferred-q) if iteration==0 else np.zeros(7)]
            lo, hi = low-q, high-q
            free = hi-lo > 1e-12
            dq = lo.copy()
            if np.any(free):
                a = system[:, free]
                b = error-system[:, ~free] @ dq[~free]
                update = np.linalg.lstsq(a, b, rcond=None)[0]
                if np.any(update < lo[free]) or np.any(update > hi[free]):
                    if cpu_timing is not None:
                        bvls_start = time.thread_time_ns()
                    update = self.box_solve(a, b, bounds=(lo[free],hi[free]), method='bvls').x
                    if cpu_timing is not None:
                        cpu_timing['bvls_ns'] += time.thread_time_ns()-bvls_start
                        cpu_timing['bvls_calls'] += 1
                dq[free] = update
            q = np.clip(q+dq, low, high)
            if np.max(np.abs(dq)) < 1e-6:
                break
        if cpu_timing is not None:
            now = time.thread_time_ns()
            cpu_timing['ik_ns'] = now-phase_start
            phase_start = now

        # Numerical IK trials do not go to the controller. Check the actual
        # waypoint and both traversed joint segments before accepting it.
        # Joint interpolation can curve in task space. Bound the actual FK of
        # the submitted step, including during simultaneous wrist rotation.
        if np.linalg.norm(self.model.pose(q).translation-start_xyz) > max_travel+1e-10:
            a,b = 0.,1.
            for _ in range(10):
                f = (a+b)*.5
                if np.linalg.norm(self.model.pose(self.last+f*(q-self.last)).translation-start_xyz) <= max_travel:
                    a = f
                else:
                    b = f
            q = self.last+a*(q-self.last)
        geometric_pose=self.model.pose(q)
        if hasattr(self.model,'joint_acc') and interval>0:
            # Ramp the commanded velocity at the measured drive settings. A
            # stop/reversal must never coast past the current waypoint.
            travel=q-self.last
            v=self.ramp_velocity(travel,interval)
            q=self.last+np.clip(v*interval,np.minimum(0.,travel),np.maximum(0.,travel))
        if cpu_timing is not None:
            now = time.thread_time_ns()
            cpu_timing['tcp_step_ns'] = now-phase_start
            phase_start = now
        for fraction in (1., .5, .25):
            goal = q.copy() if fraction==1. else self.last + fraction*(q-self.last)
            if np.any(goal < low-1e-12) or np.any(goal > high+1e-12):
                continue
            pose = self.model.pose(goal)
            if np.linalg.norm(pose.translation-start_xyz)>max_travel+1e-10:
                continue
            try:
                self.check(goal)
                self._path(observed, goal, measured=True)
                if not np.array_equal(observed, self.last):
                    self._path(self.last, goal, measured=False)
            except WorkspaceBoundary:
                self.workspace_limited = True
                continue
            except MotionRejected:
                continue
            self.velocity=(goal-self.last)/interval if interval>0 else np.zeros(7)
            self.last = goal.copy()
            # A normal acceleration ramp is temporary. Retain the clutch
            # target until geometry or the encoder lead actually clips it.
            position_limited = np.linalg.norm(target.translation-geometric_pose.translation) > .0005
            rotation_limited = (self.record_projection_modalities or (fraction==1. and not position_limited)) and (
                np.linalg.norm(pin.log3(geometric_pose.rotation.T @ target.rotation)) > .002)
            projected = fraction!=1. or position_limited or rotation_limited or self.workspace_limited
            lower_stop = goal <= joint_low+1e-10
            upper_stop = goal >= joint_high-1e-10
            if np.any(lower_stop | upper_stop):
                # The residual in the task points outward only for binding axes.
                # Drop that residual even below the usual TCP projection tolerance
                # so the next inward hand sample can move off the stop immediately.
                jac = pin.computeFrameJacobian(self.model.model,self.model.data,goal,self.model.frame,pin.ReferenceFrame.LOCAL)
                residual = np.r_[pose.rotation.T@(target.translation-pose.translation),
                                 lever**2*pin.log3(pose.rotation.T@target.rotation)]
                push = jac.T@residual
                active = (lower_stop & (push < -1e-10)) | (upper_stop & (push > 1e-10))
                self.limited_joints = tuple(f'J{i+1} {"min" if lower_stop[i] else "max"}' for i in np.flatnonzero(active))
                projected = projected or bool(self.limited_joints)
            if self.record_projection_modalities and fraction==1. and not self.limited_joints:
                self.limited_modalities = (position_limited,rotation_limited)
            if cpu_timing is not None:
                cpu_timing['waypoint_validation_ns'] = time.thread_time_ns()-phase_start
            return goal, self.PROJECTED if projected else None
        if self.outside_feedback_lead(self.last,observed):
            raise FollowInterruption('no collision-free waypoint inside the feedback lead')
        try:
            self._path(observed, self.last, measured=True)
        except MotionRejected as error:
            raise FollowInterruption('measured return path blocked') from error
        self.velocity=np.zeros(7)
        if cpu_timing is not None:
            cpu_timing['waypoint_validation_ns'] = time.thread_time_ns()-phase_start
        return self.last.copy(), self.PROJECTED if self.workspace_limited else 'joint path blocked'


class TaskRampEnvelope(DeviceEnvelope):
    """Allocate the existing joint acceleration box against the requested TCP step."""

    def __init__(self, *args, damping, blend=1., separate_errors=False, **kwargs):
        super().__init__(*args, **kwargs)
        self.task_ramp_damping = damping
        self.task_ramp_blend = blend
        self.task_ramp_separate_errors = separate_errors

    def ramp_velocity(self, travel, interval):
        acceleration_step = self.model.joint_acc * interval
        requested = travel / interval
        lower = np.minimum(requested, 0.)
        upper = np.maximum(requested, 0.)
        low = np.clip(self.velocity - acceleration_step, lower, upper)
        high = np.clip(self.velocity + acceleration_step, lower, upper)
        ordinary = np.clip(requested, low, high)
        free = high - low > 1e-10
        if not np.any(free) or np.array_equal(ordinary, requested):
            return ordinary

        pin = self.model.pin
        jacobian = pin.computeFrameJacobian(self.model.model, self.model.data, self.last, self.model.frame,
                                           pin.ReferenceFrame.LOCAL).copy()
        jacobian[3:] *= np.linalg.norm(self.model.tool.translation)
        # Keep the ordinary ramp as a regularizer. Only change its allocation
        # when that reduces first-order task error within the same bounds.
        task = jacobian @ requested - jacobian[:, ~free] @ ordinary[~free]
        damp = self.task_ramp_damping
        system = np.vstack((jacobian[:, free], damp*np.eye(int(free.sum()))))
        target = np.r_[task, damp*ordinary[free]]
        solved = self.box_solve(system, target, bounds=(low[free], high[free]), method='bvls')
        if solved.success:
            change = np.clip(solved.x, low[free], high[free]) - ordinary[free]
            blend = self.task_ramp_blend
            if self.task_ramp_separate_errors:
                # Restrict the convex interpolation to steps that reduce
                # (or preserve) both squared first-order task residuals.
                residual = (jacobian @ (ordinary-requested)).reshape(2,3)
                effect = (jacobian[:,free] @ change).reshape(2,3)
                squared = np.einsum('ij,ij->i',effect,effect)
                linear = 2.*np.einsum('ij,ij->i',residual,effect)
                limits = np.divide(-linear,squared,out=np.full(2,np.inf),where=squared>1e-20)
                blend = np.clip(limits.min(),0.,blend)
            ordinary[free] += blend*change
        return ordinary


def device_config(settings):
    return dict(profile='device', workspace='IK with model and device joint bounds and configured collision pairs',
                workspace_mm=None, joint_range_deg=None, tcp_speed_mm_s=None, tcp_accel_mm_s2=None,
                joint_speed_deg_s=None, joint_accel_deg_s2=None, controller_speed_percent=settings.controller_speed_percent,
                translation_gain=settings.translation_gain, input_timeout_ms=settings.input_timeout_ms,
                waypoint_period_s=CONTROL_PERIOD_S, feedback_lead_s=2*CONTROL_PERIOD_S,
                posture_reference='measured session start',posture_gain_per_s=DeviceEnvelope.POSTURE_GAIN,
                excursion_weight_scale_rad=DeviceEnvelope.EXCURSION_SCALE_RAD,
                ik_damping=DeviceEnvelope.DAMPING,ik_singular_damping_add=DeviceEnvelope.SINGULAR_DAMPING,
                ik_weighted_singular_scale=DeviceEnvelope.SINGULAR_SCALE,
                grip_filter=dict(min_hz=GripFilter.MIN_HZ,max_hz=GripFilter.MAX_HZ,speed_hz=GripFilter.SPEED_HZ,
                                 position_beta=GripFilter.POSITION_BETA,rotation_beta=GripFilter.ROTATION_BETA),
                headset_mode=settings.headset_mode)


class ResearchClutch:
    """Finite recorded follow press, evaluated against fresh encoder feedback."""

    def __init__(self, model, start, data, count, *, step_speed_limits=None):
        self.samples = [(float(stamp),np.asarray(hand,dtype=float)) for stamp,hand in data['samples']]
        if len(self.samples)!=count or not self.samples:
            raise MotionRejected('research control samples disagree with the approved test window')
        first_stamp,first_hand = self.samples[0]
        for index,(stamp,hand) in enumerate(self.samples):
            if (not math.isfinite(stamp) or index and stamp<self.samples[index-1][0] or hand.shape!=(4,4)
                    or not np.isfinite(hand).all() or not np.allclose(hand[3],[0,0,0,1],atol=1e-7)):
                raise MotionRejected('invalid research Quest sample or timestamp')
        basis = np.asarray(data['basis'],dtype=float)
        translation = np.asarray(data['translation_basis'],dtype=float)
        for matrix in (basis,translation):
            if matrix.shape!=(3,3) or not np.allclose(matrix.T@matrix,np.eye(3),atol=1e-5):
                raise MotionRejected('invalid research mapping')
        self.model = model
        self.envelope = DeviceEnvelope(model,vector7(data['posture_origin_rad']),step_speed_limits=step_speed_limits)
        if data['ik_iterations'] not in (1,2,3):
            raise MotionRejected('invalid research iteration count')
        self.envelope.IK_ITERATIONS = data['ik_iterations']
        self.envelope.last = vector7(start).copy()
        self.reference = ClutchReference(first_hand,model.pose(start),basis,data['rotation'],translation)
        self.grip = GripFilter(model.pin,first_hand,first_stamp)

    def __call__(self, index, measured):
        stamp,hand = self.samples[index]
        filtered = self.grip.sample(hand,stamp)
        _,requested = self.reference.targets(filtered)
        goal,blocked = self.envelope.plan(requested,measured,CONTROL_PERIOD_S)
        if blocked and blocked!=DeviceEnvelope.PROJECTED:
            raise MotionRejected('research IK rejected waypoint: '+blocked)
        self.reference.commit(filtered,requested,self.model.pose(goal),bool(blocked))
        return goal


class ReturnEnvelope(Envelope):
    """Return toward the recorded origin after a boundary stop, with no outward path."""
    def __init__(self, model, origin, current, max_joint_delta=.01745, max_tcp_delta=.005, settings=None):
        # Bounded inward recovery accepts at most 0.25 mm of existing error.
        super().__init__(model, origin, max_joint_delta=max_joint_delta,
                         max_tcp_delta=max_tcp_delta + .00025, settings=settings)
        distance = float(np.linalg.norm(model.pose(current).translation - self.start_pose.translation))
        if distance > self.max_tcp_delta:
            raise MotionRejected('outside bounded return start tolerance')
        self.radial_limit = distance + .00005
        self.check(current)

    def check(self, q):
        super().check(q)
        distance = float(np.linalg.norm(self.model.pose(q).translation - self.start_pose.translation))
        if distance > self.radial_limit:
            raise MotionRejected('return path would move farther outward')


def require_site(config, channel, workspace_mm=5, *, supervised_workspace_mm=0):
    reason = motion_inhibit_reason(config, channel)
    if reason:
        raise MotionRejected(f'该通道已暂停运动：{channel}: {reason}；需完成现场恢复，不能直接重试')
    for key in ('base_fixed', 'independent_power_stop_reachable',
                'non_hand_support_ready', 'hands_outside_workspace'):
        if config.get(key) is not True:
            raise MotionRejected(f'现场条件尚未确认：{key}')
    if channel not in config.get('allowed_identification_channels', []):
        raise MotionRejected('该 CAN 通道未开放单臂辨识')
    clearance = config.get('workspace_clearance_mm', {}).get(channel, 0)
    if channel in config.get('workspace_100mm_clearance_confirmed_channels', []):
        clearance = max(clearance, 100)
    clearance = max(5,clearance,supervised_workspace_mm)
    if workspace_mm > clearance:
        raise MotionRejected(f'该通道尚未确认{workspace_mm/10:g}厘米净空（已确认{clearance/10:g}厘米）')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--channel', choices=['can0', 'can1'], default='can1')
    parser.add_argument('--hand', choices=['left', 'right'])
    parser.add_argument('--duration', type=float, default=60.)
    parser.add_argument('--workspace-mm', type=int, default=5, help='TCP radius in millimeters, 5..MAX_TCP_WORKSPACE_MM; >5 requires confirmed clearance')
    parser.add_argument('--joint-range-deg', type=float, default=None, help='per-joint offset cap; default1deg at5mm,30deg otherwise')
    parser.add_argument('--tcp-speed-mm-s', type=float, default=TCP_SPEED_LIMIT_M_S*1000, help='TCP command-speed cap,0.1..100mm/s')
    parser.add_argument('--tcp-accel-mm-s2', type=float, default=None, help='optional TCP command-acceleration cap,0.1..1000mm/s^2')
    parser.add_argument('--orientation-range-deg',type=float,default=5.,help='extra session orientation cap;0 disables it')
    parser.add_argument('--enable-on-start',action='store_true',help='in execute mode, enable and hold after real Quest input becomes ready')
    parser.add_argument('--clutch',choices=['button','none'],default='button',help='button requires A/X;none continuously follows fresh foreground input')
    parser.add_argument('--joint-speed-deg-s', type=float, default=math.degrees(JOINT_SPEED_LIMIT_RAD_S), help='joint command-speed cap,0.01..30deg/s')
    parser.add_argument('--joint-accel-deg-s2', type=float, default=math.degrees(JOINT_ACCEL_LIMIT_RAD_S2), help='joint acceleration cap,0.1..150deg/s^2')
    parser.add_argument('--controller-speed-percent', type=int, default=CONTROLLER_SPEED_PERCENT, help='firmware speed percentage,1..100')
    parser.add_argument('--translation-gain', type=float, default=HAND_TRANSLATION_GAIN, help='ideal hand-to-TCP translation ratio,0.01..1;1does not guarantee actual speed matching')
    parser.add_argument('--input-timeout-ms', type=float, default=INPUT_RECEIVE_TIMEOUT*1000, help='Quest receive-age timeout,50..300ms')
    parser.add_argument('--headset-mode', choices=['desktop','worn'], default=None, help='desktop temporarily keeps Quest awake off-face;worn uses normal sensor behavior')
    parser.add_argument('--gripper', action='store_true', help='control the gripper with the index trigger while A/X is held')
    parser.add_argument('--no-gripper', action='store_false', dest='gripper')
    parser.add_argument('--gripper-max-width-mm', type=float, choices=[70.,100.], default=70., help='hardware configured stroke; query device before changing')
    parser.add_argument('--gripper-open-mm', type=float, default=70.)
    parser.add_argument('--gripper-closed-mm', type=float, default=0.)
    parser.add_argument('--gripper-speed-mm-s', type=float,
                        help=f'gripper command speed (default {TOGGLE_GRIPPER_SPEED_MM_S:g} for device toggle or 5 for baseline)')
    parser.add_argument('--gripper-accel-mm-s2', type=float, default=20.)
    parser.add_argument('--gripper-force-n', type=float, default=1.)
    parser.add_argument('--print-config', action='store_true', help='validate and print effective parameters without CAN/ADB or device changes')
    parser.add_argument('--execute', action='store_true')
    parser.add_argument('--return-origin', action='store_true', help='finite inward joint return to the owned HOLD origin; requires execute and resume-hold')
    parser.add_argument('--replay-test', action='store_true', help='operator-authorized finite simulated controller input; real robot outputs in --execute')
    parser.add_argument('--keep-quest-awake', action='store_true', help='temporary Meta-supported desktop tracking mode; restored on exit')
    parser.add_argument('--resume-hold', type=Path, help='explicitly resume the recorded HOLD from our preceding session')
    parser.add_argument('--profile', choices=['baseline', 'device'], default='baseline')
    parser.add_argument('--rotation', action='store_true')
    parser.add_argument('--posture-window-deg',type=int,choices=range(180),metavar='0..179',default=0)
    field_test=parser.add_mutually_exclusive_group()
    field_test.add_argument('--commission-horizontal-mm',type=int,choices=[5])
    field_test.add_argument('--commission-up-mm',type=int,choices=[5,30],
                        help='field verification along calibrated table up; total excursion from startup in mm')
    parser.add_argument('--hold-only',action='store_true',help='enable and hold the measured joint pose, then exit')
    parser.add_argument('--monitor-only', action='store_true', help='passive observation of inactive arm')
    parser.add_argument('--site-clear', action='store_true', help='operator confirmed intended motion/empty gripper clearance this run')
    parser.add_argument('--follow-radius-mm', type=int, choices=range(5, 76), metavar='5..75',
                        help='optional device TCP and modeled link travel from the session start')
    parser.add_argument('--log-directory', type=Path)
    parser.add_argument('--capture-quest-frames', action='store_true')
    parser.add_argument('--timing-audit', action='store_true')
    parser.add_argument('--certified-adjacent-clearance', action='store_true',
                        help='certify adjacent mesh clearance at device follow startup; otherwise check meshes directly')
    parser.add_argument('--research-plan', type=Path, help='finite joint waypoint research round with a verified return')
    parser.add_argument('--research-workspace-confirmation',type=Path,
                        help='temporary operator confirmation from the supervised batch runner')
    parser.add_argument('--research-recovery', action='store_true', help='internal approval flag for one-way HOLD recovery')
    parser.add_argument('--preview-ik-iterations',type=int,choices=(1,2,3),help='IK iteration budget for device preview')
    parser.add_argument('--preview-grip-min-hz',type=float,help='minimum grip filter cutoff for device preview')
    parser.add_argument('--preview-collision-cache',action='store_true',help='reuse collision checks at identical joint positions in preview')
    parser.add_argument('--preview-adjacent-clearance',action='store_true',
                        help='preview certified clearance of adjacent joint meshes over the full joint range')
    parser.add_argument('--preview-clearance-reuse',action='store_true',
                        help='reuse HOLD mesh separation while its joint displacement bound fits')
    parser.add_argument('--preview-feedback-lead-reserve',action='store_true',
                        help='preview a 0.01 degree inward reserve in the planner feedback lead')
    parser.add_argument('--preview-absolute-cadence',action='store_true',
                        help='schedule preview ticks on an absolute monotonic clock')
    parser.add_argument('--preview-audit-mode',choices=('line','buffered','queued'),
                        help='profile event serialization and line, buffered, or queued writes in device preview')
    parser.add_argument('--preview-task-ramp', action='store_true',
                        help='compare a 25 percent task-space acceleration correction in device preview')
    parser.add_argument('--preview-submit-offset-ms',type=float,default=0.,help='schedule preview proposals before fresh commit checks')
    parser.add_argument('--preview-min-submit-ms',type=float,default=0.,help='minimum time between proposals in the same clutch press')
    parser.add_argument('--right-submit-phase',action='store_true',help='opt in to the 10 ms right-arm submission phase')
    args = parser.parse_args()
    expected_hand = 'left' if args.channel == 'can1' else 'right'
    if args.hand and args.hand != expected_hand and not (args.return_origin or args.replay_test):
        parser.error(f'{args.channel} uses the {expected_hand} controller')
    args.hand = args.hand or expected_hand
    device = args.profile == 'device'
    if args.certified_adjacent_clearance and (not device or args.research_plan or args.hold_only
            or args.monitor_only or args.return_origin or args.replay_test or args.commission_up_mm
            or args.commission_horizontal_mm or args.preview_adjacent_clearance):
        parser.error('certified adjacent clearance requires ordinary device follow')
    if not 0<=args.preview_submit_offset_ms<CONTROL_PERIOD_S*1000:
        parser.error('preview submission offset must be within one control period')
    if not 0<=args.preview_min_submit_ms<CONTROL_PERIOD_S*1000 or (args.preview_min_submit_ms and args.preview_submit_offset_ms):
        parser.error('choose either a minimum preview submission interval or a fixed offset within one control period')
    if (args.preview_ik_iterations is not None or args.preview_grip_min_hz is not None
            or args.preview_collision_cache or args.preview_feedback_lead_reserve or args.preview_absolute_cadence
            or args.preview_audit_mode or args.preview_adjacent_clearance or args.preview_task_ramp
            or args.preview_clearance_reuse
            or args.preview_submit_offset_ms or args.preview_min_submit_ms):
        if not device or args.execute or args.research_plan or args.hold_only or args.monitor_only:
            parser.error('preview tuning requires a live-input device preview')
        if args.preview_grip_min_hz is not None and not 1<=args.preview_grip_min_hz<=GripFilter.MAX_HZ:
            parser.error('preview grip cutoff outside filter range')
    if args.right_submit_phase and (not device or args.channel!='can0' or args.research_plan
            or args.hold_only or args.monitor_only or args.commission_up_mm or args.commission_horizontal_mm
            or args.preview_submit_offset_ms or args.preview_min_submit_ms):
        parser.error('right submission phase requires ordinary right-arm device follow without another timing option')
    submit_offset_ms = RIGHT_SUBMIT_PHASE_MS if args.right_submit_phase else args.preview_submit_offset_ms
    args.timing_audit |= args.right_submit_phase
    research_plan = None
    supervised_workspace_mm = 0
    if args.research_workspace_confirmation and not (args.research_plan and args.execute and args.site_clear
            and args.log_directory and os.environ.get('NERO_SESSION_LOCK_FD')):
        parser.error('workspace confirmation requires supervised research execution')
    if args.research_recovery and not (args.research_plan and args.execute and args.site_clear):
        parser.error('recovery execution must be requested through the supervised batch runner')
    if args.research_plan:
        if (not device or args.gripper or args.monitor_only or args.hold_only or args.replay_test or
                args.return_origin or args.enable_on_start or args.clutch!='button' or args.capture_quest_frames or
                args.commission_up_mm or args.commission_horizontal_mm or args.posture_window_deg):
            parser.error('research round requires standalone device-profile arm motion')
        if args.execute and not args.resume_hold:
            parser.error('research execution requires an owned HOLD record')
        try:
            from nero_research_round import confirmed_workspace, decode_plan, recovery_hold_path
            research_plan = json.loads(args.research_plan.read_text())
            research_limits,*_ = decode_plan(research_plan,args.channel)
            if args.execute and research_plan.get('operation')=='recovery-preview':
                raise ValueError('recovery preview is read-only')
            if args.execute and research_plan.get('zero_motion_only'):
                raise ValueError('research preview plan is read-only')
            if args.execute and research_plan.get('requires_workspace_confirmation'):
                if not args.research_workspace_confirmation:
                    raise ValueError('proposed workspace requires confirmation from the supervised batch runner')
                confirmation = json.loads(args.research_workspace_confirmation.read_text())
                if not isinstance(confirmation,dict) or confirmation.get('output')!=str(args.log_directory.resolve().parent):
                    raise ValueError('workspace confirmation belongs to a different batch output')
                supervised_workspace_mm = confirmed_workspace(research_plan,args.research_plan,confirmation)
            elif args.research_workspace_confirmation:
                raise ValueError('temporary workspace confirmation requires an explicitly proposed workspace')
            if args.execute and research_plan.get('operation')=='recovery':
                if (not args.research_recovery or not os.environ.get('NERO_SESSION_LOCK_FD')
                        or args.resume_hold.resolve()!=recovery_hold_path(research_plan)):
                    raise ValueError('recovery execution requires the approved incident HOLD and batch lock')
            elif args.research_recovery:
                raise ValueError('recovery flag requires a recovery plan')
        except (OSError,ValueError,KeyError,TypeError,MotionRejected) as error:
            parser.error(str(error))
    if args.posture_window_deg and not device:parser.error('posture window requires device profile')
    if device and (args.return_origin or args.replay_test or args.clutch != 'button'):
        parser.error('device profile requires live button-clutched control')
    field_mm=args.commission_up_mm or args.commission_horizontal_mm
    if args.commission_horizontal_mm:
        if not device or args.gripper or args.hold_only or args.clutch!='button':
            parser.error('horizontal verification requires device profile, button clutch and arm-only output')
        args.posture_window_deg=1
    if field_mm and (args.rotation or args.return_origin or args.replay_test):
        parser.error('field verification requires live translation')
    if args.hold_only and (args.replay_test or args.return_origin):
        parser.error('hold-only requires live feedback')
    if args.monitor_only and args.execute:
        parser.error('monitor-only cannot execute')
    ordinary_follow = device and not (field_mm or research_plan is not None or args.hold_only
                                      or args.monitor_only or args.return_origin or args.replay_test)
    limit_aware_rotation = ordinary_follow and args.rotation
    toggle_gripper = ordinary_follow and args.gripper
    follow_radius_mm = args.follow_radius_mm
    if follow_radius_mm is not None and not ordinary_follow:
        parser.error('--follow-radius-mm requires ordinary device follow')
    if device and args.execute and not args.site_clear and not args.print_config:
        parser.error('confirm current workspace clearance with --site-clear')
    if device:
        args.controller_speed_percent = research_limits.controller_speed_percent if research_plan is not None else 100
        args.translation_gain = 1.0

    if args.keep_quest_awake and args.headset_mode == 'worn':
        parser.error('--keep-quest-awake conflicts with --headset-mode worn')
    try:
        settings = ControlSettings(workspace_mm=args.workspace_mm, joint_range_deg=args.joint_range_deg,
            tcp_speed_mm_s=args.tcp_speed_mm_s, tcp_accel_mm_s2=args.tcp_accel_mm_s2, orientation_range_deg=args.orientation_range_deg, joint_speed_deg_s=args.joint_speed_deg_s,
            joint_accel_deg_s2=args.joint_accel_deg_s2, controller_speed_percent=args.controller_speed_percent,
            translation_gain=args.translation_gain, input_timeout_ms=args.input_timeout_ms,
            headset_mode=args.headset_mode or ('desktop' if args.keep_quest_awake else 'worn'))
        gripper_speed = args.gripper_speed_mm_s
        if gripper_speed is None:
            gripper_speed = TOGGLE_GRIPPER_SPEED_MM_S if toggle_gripper else 5.
        gripper_settings=GripperSettings(args.gripper,args.gripper_open_mm,args.gripper_closed_mm,
            gripper_speed,args.gripper_accel_mm_s2,args.gripper_force_n,args.gripper_max_width_mm,toggle=toggle_gripper)
        if (args.replay_test or args.return_origin) and (args.enable_on_start or args.clutch!='button'):
            raise ValueError('startup enable/continuous mode requires real Quest input')
        if args.gripper and (args.replay_test or args.return_origin):
            raise ValueError('gripper following requires real Quest input; no synthetic replay/return')
        if args.replay_test or args.return_origin:
            settings.require_automatic_baseline()
    except ValueError as error:
        parser.error(str(error))
    args.keep_quest_awake = settings.headset_mode == 'desktop'
    max_tcp_delta = args.workspace_mm / 1000.
    max_joint_delta = settings.joint_range_rad
    if args.replay_test and args.workspace_mm != 5:
        parser.error('--replay-test stays restricted to the 5 mm bring-up profile')
    if args.return_origin and (args.replay_test or not args.execute or not args.resume_hold):
        parser.error('--return-origin requires --execute --resume-hold and excludes --replay-test')
    if args.replay_test:
        args.duration = 18.
    elif args.return_origin:
        # 100 mm / 3 mm/s plus joint braking and settling margin.
        args.duration = 60. if args.workspace_mm > 5 else 18.
    if not (args.duration == 0 and not (args.replay_test or args.return_origin)) and not 1 <= args.duration <= 600:
        parser.error('duration must be 1..600 seconds or 0 for live until stopped')
    if args.resume_hold and not args.execute:
        parser.error('--resume-hold requires --execute')
    effective = device_config(settings) if device else settings.as_dict()
    if device:effective['posture_window_deg']=args.posture_window_deg
    if ordinary_follow:
        effective['follow_workspace'] = dict(tcp_radius_mm=follow_radius_mm,
                                             modeled_link_radius_mm=follow_radius_mm,
                                             joint_excursion_deg=args.posture_window_deg or None,
                                             hard_joint_reserve_deg=DEVICE_FOLLOW_LIMIT_RESERVE_DEG,
                                             tcp_speed_cap_mm_s=None,
                                             joint_speed_cap_deg_s=None)
    if limit_aware_rotation:
        effective['joint_limit_tracking'] = dict(
            margin_deg=math.degrees(DeviceEnvelope.LIMIT_AVOIDANCE_MARGIN_RAD),
            translation_ramp_mm_s=[1000.*DeviceEnvelope.LIMIT_TRANSLATION_START_M_S,
                                   1000.*DeviceEnvelope.LIMIT_TRANSLATION_FULL_M_S],
            minimum_rotation_weight=DEVICE_FOLLOW_LIMIT_ROTATION_SCALE,
            posture_centering_gain=DEVICE_FOLLOW_LIMIT_CENTERING_GAIN)
    if args.preview_ik_iterations is not None:
        effective['ik_iterations'] = args.preview_ik_iterations
    if args.preview_grip_min_hz is not None:
        effective['grip_filter']['min_hz'] = args.preview_grip_min_hz
    if args.preview_collision_cache:
        effective['cache_identical_collision_checks'] = True
    if args.certified_adjacent_clearance:
        effective['certified_adjacent_clearance'] = True
    if args.preview_adjacent_clearance:
        effective['preview_adjacent_clearance'] = True
    if args.preview_clearance_reuse:
        effective['preview_clearance_reuse'] = True
    if args.preview_feedback_lead_reserve:
        effective['preview_feedback_lead_reserve_deg'] = PREVIEW_FEEDBACK_LEAD_RESERVE_DEG
    if args.preview_absolute_cadence:
        effective['preview_absolute_cadence'] = True
    if args.preview_audit_mode:
        effective['preview_audit_mode'] = args.preview_audit_mode
    if args.preview_task_ramp:
        effective['preview_task_ramp'] = dict(damping=.025, blend=.25)
    if submit_offset_ms and not args.execute:
        effective['preview_submit_offset_ms'] = submit_offset_ms
    if args.right_submit_phase:
        effective['right_submit_phase_ms'] = submit_offset_ms
    if args.preview_min_submit_ms:
        effective['preview_min_submit_ms'] = args.preview_min_submit_ms
    gripper_effective = gripper_settings.as_dict()
    feedback_margin = DEVICE_ENDPOINT_MARGIN_M if device else 0.
    open_margin = DEVICE_100MM_OPEN_MARGIN_M if device and gripper_settings.max_width_mm==100 else feedback_margin
    gripper_effective.update(feedback_min_mm=-feedback_margin*1000,
                             feedback_max_mm=gripper_settings.max_width_mm+open_margin*1000)
    if device:
        gripper_effective['accel_mm_s2']=None
        if not toggle_gripper:
            gripper_effective['speed_mm_s']=None
    if args.print_config:
        print(json.dumps({**effective, 'frame':'fixed_operator_to_base', 'rotation': args.rotation, 'gripper': gripper_effective, 'enable_on_start':args.enable_on_start, 'clutch':args.clutch, 'channel': args.channel, 'hand': args.hand,
            'mode': 'live' if args.execute else 'preview', 'duration_s': args.duration,
            'hardware_accessed': False, 'execution_preconditions_checked': False}, indent=2, allow_nan=False))
        return 0
    if args.execute:
        try:
            site = json.loads((ROOT/'config/live_site.json').read_text())
            require_site(site, args.channel, research_limits.tcp_mm if research_plan is not None
                         else (follow_radius_mm or 5) if device else args.workspace_mm,
                         supervised_workspace_mm=supervised_workspace_mm)
            if args.gripper and not args.site_clear and args.channel not in site.get('gripper_clearance_confirmed_channels', []):
                raise MotionRejected('该通道尚未确认夹爪内无物体/线缆、手已退出')
            if (args.replay_test or args.return_origin) and site.get('synthetic_test_authorized') is not True:
                raise MotionRejected('finite synthetic-input motion test is not authorized')
        except (OSError, ValueError, MotionRejected) as error:
            parser.error(str(error))
    os.environ.setdefault('OMP_NUM_THREADS', '1')
    sys.path.insert(0, str(ROOT/'scripts'))
    sys.path.insert(0, str(ROOT/'QuestArmTeleop/src/oculus_reader/scripts'))
    from nero_readonly import connect_guarded
    from quest_world import INPUT_GAP_S
    from pyAgxArm import NeroFW, ArmModel, resolve_firmware_profile
    from scipy.spatial.transform import Rotation
    global_writer_lock = None
    if args.execute:
        lock_path = ROOT/'.state'/'single_arm_executor.motion.lock'
        owner_fd = os.environ.get('NERO_SESSION_LOCK_FD')
        global_writer_lock = os.fdopen(os.dup(int(owner_fd)), 'a') if owner_fd else lock_path.open('a')
        if not os.path.samestat(os.fstat(global_writer_lock.fileno()), lock_path.stat()):
            parser.error('invalid session lock')
        try:
            fcntl.flock(global_writer_lock.fileno(), fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError:
            parser.error('another arm executor is active; sequential single-arm control only')
    parent_pid = int(os.environ.get('NERO_SESSION_PARENT', 0))
    writer_lock = (ROOT/'.state'/f'{args.channel}.motion.lock').open('a')
    try:
        fcntl.flock(writer_lock.fileno(), fcntl.LOCK_EX | fcntl.LOCK_NB)
    except BlockingIOError:
        parser.error('another protected controller owns this CAN channel')
    folder = args.log_directory or ROOT/'data'/('live_' + args.channel + '_' + datetime.now().strftime('%Y%m%d_%H%M%S') + '_' + str(os.getpid()))
    folder.mkdir()
    queued_preview = args.preview_audit_mode=='queued'
    log = (folder/'events.jsonl').open('w', buffering=65536 if research_plan or args.preview_audit_mode in ('buffered','queued') else 1)
    research_audit = None
    if research_plan is not None or queued_preview:
        from nero_research_round import ResearchAuditLog

        research_audit = ResearchAuditLog(log)
    audit_timings = [] if args.preview_audit_mode else None
    raw_log = (folder/'quest_frames.jsonl').open('x', buffering=1) if args.capture_quest_frames else None
    extra_limits={GRIPPER_ID:.2} if args.gripper else {}
    receive_ids=REQUIRED_IDS+((GRIPPER_ID,) if args.gripper else ())
    log_lock = threading.RLock()
    manifest = {'mode': 'live' if args.execute else 'preview', 'channel': args.channel,
                'hand': args.hand, 'actions_applied_to_robot': False,
                'input_source': ('measured_CAN_pose' if args.hold_only else
                                 'finite_joint_return_to_origin' if args.return_origin else
                                 'finite_simulated_controller_test' if args.replay_test else 'live_Quest'),
                'automatic_disable': False, 'automatic_reset': False,'commission_up_mm':args.commission_up_mm,
                'commission_horizontal_mm':args.commission_horizontal_mm,
                'joint_speed_limit_rad_s': settings.joint_speed_rad_s, 'tcp_speed_limit_m_s': settings.tcp_speed_m_s,
                'joint_accel_limit_rad_s2': settings.joint_accel_rad_s2,
                'commission_target_max_mm':(field_mm-1 if field_mm else None),
                'control_settings': effective, 'rotation':args.rotation, 'gripper_settings': gripper_effective,
                'enable_on_start':args.enable_on_start, 'clutch':args.clutch, 'duration_s':args.duration,
                'joint_envelope_rad': max_joint_delta, 'TCP_envelope_m': max_tcp_delta,
                'workspace_profile_mm': args.workspace_mm, 'translation_gain': settings.translation_gain,
                'quest_ip': os.environ.get('QUEST_IP'), 'site': None,
                'input_receive_timeout_s': settings.input_timeout_s,
                'CAN_feedback_limits_s': {hex(i): limit for i,limit in {**SOFT_LIMITS,**extra_limits}.items()},
                'CAN_feedback_hard_timeout_s': HARD_LIMIT_S,
                'CAN_receive_filter_ids': [hex(i) for i in receive_ids],
                'limits': 'one arm; configured model collision pairs; optional calibrated gripper following',
                'created_utc': datetime.now(timezone.utc).isoformat()}
    if device:
        for key in ('joint_speed_limit_rad_s', 'tcp_speed_limit_m_s', 'joint_accel_limit_rad_s2',
                    'joint_envelope_rad', 'TCP_envelope_m', 'workspace_profile_mm'):
            manifest[key] = None
    if args.execute:
        manifest['site'] = json.loads((ROOT/'config/live_site.json').read_text())
        if supervised_workspace_mm:
            manifest['supervised_research_workspace_mm'] = supervised_workspace_mm
        if args.research_workspace_confirmation:
            manifest['research_workspace_confirmation'] = str(args.research_workspace_confirmation.resolve())

    def audit(event, **data):
        with log_lock:
            wall_ns,stamp_ns = time.time_ns(),time.monotonic_ns()
            sink = research_audit if research_audit is not None else log
            sink.write(json.dumps({'event': event, 'host_wall_time_ns': wall_ns,
                                 'host_monotonic_ns': stamp_ns, **data}, allow_nan=False) + '\n')
        return stamp_ns

    if audit_timings is not None:
        def audit(event, **data):
            entered_ns = time.monotonic_ns()
            cpu_start_ns = time.thread_time_ns()
            with log_lock:
                wall_ns, stamp_ns = time.time_ns(),time.monotonic_ns()
                line = json.dumps({'event': event, 'host_wall_time_ns': wall_ns,
                                   'host_monotonic_ns': stamp_ns, **data}, allow_nan=False) + '\n'
                encoded_ns = time.monotonic_ns()
                sink = research_audit if research_audit is not None else log
                sink.write(line)
                written_ns = time.monotonic_ns()
                audit_timings.append((event, data.get('sequence', data.get('quest_sequence')), threading.get_native_id(),
                                      entered_ns, stamp_ns, encoded_ns, written_ns, time.thread_time_ns()-cpu_start_ns))
            return stamp_ns

    arm = reader = effector = gripper_plan = model = None
    gripper_hold_width = None
    gripper_commands_sent = False
    gripper_faults = GripperFaultMonitor()
    feedback = None
    driver_faults = DriverFaultMonitor()
    hardware_fault_latched = threading.Event()
    last_hold_sent = 0.
    guard = None
    lock = threading.RLock()
    quit_event = threading.Event()
    fault_event = threading.Event()
    enabled_by_us = False
    arming = threading.Event()
    tracking = threading.Event()
    world_scope = None
    base_from_operator = fixed_basis = None
    signs = (1,1,1)
    field_check = None
    commission_origin = None
    hold_q = None
    last_progress = time.monotonic()
    watchdog = None
    focus_thread = None
    focus_active = False
    focus_reason = 'CHECKING'
    focus_checked = 0.0
    input_ready = False
    managed = bool(parent_pid and os.environ.get('NERO_KEEP_OBSERVING')=='1')
    wait_for_recording_xr = bool(args.execute and managed and os.environ.get('NERO_RECORD_WAIT_FOR_XR')=='1')
    recording_endpoint_file = os.environ.get('NERO_RECORD_QUEST_ENDPOINT_FILE') if managed else None
    xr_motion_ready = folder.parent/'xr_motion_ready'
    if managed:
        from quest_interlock import latch_interlock, read_interlock
    interlock_path = folder.parent/'motion_inhibited.json'
    exit_requested = threading.Event()

    def session_ended():
        return ((ROOT/'.state/stop_live').exists()
                or (parent_pid and (os.getppid() != parent_pid or (folder.parent/'stop').exists())))

    def stopped():
        return session_ended() or (managed and interlock_path.exists())

    def before_scope(operation):
        reject_hardware_faults()
        if research_audit is not None and operation=='target':
            research_audit.check()
        if operation not in ('hold','gripper_hold') and (stopped() or exit_requested.is_set()):
            raise MotionRejected('session motion stopped')
        if wait_for_recording_xr and not xr_motion_ready.exists():
            raise MotionRejected('recording is waiting for Quest tracking')
        if operation=='gripper_hold' and managed and interlock_path.exists():
            raise MotionRejected('gripper output inhibited')

    recover_transport = device and args.clutch=='button' and not (args.monitor_only or args.hold_only
                                                                  or args.replay_test or args.return_origin)

    def world_reader(endpoint):
        from quest_world import WorldReader
        endpoint_file = Path(recording_endpoint_file) if recording_endpoint_file else None
        stream = WorldReader(endpoint, endpoint_file=endpoint_file, recover_transport=recover_transport)
        stream.trace_delivery = args.timing_audit
        if args.log_directory:
            def record_packet(sequence, received, transforms, buttons):
                audit('quest_input', sequence=sequence, received_ns=round(received*1e9),
                      buttons=buttons, transforms={k:v.tolist() for k,v in transforms.items()}, **stream.frame_context())
            stream.packet_sink=record_packet
        if raw_log is not None:
            def record_raw(sequence, received, frame, reader_received_ns):
                row=dict(sequence=sequence, received_ns=round(received*1e9), frame=frame,
                         reader_received_ns=reader_received_ns)
                raw_log.write(json.dumps(row, separators=(',',':'), allow_nan=False)+'\n')
            stream.raw_packet_sink=record_raw
        stream.run()
        return stream

    def observe_feedback(frame):
        driver_faults.observe(frame)
        if args.gripper: gripper_faults.observe(frame)
        feedback.observe(frame)

    def gripper_sample():
        from copy import deepcopy
        message=deepcopy(effector.get_gripper_status())
        if message is None:
            raise ValueError('gripper feedback missing/stale')
        stamp,age=feedback.sample_timing(GRIPPER_ID,message.timestamp)
        width=checked_gripper_width(message,max_width_mm=gripper_settings.max_width_mm,age_s=age,
                                    measurement_tolerance_m=feedback_margin,open_tolerance_m=open_margin)
        return width,round(stamp*1e9)

    def gripper_hold_target(measured_width):
        return min(max(measured_width,0.),gripper_settings.max_width_mm*.001)

    def reject_hardware_faults(require_normal=False):
        try:
            driver_faults.raise_if_fault()
        except DriveFault as error:
            hardware_fault_latched.set()
            manifest['drive_fault_snapshot'] = error.snapshot
            audit('drive_fault_snapshot', **error.snapshot)
            raise MotionRejected(str(error)) from error
        if args.gripper and gripper_faults.faulted:
            hardware_fault_latched.set()
            details=gripper_faults.snapshot()
            manifest['gripper_fault_snapshot']=details
            audit('gripper_fault_snapshot', **details)
            raise MotionRejected('gripper drive fault: '+', '.join(details['first_fault']['active_faults']))
        status_now = arm.get_arm_status()
        if status_now is not None and (int(status_now.msg.err_code) or
                (require_normal and int(status_now.msg.arm_status) != 0)):
            hardware_fault_latched.set()
            details = {key: int(getattr(status_now.msg, key)) for key in
                       ('ctrl_mode', 'arm_status', 'mode_feedback', 'motion_status', 'err_code')}
            manifest['controller_fault_snapshot'] = details
            audit('controller_fault_snapshot', **details)
            raise MotionRejected(f"controller fault: arm_status={details['arm_status']}, code={details['err_code']}")

    def hold(reason, force=True):
        nonlocal hold_q, last_hold_sent, gripper_hold_width
        if force and toggle_gripper and gripper_plan is not None:
            gripper_plan.reset(gripper_plan.last)
        # Retain firmware protection, without refreshing MOVE_J on a drive fault.
        if hardware_fault_latched.is_set() or driver_faults.faulted or (args.gripper and gripper_faults.faulted):
            audit('hold_frame_suppressed', reason=reason, cause='hardware fault; firmware protection retained')
            return
        if not force and time.monotonic() - last_hold_sent < .1:
            return
        if enabled_by_us and hold_q is not None:
            with guard.scope('hold', hold_q):
                arm.move_j(hold_q.tolist())
            last_hold_sent = time.monotonic()
            audit('position_hold', reason=reason, q=hold_q.tolist(), tcp=model.pose(hold_q).homogeneous.tolist())
            if (args.gripper and gripper_commands_sent and feedback.snapshot().fresh
                    and not (managed and interlock_path.exists())):
                if force:
                    try:gripper_hold_width=gripper_hold_target(gripper_sample()[0])
                    except ValueError:return
                if gripper_hold_width is not None:
                    with guard.scope('gripper_hold',width=gripper_hold_width):
                        effector.move_gripper_m(gripper_hold_width,gripper_settings.force_n)
                    gripper_plan.reset(gripper_hold_width)
                    audit('gripper_hold',reason=reason,width_m=gripper_hold_width)

    from functools import partial
    reserve_rad = math.radians(PREVIEW_FEEDBACK_LEAD_RESERVE_DEG) if args.preview_feedback_lead_reserve else 0.
    follow_options = dict(posture_window_deg=args.posture_window_deg,feedback_lead_reserve_rad=reserve_rad)
    if ordinary_follow:
        follow_options['joint_limit_reserve_deg'] = DEVICE_FOLLOW_LIMIT_RESERVE_DEG
        if follow_radius_mm is not None:
            follow_options.update(workspace_radius_m=follow_radius_mm/1000.,
                                  link_workspace_radius_m=follow_radius_mm/1000.)
    if limit_aware_rotation:
        follow_options.update(limit_rotation_scale=DEVICE_FOLLOW_LIMIT_ROTATION_SCALE,
                              limit_centering_gain=DEVICE_FOLLOW_LIMIT_CENTERING_GAIN)
    envelope_type = partial(DeviceEnvelope,**follow_options) if device else Envelope
    if args.preview_task_ramp:
        envelope_type = partial(TaskRampEnvelope,**follow_options,**effective['preview_task_ramp'])

    def check_before_enable():
        reject_hardware_faults()
        if not feedback.snapshot().fresh or arm.has_comm_error():
            raise MotionRejected('fresh CAN feedback required before enable/HOLD')
        if (ROOT/'.state/stop_live').exists():raise MotionRejected('operator STOP before enable')
        if quit_event.is_set() or stopped():raise MotionRejected('session stopped before enable')

    def wait_initial_feedback():
        deadline = time.monotonic() + 3.
        while True:
            reject_hardware_faults()
            state = feedback.snapshot()
            if arm.has_comm_error() or time.monotonic() >= deadline:
                raise MotionRejected('fresh complete initial CAN feedback missing: ' + state.reason)
            if state.fresh:
                return
            time.sleep(.02)

    def capture_hold_pose(resume_record=None):
        observed_now=arm.get_joint_angles()
        if observed_now is None:raise MotionRejected('current joint pose unavailable')
        measured=vector7(observed_now.msg).copy()
        if resume_record is not None:
            verify_resume_pose(resume_record, measured)
        if device:
            return envelope.hold_at(measured)
        model.validate(measured)
        return measured

    def activate_current_hold():
        nonlocal enabled_by_us, hold_q, envelope, origin, last_progress, commission_origin, field_check
        def mark():
            nonlocal enabled_by_us,hold_q
            hold_q=capture_hold_pose();arming.set();enabled_by_us=True
        measured=enable_current_position_hold(arm,guard,settings,check_before_enable,capture_hold_pose,mark)
        origin=measured.copy();hold_q=measured.copy()
        commission_origin=model.pose(measured).translation.copy()
        field_check=None
        envelope=envelope_type(model,origin,max_joint_delta,max_tcp_delta,settings)
        envelope.check(origin)
        manifest['initial_joints_rad']=origin.tolist()
        manifest['envelope_origin_joints_rad']=origin.tolist()
        audit('position_hold', reason='startup enable', q=measured.tolist(), tcp=model.pose(measured).homogeneous.tolist())
        manifest['activation_reference']='fresh measured pose after enable; disabled drift is excluded'
        audit('enabled',q=origin.tolist(),on_start=args.enable_on_start)
        print('ARM ENABLED: all7 joints confirmed; holding current measured position.',flush=True)
        last_progress=time.monotonic();arming.clear()

    def verify_resume_pose(record, measured):
        if device and record.get('final_hold_joints_rad') is not None:
            if (record.get('channel') != args.channel or not record.get('enabled_by_this_session')
                    or np.max(np.abs(vector7(record['final_hold_joints_rad'])-vector7(measured))) > .035):
                raise MotionRejected('current pose does not match recorded HOLD')
        else:
            resume_origin(record, args.channel, measured, max_joint_delta)

    def activate_resumed_hold(record):
        nonlocal enabled_by_us, hold_q, envelope, origin
        hold_q = envelope.last.copy()
        if wait_for_recording_xr:
            check_before_enable()
            if not all(arm.get_joints_enable_status_list()):
                raise MotionRejected('all-seven-joint state changed before HOLD resumption')
            hold_q = capture_hold_pose(record)
            if not device:
                envelope.check(hold_q)
            if ordinary_follow:
                origin=hold_q.copy()
                envelope=envelope_type(model,origin,max_joint_delta,max_tcp_delta,settings)
                manifest['initial_joints_rad']=origin.tolist()
                manifest['envelope_origin_joints_rad']=origin.tolist()
            else:
                envelope.last = hold_q.copy()
        with guard.scope('setup'):
            arm.set_speed_percent(settings.controller_speed_percent)
            arm.set_motion_mode('j')
        arm.set_auto_set_motion_mode_enabled(False)
        enabled_by_us = True
        with guard.scope('hold', hold_q):
            arm.move_j(hold_q.tolist())
        manifest['resumed_hold_from'] = str(args.resume_hold)
        audit('position_hold', reason='resumed_hold', q=hold_q.tolist(), tcp=model.pose(hold_q).homogeneous.tolist())

    def watch():
        nonlocal hold_q
        while not quit_event.wait(.02):
            if enabled_by_us and time.monotonic() - last_progress > (3.0 if arming.is_set() else .25):
                fault_event.set()
                with lock:
                    try:
                        hold('execution loop watchdog')
                    except Exception as error:
                        audit('hold_failed', error=str(error))

    def check_focus():
        nonlocal focus_active, focus_checked, focus_reason
        while not quit_event.is_set():
            try:
                active = reader.visible and time.monotonic()-reader.packet()[3]<settings.input_timeout_s
                focus_reason = 'READY' if active else 'XR_HIDDEN_OR_STALE'
                focus_active, focus_checked = active, time.monotonic()
                if not device and enabled_by_us and tracking.is_set() and not active:
                    fault_event.set()
            except Exception:
                focus_active = False
                focus_reason = 'ADB_STATUS_UNAVAILABLE'
            quit_event.wait(.5)

    def request_exit(signum, frame):
        manifest['exit_signal'] = int(signum)
        exit_requested.set()
        quit_event.set()

    signal.signal(signal.SIGINT, request_exit)
    signal.signal(signal.SIGTERM, request_exit)
    try:
        query, query_guard = connect_guarded(args.channel, NeroFW.DEFAULT, True)
        try:
            firmware = query.get_firmware(timeout=2, min_interval=0)
        finally:
            manifest['firmware_query_frames'] = list(query_guard.sent)
            query.disconnect()
        if not firmware:
            raise MotionRejected('firmware query failed')
        profile = resolve_firmware_profile(ArmModel.NERO, firmware['software_version'])
        feedback = FeedbackGate(extra_limits=extra_limits)
        arm, passive_guard = connect_guarded(args.channel, profile, False,
            rx_ids=receive_ids, receive_observer=observe_feedback)
        if args.gripper:
            effector=arm.init_effector(arm.OPTIONS.EFFECTOR.AGX_GRIPPER)
        time.sleep(.3)
        wait_initial_feedback()
        certify_for_research = research_plan is not None and research_plan.get('certified_adjacent_clearance',False)
        if args.certified_adjacent_clearance or args.preview_adjacent_clearance or certify_for_research:
            model = Model()
            certificate_started_ns = time.monotonic_ns()
            certified = model.certify_adjacent_clearance()
            manifest['adjacent_clearance_certificates'] = certified
            manifest['adjacent_clearance_startup_ms'] = (time.monotonic_ns()-certificate_started_ns)/1e6
            if not certified and (args.preview_adjacent_clearance or certify_for_research):
                raise MotionRejected('no adjacent collision pair passed the clearance certificate')
            wait_initial_feedback()
        observed = arm.get_joint_angles()
        if observed is None:
            raise MotionRejected('initial joint angles missing')
        if args.gripper:
            initial_width,_=gripper_sample()
            gripper_hold_width=gripper_hold_target(initial_width)
            planner = ToggleGripperPlanner if toggle_gripper else GripperPlanner
            gripper_plan=planner(gripper_settings,gripper_hold_width)
            manifest['initial_gripper_width_m']=initial_width
            manifest['initial_gripper_hold_target_m']=gripper_hold_width
            if initial_width != gripper_hold_width:
                print(f'{args.channel} 夹爪端点反馈 {initial_width*1000:.3f} mm，'
                      f'保持参考 {gripper_hold_width*1000:.3f} mm。',flush=True)
        already_enabled = arm.get_joints_enable_status_list()
        reject_hardware_faults(require_normal=any(already_enabled))
        resume_record = None
        if args.execute and any(already_enabled):
            if not args.resume_hold or not all(already_enabled):
                raise MotionRejected('already-enabled arm: explicit verified HOLD resumption required')
            resume_record = json.loads((args.resume_hold/'manifest.json').read_text())
            verify_resume_pose(resume_record, observed.msg)
        origin = vector7(observed.msg)
        if model is None:
            model = Model()
        if args.preview_collision_cache:
            model.collision_cache = OrderedDict()
        commission_origin=model.pose(origin).translation.copy()
        if not (args.hold_only or args.monitor_only or args.return_origin or args.replay_test or research_plan is not None):
            base_from_operator = load_site_rotation(args.channel)
            signs = translation_signs()
            manifest['translation_signs_right_up_back'] = signs.tolist()
            manifest['base_from_operator'] = base_from_operator.tolist()
        if device:
            from nero_limits import read_limits
            limits = read_limits(args.channel)
            manifest['device_limits'] = limits
            model.lower = np.maximum(model.lower, [j['min_angle_limit'] for j in limits['joints']])
            model.upper = np.minimum(model.upper, [j['max_angle_limit'] for j in limits['joints']])
            model.joint_speed = vector7([j['max_joint_spd'] for j in limits['joints']])
            model.joint_acc = vector7([j['max_joint_acc'] for j in limits['joints']])
            model.linear_speed = float(limits['flange']['end_max_linear_vel'])
            if np.any(model.joint_speed <= 0) or np.any(model.joint_acc<=0) or not math.isfinite(model.linear_speed) or model.linear_speed<=0:
                raise MotionRejected('invalid device speed limits')
            if args.commission_horizontal_mm:
                model.linear_speed=min(model.linear_speed,.004)
                model.joint_speed=np.minimum(model.joint_speed,.10)
            manifest['control_settings']['waypoint_joint_acc_rad_s2'] = model.joint_acc.tolist()
            if args.gripper and not math.isclose(gripper_settings.max_width_mm / 1000, limits['gripper']['max_range_config']):
                raise MotionRejected('configured gripper range disagrees with device')
        if args.preview_clearance_reuse:
            model.validate(origin,measured=True)
            model.clearance_reuse = CollisionClearanceReuse(model)
            model.clearance_reuse.seed_at(origin)
        if args.return_origin and resume_record is None:
            raise MotionRejected('return requires an already-enabled owned HOLD')
        boundary_origin = resume_origin(resume_record, args.channel, origin, max_joint_delta) if resume_record and not device else origin
        envelope = (ReturnEnvelope(model, boundary_origin, origin, max_joint_delta, max_tcp_delta, settings)
                    if args.return_origin else envelope_type(model, boundary_origin, max_joint_delta, max_tcp_delta, settings))
        if args.preview_ik_iterations is not None:
            envelope.IK_ITERATIONS = args.preview_ik_iterations
        if device:
            joint_speed,tcp_speed = envelope.step_speeds()
            manifest['control_settings']['waypoint_tcp_speed_m_s'] = tcp_speed
            manifest['control_settings']['waypoint_joint_speed_rad_s'] = joint_speed.tolist()
        if ordinary_follow:
            print(f'{args.channel} 按设备读回的速度规划，TCP 上限 {tcp_speed*1000:g} mm/s；'
                  f'关节上限 {np.rad2deg(joint_speed).min():.0f}–{np.rad2deg(joint_speed).max():.0f}°/s。',flush=True)
            print(f'{args.channel} 距关节硬限位保留 {DEVICE_FOLLOW_LIMIT_RESERVE_DEG:g}°。',flush=True)
        if limit_aware_rotation:
            print(f'{args.channel} 关节边界附近优先保留平移。',flush=True)
        if follow_radius_mm is not None:
            print(f'{args.channel} 软件工作区：TCP 和模型连杆点距本场起点 ≤{follow_radius_mm:g} mm。',flush=True)
        if not device:
            envelope.last = origin.copy()
            envelope.check(origin)
        manifest['initial_joints_rad'] = origin.tolist()
        manifest['envelope_origin_joints_rad'] = envelope.origin.tolist()
        if args.return_origin:
            manifest['TCP_envelope_m'] = envelope.max_tcp_delta
            manifest['return_max_TCP_radius_m'] = envelope.radial_limit
            manifest['return_joints_rad'] = envelope.origin.tolist()
        manifest['firmware'] = firmware
        reject_hardware_faults(require_normal=any(already_enabled))
        if args.execute:
            comm = arm.get_context().get_comm()
            # The earlier read-only wrapper is replaced, not bypassed globally.
            sender = comm.send.sender
            guard = CommandGuard(sender, audit, max_speed=settings.controller_speed_percent,
                                 gripper_settings=gripper_settings,before_scope=before_scope,
                                 timing_audit=args.timing_audit or research_plan is not None)
            comm.send = guard
            if resume_record and not wait_for_recording_xr and research_plan is None:
                activate_resumed_hold(resume_record)
        checked_research_path = plan_target = None
        if research_plan is not None:
            from nero_research_round import preflight
            checked_research_path = preflight(research_plan,args.channel,model,CONTROL_PERIOD_S)
            closed = research_plan.get('closed_loop')
            if closed is not None:
                from nero_research_round import planning_speed_limits
                plan_target = ResearchClutch(model,research_plan['start_q_rad'],closed,len(research_plan['q_rad']),
                                             step_speed_limits=planning_speed_limits(research_plan,research_limits))
        # Geometry/library initialization can briefly delay the Python CAN
        # receive thread. Require fresh status again after initialization.
        ready_deadline = time.monotonic() + 5.
        while True:
            fresh_q = arm.get_joint_angles()
            fresh_status = arm.get_arm_status()
            if fresh_status is not None and int(fresh_status.msg.err_code):
                raise MotionRejected(f'controller error code {fresh_status.msg.err_code}')
            drives = [arm.get_driver_states(i) for i in range(1, 8)]
            if (fresh_q is not None and fresh_status is not None
                    and all(d is not None for d in drives) and feedback.snapshot().fresh):
                break
            if time.monotonic() > ready_deadline:
                raise MotionRejected('feedback did not become fresh after model initialization')
            time.sleep(.02)
        audit('fresh_feedback_ready')
        if research_plan is not None:
            from nero_research_round import run_round
            manifest['input_source'] = 'finite Quest-derived joint waypoint replay'
            manifest['research_audit_mode'] = 'queued'
            manifest['research_plan'] = str(args.research_plan.resolve())
            manifest['research_closed_loop'] = plan_target is not None
            manifest['research_forward_submit_offset_s'] = research_plan.get('forward_submit_offset_s',0.)
            manifest['research_forward_min_submit_s'] = research_plan.get('forward_min_submit_s',0.)
            manifest['research_enforce_submit_speed'] = research_plan.get('enforce_submit_speed',False)
            manifest['research_bounded_planner'] = research_plan.get('bounded_planner',False)
            manifest['research_reuse_waypoint_collision'] = research_plan.get('reuse_waypoint_collision',False)
            if 'joint_excursion_stop_deg' in research_plan:
                manifest['research_joint_excursion_stop_deg'] = research_plan['joint_excursion_stop_deg']
            if args.execute and resume_record is None:
                raise MotionRejected('research execution requires an already-enabled owned HOLD')

            def read_research_joints():
                research_audit.check()
                reject_hardware_faults(require_normal=args.execute)
                if stopped() or quit_event.is_set() or arm.has_comm_error():
                    raise MotionRejected('research stopped or CAN transport error')
                if args.execute and not all(arm.get_joints_enable_status_list()):
                    raise MotionRejected('research arm disabled during experiment')
                state = feedback.snapshot()
                obs = arm.get_joint_angles()
                if not state.fresh or obs is None:
                    raise MotionRejected('research feedback unavailable: '+state.reason)
                measured_s, age = feedback.sample_timing(JOINT_IDS[-1],obs.timestamp)
                if not 0 <= age < SOFT_LIMITS[JOINT_IDS[-1]]:
                    raise MotionRejected('research SDK joint cache is stale')
                return vector7(obs.msg),round(measured_s*1e9)

            def begin_research():
                if args.execute:
                    check_before_enable()
                    latest,_ = read_research_joints()
                    verify_resume_pose(resume_record,latest)
                    envelope.last = envelope.hold_at(latest)
                    activate_resumed_hold(resume_record)

            def submit_research(target,deadline,corridor,checked,stages):
                nonlocal hold_q
                latest,_ = read_research_joints()
                stages['latest_feedback_ns'] = time.monotonic_ns()
                stages['feedback_geometry_rechecked'] = corridor.check_latest_feedback(
                    latest,checked,target,2*CONTROL_PERIOD_S)
                stages['latest_geometry_ready_ns'] = time.monotonic_ns()
                if time.monotonic()>deadline or stopped() or quit_event.is_set():
                    raise MotionRejected('research waypoint expired at MOVE_J commit')
                submit_move_j(arm,guard,target,round(deadline*1e9),stages)
                hold_q=target.copy()
                manifest['actions_applied_to_robot']=True
                return time.monotonic()

            run_round(research_plan,args.channel,model,execute=args.execute,read=read_research_joints,
                      commit=submit_research,begin=begin_research,audit=audit,
                      stop=lambda:stopped() or quit_event.is_set(),period=CONTROL_PERIOD_S,
                      plan_target=plan_target,checked=checked_research_path,wait=quit_event.wait)
            recover = research_plan.get('operation') in ('recovery-preview','recovery')
            manifest['research_return_verified']=bool(args.execute and not recover)
            if recover:
                manifest['recovery_goal_previewed']=not args.execute
                manifest['recovery_verified']=args.execute
            return 0
        if args.hold_only:
            if not args.execute:
                check_before_enable()
                audit('enable_preview',q=capture_hold_pose().tolist())
                print(f'{args.channel} 只读预检通过，当前姿态可生成保持目标。',flush=True)
            elif not enabled_by_us:
                activate_current_hold()
            return 0
        if args.replay_test or args.return_origin:
            reader = (ReturnSource(model.pose(origin).rotation, args.hand, hold_until=args.duration - 4.)
                      if args.return_origin else ReplaySource(model.pose(origin).rotation, args.hand))
            manifest['simulated_test_plan'] = (f'inward joint return to original owned boundary origin; fixed {args.duration:g}s total' if args.return_origin else 'one 10mm hand excursion/return -> nominal 1.5mm TCP +Y/return; fixed 18s total')
        elif args.monitor_only:
            reader = PassiveInput()
        else:
            from contextlib import ExitStack
            from quest_world import world_session
            endpoint=os.environ.get('QUEST_WORLD_ENDPOINT')
            if not endpoint and not recording_endpoint_file:
                from quest_session import transport
                world_scope=ExitStack()
                env=dict(os.environ)
                if 'QUEST_IP' not in env or not (env.get('QUEST_USB_SERIAL') or env.get('QUEST_IP')):
                    env.update(transport('auto'))
                if args.keep_quest_awake:
                    import subprocess
                    serial=env.get('QUEST_USB_SERIAL') if not env.get('QUEST_IP') else env['QUEST_IP']+':5555'
                    shell=[str(ROOT/'scripts/adb.sh'),'-s',serial,'shell']
                    subprocess.run(shell+['input','keyevent','KEYCODE_WAKEUP'],check=True,timeout=6)
                    prox=shell+['am','broadcast','-a']
                    subprocess.run(prox+['com.oculus.vrpowermanager.prox_close'],check=True,timeout=6)
                    world_scope.callback(subprocess.run,prox+['com.oculus.vrpowermanager.automation_disable'],timeout=6)
                endpoint=world_scope.enter_context(world_session(env))
            reader=world_reader(endpoint)
            manifest['input_source']='Quest Browser WebXR local-floor grip pose'
            manifest['control_input_frame']='head_relative_grip'
            focus_thread = threading.Thread(target=check_focus, daemon=True)
            focus_thread.start()
        button, stop, hand_key = ('A', 'B', 'r') if args.hand == 'right' else ('X', 'Y', 'l')
        if managed and interlock_path.exists():
            print(f'{args.channel} 运动锁定，正在读取反馈和追踪。data={folder}',flush=True)
        else:
            print(f'{"EXECUTE" if args.execute else "PREVIEW"}: {args.channel}, {args.hand}; data={folder}', flush=True)
            if args.posture_window_deg:
                print(f'关节姿态窗口：相对本场实测起点 ±{args.posture_window_deg}°，重新按键沿用同一窗口。',flush=True)
            print(f'Input source: {manifest["input_source"]}', flush=True)
            if device:
                print('Device profile: 1:1 TCP, bounded differential IK, ordinary MOVE_J at 100%.', flush=True)
            else:
                print(f'TCP radius={args.workspace_mm}mm, joint offset={math.degrees(max_joint_delta):.1f}deg; speed caps={settings.tcp_speed_mm_s:g}mm/s, {settings.joint_speed_deg_s:.3g}deg/s; hand gain={settings.translation_gain:g}; headset={settings.headset_mode}', flush=True)
            print(f'Continuous mode: fresh input follows without A/X; {stop} or Ctrl+C ends following.'
                  if args.clutch=='none' else f'Release {button} once. Hold {button} to follow; release or {stop} to HOLD.',
                  flush=True)
            if args.gripper:
                mode = (f'index trigger toggles open/closed (target speed cap {gripper_settings.speed_mm_s:g} mm/s)'
                        if toggle_gripper else 'index trigger closes proportionally')
                print(f'{args.channel} gripper: {mode}.',flush=True)
            if base_from_operator is not None:
                print('第一人称遥操：同帧手柄相对头显的位姿驱动同侧末端。',flush=True)
        clutch = FollowClutch()
        from quest_heading import RoomHeading
        heading = RoomHeading(base_from_operator, signs)
        ready_since = None
        announced_input = False
        was_pressed = False
        reference_hand = reference_tcp = None
        last_logged_sequence = -1
        last_follow_sequence = -1
        last_limit_notice = 0.
        stream_generation = None
        hand_epoch = None
        anchor_sequence = None
        can_waiting = False
        transport_paused = False
        seen_transport_gap = 0.
        transport_timing = (0., False)
        target_block_reason = None
        previous_limited_joints = ()
        previous_workspace_limited = False
        observed_boundary_reason = None
        previous_tick = time.monotonic()
        last_preview_proposal_ns = None
        submit_offset_ns = round(submit_offset_ms*1e6)
        preview_spacing_ns = round(args.preview_min_submit_ms*1e6)
        wait_event = 'arm_submit_wait' if args.execute else 'preview_submit_wait'
        cancel_event = 'arm_submit_cancelled' if args.execute else 'preview_submit_cancelled'
        def pause_follow(reason, measured, *, interrupted=True):
            nonlocal was_pressed, hold_q, previous_tick, transport_paused
            if transport_paused:
                audit('quest_input_pause_cancelled', reason=reason)
            transport_paused = False
            hold_q = envelope.hold_at(measured) if device else envelope.last.copy()
            envelope.last = hold_q.copy()
            tracking.clear()
            clutch.reset()
            was_pressed = False
            hold(reason)
            if interrupted:
                audit('follow_interrupted', reason=reason)
                print(f'HOLD {args.channel}: {reason}. Release {button}, then press to re-anchor.',flush=True)
            else:
                audit('clutch_released', reason=reason)
                print(f'HOLD {args.channel}: {reason}.',flush=True)
            previous_tick = time.monotonic()

        def pause_for_input_timing(reason, measured):
            nonlocal was_pressed, hold_q, previous_tick, transport_paused
            if transport_paused:
                return
            if not clutch.released or not (was_pressed or tracking.is_set()):
                clutch.reset()
                return
            hold_q = envelope.hold_at(measured)
            envelope.last = hold_q.copy()
            envelope.velocity = np.zeros(7)
            envelope.tcp_velocity = np.zeros(3)
            transport_paused = True
            was_pressed = False
            tracking.clear()
            hold(reason)
            audit('quest_input_paused', reason=reason)
            previous_tick = time.monotonic()

        def stop_if_input_changed(packet, issued_at, measured, stage):
            nonlocal hand_epoch
            poses, keys, _, received_at, current_generation, current_epoch = packet[:6]
            now = time.monotonic()
            age = now-received_at
            if current_generation != generation:
                change = reader.frame_context()['last_input_change']
                reason = f'Quest stream changed ({change})'
            elif not reader.visible or 'head' not in poses:
                reason = 'headset pose unavailable'
            elif hand_key not in poses:
                reason = f'{args.hand} controller not tracked'
            elif not input_is_fresh(age, True, settings.input_timeout_s):
                reason = f'Quest input timed out ({age*1000:.0f} ms)'
            elif keys.get(stop) or not keys.get(button):
                released = not keys.get(stop)
                reason = f'{button} released' if released else f'{stop} pressed'
                pause_follow(f'{reason} {stage}', measured, interrupted=False)
                hand_epoch = current_epoch
                if released:
                    clutch.sample(False, False, ready=True)
                return True
            elif current_epoch != hand_epoch:
                change = reader.frame_context(hand_key)['last_hand_change']
                reason = f'{args.hand} input interrupted ({change})'
            elif recover_transport and (packet[-1] != transport_timing or age > INPUT_GAP_S
                                        or now-issued_at > INPUT_GAP_S):
                pause_for_input_timing(f'Quest input timing {stage}', measured)
                return True
            elif not input_is_fresh(now-issued_at, True, settings.input_timeout_s):
                reason = 'Quest planning input expired'
            else:
                return False
            pause_follow(f'{reason} {stage}', measured)
            return True

        def pause_for_can(reason):
            nonlocal was_pressed, input_ready, ready_since, can_waiting, previous_tick, transport_paused
            transport_paused = False
            if feedback.snapshot().hard_failure:
                raise MotionRejected('CAN feedback lost/invalid during commit: '+reason)
            tracking.clear()
            clutch.reset()
            was_pressed = input_ready = False
            can_waiting = True
            ready_since = None
            feedback.needs_recovery = True
            feedback.recovery_since = None
            if hold_q is not None:
                envelope.last = hold_q.copy()
            if toggle_gripper:
                gripper_plan.reset(gripper_plan.last)
            hold('waiting for fresh CAN feedback', force=False)
            audit('CAN_feedback_paused', reason=reason)
            print(f'WAIT_CAN {args.channel}: {reason}; release {button} and press after recovery.',flush=True)
            previous_tick = time.monotonic()

        def discard_device_waypoint(measured, latest, elapsed, outside_lead, *, workspace_boundary=False):
            nonlocal hold_q, was_pressed, last_follow_sequence, previous_tick, last_preview_proposal_ns
            if elapsed > INPUT_GAP_S:
                if recover_transport:
                    pause_for_input_timing('control cycle expired', measured)
                else:
                    pause_follow('control cycle interrupted', measured)
                return
            hold_q = envelope.hold_at(measured)
            envelope.last = hold_q.copy()
            envelope.velocity = np.zeros(7)
            hold('discarded waypoint at software workspace' if workspace_boundary else 'discarded expired waypoint')
            # Preserve the press, discard its accumulated displacement, and
            # keep checking the same epoch.
            new_hand = head_relative_grip(latest[0], hand_key)
            device_reference.reanchor(new_hand, model.pose(hold_q))
            grip_filter.reset(new_hand, latest[6])
            last_preview_proposal_ns = None
            was_pressed = True
            last_follow_sequence = input_sequence
            previous_tick = tick
            audit('waypoint_blocked_by_workspace' if workspace_boundary else 'waypoint_expired',
                  planning_cycle_s=elapsed, feedback_lead_exceeded=bool(outside_lead),
                  quest_sequence=input_sequence, tick_ns=round(tick*1e9), planning_s=plan_s,
                  anchor_sequence=anchor_sequence, measured_ns=feedback_ns, stages=stages)

        last_console = 0.
        started = previous_tick
        sample_stamp = None
        planned_tick = None

        def wait_for_control_tick():
            nonlocal planned_tick
            now = time.monotonic()
            if not args.preview_absolute_cadence:
                quit_event.wait(max(CONTROL_MIN_WAIT_S, CONTROL_PERIOD_S - (now - tick)))
                return
            planned_tick, rebased = next_control_tick(scheduled_tick, tick, now)
            if rebased and args.timing_audit:
                audit('control_cadence_rebased', tick_ns=round(tick*1e9), next_tick_ns=round(planned_tick*1e9))
            quit_event.wait(max(0., planned_tick - time.monotonic()))

        watchdog = threading.Thread(target=watch, daemon=True)
        watchdog.start()
        while not quit_event.is_set() and (not args.duration or time.monotonic() - started < args.duration):
            if queued_preview:
                research_audit.check()
            tick = time.monotonic()
            scheduled_tick, planned_tick = planned_tick, None
            if args.timing_audit:
                schedule = {} if scheduled_tick is None else {'scheduled_tick_ns': round(scheduled_tick*1e9)}
                audit('control_tick', tick_ns=round(tick*1e9), **schedule)
            with lock:
                last_progress = tick
                observed = arm.get_joint_angles()
                status = arm.get_arm_status()
                if arm.has_comm_error():
                    raise MotionRejected('CAN transport error: ' + str(arm.get_comm_error()))
                reject_hardware_faults(require_normal=enabled_by_us)
                if status is not None and status.msg.err_code:
                    raise MotionRejected(f'controller fault: code={int(status.msg.err_code)}')
                # Drive/controller faults are never treated as transient timing gaps.
                for joint in range(1, 8):
                    drive = arm.get_driver_states(joint)
                    if drive is not None:
                        flags = drive.msg.foc_status
                        if any(bool(getattr(flags, key, False)) for key in
                               ('voltage_too_low', 'motor_overheating', 'driver_overcurrent',
                                'driver_overheating', 'collision_status', 'driver_error_status', 'stall_status')):
                            hardware_fault_latched.set()
                            raise MotionRejected(f'joint {joint} drive fault (SDK fallback)')
                if enabled_by_us and (not all(arm.get_joints_enable_status_list()) or
                                      (status is not None and int(status.msg.arm_status) != 0)):
                    hardware_fault_latched.set()
                    raise MotionRejected('enabled arm reported a drive/arm fault')
                if stopped():
                    quit_event.set()
                    break
                if fault_event.is_set():
                    raise MotionRejected('watchdog latched; restart required')
                decision = feedback.poll()
                clutch.apply_feedback(decision)
                if decision.kind == 'fault':
                    audit('CAN_feedback_latched', reason=decision.snapshot.reason, ages_s=decision.snapshot.ages_s,
                          invalid_timestamps=decision.snapshot.invalid_timestamps)
                    raise MotionRejected('CAN feedback lost/invalid (>500ms or missing): ' + decision.snapshot.reason)
                if not decision.allow_targets:
                    transport_paused = False
                    tracking.clear()
                    was_pressed = input_ready = False
                    ready_since = None
                    envelope.velocity = np.zeros(7)
                    envelope.tcp_velocity = np.zeros(3)
                    # Retain the last validated target. Never replace it with
                    # a stale observed position or continue generating targets.
                    hold('waiting for fresh CAN feedback', force=False)
                    if not can_waiting:
                        can_waiting = True
                        audit('CAN_feedback_paused', reason=decision.snapshot.reason, ages_s=decision.snapshot.ages_s)
                        print('WAIT_CAN / HOLD: ' + decision.snapshot.reason + '; release A/X, wait for recovery, then press again.', flush=True)
                    if tick - last_console > 1.:
                        print('WAIT_CAN: ' + (decision.snapshot.reason or 'checking stable recovery'), flush=True)
                        last_console = tick
                    audit('feedback_health', state=decision.kind, ages_s=decision.snapshot.ages_s)
                    previous_tick = tick
                    wait_for_control_tick()
                    continue
                if can_waiting:
                    can_waiting = False
                    was_pressed = input_ready = False
                    ready_since = None
                    audit('CAN_feedback_recovered', ages_s=decision.snapshot.ages_s)
                    print('CAN recovered. Release A/X once, then press again to follow; no automatic resume.', flush=True)
                if observed is None or status is None:
                    raise MotionRejected('SDK feedback missing despite receive timestamps')
                q = vector7(observed.msg)
                if field_check is not None and enabled_by_us and not field_check.contains(model.pose(q).translation,measured=True):
                    raise MotionRejected('measured TCP departed field test corridor; stop and hold current position')
                try:
                    grip_observed,grip_ns = gripper_sample() if args.gripper else (None,None)
                except StaleGripperFeedback as error:
                    pause_for_can(str(error))
                    continue
                try:
                    validate_observed_pose(model,envelope,q,active=enabled_by_us or not args.execute)
                    observed_boundary_reason = None
                except WorkspaceBoundary as error:
                    # Geometry validation ran first. A small servo overshoot
                    # of a software envelope must not disconnect the controller;
                    # only targets inside the same envelope can be committed.
                    observed_boundary_reason = str(error)
                joint_stamp,joint_age = feedback.sample_timing(JOINT_IDS[-1],observed.timestamp)
                feedback_ns = round(joint_stamp*1e9)
                if args.replay_test or args.return_origin:
                    transforms, buttons = reader.get_transformations_and_buttons()
                    input_sequence = reader.get_packet_sequence()
                    received = time.monotonic()
                else:
                    if not (args.monitor_only or args.hold_only):
                        packet = reader.control_packet(hand_key,timed=True,transport=True)
                        transforms, buttons, input_sequence, received, generation, epoch, room, sample_stamp, transport_timing = packet
                        if device and hand_epoch is not None and (epoch != hand_epoch or
                                                                  (not recover_transport and tick-previous_tick > .10)):
                            clutch.reset()
                            if (was_pressed or transport_paused) and generation == stream_generation and buttons.get(button):
                                change = reader.frame_context(hand_key)['last_hand_change']
                                reason = (f'{args.hand} input interrupted ({change})' if epoch != hand_epoch
                                          else 'control loop gap')
                                pause_follow(reason, q)
                            if transport_paused and generation == stream_generation:
                                audit('quest_input_pause_cancelled', reason='hand input changed')
                                transport_paused = False
                        hand_epoch = epoch
                        if heading.select(room):
                            audit('heading_space_selected',room_id=room[0],room_revision=room[1] if room[0] else None,
                                  heading_epoch=room[2] if len(room)==3 else None)
                    else:
                        transforms, buttons, input_sequence, received, generation = reader.packet()
                    if generation != stream_generation:
                        if was_pressed or transport_paused:
                            if not device and base_from_operator is None:
                                raise MotionRejected('Quest stream restarted during tracking')
                            change = reader.frame_context()['last_input_change']
                            pause_follow(f'Quest stream changed ({change})', q)
                        clutch.reset()
                        ready_since = None
                        input_ready = False
                        stream_generation = generation
                        seen_transport_gap = 0.
                        heading.stroke.reset()
                    fixed_basis = heading.basis
                if input_sequence and not getattr(reader, 'packet_sink', None) and input_sequence != last_logged_sequence:
                    audit('quest_input', sequence=input_sequence, received_ns=round(received*1e9), buttons=buttons,
                          transforms={key: value.tolist() for key, value in transforms.items()})
                    last_logged_sequence = input_sequence
                quest_age = time.monotonic() - received if received else float("inf")
                app_active = args.replay_test or args.return_origin or (focus_active and tick - focus_checked < 1.0)
                if device and not (args.monitor_only or args.hold_only):
                    app_active = reader.visible
                fresh = input_is_fresh(quest_age, app_active, settings.input_timeout_s) and hand_key in transforms
                if base_from_operator is not None:
                    fresh = fresh and 'head' in transforms
                gap_at, catching_up = transport_timing
                new_gap = gap_at != seen_transport_gap
                seen_transport_gap = gap_at
                timed_hold = recover_transport and fresh and (quest_age > INPUT_GAP_S or catching_up)
                if recover_transport and fresh and buttons.get(button) and not buttons.get(stop):
                    if timed_hold or new_gap or tick-previous_tick > INPUT_GAP_S:
                        pause_for_input_timing('Quest input delayed or control cycle expired', q)
                recording_ready = not wait_for_recording_xr or xr_motion_ready.exists()
                heading_problem = None
                if base_from_operator is not None and fixed_basis is None:
                    input_ready=False
                    if fresh:
                        heading_problem = heading.align(transforms, buttons, received)
                        fixed_basis = heading.basis
                        if fixed_basis is not None:
                            manifest['base_from_head'] = fixed_basis.tolist()
                            manifest['translation_from_head'] = heading.translation_basis.tolist()
                            manifest['heading_source'] = heading.source
                            print(f'{args.channel} 第一人称映射已就绪',flush=True)
                            audit('axes_ready', heading_source=heading.source, control_input_frame='head_relative_grip',
                                  base_from_head=fixed_basis.tolist(),translation_from_head=heading.translation_basis.tolist(),
                                  room_id=heading.room[0],room_revision=heading.room[1],
                                  heading_epoch=heading.room[2] if len(heading.room)==3 else None)
                    else:
                        heading.stroke.reset()
                if fresh and recording_ready:
                    if ready_since is None:
                        ready_since = tick
                    heading_ready = base_from_operator is None or fixed_basis is not None
                    if not input_ready and heading_ready and ((device and fixed_basis is not None) or tick-ready_since >= .5):
                        input_ready = True
                        if not announced_input:
                            print(f'Quest input ready on {args.channel}.', flush=True)
                            announced_input = True
                        audit('input_ready')
                else:
                    ready_since = None
                if not fresh:
                    if (enabled_by_us or device) and (was_pressed or transport_paused or tracking.is_set()):
                        if not device:
                            raise MotionRejected('Quest input stale during tracking: latched HOLD')
                        if not app_active or 'head' not in transforms:
                            reason = 'headset pose unavailable'
                        elif hand_key not in transforms:
                            reason = f'{args.hand} controller not tracked'
                        else:
                            reason = f'Quest input timed out ({quest_age*1000:.0f} ms)'
                        pause_follow(reason, q)
                    input_ready = False
                if args.clutch=='none' and fresh and (fixed_basis is not None or base_from_operator is None) and bool(buttons.get(stop,False)):
                    quit_event.set();audit('continuous_mode_stopped_by_button',button=stop);break
                released_for_start = not wait_for_recording_xr or not (buttons.get(button) or buttons.get(stop))
                if (args.execute and args.enable_on_start and not enabled_by_us and recording_ready
                        and input_ready and fresh and not timed_hold and released_for_start):
                    if resume_record:
                        activate_resumed_hold(resume_record)
                    else:
                        activate_current_hold()
                    previous_tick = time.monotonic()
                    continue
                if transport_paused and (not buttons.get(button) or buttons.get(stop) or not input_ready or not recording_ready):
                    pause_follow('clutch interrupted while input paused', q, interrupted=False)
                pressed = not timed_hold and not args.monitor_only and follow_requested(args.clutch,clutch,buttons,button,stop,
                                           ready=fresh and input_ready and recording_ready and app_active
                                           and (not args.execute or not wait_for_recording_xr or enabled_by_us))
                if pressed and (not device or not was_pressed or input_sequence != last_follow_sequence):
                    tracking.set()
                    hand = (head_relative_grip(transforms,hand_key) if base_from_operator is not None
                            else np.asarray(transforms[hand_key], dtype=float))
                    if hand.shape != (4, 4) or not np.isfinite(hand).all():
                        raise MotionRejected('invalid Quest transform')
                    if not was_pressed:
                        anchor_sequence = input_sequence
                        last_preview_proposal_ns = None
                        reference_hand = hand.copy()
                        if args.gripper:gripper_plan.reset(gripper_hold_target(grip_observed))
                        reference_tcp = model.pose(q)
                        if device:
                            device_reference = ClutchReference(hand, reference_tcp, fixed_basis, args.rotation, heading.translation_basis)
                            grip_filter = GripFilter(model.pin,hand,sample_stamp,settings.input_timeout_s)
                            if args.preview_grip_min_hz is not None:
                                grip_filter.MIN_HZ = args.preview_grip_min_hz
                        anchor_q = envelope.hold_at(q) if device else envelope.last.copy() if observed_boundary_reason else q.copy()
                        envelope.last, envelope.velocity = anchor_q, np.zeros(7)
                        envelope.tcp_velocity = np.zeros(3)
                        hold_q = anchor_q.copy()
                        if transport_paused:
                            # Use this measured arm/hand pair as the new origin.
                            # This sample submits neither arm nor gripper targets.
                            transport_paused = False
                            was_pressed = True
                            last_follow_sequence = input_sequence
                            previous_tick = tick
                            audit('quest_input_resumed', anchor_sequence=anchor_sequence)
                            wait_for_control_tick()
                            continue
                        if args.execute and not enabled_by_us:
                            activate_current_hold()
                            previous_tick=time.monotonic()
                            was_pressed=False
                            continue
                    # Keep the accepted local hand/TCP basis until clutch release.
                    if device:
                        try:
                            planning_hand=grip_filter.sample(hand,sample_stamp)
                        except FollowInterruption as error:
                            pause_follow(str(error),q)
                            continue
                        _, target = device_reference.targets(planning_hand)
                        ideal = fixed_target(reference_hand,hand,reference_tcp,fixed_basis,1.,args.rotation,heading.translation_basis)
                    elif fixed_basis is not None:
                        target = fixed_target(reference_hand,hand,reference_tcp,fixed_basis,settings.translation_gain,args.rotation,heading.translation_basis)
                    else:
                        target = map_translation(reference_hand, hand, reference_tcp, settings.translation_gain, args.rotation)
                    ideal_tcp = (ideal if device else target).homogeneous.tolist()
                    requested_tcp = target.homogeneous.tolist()
                    if field_mm:
                        if field_check is None:
                            guard_type=HorizontalCheck if args.commission_horizontal_mm else VerticalCheck
                            field_check=guard_type(commission_origin,base_from_operator[:,1],field_mm)
                        target=field_check.target(target)
                    target_offset = target.translation - envelope.start_pose.translation
                    target_distance = float(np.linalg.norm(target_offset))
                    if not device and target_distance > .9 * envelope.max_tcp_delta:
                        target.translation = envelope.start_pose.translation + target_offset * (.9 * envelope.max_tcp_delta / target_distance)
                    last_before_step = envelope.last.copy()
                    velocity_before_step = envelope.velocity.copy()
                    tcp_velocity_before_step = envelope.tcp_velocity.copy()
                    grip_state_before = ((gripper_plan.last,gripper_plan.velocity)
                                         if args.gripper and not device else None)
                    plan_cpu_steps = {} if args.preview_audit_mode else None
                    planning_cpu_start = time.thread_time_ns() if args.timing_audit else None
                    planning_start = time.monotonic_ns()
                    if args.replay_test or args.return_origin:
                        desired = envelope.origin.copy() if args.return_origin else model.solve(target, envelope.last)
                        command = envelope.step(desired, q, tick - previous_tick)
                        blocked = None
                    elif device:
                        try:
                            command, blocked = envelope.plan(target, q, tick-previous_tick, cpu_timing=plan_cpu_steps)
                            if envelope.limited_joints != previous_limited_joints:
                                previous_limited_joints = envelope.limited_joints
                                audit('joint_limit_projection', joints=previous_limited_joints)
                            if envelope.workspace_limited != previous_workspace_limited:
                                previous_workspace_limited = envelope.workspace_limited
                                audit('follow_workspace_limit',active=previous_workspace_limited)
                                if previous_workspace_limited:
                                    print(f'{args.channel} 软件工作区边界，停止向外位移，往回可继续跟随。',flush=True)
                        except FollowInterruption as error:
                            if args.timing_audit:
                                audit('waypoint_plan_interrupted', reason=str(error), quest_sequence=input_sequence,
                                      anchor_sequence=anchor_sequence, measured_ns=feedback_ns, q_observed=q.tolist(),
                                      q_previous=last_before_step.tolist(),
                                      feedback_lead_excess_rad=envelope.feedback_lead_excess(last_before_step,q).tolist())
                            pause_follow(str(error), q)
                            continue
                    else:
                        command, blocked = plan_live_target(envelope, target, q, tick - previous_tick)
                    if field_check is not None:
                        if not all(field_check.joint_path(model,start,command) for start in (last_before_step,q)):
                            command=last_before_step.copy()
                            envelope.last=command.copy()
                            envelope.velocity=np.zeros(7)
                            envelope.tcp_velocity=np.zeros(3)
                            blocked='field test: final joint path leaves the checked TCP corridor'
                    plan_s = (time.monotonic_ns()-planning_start)*1e-9
                    if args.timing_audit:
                        audit('plan_completed', quest_sequence=input_sequence, tick_ns=round(tick*1e9),
                              planning_start_ns=planning_start, planning_s=plan_s,
                              planning_thread_cpu_ns=time.thread_time_ns()-planning_cpu_start,
                              **({'planning_phase_cpu':plan_cpu_steps} if plan_cpu_steps is not None else {}),
                              projected=blocked==DeviceEnvelope.PROJECTED)
                    if blocked != target_block_reason:
                        target_block_reason = blocked
                        audit('target_blocked' if blocked else 'target_reachable', reason=blocked)
                        if tick-last_limit_notice >= .5:
                            print((f'TARGET_LIMIT {args.channel}: {blocked}; input remains live.' if blocked else 'Target reachable; following continues.'), flush=True)
                            last_limit_notice = tick
                    grip_trigger=trigger_value(buttons,args.hand) if args.gripper and not toggle_gripper else None
                    grip_command = None
                    if grip_trigger is not None:
                        if device:
                            grip_command = (gripper_settings.open_mm + grip_trigger *
                                            (gripper_settings.closed_mm-gripper_settings.open_mm))/1000
                        else:
                            grip_command = gripper_plan.step(grip_trigger,grip_observed,tick-previous_tick)
                    # Check fresh feedback and input after both computation and
                    # any deliberate wait. A button or tracking change wakes
                    # the reader before the phase deadline.
                    stages = {}
                    submit_deadline_ns = round(tick*1e9)+submit_offset_ns if submit_offset_ns else 0
                    if preview_spacing_ns and last_preview_proposal_ns is not None:
                        submit_deadline_ns = last_preview_proposal_ns+preview_spacing_ns
                        if args.timing_audit:
                            stages['spacing_previous_ns'] = last_preview_proposal_ns
                    waited_for_phase = submit_deadline_ns and time.monotonic_ns()<submit_deadline_ns
                    if waited_for_phase:
                        begin_ns = time.monotonic_ns()
                        if args.timing_audit:
                            audit(wait_event,quest_sequence=input_sequence,tick_ns=round(tick*1e9),
                                  phase_start_ns=begin_ns,phase_deadline_ns=submit_deadline_ns)
                        interrupted = reader.wait_for_hand_change(hand_key,hand_epoch,transport_timing,submit_deadline_ns/1e9)
                        if args.timing_audit:
                            stages.update(phase_start_ns=begin_ns,phase_ready_ns=time.monotonic_ns(),
                                          phase_interrupted=interrupted)
                    if args.timing_audit:
                        stages['feedback_start_ns'] = time.monotonic_ns()
                    commit_feedback = feedback.poll()
                    clutch.apply_feedback(commit_feedback)
                    if waited_for_phase and args.timing_audit and not commit_feedback.allow_targets:
                        audit(cancel_event,quest_sequence=input_sequence,tick_ns=round(tick*1e9),
                              reason=commit_feedback.snapshot.reason)
                    if commit_feedback.kind == 'fault':
                        audit('CAN_feedback_latched',reason=commit_feedback.snapshot.reason,
                              ages_s=commit_feedback.snapshot.ages_s,
                              invalid_timestamps=commit_feedback.snapshot.invalid_timestamps,
                              before_target_commit=True)
                        raise MotionRejected('CAN feedback lost during computation: ' + commit_feedback.snapshot.reason)
                    if not commit_feedback.allow_targets:
                        transport_paused = False
                        envelope.last, envelope.velocity = last_before_step, velocity_before_step
                        envelope.tcp_velocity=tcp_velocity_before_step
                        if grip_state_before is not None:
                            gripper_plan.last,gripper_plan.velocity=grip_state_before
                        tracking.clear()
                        was_pressed = input_ready = False
                        ready_since = None
                        can_waiting = True
                        hold('CAN feedback aged during computation')
                        audit('CAN_feedback_paused', reason=commit_feedback.snapshot.reason,
                              ages_s=commit_feedback.snapshot.ages_s, before_target_commit=True)
                        print('WAIT_CAN / HOLD: feedback aged during computation; release A/X and wait for recovery.', flush=True)
                        previous_tick = time.monotonic()
                        quit_event.wait(.002)
                        continue
                    if quit_event.is_set() or stopped():
                        break
                    if fault_event.is_set():
                        raise MotionRejected('execution watchdog latched before target commit')
                    if args.timing_audit:
                        stages['input_recheck_start_ns'] = time.monotonic_ns()
                    if not (args.replay_test or args.return_origin):
                        if device:
                            latest = reader.hand_packet(hand_key,timed=True,transport=True)
                            input_stage = 'during submission wait' if waited_for_phase else 'during planning'
                            if stop_if_input_changed(latest, received, q, input_stage):
                                if waited_for_phase and args.timing_audit:
                                    audit(cancel_event,quest_sequence=input_sequence,tick_ns=round(tick*1e9),
                                          reason='Quest input invalidated')
                                continue
                            if waited_for_phase and time.monotonic_ns()<submit_deadline_ns:
                                pause_follow('Quest input changed during submission wait',q)
                                if args.timing_audit:
                                    audit(cancel_event,quest_sequence=input_sequence,tick_ns=round(tick*1e9),
                                          reason='Quest wait invalidated before deadline')
                                continue
                        else:
                            latest_poses, latest_buttons, _, _, current_generation = reader.packet()
                            if (not input_is_fresh(time.monotonic()-received, focus_active, settings.input_timeout_s)
                                    or hand_key not in latest_poses or current_generation != generation):
                                raise MotionRejected('Quest input expired during computation')
                            if args.clutch == 'button' and (not latest_buttons.get(button) or latest_buttons.get(stop)):
                                hold_q = q.copy()
                                envelope.last = hold_q.copy()
                                envelope.velocity=np.zeros(7)
                                hold('button released during computation')
                                tracking.clear()
                                was_pressed = False
                                previous_tick = tick
                                continue
                    if args.timing_audit:
                        stages['geometry_recheck_start_ns'] = time.monotonic_ns()
                    current = arm.get_joint_angles()
                    if current is None or (not device and np.max(np.abs(vector7(current.msg) - last_before_step)) > .035):
                        raise MotionRejected('joint tracking error before target commit')
                    if device:
                        current_q = vector7(current.msg)
                        outside_lead = False
                        if not np.array_equal(current_q, q):
                            model.validate(current_q, measured=True)
                            outside_lead = envelope.outside_feedback_lead(command,current_q)
                            if outside_lead and field_check is None and time.monotonic()-tick < 2*CONTROL_PERIOD_S:
                                shortened=envelope.fit_latest_feedback(last_before_step,command,current_q,tick-previous_tick)
                                if shortened is not None:
                                    command=shortened
                                    envelope.last=command.copy()
                                    envelope.velocity=(command-last_before_step)/max(1e-9,min(tick-previous_tick,CONTROL_PERIOD_S))
                                    outside_lead=False
                                    blocked=DeviceEnvelope.PROJECTED
                                    audit('waypoint_shortened_for_feedback',quest_sequence=input_sequence)
                            if field_check is not None and not field_check.joint_path(model,current_q,command):
                                pause_follow('latest feedback outside field test corridor',current_q)
                                continue
                            if not outside_lead:
                                try:
                                    envelope._path(current_q,command,measured=True)
                                except WorkspaceBoundary:
                                    discard_device_waypoint(current_q,latest,time.monotonic()-tick,False,
                                                            workspace_boundary=True)
                                    continue
                                except MotionRejected:
                                    pause_follow('joint path from latest feedback blocked', current_q)
                                    continue
                        elapsed = time.monotonic()-tick
                        if args.timing_audit:
                            stages['expiration_check_ns'] = round((tick+elapsed)*1e9)
                        if elapsed > 2*CONTROL_PERIOD_S or outside_lead:
                            discard_device_waypoint(current_q, latest, elapsed, outside_lead)
                            continue
                    reject_hardware_faults(require_normal=enabled_by_us)
                    if args.timing_audit:
                        stages['final_fault_check_ns'] = time.monotonic_ns()
                    if args.execute:
                        if device:
                            if not feedback.snapshot().fresh:
                                pause_for_can('feedback aged before arm commit')
                                continue
                            if stop_if_input_changed(reader.hand_packet(hand_key,transport=True), received, current_q, 'before arm commit'):
                                continue
                            if fault_event.is_set():
                                raise MotionRejected('execution watchdog latched before arm commit')
                            if stopped() or quit_event.is_set():
                                break
                        send_start = time.monotonic_ns()
                        send_deadline_ns = round((tick + 2*CONTROL_PERIOD_S)*1e9) if device else None
                        try:
                            sent_ns = submit_move_j(arm,guard,command,send_deadline_ns,
                                                    stages if args.timing_audit else None)
                        except TargetStartExpired as expiry:
                            audit('arm_first_frame_cancelled', quest_sequence=input_sequence, anchor_sequence=anchor_sequence,
                                  tick_ns=round(tick*1e9), first_frame_checked_ns=expiry.checked_ns,
                                  deadline_ns=expiry.deadline_ns, stages=stages)
                            if stopped() or quit_event.is_set():
                                break
                            reject_hardware_faults(require_normal=enabled_by_us)
                            if fault_event.is_set():
                                raise MotionRejected('execution watchdog latched during MOVE_J submission')
                            observed_now = arm.get_joint_angles()
                            if not feedback.snapshot().fresh or observed_now is None:
                                pause_for_can('feedback aged before MOVE_J first frame')
                                continue
                            measured_now = model.validate(vector7(observed_now.msg),measured=True)
                            latest = reader.hand_packet(hand_key,timed=True,transport=True)
                            if stop_if_input_changed(latest,received,measured_now,'before MOVE_J first frame'):
                                continue
                            discard_device_waypoint(measured_now,latest,time.monotonic()-tick,False)
                            continue
                        # Log the arm commit even if a later gripper commit fails.
                        audit('arm_command', sent_ns=sent_ns, q_target=command.tolist(),
                              tcp=model.pose(command).homogeneous.tolist(), ideal_tcp=ideal_tcp,
                              quest_sequence=input_sequence, quest_received_ns=round(received*1e9),
                              quest_sample_s=sample_stamp,
                              anchor_sequence=anchor_sequence, requested_tcp=requested_tcp,
                              projected=blocked==DeviceEnvelope.PROJECTED,
                              blocked=None if blocked==DeviceEnvelope.PROJECTED else blocked,
                              loop_dt_s=tick-previous_tick, planning_s=plan_s, can_submit_s=(sent_ns-send_start)*1e-9,
                              input_to_commit_s=sent_ns*1e-9-received, **({'stages': stages} if stages else {}))
                        hold_q = command.copy()
                        manifest['actions_applied_to_robot'] = True
                    if args.gripper:
                        grip_seq,grip_buttons = input_sequence,buttons
                        if args.execute:
                            reject_hardware_faults(require_normal=True)
                            try:
                                grip_observed,grip_ns = gripper_sample()
                            except StaleGripperFeedback as error:
                                pause_for_can(str(error))
                                continue
                            if not feedback.snapshot().fresh:
                                pause_for_can('feedback aged before gripper commit')
                                continue
                            if device:
                                grip_packet = reader.hand_packet(hand_key,transport=True)
                                _, grip_buttons, grip_seq, grip_time, _, _, _ = grip_packet
                                if stop_if_input_changed(grip_packet, grip_time, current_q, 'before gripper commit'):
                                    continue
                                if not toggle_gripper:
                                    grip_trigger = trigger_value(grip_buttons,args.hand)
                                    grip_command = (gripper_settings.open_mm + grip_trigger *
                                                    (gripper_settings.closed_mm-gripper_settings.open_mm))/1000
                        if toggle_gripper:
                            grip_trigger = trigger_value(grip_buttons,args.hand)
                            grip_command = gripper_plan.step(grip_trigger,gripper_hold_target(grip_observed),
                                                             tick-previous_tick)
                        if args.execute:
                            with guard.scope('gripper',width=grip_command):
                                effector.move_gripper_m(grip_command,gripper_settings.force_n)
                            gripper_commands_sent=True
                            manifest['actions_applied_to_gripper']=True
                        gripper_hold_width=grip_command
                        audit('gripper_target' if args.execute else 'proposed_gripper_target',
                              width_m=grip_command,width_observed_m=grip_observed,trigger=grip_trigger,
                              force_N=gripper_settings.force_n,quest_sequence=grip_seq,buttons=grip_buttons,
                              **({'target_width_m':gripper_plan.target} if toggle_gripper else {}))
                    accepted_ns = audit('target' if args.execute else 'proposed_target', q_observed=q.tolist(),
                          q_target=command.tolist(), buttons=buttons, quest=transforms[hand_key].tolist(),control_hand=hand.tolist(),
                          anchor_sequence=anchor_sequence,quest_sequence=input_sequence,quest_sample_s=sample_stamp,ideal_tcp=ideal_tcp,
                          tcp=model.pose(command).homogeneous.tolist(),requested_tcp=requested_tcp,
                          projected=blocked==DeviceEnvelope.PROJECTED,
                          blocked=None if blocked==DeviceEnvelope.PROJECTED else blocked,
                          CAN_feedback_ages_at_commit_s=commit_feedback.snapshot.ages_s,
                          loop_dt_s=tick-previous_tick, planning_s=plan_s,
                          computation_duration_s=time.monotonic()-tick, **({'stages': stages} if stages else {}))
                    if preview_spacing_ns:
                        last_preview_proposal_ns = accepted_ns
                    hold_q = command.copy()
                    last_follow_sequence = input_sequence
                    if device and not field_mm and (blocked or device_reference.projected):
                        device_reference.commit(planning_hand,target,model.pose(command),bool(blocked))
                elif not pressed:
                    tracking.clear()
                    if was_pressed:
                        hold_q = envelope.hold_at(q) if device else envelope.last.copy() if observed_boundary_reason else q.copy()
                        envelope.last, envelope.velocity = hold_q.copy(), np.zeros(7)
                        envelope.tcp_velocity = np.zeros(3)
                        hold('button released/stop pressed')
                        print(f'HOLD {args.channel}: position control remains enabled; no automatic disable.', flush=True)
                    elif enabled_by_us:
                        hold('holding', force=False)
                was_pressed = bool(pressed)
                previous_tick = tick
                delta_q=q-origin
                most_changed=int(np.argmax(abs(delta_q)))
                change_deg=math.degrees(delta_q[most_changed])
                if tick - last_console > 1.:
                    delta_mm = float(np.linalg.norm(model.pose(q).translation - model.pose(origin).translation) * 1000)
                    state = ('FOLLOW' if was_pressed else 'WAIT_QUEST_TIMING' if transport_paused else 'WAIT_HEADING' if heading_problem else 'WAIT_INPUT' if not input_ready else 'WAIT_ENABLE' if args.execute and not enabled_by_us else 'WAIT_RELEASE' if args.clutch=='button' and not clutch.released else 'HOLD')
                    gate_label=f'AUTO={int(was_pressed)}' if args.clutch=='none' else f'{button}={int(bool(buttons.get(button,False)))}'
                    print(f'{state} {args.channel} {gate_label} '
                          f'age={quest_age:.3f}s offset_from_start=J{most_changed+1} {change_deg:+.1f}deg/{delta_mm:.1f}mm'
                          + (' 关节边界 '+', '.join(envelope.limited_joints) if device and was_pressed and envelope.limited_joints else ''), flush=True)
                    if not input_ready and not (args.replay_test or args.return_origin or args.monitor_only):
                        stream = reader.get_stream_status(hand_key)
                        head_problem = stream.get('head_tracking_problem')
                        if not stream['packet_sequence']:
                            reason = 'NO_POSE_PACKETS'
                        elif not input_is_fresh(quest_age, True, settings.input_timeout_s):
                            reason = 'POSE_STALE'
                        elif head_problem == 'emulated_position':
                            reason = 'Quest 仅有方向追踪（3DoF），头显位置无效'
                        elif head_problem == 'transport_ack':
                            reason = 'Quest 连接确认已过期'
                        elif not app_active:
                            reason = 'XR_HIDDEN_OR_STALE'
                        elif 'head' not in transforms:
                            reason = '头显位置未追踪'
                        elif hand_key not in transforms:
                            reason = f'{args.hand} controller not tracked'
                        else:
                            reason = heading_problem or '等待输入稳定 0.50 秒'
                        print(f"INPUT_DIAG {args.channel}: {reason}, tracked={list(transforms)} packets={stream['packet_sequence']} last_change={stream['last_input_change']} hand_change={stream['last_hand_change']} stream_error={stream['stream_error']}", flush=True)
                        audit('input_diagnostic', reason=reason, **stream)
                    last_console = tick
                audit('feedback', q=q.tolist(), measured_ns=feedback_ns, tcp=model.pose(q).homogeneous.tolist(), enabled=arm.get_joints_enable_status_list(),
                      largest_joint_change=dict(joint=most_changed+1,degrees=change_deg),
                      limited_joints=envelope.limited_joints if device and was_pressed else (),
                      quest_fresh=fresh, quest_age_s=quest_age if math.isfinite(quest_age) else None,
                      quest_sequence=input_sequence, app_active=app_active, pressed=was_pressed,
                      quest_timing_paused=transport_paused,
                      CAN_feedback_ages_s=decision.snapshot.ages_s,
                      SDK_joint_age_s=joint_age, SDK_status_age_s=feedback.sample_timing(STATUS_ID,status.timestamp)[1],
                      gripper_width_m=grip_observed, gripper_measured_ns=grip_ns)
            wait_for_control_tick()
    except Exception as error:
        if parent_pid:
            if managed and not session_ended():
                latch_interlock(folder.parent,args.channel,str(error))
            else:
                (folder.parent/'stop').touch()
        manifest['error'] = str(error)
        audit('fault', error=str(error))
        print(f'FAULT / HOLD {args.channel}:', error, flush=True)
    finally:
        quit_event.set()
        if 'exit_signal' in manifest:
            audit('shutdown_requested',signal=manifest['exit_signal'])
        if watchdog is not None:
            watchdog.join(timeout=1)
        if enabled_by_us:
            with lock:
                try:
                    observed = arm.get_joint_angles()
                    if observed is not None and feedback is not None and feedback.snapshot().fresh:
                        current_hold = vector7(observed.msg).copy()
                        try:
                            if device:
                                current_hold = envelope.hold_at(current_hold)
                            else:
                                envelope.check(current_hold)
                            if device or np.max(np.abs(current_hold - envelope.last)) <= .035:
                                hold_q = current_hold
                        except MotionRejected:
                            pass
                    hold('exit: retain enabled position control')
                    if hold_q is not None and not hardware_fault_latched.is_set() and not driver_faults.faulted and not gripper_faults.faulted:
                        manifest['final_hold_joints_rad'] = hold_q.tolist()
                except Exception as error:
                    audit('hold_failed', error=str(error))
            if hardware_fault_latched.is_set() or driver_faults.faulted or (args.gripper and gripper_faults.faulted):
                print(f'{args.channel} hardware fault: no further position frames; firmware protection retained. '
                      'Arm may remain ENABLED. Keep clear; do not clear/reset/disable to resume.', flush=True)
            else:
                print(f'{args.channel} controller left ENABLED at last HOLD target. '
                      'Do not remove support or cut power to park.', flush=True)
        if managed and interlock_path.exists() and not session_ended() and not exit_requested.is_set():
            # Motion control and the watchdog have finished. Keep only the SDK
            # receiver and room stream alive until the operator ends the session.
            manifest['motion_inhibited']=read_interlock(folder.parent)
            audit('motion_inhibited', **manifest['motion_inhibited'])
            if arm is not None:
                arm.get_context().get_comm().send=passive_guard
            if reader is None and not args.monitor_only:
                endpoint=os.environ.get('QUEST_WORLD_ENDPOINT')
                if endpoint or recording_endpoint_file:
                    reader=world_reader(endpoint)
            if arm is not None and model is None:
                try:model=Model()
                except (OSError,ValueError,RuntimeError,ImportError) as error:
                    audit('observation_unavailable',reason=str(error))
            previous_error=None
            while not session_ended() and not exit_requested.wait(.02):
                if arm is None or model is None:continue
                try:
                    observed=arm.get_joint_angles()
                    if observed is None or not feedback.snapshot().fresh:continue
                    q=vector7(observed.msg)
                    stamp,age=feedback.sample_timing(JOINT_IDS[-1],observed.timestamp)
                    if not 0<=age<SOFT_LIMITS[JOINT_IDS[-1]]:continue
                    width=width_ns=None
                    if effector is not None:
                        try:width,width_ns=gripper_sample()
                        except ValueError:pass
                    audit('feedback',q=q.tolist(),measured_ns=round(stamp*1e9),
                          tcp=model.pose(q).homogeneous.tolist(),enabled=arm.get_joints_enable_status_list(),
                          pressed=False,gripper_width_m=width,gripper_measured_ns=width_ns,motion_inhibited=True)
                    previous_error=None
                except (OSError,RuntimeError,ValueError) as observation_error:
                    message=str(observation_error)
                    if message!=previous_error:audit('observation_unavailable',reason=message)
                    previous_error=message
        if reader is not None:
            reader.stop()
        if world_scope is not None:
            world_scope.close()
        if focus_thread is not None:
            focus_thread.join(timeout=.5)
        if arm is not None:
            manifest['final_enabled_feedback'] = arm.get_joints_enable_status_list()
            if args.gripper and effector is not None:
                gs=effector.get_gripper_status()
                manifest['final_gripper_width_m']=None if gs is None else gs.msg.value
            arm.disconnect()
        manifest['enabled_by_this_session'] = enabled_by_us
        if not args.execute and arm is not None:
            manifest['preview_frames_sent'] = list(passive_guard.sent)
        if model is not None and model.clearance_reuse is not None:
            manifest['clearance_reuse'] = model.clearance_reuse.statistics()
        if research_audit is None:
            log.close()
        elif audit_error := research_audit.close():
            manifest['research_audit_error'] = audit_error
            if not manifest.get('error'):
                manifest['error'] = f'research audit failed: {audit_error}'
        manifest['finished_utc'] = datetime.now(timezone.utc).isoformat()
        (folder/'manifest.json').write_text(json.dumps(manifest, indent=2) + '\n')
        if audit_timings is not None:
            with (folder/'audit_timing.json').open('x') as profile:
                json.dump({'columns': ('event','sequence','thread_id','entered_ns','stamp_ns','encoded_ns','written_ns',
                                       'thread_cpu_ns'), 'events': audit_timings}, profile)
        if raw_log is not None:
            raw_log.close()
    return 1 if manifest.get('error') else 0


if __name__ == '__main__':
    raise SystemExit(main())
