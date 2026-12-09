#!/usr/bin/env python3
"""Replay marked Quest clutch segments through the NERO planner without CAN or ADB."""

import argparse
from bisect import bisect_right
from collections import OrderedDict, deque
import hashlib
from importlib.metadata import PackageNotFoundError, version
import json
import math
from pathlib import Path
import time

import numpy as np
from scipy.signal import savgol_filter
from scipy.spatial.transform import Rotation

from nero_safe_teleop import (ClutchReference, CollisionClearanceReuse, CONTROL_PERIOD_S,
                              DEVICE_FOLLOW_LIMIT_CENTERING_GAIN, DEVICE_FOLLOW_LIMIT_ROTATION_SCALE,
                              DeviceEnvelope, GripFilter, Model, MotionRejected, TaskRampEnvelope,
                              fixed_target, head_relative_grip, vector7)
from quest_timing_report import intervals_ms, percentiles, read_rows
from quest_world import INPUT_GAP_S


ARMS = {'can1': ('l', 'X', 'Y'), 'can0': ('r', 'A', 'B')}
CANDIDATES = {
    'current': {'ik_iterations': 3, 'playout_s': 0.},
    'one-iteration': {'ik_iterations': 1, 'playout_s': 0.},
    'timestamp-20ms': {'ik_iterations': 3, 'playout_s': .020},
    'jerk-ramp-80': {'ik_iterations': 3, 'playout_s': 0., 'joint_jerk_rad_s3': 80.},
}
SEARCH_CANDIDATES = {
    'two-iterations': {'ik_iterations': 2, 'playout_s': 0.},
    'exact-collision-cache': {'ik_iterations': 3, 'playout_s': 0., 'exact_collision_cache': True},
    'adaptive-ik-0.5deg': {'ik_iterations': 2, 'playout_s': 0., 'third_iteration_error_deg': .5},
    'adaptive-ik-1.5deg': {'ik_iterations': 2, 'playout_s': 0., 'third_iteration_error_deg': 1.5},
    'timestamp-5ms': {'ik_iterations': 3, 'playout_s': .005},
    'timestamp-10ms': {'ik_iterations': 3, 'playout_s': .010},
    'grip-4hz': {'ik_iterations': 3, 'playout_s': 0., 'grip_min_hz': 4.},
    'grip-8hz': {'ik_iterations': 3, 'playout_s': 0., 'grip_min_hz': 8.},
    'grip-10hz': {'ik_iterations': 3, 'playout_s': 0., 'grip_min_hz': 10.},
    'grip-decay-2hz': {'ik_iterations': 3, 'playout_s': 0., 'grip_speed_decay_hz': 2.},
    'grip-decay-1hz': {'ik_iterations': 3, 'playout_s': 0., 'grip_speed_decay_hz': 1.},
    'jerk-ramp-120': {'ik_iterations': 3, 'playout_s': 0., 'joint_jerk_rad_s3': 120.},
    'jerk-ramp-180': {'ik_iterations': 3, 'playout_s': 0., 'joint_jerk_rad_s3': 180.},
    'projection-ease-1mm': {'ik_iterations': 3, 'playout_s': 0., 'return_softening': (.001,.025)},
    'projection-ease-3mm': {'ik_iterations': 3, 'playout_s': 0., 'return_softening': (.003,.060)},
    'feedback-taper-70': {'ik_iterations': 3, 'playout_s': 0., 'feedback_lead_taper': .70},
    'feedback-taper-85': {'ik_iterations': 3, 'playout_s': 0., 'feedback_lead_taper': .85},
    'joint-margin-8deg': {'ik_iterations': 3, 'playout_s': 0., 'soft_joint_margin_deg': 8.},
    'joint-margin-16deg': {'ik_iterations': 3, 'playout_s': 0., 'soft_joint_margin_deg': 16.},
    'mixed-rotation-80': {'ik_iterations': 3, 'playout_s': 0., 'mixed_rotation_scale': .8},
    'mixed-rotation-60': {'ik_iterations': 3, 'playout_s': 0., 'mixed_rotation_scale': .6},
    'synchronized-task-step': {'ik_iterations': 3, 'playout_s': 0., 'synchronized_task_step': True},
    'directional-return': {'ik_iterations': 3, 'playout_s': 0., 'directional_return': 1.},
    'directional-return-25': {'ik_iterations': 3, 'playout_s': 0., 'directional_return': .25},
    'directional-return-50': {'ik_iterations': 3, 'playout_s': 0., 'directional_return': .50},
    'separate-projection': {'ik_iterations': 3, 'playout_s': 0., 'separate_projection': True},
    'directional-separate': {'ik_iterations': 3, 'playout_s': 0., 'directional_return': 1., 'separate_projection': True},
    'carry-projected-2mm': {'ik_iterations': 3, 'playout_s': 0., 'projection_carry': (.002, .012)},
    'carry-projected-5mm': {'ik_iterations': 3, 'playout_s': 0., 'projection_carry': (.005, .025)},
    'native-grip-filter': {'ik_iterations': 3, 'playout_s': 0., 'native_grip': True},
    'native-linear-grip-filter': {'ik_iterations': 3, 'playout_s': 0., 'native_grip': True, 'linear_grip': True},
    'grip-signed-speed': {'ik_iterations': 3, 'playout_s': 0., 'signed_grip_velocity': True},
    'grip-signed-speed-4hz': {'ik_iterations': 3, 'playout_s': 0., 'signed_grip_velocity': True,
                             'grip_min_hz': 4.},
    'grip-signed-wrist-4hz': {'ik_iterations': 3, 'playout_s': 0., 'signed_grip_velocity': (False,True),
                             'grip_min_hz': (6.,4.)},
    'grip-signed-wrist-5hz': {'ik_iterations': 3, 'playout_s': 0., 'signed_grip_velocity': (False,True),
                             'grip_min_hz': (6.,5.)},
    'grip-signed-advance-3ms': {'ik_iterations': 3, 'playout_s': 0., 'signed_grip_velocity': True,
                               'grip_advance_s': .003},
    'grip-signed-advance-6ms': {'ik_iterations': 3, 'playout_s': 0., 'signed_grip_velocity': True,
                               'grip_advance_s': .006},
    'grip-exponential': {'ik_iterations': 3, 'playout_s': 0., 'exact_grip_gain': True},
    'grip-signed-exponential': {'ik_iterations': 3, 'playout_s': 0., 'signed_grip_velocity': True,
                                'exact_grip_gain': True},
    'native-grip-signed-exponential': {'ik_iterations': 3, 'playout_s': 0., 'signed_grip_velocity': True,
                                       'exact_grip_gain': True, 'native_grip': True},
    'task-ramp-025': {'ik_iterations': 3, 'playout_s': 0., 'task_ramp_damping': .025},
    'task-ramp-075': {'ik_iterations': 3, 'playout_s': 0., 'task_ramp_damping': .075},
    'task-ramp-blend-25': {'ik_iterations': 3, 'playout_s': 0., 'task_ramp_damping': .025, 'task_ramp_blend': .25},
    'task-ramp-blend-50': {'ik_iterations': 3, 'playout_s': 0., 'task_ramp_damping': .025, 'task_ramp_blend': .50},
    'task-ramp-separate-errors': {'ik_iterations': 3, 'playout_s': 0., 'task_ramp_damping': .025,
                                  'task_ramp_separate_errors': True},
    'direction-ramp-30': {'ik_iterations': 3, 'playout_s': 0., 'direction_ramp_blend': .30},
    'direction-ramp-70': {'ik_iterations': 3, 'playout_s': 0., 'direction_ramp_blend': .70},
    'direction-ramp-guard-30': {'ik_iterations': 3, 'playout_s': 0., 'direction_ramp_blend': .30,
                                'direction_ramp_guard': True},
    'direction-ramp-guard-70': {'ik_iterations': 3, 'playout_s': 0., 'direction_ramp_blend': .70,
                                'direction_ramp_guard': True},
    'direction-ramp-mixed-30': {'ik_iterations': 3, 'playout_s': 0., 'direction_ramp_blend': .30,
                                'direction_ramp_guard': True, 'direction_ramp_mixed': True},
    'direction-ramp-mixed-70': {'ik_iterations': 3, 'playout_s': 0., 'direction_ramp_blend': .70,
                                'direction_ramp_guard': True, 'direction_ramp_mixed': True},
}
POSTURE_CANDIDATES = {
    'posture-gain-1.5': {'ik_iterations': 3, 'playout_s': 0., 'posture_gain': 1.5},
    'posture-gain-3': {'ik_iterations': 3, 'playout_s': 0., 'posture_gain': 3.},
    'posture-excursion-20deg': {'ik_iterations': 3, 'playout_s': 0., 'excursion_deg': 20.},
    'posture-excursion-8deg': {'ik_iterations': 3, 'playout_s': 0., 'excursion_deg': 8.},
    'posture-gain-1.5-excursion-8deg': {'ik_iterations': 3, 'playout_s': 0., 'posture_gain': 1.5, 'excursion_deg': 8.},
}
RUCKIG_CANDIDATES = {
    'ruckig-rest-80': {'ik_iterations': 3, 'playout_s': 0., 'ruckig_jerk_rad_s3': 80.},
    'ruckig-moving-80': {'ik_iterations': 3, 'playout_s': 0., 'ruckig_jerk_rad_s3': 80., 'terminal_velocity': True},
    'ruckig-moving-180': {'ik_iterations': 3, 'playout_s': 0., 'ruckig_jerk_rad_s3': 180., 'terminal_velocity': True},
    'ruckig-blend-05': {'ik_iterations': 3, 'playout_s': 0., 'ruckig_jerk_rad_s3': 80., 'ruckig_blend': .05},
    'ruckig-blend-10': {'ik_iterations': 3, 'playout_s': 0., 'ruckig_jerk_rad_s3': 80., 'ruckig_blend': .10},
    'ruckig-blend-20': {'ik_iterations': 3, 'playout_s': 0., 'ruckig_jerk_rad_s3': 80., 'ruckig_blend': .20},
    'ruckig-blend-40': {'ik_iterations': 3, 'playout_s': 0., 'ruckig_jerk_rad_s3': 80., 'ruckig_blend': .40},
}
GRID_CANDIDATES = {**CANDIDATES, **SEARCH_CANDIDATES, **POSTURE_CANDIDATES}
VARIANTS = {**GRID_CANDIDATES, **RUCKIG_CANDIDATES,
            'limit-aware-translation': {'ik_iterations': 3, 'playout_s': 0.,
                                        'limit_rotation_scale': DEVICE_FOLLOW_LIMIT_ROTATION_SCALE,
                                        'limit_centering_gain': DEVICE_FOLLOW_LIMIT_CENTERING_GAIN},
            'certified-adjacent-clearance': {'ik_iterations': 3, 'playout_s': 0., 'certified_adjacent_clearance': True},
            'reused-clearance': {'ik_iterations': 3, 'playout_s': 0., 'certified_adjacent_clearance': True,
                                 'clearance_reuse': 'hold'},
            'hold-clearance-only': {'ik_iterations': 3, 'playout_s': 0., 'clearance_reuse': 'hold'},
            'rolling-clearance': {'ik_iterations': 3, 'playout_s': 0., 'certified_adjacent_clearance': True,
                                   'clearance_reuse': 'rolling'}}
PERIOD_NS = round(CONTROL_PERIOD_S*1e9)


class ProjectionCarryReference(ClutchReference):
    """Allow a small amount of clipped motion to continue into a same-direction sample."""

    def __init__(self, *args, carry_limits, **kwargs):
        super().__init__(*args, **kwargs)
        self.carry_limits = carry_limits
        self.previous_hand = self.hand
        self.translation_debt = np.zeros(3)
        self.rotation_debt = np.zeros(3)
        self.step = np.zeros(3)
        self.turn = np.zeros(3)
        self.applied_carry = np.zeros(2)

    @staticmethod
    def along(step, residual, limit):
        distance = np.linalg.norm(step)
        if distance<1e-12:
            return np.zeros(3)
        direction = step/distance
        return direction*np.clip(residual@direction,0.,limit)

    def targets(self, hand):
        ideal, target = super().targets(hand)
        position_map = self.basis if self.translation_basis is None else self.translation_basis
        self.step = position_map@(hand[:3,3]-self.previous_hand[:3,3])
        if self.rotate:
            step_r = self.basis@hand[:3,:3]@self.previous_hand[:3,:3].T@self.basis.T
            self.turn = Rotation.from_matrix(step_r).as_rotvec()
        shift = self.along(self.step,self.translation_debt,.35*np.linalg.norm(self.step))
        turn = self.along(self.turn,self.rotation_debt,.35*np.linalg.norm(self.turn))
        self.applied_carry = np.array([np.linalg.norm(shift),np.linalg.norm(turn)])
        if np.any(self.applied_carry):
            target = target.copy()
            target.translation = target.translation+shift
            target.rotation = Rotation.from_rotvec(turn).as_matrix()@target.rotation
        return ideal,target

    def commit(self,hand,target,accepted_tcp,limited,*,recoverable=False):
        super().commit(hand,target,accepted_tcp,limited)
        self.previous_hand = hand.copy()
        self.translation_debt.fill(0.)
        self.rotation_debt.fill(0.)
        if not (limited and recoverable):
            return
        shift = target.translation-accepted_tcp.translation
        self.translation_debt = self.along(self.step,shift,self.carry_limits[0])
        if self.rotate:
            turn = Rotation.from_matrix(target.rotation@accepted_tcp.rotation.T).as_rotvec()
            self.rotation_debt = self.along(self.turn,turn,self.carry_limits[1])


class AdaptiveIKEnvelope(DeviceEnvelope):
    """Use a third iteration when the current waypoint has appreciable rotation error."""

    def __init__(self, *args, rotation_error_deg, **kwargs):
        super().__init__(*args, **kwargs)
        self.rotation_error_rad = np.deg2rad(rotation_error_deg)

    def plan(self, target, observed, dt):
        rotation = self.model.pose(self.last).rotation
        error = self.model.pin.log3(rotation.T@target.rotation)
        self.IK_ITERATIONS = 3 if np.linalg.norm(error)>self.rotation_error_rad else 2
        return super().plan(target, observed, dt)


class GripDecayFilter(GripFilter):
    """Keep bandwidth briefly after slowing down, without predicting hand position."""

    def __init__(self, *args, decay_hz, **kwargs):
        super().__init__(*args, **kwargs)
        self.decay_hz = decay_hz

    def sample(self, hand, stamp):
        dt = stamp-self.stamp
        if 0<dt<=self.max_gap:
            translation = np.linalg.norm(hand[:3,3]-self.raw[:3,3])
            rotation = np.linalg.norm(self.pin.log3(self.raw[:3,:3].T@hand[:3,:3]))
            speed = np.array([translation,rotation])/dt
            self.SPEED_HZ = np.where(speed<self.speed,self.decay_hz,GripFilter.SPEED_HZ)
        return super().sample(hand,stamp)


class LinearFrameGripFilter(GripFilter):
    """Integrate an arrived frame interval with a linearly varying input."""

    def sample(self,hand,stamp):
        dt = stamp-self.stamp
        if not 0.<dt<=self.max_gap:
            return super().sample(hand,stamp)
        pin = self.pin
        displacement = hand[:3,3]-self.raw[:3,3]
        rotation = pin.log3(self.raw[:3,:3].T@hand[:3,:3])
        self.speed += self.weight(self.SPEED_HZ,dt)*(
            np.array([np.linalg.norm(displacement),np.linalg.norm(rotation)])/dt-self.speed)
        hz = np.minimum(self.MAX_HZ,self.MIN_HZ+self.speed*[self.POSITION_BETA,self.ROTATION_BETA])
        interval = 2*np.pi*hz*dt
        gain = -np.expm1(-interval)
        # The later endpoint contributes 1 - gain / interval. For very
        # short intervals, its Taylor limit avoids cancellation.
        later = np.where(interval<1e-4,interval*(.5-interval/6.),1.-gain/interval)
        result = self.filtered.copy()
        result[:3,3] += gain[0]*(self.raw[:3,3]-result[:3,3])+later[0]*displacement
        effective = self.raw[:3,:3]@pin.exp3((later[1]/gain[1])*rotation)
        result[:3,:3] = result[:3,:3]@pin.exp3(gain[1]*pin.log3(result[:3,:3].T@effective))
        self.raw,self.filtered,self.stamp = hand.copy(),result,stamp
        return result


class TimestampGripFilter(GripFilter):
    """Compare signed velocity bandwidth and an exact causal first-order gain."""

    def __init__(self, *args, signed_velocity, exact_gain, advance_s=0., **kwargs):
        self.signed_velocity = np.broadcast_to(signed_velocity, (2,))
        self.exact_gain = exact_gain
        self.advance_s = advance_s
        super().__init__(*args, **kwargs)

    def reset(self, hand, stamp):
        super().reset(hand, stamp)
        self.velocity = np.zeros((2, 3))

    def sample(self, hand, stamp):
        dt = stamp-self.stamp
        if not 0. < dt <= self.max_gap:
            return super().sample(hand, stamp)
        translation = hand[:3, 3]-self.raw[:3, 3]
        # A fixed basis permits signed angular velocities from different
        # controller orientations to cancel during a reversal.
        rotation = self.pin.log3(hand[:3, :3] @ self.raw[:3, :3].T)
        rate = np.stack((translation, rotation))/dt
        derivative_weight = self.weight(self.SPEED_HZ, dt)
        self.velocity += derivative_weight*(rate-self.velocity)
        unsigned = self.speed + derivative_weight*(np.linalg.norm(rate, axis=1)-self.speed)
        self.speed = np.where(self.signed_velocity, np.linalg.norm(self.velocity, axis=1), unsigned)
        hz = np.minimum(self.MAX_HZ, self.MIN_HZ+self.speed*[self.POSITION_BETA, self.ROTATION_BETA])
        gain = -np.expm1(-2.*np.pi*hz*dt) if self.exact_gain else self.weight(hz, dt)
        result = self.filtered.copy()
        displacement = hand[:3, 3]-result[:3, 3]
        residual = self.pin.log3(result[:3, :3].T @ hand[:3, :3])
        if self.advance_s:
            # Only accelerate toward the received pose while instantaneous and
            # filtered velocities agree. A stationary or reversed sample gets
            # no extra motion. Fold the advance into the filter state itself.
            error = np.stack((displacement,result[:3, :3] @ residual))
            magnitude = np.linalg.norm(error, axis=1)
            direction = np.divide(error,magnitude[:,None],out=np.zeros_like(error),
                                  where=magnitude[:,None]>1e-12)
            toward = np.minimum(np.sum(rate*direction, axis=1),np.sum(self.velocity*direction, axis=1))
            step = np.maximum(toward,0.)*self.advance_s
            gain += np.minimum(np.divide(step,magnitude,out=np.zeros(2),where=magnitude>1e-12),
                               .35*(1.-gain))
        result[:3, 3] += gain[0]*displacement
        result[:3, :3] = result[:3, :3] @ self.pin.exp3(gain[1]*residual)
        self.raw, self.filtered, self.stamp = hand.copy(), result, stamp
        return result


class DirectionRampEnvelope(DeviceEnvelope):
    """Reduce sideways TCP motion introduced by a per-axis joint ramp."""

    def __init__(self, *args, blend, guard, mixed_only=False, **kwargs):
        super().__init__(*args, **kwargs)
        self.blend = blend
        self.guard = guard
        self.mixed_only = mixed_only
        self.mixed_active = False
        self.previous_reference = None
        self.previous_twist = np.zeros((2, 3))

    def observe_reference(self, pose):
        if not self.mixed_only:
            return
        if self.previous_reference is not None:
            before = self.previous_reference
            linear = (pose.translation-before.translation) / CONTROL_PERIOD_S
            angular = self.model.pin.log3(pose.rotation @ before.rotation.T) / CONTROL_PERIOD_S
            twist = np.stack((linear, angular))
            rates = np.linalg.norm(twist, axis=1)
            previous_rates = np.linalg.norm(self.previous_twist, axis=1)
            thresholds = [.035, np.deg2rad(20.)]
            agreement = np.einsum('ij,ij->i', self.previous_twist, twist)
            self.mixed_active = bool(np.all(rates >= thresholds) and np.all(previous_rates >= thresholds)
                                     and np.all(agreement >= .8*rates*previous_rates))
            self.previous_twist = twist
        self.previous_reference = pose.copy()

    def ramp_velocity(self, travel, interval):
        requested = travel / interval
        lower, upper = np.minimum(requested, 0.), np.maximum(requested, 0.)
        capacity = self.model.joint_acc * interval
        low = np.clip(self.velocity-capacity, lower, upper)
        high = np.clip(self.velocity+capacity, lower, upper)
        ordinary = np.clip(requested, low, high)
        free = high-low > 1e-10
        if ((self.mixed_only and not self.mixed_active) or not np.any(free)
                or np.array_equal(ordinary, requested)):
            return ordinary

        pin = self.model.pin
        jacobian = pin.computeFrameJacobian(self.model.model, self.model.data, self.last, self.model.frame,
                                           pin.ReferenceFrame.LOCAL).copy()
        jacobian[3:] *= np.linalg.norm(self.model.tool.translation)
        desired = (jacobian @ requested).reshape(2, 3)
        actual = (jacobian @ ordinary).reshape(2, 3)
        norm_squared = np.einsum('ij,ij->i', desired, desired)
        along = np.einsum('ij,ij->i', desired, actual)
        progress = np.clip(np.divide(along, norm_squared, out=np.zeros(2), where=norm_squared>1e-16), 0., 1.)
        reference = (desired*progress[:, None]).ravel()
        damping = .025
        system = np.vstack((jacobian[:, free], damping*np.eye(int(free.sum()))))
        target = np.r_[reference-jacobian[:, ~free] @ ordinary[~free], damping*ordinary[free]]
        result = self.box_solve(system, target, bounds=(low[free], high[free]), method='bvls')
        if result.success:
            change = np.clip(result.x, low[free], high[free])-ordinary[free]
            blend = self.blend
            if self.guard:
                # A smaller sideways component is useful only if it preserves
                # the local translation and rotation residuals separately.
                effect = (jacobian[:, free] @ change).reshape(2, 3)
                squared = np.einsum('ij,ij->i', effect, effect)
                linear = 2.*np.einsum('ij,ij->i', actual-desired, effect)
                limits = np.divide(-linear, squared, out=np.full(2, np.inf), where=squared>1e-20)
                blend = np.clip(limits.min(), 0., blend)
            ordinary[free] += blend*change
        return ordinary


class JerkRampEnvelope(DeviceEnvelope):
    """Offline candidate. The existing waypoint and safety clamps still take priority."""

    def __init__(self,*args,jerk,**kwargs):
        super().__init__(*args,**kwargs)
        self.acceleration = np.zeros(7)
        self.jerk = jerk

    def ramp_velocity(self,travel,interval):
        baseline_velocity = super().ramp_velocity(travel,interval)
        desired = (baseline_velocity-self.velocity)/interval
        limit = self.jerk*interval
        applied = self.acceleration+np.clip(desired-self.acceleration,-limit,limit)
        return self.velocity+applied*interval

    def plan(self,target,observed,dt):
        previous_v = self.velocity.copy()
        command,blocked = super().plan(target,observed,dt)
        self.acceleration = (self.velocity-previous_v)/min(dt,CONTROL_PERIOD_S)
        # Replan from the accepted waypoint after the no-coast/path clamps.
        self.acceleration = np.clip(self.acceleration,-self.model.joint_acc,self.model.joint_acc)
        return command,blocked


class RuckigEnvelope(DeviceEnvelope):
    """Exercise the state-to-state solver at 50 Hz inside the existing offline envelope."""

    def __init__(self, *args, jerk, terminal_velocity, blend, **kwargs):
        from ruckig import InputParameter, OutputParameter, Ruckig

        super().__init__(*args, **kwargs)
        self.generator = Ruckig(7, CONTROL_PERIOD_S)
        self.trajectory_input = InputParameter(7)
        self.trajectory_output = OutputParameter(7)
        self.trajectory_input.max_velocity = self.model.joint_speed.tolist()
        self.trajectory_input.max_acceleration = self.model.joint_acc.tolist()
        self.trajectory_input.max_jerk = [jerk]*7
        self.jerk = jerk
        self.terminal_velocity = terminal_velocity
        self.blend = blend
        self.end_velocity = np.zeros(7)
        self.end_acceleration = np.zeros(7)
        self.previous_target = self.last.copy()
        self.requested = None
        self.solver_position = None
        self.step_clipped = False

    def ramp_velocity(self, travel, interval):
        request = self.trajectory_input
        target = self.last+travel
        if self.terminal_velocity:
            estimated_velocity = (target-self.previous_target)/interval
            # Require agreement with this tick's displacement and avoid
            # asking for full speed at a nearby or abruptly reversing target.
            cap = np.minimum(self.model.joint_speed, np.abs(travel)/(2*interval))
            request.target_velocity = (np.sign(travel)*np.clip(np.sign(travel)*estimated_velocity, 0., cap)).tolist()
        self.previous_target = target
        request.current_position = self.last.tolist()
        request.current_velocity = self.end_velocity.tolist()
        request.current_acceleration = self.end_acceleration.tolist()
        request.target_position = target.tolist()
        status = self.generator.update(request, self.trajectory_output)
        if status.value < 0:
            raise ValueError(f'Ruckig update failed: {status}')
        self.solver_position = np.asarray(self.trajectory_output.new_position)
        solver_velocity = (self.solver_position-self.last)/interval
        velocity = solver_velocity
        if self.blend<1.:
            velocity = self.blend*solver_velocity+(1.-self.blend)*super().ramp_velocity(travel,interval)
        self.requested = self.last+velocity*interval
        return velocity

    def plan(self, target, observed, dt):
        self.requested = None
        self.solver_position = None
        command, blocked = super().plan(target, observed, dt)
        self.step_clipped = self.requested is not None and bool(np.any(np.abs(command-self.requested)>1e-10))
        interval = min(dt, CONTROL_PERIOD_S)
        if interval > 0:
            solver_accepted = (np.abs(command-self.solver_position)<=1e-10
                               if self.solver_position is not None else np.zeros(7,dtype=bool))
            velocity = np.where(solver_accepted, self.trajectory_output.new_velocity, self.velocity)
            reconstructed = (velocity-self.end_velocity)/interval
            acceleration = np.where(solver_accepted, self.trajectory_output.new_acceleration, reconstructed)
            # Re-anchor clipped axes to the applied step and keep their state
            # viable at the velocity bound for the next generator update.
            outward = np.sign(acceleration)*velocity
            feasible = np.sqrt(2*self.jerk*np.maximum(0., self.model.joint_speed-outward))
            max_acceleration = np.minimum(feasible, self.model.joint_acc)
            self.end_velocity = velocity
            self.end_acceleration = np.clip(acceleration, -max_acceleration, max_acceleration)
        return command, blocked


def load_arm(session, arm):
    grouped = {k:[] for k in ('quest_input','feedback','axes_ready')}
    for row in read_rows(session/arm/'events.jsonl'):
        if row['event'] in grouped:
            grouped[row['event']].append(row)
    return grouped


def clutch_segments(rows, arm):
    """List only complete, continuous press-to-release segments for labeling."""
    hand, key, stop = ARMS[arm]
    segment = []
    previous = None
    for row in rows:
        usable = ('head' in row['transforms'] and hand in row['transforms'] and
                  row.get('quest_sample_s') is not None and not row.get('transport_catching_up'))
        continuous = (usable and previous is not None and row['sequence']==previous['sequence']+1
                      and row.get('input_generation')==previous.get('input_generation')
                      and 0 < row['received_ns']-previous['received_ns'] <= INPUT_GAP_S*1e9
                      and 0 < row['quest_sample_s']-previous['quest_sample_s'] <= INPUT_GAP_S)
        if segment and (not continuous or not row['buttons'].get(key) or row['buttons'].get(stop)):
            if continuous and not row['buttons'].get(key) and not row['buttons'].get(stop):
                yield segment, row
            segment = []
        if usable and row['buttons'].get(key) and not row['buttons'].get(stop):
            if segment or (continuous and not previous['buttons'].get(key) and not previous['buttons'].get(stop)):
                segment.append(row)
        previous = row if usable and not row['buttons'].get(stop) else None


def list_clips(arm, events):
    for samples, release in clutch_segments(events['quest_input'],arm):
        initial = samples[0]
        hand = ARMS[arm][0]
        reference = head_relative_grip(initial['transforms'],hand)
        poses = np.array([head_relative_grip(r['transforms'],hand) for r in samples])
        shift = np.linalg.norm(poses[:,:3,3]-reference[:3,3],axis=1)
        trace = np.einsum('ij,nij->n',reference[:3,:3],poses[:,:3,:3])
        turn = np.arccos(np.clip((trace-1)/2,-1,1))
        yield dict(arm=arm, press=initial['sequence'], release=release['sequence'],
                   seconds=round(release['quest_sample_s']-initial['quest_sample_s'],3),
                   max_hand_mm=round(float(max(shift))*1000,2), max_hand_deg=round(float(np.rad2deg(max(turn))),2))


def replay_window(samples, release, clip):
    """Select a local replay anchor from inside a complete recorded clutch interval."""
    press = samples[0]['sequence']
    release_sequence = release['sequence']
    first = clip.get('replay_from',press)
    end = clip.get('replay_until',release_sequence)
    if type(first) is not int or type(end) is not int or not press <= first < end <= release_sequence:
        raise ValueError('replay bounds must lie inside the original continuous press')
    if any(not first<=s['start']<s['end']<=end for s in clip.get('stops',[])):
        raise ValueError('stop window outside replay bounds')
    selected = samples[first-press:end-press]
    return selected, samples[end-press] if end<release_sequence else release


def clip_key(clip):
    return clip.get('clip_id',f'{clip["arm"]}:{clip["press"]}')


def configured_model(manifest):
    model = Model()
    device = manifest['device_limits']
    joints = device['joints']
    model.lower = np.maximum(model.lower,[j['min_angle_limit'] for j in joints])
    model.upper = np.minimum(model.upper,[j['max_angle_limit'] for j in joints])
    model.joint_speed = np.array([j['max_joint_spd'] for j in joints])
    model.joint_acc = np.array([j['max_joint_acc'] for j in joints])
    model.linear_speed = device['flange']['end_max_linear_vel']
    return model


def replay(samples, release, events, manifest, arm, candidate, model=None, response=None, start_pose=None):
    config = VARIANTS[candidate]
    hand = ARMS[arm][0]
    clock = [r['received_ns'] for r in samples]
    poses = [head_relative_grip(r['transforms'],hand) for r in samples]
    source = [r['quest_sample_s'] for r in samples]
    initial_t = clock[0]
    if start_pose is None:
        feedback = max((r for r in events['feedback'] if r['measured_ns'] <= initial_t),
                       key=lambda r:r['measured_ns'],default=None)
        if feedback is None or initial_t-feedback['measured_ns'] > 100_000_000:
            raise ValueError(f'{arm} sequence {samples[0]["sequence"]} lacks initial feedback within 100 ms')
        initial_q = feedback['q']
    else:
        initial_q = vector7(start_pose).tolist()
    basis_event = max((r for r in events['axes_ready'] if r['host_monotonic_ns'] <= initial_t),
                      key=lambda r:r['host_monotonic_ns'],default=manifest)
    basis = np.asarray(basis_event['base_from_head'])
    translation = np.asarray(basis_event.get('translation_from_head',basis))
    if config.get('certified_adjacent_clearance') or config.get('clearance_reuse') or model is None:
        # Geometry certificates are isolated from the shared baseline model.
        model = configured_model(manifest)
    if config.get('certified_adjacent_clearance'):
        if not model.certify_adjacent_clearance():
            raise ValueError('adjacent clearance certificate did not cover a configured pair')
    model.collision_cache = OrderedDict() if config.get('exact_collision_cache') else None
    q = np.asarray(initial_q)
    if config.get('clearance_reuse'):
        model.clearance_reuse = CollisionClearanceReuse(model,refresh_on_miss=config['clearance_reuse']=='rolling')
        model.clearance_reuse.seed_at(q)
    origin = q if start_pose is not None else np.asarray(manifest.get('envelope_origin_joints_rad',q))
    window = manifest['control_settings'].get('posture_window_deg',0)
    if 'ruckig_jerk_rad_s3' in config:
        envelope = RuckigEnvelope(model,origin,posture_window_deg=window,jerk=config['ruckig_jerk_rad_s3'],
                                  terminal_velocity=config.get('terminal_velocity',False),blend=config.get('ruckig_blend',1.))
    elif 'joint_jerk_rad_s3' in config:
        envelope = JerkRampEnvelope(model,origin,posture_window_deg=window,jerk=config['joint_jerk_rad_s3'])
    elif 'task_ramp_damping' in config:
        envelope = TaskRampEnvelope(model,origin,posture_window_deg=window,damping=config['task_ramp_damping'],
                                    blend=config.get('task_ramp_blend',1.),
                                    separate_errors=config.get('task_ramp_separate_errors',False))
    elif 'direction_ramp_blend' in config:
        envelope = DirectionRampEnvelope(model, origin, posture_window_deg=window,
                                         blend=config['direction_ramp_blend'],
                                         guard=config.get('direction_ramp_guard', False),
                                         mixed_only=config.get('direction_ramp_mixed', False))
    elif 'third_iteration_error_deg' in config:
        envelope = AdaptiveIKEnvelope(model,origin,posture_window_deg=window,
                                      rotation_error_deg=config['third_iteration_error_deg'])
    else:
        envelope = DeviceEnvelope(model,origin,posture_window_deg=window,
                                  feedback_lead_taper=config.get('feedback_lead_taper'),
                                  soft_joint_margin_deg=config.get('soft_joint_margin_deg',0.),
                                  mixed_rotation_scale=config.get('mixed_rotation_scale',1.),
                                  synchronized_task_step=config.get('synchronized_task_step',False),
                                  limit_rotation_scale=config.get('limit_rotation_scale',1.) if manifest['rotation'] else 1.,
                                  limit_centering_gain=config.get('limit_centering_gain',0.) if manifest['rotation'] else 0.)
    follow_workspace = manifest['control_settings'].get('follow_workspace') or {}
    envelope.joint_limit_reserve = math.radians(follow_workspace.get('hard_joint_reserve_deg',0.))
    envelope.IK_ITERATIONS = config['ik_iterations']
    envelope.record_projection_modalities = config.get('separate_projection',False)
    if 'posture_gain' in config:
        envelope.POSTURE_GAIN = config['posture_gain']
    if 'excursion_deg' in config:
        envelope.EXCURSION_SCALE_RAD = np.deg2rad(config['excursion_deg'])
    ticks = []
    first_index = None
    last_source = -np.inf
    next_frame = 0
    offset_window = deque()
    play_delay = config['playout_s']
    tick_start = -(-initial_t//PERIOD_NS)*PERIOD_NS
    plant = None
    if response is not None:
        from quest_research_plant import JointResponse
        plant = JointResponse(q,tick_start*1e-9,response['delay_s'],response['tau_s'])
    for stamp in range(tick_start,release['received_ns'],PERIOD_NS):
        newest = bisect_right(clock,stamp)-1
        if first_index is None:
            first_index = newest
            envelope.last = envelope.hold_at(q)
            if isinstance(envelope, RuckigEnvelope):
                envelope.previous_target = envelope.last.copy()
            start_tcp = model.pose(q)
            reference_args = (poses[newest],start_tcp,basis,manifest['rotation'],translation)
            if 'projection_carry' in config:
                reference = ProjectionCarryReference(*reference_args,carry_limits=config['projection_carry'])
            else:
                reference = ClutchReference(*reference_args,
                                            return_softening=config.get('return_softening',(0.,0.)),
                                            directional_return=config.get('directional_return',0.))
            if 'grip_speed_decay_hz' in config:
                grip = GripDecayFilter(model.pin,poses[newest],source[newest],decay_hz=config['grip_speed_decay_hz'])
            elif config.get('linear_grip'):
                grip = LinearFrameGripFilter(model.pin,poses[newest],source[newest])
            elif config.get('signed_grip_velocity') or config.get('exact_grip_gain'):
                grip = TimestampGripFilter(model.pin,poses[newest],source[newest],
                                           signed_velocity=config.get('signed_grip_velocity',False),
                                           exact_gain=config.get('exact_grip_gain',False),
                                           advance_s=config.get('grip_advance_s',0.))
            else:
                grip = GripFilter(model.pin,poses[newest],source[newest])
            last_grip_frame = newest-1
            if 'grip_min_hz' in config:
                grip.MIN_HZ = np.asarray(config['grip_min_hz'])
        ideal = fixed_target(poses[first_index],poses[newest],start_tcp,basis,1.,manifest['rotation'],translation)
        if isinstance(envelope, DirectionRampEnvelope):
            envelope.observe_reference(ideal)
        pose, sample_stamp, contributing_frame = poses[newest],source[newest],newest
        if play_delay:
            while next_frame<=newest:
                offset_window.append((clock[next_frame],clock[next_frame]*1e-9-source[next_frame]))
                next_frame += 1
            while offset_window[0][0] < stamp-1_000_000_000:
                offset_window.popleft()
            offset = min(v for _,v in offset_window)
            sample_stamp = float(np.clip(stamp*1e-9-offset-play_delay,source[first_index],source[newest]))
            before = bisect_right(source,sample_stamp,first_index,newest+1)-1
            after = min(before+1,newest)
            pose = poses[before].copy()
            contributing_frame = before
            if after>before and sample_stamp>source[before]:
                ratio = (sample_stamp-source[before])/(source[after]-source[before])
                pose[:3,3] += ratio*(poses[after][:3,3]-pose[:3,3])
                pose[:3,:3] = pose[:3,:3] @ model.pin.exp3(ratio*model.pin.log3(pose[:3,:3].T@poses[after][:3,:3]))
                contributing_frame = after
        submitted = sample_stamp > last_source+1e-9
        blocked, plan_ms = None,None
        samples_filtered = 0
        if submitted:
            if config.get('native_grip'):
                for index in range(last_grip_frame+1,newest+1):
                    grip.sample(poses[index],source[index])
                samples_filtered = newest-last_grip_frame
                last_grip_frame = newest
                filtered = grip.filtered
            else:
                filtered = grip.sample(pose,sample_stamp)
                samples_filtered = 1
            _, target = reference.targets(filtered)
            observed = q if plant is None else plant.sample(stamp*1e-9)
            start = time.perf_counter_ns()
            q, blocked = envelope.plan(target,observed,CONTROL_PERIOD_S)
            plan_ms = (time.perf_counter_ns()-start)/1e6
            if plant is not None:
                plant.command(stamp*1e-9,q)
            last_source = sample_stamp
        tcp = model.pose(q)
        if submitted:
            if isinstance(reference,ProjectionCarryReference):
                reference.commit(filtered,target,tcp,bool(blocked),
                                 recoverable=blocked==DeviceEnvelope.PROJECTED and not envelope.limited_joints)
            else:
                modalities = envelope.limited_modalities if config.get('separate_projection') else None
                reference.commit(filtered,target,tcp,bool(blocked),limited_modalities=modalities)
        ticks.append(dict(t_ns=stamp, elapsed_s=(stamp-initial_t)/1e9,
                          sequence=samples[contributing_frame]['sequence'], sample_s=sample_stamp,
                          proposal=submitted, planning_ms=plan_ms, blocked=blocked,samples_filtered=samples_filtered,
                          ideal_tcp=ideal.homogeneous.tolist(), tcp=tcp.homogeneous.tolist(), q=q.tolist(),
                          pos_error_mm=float(np.linalg.norm(tcp.translation-ideal.translation)*1000),
                          rot_error_deg=float(np.rad2deg(np.linalg.norm(model.pin.log3(tcp.rotation.T@ideal.rotation))))))
        if isinstance(reference,ProjectionCarryReference):
            ticks[-1]['projection_carry'] = reference.applied_carry.tolist() if submitted else None
        if isinstance(envelope, RuckigEnvelope):
            ticks[-1]['ruckig_step_clipped'] = envelope.step_clipped if submitted else None
        if isinstance(envelope, AdaptiveIKEnvelope):
            ticks[-1]['ik_iteration_budget'] = envelope.IK_ITERATIONS if submitted else None
        if plant is not None:
            actual = plant.sample(stamp*1e-9)
            measured_pose = model.pose(actual)
            ticks[-1].update(modeled_pose=measured_pose.homogeneous.tolist(),modeled_joints_rad=actual.tolist(),
                             modeled_pos_error_mm=float(np.linalg.norm(measured_pose.translation-ideal.translation)*1000))
    return ticks, initial_q


def velocity_lag(v_in, v_out):
    """Use the same input support when scoring every candidate correlation lag."""
    left = v_in[:-15]
    left = left-left.mean(axis=0)
    corr = []
    for lag in range(16):
        right = v_out[lag:lag+len(left)]
        right = right-right.mean(axis=0)
        norm = np.linalg.norm(left)*np.linalg.norm(right)
        corr.append(float((left*right).sum()/norm) if norm>1e-9 else 0.)
    peak = int(np.argmax(corr))
    return peak*CONTROL_PERIOD_S*1000 if corr[peak]>.35 and peak<15 else None,corr[peak]


def angular_steps(poses):
    rot = np.array(poses)[:,:3,:3]
    return Rotation.from_matrix(rot[1:]@rot[:-1].transpose(0,2,1)).as_rotvec()


def metrics(rows):
    if not rows:
        return dict(ticks=0)
    xyz = np.array([r['tcp'] for r in rows])[:,:3,3]*1000
    ideal = np.array([r['ideal_tcp'] for r in rows])[:,:3,3]*1000
    q = np.array([r['q'] for r in rows])
    errors = {k:float(np.sqrt(np.mean(np.square([r[k] for r in rows]))))
              for k in ('pos_error_mm','rot_error_deg')}
    summary = dict(ticks=len(rows), projections=sum(bool(r['blocked']) for r in rows),
                   rms=errors, planning_ms=percentiles(r['planning_ms'] for r in rows if r['proposal']))
    summary['max_joint_excursion_deg'] = float(np.rad2deg(np.max(np.abs(q-q[0]))))
    if 'ruckig_step_clipped' in rows[0]:
        summary['ruckig_clipped_steps'] = sum(r['ruckig_step_clipped'] is True for r in rows)
    if 'ik_iteration_budget' in rows[0]:
        summary['ik_three_iteration_ticks'] = sum(r['ik_iteration_budget']==3 for r in rows)
    if 'modeled_pos_error_mm' in rows[0]:
        summary['modeled_tcp_rmse_mm'] = float(np.mean(np.square([r['modeled_pos_error_mm'] for r in rows]))**.5)
    gaps = intervals_ms(r['t_ns'] for r in rows if r['proposal'])
    summary.update(proposal_interval_ms=percentiles(gaps), proposal_pauses_over_40ms=int(np.count_nonzero(gaps>40.)))
    if len(rows) >= 9:
        dt = CONTROL_PERIOD_S
        for kind, data, units in [('tcp',xyz,'mm'),('joint',q,'rad')]:
            for order, derivative in enumerate(('velocity','acceleration','jerk'),1):
                d = savgol_filter(data,7,3,deriv=order,delta=dt,axis=0)[3:-3]
                summary[f'{kind}_{derivative}_{units}_s{order}'] = percentiles(np.linalg.norm(d,axis=1))
        angular = angular_steps([r['tcp'] for r in rows])/dt
        for order, derivative in enumerate(('velocity','acceleration','jerk')):
            d = savgol_filter(angular,7,3,deriv=order,delta=dt,axis=0)[3:-3]
            summary[f'tcp_angular_{derivative}_rad_s{order+1}'] = percentiles(np.linalg.norm(d,axis=1))
    if len(rows)>=34:
        summary['tcp_linear_group_lag_ms'],summary['lag_correlation'] = velocity_lag(np.diff(ideal,axis=0),np.diff(xyz,axis=0))
        # Below 1 deg/s RMS, angular correlation predominantly measures grip noise.
        angular_input = angular_steps([r['ideal_tcp'] for r in rows])
        if np.linalg.norm(angular_input)/np.sqrt(len(angular_input)) >= np.deg2rad(1.)*CONTROL_PERIOD_S:
            ang_lag,ang_corr = velocity_lag(angular_input,angular*CONTROL_PERIOD_S)
            summary.update(tcp_angular_group_lag_ms=ang_lag,angular_lag_correlation=ang_corr)
    return summary


def stop_metrics(rows, begin_ns, end_ns):
    observed = [row for row in rows if begin_ns <= row['t_ns'] < end_ns]
    if len(observed) < 2:
        return None
    poses = np.array([row['tcp'] for row in observed])
    xyz = poses[:,:3,3]*1000
    angles = Rotation.from_matrix(poses[:,:3,:3]@poses[-1,:3,:3].T).magnitude()
    displacement = np.linalg.norm(xyz-xyz[0],axis=1)
    outside = (np.linalg.norm(xyz-xyz[-1],axis=1)>.5) | (angles>np.deg2rad(1.))
    unsettled = np.flatnonzero(outside)
    after = int(unsettled[-1])+1 if unsettled.size else 0
    settle = observed[after]['t_ns']
    return dict(max_residual_mm=float(max(displacement)), final_residual_mm=float(displacement[-1]),
                final_position_error_mm=observed[-1]['pos_error_mm'],
                final_rotation_error_deg=observed[-1]['rot_error_deg'],
                settled_to_final_ms=(settle-begin_ns)/1e6 if observed[-1]['t_ns']-settle>=200_000_000 else None)


def sha256(path):
    with path.open('rb') as stream:
        return hashlib.file_digest(stream,'sha256').hexdigest()


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('session',type=Path)
    p.add_argument('--list-clips',action='store_true',help='print complete clutch intervals as JSON')
    p.add_argument('--clips',type=Path,help='JSON list of arm, press, release, label and split')
    p.add_argument('--output',type=Path,help='new directory for logs and experiment results')
    p.add_argument('--candidate',choices=VARIANTS,action='append')
    p.add_argument('--search-grid',action='store_true',help='include the extended offline parameter and posture grids')
    p.add_argument('--response-fit',type=Path,help='optional measured MOVE_J response for offline sensitivity checks')
    p.add_argument('--start-poses',type=Path,help='use passive HOLD snapshot (per-channel q_rad) as the common trial start')
    args = p.parse_args()
    data = {arm:load_arm(args.session,arm) for arm in ARMS if (args.session/arm/'events.jsonl').is_file()}
    if args.list_clips:
        print(json.dumps([clip for arm,events in data.items() for clip in list_clips(arm,events)],indent=2))
        return
    if args.clips is None or args.output is None:
        p.error('provide --clips and --output, or use --list-clips')
    clips = json.loads(args.clips.read_text())
    if not clips or any(clip['split'] not in ('tune','validation','historical') or not clip['label'] for clip in clips):
        p.error('each clip requires a nonempty label and split (tune, validation or historical)')
    sources = {arm: {(s[0]['sequence'],r['sequence']):(s,r) for s,r in clutch_segments(e['quest_input'],arm)}
               for arm,e in data.items()}
    windows = {}
    for clip in clips:
        key = (clip['press'],clip['release'])
        if key not in sources.get(clip['arm'],{}):
            p.error(f'clip {clip} is not a complete uninterrupted press segment')
        identity = clip_key(clip)
        if not isinstance(identity,str) or not identity.strip() or identity in windows:
            p.error('each replay window requires a unique clip ID')
        try:
            windows[identity] = replay_window(*sources[clip['arm']][key],clip)
        except ValueError as error:
            p.error(f'{clip}: {error}')
    candidates = list(dict.fromkeys(args.candidate or (GRID_CANDIDATES if args.search_grid else CANDIDATES)))
    dependency_versions = {}
    if any(candidate in RUCKIG_CANDIDATES for candidate in candidates):
        try:
            dependency_versions['ruckig'] = version('ruckig')
        except PackageNotFoundError:
            p.error('explicit Ruckig candidates require the optional ruckig Python package')
    response = json.loads(args.response_fit.read_text()) if args.response_fit else None
    if response and any(c['arm'] not in response['channels'] for c in clips):
        p.error('actuator response fit missing a selected arm')
    start_poses = {}
    if args.start_poses:
        try:
            snapshot = json.loads(args.start_poses.read_text())
            start_poses = {arm:vector7(snapshot[arm]['q_rad']).tolist() for arm in {c['arm'] for c in clips}}
        except (OSError,ValueError,KeyError,TypeError,MotionRejected) as error:
            p.error(f'invalid HOLD snapshot: {error}')
    args.output.mkdir(parents=True,exist_ok=False)
    configs = {arm:json.loads((args.session/arm/'manifest.json').read_text()) for arm in sources}
    scripts = Path(__file__).resolve().parent
    raw_capture = next(iter(args.session.glob('can*/quest_frames.jsonl')),None)
    metadata = dict(session=str(args.session.resolve()), clips=clips,
                    event_sha256={arm:sha256(args.session/arm/'events.jsonl') for arm in sources},
                    quest_frames_sha256=sha256(raw_capture) if raw_capture else None,
                    implementation_sha256={name:sha256(scripts/name) for name in
                                           ('auto_research_teleop.py','nero_safe_teleop.py','quest_stance.py','quest_world.py')},
                    device_manifest=configs, variants={k:VARIANTS[k] for k in candidates},
                    response_fit=response, dependency_versions=dependency_versions, start_poses_rad=start_poses,
                    method='50 Hz tick grid; original Quest and arrival intervals, consume only arrived input. '
                           'All candidates share the recorded feedback or a supplied HOLD start. Feedback uses '
                           'the previous target or the supplied measured response model. Clip ends at release. '
                           'Derivatives use a centered 7-sample cubic Savitzky-Golay window (120 ms) with 3 edges '
                           'removed each side. Metrics are vector norms and same-time RMSE. Angular lag uses '
                           'SO(3) increments when input angular speed reaches 1 deg/s RMS.')
    (args.output/'experiment.json').write_text(json.dumps(metadata,indent=2,allow_nan=False)+'\n')
    report = []
    models = {arm:configured_model(configs[arm]) for arm in {c['arm'] for c in clips}}
    for index,clip in enumerate(clips,1):
        arm = clip['arm']
        samples,release = windows[clip_key(clip)]
        stamps = {r['sequence']:r['received_ns'] for r in (*samples,release)}
        for candidate in candidates:
            rows,q = replay(samples,release,data[arm],configs[arm],arm,candidate,model=models[arm],
                            response=response['channels'][arm] if response else None, start_pose=start_poses.get(arm))
            log = f'{index:03d}_{arm}_{candidate}.jsonl'
            with (args.output/log).open('x') as file:
                for row in rows:
                    file.write(json.dumps(row,separators=(',',':'),allow_nan=False)+'\n')
            stops = [dict(window=stop, result=stop_metrics(rows,stamps[stop['start']],stamps[stop['end']]))
                     for stop in clip.get('stops',[])]
            report.append(dict(**clip,candidate=candidate,initial_q_rad=q,log=log,stop_metrics=stops,**metrics(rows)))
    (args.output/'results.json').write_text(json.dumps(report,indent=2,allow_nan=False)+'\n')
    print(args.output.resolve())


if __name__ == '__main__':
    main()
