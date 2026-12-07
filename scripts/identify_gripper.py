#!/usr/bin/env python3
"""Finite, explicitly requested gripper identification. Seven arm joints stay held."""
import argparse
from contextlib import contextmanager
from datetime import datetime, timezone
import fcntl
import json
import math
from pathlib import Path
import signal
import struct
import threading
import time

from nero_readonly import connect_guarded
from nero_faults import motion_inhibit_reason
from pyAgxArm import NeroFW

ROOT = Path(__file__).resolve().parents[1]


class GripperGuard:
    def __init__(self, sender, audit):
        self.sender, self.audit, self.expected = sender, audit, None

    @contextmanager
    def target(self, width, force=1.):
        if not math.isfinite(width) or not 0 <= width <= .070:
            raise ValueError('gripper width outside 0..70 mm')
        if not math.isfinite(force) or not 0 < force <= 1.:
            raise ValueError('gripper force outside 0..1 N')
        self.expected = struct.pack('>iHBB', round(width * 1e6), round(force * 1e3), 1, 0)
        try:
            yield
        finally:
            self.expected = None

    def __call__(self, frame, timeout=None):
        if (self.expected is None or frame.arbitration_id != 0x159
                or bytes(frame.data) != self.expected or frame.is_extended_id
                or frame.is_remote_frame or frame.is_error_frame or frame.is_fd):
            raise PermissionError('only the exact scoped gripper-width target is allowed')
        self.sender(frame, timeout=.05)
        self.audit('gripper_frame', id=hex(frame.arbitration_id), data=bytes(frame.data).hex())


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--channel', choices=['can0', 'can1'], required=True)
    p.add_argument('--execute', action='store_true')
    p.add_argument('--delay', type=float, default=10.)
    args = p.parse_args()
    if not 0 <= args.delay <= 60:
        p.error('delay must be 0..60 seconds')
    if args.execute:
        try:
            site = json.loads((ROOT/'config/live_site.json').read_text())
        except (OSError, ValueError) as error:
            p.error(f'现场配置无法读取: {error}')
        reason = motion_inhibit_reason(site, args.channel)
        if reason:
            p.error(f'该通道已暂停运动: {args.channel}: {reason}')
    if (ROOT/'.state/stop_live').exists():
        p.error('operator STOP flag is set')
    ownership = (ROOT/'.state'/f'{args.channel}.motion.lock').open('a')
    fcntl.flock(ownership, fcntl.LOCK_EX | fcntl.LOCK_NB)
    folder = ROOT/'data'/f'gripper_{args.channel}_{datetime.now():%Y%m%d_%H%M%S}'
    folder.mkdir()
    log = (folder/'events.jsonl').open('w', buffering=1)
    report = {'channel': args.channel, 'mode': 'gripper_identification',
              'actions_applied_to_gripper': False, 'arm_motion_frames_sent': 0,
              'force_limit_N': 1., 'command_width_speed_m_s': .005,
              'automatic_disable_or_reset': False,
              'created_utc': datetime.now(timezone.utc).isoformat()}
    def audit(event, **kw):
        log.write(json.dumps(dict(event=event, host_wall_time_ns=time.time_ns(), **kw))+'\n')
    quit_event = threading.Event()
    for sig in (signal.SIGINT, signal.SIGTERM):
        signal.signal(sig, lambda *_: quit_event.set())
    arm = eff = guard = None
    last_width = None
    sent = False
    def check():
        if quit_event.is_set() or (ROOT/'.state/stop_live').exists():
            raise RuntimeError('operator stop; retain position')
        now = time.time()
        q, status, gs = arm.get_joint_angles(), arm.get_arm_status(), eff.get_gripper_status()
        if (q is None or status is None or gs is None or arm.has_comm_error()
                or not 0 <= now-q.timestamp < .15
                or not 0 <= now-status.timestamp < .2
                or not 0 <= now-gs.timestamp < .2):
            raise RuntimeError('feedback unavailable or stale')
        if int(status.msg.arm_status) != 0 or int(status.msg.err_code):
            raise RuntimeError('arm controller fault')
        if not all(arm.get_joints_enable_status_list()):
            raise RuntimeError('arm must retain its existing all-joint HOLD')
        if max(abs(a-b) for a,b in zip(q.msg, initial_q)) > math.radians(.1):
            raise RuntimeError('unexpected arm joint displacement >0.1 degree')
        if gs.msg.mode != 'width' or not math.isfinite(gs.msg.value) or not 0 <= gs.msg.value <= .070:
            raise RuntimeError('invalid gripper width/mode')
        flags = gs.msg.foc_status
        if any(getattr(flags,k,False) for k in ('voltage_too_low','motor_overheating',
                'driver_overcurrent','driver_overheating','sensor_status','driver_error_status')):
            raise RuntimeError('gripper driver fault')
        audit('feedback', q=list(q.msg), width_m=gs.msg.value, force_N=gs.msg.force)
        return gs.msg.value
    try:
        arm, passive = connect_guarded(args.channel, NeroFW.V121, False)
        eff = arm.init_effector(arm.OPTIONS.EFFECTOR.AGX_GRIPPER)
        time.sleep(.5)
        q = arm.get_joint_angles()
        if q is None:
            raise RuntimeError('no initial joint feedback')
        initial_q = list(q.msg)
        original = check()
        other = original + .020 if original <= .045 else original - .020
        report.update(initial_joints_rad=initial_q, initial_width_m=original, other_width_m=other)
        last_width = original
        comm = arm.get_context().get_comm()
        guard = GripperGuard(comm.send.sender, audit)
        if args.execute:
            comm.send = guard
        print(f'{args.channel}: {original*1000:.1f} -> {other*1000:.1f} -> {original*1000:.1f} mm; '
              f'{"EXECUTE" if args.execute else "PREVIEW"}; starts in {args.delay:g}s; data={folder}', flush=True)
        deadline = time.monotonic()+args.delay
        while time.monotonic() < deadline:
            check()
            quit_event.wait(.05)
        for start,end in [(original,other),(other,original)]:
            for step in range(1,81):
                width = start + (end-start)*step/80
                observed = check()
                if args.execute and abs(observed-last_width) > .010:
                    raise RuntimeError('gripper following error >10 mm')
                if args.execute:
                    with guard.target(width):
                        eff.move_gripper_m(width,force=1.)
                    sent = report['actions_applied_to_gripper'] = True
                last_width = width
                quit_event.wait(.05)
            print(f'{args.channel}: requested width {end*1000:.1f} mm',flush=True)
            deadline=time.monotonic()+2.
            while time.monotonic()<deadline:
                check()
                quit_event.wait(.05)
        report['completed'] = True
    except Exception as exc:
        report['error'] = str(exc)
        print('STOP:',exc,flush=True)
    finally:
        if arm is not None:
            if sent:
                gs=eff.get_gripper_status()
                if gs is not None and 0<=time.time()-gs.timestamp<.2 and gs.msg.mode=='width':
                    last_width=gs.msg.value
                if last_width is not None:
                    try:
                        with guard.target(last_width):
                            eff.move_gripper_m(last_width,force=1.)
                    except Exception as exc:
                        report['hold_error']=str(exc)
            gs=eff.get_gripper_status()
            report['final_width_m']=gs.msg.value if gs is not None else None
            report['final_arm_enabled']=arm.get_joints_enable_status_list()
            arm.disconnect()
        report['finished_utc']=datetime.now(timezone.utc).isoformat()
        (folder/'manifest.json').write_text(json.dumps(report,indent=2)+'\n')
        log.close()
        print('Finished. Arm joints retain their prior HOLD; no disable/reset.',flush=True)
    return 1 if report.get('error') else 0


if __name__=='__main__':
    raise SystemExit(main())
