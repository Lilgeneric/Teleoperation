#!/usr/bin/env python3
"""Passive NERO fault capture: every CAN send is denied, including queries."""
import argparse
from datetime import datetime, timezone
import json
from pathlib import Path
import time

from nero_faults import DriverFaultMonitor
from nero_gripper import GripperFaultMonitor
from nero_readonly import connect_guarded, validate_transport
from pyAgxArm import NeroFW

ROOT = Path(__file__).resolve().parents[1]


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--channel', choices=['can0', 'can1'], default='can1')
    parser.add_argument('--duration', type=float, default=3.)
    args = parser.parse_args()
    if not 1 <= args.duration <= 30:
        parser.error('duration must be1..30 seconds')
    transport = validate_transport(args.channel)
    monitor = DriverFaultMonitor()
    gripper = GripperFaultMonitor()
    def observe(frame):
        monitor.observe(frame)
        gripper.observe(frame)
    arm, guard = connect_guarded(args.channel, NeroFW.V121, False, receive_observer=observe)
    try:
        time.sleep(args.duration)
        status = arm.get_arm_status()
        angles = arm.get_joint_angles()
        report = {'created_utc': datetime.now(timezone.utc).isoformat(), 'channel': args.channel,
                  'CAN_frames_sent': list(guard.sent), 'driver_feedback': monitor.snapshot(),
                  'gripper_feedback': gripper.snapshot(),
                  'arm_status': None if status is None else {key: int(getattr(status.msg, key)) for key in
                      ('ctrl_mode', 'arm_status', 'mode_feedback', 'motion_status', 'err_code')},
                  'enabled': arm.get_joints_enable_status_list(),
                  'joint_angles_rad': None if angles is None else list(angles.msg),
                  'joint_feedback_age_s': None if angles is None else time.time()-angles.timestamp,
                  'status_feedback_age_s': None if status is None else time.time()-status.timestamp,
                  'CAN_interface_state': transport.get('linkinfo', {}).get('info_data', {}).get('state'),
                  'note': 'Passive snapshot only; this does not authorize fault clearing or motion.'}
        destination = ROOT/'reports'/f'drive_fault_{args.channel}_{datetime.now():%Y%m%d_%H%M%S}.json'
        destination.write_text(json.dumps(report, indent=2, allow_nan=False)+'\n')
        fault = report['driver_feedback']['first_fault']
        print(json.dumps({'report': str(destination), 'CAN_frames_sent': report['CAN_frames_sent'],
                          'arm_status': report['arm_status'], 'enabled': report['enabled'],
                          'first_drive_fault': fault}, indent=2, ensure_ascii=False))
    finally:
        arm.disconnect()


if __name__ == '__main__':
    main()
