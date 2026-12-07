"""Read the NERO's configured limits using only documented CAN enquiries."""
import argparse
import json
from pathlib import Path

from nero_readonly import ROOT, connect_guarded
from pyAgxArm import ArmModel, NeroFW, resolve_firmware_profile


def read_limits(channel):
    arm, guard = connect_guarded(channel, NeroFW.DEFAULT, True)
    try:
        firmware = arm.get_firmware(timeout=2, min_interval=0)
    finally:
        arm.disconnect()
    if not firmware:
        raise RuntimeError(f'{channel}: firmware enquiry timed out')
    profile = resolve_firmware_profile(ArmModel.NERO, firmware['software_version'])
    arm, guard = connect_guarded(channel, profile)
    allowed = {(0x472, bytes([j, kind]) + bytes(6)) for j in range(1, 8) for kind in (1, 2)}
    allowed.update((0x477, bytes([kind, 0, 0, 0, 3, 0, 0, 0])) for kind in (1, 4))

    def query(frame, timeout=None):
        if (frame.is_extended_id or frame.is_remote_frame or frame.is_error_frame or frame.is_fd
                or (frame.arbitration_id, bytes(frame.data)) not in allowed):
            raise PermissionError('not a NERO parameter enquiry')
        return guard.sender(frame, timeout=timeout)

    def fields(message, *keys):
        if message is None:
            raise RuntimeError(f'{channel}: missing parameter response for {keys}')
        return {key: getattr(message.msg, key) for key in keys}

    try:
        arm.get_context().get_comm().send = query
        joints = []
        for j in range(1, 8):
            limits = fields(arm.get_joint_angle_vel_limits(j), 'min_angle_limit', 'max_angle_limit', 'max_joint_spd')
            limits.update(fields(arm.get_joint_acc_limits(j), 'max_joint_acc'))
            joints.append(limits)
        flange = fields(arm.get_flange_vel_acc_limits(), 'end_max_linear_vel', 'end_max_linear_acc',
                        'end_max_angular_vel', 'end_max_angular_acc')
        effector = arm.init_effector(arm.OPTIONS.EFFECTOR.AGX_GRIPPER)
        gripper = fields(effector.get_gripper_teaching_pendant_param(), 'max_range_config')
        return dict(channel=channel, firmware=firmware, joints=joints, flange=flange, gripper=gripper)
    finally:
        arm.disconnect()


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', type=Path)
    args = parser.parse_args()
    result = {c: read_limits(c) for c in ('can1', 'can0')}
    document = json.dumps(result, indent=2, allow_nan=False)
    if args.output:
        args.output.write_text(document + '\n')
    print(document)
