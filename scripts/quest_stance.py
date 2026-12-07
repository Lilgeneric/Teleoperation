"""Quest grip and NERO target transforms shared by control, calibration, and replay."""
import numpy as np


def head_relative_grip(poses, side):
    head = np.asarray(poses['head'])
    grip = np.asarray(poses[side])
    inverse_rotation = head[:3,:3].T
    relative = np.eye(4)
    relative[:3,:3] = inverse_rotation @ grip[:3,:3]
    relative[:3,3] = inverse_rotation @ (grip[:3,3]-head[:3,3])
    return relative


def map_translation(reference_hand, hand, reference_tcp, gain, rotate=False):
    """Ideal position mapping only; subsequent limits and IK still apply."""
    delta = np.linalg.inv(reference_hand) @ hand
    target = reference_tcp.copy()
    target.translation += reference_tcp.rotation @ (delta[:3, 3] * gain)
    if rotate:
        target.rotation = reference_tcp.rotation @ delta[:3, :3]
    return target


def operator_basis(transforms):
    """Operator right/up/back in Quest world at startup, using a level hand span."""
    if 'l' not in transforms or 'r' not in transforms:
        raise ValueError('请让头显同时看见两只手柄')
    span = np.asarray(transforms['r'])[:3,3] - np.asarray(transforms['l'])[:3,3]
    if not np.isfinite(span).all() or abs(span[1]) > .12:
        raise ValueError(f'双手在胸前同高，高度差 {abs(span[1])*100:.0f} cm，需 ≤12 cm')
    right = np.array([span[0], 0., span[2]])
    if np.linalg.norm(right) < .20:
        raise ValueError(f'请水平分开双手，当前间距 {np.linalg.norm(right)*100:.0f} cm，需 ≥20 cm')
    right /= np.linalg.norm(right)
    up = np.array([0.,1.,0.])
    return np.column_stack((right, up, np.cross(right, up)))


def fixed_target(reference_hand, hand, tcp, basis, gain, rotate=False, translation_basis=None):
    """Keep the wrist orientation calibration independent of signed translation axes."""
    target = tcp.copy()
    position_map = basis if translation_basis is None else translation_basis
    target.translation = tcp.translation + gain * position_map @ (hand[:3,3] - reference_hand[:3,3])
    if rotate:
        target.rotation = basis @ hand[:3,:3] @ reference_hand[:3,:3].T @ basis.T @ tcp.rotation
    return target
