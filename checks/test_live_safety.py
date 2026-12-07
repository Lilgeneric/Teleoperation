"""Safety regression tests. No test opens a physical CAN interface."""
import importlib.util
import json
import math
from pathlib import Path
import sys

import can
import numpy as np
import pytest

ROOT = Path(__file__).resolve().parents[1]
spec = importlib.util.spec_from_file_location('nero_safe_teleop', ROOT/'scripts/nero_safe_teleop.py')
live = importlib.util.module_from_spec(spec)
spec.loader.exec_module(live)


def frame(aid, data):
    return can.Message(arbitration_id=aid, data=bytes.fromhex(data), is_extended_id=False)


@pytest.mark.parametrize('aid,payload', [
    (0x471, '0801000000000000'),  # disable: can cause falling
    (0x150, '0200000000000000'),  # reset
    (0x151, '0101320000000000'),  # 50% speed
    (0x151, '010603ad00000000'),  # instantaneous MIT mode
    (0x151, '0101030000020000'),  # changing installation settings
    (0x159, '0000000000000000'),  # unrelated Cartesian command
])
def test_dangerous_frames_never_reach_sender(aid, payload):
    sent = []
    guard = live.CommandGuard(lambda *a, **k: sent.append(a), lambda *a, **k: None)
    with guard.scope('enable'):
        with pytest.raises(live.MotionRejected):
            guard(frame(aid, payload))
    assert not sent


def test_no_background_or_unscoped_enable():
    guard = live.CommandGuard(lambda *a, **k: pytest.fail('must not send'), lambda *a, **k: None)
    with pytest.raises(live.MotionRejected):
        guard(frame(0x471, '0802000000000000'))


def test_exact_target_enforced_and_context_revoked():
    sent = []
    guard = live.CommandGuard(lambda f, **k: sent.append(f), lambda *a, **k: None)
    with guard.scope('target', [0.] * 7):
        guard(frame(0x155, '0000000000000000'))
        with pytest.raises(live.MotionRejected):
            guard(frame(0x155, '0000000100000000'))
    with pytest.raises(live.MotionRejected):
        guard(frame(0x155, '0000000000000000'))
    assert len(sent) == 1


def test_actual_sdk_encoding_is_accepted_only_in_virtual_backend():
    from pyAgxArm import AgxArmFactory, ArmModel, NeroFW, create_agx_arm_config
    arm = AgxArmFactory.create_arm(create_agx_arm_config(
        robot=ArmModel.NERO, firmeware_version=NeroFW.V121,
        interface='virtual', channel='protected_sdk_encoding_test'))
    arm.connect(start_read_thread=False)
    sent = []
    guard = live.CommandGuard(lambda f, **k: sent.append(f), lambda *a, **k: None)
    arm.get_context().get_comm().send = guard
    q = [.01, .02, -.03, .04, .05, -.06, .07]
    try:
        with guard.scope('setup'):
            arm.set_speed_percent(3)
        with guard.scope('target', q):
            arm.move_j(q)
        assert {f.arbitration_id for f in sent} == {0x151, 0x155, 0x156, 0x157, 0x170}
        with guard.scope('enable'):
            with pytest.raises(RuntimeError, match='blocked CAN frame'):
                arm.disable(timeout=0)
    finally:
        arm.disconnect()


@pytest.fixture(scope='module')
def model_and_starts():
    report = json.loads((ROOT/'reports/live_model_preflight.json').read_text())
    return live.Model(), [np.array(x['q_rad']) for x in report['results']]


def test_actual_model_zero_input_does_not_drift(model_and_starts):
    model, starts = model_and_starts
    for q in starts:
        result = model.solve(model.pose(q), q)
        assert np.max(np.abs(result - q)) < 1e-10


def test_velocity_acceleration_and_tcp_limits(model_and_starts):
    model, starts = model_and_starts
    for q in starts:
        envelope = live.Envelope(model, q)
        target = q.copy()
        target[6] += .002
        old = q.copy()
        previous_v = np.zeros(7)
        for _ in range(20):
            result = envelope.step(target, old, .02)
            velocity = (result - old) / .02
            assert np.max(np.abs(velocity)) <= .01745 + 1e-10
            assert np.max(np.abs(velocity - previous_v)) <= .0873 * .02 + 1e-10
            assert np.linalg.norm(model.pose(result).translation - model.pose(old).translation) <= .003 * .02 + 1e-10
            previous_v = velocity
            old = result.copy()


def test_session_boundary_and_tracking_error_rejected(model_and_starts):
    model, starts = model_and_starts
    for q in starts:
        envelope = live.Envelope(model, q)
        far = q.copy()
        far[6] -= .3
        with pytest.raises(live.MotionRejected):
            envelope.check(far)
        # A distant request is saturated before the command is checked.
        envelope.check(envelope.step(far, q, .02))
        observed = q.copy()
        observed[0] += .1
        with pytest.raises(live.MotionRejected):
            envelope.step(q, observed, .02)


@pytest.mark.parametrize('bad', [[0] * 6, [0] * 8, [float('nan')] * 7, [float('inf')] * 7])
def test_malformed_targets_rejected(bad):
    with pytest.raises(live.MotionRejected):
        live.vector7(bad)


def test_site_requires_non_hand_support_and_hands_outside():
    ready = {'base_fixed': True, 'independent_power_stop_reachable': True,
             'non_hand_support_ready': True, 'hands_outside_workspace': True,
             'allowed_identification_channels': ['can1']}
    for name in ['base_fixed', 'independent_power_stop_reachable',
                 'non_hand_support_ready', 'hands_outside_workspace']:
        invalid = dict(ready, **{name: False})
        with pytest.raises(live.MotionRejected):
            live.require_site(invalid, 'can1')
    with pytest.raises(live.MotionRejected):
        live.require_site(ready, 'can0')
    live.require_site(ready, 'can1')


def test_larger_valid_ik_goal_is_saturated_before_sending(model_and_starts):
    model, starts = model_and_starts
    for q in starts:
        envelope = live.Envelope(model, q)
        target = q.copy()
        target[6] += .04
        observed = q.copy()
        for _ in range(30):
            command = envelope.step(target, observed, .02)
            envelope.check(command)
            assert np.max(np.abs(command - q)) <= envelope.max_joint_delta
            observed = command.copy()


def test_finite_replay_has_release_start_and_returns_without_looping():
    clock = [0.]
    source = live.ReplaySource(np.eye(3), clock=lambda: clock[0])
    for stamp, pressed, distance in [(0,False,0),(1.2,True,0),(6,True,.01),
                                     (8,True,.01),(12,True,0),(14,False,0),(100,False,0)]:
        clock[0] = stamp
        poses, buttons = source.get_transformations_and_buttons()
        assert buttons['A'] is pressed
        assert np.linalg.norm(poses['r'][:3,3]) == pytest.approx(distance)
    assert source.get_data_age() == 0


def test_replay_model_axis_mapping_is_only_one_and_half_millimeters():
    clock=[0.]
    rotation=np.array([[0,-1,0],[1,0,0],[0,0,1]],dtype=float)
    source=live.ReplaySource(rotation,clock=lambda:clock[0]);clock[0]=7.
    poses,_=source.get_transformations_and_buttons()
    assert rotation @ (poses['r'][:3,3]*.15) == pytest.approx([0,.0015,0])


@pytest.mark.parametrize('age,active,expected', [(.1,True,True),(.24,True,True),
    (.31,True,False),(.01,False,False),(float('nan'),True,False),(-1,True,False)])
def test_input_timeout_keeps_activity_and_age_checks(age,active,expected):
    assert live.input_is_fresh(age,active) is expected


def test_explicit_resume_preserves_original_boundary_across_sessions():
    original = np.zeros(7)
    latest_start = np.full(7, .012)
    record = {'channel': 'can1', 'enabled_by_this_session': True,
              'initial_joints_rad': latest_start.tolist(),
              'envelope_origin_joints_rad': original.tolist()}
    assert live.resume_origin(record, 'can1', latest_start) == pytest.approx(original)
    # This would pass if the latest start incorrectly reset the boundary.
    with pytest.raises(live.MotionRejected, match='outside'):
        live.resume_origin(record, 'can1', np.full(7, .02))
    for bad in [dict(record, channel='can0'), dict(record, enabled_by_this_session=False)]:
        with pytest.raises(live.MotionRejected, match='ownership'):
            live.resume_origin(bad, 'can1', latest_start)


def test_old_hold_record_requires_the_original_one_degree_boundary():
    record = {'channel': 'can1', 'enabled_by_this_session': True,
              'initial_joints_rad': [0.] * 7}
    assert live.resume_origin(record, 'can1', [.01] * 7) == pytest.approx([0.] * 7)
    with pytest.raises(live.MotionRejected):
        live.resume_origin(record, 'can1', [.02] * 7)


def test_inward_return_from_measured_boundary_stays_inside_start_radius():
    report = json.loads((ROOT/'reports/real_quest_motion_verified.json').read_text())
    state = json.loads((ROOT/'reports/after_real_quest_boundary.json').read_text())['results'][0]
    model = live.Model()
    origin = np.array(report['original_envelope_origin_joints_rad'])
    current = np.array(state['joint_angles_rad'])
    envelope = live.ReturnEnvelope(model,origin,current)
    envelope.last = current.copy()
    start_distance = np.linalg.norm(model.pose(current).translation-model.pose(origin).translation)
    for _ in range(600):
        command = envelope.step(origin,current,.02)
        assert np.linalg.norm(model.pose(command).translation-model.pose(origin).translation) <= start_distance+.00005
        current = command.copy()
    assert np.max(np.abs(current-origin)) < 1e-5
    bad = current.copy();bad[0]+=.1
    with pytest.raises(live.MotionRejected):envelope.check(bad)


def test_return_source_is_finite_constant_identity_and_clearly_released():
    clock=[0.]
    source=live.ReturnSource(np.eye(3),clock=lambda:clock[0])
    for now,pressed in [(0,False),(2,True),(13,True),(15,False),(100,False)]:
        clock[0]=now
        poses,buttons=source.get_transformations_and_buttons()
        assert np.array_equal(poses['r'],np.eye(4))
        assert buttons['A'] is pressed
