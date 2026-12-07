"""Expanded workspace regression: saved hardware feedback, offline geometry only."""
import fcntl
import importlib.util
import json
import math
from pathlib import Path
import sys
import types

import numpy as np
import pytest

ROOT=Path(__file__).resolve().parents[1]
spec=importlib.util.spec_from_file_location('workspace_live',ROOT/'scripts/nero_safe_teleop.py')
live=importlib.util.module_from_spec(spec);spec.loader.exec_module(live)


@pytest.fixture(scope='module')
def example():
    report=json.loads((ROOT/'reports/workspace_100mm_offline.json').read_text())
    arm=report['results'][0]
    # A reachable non-singular direction in this saved, real starting pose.
    trial=next(t for t in arm['trials'] if t['direction_in_model_base']=='Y+')
    checkpoints={c['goal_mm']:np.array(c['q']) for c in trial['checkpoints']}
    return live.Model(),np.array(arm['envelope_origin_joints_rad']),checkpoints


def test_real_model_allows_beyond_old_5mm_but_keeps_pose_limits(example):
    model,origin,points=example
    candidate=points[10]
    displacement=np.linalg.norm(model.pose(candidate).translation-model.pose(origin).translation)
    assert .008<displacement<.012
    live.Envelope(model,origin,math.radians(30),.1).check(candidate)
    with pytest.raises(live.MotionRejected):live.Envelope(model,origin).check(candidate)


def test_tcp_hard_boundary_is100mm_not100_units_or_per_axis(example):
    model,origin,_=example
    envelope=live.Envelope(model,origin,math.radians(30),.1)
    base=model.pose(origin).translation.copy()
    envelope.start_pose.translation=base+np.array([.070,.070,0])
    envelope.check(origin)
    # Each coordinate is below100mm, but the vector length exceeds100mm.
    envelope.start_pose.translation=base+np.array([.071,.071,0])
    with pytest.raises(live.MotionRejected,match='TCP'):envelope.check(origin)


def test_expanded_goal_still_obeys_original_joint_speed_acceleration_and_tcp_speed(example):
    model,origin,points=example
    target=model.pose(points[10]);envelope=live.Envelope(model,origin,math.radians(30),.1)
    observed=origin.copy();previous_velocity=np.zeros(7)
    for _ in range(200):
        desired=model.solve(target,envelope.last)
        old=envelope.last.copy();command=envelope.step(desired,observed,.02)
        velocity=(command-old)/.02
        assert np.max(np.abs(velocity))<=.01745+1e-9
        assert np.max(np.abs(velocity-previous_velocity))<=.0873*.02+1e-9
        assert np.linalg.norm(model.pose(command).translation-model.pose(old).translation)<=.003*.02+1e-9
        previous_velocity=velocity;observed=command.copy()
    assert np.linalg.norm(model.pose(observed).translation-model.pose(origin).translation)>.005


def test_expanded_profile_requires_updated_channel_clearance():
    ready={'base_fixed':True,'independent_power_stop_reachable':True,
           'non_hand_support_ready':True,'hands_outside_workspace':True,
           'allowed_identification_channels':['can0','can1']}
    with pytest.raises(live.MotionRejected,match='10'):live.require_site(ready,'can1',100)
    ready['workspace_100mm_clearance_confirmed_channels']=['can1']
    live.require_site(ready,'can1',100)
    with pytest.raises(live.MotionRejected):live.require_site(ready,'can0',100)


def test_explicit_expansion_preserves_origin_and30_degree_hard_limit():
    record={'channel':'can1','enabled_by_this_session':True,'initial_joints_rad':[0.]*7,
            'envelope_origin_joints_rad':[0.]*7}
    assert live.resume_origin(record,'can1',[.1]*7,math.radians(30))==pytest.approx([0.]*7)
    with pytest.raises(live.MotionRejected):live.resume_origin(record,'can1',[.1]*7)
    with pytest.raises(live.MotionRejected):live.resume_origin(record,'can1',[.53]*7,math.radians(30))
    with pytest.raises(live.MotionRejected):live.resume_origin(record,'can1',[0.]*7,float('nan'))


def test_expanded_return_gate_lastslong_enough_without_looping():
    clock=[0.];source=live.ReturnSource(np.eye(3),clock=lambda:clock[0],hold_until=56.)
    for t,expected in [(0,False),(2,True),(40,True),(55,True),(56,False),(100,False)]:
        clock[0]=t
        assert source.get_transformations_and_buttons()[1]['A'] is expected


def test_expanded_return_is_inward_and_keeps_original_origin(example):
    model,origin,points=example;current=points[20]
    envelope=live.ReturnEnvelope(model,origin,current,math.radians(30),.1)
    envelope.last=current.copy();limit=envelope.radial_limit
    for _ in range(600):
        current=envelope.step(origin,current,.02).copy()
        assert np.linalg.norm(model.pose(current).translation-model.pose(origin).translation)<=limit
    assert np.max(np.abs(current-origin))<1e-5


def test_simulated_out_and_back_cannot_silently_use_expanded_range(monkeypatch,capsys):
    monkeypatch.setattr(sys,'argv',['teleop','--replay-test','--workspace-mm','100'])
    with pytest.raises(SystemExit):live.main()
    assert '5 mm bring-up' in capsys.readouterr().err


@pytest.mark.parametrize('workspace',[50,100])
def test_second_arm_executor_is_rejected_before_any_hardware_connection(tmp_path,monkeypatch,capsys,workspace):
    (tmp_path/'.state').mkdir();(tmp_path/'config').mkdir()
    site={'base_fixed':True,'independent_power_stop_reachable':True,'non_hand_support_ready':True,
          'hands_outside_workspace':True,'allowed_identification_channels':['can0','can1'],
          'workspace_100mm_clearance_confirmed_channels':['can0','can1']}
    (tmp_path/'config/live_site.json').write_text(json.dumps(site))
    monkeypatch.setattr(live,'ROOT',tmp_path)
    monkeypatch.setattr(sys,'argv',['teleop','--channel','can0','--execute','--workspace-mm',str(workspace)])
    monkeypatch.setitem(sys.modules,'nero_readonly',types.SimpleNamespace(
        connect_guarded=lambda *a,**k:pytest.fail('no hardware connection may be attempted')))
    monkeypatch.setitem(sys.modules,'oculus_reader',types.SimpleNamespace(OculusReader=object,quest_app_is_resumed=lambda *_:False))
    with (tmp_path/'.state/single_arm_executor.motion.lock').open('a') as held:
        fcntl.flock(held.fileno(),fcntl.LOCK_EX|fcntl.LOCK_NB)
        with pytest.raises(SystemExit):live.main()
    assert 'another arm executor' in capsys.readouterr().err


@pytest.mark.parametrize('workspace',[-1,0,4,301,1000])
def test_workspace_outside_validated_size_is_rejected_before_hardware(workspace,monkeypatch,capsys):
    monkeypatch.setattr(sys,'argv',['teleop','--workspace-mm',str(workspace)])
    monkeypatch.setitem(sys.modules,'nero_readonly',types.SimpleNamespace(
        connect_guarded=lambda *a,**k:pytest.fail('no hardware connection may be attempted')))
    monkeypatch.setitem(sys.modules,'oculus_reader',types.SimpleNamespace(OculusReader=object,quest_app_is_resumed=lambda *_:False))
    with pytest.raises(SystemExit):live.main()
    assert 'workspace-mm must be' in capsys.readouterr().err
