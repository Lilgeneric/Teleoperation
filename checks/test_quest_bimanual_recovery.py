import json
from dataclasses import asdict
from pathlib import Path
import sys
from types import SimpleNamespace

import numpy as np
import pytest

sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'scripts'))

from nero_pair_dispatch import ENCODER_AGE_NS, PairRejected
from quest_bimanual_deadline import after_guard_receipts, replay
import quest_bimanual_envelope as envelope
import quest_bimanual_recovery as recovery


def test_one_way_preview_authorizes_only_one_destination(tmp_path):
    path = tmp_path/'qualification.json'
    planned = tmp_path/'authorized'
    path.write_text(json.dumps(dict(completed=True,execute=False,physical_motion_frames=0,waypoints=113,
                                    execute_output=str(planned),read_only_sent_frames={'can0':0,'can1':0},
                                    preview={'shared_ticks':113})))
    args = SimpleNamespace(qualification=path,output=planned,confirm_scope=recovery.sha256(path),
                           supervised=True,site_clear=True)
    assert recovery.confirmed_preview(args)[0]==path
    args.output = tmp_path/'second-move'
    with pytest.raises(PairRejected,match='outside the confirmed'):
        recovery.confirmed_preview(args)
    assert not planned.exists()
    assert not args.output.exists()


def test_retained_stop_detects_a_new_operator_signal_without_clearing_it(tmp_path,monkeypatch):
    marker = tmp_path/'stop_live'
    marker.touch()
    monkeypatch.setattr(recovery,'STATE',tmp_path)
    stamp = recovery.stop_stamp()
    assert not recovery.stop_changed(stamp)
    marker.write_text('new stop')
    assert recovery.stop_changed(stamp)
    assert marker.read_text()=='new stop'


def test_guarded_retrace_preserves_the_ordered_submitted_path_and_rejects_a_distant_hold():
    path = np.zeros((4,7))
    path[:,0] = [0.,.001,.003,.002]
    submitted = {'can1':path,'can0':-path}
    models = {arm:SimpleNamespace(pose=lambda q:SimpleNamespace(translation=q[:3])) for arm in submitted}
    starts = {arm:q[-1].copy() for arm,q in submitted.items()}
    routes = recovery.retrace_outbound(starts,submitted,models)
    for arm,retrace in routes.items():
        previous = -1
        for target in submitted[arm][::-1]:
            hits = np.flatnonzero(np.all(retrace==target,axis=1) & (np.arange(len(retrace))>previous))
            assert len(hits)>0
            previous = hits[0]
        assert np.array_equal(retrace[-1],submitted[arm][0])
    starts['can0'][0]+=.01
    with pytest.raises(ValueError,match='last submitted target tolerance'):
        recovery.retrace_outbound(starts,submitted,models)


def test_per_arm_release_avoids_spending_right_arm_pacing_before_left_group():
    step = {'can1': np.r_[0,np.full(30,6_000_000)], 'can0': np.r_[0,np.full(30,16_500_000)]}
    costs = [dict(left_ready_after_release_ns=1_000_000,left_scope_ns=2_000_000,
                  between_ns=2_000_000,right_scope_ns=1_000_000)]
    budget = {'can1':2_000_000,'can0':2_000_000}
    shared = replay(step,costs,budget,0.,0)
    individual = replay(step,costs,budget,0.,0,independent_release=True)
    assert not shared['completed']
    assert individual['completed']
    assert individual['minimum_admission_margin_ms']>0.


def test_guarded_timing_combines_measured_gates_with_passive_preparation():
    from quest_bimanual_sdk_trial import combined_gate_delays

    passive = np.array([[3,2,1],[2,4,2]],dtype=np.int64)
    measured = np.array([[8,3],[1,1]],dtype=np.int64)
    prepare,gates = combined_gate_delays(passive,measured)
    np.testing.assert_array_equal(prepare,[3,2])
    np.testing.assert_array_equal(gates,[[5,3],[4,2]])


def test_after_guard_floor_preserves_left_timing_and_accounts_for_encoder_wait():
    steps = {'can1': [0,2_000_000], 'can0': [0,3_000_000]}
    costs = [dict(left_ready_after_release_ns=1_000_000,left_scope_ns=2_000_000,
                  between_ns=2_000_000,right_scope_ns=1_000_000)]
    budget = {'can1':2_000_000,'can0':2_000_000}
    ages = [{'can1':2_000_000,'can0':2_000_000}]

    original = after_guard_receipts(steps,costs,ages,budget,(0.,0.),0)
    paced = after_guard_receipts(steps,costs,ages,budget,(0.,12.),0)
    assert original['completed'] and paced['completed']
    assert original['sdk_return_ns'] == {'can1':[3_000_000,23_000_000],'can0':[6_000_000,26_000_000]}
    assert paced['sdk_return_ns'] == {'can1':[3_000_000,23_000_000],'can0':[13_000_000,33_000_000]}

    ages[0]['can0'] = ENCODER_AGE_NS-6_000_000
    rejected = after_guard_receipts(steps,costs,ages,budget,(0.,12.),0)
    assert rejected['pairs'] == 0
    assert rejected['min_sdk_margin_ms'] > 0.
    assert rejected['min_encoder_margin_ms'] < 0.


def test_guarded_deadline_retrace_requires_no_target_group_or_feedback_fault():
    budget = {'can1':8_000_000,'can0':6_000_000}
    fault = dict(reason='insufficient shared deadline for remaining SDK groups',arm='can1',
                 due_ns=0,deadline_ns=40_000_000,detected_ns=26_100_000,
                 transfers={},feedback_fault=None)
    assert recovery.guarded_pre_submit_fault(fault,budget)
    assert not recovery.guarded_pre_submit_fault(dict(fault,detected_ns=25_999_999),budget)
    assert not recovery.guarded_pre_submit_fault(dict(fault,arm='can0'),budget)
    assert not recovery.guarded_pre_submit_fault(dict(fault,transfers={'can1':{}}),budget)
    assert not recovery.guarded_pre_submit_fault(dict(fault,feedback_fault={'channel':'can1'}),budget)


def test_scoped_retrace_checks_original_joint_origins_with_reduced_speeds(tmp_path, monkeypatch):
    original = np.full(7,.1)
    archive = np.full(7,.12)
    incident = np.full(7,.2)
    axes = [30.,30.,30.,30.,60.,40.,60.]
    limits = recovery.Limits(125.,180.,30.,50.,20.,10)
    plan, certificate = (tmp_path/name for name in ('plan.json','certificate.json'))
    plan.write_text(json.dumps(dict(analysis_only=True)))
    certificate.write_text(json.dumps(dict(analysis_only=True,motion_output=False,plan_sha256=recovery.sha256(plan),
        mesh_boxes_mm={'can1':{'base':{'upper':[0.,0.,0.]}},'can0':{'base':{'lower':[0.,100.,0.]}}})))
    arms = ('can1','can0')
    monkeypatch.setattr(envelope,'plan_wrist_scopes',lambda _:dict.fromkeys(arms,dict(
        limits=asdict(limits),start_q_rad=archive.tolist(),joint_excursion_stop_deg=axes)))
    monkeypatch.setattr(envelope,'archived_route_folders',lambda _:dict.fromkeys(arms,plan))
    monkeypatch.setattr(envelope,'qualified_clock',lambda _:(dict(start_q_rad=archive.tolist(),mesh_stop_mm={}),None,None))
    monkeypatch.setattr(envelope,'load_site_rotation',lambda _:np.eye(3))
    monkeypatch.setattr(envelope,'PairedMeshEnvelope',lambda *args,**kw:None)
    monkeypatch.setattr(envelope.EnvelopeCorridor,'certify_targets',lambda *args:None)
    model = SimpleNamespace(pose=lambda q:q)
    corridors = {arm:recovery.Corridor(model,incident,limits,original) for arm in arms}
    mounts = dict.fromkeys(arms,np.eye(4))
    routes = dict.fromkeys(arms,np.stack((incident,original)))
    bounded,_ = envelope.guarded_corridors(corridors,plan,certificate,mounts,routes,
                                            recovery_speed_cap=recovery.LIMITS)
    for corridor in bounded.values():
        np.testing.assert_array_equal(corridor.start,incident)
        np.testing.assert_array_equal([center for center,_ in corridor.centers],[original,archive])
        np.testing.assert_allclose(np.rad2deg(corridor.joint_stop_rad),axes)
        assert (corridor.limits.tcp_mm,corridor.limits.tcp_speed_mm_s,corridor.limits.joint_speed_deg_s)==(125.,10.,5.)
