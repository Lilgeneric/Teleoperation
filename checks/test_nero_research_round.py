from collections import OrderedDict
import hashlib
import json
from pathlib import Path
import sys
from threading import Event
from types import SimpleNamespace

import numpy as np
import pytest

sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'scripts'))
from nero_research_round import (Corridor, Limits, MeshEnvelope, ResearchAuditLog, ResearchRejected, confirmed_workspace,
                                 decode_plan, preflight, recovery_hold_path, run_round, workspace_scope)
from nero_safe_teleop import Model as NeroModel, MotionRejected
from quest_research_batch import MonitoredJointFeedbackError, monitored_joint_vector


@pytest.mark.parametrize('age,quality',[(None,'missing'),(.2,'stale'),(-.02,'invalid_timestamp')])
def test_stationary_peer_stop_keeps_sdk_joint_vector_evidence(monkeypatch,age,quality):
    monkeypatch.setattr('quest_research_batch.time.time',lambda:100.)
    sample = None if age is None else SimpleNamespace(timestamp=100.-age,msg=[0.]*7)
    arm = SimpleNamespace(get_joint_angles=lambda:sample)
    with pytest.raises(MonitoredJointFeedbackError,match='joint feedback unavailable or stale') as error:
        monitored_joint_vector(arm)
    assert error.value.feedback_sample_quality == quality
    assert error.value.feedback_ages_s['sdk_joint_vector'] == (None if age is None else pytest.approx(age))
    sample = SimpleNamespace(timestamp=99.99,msg=[0.]*7)
    assert np.array_equal(monitored_joint_vector(arm),np.zeros(7))


class TestClock:
    __test__ = False

    def __init__(self):
        self.value = 10.

    def now(self):
        return self.value

    def wait(self, duration):
        self.value += duration


def test_temporary_workspace_confirmation_requires_the_exact_plan_and_supervision(tmp_path):
    path = tmp_path/'plan.json'
    plan = dict(channel='can0',source_clip_id='R3',limits={'tcp_mm':175},requires_workspace_confirmation=True,
                mesh_stop_mm={'horizontal':195,'down':95,'up':195})
    path.write_text(json.dumps(plan))
    digest = hashlib.sha256(path.read_bytes()).hexdigest()
    approval = dict(schema=1,path_and_cables_clear=True,empty_gripper=True,supervised=True,estop_accessible=True,
                    plans={digest:workspace_scope(plan)})
    assert confirmed_workspace(plan,path,approval)==175
    with pytest.raises(ValueError,match='operator workspace scope'):
        confirmed_workspace(plan,path,dict(approval,supervised=False))
    path.write_text(path.read_text()+' ')
    with pytest.raises(ValueError,match='operator workspace scope'):
        confirmed_workspace(plan,path,approval)


def test_research_audit_preserves_order_while_the_file_writer_is_blocked():
    entered,release = Event(),Event()
    delivered = []

    def blocking_write(line):
        entered.set()
        assert release.wait(1.)
        delivered.append(line)

    audit = ResearchAuditLog(SimpleNamespace(write=blocking_write,flush=lambda:None,close=lambda:None))
    audit.write('first\n')
    assert entered.wait(1.)
    audit.write('second\n')
    audit.check()
    assert delivered==[]
    release.set()
    assert audit.close() is None
    assert delivered==['first\n','second\n']


class Model:
    joint_speed = np.ones(7)
    linear_speed = 1.
    pin = SimpleNamespace(log3=lambda rotation:np.zeros(3))

    @staticmethod
    def pose(q):
        matrix = np.eye(4)
        matrix[0,3] = q[0]
        return SimpleNamespace(homogeneous=matrix,translation=matrix[:3,3],rotation=matrix[:3,:3])

    @staticmethod
    def validate(q, *, measured=False):
        return q


def make_plan():
    return dict(schema=1,channel='can1',start_q_rad=[0.]*7,
                q_rad=[[d]+[0.]*6 for d in (0.,.0001,.0002,.0004)],quest_sequences=[1,3,5,7],
                limits=dict(tcp_mm=5.,rotation_deg=5.,joint_deg=5.,tcp_speed_mm_s=30.,
                            joint_speed_deg_s=10.,controller_speed_percent=10))


def wrist_plan():
    plan = make_plan()
    plan['limits']['joint_deg'] = 30.
    return dict(plan,source_clip_id='L2',requires_workspace_confirmation=True,
                certified_adjacent_clearance=True,enforce_submit_speed=True,
                stationary_peer_q_rad=[0.]*7,mesh_stop_mm=dict(horizontal=195,down=95,up=195),
                joint_excursion_stop_deg=[30]*4+[60,40,60])


def test_proposed_wrist_scope_checks_feedback_by_axis_and_keeps_ordinary_corridor(monkeypatch):
    monkeypatch.setattr('nero_research_round.MeshEnvelope',lambda *args:None)
    plan = wrist_plan()
    *_, corridor = preflight(plan,'can1',Model(),.02)
    origin = np.zeros(7)
    wrist_pose = np.deg2rad([0,0,0,0,58,37,58])
    assert corridor.check_latest_feedback(wrist_pose,origin,wrist_pose,.04)
    for axis,outside in [(3,[0,0,31,0,0,0,0]), (5,[0,0,0,0,61,0,0]), (6,[0,0,0,0,0,41,0])]:
        measured = np.deg2rad(outside)
        with pytest.raises(ResearchRejected,match=rf'joint excursion outside approved corridor \(encoder J{axis} '):
            corridor.check_latest_feedback(measured,origin,measured,.04)
    ordinary = Corridor(Model(),origin,Limits(**plan['limits']))
    with pytest.raises(ResearchRejected,match='joint excursion outside approved corridor'):
        ordinary.check(wrist_pose,measured=True)


@pytest.mark.parametrize('edit',[
    {'requires_workspace_confirmation':False}, {'source_clip_id':'R2'}, {'closed_loop':{}},
    {'enforce_submit_speed':False}, {'reuse_waypoint_collision':True},
    {'joint_excursion_stop_deg':[31]+[30]*3+[60]*3},
    {'joint_excursion_stop_deg':[30]*4+[60,61,60]},
    {'joint_excursion_stop_deg':[30]*4+[60,True,60]},
])
def test_wrist_scope_rejects_unqualified_or_widened_plans(edit):
    with pytest.raises(ValueError,match='wrist scope|per-axis research'):
        decode_plan(dict(wrist_plan(),**edit),'can1')


@pytest.mark.parametrize('radius',[0.,125.])
def test_wrist_approval_binds_every_axis_and_returns_only_an_explicit_tcp_override(tmp_path,radius):
    path = tmp_path/'plan.json'
    plan = wrist_plan()
    if radius:
        plan.update(channel='can0',source_clip_id='R2',tcp_radius_override_mm=radius)
        plan['limits']['tcp_mm'] = radius
    decode_plan(plan,plan['channel'])
    path.write_text(json.dumps(plan))
    digest = hashlib.sha256(path.read_bytes()).hexdigest()
    scope = workspace_scope(plan)
    approval = dict(schema=1,path_and_cables_clear=True,empty_gripper=True,supervised=True,estop_accessible=True,
                    plans={digest:scope})
    assert confirmed_workspace(plan,path,approval)==radius
    approval['plans'][digest] = dict(scope,joint_excursion_stop_deg=[30]*4+[60,39,60])
    with pytest.raises(ValueError,match='operator workspace scope'):
        confirmed_workspace(plan,path,approval)
    if radius:
        approval['plans'][digest] = dict(scope,tcp_radius_override_mm=120.)
        with pytest.raises(ValueError,match='operator workspace scope'):
            confirmed_workspace(plan,path,approval)
        with pytest.raises(ValueError,match='combined TCP radius and wrist scope'):
            decode_plan(dict(plan,tcp_radius_override_mm=120.),'can0')


def exercise(plan, execute, *, fail_after=None, offset=0., abandon_after=None, plan_target=None, late_at=None,
             commit_slips_s=None,audit_slips_s=None):
    clock = TestClock()
    routes, logs = [], []
    state = np.array([offset]+[0.]*6)

    def read():
        if fail_after is not None and len(routes)>=fail_after:
            raise ResearchRejected('feedback interrupted')
        return state.copy(),round(clock.now()*1e9)

    def commit(target, deadline, corridor, checked, stages):
        assert clock.now() <= deadline
        assert np.array_equal(checked,state)
        assert stages['deadline_ns'] == round(deadline*1e9)
        routes.append(target[0])
        state[:] = target
        if len(routes)==late_at:
            clock.wait(.05)
        if commit_slips_s and len(routes) in commit_slips_s:
            clock.wait(commit_slips_s[len(routes)])
        return clock.now()

    def audit(event, **fields):
        logs.append((event, fields))
        if event=='research_waypoint' and audit_slips_s:
            clock.wait(audit_slips_s.get((fields['phase'],fields['index']),0.))

    def run():
        return run_round(plan,'can1',Model(),execute=execute,read=read,commit=commit,
                         begin=lambda:None,audit=audit,period=.02,
                         stop=lambda:abandon_after is not None and len(routes)>=abandon_after,
                         plan_target=plan_target,clock=clock.now,wait=clock.wait)
    return run,routes,logs


def test_preview_never_submits_and_does_not_claim_measured_return():
    run,routes,events = exercise(make_plan(),False)
    run()
    assert routes==[]
    assert events[-1]==('research_complete',{'return_verified':False})
    assert len([event for event,data in events if event=='research_waypoint' and data['phase']=='return'])==4


def test_preview_uses_pre_audit_submission_time_for_speed_pacing():
    plan = dict(make_plan(),enforce_submit_speed=True)
    run,routes,events = exercise(plan,False,audit_slips_s={('test',0):.059})
    run()
    assert routes==[]
    assert events[-1]==('research_complete',{'return_verified':False})


def test_full_corridor_preview_cannot_execute():
    plan = dict(make_plan(),zero_motion_only=True)
    run,routes,events = exercise(plan,True)
    with pytest.raises(ResearchRejected,match='research preview plan is read-only'):
        run()
    assert not routes
    assert not events


def test_recovery_preview_is_one_way_and_can_only_run_without_motion():
    plan = make_plan()
    plan.update(operation='recovery-preview',recovery_goal_q_rad=plan['q_rad'][-1])
    run,routes,events = exercise(plan,False)
    run()
    assert not routes
    points = [row for event,row in events if event=='research_waypoint']
    assert [row['q_target'] for row in points]==plan['q_rad']
    assert all(row['phase']=='recovery' and row['sent_ns'] is None for row in points)
    assert events[-1]==('research_complete',{'return_verified':False,'recovery_goal_previewed':True,'recovery_verified':False})
    run,routes,_ = exercise(plan,True)
    with pytest.raises(ResearchRejected,match='recovery preview is read-only'):
        run()
    assert not routes


def test_recovery_stops_at_the_goal_and_verifies_it_without_a_reverse_leg():
    plan = make_plan()
    plan['limits']['tcp_speed_mm_s'] = 10.
    plan['limits']['joint_speed_deg_s'] = 5.
    plan.update(operation='recovery',recovery_goal_q_rad=plan['q_rad'][-1])
    run,routes,events = exercise(plan,True)
    run()
    assert routes==[0.,.0001,.0002,.0004]
    measured = [row for event,row in events if event=='research_feedback' and row['phase']=='recovery_goal_verified']
    assert measured[-1]['measured_ns']-measured[0]['measured_ns']>=300_000_000
    assert events[-1]==('research_complete',{'return_verified':False,'recovery_goal_previewed':False,'recovery_verified':True})


def test_recovery_mesh_envelope_is_anchored_to_the_original_hold(monkeypatch):
    import nero_research_round
    import nero_safe_teleop

    plan = make_plan()
    plan['limits'].update(tcp_speed_mm_s=10.,joint_speed_deg_s=5.)
    original = plan['q_rad'][-1]
    plan.update(operation='recovery',recovery_goal_q_rad=original,
                mesh_stop_mm=dict(down=1.,horizontal=1.,up=1.),certified_adjacent_clearance=True)
    anchors = []

    def build_envelope(model, origin, up, limits):
        anchors.append(origin.tolist())
        return SimpleNamespace(check=lambda q, measured:None)

    monkeypatch.setattr(nero_research_round,'MeshEnvelope',build_envelope)
    monkeypatch.setattr(nero_safe_teleop,'load_site_rotation',lambda channel:np.eye(3))
    preflight(plan,'can1',Model(),.02)
    assert anchors==[original]


def test_recovery_uses_the_unchanged_incident_hold(tmp_path):
    manifest = tmp_path/'manifest.json'
    manifest.write_text(json.dumps(dict(mode='live',channel='can1',enabled_by_this_session=True,
                                        final_enabled_feedback=[True]*7,final_hold_joints_rad=[0.]*7,
                                        error='test: MOVE_J exceeded the waypoint deadline')))
    plan = dict(make_plan(),recovery_hold_manifest=str(manifest),
                recovery_hold_sha256=hashlib.sha256(manifest.read_bytes()).hexdigest())
    assert recovery_hold_path(plan)==tmp_path
    manifest.write_text('{}')
    with pytest.raises(ValueError,match='HOLD record changed'):
        recovery_hold_path(plan)


def test_recovery_requires_the_matching_stationary_peer_feedback_stop(tmp_path):
    folder = tmp_path/'01_01_can1'
    folder.mkdir()
    manifest = folder/'manifest.json'
    manifest.write_text(json.dumps(dict(mode='live',channel='can1',enabled_by_this_session=True,
                                        final_enabled_feedback=[True]*7,final_hold_joints_rad=[0.]*7,
                                        error='research session stopped')))
    fault = tmp_path/'motion_inhibited.json'
    record = dict(channel='can0',reason='monitored arm joint feedback unavailable or stale',
                  details={'stage':'during_worker'})
    fault.write_text(json.dumps(record))
    result = tmp_path/'result.json'
    result.write_text(json.dumps(dict(execute=True,completed=False,rounds=[dict(
        channel='can1',folder=folder.name,actions_applied=True,return_verified=False,
        returncode=1,test_waypoints=100,return_waypoints=12)])))
    stop = tmp_path/'stop'
    stop.touch()
    evidence = dict(interlock_sha256=hashlib.sha256(fault.read_bytes()).hexdigest(),
                    result_sha256=hashlib.sha256(result.read_bytes()).hexdigest())
    plan = dict(make_plan(),recovery_hold_manifest=str(manifest),
                recovery_hold_sha256=hashlib.sha256(manifest.read_bytes()).hexdigest(),
                recovery_peer_feedback_stop=evidence)
    assert recovery_hold_path(plan)==folder
    stop.unlink()
    with pytest.raises(ValueError,match='feedback stop changed'):
        recovery_hold_path(plan)
    stop.touch()
    fault.write_text(json.dumps(dict(record,channel='can1')))
    evidence['interlock_sha256'] = hashlib.sha256(fault.read_bytes()).hexdigest()
    with pytest.raises(ValueError,match='stationary peer feedback stop'):
        recovery_hold_path(plan)


def test_round_must_retrace_and_settle_before_return_success():
    run,routes,events = exercise(make_plan(),True)
    run()
    assert routes==[0.,.0001,.0002,.0004,.0004,.0002,.0001,0.]
    assert events[-1]==('research_complete',{'return_verified':True})
    samples = [d['measured_ns'] for event,d in events if event=='research_feedback' and d['phase']=='start_verified']
    assert samples[-1]-samples[0]>=300_000_000


def test_feedback_failure_latches_round_before_return():
    run,routes,events = exercise(make_plan(),True,fail_after=2)
    with pytest.raises(ResearchRejected,match='feedback interrupted'):
        run()
    assert routes==[0.,.0001]
    assert not any(event=='research_complete' for event,_ in events)
    event, interrupted = events[-1]
    assert event=='research_waypoint_rejected' and interrupted['index']==2
    assert 'initial_feedback_ns' not in interrupted['stages']
    assert interrupted['stages']['deadline_ns']>interrupted['tick_ns']


def test_mesh_encoder_gate_checks_feedback_again_before_submission(monkeypatch):
    readings = []

    def displacement(_, q):
        readings.append(q[0])
        return np.array([0.,q[0]*1000.,0.])

    monkeypatch.setattr(MeshEnvelope,'displacement_mm',displacement)
    mesh = MeshEnvelope.__new__(MeshEnvelope)
    mesh.limits_mm = np.array([1.,1.,1.])
    start = np.zeros(7)
    latest = np.array([.002]+[0.]*6)
    corridor = Corridor(Model(),start,Limits(**make_plan()['limits']),mesh_envelope=mesh)
    assert not corridor.check_latest_feedback(start.copy(),start,start,.04)
    assert not readings
    with pytest.raises(ResearchRejected,match='encoder horizontal mesh displacement 2.00 mm'):
        corridor.check_latest_feedback(latest,start,start,.04)
    assert readings==[.002]


def test_initial_mismatch_rejects_before_emitting_waypoints():
    run,routes,_ = exercise(make_plan(),True,offset=.003)
    with pytest.raises(ResearchRejected,match='recorded research start differs'):
        run()
    assert routes==[]


def test_stop_during_return_prevents_later_waypoints():
    run,routes,events = exercise(make_plan(),True,abandon_after=5)
    with pytest.raises(ResearchRejected,match='research session stopped'):
        run()
    assert routes==[0.,.0001,.0002,.0004,.0004]
    assert not any(event=='research_complete' for event,_ in events)


def test_live_replanning_returns_over_the_actual_checked_path():
    measured_inputs = []

    def replan(index, measured):
        measured_inputs.append(measured[0])
        return measured+np.array([.00005]+[0.]*6)

    run,routes,events = exercise(make_plan(),True,plan_target=replan)
    run()
    assert measured_inputs==pytest.approx([0.,0.,.00005,.0001])
    assert routes==pytest.approx([0.,.00005,.0001,.00015,.00015,.0001,.00005,0.])
    assert events[-1]==('research_complete',{'return_verified':True})


def test_late_move_j_is_audited_and_stops_without_return():
    run,routes,events = exercise(make_plan(),True,late_at=2)
    with pytest.raises(ResearchRejected,match='MOVE_J exceeded the waypoint deadline'):
        run()
    assert routes==[0.,.0001]
    late = events[-1][1]
    assert events[-1][0]=='research_waypoint' and late['deadline_missed']
    assert late['sent_ns']>late['stages']['deadline_ns']
    assert not any(event=='research_complete' for event,_ in events)


def test_forward_pacing_preserves_first_last_and_return_without_extending_deadlines():
    plan = dict(make_plan(),forward_submit_offset_s=.014)
    run,routes,events = exercise(plan,True)
    run()
    targets = [fields for event,fields in events if event=='research_waypoint']
    assert routes == [0.,.0001,.0002,.0004,.0004,.0002,.0001,0.]
    delays = [row['sent_ns']-row['tick_ns'] for row in targets]
    assert delays == [0,14_000_000,14_000_000,666_667,0,0,0,0]
    assert 'pacing_ready_ns' not in targets[3]['stages']
    assert targets[3]['sent_ns']==targets[3]['stages']['speed_bound_ready_ns']
    assert all(row['deadline_missed'] is False for row in targets)
    assert all(row['stages']['deadline_ns']-row['stages']['scheduled_tick_ns']==40_000_000 for row in targets)


def test_pacing_cannot_consume_a_full_control_period():
    plan = dict(make_plan(),forward_submit_offset_s=.02)
    run,routes,_ = exercise(plan,True)
    with pytest.raises(ValueError,match='shorter than one control period'):
        run()
    assert not routes


def test_minimum_forward_spacing_uses_the_previous_actual_sdk_return():
    plan = dict(make_plan(),forward_min_submit_s=.015)
    run,routes,events = exercise(plan,True,commit_slips_s={2:.017})
    run()
    points = [r for event,r in events if event=='research_waypoint']
    assert routes==[0.,.0001,.0002,.0004,.0004,.0002,.0001,0.]
    assert points[2]['stages']['spacing_previous_ns']==points[1]['sent_ns']
    assert points[2]['sent_ns']-points[1]['sent_ns']==15_000_000
    assert points[2]['sent_ns']==points[2]['stages']['submit_timing_ready_ns']
    assert all('spacing_previous_ns' not in r['stages'] for r in points[3:])
    assert all(not r['deadline_missed'] for r in points)


def test_speed_bound_applies_to_baseline_and_return_after_late_sdk_returns():
    plan = dict(make_plan(),enforce_submit_speed=True)
    run,routes,events = exercise(plan,True,commit_slips_s={1:.019,6:.039})
    run()
    points = [r for event,r in events if event=='research_waypoint']
    assert routes==[0.,.0001,.0002,.0004,.0004,.0002,.0001,0.]
    for i in (1,6):
        actual_ns = points[i]['sent_ns']-points[i-1]['sent_ns']
        minimum_ns = round(abs(routes[i]-routes[i-1])/.03*1e9)
        assert actual_ns>=minimum_ns
        assert points[i]['sent_ns']==points[i]['stages']['speed_bound_ready_ns']
        assert 'pacing_ready_ns' not in points[i]['stages']


def test_waypoint_collision_reuse_clears_between_reads_and_restores_on_fault():
    plan = dict(make_plan(),reuse_waypoint_collision=True)
    model = Model()
    previous_cache = OrderedDict()
    model.collision_cache = previous_cache
    clock = TestClock()
    reads,commits = [],[]

    def read():
        reads.append(model.collision_cache)
        assert not model.collision_cache
        if len(commits)==2:
            raise ResearchRejected('feedback interrupted')
        return np.zeros(7),round(clock.now()*1e9)

    def commit(target, *unused):
        assert model.collision_cache is not previous_cache
        model.collision_cache[target.tobytes()] = None
        commits.append(target)
        return clock.now()

    with pytest.raises(ResearchRejected,match='feedback interrupted'):
        run_round(plan,'can1',model,execute=True,read=read,commit=commit,begin=lambda:None,
                  audit=lambda *args,**kwargs:None,stop=lambda:False,period=.02,clock=clock.now,wait=clock.wait)
    assert len(commits)==2
    assert reads[0] is previous_cache and reads[1] is reads[-1]
    assert model.collision_cache is previous_cache and not previous_cache


def test_stop_while_waiting_for_forward_pacing_prevents_submission():
    plan = dict(make_plan(),forward_submit_offset_s=.014)
    clock = TestClock()
    sent, events = [], []

    def commit(target, deadline, corridor, checked, stages):
        sent.append(clock.now())
        return clock.now()

    with pytest.raises(ResearchRejected,match='research session stopped'):
        run_round(plan,'can1',Model(),execute=True,read=lambda:(np.zeros(7),round(clock.now()*1e9)),
                  commit=commit,begin=lambda:None,audit=lambda event,**fields:events.append((event,fields)),
                  stop=lambda:bool(sent) and clock.now()>=sent[0]+.025,period=.02,clock=clock.now,wait=clock.wait)
    assert len(sent)==1
    event, fields = events[-1]
    assert event=='research_waypoint_rejected' and fields['index']==1
    assert 'pacing_ready_ns' not in fields['stages']


def test_latest_feedback_skips_geometry_only_for_the_same_joint_vector(monkeypatch):
    start = np.zeros(7)
    corridor = Corridor(Model(),start,Limits(**make_plan()['limits']))
    calls = []
    monkeypatch.setattr(corridor,'check',lambda q, *, measured: calls.append(('check',q[0],measured)))
    monkeypatch.setattr(corridor,'path',lambda q, _, *, measured: calls.append(('path',q[0],measured)))
    assert not corridor.check_latest_feedback(start.copy(),start,start,.04)
    assert not calls
    latest = start.copy()
    latest[0] = 1e-5
    assert corridor.check_latest_feedback(latest,start,start,.04)
    assert calls==[('check',1e-5,True),('path',1e-5,True)]
    with pytest.raises(ResearchRejected,match='latest encoder lead'):
        corridor.check_latest_feedback(start,start,np.ones(7),.04)


def test_collision_cache_requires_exact_success_and_keeps_joint_limits():
    model = NeroModel.__new__(NeroModel)
    model.lower, model.upper = -np.ones(7),np.ones(7)
    model.collision_cache = OrderedDict()
    model.model = model.data = model.geom = model.geometry_data = None
    visited = []
    model.pin = SimpleNamespace(forwardKinematics=lambda _,__,q:visited.append(q[0]),
                                updateGeometryPlacements=lambda *args:None,
                                computeCollisions=lambda *args:visited[-1]>.5)
    q0, q1, contact = (np.array([angle]+[0.]*6) for angle in (0.,.01,.75))
    model.validate(q0)
    model.validate(q0.copy())
    model.validate(q1)
    for _ in range(2):
        with pytest.raises(MotionRejected,match='configured self-collision pair'):
            model.validate(contact)
    model.upper[0] = .001
    with pytest.raises(MotionRejected,match='command joint limit'):
        model.validate(q1)
    assert visited==[0.,.01,.75,.75]
