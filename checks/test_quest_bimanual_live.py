"""Admission and stop checks for the scoped paired hardware entry point."""

from collections import OrderedDict
from contextlib import contextmanager, nullcontext
import hashlib
import json
from pathlib import Path
import socket
import sys
from threading import Event
import time
from types import SimpleNamespace

import can
import numpy as np
import pytest

sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'scripts'))

import quest_bimanual_live as live
from nero_pair_dispatch import (ENCODER_AGE_NS, GUARDED_PREPARATION_LEAD_NS, PERIOD_NS, EncoderSample,
                                PairRejected, checked_encoder)
from nero_readonly import ReadOnlySendGuard
from nero_research_round import Corridor, Limits, ResearchRejected
from nero_safe_teleop import CONTROL_PERIOD_S
from quest_bimanual_envelope import EnvelopeCorridor, PairedMeshEnvelope
from quest_bimanual_scope import route_corridor


def test_real_scope_requires_exact_confirmation_before_opening_hardware(tmp_path, monkeypatch):
    path = tmp_path/'qualification.json'
    path.write_text('{}')
    args = SimpleNamespace(qualification=path,output=tmp_path/'motion',site_clear=True,supervised=True,
                           confirm_scope='unmatched')
    monkeypatch.setattr(live,'hardware_lock',lambda:pytest.fail('unapproved requests must not own the device'))
    with pytest.raises(PairRejected,match='scope confirmation does not match'):
        live.execute(args,Event())
    assert not args.output.exists()
    args.confirm_scope = hashlib.sha256(path.read_bytes()).hexdigest()
    args.supervised = False
    with pytest.raises(PairRejected,match='supervision'):
        live.execute(args,Event())
    assert not args.output.exists()


def test_full_route_virtual_analysis_cannot_qualify_live_replay(tmp_path):
    path = tmp_path/'result.json'
    path.write_text(json.dumps(dict(completed=True,virtual_can=True,physical_can_frames=0,analysis_only=True)))
    with pytest.raises(PairRejected,match='matching completed virtual SDK'):
        live.matching_virtual(tmp_path/'preview.json',path,tmp_path/'fit.json',10220)


def test_archived_wrist_limit_is_relative_to_both_start_poses():
    pose = SimpleNamespace(translation=np.zeros(3),rotation=np.eye(3))
    model = SimpleNamespace(pose=lambda _:pose,validate=lambda q,**_:q,
                            pin=SimpleNamespace(log3=lambda _:np.zeros(3)))
    limits = Limits(125.,180.,30.,50.,20.,10)
    scope = dict(limits=dict(tcp_mm=300.,rotation_deg=180.,joint_deg=30.,tcp_speed_mm_s=50.,
                             joint_speed_deg_s=20.,controller_speed_percent=10),
                 joint_excursion_stop_deg=[30.,30.,30.,30.,60.,40.,60.],start_q_rad=np.zeros(7).tolist())
    def joint5(degrees):
        q = np.zeros(7)
        q[4] = np.deg2rad(degrees)
        return q

    corridor = route_corridor(model,joint5(1.),limits,scope)
    assert corridor.limits.tcp_mm==300.
    corridor.check(joint5(59.9),measured=True)
    with pytest.raises(ResearchRejected,match='encoder J5'):
        corridor.check(joint5(60.1),measured=True)
    with pytest.raises(ResearchRejected,match='target J5'):
        corridor.check(joint5(-59.9))


@pytest.mark.parametrize('per_arm',[False,True])
def test_guarded_qualification_binds_envelope_and_one_complete_round(tmp_path,per_arm):
    path = tmp_path/'qualification.json'
    evidence = tmp_path/'envelope.json'
    evidence.write_text('{}')
    leaf = tmp_path/'events.jsonl'
    leaf.write_text('preview\n')
    scope = dict(mesh_envelope=live.ref(evidence),mesh_guard={},route_ticks=10220,phases_ms=[0],per_arm_release=per_arm)
    output = tmp_path/'live'
    row = dict(phase_ms=0,target_sha256='one-route',audit=live.ref(leaf),shared_ticks=10220,
               stationary_hold_verified_before_after=True,mesh_guards=dict.fromkeys(live.CHANNELS,{}))
    proof = dict(completed=True,execute=False,motion_frames=0,implementation_sha256=live.implementation(),
                 execute_output=str(output),scope=scope,rounds=[row],evidence={'mesh_envelope':live.ref(evidence)})
    path.write_text(json.dumps(proof))
    args = SimpleNamespace(qualification=path,output=output,site_clear=True,supervised=True,
                           confirm_scope=live.sha256(path))
    assert live.validate_approval(args)['confirmed_sha256']==args.confirm_scope
    proof['evidence']['mesh_envelope']['sha256'] = 'swapped'
    path.write_text(json.dumps(proof))
    args.confirm_scope = live.sha256(path)
    with pytest.raises(PairRejected,match='does not bind'):
        live.validate_approval(args)


def test_guarded_per_arm_virtual_match_requires_shared_deadline_fault_evidence(tmp_path):
    fit,mesh,trace,virtual = (tmp_path/name for name in ('fit.json','mesh.json','trace.json','virtual.json'))
    fit.write_text(json.dumps(dict(sdk_duration_ms={'can1':{'max':7.92},'can0':{'max':4.06}})))
    mesh.write_text('{}')
    passive_dir = tmp_path/'passive'
    passive_dir.mkdir()
    passive = passive_dir/'result.json'
    scope = {'mesh_limits':'fixed'}
    passive.write_text(json.dumps(dict(rounds=[dict(repeat=1,geometry='certified')],
                                      qualification=dict(certified=dict(mesh_guard_scope=scope)))))
    trace.write_text(json.dumps({key:live.ref(mesh) for key in ('incident','incident_events','original')}))
    proof = dict(completed=True,virtual_can=True,physical_can_frames=0,analysis_only=True,per_arm_release=True,
                 fit_sha256=live.sha256(fit),implementation_sha256=live.implementation(),
                 paired_mesh_envelope=live.ref(mesh),deadline_trace=live.ref(trace),
                 faults=[dict(injected_fault=fault,fault_verified=True) for fault in live.FAULTS])
    trial = dict(pace_ms=0.,repeat=1,return_verified=True,completed_pairs=3,per_arm_release=True,
                 sdk_budget_ns={'can1':7_920_000,'can0':6_000_000},
                 mesh_guards={arm:dict(minimum_segment_margin_mm={'down':5.}) for arm in live.CHANNELS},
                 virtual_sdk_frames={arm:dict(setup=1,target=12,hold=0) for arm in live.CHANNELS})
    proof['windows'] = [dict(preview=str(passive_dir),preview_sha256=live.sha256(passive),mesh_guard_scope=scope,
                             rounds=[dict(trial,trace_offset=offset) for offset in live.DEADLINE_TRACE_OFFSETS])]
    proof['active_faults'] = [dict(fault_phase=phase,injected_fault=fault,per_arm_release=True,fault_verified=True)
                              for phase in ('outbound','return') for fault in live.ACTIVE_MOTION_FAULTS]
    virtual.write_text(json.dumps(proof))
    live.matching_virtual(passive,virtual,fit,3,True,mesh_envelope=mesh)
    proof['windows'][0]['preparation_lead_ns'] = GUARDED_PREPARATION_LEAD_NS
    virtual.write_text(json.dumps(proof))
    with pytest.raises(PairRejected,match='different preparation clocks'):
        live.matching_virtual(passive,virtual,fit,3,True,mesh_envelope=mesh)
    proof['windows'][0]['preparation_lead_ns'] = 0
    proof['active_faults'].pop()
    virtual.write_text(json.dumps(proof))
    with pytest.raises(PairRejected,match='in-motion fault checks'):
        live.matching_virtual(passive,virtual,fit,3,True,mesh_envelope=mesh)


def test_paired_mesh_guard_accounts_for_between_pose_curvature():
    envelope = PairedMeshEnvelope.__new__(PairedMeshEnvelope)
    envelope.max_radius_mm = 500.
    envelope.minimum_segment_margin = np.full(4,np.inf)
    envelope.segments_checked = 0
    envelope.reuse_vertex_bounds = False
    envelope.margins = lambda q:np.array([.2,8.,8.,40.])
    first = np.zeros(7)
    last = np.full(7,.01)
    envelope.check(first,measured=True)
    envelope.check(last,measured=False)
    with pytest.raises(ResearchRejected,match='encoder-to-target path down'):
        envelope.check_segment(first,last,measured=True)


def test_mesh_arc_certificate_reuses_exact_anchor_and_rechecks_uncertain_segment():
    envelope = PairedMeshEnvelope.__new__(PairedMeshEnvelope)
    envelope.reuse_vertex_bounds = True
    envelope.max_radius_mm = 100.
    envelope.radii_mm = np.full((1,7),100.)
    envelope.cache = OrderedDict()
    envelope.planned_margins = {}
    envelope.reset_measurements()
    anchors = []

    def exact_geometry(q):
        anchors.append(q.copy())
        return np.array([.501,8.,8.,40.])

    envelope.exact_geometry = exact_geometry
    first = np.zeros(7)
    inside = np.r_[.005, np.zeros(6)]
    envelope.check(first,measured=True)
    envelope.check(inside,measured=True)
    assert len(anchors)==1
    assert envelope.certified_reuses==1
    # The endpoint bounds are positive, but the chord allowance no longer
    # fits the reused endpoint. Recompute vertices before deciding the segment.
    envelope.check_segment(first,inside,measured=True)
    assert envelope.segment_exact_fallbacks==0
    nearby = np.r_[.0050099,np.zeros(6)]
    envelope.check_segment(first,nearby,measured=True)
    assert envelope.segment_exact_fallbacks==1
    assert np.array_equal(anchors[1],nearby)
    assert envelope.minimum_segment_margin[0]>0.

def test_exact_planned_mesh_margins_survive_the_runtime_reset_and_keep_segment_checks():
    envelope = PairedMeshEnvelope.__new__(PairedMeshEnvelope)
    envelope.reuse_vertex_bounds = False
    envelope.max_radius_mm = 500.
    envelope.cache = OrderedDict()
    envelope.reset_measurements()
    evaluations = []

    def exact_geometry(q):
        evaluations.append(q.copy())
        return np.array([.2,8.,8.,40.])

    envelope.exact_geometry = exact_geometry
    first = np.zeros(7)
    last = np.full(7,.01)
    envelope.cache_targets(np.array([first,last,last]),lambda:False)
    assert len(evaluations)==2
    envelope.reset_measurements()
    assert not envelope.margins(last,exact=True).flags.writeable
    with pytest.raises(ResearchRejected,match='encoder-to-target path down'):
        envelope.check_segment(first,last,measured=True)
    assert len(evaluations)==2
    moved = first.copy()
    moved[0] = .001
    envelope.check(moved,measured=True)
    assert len(evaluations)==3
    np.testing.assert_array_equal(evaluations[-1],moved)


def test_paired_group_rejects_feedback_that_expires_during_geometry():
    now = 1_000_000_000

    def wait(seconds):
        nonlocal now
        now += round(seconds*1e9)

    def sample():
        return EncoderSample(np.zeros(7),now-ENCODER_AGE_NS+1_000_000,now)

    def validate_lead(*_a, **_kw):
        wait(.002)

    limits = Limits(25.,8.,6.,50.,20.,10)
    routes = {arm:np.zeros((4,7)) for arm in live.CHANNELS}
    corridors = {arm:Corridor(StationaryModel(),q[0],limits) for arm,q in routes.items()}
    corridors['can1'].check_latest_feedback = validate_lead
    ports = {arm:SimpleNamespace(read=sample,submit=lambda *_:pytest.fail('encoder already expired'))
             for arm in live.CHANNELS}
    budgets = dict.fromkeys(live.CHANNELS,1_000_000)
    result = live.run_pair(routes,3,1,corridors,ports,budgets,0,lambda:False,lambda *_a,**_kw:None,
                           lambda _fault:None,clock=lambda:now,wait=wait)
    assert result['fault']['reason']=='paired encoder expired during pre-submit geometry'
    assert result['fault']['transfers']=={}
    stages = result['fault']['stages']
    assert stages['wake_ns']<=stages['initial_feedback_checked_ns']<=stages['candidate_checked_ns']
    assert set(stages['gates'])=={'can1'}
    gate = stages['gates']['can1']
    assert stages['candidate_checked_ns']<=gate['start_ns']<=gate['feedback_checked_ns']
    assert gate['ready_ns']-gate['feedback_checked_ns']==2_000_000
    assert gate['encoder_cutoff_ns']<gate['ready_ns']<gate['sdk_cutoff_ns']


def test_mesh_certificate_reuses_only_exact_planned_edges_and_never_feedback():
    checked = []
    envelope = SimpleNamespace(
        check=lambda q,measured:checked.append(('pose',measured,tuple(q))),
        check_segment=lambda first,last,measured:checked.append(('edge',measured,tuple(first),tuple(last))),
        reset_measurements=lambda:None)
    route = np.zeros((2,7))
    route[1,0] = .001
    corridor = EnvelopeCorridor(StationaryModel(),route[0],Limits(25.,8.,6.,50.,20.,10),mesh_envelope=envelope)
    corridor.certify_targets(route,lambda:False)
    checked.clear()
    corridor.step(route[0].copy(),route[1].copy(),CONTROL_PERIOD_S)
    assert not checked
    corridor.check(route[1],measured=True)
    corridor.path(route[0],route[1],measured=True)
    corridor.step(route[1],route[0],CONTROL_PERIOD_S)
    assert [row[:2] for row in checked]==[('pose',True),('edge',True),('edge',False)]


@pytest.mark.parametrize('drift',[None,'implementation','phase','evidence','output','incomplete'])
@pytest.mark.parametrize('per_arm',[False,True])
def test_approved_scope_covers_exact_code_rounds_and_logs(tmp_path, monkeypatch, drift, per_arm):
    path = tmp_path/'qualification.json'
    output = tmp_path/'motion'
    code = {'worker.py':'intended'}
    monkeypatch.setattr(live,'implementation',lambda:code)
    leaf = tmp_path/'audit.jsonl'
    leaf.write_text('preview\n')
    phases = live.PER_ARM_PHASES_MS if per_arm else live.PHASES_MS
    rounds = [dict(phase_ms=phase, target_sha256='same', audit=live.ref(leaf), shared_ticks=349,
                   stationary_hold_verified_before_after=True) for phase in phases]
    report = dict(completed=True,execute=False,motion_frames=0,implementation_sha256=code.copy(),
                  execute_output=str(output),scope=dict(route_ticks=349,phases_ms=list(phases),
                                                       per_arm_release=per_arm),rounds=rounds)
    if drift=='implementation':
        report['implementation_sha256']['worker.py'] = 'different'
    if drift=='phase':
        rounds[0]['phase_ms'] = 5
    if drift=='output':
        report['execute_output'] = str(tmp_path/'another_batch')
    if drift=='incomplete':
        rounds[-1]['shared_ticks'] -= 1
    if drift=='evidence':
        leaf.write_text('changed\n')
    path.write_text(json.dumps(report))
    args = SimpleNamespace(qualification=path,output=output,site_clear=True,supervised=True,
                           confirm_scope=live.sha256(path))
    if drift:
        with pytest.raises(PairRejected):
            live.validate_approval(args)
    else:
        assert live.validate_approval(args)['confirmed_sha256']==args.confirm_scope
    assert not output.exists()


def test_motion_admission_keeps_stop_used_for_read_only_qualification(tmp_path,monkeypatch):
    path = tmp_path/'qualification.json'
    path.write_text('{}')
    marker = tmp_path/'stop_live'
    marker.touch()
    approved = {'confirmed_sha256':live.sha256(path),'retained_stop':live.stop_file_signature(marker)}
    args = SimpleNamespace(qualification=path,output=tmp_path/'motion')
    monkeypatch.setattr(live,'STATE',tmp_path)
    monkeypatch.setattr(live,'validate_approval',lambda _:approved)
    monkeypatch.setattr(live,'hardware_lock',nullcontext)
    monkeypatch.setattr(live,'site_check',lambda:pytest.fail('STOP must prevent admission to the robot'))
    result = live.execute(args,Event())
    assert result['completed'] is False
    assert result['motion_frames']==0
    assert 'operator STOP' in result['error']
    assert live.stop_file_signature(marker)==approved['retained_stop']


def test_geometry_reuse_keeps_encoder_freshness_and_rechecks_changed_angles():
    now = 1_000_000_000
    q = np.zeros(7)
    current = [EncoderSample(q,now,now)]
    checks = []
    port = SimpleNamespace(read=lambda:current[0])
    corridor = SimpleNamespace(check=lambda value,measured:checks.append(tuple(value)) or tuple(value))
    read = lambda verified=None:checked_encoder('can1',port,corridor,lambda:now,verified=verified)
    cached = read()
    current[0] = EncoderSample(q.copy(),now-100,now)
    assert read(cached)[1]==tuple(q)
    assert len(checks)==1
    current[0] = EncoderSample(q.copy(),now-ENCODER_AGE_NS,now)
    with pytest.raises(PairRejected,match='stale'):
        read(cached)
    current[0] = EncoderSample(q+.001,now,now)
    assert read(cached)[1]==tuple(q+.001)
    assert len(checks)==2


@pytest.mark.parametrize('cause',['operator','drive'])
def test_paired_supervisor_keeps_normal_stop_command_and_latches_first_drive_fault(tmp_path, monkeypatch,cause):
    socket_path = tmp_path/'quest_session.sock'
    connection = tmp_path/'client.sock'
    monkeypatch.setattr(live,'CONTROL',socket_path)
    interrupted = Event()

    def check_fault():
        if cause=='drive':
            raise PairRejected('injected drive fault','can0')

    receivers = {'can1':SimpleNamespace(check_fault=lambda:None),'can0':SimpleNamespace(check_fault=check_fault)}
    with live.supervise(tmp_path,receivers,interrupted,[time.monotonic()]) as tripped:
        if cause=='operator':
            with socket.socket(socket.AF_UNIX,socket.SOCK_DGRAM) as client:
                client.bind(str(connection))
                client.settimeout(.15)
                client.sendto(b'stop',str(socket_path))
                assert client.recv(128)==b'stopping paired replay'
            assert interrupted.is_set()
        else:
            assert tripped.wait(.15)
    assert not socket_path.exists()
    if cause=='drive':
        assert live.read_interlock(tmp_path)['channel']=='can0'


class InMemoryPort:
    def __init__(self, channel, partial):
        self.channel = channel
        self.partial = partial
        self.guard = ReadOnlySendGuard(self.raw_send)
        self.arm = self
        self.comm = SimpleNamespace(send=self.guard)
        self.writes = []

    def raw_send(self, frame, timeout=None):
        if self.partial and self.channel=='can0' and frame.arbitration_id==0x157:
            raise can.CanError('fixture transport failed partway through right group')
        self.writes.append((frame.arbitration_id,bytes(frame.data)))

    def get_context(self):
        return SimpleNamespace(get_comm=lambda:self.comm)

    def get_arm_status(self):
        return SimpleNamespace(timestamp=time.time(),msg=SimpleNamespace(
            ctrl_mode=1,mode_feedback=1,teach_status=0,arm_status=0,err_code=0))

    def set_auto_set_motion_mode_enabled(self, active):
        assert not active

    def set_speed_percent(self, speed):
        self.comm.send(can.Message(arbitration_id=0x151,data=bytes([1,255,speed,0,0,0,0,0]),
                                   is_extended_id=False))

    def move_j(self, target):
        assert target==[0.]*7
        for key in (0x155,0x156,0x157,0x170):
            self.comm.send(can.Message(arbitration_id=key,data=bytes(8),is_extended_id=False))

    def read(self):
        now = time.monotonic_ns()
        return EncoderSample(np.zeros(7),now,now)

    def ready(self):
        return True

    def check_fault(self):
        return None


class StationaryModel:
    joint_speed = np.full(7,np.pi)
    linear_speed = .05
    pin = SimpleNamespace(log3=lambda rotation:np.zeros(3))

    def validate(self,q,*,measured=False):
        return q

    def pose(self,q):
        return SimpleNamespace(translation=np.zeros(3),rotation=np.eye(3))


@pytest.mark.parametrize('lead',[0,GUARDED_PREPARATION_LEAD_NS])
def test_preparation_lead_absorbs_observed_late_wake_without_advancing_release(lead):
    now = 1_000_000_000
    first_preparation_due = None
    injected = False
    targets = []
    rows = []
    limits = Limits(25.,8.,6.,50.,20.,10)
    route = {arm:np.zeros((24,7)) for arm in live.CHANNELS}
    corridors = {arm:Corridor(StationaryModel(),q[0],limits) for arm,q in route.items()}

    def wait(seconds):
        nonlocal now,injected
        now += round(seconds*1e9)
        if not injected and now==first_preparation_due:
            now += 31_107_000
            injected = True

    def submit(q, cutoff, _):
        nonlocal now
        assert now<=cutoff
        targets.append(now)
        now += 1_000_000
        return now

    def audit(event, **info):
        nonlocal first_preparation_due
        if event=='paired_start_verified':
            first_preparation_due = now+PERIOD_NS-lead
        elif event=='paired_sdk_waypoint':
            rows.append(info)

    ports = {arm:SimpleNamespace(read=lambda:EncoderSample(np.zeros(7),now,now),
                                submit=submit,hold=lambda *_:None) for arm in live.CHANNELS}
    result = live.run_pair(route,21,20,corridors,ports,{'can1':7_920_000,'can0':6_000_000},0,
                           lambda:False,audit,lambda _:None,clock=lambda:now,wait=wait,
                           per_arm_release=True,preparation_lead_ns=lead)
    assert injected
    if not lead:
        assert not targets and 'deadline' in result['fault']['reason']
    else:
        assert result['return_verified']
        assert rows[0]['stages']['wake_ns']-rows[0]['due_ns']==23_107_000
        assert all(left>=row['due_ns'] and right>=row['due_ns']
                   for row,left,right in zip(rows,targets[::2],targets[1::2],strict=True))


@pytest.mark.parametrize('resume',[False,True])
@pytest.mark.parametrize('partial',[False,True])
def test_approved_runner_only_promotes_both_holds_after_complete_return(tmp_path, monkeypatch, partial,resume):
    state = tmp_path/'state'
    state.mkdir()
    output = tmp_path/'motion'
    path = tmp_path/'qualification.json'
    path.write_text('{}')
    args = SimpleNamespace(qualification=path,output=output)
    if resume:
        args.resume_recovered_stop = path
        marker = state/'stop_live'
        marker.write_text('deadline stop\n')
        signature = live.stop_file_signature(marker)
        digest = live.sha256(marker)
        monkeypatch.setattr(live,'recovered_stop_for_run',lambda *_:(signature,digest))
    limits = Limits(25.,8.,6.,50.,20.,10)
    routes = {arm:np.zeros((24,7)) for arm in live.CHANNELS}
    corridors = {arm:Corridor(StationaryModel(),q[0],limits) for arm,q in routes.items()}
    batch = live.Batch(routes,corridors,dict.fromkeys(live.CHANNELS,'fixture'),{},forward=21,dwell=20,
                       scope={'fixture':True},budget_ns=dict.fromkeys(live.CHANNELS,1_000_000))
    firmware = {arm:{'firmware':{'software_version':'fixture'}} for arm in live.CHANNELS}
    accepted = dict(confirmed_sha256=live.sha256(path),evidence={name:live.ref(path) for name in ('passive','virtual','fit')},
                    scope=batch.scope,device_limits=firmware)
    receivers = {arm:InMemoryPort(arm,partial) for arm in live.CHANNELS}
    for arm in live.CHANNELS:
        (state/(arm+'.hold')).write_text('previous-owned-hold\n')

    @contextmanager
    def open_port(arm, profile):
        yield receivers[arm]

    monkeypatch.setattr(live,'STATE',state)
    monkeypatch.setattr(live,'CONTROL',state/'quest_session.sock')
    monkeypatch.setattr(live,'hardware_lock',nullcontext)
    monkeypatch.setattr(live,'validate_approval',lambda _:accepted)
    monkeypatch.setattr(live,'prepare_batch',lambda *_:batch)
    monkeypatch.setattr(live,'site_check',lambda:None)
    monkeypatch.setattr(live,'current_device_settings',lambda *_:firmware)
    monkeypatch.setattr(live,'feedback_port',open_port)
    result = live.execute(args,Event())
    assert result['completed'] is not partial, result.get('error')
    if resume:
        archive = output/'recovered_stop_live'
        assert archive.read_text()=='deadline stop\n'
        assert live.sha256(archive)==result['recovered_stop']['sha256']
        assert live.stop_file_signature(archive)['st_ino']==signature['st_ino']
    if partial:
        assert (state/'stop_live').is_file()
        assert result['interlock']['channel']=='can0'
        faults = result['rounds'][0]['fault']['transfers']
        assert faults['can1']['returned_ids']==['0x155','0x156','0x157','0x170']
        assert faults['can0']['returned_ids']==['0x155','0x156']
        assert all((state/(arm+'.hold')).read_text()=='previous-owned-hold\n' for arm in live.CHANNELS)
        assert result['rounds'][0]['holds']['can1']['held'] and not result['rounds'][0]['holds']['can0']['held']
    else:
        assert not (state/'stop_live').exists()
        assert [row['phase_ms'] for row in result['rounds']]==list(live.PHASES_MS)
        assert all(row['return_verified'] for row in result['rounds'])
        for arm in live.CHANNELS:
            assert (state/(arm+'.hold')).read_text().strip()==str(output/arm)
            assert json.loads((output/arm/'manifest.json').read_text())['paired_return_verified']


def test_recovered_stop_does_not_archive_a_later_operator_stop(tmp_path):
    marker = tmp_path/'stop_live'
    marker.write_text('original stop')
    archive = tmp_path/'archived_stop'
    signature = live.stop_file_signature(marker)
    digest = live.sha256(marker)
    marker.write_text('new operator stop')
    with pytest.raises(PairRejected,match='changed before motion admission'):
        live.archive_recovered_stop(marker,archive,signature,digest)
    assert not archive.exists()
    assert marker.read_text()=='new operator stop'


def test_stop_update_during_archive_leaves_system_stopped(tmp_path,monkeypatch):
    marker = tmp_path/'stop_live'
    marker.write_text('original stop')
    archive = tmp_path/'archived_stop'
    signature = live.stop_file_signature(marker)
    digest = live.sha256(marker)
    rename = Path.rename

    def concurrent_stop(path,target):
        path.write_text('new operator stop')
        return rename(path,target)

    monkeypatch.setattr(Path,'rename',concurrent_stop)
    with pytest.raises(PairRejected,match='changed during motion admission'):
        live.archive_recovered_stop(marker,archive,signature,digest)
    assert marker.is_file()
    assert archive.read_text()=='new operator stop'
