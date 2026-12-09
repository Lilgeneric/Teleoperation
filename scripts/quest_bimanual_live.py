#!/usr/bin/env python3
"""Qualify and, with fresh scoped consent, replay a finite paired Quest route."""

import argparse
from contextlib import ExitStack, contextmanager
from dataclasses import asdict, dataclass
import fcntl
import hashlib
import json
import math
import os
from pathlib import Path
import signal
import socket
from threading import Event, Thread
import tempfile
import time

import numpy as np

from auto_research_teleop import sha256
from nero_faults import motion_inhibit_reason
from nero_limits import read_limits
from nero_pair_dispatch import DEADLINE_NS, MoveJPort, PairRejected, endpoint_close, run_pair, update_shared_dwell
from nero_research_round import ENDPOINT_DWELL_S, ENDPOINT_TIMEOUT_S, ResearchAuditLog
from quest_bimanual_preview import feedback_port, load_virtual_feedback, plan_inputs, preflight, run_clock
from quest_bimanual_response import build_timing, verify_targets
from quest_bimanual_scope import plan_wrist_scopes
from quest_bimanual_sdk_trial import (ACTIVE_MOTION_FAULTS, DEADLINE_TRACE_OFFSETS, FAULTS,
                                     PER_ARM_BUDGET_NS, bounded_corridors)
from quest_episode import CHANNELS, document
from quest_interlock import latch_interlock, read_interlock, stop_file_signature
from quest_session import CONTROL, ROOT, STATE
from quest_timing_report import read_rows


PHASES_MS = (0,5,5,0)
PER_ARM_PHASES_MS = (0,0)
GUARDED_PHASES_MS = (0,)
IMPLEMENTATION = ('quest_bimanual_live.py','quest_bimanual_preview.py','nero_pair_dispatch.py',
                  'quest_bimanual_sdk_trial.py','quest_bimanual_deadline.py',
                  'quest_bimanual_envelope.py','quest_bimanual_scope.py',
                  'nero_safe_teleop.py','nero_research_round.py',
                  'nero_readonly.py','nero_limits.py','nero_drive_check.py','nero_feedback.py',
                  'nero_faults.py','quest_interlock.py','quest_bimanual_pilot.py','quest_swept_motion.py')


@dataclass
class Batch:
    route: dict
    corridors: dict
    profiles: dict
    sources: dict
    forward: int
    dwell: int
    scope: dict
    budget_ns: dict


def implementation():
    return {name:sha256(ROOT/'scripts'/name) for name in IMPLEMENTATION}


def load(path):
    return json.loads(path.read_text())


def ref(path):
    return dict(path=str(path.resolve()),sha256=sha256(path))


def verify_ref(entry):
    file = Path(entry['path'])
    if sha256(file)!=entry['sha256']:
        raise PairRejected(f'evidence changed after qualification: {file.name}')
    return file


@contextmanager
def hardware_lock():
    with ExitStack() as stack:
        for name in ('single_arm_executor',*CHANNELS):
            lock = stack.enter_context((STATE/(name+'.motion.lock')).open('a'))
            try:
                fcntl.flock(lock,fcntl.LOCK_EX|fcntl.LOCK_NB)
            except BlockingIOError as error:
                raise PairRejected(f'{name} is owned by another session') from error
        yield


def site_check():
    site = load(ROOT/'config/live_site.json')
    checks = ('base_fixed','independent_power_stop_reachable','non_hand_support_ready','hands_outside_workspace',
              'mapping_confirmed')
    if any(site.get(key) is not True for key in checks):
        raise PairRejected('registered fixed base, emergency stop, support, and mapping are required')
    for arm in CHANNELS:
        if reason := motion_inhibit_reason(site,arm):
            raise PairRejected(str(reason),arm)
        if arm not in site['allowed_identification_channels']:
            raise PairRejected('arm absent from the registered hardware scope',arm)
    if ((site['controller_mapping']['can1']['hand'],site['controller_mapping']['can1']['follow'])!=('left','X')
            or (site['controller_mapping']['can0']['hand'],site['controller_mapping']['can0']['follow'])!=('right','A')):
        raise PairRejected('registered Quest mapping differs from this paired replay')


def check_stopped(stop):
    if stop():
        raise PairRejected('operator STOP before paired motion admission')


def matching_virtual(passive_path, virtual_path, fit_path, count, per_arm=False, *, mesh_envelope=None):
    result = load(virtual_path)
    guarded = mesh_envelope is not None
    if (not result['completed'] or result['virtual_can'] is not True or result['physical_can_frames']!=0
            or result.get('analysis_only',False) is not guarded
            or result['fit_sha256']!=sha256(fit_path) or result.get('per_arm_release',False) is not per_arm):
        raise PairRejected('matching completed virtual SDK qualification is required')
    code = ('nero_pair_dispatch.py','nero_safe_teleop.py','quest_bimanual_sdk_trial.py')
    if guarded:
        if result.get('paired_mesh_envelope')!=ref(mesh_envelope):
            raise PairRejected('virtual SDK tested a different full-route mesh envelope')
        code += ('quest_bimanual_envelope.py','quest_bimanual_preview.py','quest_bimanual_scope.py',
                 'nero_research_round.py','quest_swept_motion.py')
        if per_arm:
            code += ('quest_bimanual_deadline.py',)
    for name in code:
        if result['implementation_sha256'].get(name)!=sha256(ROOT/'scripts'/name):
            raise PairRejected(f'{name} changed since the virtual SDK qualification')
    window = next((w for w in result['windows'] if Path(w['preview']).resolve()==passive_path.parent.resolve()),None)
    phases = PER_ARM_PHASES_MS if per_arm else PHASES_MS
    if (window is None or window.get('preview_sha256')!=sha256(passive_path)
            or {trial['pace_ms'] for trial in window['rounds']}!=set(phases)):
        raise PairRejected('virtual qualification does not cover this path at its approved phases')
    if guarded and window.get('mesh_guard_scope')!=load(passive_path)['qualification']['certified']['mesh_guard_scope']:
        raise PairRejected('virtual and passive timing used different full-route boundaries')
    if window.get('preparation_lead_ns',0)!=load(passive_path).get('preparation_lead_ns',0):
        raise PairRejected('virtual and passive previews used different preparation clocks')
    if per_arm:
        trace = load(verify_ref(result['deadline_trace']))
        for name in ('incident','incident_events','original'):
            verify_ref(trace[name])
        expected = {(row['repeat'],offset) for row in load(passive_path)['rounds'] if row['geometry']=='certified'
                    for offset in DEADLINE_TRACE_OFFSETS}
        actual = [(row['repeat'],row['trace_offset']) for row in window['rounds']]
        if set(actual)!=expected or len(actual)!=len(expected):
            raise PairRejected('per-arm virtual qualification lacks complete measured timing scenarios')
        if guarded:
            active = result.get('active_faults',[])
            seen = {(r['fault_phase'],r['injected_fault']) for r in active
                    if r.get('fault_verified') is True and r.get('per_arm_release') is True}
            expected_active = {(phase,fault) for phase in ('outbound','return') for fault in ACTIVE_MOTION_FAULTS}
            if seen!=expected_active or len(active)!=len(expected_active):
                raise PairRejected('guarded per-arm qualification lacks in-motion fault checks in both legs')
            physical_fit = load(fit_path)
            budget = {arm:max(PER_ARM_BUDGET_NS,math.ceil(physical_fit['sdk_duration_ms'][arm]['max']*1e6))
                      for arm in CHANNELS}
            if any(trial.get('sdk_budget_ns')!=budget for trial in window['rounds']):
                raise PairRejected('guarded per-arm stress must reserve the same SDK time as real execution')
    for trial in window['rounds']:
        if (not trial['return_verified'] or trial['completed_pairs']!=count
                or trial.get('per_arm_release',False) is not per_arm):
            raise PairRejected('virtual qualification lacks a complete paired return')
        for arm in CHANNELS:
            if guarded:
                margins = trial['mesh_guards'][arm]['minimum_segment_margin_mm']
                if not margins or any(value is None or value<=0. for value in margins.values()):
                    raise PairRejected('virtual SDK did not qualify the full-route mesh margins',arm)
            sent = trial['virtual_sdk_frames'][arm]
            if sent['setup']!=1 or sent['target']!=4*count or sent['hold']!=0:
                raise PairRejected('virtual SDK speed setup or target group count differs from the plan',arm)
    if {row['injected_fault'] for row in result['faults'] if row['fault_verified']}!=set(FAULTS):
        raise PairRejected('virtual qualification lacks the required inter-arm fault checks')


def prepare_batch(passive_path, virtual_path, fit_path, stop, per_arm=False, *, mesh_envelope=None):
    passive = load(passive_path)
    if (not passive['completed'] or passive['execute'] or any(passive['transmitted_frames'].values())
            or any(passive['blocked_frame_attempts'].values())):
        raise PairRejected('matching stationary zero-output paired preview required')
    plan_path = Path(passive['plan'])
    if sha256(plan_path)!=passive['plan_sha256']:
        raise PairRejected('paired route changed after the passive preview')
    plan = load(plan_path)
    guarded = mesh_envelope is not None
    if guarded and (passive.get('analysis_only') is not True or not passive.get('virtual_feedback')):
        raise PairRejected('guarded execution requires the full-route zero-output timing pass with moving virtual feedback')
    limits,profiles,sources,holds,transforms,forward,q = plan_inputs(plan,allow_analysis_only=guarded)
    count = len(q['can1'])
    matching_virtual(passive_path,virtual_path,fit_path,count,per_arm,mesh_envelope=mesh_envelope)
    passive_logs = []
    for trial in passive['rounds']:
        if trial['geometry']!='certified':
            continue
        log = passive_path.parent/trial['events']
        rows = [r for r in read_rows(log) if r['event']=='paired_waypoint']
        verify_targets(rows,plan,trial)
        build_timing(rows)
        if not trial['stationary_hold_verified_before_after']:
            raise PairRejected('passive preview did not verify both ends at HOLD')
        if guarded and set(trial.get('mesh_guards',{}))!=set(CHANNELS):
            raise PairRejected('passive preview did not exercise both full-route mesh guards')
        passive_logs.append(ref(log))
    if not passive_logs:
        raise PairRejected('certified-geometry preview is required for the approved real candidate')
    wrist_scopes = plan_wrist_scopes(plan)
    models,_,_ = preflight(sources,limits,q,transforms,True,stop,full_route_analysis=guarded,wrist_scopes=wrist_scopes)
    fit = load(fit_path)
    floor = PER_ARM_BUDGET_NS if per_arm else 0
    statistic = 'max' if guarded else 'p99'
    budget = {arm:max(floor,math.ceil(fit['sdk_duration_ms'][arm][statistic]*1e6)) for arm in CHANNELS}
    phases = GUARDED_PHASES_MS if guarded else PER_ARM_PHASES_MS if per_arm else PHASES_MS
    local_scope = dict(plan=ref(plan_path),hold_archives={arm:ref(Path(path)) for arm,path in holds.items()},
                       phases_ms=list(phases),per_arm_release=per_arm,sdk_budget_ns=budget,
                       trajectory_limits=asdict(limits),
                       route_ticks=count,nominal_route_s=(count-1)*.02,passive_logs=passive_logs)
    if guarded:
        from quest_bimanual_envelope import guarded_corridors

        corridors,guard_scope = guarded_corridors(models,plan_path,mesh_envelope,transforms,q,stop=stop)
        if guard_scope!=passive['qualification']['certified']['mesh_guard_scope']:
            raise PairRejected('live mesh guard differs from the full-route passive guard')
        local_scope.update(mesh_envelope=ref(mesh_envelope),mesh_guard=guard_scope,
                           preparation_lead_ns=passive.get('preparation_lead_ns',0),
                           cpu_affinity=sorted(os.sched_getaffinity(0)),
                           modeled_peer_clearance_mm=guard_scope['reserved_gap_mm'],
                           arms={arm:dict(site_stop_mm=guard_scope['site_limits_mm'][arm],
                                          nominal_mesh_sweep_mm=plan['comparison'][arm]['mesh_swept_mm'])
                                 for arm in CHANNELS})
        if wrist_scopes:
            local_scope['trajectory_limits_by_arm'] = {arm:asdict(corridors[arm].limits) for arm in CHANNELS}
    else:
        corridors,separation,sweep_mm = bounded_corridors(models,q,transforms,limits)
        local_scope.update(modeled_peer_clearance_mm=separation,required_clearance_mm=math.ceil(max(sweep_mm.values())),
                           arms={arm:dict(joint_stop_deg=np.rad2deg(corridors[arm].joint_stop_rad).tolist(),
                                          model_mesh_radius_mm=sweep_mm[arm],
                                          nominal_mesh_radius_mm=max(x['radius_bound_mm'] for x in plan['mesh_bounds'][arm]))
                                 for arm in CHANNELS})
    return Batch(q,corridors,profiles,sources,forward,plan['dwell_ticks'],local_scope,budget)


def current_device_settings(batch, stop):
    result = {}
    for arm in CHANNELS:
        check_stopped(stop)
        limits = read_limits(arm)
        if limits!=batch.sources[arm]['device_limits']:
            raise PairRejected('firmware or device limits differ from the recorded route',arm)
        result[arm] = limits
    return result


def checked_j_mode(port, arm):
    status = port.arm.get_arm_status()
    if status is None or not -.005<=time.time()-status.timestamp<.2:
        raise PairRejected('no fresh controller mode feedback',arm)
    values = {key:int(getattr(status.msg,key)) for key in ('ctrl_mode','mode_feedback','teach_status','arm_status','err_code')}
    if values!=dict(ctrl_mode=1,mode_feedback=1,teach_status=0,arm_status=0,err_code=0):
        raise PairRejected('paired start or running state is outside ordinary CAN MOVE_J mode',arm,details=values)


def mode_readers(ports):
    def read(arm):
        sample = ports[arm].read()
        checked_j_mode(ports[arm],arm)
        return sample
    return {arm:(lambda c=arm:read(c)) for arm in CHANNELS}


def await_feedback(ports, stop):
    due = time.monotonic()+3.
    while not all(port.ready() for port in ports.values()):
        check_stopped(stop)
        if time.monotonic()>=due:
            raise PairRejected('missing initial paired feedback')
        time.sleep(.02)


def stable_start(batch, readers, stop):
    start = {arm:batch.route[arm][0] for arm in CHANNELS}
    poses = {arm:c.model.pose(start[arm]) for arm,c in batch.corridors.items()}
    stable = None
    due = time.monotonic()+ENDPOINT_TIMEOUT_S
    while time.monotonic()<due:
        check_stopped(stop)
        samples = {arm:reader() for arm,reader in readers.items()}
        readings = {arm:(sample,batch.corridors[arm].check(sample.q,measured=True)) for arm,sample in samples.items()}
        for arm in CHANNELS:
            if not endpoint_close(*readings[arm],start[arm],poses[arm]):
                raise PairRejected('current arm differs from the approved paired HOLD',arm)
        stable,dwell = update_shared_dwell(stable,readings,start,poses)
        if dwell>=round(ENDPOINT_DWELL_S*1e9):
            return {arm:sample.q.tolist() for arm,sample in samples.items()}
        time.sleep(.02)
    raise PairRejected('both arms did not provide stable feedback at the approved HOLD')


@contextmanager
def audit_log(path):
    log = ResearchAuditLog(path.open('x',buffering=65536))
    try:
        def audit(event, **fields):
            log.write(json.dumps(dict(event=event,host_monotonic_ns=time.monotonic_ns(),**fields),allow_nan=False)+'\n')
        yield audit,log.check
    finally:
        if error := log.close():
            raise PairRejected(error)


def qualify(args, interrupted):
    args.output.mkdir(parents=True,exist_ok=False)
    result = dict(completed=False,execute=False,motion_frames=0,implementation_sha256=implementation(),rounds=[])
    stop_file = STATE/'stop_live'
    retained_stop = stop_file_signature(stop_file) if args.inspect_latched_stop else None
    if retained_stop is not None:
        result['retained_stop'] = retained_stop
    stop = lambda:interrupted.is_set() or stop_file_signature(stop_file)!=retained_stop
    try:
        with hardware_lock(), ExitStack() as stack:
            check_stopped(stop)
            if args.execute_output.exists():
                raise PairRejected('approved real-batch output must be a new path')
            site_check()
            result['evidence'] = {key:ref(getattr(args,key)) for key in ('passive','virtual','fit')}
            mesh_envelope = getattr(args,'mesh_envelope',None)
            batch = prepare_batch(args.passive,args.virtual,args.fit,stop,args.per_arm_release,
                                  mesh_envelope=mesh_envelope)
            shadow = None
            if mesh_envelope is not None:
                result['evidence']['mesh_envelope'] = ref(mesh_envelope)
                shadow,result['virtual_feedback'] = load_virtual_feedback(
                    args.virtual,verify_ref(batch.scope['plan']),mesh_envelope,batch.route)
            result['scope'] = batch.scope
            result['execute_output'] = str(args.execute_output.resolve())
            result['device_limits'] = current_device_settings(batch,stop)
            receivers = {arm:stack.enter_context(feedback_port(arm,batch.profiles[arm])) for arm in CHANNELS}
            await_feedback(receivers,stop)
            readers = mode_readers(receivers)
            stable_start(batch,readers,stop)
            for index,phase in enumerate(batch.scope['phases_ms'],1):
                path = args.output/f'{index:02d}_phase{phase}.jsonl'
                with audit_log(path) as (audit,check_audit):
                    def preview_stop():
                        check_audit()
                        return stop()

                    row = run_clock(batch.route,batch.forward,batch.corridors,readers,preview_stop,audit,
                                    release_floor_ns=phase*1_000_000,virtual_feedback=shadow,
                                    preparation_lead_ns=batch.scope.get('preparation_lead_ns',0))
                    if shadow is not None:
                        needed_ns = row['due_to_pair_ready_ms']['max']*1e6+sum(batch.budget_ns.values())
                        if needed_ns>=DEADLINE_NS:
                            raise PairRejected('guarded preview did not reserve time for both SDK groups')
                    row.update(index=index,phase_ms=phase)
                row['audit'] = ref(path)
                result['rounds'].append(row)
            if any(p.guard.sent or p.guard.blocked for p in receivers.values()):
                raise PairRejected('paired scope preview attempted a motor-mode or target frame')
            check_stopped(stop)
        result['completed'] = True
    except (Exception,KeyboardInterrupt) as error:
        result['interlock'] = latch_interlock(args.output,getattr(error,'arm','both'),str(error) or 'operator stop',
                                              details=getattr(error,'details',None))
        result['error'] = result['interlock']['reason']
    finally:
        document(args.output/'qualification.json',result)
    return result


def validate_approval(args):
    if not (args.site_clear and args.supervised and args.confirm_scope):
        raise PairRejected('real paired replay requires the confirmed current scene and supervision')
    approved = args.qualification.read_bytes()
    if args.confirm_scope!=hashlib.sha256(approved).hexdigest():
        raise PairRejected('scope confirmation does not match the paired qualification digest')
    report = json.loads(approved)
    if (not report['completed'] or report['execute'] or report['motion_frames']!=0
            or report['implementation_sha256']!=implementation()
            or report['execute_output']!=str(args.output.resolve())):
        raise PairRejected('paired qualification does not match the intended real batch')
    mode = report['scope'].get('per_arm_release',False)
    guarded = 'mesh_envelope' in report['scope']
    phases = GUARDED_PHASES_MS if guarded else PER_ARM_PHASES_MS if mode is True else PHASES_MS
    if (type(mode) is not bool or tuple(report['scope'].get('phases_ms',phases))!=phases
            or tuple(row['phase_ms'] for row in report['rounds'])!=phases):
        raise PairRejected('qualified preview phases differ from the real batch')
    if guarded and (report.get('evidence',{}).get('mesh_envelope')!=report['scope']['mesh_envelope']
                    or 'mesh_guard' not in report['scope']):
        raise PairRejected('full-route qualification does not bind the live mesh envelope')
    if len({row['target_sha256'] for row in report['rounds']})!=1:
        raise PairRejected('qualified preview has inconsistent paired targets')
    for row in report['rounds']:
        verify_ref(row['audit'])
        if row['shared_ticks']!=report['scope']['route_ticks'] or not row['stationary_hold_verified_before_after']:
            raise PairRejected('qualified preview does not cover the full paired round trip')
        if guarded and set(row.get('mesh_guards',{}))!=set(CHANNELS):
            raise PairRejected('qualified preview did not verify both full-route mesh guards')
    report['confirmed_sha256'] = args.confirm_scope
    return report


def recovered_stop_for_run(approved, evidence):
    from quest_bimanual_recovery import guarded_pre_submit_fault

    recovery = load(evidence)
    recovered = load(verify_ref(recovery['run']))
    proof = load(verify_ref(recovery['qualification']))
    incident_path = verify_ref(recovery['incident'])
    incident = load(incident_path)
    original = load(verify_ref(incident['qualification']))['scope']
    scope = approved['scope']
    expected = approved.get('retained_stop')
    retained = proof['retained_stop']
    clock_stop = {key:value for key,value in retained.items() if key!='sha256'}
    marker = STATE/'stop_live'
    if (expected is None or expected!=clock_stop or stop_file_signature(marker)!=expected
            or sha256(marker)!=retained['sha256']):
        raise PairRejected('current STOP differs from the qualified recovery')
    if (not recovery.get('returned') or not recovery.get('stop_retained') or not recovered.get('completed')
            or not recovered.get('execute') or not recovered.get('recovery_only') or not recovered.get('stop_retained')
            or recovered['qualification']!=recovery['qualification'] or proof['incident']!=recovery['incident']
            or proof['original_qualification']!=incident['qualification']
            or not recovered['rounds'] or not all(row['return_verified'] for row in recovered['rounds'])):
        raise PairRejected('STOP resume needs a completed physical recovery to both owned holds')
    if (not incident['execute'] or incident['completed'] or len(incident['rounds'])!=1
            or read_interlock(incident_path.parent)!=incident['interlock']
            or not guarded_pre_submit_fault(incident['rounds'][0]['fault'],original['sdk_budget_ns'])):
        raise PairRejected('recovery evidence does not describe a known pre-submit deadline STOP')
    if not scope['per_arm_release'] or 'mesh_envelope' not in scope:
        raise PairRejected('STOP resume is limited to the guarded paired route')
    current_plan = load(verify_ref(scope['plan']))
    original_plan = load(verify_ref(original['plan']))
    if (current_plan['source_arms']!=original_plan['source_arms']
            or scope['mesh_guard']['site_limits_mm']!=original['mesh_guard']['site_limits_mm']
            or scope.get('trajectory_limits_by_arm',scope['trajectory_limits'])
            !=original.get('trajectory_limits_by_arm',original['trajectory_limits'])):
        raise PairRejected('STOP resume differs from the recovered incident input or motion limits')
    for arm in CHANNELS:
        hold = recovery['arms'][arm]['hold']
        if scope['hold_archives'][arm]!=hold or str(verify_ref(hold).parent)!=(
                STATE/(arm+'.hold')).read_text().strip():
            raise PairRejected('current owned HOLD differs from the verified recovery',arm)
    return expected,retained['sha256']


def archive_recovered_stop(marker, archive, expected, digest):
    if stop_file_signature(marker)!=expected or sha256(marker)!=digest:
        raise PairRejected('software STOP was changed before motion admission')
    marker.rename(archive)
    # Renaming changes ctime. Compare the identity and modification time as
    # well as the bytes to catch a STOP update that raced the rename.
    moved = stop_file_signature(archive)
    if any(moved[key]!=expected[key] for key in expected if key!='st_ctime_ns') or sha256(archive)!=digest:
        marker.touch(exist_ok=True)
        raise PairRejected('software STOP changed during motion admission')


@contextmanager
def supervise(output, receivers, interrupted, progress):
    """Publish a shared stop while port admission stays on the driving thread."""
    shutdown = Event()
    tripped = Event()
    with socket.socket(socket.AF_UNIX,socket.SOCK_DGRAM) as sock:
        CONTROL.unlink(missing_ok=True)
        sock.bind(str(CONTROL))
        sock.settimeout(.02)

        def watch():
            while not shutdown.is_set():
                try:
                    payload,address = sock.recvfrom(128)
                except socket.timeout:
                    pass
                else:
                    if payload==b'stop':
                        interrupted.set()
                    if address:
                        try:
                            sock.sendto(b'stopping paired replay' if payload==b'stop' else b'error: paired replay accepts stop only',address)
                        except FileNotFoundError:
                            pass
                try:
                    for port in receivers.values():
                        port.check_fault()
                    if time.monotonic()-progress[0]>.25:
                        raise PairRejected('paired control watchdog expired')
                except Exception as error:
                    tripped.set()
                    latch_interlock(output,getattr(error,'arm','both'),str(error),details=getattr(error,'details',None))
                    return

        thread = Thread(target=watch,name='paired-stop-monitor',daemon=True)
        try:
            thread.start()
            yield tripped
        finally:
            shutdown.set()
            thread.join(timeout=1.)
            CONTROL.unlink(missing_ok=True)


def save_owned_holds(output, batch, q, firmware):
    for arm in CHANNELS:
        folder = output/arm
        folder.mkdir()
        document(folder/'manifest.json',dict(channel=arm,mode='live',firmware=firmware[arm]['firmware'],
                 enabled_by_this_session=True,final_enabled_feedback=[True]*7,final_hold_joints_rad=q[arm],
                 initial_joints_rad=batch.route[arm][0].tolist(),envelope_origin_joints_rad=batch.route[arm][0].tolist(),
                 actions_applied_to_robot=True,paired_return_verified=True))
    for arm in CHANNELS:
        marker = STATE/(arm+'.hold')
        with tempfile.NamedTemporaryFile(mode='w',dir=STATE,delete=False) as file:
            pending = Path(file.name)
            file.write(str((output/arm).resolve())+'\n')
        try:
            pending.replace(marker)
        finally:
            pending.unlink(missing_ok=True)


def execute(args, interrupted):
    approved = validate_approval(args)
    recovery = getattr(args,'resume_recovered_stop',None)
    retained_stop, stop_digest = recovered_stop_for_run(approved,recovery) if recovery is not None else (None,None)
    output = args.output.resolve()
    output.mkdir(parents=True,exist_ok=False)
    result = dict(completed=False,execute=True,
                  qualification=dict(path=str(args.qualification.resolve()),sha256=approved['confirmed_sha256']),
                  rounds=[],motion_frames=0)
    emitted = Event()
    marker = STATE/'stop_live'
    archived_stop = output/'recovered_stop_live'

    def stop():
        if interrupted.is_set() or read_interlock(output) is not None:
            return True
        return marker.exists() if retained_stop is None else stop_file_signature(marker)!=retained_stop

    def trip(fault):
        if emitted.is_set() or archived_stop.exists():
            marker.touch()
        return latch_interlock(output,fault['arm'],fault['reason'],details=fault)

    try:
        with hardware_lock(), ExitStack() as scope:
            check_stopped(stop)
            site_check()
            refs = {k:verify_ref(approved['evidence'][k]) for k in ('passive','virtual','fit')}
            per_arm = approved['scope'].get('per_arm_release',False)
            envelope = approved['evidence'].get('mesh_envelope')
            guarded_inputs = {'mesh_envelope':verify_ref(envelope)} if envelope else {}
            batch = prepare_batch(refs['passive'],refs['virtual'],refs['fit'],stop,per_arm,**guarded_inputs)
            if approved['scope']!=batch.scope:
                raise PairRejected('paired HOLD or path differs from the operator-approved scope')
            firmware = current_device_settings(batch,stop)
            if firmware!=approved['device_limits']:
                raise PairRejected('live device parameters changed after the matched preview')
            receivers = {arm:scope.enter_context(feedback_port(arm,batch.profiles[arm])) for arm in CHANNELS}
            await_feedback(receivers,stop)
            readers = mode_readers(receivers)
            result['initial_feedback_rad'] = stable_start(batch,readers,stop)
            progress = [time.monotonic()]
            tripped = scope.enter_context(supervise(output,receivers,interrupted,progress))

            def read(arm):
                sample = readers[arm]()
                progress[0] = time.monotonic()
                return sample

            def sender(arm,frame,timeout=None):
                # Bound a queued frame write while leaving the existing four-frame grouping intact.
                emitted.set()
                return receivers[arm].guard.sender(frame,timeout=min(.01,timeout) if timeout is not None else .01)

            with audit_log(output/'events.jsonl') as (emit,check_audit):
                final_q = {}

                def stopped():
                    if tripped.is_set() or stop():
                        return True
                    try:
                        check_audit()
                    except ValueError as error:
                        trip(dict(arm='both',reason=str(error)))
                        return True
                    return False

                def audit(event, **row):
                    if event=='paired_return_verified':
                        final_q.update(row['q_rad'])
                    if event=='sent_frame':
                        result['motion_frames'] += 1
                    emit(event,**row)

                move = {}
                for arm,p in receivers.items():
                    p.arm.set_auto_set_motion_mode_enabled(False)
                    move[arm] = MoveJPort(p.arm,lambda c=arm:read(c),stopped,
                                         lambda event,c=arm,**row:audit(event,arm=c,**row),
                                         sender=lambda frame,timeout=None,c=arm:sender(c,frame,timeout),
                                         max_speed=batch.corridors[arm].limits.controller_speed_percent)
                if retained_stop is not None:
                    check_stopped(stopped)
                    result['recovered_stop'] = dict(recovery=ref(recovery),original_signature=retained_stop,
                                                   archived_path=str(archived_stop),sha256=stop_digest)
                    archive_recovered_stop(marker,archived_stop,retained_stop,stop_digest)
                    retained_stop = None
                for arm,p in move.items():
                    check_stopped(stopped)
                    read('can1')
                    read('can0')
                    setup = {}
                    try:
                        p.set_held_speed(setup)
                    finally:
                        audit('paired_speed_setup',arm=arm,transfer=setup)
                for phase in batch.scope.get('phases_ms',PHASES_MS):
                    final_q.clear()
                    row = run_pair(batch.route,batch.forward,batch.dwell,batch.corridors,move,batch.budget_ns,
                                   phase*1_000_000,stopped,audit,trip,per_arm_release=per_arm,
                                   preparation_lead_ns=batch.scope.get('preparation_lead_ns',0))
                    row['phase_ms'] = phase
                    if envelope:
                        row['mesh_guards'] = {arm:c.mesh_envelope.summary() for arm,c in batch.corridors.items()}
                    result['rounds'].append(row)
                    if not row['return_verified']:
                        raise PairRejected(row.get('fault',{}).get('reason','paired return was not verified'))
                check_stopped(stopped)
                if set(final_q)!=set(CHANNELS):
                    raise PairRejected('both final HOLD records are required')
            if tripped.is_set() or stop():
                raise PairRejected('stop during paired log finalization')
            save_owned_holds(output,batch,final_q,firmware)
            if tripped.is_set() or stop():
                raise PairRejected('stop during paired HOLD finalization')
        result['completed'] = True
    except (Exception,KeyboardInterrupt) as error:
        result['interlock'] = trip(dict(arm=getattr(error,'arm','both'),reason=str(error) or 'operator stop',
                                        details=getattr(error,'details',None)))
        result['error'] = result['interlock']['reason']
    finally:
        document(output/'result.json',result)
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    actions = parser.add_subparsers(dest='action',required=True)
    preview = actions.add_parser('qualify',help='read-only scope verification on the connected arms')
    for name in ('passive','virtual','fit','execute-output'):
        preview.add_argument('--'+name,type=Path,required=True)
    preview.add_argument('--per-arm-release',action='store_true',
                         help='use separate speed pacing and a shared deadline with matching virtual stress evidence')
    preview.add_argument('--mesh-envelope',type=Path,
                         help='qualify one complete 0 ms long replay against the archived mesh boundaries')
    preview.add_argument('--inspect-latched-stop',action='store_true',
                         help='perform read-only qualification while retaining the existing software STOP')
    run = actions.add_parser('run',help='execute the exact approved paired batch')
    run.add_argument('qualification',type=Path)
    run.add_argument('--site-clear',action='store_true',help='operator confirmed clear path, cables and empty grippers')
    run.add_argument('--supervised',action='store_true',help='operator present with access to the physical emergency stop')
    run.add_argument('--confirm-scope',help='SHA-256 of the currently confirmed qualification document')
    run.add_argument('--resume-recovered-stop',type=Path,
                     help='verified_return_metrics.json for the specific recovered deadline STOP')
    for action in (preview,run):
        action.add_argument('--output',type=Path,required=True)
    args = parser.parse_args()
    interrupted = Event()
    for signum in (signal.SIGINT,signal.SIGTERM):
        signal.signal(signum,lambda *_:interrupted.set())
    try:
        result = (qualify if args.action=='qualify' else execute)(args,interrupted)
    except (OSError,ValueError) as error:
        parser.exit(2,f'{error}\n')
    path = args.output/('qualification.json' if args.action=='qualify' else 'result.json')
    print(path.resolve(),flush=True)
    if result['completed'] and args.action=='qualify':
        print('scope SHA-256',sha256(path),flush=True)
    elif not result['completed']:
        print(result['error'],flush=True)
    return 0 if result['completed'] else 2


if __name__=='__main__':
    raise SystemExit(main())
