#!/usr/bin/env python3
"""Qualify a low-speed one-way return from a paired MOVE_J deadline HOLD."""

import argparse
from contextlib import ExitStack
from dataclasses import asdict, replace
import json
import math
from pathlib import Path
import signal
from threading import Event
import time

import numpy as np

from auto_research_teleop import configured_model, sha256
from nero_pair_dispatch import DEADLINE_NS, MoveJPort, PairRejected, run_pair
from nero_research_round import Corridor, Limits, START_TOL_M, START_TOL_RAD
from nero_safe_teleop import CONTROL_PERIOD_S
from quest_bimanual_envelope import guarded_corridors
from quest_bimanual_live import (Batch, audit_log, await_feedback, check_stopped, current_device_settings,
                                 hardware_lock, implementation, load, mode_readers, ref, save_owned_holds,
                                 site_check, stable_start, supervise, verify_ref)
from quest_bimanual_preview import feedback_port, plan_inputs, run_clock
from quest_bimanual_metrics import audit_rounds
from quest_bimanual_pilot import peak_joint_acceleration
from quest_bimanual_sdk_trial import bounded_corridors
from quest_episode import CHANNELS, document
from quest_interlock import latch_interlock, read_interlock
from quest_session import STATE
from quest_timing_report import read_rows


LIMITS = Limits(25.,8.,6.,10.,5.,10)


def stop_stamp():
    marker = STATE/'stop_live'
    state = marker.stat()
    return dict(st_dev=state.st_dev,st_ino=state.st_ino,st_mtime_ns=state.st_mtime_ns,
                st_ctime_ns=state.st_ctime_ns,st_size=state.st_size,sha256=sha256(marker))


def stop_changed(stamp):
    try:
        state = (STATE/'stop_live').stat()
        return any(getattr(state,key)!=value for key,value in stamp.items() if key!='sha256')
    except OSError:
        return True


def observe_stopped_pair(incident):
    capture = incident/'passive_feedback_after_stop.json'
    if capture.exists():
        raise ValueError('passive incident feedback already exists')
    result_path = incident/'result.json'
    result = load(result_path)
    if result.get('execute') is not True or result.get('completed') or len(result['rounds'])!=1:
        raise ValueError('an interrupted physical paired round is required')
    stopped, = result['rounds']
    if not all(stopped['holds'][arm]['held'] for arm in CHANNELS):
        raise ValueError('both arms require verified incident HOLD commands')
    qualification = load(verify_ref(result['qualification']))
    plan = load(verify_ref(qualification['scope']['plan']))
    _,profiles,_,_,_,_,_ = plan_inputs(plan,allow_analysis_only='mesh_envelope' in qualification['scope'])
    marker = stop_stamp()
    changed = lambda:stop_changed(marker)
    observed = {arm:[] for arm in CHANNELS}
    with hardware_lock(), ExitStack() as scope:
        site_check()
        ports = {arm:scope.enter_context(feedback_port(arm,profiles[arm])) for arm in CHANNELS}
        await_feedback(ports,changed)
        readers = mode_readers(ports)
        until = time.monotonic()+5.
        while time.monotonic()<until:
            check_stopped(changed)
            for arm in CHANNELS:
                sample = readers[arm]()
                observed[arm].append(dict(q_rad=sample.q.tolist(),measured_ns=sample.measured_ns,
                                          read_ns=sample.read_ns))
            time.sleep(.02)
        check_stopped(changed)
        if any(p.guard.sent or p.guard.blocked for p in ports.values()):
            raise ValueError('unexpected CAN transmission attempt in passive STOP observation')
    summary = {}
    for arm,samples in observed.items():
        readings = np.asarray([row['q_rad'] for row in samples])
        delta = float(np.max(np.abs(readings-stopped['holds'][arm]['q_rad'])))
        distinct = len({row['measured_ns'] for row in samples})
        if distinct<2 or delta>START_TOL_RAD/2:
            raise ValueError(f'{arm}: passive feedback did not settle at the recorded incident HOLD')
        summary[arm] = dict(final_q_rad=samples[-1]['q_rad'],samples=len(samples),distinct_samples=distinct,
                            max_joint_error_from_incident_hold_rad=delta)
    report = dict(passive=True,stop_still_set=True,retained_stop=marker,incident=ref(result_path),
                  summary=summary,observed=observed)
    document(capture,report)
    return report


def return_route(start,goal,models):
    duration = CONTROL_PERIOD_S
    for arm in CHANNELS:
        dense = np.linspace(start[arm],goal[arm],33)
        tcp = np.array([models[arm].pose(q).translation for q in dense])
        tcp_scaled_derivative = 32.*np.linalg.norm(np.diff(tcp,axis=0),axis=1).max()
        joints = np.abs(goal[arm]-start[arm]).max()
        duration = max(duration,1.875*tcp_scaled_derivative/.006,1.875*joints/math.radians(3.))
    intervals = math.ceil(duration/CONTROL_PERIOD_S)
    u = np.linspace(0.,1.,intervals+1)
    progress = u**3*(10.+u*(-15.+6.*u))
    routes = {c:start[c]+progress[:,None]*(goal[c]-start[c]) for c in CHANNELS}
    for arm in CHANNELS:
        routes[arm][0],routes[arm][-1] = start[arm],goal[arm]
    return routes


def retrace_outbound(start, submitted, models):
    last = {arm:q[-1] for arm,q in submitted.items()}
    scale = 1
    for arm,q in submitted.items():
        model = models[arm]
        if (np.max(np.abs(start[arm]-last[arm]))>START_TOL_RAD or
                np.linalg.norm(model.pose(start[arm]).translation-model.pose(last[arm]).translation)>START_TOL_M):
            raise ValueError(f'{arm}: incident HOLD is outside the last submitted target tolerance')
        tcp = np.array([model.pose(point).translation for point in q])
        scale = max(scale,math.ceil(np.linalg.norm(np.diff(tcp,axis=0),axis=1).max()/(.006*CONTROL_PERIOD_S)),
                    math.ceil(np.abs(np.diff(q,axis=0)).max()/(math.radians(3.)*CONTROL_PERIOD_S)))
    bridge = return_route(start,last,models)
    ticks = np.arange(len(submitted['can1']))
    phase = np.linspace(ticks[-1],0.,scale*ticks[-1]+1)
    return {arm:np.vstack((bridge[arm][:-1],np.column_stack([np.interp(phase,ticks,joint) for joint in q.T])))
            for arm,q in submitted.items()}


def guarded_pre_submit_fault(fault, sdk_budget):
    if fault['transfers'] or fault['feedback_fault'] is not None:
        return False
    if (fault['reason'],fault['arm'])==('not enough paired deadline after speed pacing','both'):
        return True
    return ((fault['reason'],fault['arm'])==('insufficient shared deadline for remaining SDK groups',CHANNELS[0])
            and fault['deadline_ns']-fault['due_ns']==DEADLINE_NS
            and fault['detected_ns']>fault['deadline_ns']-sum(sdk_budget.values())-1)


def make_guarded_recovery(incident, result, passive, stamped_stop, qualification):
    failed, = result['rounds']
    fault = failed['fault']
    if (not guarded_pre_submit_fault(fault,qualification['scope']['sdk_budget_ns'])
            or passive.get('retained_stop')!=stamped_stop or passive.get('incident')!=ref(incident/'result.json')
            or read_interlock(incident)!=result['interlock'] or result['interlock']['details']!=fault):
        raise ValueError('guarded retrace requires a retained deadline stop before either group and passive proof')
    plan_path = verify_ref(qualification['scope']['plan'])
    envelope_path = verify_ref(qualification['scope']['mesh_envelope'])
    plan = load(plan_path)
    bounds,profiles,sources,holds,mounts,forward,route = plan_inputs(plan,allow_analysis_only=True)
    events = incident/'events.jsonl'
    (_,rows,end), = audit_rounds([events])
    count = failed['completed_pairs']
    if not (end is None and 2<=count<forward and count==fault['tick']==len(rows)==fault['completed_pairs']):
        raise ValueError('guarded retrace requires the complete outbound prefix before an unsubmitted pair')
    sent_targets = dict.fromkeys(CHANNELS,0)
    for row in read_rows(events):
        if row['event']=='sent_frame' and row['operation']=='target':
            sent_targets[row['arm']] += 1
    if any(frames!=4*count for frames in sent_targets.values()):
        raise ValueError('the incident audit contains a partial or extra target group')
    for arm,q in route.items():
        if not np.array_equal(q[:count],[r['target_q_rad'][arm] for r in rows]):
            raise ValueError(f'{arm}: submitted targets differ from the qualified outbound route')
    models = {arm:configured_model(sources[arm]) for arm in CHANNELS}
    start = {arm:np.asarray(passive['summary'][arm]['final_q_rad']) for arm in CHANNELS}
    goal = {arm:q[0] for arm,q in route.items()}
    for arm,model in models.items():
        if (np.max(np.abs(start[arm]-failed['holds'][arm]['q_rad']))>START_TOL_RAD/2
                or not model.certify_adjacent_clearance()):
            raise ValueError(f'{arm}: incident HOLD or the collision certificate could not be reproduced')
    routes = retrace_outbound(start,{arm:q[:count] for arm,q in route.items()},models)
    recovery_limits = replace(bounds,tcp_speed_mm_s=LIMITS.tcp_speed_mm_s,joint_speed_deg_s=LIMITS.joint_speed_deg_s)
    corridors = {arm:Corridor(models[arm],start[arm],recovery_limits,goal[arm]) for arm in CHANNELS}
    stop = lambda:stop_changed(stamped_stop)
    corridors,scope = guarded_corridors(corridors,plan_path,envelope_path,mounts,routes,stop=stop,
                                        recovery_speed_cap=LIMITS)
    if scope!=qualification['scope']['mesh_guard']:
        raise ValueError('retrace must use the original qualified mesh boundaries')
    metrics = {}
    for arm,q in routes.items():
        model = models[arm]
        if np.any(peak_joint_acceleration(q)>model.joint_acc+1e-8):
            raise ValueError(f'{arm}: retrace exceeds the device joint acceleration limit')
        tcp = np.array([model.pose(point).translation for point in q])
        metrics[arm] = dict(original_hold=holds[arm],site_stop_mm=scope['site_limits_mm'][arm],
                            effective_limits=asdict(corridors[arm].limits),
                            joint_stop_deg=np.rad2deg(corridors[arm].joint_stop_rad).tolist(),
                            planned_tcp_peak_mm_s=float(1000.*np.linalg.norm(np.diff(tcp,axis=0),axis=1).max()/CONTROL_PERIOD_S),
                            planned_joint_peak_deg_s=float(np.rad2deg(np.abs(np.diff(q,axis=0)).max())/CONTROL_PERIOD_S))
    report = dict(completed=False,execute=False,physical_motion_frames=0,incident=ref(incident/'result.json'),
                  initial_passive_feedback=ref(incident/'passive_feedback_after_stop.json'),
                  incident_events=ref(events),original_qualification=result['qualification'],
                  retained_stop=stamped_stop,motion_limits=asdict(recovery_limits),
                  target_q_rad={arm:q.tolist() for arm,q in routes.items()},arm_bounds=metrics,
                  mesh_guard=scope,modeled_peer_clearance_mm=scope['reserved_gap_mm'],
                  waypoints=len(routes['can1']),nominal_duration_s=(len(routes['can1'])-1)*CONTROL_PERIOD_S,
                  implementation_sha256={**implementation(),Path(__file__).name:sha256(Path(__file__))})
    batch = Batch(routes,corridors,profiles,sources,len(routes['can1']),0,{},qualification['scope']['sdk_budget_ns'])
    return report,batch


def make_plan(incident):
    stamped_stop = stop_stamp()
    result_file = incident/'result.json'
    passive_file = incident/'passive_feedback_after_stop.json'
    result,passive = load(result_file),load(passive_file)
    if (result['execute'] is not True or result['completed'] or not result['rounds']
            or not passive['passive'] or not passive['stop_still_set']):
        raise ValueError('an interrupted paired execution and a passive post-stop snapshot are required')
    failed = result['rounds'][-1]
    fault = failed['fault']
    if (fault['transfers'] or failed['return_verified'] or not all(failed['holds'][c]['held'] for c in CHANNELS)):
        raise ValueError('this return applies only to a pre-submit paired deadline stop with bilateral HOLD')
    qualification = load(verify_ref(result['qualification']))
    if 'mesh_envelope' in qualification['scope']:
        return make_guarded_recovery(incident,result,passive,stamped_stop,qualification)
    if fault['reason']!='insufficient shared deadline for remaining SDK groups':
        raise ValueError('short retrace requires the paired pre-submit gate deadline stop')
    plan = load(verify_ref(qualification['scope']['plan']))
    _,profiles,sources,holds,mounts,_,_ = plan_inputs(plan)
    models = {c:configured_model(sources[c]) for c in CHANNELS}
    start = {c:np.asarray(passive['summary'][c]['final_q_rad']) for c in CHANNELS}
    goal = {c:np.asarray(plan['holds'][c]['q_rad']) for c in CHANNELS}
    for arm in CHANNELS:
        if np.max(np.abs(start[arm]-failed['holds'][arm]['q_rad']))>START_TOL_RAD/2:
            raise ValueError(f'{arm} moved away from the recorded incident HOLD')
        if not models[arm].certify_adjacent_clearance():
            raise ValueError(f'{arm} could not reproduce the qualified adjacent mesh certificate')
    routes = return_route(start,goal,models)
    original_anchored = {c:routes[c][::-1] for c in CHANNELS}
    originals = {c:Corridor(models[c],goal[c],LIMITS) for c in CHANNELS}
    bounds,separation,sweeps = bounded_corridors(originals,original_anchored,mounts,LIMITS)
    if any(sweeps[c]>qualification['scope']['arms'][c]['model_mesh_radius_mm'] for c in CHANNELS):
        raise ValueError('modeled recovery sweep exceeds the approved original route envelope')
    corridors = {c:Corridor(models[c],start[c],LIMITS,goal[c],
                            joint_stop_deg=np.rad2deg(bounds[c].joint_stop_rad)) for c in CHANNELS}
    metrics = {}
    for arm in CHANNELS:
        q, corridor = routes[arm],corridors[arm]
        corridor.check(q[0])
        for before,after in zip(q,q[1:]):
            corridor.step(before,after,CONTROL_PERIOD_S)
        tcp = np.array([models[arm].pose(point).translation for point in q])
        metrics[arm] = dict(original_hold=holds[arm],mesh_radius_bound_mm=sweeps[arm],
                            joint_stop_deg=np.rad2deg(bounds[arm].joint_stop_rad).tolist(),
                            planned_tcp_peak_mm_s=float(1000.*np.linalg.norm(np.diff(tcp,axis=0),axis=1).max()/
                                                       CONTROL_PERIOD_S),
                            planned_joint_peak_deg_s=float(np.rad2deg(np.abs(np.diff(q,axis=0)).max())/
                                                         CONTROL_PERIOD_S))
    report = dict(completed=False,execute=False,physical_motion_frames=0,incident=ref(result_file),
                  initial_passive_feedback=ref(passive_file),original_qualification=result['qualification'],
                  retained_stop=stamped_stop,motion_limits=asdict(LIMITS),
                  target_q_rad={c:routes[c].tolist() for c in CHANNELS},arm_bounds=metrics,
                  modeled_peer_clearance_mm=separation,waypoints=len(routes['can1']),
                  nominal_duration_s=(len(routes['can1'])-1)*CONTROL_PERIOD_S,
                  implementation_sha256={**implementation(),Path(__file__).name:sha256(Path(__file__))})
    batch = Batch(routes,corridors,profiles,sources,len(routes['can1']),0,{},dict.fromkeys(CHANNELS,6_000_000))
    return report,batch


def prepare(incident,output,execute_output):
    report,batch = make_plan(incident)
    execute_output = execute_output.resolve()
    if execute_output.exists() or execute_output==output.resolve():
        raise ValueError('reserve a distinct, unused output directory for the one-way execution')
    report['execute_output'] = str(execute_output)
    output.mkdir(parents=True,exist_ok=False)
    changed = lambda: stop_changed(report['retained_stop'])
    try:
        with hardware_lock(), ExitStack() as scope, (output/'events.jsonl').open('x') as events:
            site_check()
            ports = {c:scope.enter_context(feedback_port(c,batch.profiles[c])) for c in CHANNELS}
            await_feedback(ports,changed)
            readers = mode_readers(ports)

            def audit(event, **row):
                events.write(json.dumps(dict(event=event,**row),allow_nan=False)+'\n')

            report['preview'] = run_clock(batch.route,batch.forward,batch.corridors,readers,changed,audit)
            report['read_only_sent_frames'] = {c:len(ports[c].guard.sent) for c in CHANNELS}
            if any(report['read_only_sent_frames'].values()):
                raise ValueError('unexpected output in the read-only recovery preview')
        report['completed'] = not changed()
    finally:
        document(output/'qualification.json',report)
    return report


def confirmed_preview(args):
    path = args.qualification.resolve()
    expected = sha256(path)
    if not args.site_clear or not args.supervised or args.confirm_scope!=expected:
        raise PairRejected('explicit supervision and the confirmed one-way qualification are required')
    preview = load(path)
    if preview.get('execute_output')!=str(args.output.resolve()):
        raise PairRejected('the requested output is outside the confirmed one-way recovery')
    if (not preview['completed'] or preview['execute'] or preview['physical_motion_frames']
            or any(preview['read_only_sent_frames'].values())
            or preview['preview']['shared_ticks']!=preview['waypoints']):
        raise PairRejected('matching complete bilateral zero-motion recovery preview is required')
    return path,preview


def execute(args,interrupted):
    path,preview = confirmed_preview(args)
    incident = verify_ref(preview['incident']).parent
    verify_ref(preview['initial_passive_feedback'])
    regenerated,batch = make_plan(incident)
    if any(preview[key]!=value for key,value in regenerated.items() if key!='completed'):
        raise PairRejected('recovery route, preflight, STOP, or implementation differs from the preview')
    output = args.output.resolve()
    output.mkdir(parents=True,exist_ok=False)
    result = dict(completed=False,execute=True,recovery_only=True,qualification=ref(path),rounds=[],motion_frames=0)
    stop = lambda: interrupted.is_set() or stop_changed(preview['retained_stop']) or read_interlock(output) is not None

    def trip(fault):
        return latch_interlock(output,fault['arm'],fault['reason'],details=fault)

    try:
        with hardware_lock(), ExitStack() as scope:
            check_stopped(stop)
            site_check()
            firmware = current_device_settings(batch,stop)
            ports = {c:scope.enter_context(feedback_port(c,batch.profiles[c])) for c in CHANNELS}
            await_feedback(ports,stop)
            readers = mode_readers(ports)
            result['initial_feedback_rad'] = stable_start(batch,readers,stop)
            progress = [time.monotonic()]
            tripped = scope.enter_context(supervise(output,ports,interrupted,progress))

            def read(arm):
                sample = readers[arm]()
                progress[0] = time.monotonic()
                return sample

            def send(arm,frame,timeout=None):
                return ports[arm].guard.sender(frame,timeout=min(.01,timeout) if timeout is not None else .01)

            with audit_log(output/'events.jsonl') as (emit,check_audit):
                final = {}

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
                    if event=='sent_frame':
                        result['motion_frames'] += 1
                    if event=='paired_return_verified':
                        final.update(row['q_rad'])
                    emit(event,**row)

                move = {}
                for arm,p in ports.items():
                    p.arm.set_auto_set_motion_mode_enabled(False)
                    move[arm] = MoveJPort(p.arm,lambda c=arm:read(c),stopped,
                                         lambda event,c=arm,**row:audit(event,arm=c,**row),
                                         sender=lambda frame,timeout=None,c=arm:send(c,frame,timeout),
                                         max_speed=batch.corridors[arm].limits.controller_speed_percent)
                for arm,p in move.items():
                    check_stopped(stopped)
                    for c in CHANNELS:
                        read(c)
                    setup = {}
                    try:
                        p.set_held_speed(setup)
                    finally:
                        audit('paired_speed_setup',arm=arm,transfer=setup)
                row = run_pair(batch.route,batch.forward,0,batch.corridors,move,batch.budget_ns,0,
                               stopped,audit,trip,one_way=True)
                result['rounds'].append(dict(phase_ms=0,**row))
                if not row['return_verified'] or set(final)!=set(CHANNELS):
                    raise PairRejected(row.get('fault',{}).get('reason','both original HOLD poses must be verified'))
                check_stopped(stopped)
            if stop() or tripped.is_set():
                raise PairRejected('stop during one-way HOLD finalization')
            at_origin = replace(batch,route={c:batch.route[c][-1:] for c in CHANNELS})
            save_owned_holds(output,at_origin,final,firmware)
            if stop() or tripped.is_set():
                raise PairRejected('stop during one-way HOLD archival')
        result['completed'] = True
    except (Exception,KeyboardInterrupt) as error:
        result['interlock'] = trip(dict(arm=getattr(error,'arm','both'),reason=str(error) or 'operator stop'))
        result['error'] = result['interlock']['reason']
    finally:
        result['stop_retained'] = (STATE/'stop_live').exists()
        document(output/'result.json',result)
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    modes = parser.add_subparsers(dest='mode',required=True)
    observe = modes.add_parser('observe',help='record fresh bilateral encoder feedback while retaining the incident STOP')
    observe.add_argument('incident',type=Path)
    preview = modes.add_parser('prepare',help='zero-motion qualification using the retained incident STOP')
    preview.add_argument('incident',type=Path)
    preview.add_argument('--execute-output',type=Path,required=True)
    real = modes.add_parser('run',help='authorized one-way return with the incident STOP retained')
    real.add_argument('qualification',type=Path)
    real.add_argument('--site-clear',action='store_true')
    real.add_argument('--supervised',action='store_true')
    real.add_argument('--confirm-scope',required=True)
    for action in (preview,real):
        action.add_argument('--output',type=Path,required=True)
    args = parser.parse_args()
    if args.mode=='observe':
        observe_stopped_pair(args.incident)
        print((args.incident/'passive_feedback_after_stop.json').resolve())
        return
    if args.mode=='prepare':
        result = prepare(args.incident,args.output,args.execute_output)
    else:
        interrupted = Event()
        for sig in (signal.SIGINT,signal.SIGTERM):
            signal.signal(sig,lambda *_:interrupted.set())
        result = execute(args,interrupted)
    print(args.output.resolve())
    if not result['completed']:
        raise SystemExit(result.get('error','STOP state changed during recovery preview'))


if __name__ == '__main__':
    main()
