#!/usr/bin/env python3
"""Exercise the paired dispatcher with the NERO SDK on isolated virtual CAN buses."""

import argparse
from contextlib import ExitStack, contextmanager
import hashlib
import json
import math
from pathlib import Path
import struct
import uuid

import can
import numpy as np
from pyAgxArm import AgxArmFactory, ArmModel, create_agx_arm_config

from auto_research_teleop import sha256
from nero_pair_dispatch import (DEADLINE_NS, GUARDED_PREPARATION_LEAD_NS, EncoderSample, MoveJPort,
                                PairRejected, PERIOD_NS, TARGET_IDS, run_pair)
from nero_research_round import Corridor, START_TOL_RAD
from quest_bimanual_pilot import paired_geometry
from quest_bimanual_preview import plan_inputs, preflight
from quest_bimanual_response import AxisResponse, build_timing, verify_targets
from quest_bimanual_scope import plan_wrist_scopes
from quest_episode import CHANNELS, document
from quest_interlock import latch_interlock
from quest_swept_motion import joint_box_mesh_travel
from quest_timing_report import percentiles, read_rows


FAULTS = ('stale-right-between','left-drive-fault-between','operator-stop-between','late-before',
          'late-left-return','left-incomplete-group','right-incomplete-group','right-sdk-short-return',
          'operator-stop-after-both')
ACTIVE_MOTION_FAULTS = ('late-first-gate','stale-right-between','right-incomplete-group','operator-stop-after-both')
DEADLINE_TRACE_OFFSETS = (0,7,19,31,51,70)
PER_ARM_BUDGET_NS = 6_000_000


class TrialClock:
    def __init__(self, injected=None, fault_tick=12):
        self.now = 1_000_000_000
        self.tick = -1
        self.injected = injected
        self.fault_tick = fault_tick
        self.left_finished = False
        self.right_finished = False
        self.sdk_duration_ns = {}

    def clock(self):
        return self.now

    def wait(self, seconds):
        self.now += max(1,round(seconds*1e9))

    def fault(self, name):
        return self.tick==self.fault_tick and self.injected==name

    def stopped(self):
        return ((self.left_finished and self.fault('operator-stop-between'))
                or (self.right_finished and self.fault('operator-stop-after-both')))


@contextmanager
def virtual_device(channel, firmware, initial, model, sdk_ms, clock, audit):
    """Drive the fitted response only after an exact SDK group crosses the virtual bus."""
    bus_name = f'quest-bimanual-dispatch-{uuid.uuid4().hex}'
    config = create_agx_arm_config(robot=ArmModel.NERO, firmeware_version=firmware,
                                   interface='virtual',channel=bus_name)
    arm = AgxArmFactory.create_arm(config)
    with can.Bus(interface='virtual',channel=bus_name) as observer:
        arm.connect(start_read_thread=False)
        try:
            arm.set_auto_set_motion_mode_enabled(False)
            plant = AxisResponse(initial,0.,model,0.)
            comm = arm.get_context().get_comm()
            raw_send = comm.send
            frame_ns = round(sdk_ms*1e6/len(TARGET_IDS))
            phase_ns = 0 if channel=='can1' else 2_500_000
            name = 'left' if channel=='can1' else 'right'
            assembled = []
            digest = hashlib.sha256()
            counts = {'setup':0,'target':0,'hold':0}

            def receive():
                now = clock.clock()
                if clock.left_finished and ((channel=='can1' and clock.fault('left-drive-fault-between'))
                                             or (channel=='can0' and clock.fault('stale-right-between'))):
                    if channel=='can1':
                        raise PairRejected('injected left drive fault',channel)
                    return EncoderSample(initial,now-200_000_000,now)
                sample_ns = now-(now-phase_ns)%PERIOD_NS
                return EncoderSample(plant.sample(sample_ns/1e9),sample_ns,now)

            def transmit(frame, timeout=None):
                operation = port.guard.operation
                if operation=='setup':
                    raw_send(frame,timeout=timeout)
                    received = observer.recv(timeout=0.)
                    if received is None or received.arbitration_id!=0x151 or received.data!=frame.data:
                        raise RuntimeError('virtual CAN observer did not receive the exact speed setup frame')
                    counts['setup'] += 1
                    return
                if frame.arbitration_id==TARGET_IDS[0]:
                    assembled.clear()
                if frame.arbitration_id!=TARGET_IDS[len(assembled)]:
                    raise RuntimeError('unexpected order in virtual MOVE_J target group')
                if operation=='target' and frame.arbitration_id==0x157 and clock.fault(name+'-incomplete-group'):
                    raise can.CanError('injected transport failure within virtual MOVE_J group')
                raw_send(frame,timeout=timeout)
                received = observer.recv(timeout=0.)
                if received is None or received.arbitration_id!=frame.arbitration_id or received.data!=frame.data:
                    raise RuntimeError('virtual CAN observer did not receive the exact SDK frame')
                counts[operation] += 1
                if operation=='target':
                    digest.update(struct.pack('>H',received.arbitration_id))
                    digest.update(received.data)
                assembled.append(bytes(received.data))
                total = clock.sdk_duration_ns.get(channel) if operation=='target' else None
                if total is None:
                    clock.now += frame_ns
                else:
                    share,remainder = divmod(total,len(TARGET_IDS))
                    clock.now += share+int(len(assembled)<=remainder)
                if len(assembled)==len(TARGET_IDS):
                    payload = b''.join(assembled[:-1])+assembled[-1][:4]
                    target = np.deg2rad(np.asarray(struct.unpack('>7i',payload))/1000.)
                    plant.command(clock.clock()/1e9,target)
                    if operation=='target' and channel=='can1':
                        clock.left_finished = True
                        if clock.fault('late-left-return'):
                            clock.now += 40_000_000
                    if operation=='target' and channel=='can0':
                        clock.right_finished = True

            comm.send = transmit
            port = MoveJPort(arm,receive,clock.stopped,lambda event,**row:audit(event,arm=channel,**row),
                             clock_ns=clock.clock)
            if channel=='can0' and clock.injected=='right-sdk-short-return':
                sdk_move = arm.move_j

                def incomplete_success(target):
                    if port.guard.operation!='target' or not clock.fault('right-sdk-short-return'):
                        return sdk_move(target)
                    guarded_send = comm.send

                    def omit_last(frame, timeout=None):
                        if frame.arbitration_id!=TARGET_IDS[-1]:
                            guarded_send(frame,timeout=timeout)

                    comm.send = omit_last
                    try:
                        return sdk_move(target)
                    finally:
                        comm.send = guarded_send

                arm.move_j = incomplete_success
            yield port,counts,digest
        finally:
            arm.disconnect()


def bounded_corridors(corridors, routes, transforms, limits):
    _,_,hold_clearance = paired_geometry(corridors,{arm:q[:1] for arm,q in routes.items()},transforms)
    sweep = {}
    for channel,q in routes.items():
        box = np.minimum(np.max(np.abs(q-q[0]),axis=0)+START_TOL_RAD,math.radians(limits.joint_deg))
        model = corridors[channel].model
        sweep[channel] = max(joint_box_mesh_travel(model,box).values())
        corridors[channel] = Corridor(model,q[0],limits,joint_stop_deg=np.rad2deg(box))
    clearance = hold_clearance-sum(sweep.values())
    if clearance<=0.:
        raise ValueError('encoder stop boxes do not establish peer separation')
    return corridors,clearance,sweep


def qualification(path, *, full_route_analysis=False, mesh_envelope=None):
    venue = json.loads((path/'result.json').read_text())
    if not venue['completed'] or venue['execute'] or any(venue['transmitted_frames'].values()):
        raise ValueError('an accepted passive paired preview is required')
    plan_path = Path(venue['plan'])
    if sha256(plan_path)!=venue['plan_sha256']:
        raise ValueError('paired plan changes require a new read-only preview')
    plan = json.loads(plan_path.read_text())
    if full_route_analysis and not (venue.get('analysis_only') is True and plan.get('analysis_only') is True):
        raise ValueError('the full-route virtual option requires matching passive analysis evidence')
    limits,profiles,sources,_,transforms,forward,routes = plan_inputs(
        plan,require_current_hold=False,allow_analysis_only=full_route_analysis)
    preparation_lead = venue.get('preparation_lead_ns',0)
    if type(preparation_lead) is not int or preparation_lead not in (0,GUARDED_PREPARATION_LEAD_NS):
        raise ValueError('unrecognized paired preparation lead')
    corridors,_,clearance = preflight(sources,limits,routes,transforms,True,lambda:False,
                                      full_route_analysis=full_route_analysis,wrist_scopes=plan_wrist_scopes(plan))
    scope = None
    if mesh_envelope is not None:
        from quest_bimanual_envelope import guarded_corridors

        corridors,scope = guarded_corridors(corridors,plan_path,mesh_envelope,transforms,routes)
    if not full_route_analysis:
        corridors,clearance,_ = bounded_corridors(corridors,routes,transforms,limits)
    timings = []
    for trial in venue['rounds']:
        if trial['geometry']!='certified':
            continue
        rows = [r for r in read_rows(path/trial['events']) if r['event']=='paired_waypoint']
        verify_targets(rows,plan,trial)
        if any(r['due_ns']-r.get('preparation_due_ns',r['due_ns'])!=preparation_lead for r in rows):
            raise ValueError('passive logs differ from the declared preparation clock')
        due,ready,_ = build_timing(rows)
        stages = None
        if rows and 'prepare_done_ns' in rows[0]:
            markers = np.array([(row['due_ns'],row['prepare_done_ns'],row['left_gate_ready_ns'],row['ready_ns'])
                                for row in rows],dtype=np.int64)
            if np.any(markers[:,1]>markers[:,2]) or np.any(markers[:,2]<markers[:,0]):
                raise ValueError('guarded passive stage timestamps regressed')
            # A check completed before the release uses no time inside the
            # command period. Never move the latest gates before that release.
            markers[:,1] = np.maximum(markers[:,0],markers[:,1])
            stages = np.diff(markers,axis=1)
            if np.any(stages<0):
                raise ValueError('guarded passive stage timestamps regressed')
        timings.append((trial['repeat'],ready-due,stages))
    if not timings:
        raise ValueError('paired preview needs a certified-geometry round')
    return routes,corridors,profiles,forward,plan['dwell_ticks'],timings,clearance,scope,preparation_lead


def trial(routes, corridors, profiles, forward, dwell, delays, fit, pace, fault, folder, *, one_way=False,
          per_arm_release=False, gate_delays_ns=None, sdk_durations_ns=None, fault_tick=12,preparation_lead_ns=0):
    if gate_delays_ns is not None:
        gate_delays_ns = np.asarray(gate_delays_ns,dtype=np.int64)
    if sdk_durations_ns is not None:
        sdk_durations_ns = np.asarray(sdk_durations_ns,dtype=np.int64)
    shape = (len(routes[CHANNELS[0]]),2)
    for values in (gate_delays_ns,sdk_durations_ns):
        if values is not None and (values.shape!=shape or np.any(values<0)):
            raise ValueError('virtual gate and SDK delays need two nonnegative durations per waypoint')
    clock = TrialClock(fault,fault_tick)
    guards = {arm:corridor.mesh_envelope for arm,corridor in corridors.items()
              if getattr(corridor.mesh_envelope,'reset_measurements',None)}
    for guard in guards.values():
        guard.reset_measurements()
    sdk_ms = {arm:fit['sdk_duration_ms'][arm]['p95'] for arm in CHANNELS}
    budget_stat = 'max' if guards else 'p99'
    floor = PER_ARM_BUDGET_NS if per_arm_release else 0
    budget = {arm:max(floor,math.ceil(fit['sdk_duration_ms'][arm][budget_stat]*1e6)) for arm in CHANNELS}
    folder.mkdir()
    paired_times,skew = [],[]
    gate_slot = None
    gate_deadline = None

    def prepare(index,due):
        nonlocal gate_slot,gate_deadline
        clock.tick = index
        clock.left_finished = False
        clock.right_finished = False
        if sdk_durations_ns is not None:
            clock.sdk_duration_ns = dict(zip(CHANNELS,map(int,sdk_durations_ns[index]),strict=True))
        time_needed = 38_000_000 if clock.fault('late-before') else int(delays[index])
        clock.now = max(clock.now,due+time_needed)
        gate_slot = 0 if gate_delays_ns is not None or clock.fault('late-first-gate') else None
        gate_deadline = due+DEADLINE_NS

    with (folder/'events.jsonl').open('x',buffering=65536) as log, ExitStack() as scope:
        def audit(event, **row):
            if event=='paired_sdk_waypoint':
                paired_times.append(max(row['receipts_ns'].values()))
                skew.append((max(row['receipts_ns'].values())-min(row['receipts_ns'].values()))/1e6)
            log.write(json.dumps(dict(event=event,virtual_monotonic_ns=clock.clock(),**row),allow_nan=False)+'\n')

        def trip(fault_row):
            nonlocal gate_slot
            gate_slot = None
            latch_interlock(folder,fault_row['arm'],fault_row['reason'],details=fault_row)

        devices = {arm:scope.enter_context(virtual_device(arm,profiles[arm],routes[arm][0],fit['models'][arm],
                                                         sdk_ms[arm],clock,audit)) for arm in CHANNELS}
        if gate_delays_ns is not None or fault=='late-first-gate':
            port = devices[CHANNELS[0]][0]
            read = port.read

            def read_with_gate_delay():
                nonlocal gate_slot
                if gate_slot is not None:
                    if gate_delays_ns is not None:
                        clock.now += int(gate_delays_ns[clock.tick][gate_slot])
                    if gate_slot==0 and clock.fault('late-first-gate'):
                        clock.now = max(clock.now,gate_deadline-sum(budget.values())+80_000)
                    gate_slot = 1 if gate_slot==0 else None
                return read()

            port.read = read_with_gate_delay
        for arm in CHANNELS:
            transfer = {}
            devices[arm][0].set_held_speed(transfer)
            audit('paired_speed_setup',arm=arm,transfer=transfer)
        result = run_pair(routes,forward,dwell,corridors,{arm:dev[0] for arm,dev in devices.items()},budget,
                          round(pace*1e6),clock.stopped,audit,trip,prepare=prepare,clock=clock.clock,
                          wait=clock.wait,one_way=one_way,per_arm_release=per_arm_release,
                          preparation_lead_ns=preparation_lead_ns)
        result['virtual_sdk_frames'] = {arm:dev[1] for arm,dev in devices.items()}
        result['target_payload_sha256'] = {arm:dev[2].hexdigest() for arm,dev in devices.items()}
        if guards:
            result['mesh_guards'] = {arm:guard.summary() for arm,guard in guards.items()}
    return dict(**result,folder=str(folder),pace_ms=pace,injected_fault=fault,per_arm_release=per_arm_release,
                sdk_budget_ns=budget,
                virtual_pair_completion_interval_ms=percentiles(np.diff(paired_times)/1e6),
                virtual_sdk_return_skew_ms=percentiles(skew))


def expected_fault(result, name, tick=12):
    if (result['completed'] or result['return_verified'] or not result['fault']
            or result['fault']['tick']!=tick or result['completed_pairs']!=tick):
        return False
    attempted = {arm:len(group['attempted_ids']) for arm,group in result['fault']['transfers'].items()}
    returned = {arm:len(group['returned_ids']) for arm,group in result['fault']['transfers'].items()}
    if name=='late-before':
        return not attempted and 'deadline' in result['fault']['reason'] and all(
            h['held'] for h in result['holds'].values())
    if name=='late-first-gate':
        info = result['fault']
        gate = info['stages']['gates'].get('can1',{})
        return (not info['transfers'] and info['arm']=='can1' and set(info['stages']['gates'])=={'can1'}
                and 'shared deadline for remaining SDK groups' in info['reason']
                and gate.get('sdk_cutoff_ns',0)<gate.get('ready_ns',0)<gate.get('encoder_cutoff_ns',0)
                and all(result['holds'][arm]['held'] for arm in CHANNELS))
    if name.endswith('incomplete-group'):
        side = 'can1' if name.startswith('left') else 'can0'
        peer = 'can0' if side=='can1' else 'can1'
        return (attempted.get(side)==3 and returned.get(side)==2
                and returned.get(peer,0)==(0 if side=='can1' else 4)
                and not result['holds'][side]['held'] and result['holds'][peer]['held'])
    if name=='right-sdk-short-return':
        return (attempted==returned=={'can1':4,'can0':3}
                and 'without the complete' in result['fault']['reason']
                and result['holds']['can1']['held'] and not result['holds']['can0']['held'])
    if name=='operator-stop-after-both':
        return (attempted==returned=={'can1':4,'can0':4} and 'stopped' in result['fault']['reason']
                and all(h['held'] for h in result['holds'].values()))
    if attempted!={'can1':4} or returned!={'can1':4}:
        return False
    suppression = {'stale-right-between':'can0','left-drive-fault-between':'can1'}.get(name)
    expected_reason = {'stale-right-between':'stale','left-drive-fault-between':'drive fault',
                       'operator-stop-between':'stopped','late-left-return':'deadline'}[name]
    return expected_reason in result['fault']['reason'] and all(
        result['holds'][arm]['held']==(arm!=suppression) for arm in CHANNELS)


def deadline_profile(path,fit):
    trace = json.loads(path.read_text())
    for name in ('incident','incident_events','original'):
        entry = trace[name]
        if sha256(Path(entry['path']))!=entry['sha256']:
            raise ValueError(f'physical deadline trace evidence changed: {name}')
    original = json.loads(Path(trace['incident']['path']).read_text())
    if original['execute'] is not True or original['completed']:
        raise ValueError('paired release stress test requires a stopped physical trace')
    rows = trace['observed_spans_ns']
    keys = ('left_ready_after_release_ns','between_ns','left_scope_ns','right_scope_ns')
    if (len(rows)!=original['rounds'][-1]['completed_pairs']+1 or len(rows)<=max(DEADLINE_TRACE_OFFSETS)
            or any(type(row[k]) is not int or not 0<=row[k]<=2*PERIOD_NS for row in rows for k in keys)):
        raise ValueError('incomplete measured paired release timing spans')
    gates = np.array([[row[k] for k in keys[:2]] for row in rows],dtype=np.int64)
    timing = {}
    for arm,key in zip(CHANNELS,keys[2:]):
        p95 = float(np.percentile([row[key]/1e6 for row in rows[:-1]],95))
        p99 = max(fit['sdk_duration_ms'][arm]['p99'],PER_ARM_BUDGET_NS/1e6)
        if p95>p99:
            raise ValueError(f'{arm}: measured send duration exceeds the configured admission budget')
        timing[arm] = dict(p95=p95,p99=p99)
    return {**fit,'sdk_duration_ms':timing},gates


def guarded_deadline_profile(path):
    from quest_bimanual_deadline import completed_cost_trace
    from quest_bimanual_live import ref, verify_ref

    trace = json.loads(path.read_text())
    incident = verify_ref(trace['incident'])
    log = verify_ref(trace['incident_events'])
    plan_path = verify_ref(trace['original'])
    result = json.loads(incident.read_text())
    if result.get('execute') is not True or result.get('completed') or log!=incident.with_name('events.jsonl'):
        raise ValueError('guarded timing stress requires the original stopped physical audit')
    certification = json.loads(verify_ref(result['qualification']).read_text())
    scope = certification['scope']
    stopped, = result['rounds']
    fault = stopped['fault']
    independent = scope.get('per_arm_release',False)
    if independent:
        cutoff = fault['deadline_ns']-sum(scope['sdk_budget_ns'].values())-1
        recognized_stop = (fault['arm']=='can1'
                           and fault['reason']=='insufficient shared deadline for remaining SDK groups'
                           and fault['detected_ns']>cutoff)
    else:
        recognized_stop = fault['reason']=='not enough paired deadline after speed pacing'
    if (scope['plan']!=ref(plan_path) or 'mesh_envelope' not in scope or stopped['phase_ms']!=0
            or not recognized_stop or fault['transfers']):
        raise ValueError('guarded timing stress requires a guarded stop before either target group')
    rows = [r for r in read_rows(log) if r['event']=='paired_sdk_waypoint']
    plan = json.loads(plan_path.read_text())
    _,_,_,_,_,_,routes = plan_inputs(plan,require_current_hold=False,allow_analysis_only=True)
    if (len(rows)!=fault['tick'] or len(rows)!=stopped['completed_pairs'] or len(rows)<=max(DEADLINE_TRACE_OFFSETS)
            or any(r['tick']!=i or any(not np.array_equal(r['target_q_rad'][arm],routes[arm][i])
                                       for arm in CHANNELS) for i,r in enumerate(rows))):
        raise ValueError('guarded timing stress differs from the frozen submitted target prefix')
    measured = completed_cost_trace(rows,independent_release=independent)
    gate = np.asarray([[r['left_ready_after_release_ns'],r['between_ns']] for r in measured],dtype=np.int64)
    sdk = np.asarray([[r['left_scope_ns'],r['right_scope_ns']] for r in measured],dtype=np.int64)
    return gate,sdk


def combined_gate_delays(stages, measured):
    if stages is None:
        raise ValueError('guarded per-arm stress requires both gate stages in the passive timing audit')
    preparation,left,right = stages.T
    # In a shared live trace the first gate residual can already include preparation.
    combined = np.column_stack((np.maximum(left,measured[:,0]-preparation),np.maximum(right,measured[:,1])))
    return preparation,combined


def active_motion_faults(routes, corridors, profiles, forward, dwell, delays, fit, output, *, per_arm_release=False,
                         preparation_lead_ns=0):
    output.mkdir()
    increments = np.maximum.reduce([np.max(np.abs(np.diff(q,axis=0)),axis=1) for q in routes.values()])
    forward_peak = 1+int(np.argmax(increments[:forward-1]))
    return_peak = forward+int(np.argmax(increments[forward-1:]))
    for phase,tick in (('outbound',forward_peak),('return',return_peak)):
        for fault in ACTIVE_MOTION_FAULTS:
            result = trial(routes,corridors,profiles,forward,dwell,delays,fit,0.,fault,
                           output/f'{phase}_{fault}',fault_tick=tick,per_arm_release=per_arm_release,
                           preparation_lead_ns=preparation_lead_ns)
            yield dict(result, fault_phase=phase,fault_tick=tick,fault_verified=expected_fault(result,fault,tick))


def run(previews, fit_path, output, *, deadline_trace=None, full_route_analysis=False, active_faults_only=False,
        mesh_envelope=None):
    if mesh_envelope is not None and not full_route_analysis:
        raise ValueError('paired mesh-envelope trials require full-route analysis')
    fit = json.loads(fit_path.read_text())
    per_arm = deadline_trace is not None
    guarded_stress = per_arm and mesh_envelope is not None
    if guarded_stress:
        gates,sdk = guarded_deadline_profile(deadline_trace)
    elif per_arm:
        fit,gates = deadline_profile(deadline_trace,fit)
    output.mkdir(parents=True,exist_ok=False)
    report = dict(completed=False,virtual_can=True,physical_can_frames=0,fit_sha256=sha256(fit_path),
                  analysis_only=full_route_analysis,active_faults_only=active_faults_only,
                  per_arm_release=per_arm,
                  implementation_sha256={path.name:sha256(path) for path in
                                         (Path(__file__),Path(__file__).with_name('nero_pair_dispatch.py'),
                                          Path(__file__).with_name('nero_safe_teleop.py'))},windows=[],faults=[])
    if per_arm:
        report['deadline_trace'] = dict(path=str(deadline_trace.resolve()),sha256=sha256(deadline_trace))
        if guarded_stress:
            timing_code = Path(__file__).with_name('quest_bimanual_deadline.py')
            report['implementation_sha256'][timing_code.name] = sha256(timing_code)
    if mesh_envelope is not None:
        report['paired_mesh_envelope'] = dict(path=str(mesh_envelope.resolve()),sha256=sha256(mesh_envelope))
        for name in ('quest_bimanual_envelope.py','quest_bimanual_preview.py','quest_bimanual_scope.py',
                     'nero_research_round.py','quest_swept_motion.py'):
            report['implementation_sha256'][name] = sha256(Path(__file__).with_name(name))
    try:
        for i,preview in enumerate(previews):
            routes,corridors,profiles,forward,dwell,timings,clearance,scope,preparation_lead = qualification(
                preview,full_route_analysis=full_route_analysis,mesh_envelope=mesh_envelope)
            window = dict(preview=str(preview.resolve()),preview_sha256=sha256(preview/'result.json'),
                          estimated_peer_clearance_mm=clearance,preparation_lead_ns=preparation_lead,rounds=[])
            if scope is not None:
                window['mesh_guard_scope'] = scope
            report['windows'].append(window)
            if active_faults_only:
                for result in active_motion_faults(routes,corridors,profiles,forward,dwell,timings[0][1],
                                                  fit,output/f'window_{i+1:02d}',
                                                  preparation_lead_ns=preparation_lead):
                    report['faults'].append(result)
                    if not result['fault_verified']:
                        raise RuntimeError(f'fault outcome differed during {result["fault_phase"]} at {result["fault_tick"]}')
                continue
            for repeat,delay,stages in timings:
                order = (0.,) if per_arm else (0.,5.) if repeat%2 else (5.,0.)
                for pace in order:
                    offsets = DEADLINE_TRACE_OFFSETS if per_arm else (None,)
                    for offset in offsets:
                        suffix = '' if offset is None else f'_offset{offset}'
                        phases,sdk_times = None,None
                        prepare = delay
                        if per_arm:
                            indices = (np.arange(len(delay))+offset)%len(gates)
                            phases = gates[indices]
                            if guarded_stress:
                                prepare,phases = combined_gate_delays(stages,phases)
                                sdk_times = sdk[indices]
                        name = output/f'{i+1:02d}_repeat{repeat}_pace{pace:g}{suffix}'
                        result = trial(routes,corridors,profiles,forward,dwell,prepare,fit,pace,None,name,
                                       per_arm_release=per_arm,gate_delays_ns=phases,sdk_durations_ns=sdk_times,
                                       preparation_lead_ns=preparation_lead)
                        window['rounds'].append(dict(repeat=repeat,trace_offset=offset,**result))
                        if not result['completed']:
                            raise RuntimeError(f'virtual healthy paired round failed: {result.get("fault")}')
            if any(len({r['target_payload_sha256'][arm] for r in window['rounds']})!=1 for arm in CHANNELS):
                raise RuntimeError('paced virtual rounds transmitted different targets')
            if i==0:
                for fault in FAULTS:
                    result = trial(routes,corridors,profiles,forward,dwell,timings[0][1],fit,0. if per_arm else 5.,
                                   fault,output/f'fault_{fault}',per_arm_release=per_arm,
                                   preparation_lead_ns=preparation_lead)
                    result['fault_verified'] = expected_fault(result,fault)
                    report['faults'].append(result)
                    if not result['fault_verified']:
                        raise RuntimeError(f'unexpected virtual paired fault outcome for {fault}')
                if guarded_stress:
                    report['active_faults'] = list(active_motion_faults(
                        routes,corridors,profiles,forward,dwell,timings[0][1],fit,output/'active_faults',
                        per_arm_release=True,preparation_lead_ns=preparation_lead))
                    if not all(row['fault_verified'] for row in report['active_faults']):
                        raise RuntimeError('unexpected guarded per-arm fault outcome during motion')
        report['completed'] = True
    except (ValueError,RuntimeError,OSError,KeyboardInterrupt) as error:
        report['error'] = str(error) or 'virtual paired trial interrupted'
    finally:
        document(output/'result.json',report)
    return report


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('fit',type=Path)
    parser.add_argument('previews',type=Path,nargs='+')
    parser.add_argument('--output',type=Path,required=True)
    parser.add_argument('--deadline-trace',type=Path,
                        help='stress per-arm release at 0 ms using the archived physical deadline timings')
    parser.add_argument('--full-route-analysis',action='store_true',
                        help='exercise a long passive plan on virtual CAN without making it eligible for live replay')
    parser.add_argument('--active-faults-only',action='store_true',
                        help='inject feedback, frame and STOP faults at peak motion in both legs')
    parser.add_argument('--mesh-envelope',type=Path,
                        help='check the archived directional and stand-frame boundaries on every virtual gate')
    args = parser.parse_args()
    if args.active_faults_only and (not args.full_route_analysis or args.deadline_trace):
        parser.error('active faults use the full-route analysis with the passive timing trace')
    if args.mesh_envelope and not args.full_route_analysis:
        parser.error('--mesh-envelope requires --full-route-analysis')
    report = run(args.previews,args.fit,args.output,deadline_trace=args.deadline_trace,
                 full_route_analysis=args.full_route_analysis,active_faults_only=args.active_faults_only,
                 mesh_envelope=args.mesh_envelope)
    print(args.output.resolve()/'result.json',flush=True)
    if not report['completed']:
        print(report['error'],flush=True)
    return 0 if report['completed'] else 2


if __name__=='__main__':
    raise SystemExit(main())
