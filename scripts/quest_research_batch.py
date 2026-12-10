#!/usr/bin/env python3
"""Prepare and run Quest-derived finite research batches, preview by default."""

import argparse
from contextlib import ExitStack
from dataclasses import asdict
import fcntl
import json
import os
from pathlib import Path
import signal
import socket
import subprocess
import sys
import time

import numpy as np

from auto_research_teleop import ARMS, VARIANTS, clip_key, configured_model, load_arm, sha256
from nero_feedback import JOINT_IDS, SOFT_LIMITS
from nero_research_round import (RECOVERY_OPERATIONS, SWEEP_DIRECTIONS, Corridor, Limits, ResearchRejected, START_TOL_RAD,
                                 confirmed_workspace, decode_plan, planning_speed_limits, recovery_hold_path, run_round)
from nero_safe_teleop import CONTROL_PERIOD_S, MotionRejected, ResearchClutch, head_relative_grip, vector7
from quest_episode import CHANNELS, document
from quest_interlock import latch_interlock
from quest_session import CONTROL, ROOT, STATE, read_action
from quest_timing_report import read_rows


class MonitoredJointFeedbackError(RuntimeError):
    def __init__(self, age, quality):
        super().__init__('monitored arm joint feedback unavailable or stale')
        self.feedback_ages_s = {'sdk_joint_vector': age if age is not None and np.isfinite(age) else None}
        self.feedback_sample_quality = quality


def monitored_joint_vector(arm):
    joints = arm.get_joint_angles()
    if joints is None:
        raise MonitoredJointFeedbackError(None,'missing')
    age = time.time()-joints.timestamp
    if not -.005<=age<SOFT_LIMITS[JOINT_IDS[-1]]:
        quality = 'invalid_timestamp' if not np.isfinite(age) or age<-.005 else 'stale'
        raise MonitoredJointFeedbackError(age,quality)
    return vector7(joints.msg)


def dense_waypoints(plan, model, corridor, scale):
    """Keep the retimed route duration, placing waypoints on the 50 Hz grid."""
    positions = np.asarray(plan['q_rad'])
    source = plan['quest_sequences']
    closed = plan.get('closed_loop')
    inputs = []
    samples = closed['samples'] if closed is not None else None
    if samples:
        origin_stamp = samples[0][0]
    q_new = [positions[0].tolist()]
    seq_new = [source[0]]
    if samples:
        inputs.append(samples[0])
    previous = positions[0]
    for i,(a,b) in enumerate(zip(positions,positions[1:])):
        if samples:
            stamp_a,pose_a = samples[i]
            stamp_b,pose_b = samples[i+1]
            pose_a,pose_b = np.asarray(pose_a),np.asarray(pose_b)
            arc = model.pin.log3(pose_a[:3,:3].T@pose_b[:3,:3])
        for step in range(1,scale+1):
            u = step/scale
            desired = a+(b-a)*u
            corridor.step(previous,desired,CONTROL_PERIOD_S)
            q_new.append(desired.tolist())
            seq_new.append(source[i+1] if step==scale else source[i])
            previous = desired
            if samples:
                pose = pose_a.copy()
                pose[:3,3] += u*(pose_b[:3,3]-pose_a[:3,3])
                pose[:3,:3] = pose_a[:3,:3]@model.pin.exp3(u*arc)
                stamp = origin_stamp+scale*(stamp_a-origin_stamp+u*(stamp_b-stamp_a))
                inputs.append([stamp,pose.tolist()])
    if closed is not None:
        closed['samples'] = inputs
    plan.update(q_rad=q_new,quest_sequences=seq_new,retained_ticks=len(q_new),
                original_retained_ticks=len(positions),time_scale=1.,dense_route_time_scale=scale)


def prepare(args):
    experiment = args.experiment.resolve()
    manifest = json.loads((experiment/'experiment.json').read_text())
    results = json.loads((experiment/'results.json').read_text())
    limits = Limits(args.tcp_mm,args.rotation_deg,args.joint_deg,args.tcp_speed_mm_s,
                    args.joint_speed_deg_s,args.controller_speed_percent)
    requested = set(args.clip)
    candidates = list(dict.fromkeys(args.candidate))
    if args.paired_submit_offset_ms and candidates!=['current']:
        raise ValueError('a timing-only pair uses one current controller and the same waypoint sequence')
    if args.closed_loop and set(candidates)-{'current','two-iterations','one-iteration'}:
        raise ValueError('closed-loop research uses direct Quest timing and varies the IK iteration count')
    trials = []
    for identity in sorted(requested):
        cases = {r['candidate']:r for r in results if clip_key(r)==identity}
        if set(candidates)-cases.keys():
            raise ValueError(f'{identity} lacks one or more selected candidates')
        reference = cases[candidates[0]]
        channel,press = reference['arm'],reference['press']
        source = {key:list(read_rows(experiment/cases[key]['log'])) for key in candidates}
        if args.require_complete and len({len(rows) for rows in source.values()})!=1:
            raise ValueError(f'{channel}:{press} candidates must cover the same number of ticks')
        anchor = np.asarray(cases[candidates[0]]['initial_q_rad'])
        if any(not np.array_equal(anchor,np.asarray(cases[key]['initial_q_rad'])) for key in candidates):
            raise ValueError(f'{channel}:{press} candidates have different starting positions')
        model = configured_model(manifest['device_manifest'][channel])
        corridor = Corridor(model,anchor,limits)
        grouped = {key:[] for key in candidates}
        previous = dict.fromkeys(candidates,anchor)
        stop_reason = None
        for frames in zip(*(source[key] for key in candidates)):
            accepted = {}
            if len({row['t_ns'] for row in frames})!=1:
                raise ValueError('offline candidate clocks differ')
            for key,row in zip(candidates,frames):
                target = np.asarray(row['q'])
                try:
                    corridor.step(previous[key],target,CONTROL_PERIOD_S*args.time_scale)
                except (ResearchRejected,MotionRejected) as error:
                    if args.require_complete:
                        raise ValueError(f'{channel}:{press} {key}, Quest sequence {row["sequence"]}, '
                                         f'tick {len(grouped[key])}: {error}') from error
                    stop_reason = f'{key}: {error}'
                    break
                accepted[key] = target
            if stop_reason:
                break
            for key,target in accepted.items():
                grouped[key].append(target.tolist())
                previous[key] = target
        for key,path in grouped.items():
            if not path or not np.array_equal(anchor,path[0]):
                raise ValueError(f'{channel}:{press} does not start with a stationary waypoint')
            chosen = source[key][:len(path)]
            plan = dict(schema=1,channel=channel,candidate=key,press=int(press),source_clip_label=cases[key]['label'],
                        source_clip_split=cases[key]['split'],limits=asdict(limits),start_q_rad=anchor.tolist(),q_rad=path,
                        quest_sequences=[r['sequence'] for r in chosen],source_experiment=str(experiment),
                        source_log_sha256=sha256(experiment/cases[key]['log']),
                        source_ticks=len(source[key]),retained_ticks=len(path),trim_reason=stop_reason,
                        time_scale=args.time_scale)
            if 'clip_id' in reference:
                plan['source_clip_id'] = identity
            if getattr(args,'enforce_submit_speed',False):
                plan['enforce_submit_speed'] = True
            if args.closed_loop:
                events = load_arm(Path(manifest['session']),channel)
                by_sequence = {r['sequence']:r for r in events['quest_input']}
                before_press = by_sequence[int(press)]['received_ns']
                axes = max((r for r in events['axes_ready'] if r['host_monotonic_ns']<=before_press),
                           key=lambda r:r['host_monotonic_ns'],default=manifest['device_manifest'][channel])
                hand,button,stop = ARMS[channel]
                inputs = []
                source_timing = []
                for row in chosen:
                    frame = by_sequence[row['sequence']]
                    if not frame['buttons'].get(button) or frame['buttons'].get(stop):
                        raise ValueError('closed-loop input must have a continuous recorded follow press')
                    inputs.append([frame['quest_sample_s'],head_relative_grip(frame['transforms'],hand).tolist()])
                    if args.time_scale==1:
                        source_timing.append([row['t_ns'],frame['received_ns']])
                arm_config = manifest['device_manifest'][channel]
                posture = manifest.get('start_poses_rad',{}).get(channel,arm_config['envelope_origin_joints_rad'])
                plan['closed_loop'] = dict(samples=inputs,rotation=arm_config['rotation'],
                                           basis=axes['base_from_head'],translation_basis=axes['translation_from_head'],
                                           posture_origin_rad=posture,
                                           ik_iterations=VARIANTS[key]['ik_iterations'])
                if args.bounded_planner:
                    plan['bounded_planner'] = True
                if source_timing:
                    plan['closed_loop']['source_host_timing_ns'] = source_timing
            if args.dense_50hz:
                dense_waypoints(plan,model,corridor,int(args.time_scale))
            decode_plan(plan,channel)
            trials.append(plan)
            if args.paired_submit_offset_ms:
                trials.append(dict(plan,candidate='current-paced',
                                   forward_submit_offset_s=args.paired_submit_offset_ms/1000.))
    for channel in {p['channel'] for p in trials}:
        anchors = [np.asarray(p['start_q_rad']) for p in trials if p['channel']==channel]
        if any(not np.array_equal(anchors[0],anchor) for anchor in anchors[1:]):
            raise ValueError(f'{channel}: batch trials must share an identical start; choose a single clip per arm')
    save_batch(args.output,trials,asdict(limits),
               'alternate-per-arm' if args.paired_submit_offset_ms else 'listed')


def save_batch(output, trials, limits, trial_order, **source):
    output.mkdir(parents=True,exist_ok=False)
    references = []
    for index,plan in enumerate(trials,1):
        path = output/f'{index:03d}_{plan["channel"]}_{plan["candidate"]}.json'
        document(path,plan)
        references.append(dict(file=path.name,sha256=sha256(path),channel=plan['channel'],
                               candidate=plan['candidate'],retained_ticks=plan['retained_ticks'],
                               source_ticks=plan['source_ticks'],trim_reason=plan['trim_reason']))
        if 'operation' in plan:
            references[-1]['operation'] = plan['operation']
    document(output/'batch.json',dict(schema=1,limits=limits,plans=references,trial_order=trial_order,**source))
    print(output.resolve(),flush=True)


def paired_sources(directory, candidate, channel=None):
    batch,digest = load_batch(directory)
    entries = [entry for entry in batch['plans'] if entry['candidate']==candidate
               and (channel is None or entry['channel']==channel)]
    if not entries or len({entry['channel'] for entry in entries})!=len(entries):
        raise ValueError('select exactly one source candidate per research arm')
    plans = []
    for entry in entries:
        plan = json.loads((directory/entry['file']).read_text())
        if plan.get('operation','research')!='research' or not plan.get('closed_loop'):
            raise ValueError('the paired comparison requires a closed-loop research plan')
        plans.append(plan)
    return batch,digest,plans


def prepare_collision_pair(args):
    batch,digest,plans = paired_sources(args.batch,args.candidate)
    trials = []
    for plan in plans:
        trials.extend((dict(plan,candidate='current',reuse_waypoint_collision=False),
                       dict(plan,candidate='current-collision-reuse',reuse_waypoint_collision=True)))
    save_batch(args.output,trials,batch['limits'],'alternate-per-arm',
               source_batch_sha256=digest,source_candidate=args.candidate)


def prepare_adjacent_clearance_pair(args):
    batch,digest=load_batch(args.batch.resolve())
    trials=[]
    arms=set()
    for entry in batch['plans']:
        if args.channel and entry['channel']!=args.channel:
            continue
        plan=json.loads((args.batch/entry['file']).read_text())
        if plan.get('operation','research')!='research' or entry['channel'] in arms:
            raise ValueError('adjacent clearance comparison requires one ordinary plan per selected arm')
        arms.add(entry['channel'])
        trials.extend((dict(plan,candidate='full-geometry',certified_adjacent_clearance=False),
                       dict(plan,candidate='certified-geometry',certified_adjacent_clearance=True)))
    if not trials:
        raise ValueError('no matching adjacent clearance plans')
    save_batch(args.output,trials,batch['limits'],'alternate-per-arm',source_batch_sha256=digest)


def prepare_phase_pair(args):
    if args.compare_min_submit_ms is None:
        if args.baseline_ms==args.compare_ms or not 0<=args.compare_ms<CONTROL_PERIOD_S*1000:
            raise ValueError('choose distinct submission offsets within one control period')
        variant = dict(candidate='current-phase',forward_submit_offset_s=args.compare_ms/1000,forward_min_submit_s=0.)
    else:
        if not 0<args.compare_min_submit_ms<CONTROL_PERIOD_S*1000:
            raise ValueError('minimum submission interval must be positive and shorter than one control period')
        variant = dict(candidate='current-spacing',forward_submit_offset_s=0.,forward_min_submit_s=args.compare_min_submit_ms/1000)
    if not 0<=args.baseline_ms<CONTROL_PERIOD_S*1000:
        raise ValueError('baseline submission offset must be within one control period')
    batch,digest,plans = paired_sources(args.batch,args.candidate,args.channel)
    trials = []
    for plan in plans:
        common = dict(plan,reuse_waypoint_collision=args.collision_reuse or plan.get('reuse_waypoint_collision',False),
                      enforce_submit_speed=args.enforce_submit_speed or plan.get('enforce_submit_speed',False))
        trials.append(dict(common,candidate='current',forward_submit_offset_s=args.baseline_ms/1000,forward_min_submit_s=0.))
        trials.append(dict(common,**variant))
    save_batch(args.output,trials,batch['limits'],'alternate-per-arm',
               source_batch_sha256=digest,source_candidate=args.candidate)


def load_batch(directory):
    batch_path = directory/'batch.json'
    batch = json.loads(batch_path.read_text())
    if batch['schema']!=1 or not batch['plans']:
        raise ValueError('invalid research batch')
    if batch.get('trial_order','listed') not in ('listed','alternate-per-arm'):
        raise ValueError('unknown research trial order')
    for entry in batch['plans']:
        name=entry['file']
        if Path(name).name!=name or entry['channel'] not in CHANNELS:
            raise ValueError('invalid plan reference')
        path = directory/name
        if sha256(path)!=entry['sha256']:
            raise ValueError(f'plan integrity mismatch: {name}')
        plan = json.loads(path.read_text())
        decode_plan(plan,entry['channel'])
        if 'joint_excursion_stop_deg' in plan and len(batch['plans'])!=1:
            raise ValueError('a wrist scope requires a separate single-path batch')
        if plan.get('operation','research')!=entry.get('operation','research'):
            raise ValueError('plan operation disagrees with batch')
        if plan.get('operation')=='recovery':
            recovery_hold_path(plan)
        if plan['limits']!=batch['limits']:
            raise ValueError('plan limits disagree with batch')
    return batch,sha256(batch_path)


def prepare_qualified(args):
    """Copy complete, geometrically qualified paths into a separate supervised batch."""
    trials, sources = [], []
    for directory in args.qualification:
        directory = directory.resolve()
        proposed = getattr(args,'propose_workspace',False)
        parent = directory/('diagnostic_virtual_batch' if proposed else 'preview_batch')
        batch,digest = load_batch(parent)
        report_path = directory/'qualification.json'
        report_digest = sha256(report_path)
        if len(batch['plans'])!=1 or batch.get('qualification_sha256')!=report_digest:
            raise ValueError(f'{directory} lacks a matching single-path clearance qualification')
        record = json.loads(report_path.read_text())
        entry, = batch['plans']
        plan = json.loads((parent/entry['file']).read_text())
        wrist_stop = plan.get('joint_excursion_stop_deg')
        if wrist_stop!=record.get('joint_excursion_stop_deg'):
            raise ValueError('wrist stops disagree with the reviewed qualification')
        if wrist_stop is not None and (('diagnostic_tcp_radius_mm' in record)!=proposed or
                plan.get('tcp_radius_override_mm')!=record.get('diagnostic_tcp_radius_mm')):
            raise ValueError('combined wrist and TCP scope disagrees with the reviewed qualification')
        if proposed and not (record['configured_tcp_radius_mm']<record['diagnostic_tcp_radius_mm']
                             ==batch['diagnostic_tcp_radius_mm']==plan['limits']['tcp_mm']):
            raise ValueError('proposed radius disagrees with the reviewed diagnostic path')
        pose = plan.get('stationary_peer_q_rad')
        if (not plan.get('zero_motion_only') or not plan.get('enforce_submit_speed')
                or not plan.get('certified_adjacent_clearance') or pose is None or plan.get('closed_loop')
                or plan['source_clip_id']!=record['clip'] or plan['channel']!=record['channel']
                or plan['channel']==record['peer_channel'] or pose!=record['peer_q_rad']
                or batch.get('stationary_peer')!=record['peer_channel'] or plan['trim_reason'] is not None
                or len(plan['q_rad'])!=record['whole_tick_count']):
            raise ValueError(f'{directory} has no complete pace-checked route with a bound peer pose')
        mesh_stop = record.get('mesh_stop_mm')
        if (mesh_stop is None or mesh_stop!=plan.get('mesh_stop_mm')
                or not record['peer_clearance']['minimum_clearance_lower_mm']>0
                or any(not 0<=record['mesh_bound_mm'][axis]<=record['mesh_reserved_limit_mm'][axis]
                       <=mesh_stop[axis]<=record['mesh_site_limit_mm'][axis] for axis in SWEEP_DIRECTIONS)):
            raise ValueError(f'{directory} did not pass swept clearance checks')
        plan.pop('zero_motion_only')
        if proposed:
            plan['requires_workspace_confirmation'] = True
        plan['candidate'] = f'{record["clip"].lower()}-paced-full'
        if trials and any(plan[key]!=trials[0][key] for key in
                          ('limits','channel','start_q_rad','stationary_peer_q_rad')):
            raise ValueError('qualified routes in one batch must share an arm, exact HOLDs and limits')
        if trials and (wrist_stop is not None or 'joint_excursion_stop_deg' in trials[0]):
            raise ValueError('a wrist scope requires a separate single-path batch')
        if any(plan['candidate']==old['candidate'] for old in trials):
            raise ValueError('qualified routes must be distinct')
        trials.append(plan)
        sources.append(dict(qualification=str(directory),qualification_sha256=report_digest,batch_sha256=digest))
    save_batch(args.output,trials,trials[0]['limits'],'listed',sources=sources)


def ordered_entries(batch, turn):
    """Reverse the candidates on even turns without changing which arm goes when."""
    entries = batch['plans']
    if batch.get('trial_order')!='alternate-per-arm' or turn%2:
        return entries
    by_channel = {}
    for entry in entries:
        by_channel.setdefault(entry['channel'],[]).append(entry)
    return [by_channel[entry['channel']].pop() for entry in entries]


def current_hold(channel):
    path = Path((STATE/(channel+'.hold')).read_text().strip())
    if not (path/'manifest.json').is_file():
        raise RuntimeError(f'{channel} missing current owned HOLD manifest')
    return path


def summarize(folder):
    proposals = [r for r in read_rows(folder/'events.jsonl') if r['event']=='research_waypoint']
    test = [r for r in proposals if r['phase']=='test']
    counts = dict(test_waypoints=len(test),return_waypoints=sum(r['phase']=='return' for r in proposals))
    recovery_count = sum(r['phase']=='recovery' for r in proposals)
    if recovery_count:
        counts['recovery_waypoints'] = recovery_count
    if len(test)<2:
        return counts
    measured = np.asarray([r['measured_tcp'] for r in test])
    target = np.asarray([r['tcp'] for r in test])
    error = np.linalg.norm(measured[:,:3,3]-target[:,:3,3],axis=1)*1000
    sent = [r['sent_ns'] for r in test if r['sent_ns'] is not None]
    return dict(**counts,
                tcp_reference_tracking_rmse_mm=float(np.sqrt(np.mean(error**2))) if sent else None,
                maximum_test_submit_gap_ms=float(np.max(np.diff(sent))/1e6) if len(sent)>1 else None)


def simulate(args):
    """Run the checked controller on a virtual clock with a fixed encoder pose."""
    batch, digest = load_batch(args.batch.resolve())
    args.output.mkdir(parents=True,exist_ok=False)
    result = dict(batch_sha256=digest,batch=str(args.batch.resolve()),execute=False,simulated=True,
                  trial_order=batch.get('trial_order','listed'),requested_turns=args.repeats,
                  encoder='fixed at declared start, no CAN',rounds=[])
    scheduled = ((turn,index,entry) for turn in range(1,args.repeats+1)
                 for index,entry in enumerate(ordered_entries(batch,turn),1))
    for turn,index,entry in scheduled:
        folder = args.output/f'{turn:02d}_{index:02d}_{entry["channel"]}'
        folder.mkdir()
        plan = json.loads((args.batch/entry['file']).read_text())
        source = json.loads((Path(plan['source_experiment'])/'experiment.json').read_text())
        start = vector7(plan['start_q_rad'])
        model = configured_model(source['device_manifest'][entry['channel']])
        planner = None
        if plan.get('closed_loop') is not None:
            limits,*_ = decode_plan(plan,entry['channel'])
            planner = ResearchClutch(model,start,plan['closed_loop'],len(plan['q_rad']),
                                     step_speed_limits=planning_speed_limits(plan,limits))
        tick = 0.

        def wait(duration):
            nonlocal tick
            tick += duration

        with (folder/'events.jsonl').open('x') as log:
            def audit(event, **fields):
                log.write(json.dumps(dict(event=event,host_monotonic_ns=round(tick*1e9),**fields),allow_nan=False)+'\n')

            error = None
            try:
                if plan.get('certified_adjacent_clearance'):
                    certificates=model.certify_adjacent_clearance()
                    if not certificates:
                        raise MotionRejected('no adjacent collision pair passed the clearance certificate')
                    audit('adjacent_clearance_certified',certificates=certificates)
                run_round(plan,entry['channel'],model,execute=False,read=lambda:(start.copy(),round(tick*1e9)),
                          commit=None,begin=lambda:None,audit=audit,stop=lambda:False,period=CONTROL_PERIOD_S,
                          plan_target=planner,clock=lambda:tick,wait=wait)
            except (MotionRejected,ResearchRejected) as exc:
                error = str(exc)
                audit('simulation_rejected',error=error)
        result['rounds'].append(dict(turn=turn,order_index=index,channel=entry['channel'],candidate=entry['candidate'],
                                     folder=folder.name,error=error,**summarize(folder)))
    result['completed'] = all(r['error'] is None for r in result['rounds'])
    document(args.output/'result.json',result)
    print(args.output.resolve(),flush=True)
    return 0 if result['completed'] else 2


def run(args):
    from nero_drive_check import observed_drives,snapshot,startup_problem

    batch, digest = load_batch(args.batch.resolve())
    recovery = [entry for entry in batch['plans'] if entry.get('operation')=='recovery']
    sources = ('quest_research_batch.py','nero_research_round.py','nero_safe_teleop.py','nero_feedback.py',
               'nero_drive_check.py','quest_interlock.py')
    implementation = {name:sha256(ROOT/'scripts'/name) for name in sources}
    workspace = None
    if args.execute:
        if any(entry.get('operation')=='recovery-preview' for entry in batch['plans']):
            raise ValueError('recovery preview is read-only')
        plans = [json.loads((args.batch/entry['file']).read_text()) for entry in batch['plans']]
        if any(plan.get('zero_motion_only') for plan in plans):
            raise ValueError('research preview plan is read-only')
        if batch.get('sources') and any('mesh_stop_mm' not in plan for plan in plans):
            raise ValueError('full-route research requires a qualified encoder mesh stop threshold')
        if recovery and (not args.recover or len(batch['plans'])!=1 or args.repeats!=1):
            raise ValueError('supervised recovery must be requested as one separate pass')
        if args.recover and not recovery:
            raise ValueError('--recover requires a recovery batch')
        if not (args.site_clear and args.supervised and args.preview_result):
            raise ValueError('execution requires the matching preview result and the confirmed supervised site')
        previous = json.loads(args.preview_result.read_text())
        if not previous['completed'] or previous['execute'] or previous.get('simulated') or previous['batch_sha256']!=digest:
            raise ValueError('matching successful zero-motion preview required')
        if previous.get('implementation_sha256')!=implementation:
            raise ValueError('worker or supervisor changed since preview')
        if recovery and not (len(previous['rounds'])==1 and previous['rounds'][0].get('recovery_goal_previewed')):
            raise ValueError('recovery requires the matching verified one-way preview')
        scoped = [(entry,plan) for entry,plan in zip(batch['plans'],plans) if plan.get('requires_workspace_confirmation')]
        if scoped or args.workspace_confirmation:
            if not (scoped and args.workspace_confirmation):
                raise ValueError('proposed workspace needs its matching operator confirmation')
            workspace = json.loads(args.workspace_confirmation.read_text())
            if (not isinstance(workspace,dict) or not isinstance(workspace.get('plans'),dict)
                    or workspace.get('output')!=str(args.output.resolve()) or workspace.get('batch_sha256')!=digest
                    or workspace.get('repeats')!=args.repeats
                    or set(workspace['plans'])!={entry['sha256'] for entry,_ in scoped}):
                raise ValueError('workspace confirmation belongs to a different supervised batch')
            for entry,plan in scoped:
                confirmed_workspace(plan,args.batch/entry['file'],workspace)
    elif args.site_clear or args.supervised or args.preview_result or args.recover or args.workspace_confirmation:
        raise ValueError('site and previous preview flags are used only for execution')
    args.output.mkdir(parents=True,exist_ok=False)
    workspace_path = args.output.resolve()/'workspace_confirmation.json'
    if workspace is not None:
        document(workspace_path,workspace)
    result = dict(batch_sha256=digest,implementation_sha256=implementation,execute=args.execute,
                  completed=False,rounds=[],batch=str(args.batch.resolve()),
                  trial_order=batch.get('trial_order','listed'),requested_turns=args.repeats)
    stopping = False

    def request_stop(*unused):
        nonlocal stopping
        stopping = True

    for sig in (signal.SIGINT,signal.SIGTERM):
        signal.signal(sig,request_stop)
    stop_file = args.output/'stop'

    def stopped():
        return stopping or stop_file.exists() or (STATE/'stop_live').exists()

    try:
        with ExitStack() as scope:
            lock = scope.enter_context((STATE/'single_arm_executor.motion.lock').open('a'))
            fcntl.flock(lock,fcntl.LOCK_EX|fcntl.LOCK_NB)
            sock = scope.enter_context(socket.socket(socket.AF_UNIX,socket.SOCK_DGRAM))
            CONTROL.unlink(missing_ok=True)
            sock.bind(str(CONTROL))
            scope.callback(CONTROL.unlink,missing_ok=True)
            sock.setblocking(False)
            active = STATE/'quest_active.json'
            document(active,dict(action='research',preview=not args.execute,
                                 selected=list(CHANNELS),phase='running',started_ns=time.monotonic_ns()))
            scope.callback(active.unlink,missing_ok=True)
            monitors = {channel:scope.enter_context(observed_drives(channel)) for channel in CHANNELS}
            time.sleep(.4)
            holds = {}
            if args.execute and recovery:
                entry = recovery[0]
                plan = json.loads((args.batch/entry['file']).read_text())
                holds[entry['channel']] = recovery_hold_path(plan)
            elif args.execute:
                holds = {channel:current_hold(channel) for channel in {p['channel'] for p in batch['plans']}}

            def monitor(channel, fixed=None):
                arm,_,drives,grip = monitors[channel]
                problem = startup_problem(snapshot(arm,drives,grip))
                if problem:
                    raise RuntimeError(problem.reason)
                q = monitored_joint_vector(arm)
                if fixed is not None and np.max(np.abs(q-fixed))>START_TOL_RAD:
                    raise RuntimeError('stationary peer arm moved away from its recorded HOLD')
                return q

            def latch_monitor_fault(ch, error, stage):
                detail = dict(stage=stage)
                ages = getattr(error,'feedback_ages_s',None)
                if ages is not None:
                    detail['feedback_ages_s'] = ages
                quality = getattr(error,'feedback_sample_quality',None)
                if quality is not None:
                    detail['feedback_sample_quality'] = quality
                latch_interlock(args.output,ch,str(error),details=detail)

            for turn in range(1,args.repeats+1):
                for index,entry in enumerate(ordered_entries(batch,turn),1):
                    if stopped():
                        raise RuntimeError('operator stopped research batch')
                    channel = entry['channel']
                    plan_path = args.batch.resolve()/entry['file']
                    plan = json.loads(plan_path.read_text())
                    certified_peer = plan.get('stationary_peer_q_rad')
                    peer = {}
                    for ch in CHANNELS:
                        try:
                            expected = np.asarray(certified_peer) if ch!=channel and certified_peer is not None else None
                            q = monitor(ch,expected)
                        except (OSError,RuntimeError) as error:
                            latch_monitor_fault(ch,error,'before_worker')
                            raise
                        if ch!=channel:
                            peer[ch] = q if expected is None else expected
                    folder = args.output/f'{turn:02d}_{index:02d}_{channel}'
                    command = [sys.executable,'-u',str(ROOT/'scripts/nero_safe_teleop.py'),'--profile','device',
                               '--channel',channel,'--research-plan',str(plan_path),
                               '--log-directory',str(folder)]
                    if args.execute:
                        command += ['--execute','--site-clear','--resume-hold',str(holds[channel])]
                        if plan.get('requires_workspace_confirmation'):
                            command += ['--research-workspace-confirmation',str(workspace_path)]
                        if recovery:
                            command.append('--research-recovery')
                    env = dict(os.environ,NERO_SESSION_LOCK_FD=str(lock.fileno()),NERO_SESSION_PARENT=str(os.getpid()),
                               NERO_KEEP_OBSERVING='0',NERO_RECORD_WAIT_FOR_XR='0')
                    print(f'ROUND {turn}/{args.repeats} {channel} {entry["candidate"]} {folder}',flush=True)
                    with (args.output/(folder.name+'.log')).open('x') as log:
                        with subprocess.Popen(command,env=env,pass_fds=(lock.fileno(),),stdout=log,
                                              stderr=subprocess.STDOUT,start_new_session=True) as worker:
                            try:
                                while worker.poll() is None and not stopped():
                                    try:
                                        action,addr=read_action(sock)
                                    except BlockingIOError:
                                        pass
                                    else:
                                        if action==b'stop':
                                            request_stop()
                                        if addr:
                                            reply=b'stopping research batch' if action==b'stop' else b'error: unsupported in research'
                                            sock.sendto(reply,addr)
                                    for ch in CHANNELS:
                                        try:
                                            monitor(ch,peer.get(ch))
                                        except (OSError,RuntimeError) as error:
                                            latch_monitor_fault(ch,error,'during_worker')
                                            request_stop()
                                            break
                                    time.sleep(.012)
                            finally:
                                if worker.poll() is None:
                                    stop_file.touch()
                                    worker.terminate()
                                try:
                                    worker.wait(timeout=10)
                                except subprocess.TimeoutExpired:
                                    latch_interlock(args.output,channel,'research worker failed to exit after stop')
                                    worker.kill()
                                    worker.wait()
                    outcome = dict(turn=turn,order_index=index,channel=channel,candidate=entry['candidate'],folder=folder.name,
                                   returncode=worker.returncode)
                    if (folder/'manifest.json').exists():
                        details = json.loads((folder/'manifest.json').read_text())
                        outcome.update(actions_applied=details['actions_applied_to_robot'],
                                       return_verified=details.get('research_return_verified',False))
                        if entry.get('operation') in RECOVERY_OPERATIONS:
                            outcome['recovery_goal_previewed'] = details.get('recovery_goal_previewed',False)
                            outcome['recovery_verified'] = details.get('recovery_verified',False)
                        outcome.update(summarize(folder))
                    result['rounds'].append(outcome)
                    if stopped() or worker.returncode or not (folder/'manifest.json').exists():
                        if worker.returncode and not stopping:
                            reason = details.get('error') if (folder/'manifest.json').exists() else None
                            latch_interlock(args.output,channel,reason or f'research worker exited {worker.returncode}')
                        raise RuntimeError(f'{channel} research round failed or was stopped, see {folder}.log')
                    if args.execute:
                        verified = outcome['recovery_verified'] if recovery else outcome['return_verified']
                        if not verified:
                            raise RuntimeError(f'{channel} failed to verify return, stop batch')
                        holds[channel] = folder.resolve()
                        stamp = STATE/(channel+'.hold')
                        pending = stamp.with_suffix('.tmp')
                        pending.write_text(str(holds[channel])+'\n')
                        pending.replace(stamp)
                    elif outcome['actions_applied'] or details.get('preview_frames_sent') or outcome['return_verified']:
                        raise RuntimeError('unexpected motion indication in read-only preview')
                    document(args.output/'result.json',result)
            result['completed'] = True
    except (OSError,ValueError,RuntimeError) as error:
        result['error'] = str(error)
        return 2
    finally:
        document(args.output/'result.json',result)
        print(args.output.resolve(),flush=True)
        if 'error' in result:
            print(result['error'],file=sys.stderr,flush=True)
    return 0


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    sub=parser.add_subparsers(dest='action',required=True)
    plan=sub.add_parser('prepare',help='build bounded trial paths from an offline experiment')
    plan.add_argument('experiment',type=Path)
    plan.add_argument('--output',required=True,type=Path)
    plan.add_argument('--clip',required=True,action='append',metavar='CLIP_ID_OR_CAN:PRESS_SEQUENCE')
    plan.add_argument('--candidate',required=True,action='append')
    for key in ('tcp-mm','rotation-deg','joint-deg','tcp-speed-mm-s','joint-speed-deg-s'):
        plan.add_argument('--'+key,type=float,required=True)
    plan.add_argument('--controller-speed-percent',type=int,required=True)
    plan.add_argument('--time-scale',type=float,default=1.,help='multiply recorded controller intervals uniformly')
    plan.add_argument('--closed-loop',action='store_true',help='replan from the captured Quest samples and fresh measured joints')
    plan.add_argument('--bounded-planner',action='store_true',
                      help='plan within the approved joint and TCP step speeds with pacing margin')
    plan.add_argument('--enforce-submit-speed',action='store_true',
                      help='enforce the approved speed between actual submissions in both directions')
    plan.add_argument('--require-complete',action='store_true',
                      help='reject a plan if any candidate cannot replay the whole selected window')
    plan.add_argument('--dense-50hz',action='store_true',help='retain the retimed motion speed and sample the path at 50 Hz')
    plan.add_argument('--paired-submit-offset-ms',type=float,default=0.,
                      help='pair current with the same route paced before forward submission')
    qualified = sub.add_parser('prepare-qualified',help='copy whole clearance-qualified paths to a fresh supervised batch')
    qualified.add_argument('qualification',type=Path,nargs='+')
    qualified.add_argument('--propose-workspace',action='store_true',
                           help='prepare an expanded diagnostic path for preview and separate site confirmation')
    qualified.add_argument('--output',required=True,type=Path)
    collision = sub.add_parser('pair-collision-reuse',help='pair an existing closed-loop plan with exact within-waypoint reuse')
    collision.add_argument('batch',type=Path)
    collision.add_argument('--candidate',required=True)
    collision.add_argument('--output',required=True,type=Path)
    clearance = sub.add_parser('pair-adjacent-clearance',help='compare full mesh checks against certified adjacent clearance')
    clearance.add_argument('batch',type=Path)
    clearance.add_argument('--channel',choices=CHANNELS)
    clearance.add_argument('--output',required=True,type=Path)
    phase = sub.add_parser('pair-submit-phase',help='compare two submission phases on an identical closed-loop plan')
    phase.add_argument('batch',type=Path)
    phase.add_argument('--candidate',required=True)
    phase.add_argument('--channel',choices=CHANNELS)
    phase.add_argument('--baseline-ms',required=True,type=float)
    comparison_timing = phase.add_mutually_exclusive_group(required=True)
    comparison_timing.add_argument('--compare-ms',type=float)
    comparison_timing.add_argument('--compare-min-submit-ms',type=float)
    phase.add_argument('--collision-reuse',action='store_true',help='use identical waypoint collision reuse in both plans')
    phase.add_argument('--enforce-submit-speed',action='store_true',
                       help='enforce the approved speed between actual submissions in both directions and trials')
    phase.add_argument('--output',required=True,type=Path)
    mock = sub.add_parser('simulate',help='test the closed-loop solver at a fixed encoder pose without CAN')
    mock.add_argument('batch',type=Path)
    mock.add_argument('--output',required=True,type=Path)
    mock.add_argument('--repeats',type=int,default=1)
    work=sub.add_parser('run',help='clocked read-only preview unless explicitly executed')
    work.add_argument('batch',type=Path)
    work.add_argument('--output',required=True,type=Path)
    work.add_argument('--repeats',type=int,default=1)
    work.add_argument('--execute',action='store_true')
    work.add_argument('--recover',action='store_true',help='use the approved single-pass recovery batch')
    work.add_argument('--site-clear',action='store_true')
    work.add_argument('--supervised',action='store_true')
    work.add_argument('--preview-result',type=Path)
    work.add_argument('--workspace-confirmation',type=Path,help='operator-confirmed workspace for this exact batch output')
    args=parser.parse_args()
    if args.action in ('run','simulate') and args.repeats<1:
        parser.error('--repeats must be positive')
    if args.action=='prepare' and not 1<=args.time_scale<=20:
        parser.error('--time-scale must be in 1..20')
    if args.action=='prepare' and args.dense_50hz and args.time_scale%1:
        parser.error('--dense-50hz requires an integer --time-scale')
    if args.action=='prepare' and args.bounded_planner and not args.closed_loop:
        parser.error('--bounded-planner requires --closed-loop')
    if args.action=='prepare' and not 0<=args.paired_submit_offset_ms<CONTROL_PERIOD_S*1000:
        parser.error('--paired-submit-offset-ms must be shorter than one control period')
    try:
        return {'prepare':prepare,'pair-collision-reuse':prepare_collision_pair,'pair-submit-phase':prepare_phase_pair,
                'pair-adjacent-clearance':prepare_adjacent_clearance_pair,
                'prepare-qualified':prepare_qualified,
                'simulate':simulate,'run':run}[args.action](args)
    except (OSError,ValueError,RuntimeError) as error:
        parser.exit(2,f'{error}\n')


if __name__=='__main__':
    raise SystemExit(main())
