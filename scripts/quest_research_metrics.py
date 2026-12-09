#!/usr/bin/env python3
"""Measure completed research rounds on the encoder and MOVE_J time axis."""

import argparse
from collections import defaultdict
import hashlib
import json
from pathlib import Path
from statistics import median

import numpy as np
from scipy.signal import butter, savgol_filter, sosfiltfilt
from scipy.spatial.transform import Rotation, Slerp

from quest_timing_report import intervals_ms, percentiles, read_rows


DT = .02
MAX_GAP = .12
PHASE_SPEED_MM_S = 20.
PHASE_MIN_SAMPLES = 3
PHASE_MAX_LAG_S = .30
MIXED_LINEAR_MM_S = 35.
MIXED_ANGULAR_DEG_S = 20.
BASELINE_CANDIDATES = ('current','full-geometry','fixed-baseline')
PHASE_JERK_WINDOW_S = .30


def preview_budget(batch_run, reference_run=None):
    """Measure the time left before a waypoint deadline in a zero-motion preview."""
    preview = json.loads((batch_run/'result.json').read_text())
    if preview['execute'] or preview.get('simulated') or not preview['completed']:
        raise ValueError('deadline analysis requires a completed CAN zero-motion preview')
    reference_tails = defaultdict(list)
    if reference_run is not None:
        reference = json.loads((reference_run/'result.json').read_text())
        if not reference['execute']:
            raise ValueError('submission tail reference requires an actual hardware run')
        for trial in reference['rounds']:
            if not (trial.get('return_verified') or trial.get('recovery_verified')):
                continue
            for row in read_rows(reference_run/trial['folder']/'events.jsonl'):
                if row['event']!='research_waypoint' or row['phase'] not in ('test','recovery'):
                    continue
                stages, sent = row.get('stages',{}),row.get('sent_ns')
                if 'geometry_ready_ns' not in stages or sent is None:
                    continue
                ready = max(stages['geometry_ready_ns'],stages.get('pacing_ready_ns',0),
                            stages.get('speed_bound_ready_ns',0))
                reference_tails[trial['channel']].append((sent-ready)/1e6)
    rounds = []
    for trial in preview['rounds']:
        folder = batch_run/trial['folder']
        manifest = json.loads((folder/'manifest.json').read_text())
        offset = round(manifest.get('research_forward_submit_offset_s',0.)*1e9)
        samples, plans = [], {}
        previous_tick = None
        for row in read_rows(folder/'events.jsonl'):
            if row['event']=='research_plan_completed':
                plans[row['index']] = row['planning_s']*1000.
            if row['event']!='research_waypoint' or row['phase']!='test':
                continue
            if row.get('sent_ns') is not None:
                raise ValueError('preview unexpectedly records a submission')
            tick,stages = row['tick_ns'],row['stages']
            geometry,deadline = stages['geometry_ready_ns'],stages['deadline_ns']
            paced = stages.get('pacing_ready_ns')
            timing_ready = stages.get('submit_timing_ready_ns',tick+offset)
            speed_ready = stages.get('speed_bound_ready_ns',0)
            ready = max(geometry,speed_ready,paced or 0)
            initial_feedback = stages.get('initial_feedback_ns')
            plan_end = stages.get('plan_complete_ns')
            samples.append(dict(index=row['index'],quest_sequence=row['sequence'],
                                tick_lateness_ms=(tick-stages['scheduled_tick_ns'])/1e6,
                                tick_interval_ms=(tick-previous_tick)/1e6 if previous_tick is not None else None,
                                geometry_ready_ms=(geometry-tick)/1e6,ready_ms=(ready-tick)/1e6,
                                margin_ms=(deadline-ready)/1e6,
                                initial_feedback_ms=(initial_feedback-tick)/1e6 if initial_feedback is not None else None,
                                planning_ms=plans.get(row['index']),
                                plan_complete_ms=(plan_end-tick)/1e6 if plan_end is not None else None,
                                post_plan_geometry_ms=(geometry-plan_end)/1e6 if plan_end is not None else None,
                                floor_wait_ms=max(0,timing_ready-geometry)/1e6 if paced is not None else None,
                                pacing_overrun_ms=(paced-max(geometry,timing_ready,speed_ready))/1e6 if paced is not None else None))
            previous_tick = tick
        if not samples:
            continue
        position = min(range(len(samples)),key=lambda i:samples[i]['margin_ms'])
        sample = samples[position]
        tails = reference_tails[trial['channel']]
        rounds.append(dict(channel=trial['channel'],candidate=trial['candidate'],folder=trial['folder'],
                           forward_points=len(samples),deadline_margin_ms=percentiles(x['margin_ms'] for x in samples),
                           ready_ms=percentiles(x['ready_ms'] for x in samples),
                           geometry_ready_ms=percentiles(x['geometry_ready_ms'] for x in samples),
                           tick_lateness_ms=percentiles(x['tick_lateness_ms'] for x in samples),
                           pacing_overrun_ms=percentiles(x['pacing_overrun_ms'] for x in samples if x['pacing_overrun_ms'] is not None),
                           worst_point=sample,preceding_point=samples[position-1] if position else None,
                           reference_tail_samples=len(tails),reference_tail_ms=percentiles(tails),
                           reference_tail_exceeds_worst_margin=sum(t>sample['margin_ms'] for t in tails)))
    return dict(preview=str(batch_run.resolve()),reference=str(reference_run.resolve()) if reference_run else None,
                method='Subtract the latest logged geometry, pacing or speed-bound release time from the '
                       'recorded deadline. Points without a pacing timestamp exclude any unlogged late wake-up. '
                       'Compare the narrowest margin with observed ready-to-SDK-return durations from a separate '
                       'run on the same CAN channel. The reference run follows a different path and workload.',
                rounds=rounds)


def submission_timing(events):
    """Join forward MOVE_J timing stages, including a partially audited final group."""
    intervals = defaultdict(list)
    pending_frames, planned = [], None
    unfinished = None
    ticks, deadline_misses = [], 0

    def interval(name,start,end):
        if start is not None and end is not None and end>=start:
            intervals[name].append((end-start)/1e6)

    for row in events:
        event = row['event']
        if event=='research_plan_completed':
            planned = row
        elif event=='sent_frame' and row['operation']=='target':
            pending_frames.append(row)
        elif event=='research_waypoint_rejected':
            unfinished = dict(index=row['index'],sequence=row['sequence'],target_frames=len(pending_frames),
                              rejected_ns=row.get('host_monotonic_ns'),stages=row['stages'],error=row['error'])
            if pending_frames:
                unfinished.update(first_target_frame_ns=pending_frames[0]['host_monotonic_ns'],
                                  last_target_frame_ns=pending_frames[-1]['host_monotonic_ns'])
        elif event=='fault' and pending_frames and unfinished is None:
            unfinished = dict(index=planned['index'] if planned else None,
                              sequence=planned['sequence'] if planned else None,
                              target_frames=len(pending_frames),first_target_frame_ns=pending_frames[0]['host_monotonic_ns'],
                              last_target_frame_ns=pending_frames[-1]['host_monotonic_ns'],fault_ns=row['host_monotonic_ns'],
                              error=row.get('error',row.get('reason')))
        elif event=='research_waypoint':
            if row['phase']=='test' and row.get('sent_ns') is not None:
                tick, sent = row['tick_ns'],row['sent_ns']
                ticks.append(tick)
                deadline_misses += bool(row.get('deadline_missed'))
                interval('tick_to_submit',tick,sent)
                if planned and planned['index']==row['index']:
                    plan_end = planned['host_monotonic_ns']
                    interval('tick_to_plan_complete',tick,plan_end)
                    if pending_frames:
                        interval('plan_complete_to_first_can_frame',plan_end,pending_frames[0]['host_monotonic_ns'])
                if pending_frames:
                    first_frame_ns = pending_frames[0]['host_monotonic_ns']
                    last_frame_ns = pending_frames[-1]['host_monotonic_ns']
                    interval('can_frame_group',first_frame_ns,last_frame_ns)
                    interval('last_can_frame_to_submit',last_frame_ns,sent)
                    for frame in pending_frames:
                        interval('frame_send',frame.get('send_start_ns'),frame.get('send_return_ns'))
                        interval('frame_send_return_to_audit',frame.get('send_return_ns'),frame['host_monotonic_ns'])
                    for before,after in zip(pending_frames,pending_frames[1:]):
                        interval('between_frame_sends',before.get('send_return_ns'),after.get('send_start_ns'))
                if stages:=row.get('stages'):
                    interval('scheduled_to_actual_tick',stages.get('scheduled_tick_ns'),tick)
                    interval('tick_to_geometry_ready',tick,stages.get('geometry_ready_ns'))
                    interval('pacing_wait',stages.get('geometry_ready_ns'),stages.get('pacing_ready_ns'))
                    interval('latest_geometry',stages.get('latest_feedback_ns'),stages.get('latest_geometry_ready_ns'))
                    interval('sdk',stages.get('sdk_start_ns'),stages.get('sdk_end_ns'))
                    if stages.get('deadline_ns') is not None:
                        intervals['deadline_margin'].append((stages['deadline_ns']-sent)/1e6)
            pending_frames,planned = [],None

    return dict(forward_measured_waypoints=len(ticks),recorded_deadline_misses=deadline_misses,
                control_tick_interval_ms=percentiles(intervals_ms(ticks)),
                stages_ms={key:percentiles(values) for key,values in intervals.items()},
                unfinished_target_group=unfinished)


def command_audit(batch_run, meta):
    """Check which interventions actually changed the trajectory delivered to the arm."""
    rounds, baselines = [], {}
    for position,trial in enumerate(meta['rounds'],1):
        waypoints, frames, planning = [], [], []
        folder = batch_run/trial['folder']
        manifest_path = folder/'manifest.json'
        manifest = json.loads(manifest_path.read_text()) if manifest_path.is_file() else {}
        events = folder/'events.jsonl'
        rows = list(read_rows(events)) if events.is_file() else []
        for row in rows:
            if row['event']=='research_waypoint' and row['phase']=='test':
                waypoints.append(row)
            elif row['event']=='sent_frame' and row['operation']=='target':
                frames.append((row['id'],row['data']))
            elif row['event']=='research_plan_completed':
                planning.append(row['planning_s']*1000.)
        seq = [(r['index'],r['sequence']) for r in waypoints]
        joints = np.asarray([r['q_target'] for r in waypoints])
        digest = hashlib.sha256(json.dumps(frames,separators=(',',':')).encode()).hexdigest() if frames else None
        item = dict(channel=trial['channel'],candidate=trial['candidate'],turn=trial['turn'],folder=trial['folder'],
                    position=position,test_points=len(waypoints),target_can_frames=len(frames),target_payload_sha256=digest,
                    planning_ms=percentiles(planning),submission_timing=submission_timing(rows),
                    forward_submit_offset_ms=manifest.get('research_forward_submit_offset_s',0.)*1000.,
                    forward_min_submit_ms=manifest.get('research_forward_min_submit_s',0.)*1000.,
                    reuse_waypoint_collision=manifest.get('research_reuse_waypoint_collision',False),
                    adjacent_clearance_certified=bool(manifest.get('adjacent_clearance_certificates')))
        raw = (item,seq,joints)
        rounds.append(raw)
        if item['candidate'] in BASELINE_CANDIDATES:
            baselines[item['channel'],item['turn']] = raw
    pairs = []
    for item,seq,joints in rounds:
        if item['candidate'] in BASELINE_CANDIDATES or (item['channel'],item['turn']) not in baselines:
            continue
        base,base_seq,base_joints = baselines[item['channel'],item['turn']]
        aligned = bool(seq) and seq==base_seq
        delta = np.max(np.abs(np.rad2deg(joints-base_joints)),axis=1) if aligned else None
        both_logged = bool(base['target_payload_sha256'] and item['target_payload_sha256'])
        equal_payload = (base['target_payload_sha256']==item['target_payload_sha256'] if both_logged else None)
        base_geometry = base['submission_timing']['stages_ms'].get('tick_to_geometry_ready')
        geometry = item['submission_timing']['stages_ms'].get('tick_to_geometry_ready')
        pairs.append(dict(channel=item['channel'],candidate=item['candidate'],turn=item['turn'],
                          baseline=base['folder'],trial=item['folder'],test_sequences_match=aligned,
                          baseline_first=base['position']<item['position'],
                          identical_planned_joints=bool(np.all(delta==0)) if aligned else None,
                          largest_joint_delta_deg=percentiles(delta) if aligned else None,
                          identical_target_payloads=equal_payload,
                          collision_reuse_enabled=item['reuse_waypoint_collision'] and not base['reuse_waypoint_collision'],
                          adjacent_clearance_certified=item['adjacent_clearance_certified'],
                          submit_offset_delta_ms=item['forward_submit_offset_ms']-base['forward_submit_offset_ms'],
                          submit_spacing_delta_ms=item['forward_min_submit_ms']-base['forward_min_submit_ms'],
                          geometry_ready_p95_delta_ms=geometry['p95']-base_geometry['p95'] if geometry and base_geometry else None,
                          planning_p95_delta_ms=(item['planning_ms']['p95']-base['planning_ms']['p95']
                                                if item['planning_ms'] and base['planning_ms'] else None)))
    return dict(execute=meta['execute'],completed=meta['completed'],rounds=[item for item,_,_ in rounds],pairs=pairs,
                method='Compare forward target joints by index and source sequence within each repeat. Hash ordered '
                       'CAN target IDs and data from forward and return. Timing is measured separately and excluded '
                       'from the hash. Zero-motion previews record proposed joints and transmit no target payloads.')


def accumulate_delay(terms, requested, observed):
    width = len(requested)-len(terms)+1
    if width<20:
        return
    left = requested[:width]-requested[:width].mean(axis=0)
    for lag in range(len(terms)):
        right = observed[lag:lag+width]-observed[lag:lag+width].mean(axis=0)
        terms[lag] += [(left*right).sum(),(left*left).sum(),(right*right).sum()]


def peak_delay(terms):
    denom = (terms[:,1]*terms[:,2])**.5
    corr = np.divide(terms[:,0],denom,out=np.zeros(len(denom)),where=denom>1e-9)
    peak = int(np.argmax(corr))
    delay = peak*DT*1000 if corr[peak]>.35 and peak<len(terms)-1 else None
    return delay,float(corr[peak])


def motion_lag(reference, measured):
    """Estimate feedback lag from a supplied reference clock and target poses."""
    linear_terms, angular_terms = np.zeros((16,3)),np.zeros((16,3))
    for _,(ref_pos,_,ref_rot),(actual_pos,_,actual_rot) in align(reference,measured):
        accumulate_delay(linear_terms,np.diff(ref_pos,axis=0),np.diff(actual_pos,axis=0))
        angular = (ref_rot[1:]*ref_rot[:-1].inv()).as_rotvec()/DT
        if np.linalg.norm(angular)/np.sqrt(len(angular))>=np.deg2rad(1.):
            actual_angular = (actual_rot[1:]*actual_rot[:-1].inv()).as_rotvec()/DT
            accumulate_delay(angular_terms,angular,actual_angular)
    linear_delay,linear_corr = peak_delay(linear_terms)
    angular_delay,angular_corr = peak_delay(angular_terms)
    return dict(control_to_feedback_delay_ms=linear_delay,control_delay_correlation=linear_corr,
                angular_control_to_feedback_delay_ms=angular_delay,angular_control_delay_correlation=angular_corr)


def align(commands, measured, *additional):
    states = (commands,measured,*additional)
    if any(len(trace)<2 for trace in states):
        return
    stamps = [np.array(sorted(trace)) for trace in states]
    origin = min(values[0] for values in stamps)
    offsets = [(values-origin)*1e-9 for values in stamps]
    start, end = max(times[0] for times in offsets), min(times[-1] for times in offsets)
    grid = np.arange(start,end,DT)
    # Floating-point arange can place its last sample beyond the interpolation interval.
    grid = grid[grid < end]
    valid = np.ones(len(grid),dtype=bool)
    for times in offsets:
        i = np.clip(np.searchsorted(times,grid),1,len(times)-1)
        valid &= times[i]-times[i-1]<=MAX_GAP
    spans = np.flatnonzero(valid)
    for run in np.split(spans,np.flatnonzero(np.diff(spans)>1)+1):
        if len(run)<9:
            continue
        t = grid[run]
        arrays = []
        for times,values,trace in zip(offsets,stamps,states,strict=True):
            q = np.array([trace[s][0] for s in values])
            pose = np.array([trace[s][1] for s in values])
            xyz = pose[:,:3,3]*1000
            position = np.column_stack([np.interp(t,times,v) for v in xyz.T])
            joints = np.column_stack([np.interp(t,times,v) for v in q.T])
            rot = Slerp(times,Rotation.from_matrix(pose[:,:3,:3]))(t)
            arrays.append((position,joints,rot))
        yield t,*arrays


def window_excursion(poses):
    poses = np.asarray(poses)
    rotation = Rotation.from_matrix(poses[:,:3,:3])
    excursion = np.linalg.norm(poses[:,:3,3]-poses[0,:3,3],axis=1)*1000.
    return dict(position_max_mm=float(max(excursion)),
                rotation_max_deg=float(np.max(np.rad2deg((rotation[0].inv()*rotation).magnitude()))))


def source_clip_matches(plan, clip):
    return ((clip['arm'],clip['press'])==(plan['channel'],plan.get('press'))
            and clip.get('clip_id')==plan.get('source_clip_id'))


def measure_recorded_stops(folder, submissions, measured):
    """Measure feedback inside the original marked hold, when the replay reaches it."""
    from auto_research_teleop import stop_metrics

    manifest = json.loads((folder/'manifest.json').read_text())
    plan_path = manifest.get('research_plan')
    if not plan_path or not Path(plan_path).is_file():
        return []
    plan = json.loads(Path(plan_path).read_text())
    source = Path(plan.get('source_experiment',''))/'experiment.json'
    if not source.is_file():
        return []
    clip = next((c for c in json.loads(source.read_text())['clips'] if source_clip_matches(plan,c)),None)
    if clip is None:
        return []
    windows = []
    for stop in clip.get('stops',[]):
        begin = next((r['sent_ns'] for r in submissions if r['sequence']>=stop['start']),None)
        end = next((r['sent_ns'] for r in submissions if r['sequence']>=stop['end']),None)
        if end is None and not plan.get('trim_reason') and stop['end']==clip.get('replay_until',clip['release']):
            end = submissions[-1]['sent_ns']+1
        result,input_excursion,command_excursion = None,None,None
        if begin is not None and end is not None and begin<end:
            points = [row for row in submissions if begin<=row['sent_ns']<end]
            target = np.asarray(points[-1]['tcp'])
            command_excursion = window_excursion([row['tcp'] for row in points])
            if plan.get('closed_loop') and all('index' in row for row in points):
                samples = plan['closed_loop']['samples']
                # The head-relative hand input is mapped with unit translation
                # gain and an orthonormal basis, preserving these distances.
                input_excursion = window_excursion([samples[row['index']][1] for row in points])
            traces = []
            for stamp,(_,tcp) in sorted(measured.items()):
                if begin<=stamp<end:
                    pose = np.asarray(tcp)
                    traces.append(dict(t_ns=stamp,tcp=tcp,
                                       pos_error_mm=float(np.linalg.norm(pose[:3,3]-target[:3,3])*1000),
                                       rot_error_deg=float(np.rad2deg(Rotation.from_matrix(
                                           pose[:3,:3].T@target[:3,:3]).magnitude()))))
            result = stop_metrics(traces,begin,end)
        windows.append(dict(window=stop,first_submit_ns=begin,end_submit_ns=end,result=result,
                            input_excursion=input_excursion,command_excursion=command_excursion))
    return windows


def native_source_latency(folder, submissions):
    """Transfer the recorded host arrival epoch to a native-rate hardware replay."""
    manifest = json.loads((folder/'manifest.json').read_text())
    plan_path = manifest.get('research_plan')
    if not plan_path or not Path(plan_path).is_file():
        return None
    plan = json.loads(Path(plan_path).read_text())
    source = (plan.get('closed_loop') or {}).get('source_host_timing_ns')
    if not source or plan.get('time_scale',1.)!=1. or plan.get('dense_route_time_scale',1.)!=1.:
        return None
    if len(source)!=len(plan['quest_sequences']) or not submissions or submissions[0]['index']!=0:
        return None
    start = submissions[0]['stages']['scheduled_tick_ns']
    epoch_shift = start-source[0][0]
    age, delay, drift = [], [], []
    for row in submissions:
        index = row['index']
        tick,arrival = source[index]
        if arrival>tick or plan['quest_sequences'][index]!=row['sequence']:
            raise ValueError('recorded host timing disagrees with the submitted waypoint')
        age.append((tick-arrival)/1e6)
        delay.append((row['sent_ns']-(arrival+epoch_shift))/1e6)
        drift.append((row['stages']['scheduled_tick_ns']-(tick+epoch_shift))/1e6)
    return dict(samples=len(delay),source_age_at_recorded_tick_ms=percentiles(age),
                mapped_host_arrival_to_sdk_return_ms=percentiles(delay),scheduled_replay_drift_ms=percentiles(drift),
                method='Shift recorded host arrivals by the first scheduled replay tick. Use real SDK return '
                       'timestamps and include replay drift. The headset clock is not used for this estimate.')


def pose_tracking_errors(reference, trace):
    if len(reference)<2 or len(trace)<2:
        return None
    positions,rotations = [],[]
    for _,(wanted,_,wanted_r),(actual,_,actual_r) in align(reference,trace):
        positions.extend(np.linalg.norm(actual-wanted,axis=1))
        rotations.extend(np.rad2deg((wanted_r.inv()*actual_r).magnitude()))
    if not positions:
        return None
    return dict(samples=len(positions),tcp_rmse_mm=float(np.sqrt(np.mean(np.square(positions)))),
                peak_position_error_mm=float(max(positions)),
                rotation_rmse_deg=float(np.sqrt(np.mean(np.square(rotations)))))


def tracking_error_components(reference, scheduled, submitted, measured, source_phase, period_s):
    """Separate pose planning, submission timing, and feedback on one wall-clock grid."""
    stages = ('planning','submission_timing','encoder_tracking','total')
    linear, angular = defaultdict(list), defaultdict(list)
    host_times = []
    for t,ideal,planned,command,actual in align(reference,scheduled,submitted,measured):
        host_times.extend(t)
        for name,(before,after) in zip(stages,((ideal,planned),(planned,command),(command,actual),(ideal,actual)),
                                       strict=True):
            linear[name].extend(after[0]-before[0])
            angular[name].extend(np.rad2deg((before[2].inv()*after[2]).magnitude()))
    if not host_times:
        return None
    norms = {name:np.linalg.norm(values,axis=1) for name,values in linear.items()}
    metrics = {name:dict(position_rmse_mm=float(np.sqrt(np.mean(norms[name]**2))),
                        position_peak_mm=float(norms[name].max()),
                        rotation_rmse_deg=float(np.sqrt(np.mean(np.square(angular[name]))))) for name in stages}
    peak = int(np.argmax(norms['total']))
    worst_error = np.asarray(linear['total'][peak])
    direction = worst_error/max(norms['total'][peak],1e-12)
    origin = min(min(trace) for trace in (reference,scheduled,submitted,measured))
    ticks = np.asarray(list(reference))
    phase = np.interp(host_times[peak],(ticks-origin)*1e-9,source_phase)
    drift = (ticks-ticks[0]-np.arange(len(ticks))*round(period_s*1e9))*1e-6
    return dict(samples=len(host_times),grid_hz=1./DT,metrics=metrics,
                peak_total_position=dict(quest_phase_s=float(phase),host_monotonic_ns=origin+round(host_times[peak]*1e9),
                                         projected_components_mm={name:float(linear[name][peak]@direction)
                                                                  for name in stages[:-1]}),
                scheduled_time_above_nominal_ms=dict(final=float(drift[-1]),peak=float(drift.max())),
                method='Use only common coverage of original 1:1 reference, planned TCP indexed by scheduled '
                       'tick, the same TCP indexed by SDK return, and encoder pose at its recorded time. '
                       'At the peak use signed projections onto the total position error. The translation '
                       'components add at that sample, while their RMS values and rotation magnitudes do not. '
                       'Scheduled drift compares the re-based waypoint clock to a nominal constant-period clock.')


def feedback_clock_sensitivity(reference, measured):
    """Cross-check fixed time registration of archived feedback on disjoint action halves."""
    if min(len(reference),len(measured))<2:
        return None
    origin = min(min(reference),min(measured))
    ref_times,measured_times = ((np.array(sorted(trace))-origin)*1e-9 for trace in (reference,measured))
    shifts_ms = range(0,61,5)
    grid = np.arange(max(ref_times[0],measured_times[0]),
                     min(ref_times[-1],measured_times[-1]-.060),DT)
    valid = np.ones(len(grid),dtype=bool)
    for time,query in ((ref_times,grid),(measured_times,grid[:,None]+np.asarray(shifts_ms)*.001)):
        bracket = np.clip(np.searchsorted(time,query),1,len(time)-1)
        fresh = time[bracket]-time[bracket-1]<=MAX_GAP
        valid &= fresh if fresh.ndim==1 else fresh.all(axis=1)
    grid = grid[valid]
    if len(grid)<40:
        return None
    ref_poses,feedback_poses = (np.array([trace[stamp][1] for stamp in sorted(trace)])
                               for trace in (reference,measured))
    ref_pos = np.column_stack([np.interp(grid,ref_times,axis) for axis in ref_poses[:,:3,3].T])
    ref_rot = Slerp(ref_times,Rotation.from_matrix(ref_poses[:,:3,:3]))(grid)
    feedback_rot = Slerp(measured_times,Rotation.from_matrix(feedback_poses[:,:3,:3]))
    windows = {'first_half':slice(0,len(grid)//2),'second_half':slice(len(grid)//2,None)}
    results = {}
    for shift in shifts_ms:
        sample = np.minimum(grid+shift*.001,measured_times[-1])
        feedback_pos = np.column_stack([np.interp(sample,measured_times,axis) for axis in feedback_poses[:,:3,3].T])
        linear_sq = np.sum(((feedback_pos-ref_pos)*1000.)**2,axis=1)
        angular_sq = np.rad2deg((ref_rot.inv()*feedback_rot(sample)).magnitude())**2
        results[shift] = {name:dict(position_rmse_mm=float(np.sqrt(linear_sq[indices].mean())),
                                    rotation_rmse_deg=float(np.sqrt(angular_sq[indices].mean())))
                          for name,indices in windows.items()}
    best = min(results,key=lambda shift:results[shift]['first_half']['position_rmse_mm'])
    return dict(samples=len(grid),chosen_on_first_half_ms=best,
                second_half_baseline=results[0]['second_half'],second_half_at_chosen=results[best]['second_half'],
                sweep=[dict(shift_ms=shift,**scores) for shift,scores in results.items()],
                method='Compare the reference with archived feedback sampled later on the same host clock, '
                       'with identical support for every shift. Select a position shift on the first half '
                       'and measure it on the second. The result describes timing sensitivity of recorded feedback.')


def encoder_trace_on_quest_phase(reference, measured, phase):
    """Map aligned host-time encoder samples back to the recorded Quest phase."""
    origin = min(min(reference),min(measured))
    ticks = (np.array(list(reference))-origin)*1e-9
    return [dict(quest_phase_s=np.interp(t,ticks,phase).tolist(),encoder_position_mm=observed.tolist(),
                 position_error_mm=np.linalg.norm(observed-wanted,axis=1).tolist(),
                 rotation_error_deg=np.rad2deg((wanted_rot.inv()*observed_rot).magnitude()).tolist())
            for t,(wanted,_,wanted_rot),(observed,_,observed_rot) in align(reference,measured)]


def action_sdk_feedback_lag(commands, measured):
    """Scan lag offsets on the physical timestamps with common sample support."""
    if len(commands)<2 or len(measured)<2:
        return None
    origin = min(min(commands),min(measured))
    command_times, encoder_times = ((np.array(sorted(rows))-origin)*1e-9 for rows in (commands,measured))
    offsets = np.arange(0.,.101,.005)
    grid = np.arange(max(command_times[0],encoder_times[0]),
                     min(command_times[-1],encoder_times[-1]-offsets[-1]),DT)
    supported = np.ones(len(grid),dtype=bool)
    for times, queries in ((command_times,grid),(encoder_times,grid[:,None]+offsets)):
        nearest = np.clip(np.searchsorted(times,queries),1,len(times)-1)
        fresh = times[nearest]-times[nearest-1]<=MAX_GAP
        supported &= fresh if fresh.ndim==1 else fresh.all(axis=1)
    steps = supported[1:]&supported[:-1]
    if steps.sum()<20:
        return None

    def velocities(rows,times,samples):
        poses = np.array([rows[t][1] for t in sorted(rows)])
        position = np.column_stack([np.interp(samples,times,axis) for axis in poses[:,:3,3].T])
        rotations = Slerp(times,Rotation.from_matrix(poses[:,:3,:3]))(samples)
        return (np.diff(position,axis=0)[steps]/DT,
                (rotations[1:]*rotations[:-1].inv()).as_rotvec()[steps]/DT)

    wanted = [v-v.mean(axis=0) for v in velocities(commands,command_times,grid)]
    scores = []
    for offset in offsets:
        feedback = velocities(measured,encoder_times,grid+offset)
        row = []
        for a,b in zip(wanted,feedback,strict=True):
            b -= b.mean(axis=0)
            denom = np.linalg.norm(a)*np.linalg.norm(b)
            row.append(float(np.sum(a*b)/denom) if denom>1e-12 else 0.)
        scores.append(row)
    best = []
    for i,column in enumerate(np.asarray(scores).T):
        j = int(column.argmax())
        chosen = column[j]>.35 and j<len(offsets)-1
        if i==1 and np.sqrt(np.mean(np.sum(wanted[i]**2,axis=1)))<np.deg2rad(1.):
            chosen = False
        best.append(dict(lag_ms=round(float(offsets[j]*1000.),3) if chosen else None,
                         correlation=float(column[j])))
    return dict(samples=int(steps.sum()),translation=best[0],rotation=best[1],
                offset_grid_ms=5,analysis_grid_hz=1./DT,
                method='Interpolate SDK targets and encoder poses on a matched 50 Hz action grid, then scan '
                       'encoder offsets on their acquisition clock. The 5 ms search step is an interpolation scale.')


def retimed_input_tracking(folder, submissions, commands, measured):
    """Track unscaled Quest poses on the scheduled clock of a retimed trial."""
    from quest_stance import fixed_target

    manifest=json.loads((folder/'manifest.json').read_text())
    plan_path=manifest.get('research_plan')
    if not plan_path or not Path(plan_path).is_file():
        return None
    plan=json.loads(Path(plan_path).read_text())
    phases=plan.get('input_source_phase_s')
    recorded=plan.get('recorded_input',plan.get('closed_loop'))
    if phases is None or recorded is None:
        return None
    if (len(phases)!=len(recorded['samples']) or len(submissions)!=len(phases) or
            any(row['index']!=i for i,row in enumerate(submissions))):
        raise ValueError('retimed input tracking requires a complete, ordered forward trace')
    import pinocchio as pin

    ordered=sorted(commands)
    anchor=np.asarray(commands[ordered[0]][1])
    start=pin.SE3(anchor[:3,:3],anchor[:3,3])
    hand0=np.asarray(recorded['samples'][0][1])
    basis=np.asarray(recorded['basis'])
    translation=np.asarray(recorded['translation_basis'])
    reference={}
    for row,sample in zip(submissions,recorded['samples']):
        hand=np.asarray(sample[1])
        ideal=fixed_target(hand0,hand,start,basis,1.,recorded['rotation'],translation)
        reference[row['stages']['scheduled_tick_ns']]=(row['q_target'],ideal.homogeneous.copy())

    return dict(input_time_scale=plan['input_time_scale'],source_duration_s=phases[-1]-phases[0],
                output_to_quest=pose_tracking_errors(reference,commands),
                encoder_to_quest=pose_tracking_errors(reference,measured),
                scheduled_reference=[dict(t_ns=t,ideal_tcp=pose.tolist()) for t,(_,pose) in reference.items()],
                method='Input target at each scheduled tick from the stored head-relative Quest pose, '
                       'unit translation gain and the first submitted robot TCP as the clutch reference. '
                       'Align submitted and observed poses independently by their recorded times at 50 Hz.')


def interrupted_during_return(result, trial, target_count):
    return (result['execute'] and not result['completed'] and trial.get('actions_applied')
            and not trial.get('return_verified') and trial.get('returncode')
            and trial['test_waypoints']==target_count and 0<trial['return_waypoints']<target_count)


def full_path_tracking(run, qualifications, *, interrupted_forward=False):
    """Score completed full-path rounds against the original timed input after entry."""
    from quest_research_batch import load_batch

    result = json.loads((run/'result.json').read_text())
    if not result['execute']:
        raise ValueError('full-path tracking requires a physical run')
    timelines = {}
    for directory in qualifications:
        certificate = (directory/'qualification.json').read_bytes()
        report = json.loads(certificate)
        identity = report['channel'],report['clip']
        if identity in timelines:
            raise ValueError(f'duplicate qualification for {identity}')
        preview = directory/('diagnostic_virtual_batch' if 'diagnostic_tcp_radius_mm' in report else 'preview_batch')
        batch,_ = load_batch(preview)
        entry, = batch['plans']
        plan = json.loads((preview/entry['file']).read_text())
        timeline = json.loads((directory/'test_timeline.json').read_text())
        timelines[identity] = report,plan,timeline,hashlib.sha256(certificate).hexdigest()

    rounds = []
    for trial in result['rounds']:
        if not trial.get('return_verified') and not interrupted_forward:
            continue
        folder = run/trial['folder']
        manifest = json.loads((folder/'manifest.json').read_text())
        plan = json.loads(Path(manifest['research_plan']).read_text())
        identity = trial['channel'],plan.get('source_clip_id')
        if identity not in timelines:
            raise ValueError(f'missing full-path qualification for {identity}')
        report,qualified,timeline,digest = timelines[identity]
        if any(plan[field]!=qualified[field] for field in ('q_rad','quest_sequences','limits','stationary_peer_q_rad')):
            raise ValueError(f'qualification differs from the physical route for {identity}')
        if interrupted_forward and not interrupted_during_return(result,trial,len(plan['q_rad'])):
            continue
        start = report['test_start_tick']
        phase = np.asarray(timeline['scheduled_input_phase_s'])
        rows = [row for row in read_rows(folder/'events.jsonl') if row['event']=='research_waypoint'
                and row['phase']=='test' and row['index']>=start and row['sent_ns'] is not None]
        if (len(phase)!=len(rows) or any(row['index']!=i or row['q_target']!=plan['q_rad'][i]
                                        or row.get('deadline_missed')
                                        for i,row in enumerate(rows,start))):
            raise ValueError(f'physical full-path waypoints are incomplete or differ for {identity}')
        raw_phase = np.asarray(timeline['raw_phase_s'])
        poses = np.asarray(timeline['raw_target_tcp'])
        sampled = np.tile(np.eye(4),(len(phase),1,1))
        query = np.clip(phase,raw_phase[0],raw_phase[-1])
        sampled[:,:3,:3] = Slerp(raw_phase,Rotation.from_matrix(poses[:,:3,:3]))(query).as_matrix()
        for axis in range(3):
            sampled[:,axis,3] = np.interp(query,raw_phase,poses[:,axis,3])
        reference = {row['stages']['scheduled_tick_ns']:(row['q_target'],pose) for row,pose in zip(rows,sampled)}
        scheduled = {row['stages']['scheduled_tick_ns']:(row['q_target'],row['tcp']) for row in rows}
        commands = {row['sent_ns']:(row['q_target'],row['tcp']) for row in rows}
        measured = {row['measured_ns']:(row['q_observed'],row['measured_tcp']) for row in rows}
        raw_reference = dict(raw_phase=raw_phase.tolist(),raw_tcp=poses.tolist())
        phase_reference = dict(**raw_reference,phases=phase.tolist(),sequences=plan['quest_sequences'][start:])
        raw_signature = hashlib.sha256(json.dumps(raw_reference,sort_keys=True,allow_nan=False).encode()).hexdigest()
        phase_signature = hashlib.sha256(json.dumps(phase_reference,sort_keys=True,allow_nan=False).encode()).hexdigest()
        rounds.append(dict(folder=trial['folder'],channel=identity[0],clip=identity[1],
                           qualification_sha256=digest,reference_phase_sha256=phase_signature,
                           raw_pose_reference_sha256=raw_signature,
                           source_duration_s=float(raw_phase[-1]-raw_phase[0]),scheduled_duration_s=report['test']['duration_s'],
                           raw_quest_phase_s=raw_phase.tolist(),
                           output_to_quest=pose_tracking_errors(reference,commands),
                           encoder_to_quest=pose_tracking_errors(reference,measured),
                           action_error_components=tracking_error_components(reference,scheduled,commands,measured,
                                                                              phase,timeline.get('scheduled_period_s',DT)),
                           feedback_clock_sensitivity=feedback_clock_sensitivity(reference,measured),
                           action_sdk_to_encoder_delay=action_sdk_feedback_lag(commands,measured),
                           action_jerk_by_bandwidth=jerk_by_bandwidth(
                               commands,measured,phase_reference=(list(reference),phase,raw_phase)),
                           encoder_on_quest_phase=encoder_trace_on_quest_phase(reference,measured,phase),
                           scheduled_reference=[dict(t_ns=t,ideal_tcp=pose.tolist()) for t,(_,pose) in reference.items()],
                           scheduled_quest_to_encoder_delay=motion_lag(reference,measured) if len(measured)>1 else None))
    if interrupted_forward and not rounds:
        raise ValueError('no complete forward action followed by an interrupted return')
    return dict(rounds=rounds,interrupted_forward_only=interrupted_forward,
                method='Interpolate the raw 1:1 input poses at the stored scheduled phase. '
                'Align MOVE_J and encoder samples independently to those ticks at 50 Hz. '
                'Timing excludes entry, return and the retiming relative to the source clock. '
                'For plotting, map aligned encoder segments to recorded phase and retain the gaps between segments.')


def matched_phase_tracking(actions, selected=None):
    """Compare errors only at original Quest samples covered by both encoder traces."""
    raw_phase = np.array(actions['reference']['raw_quest_phase_s'])
    traces = {}
    for name,action in actions.items():
        error = np.full((len(raw_phase),2),np.nan)
        for span in action['encoder_on_quest_phase']:
            phase = np.array(span['quest_phase_s'])
            covered = (phase[0]<=raw_phase)&(raw_phase<=phase[-1])
            error[covered,0] = np.interp(raw_phase[covered],phase,span['position_error_mm'])
            error[covered,1] = np.interp(raw_phase[covered],phase,span['rotation_error_deg'])
        traces[name] = error
    common = np.logical_and.reduce([np.isfinite(error).all(axis=1) for error in traces.values()])
    if selected is not None:
        common &= selected
    return dict(samples=int(common.sum()),source_samples=len(raw_phase) if selected is None else int(selected.sum()),measurements={
        name:dict(tcp_rmse_mm=float(np.sqrt(np.mean(error[common,0]**2))),
                  rotation_rmse_deg=float(np.sqrt(np.mean(error[common,1]**2))),
                  peak_position_error_mm=float(error[common,0].max()))
        for name,error in traces.items()} if common.any() else {})


def matched_jerk_band_statistics(before, after, selected, labels=('target','encoder')):
    scores = {}
    for band in sorted(before.keys() & after.keys()):
        scores[band] = {}
        for label in labels:
            values = {}
            for metric in sorted(before[band][label].keys() & after[band][label].keys()):
                ref, test = (np.asarray(run[band][label][metric],dtype=float) for run in (before,after))
                keep = selected & np.isfinite(ref) & np.isfinite(test)
                if keep.any():
                    values[metric] = dict(samples=int(keep.sum()),reference_p95=float(np.percentile(ref[keep],95)),
                                          candidate_p95=float(np.percentile(test[keep],95)))
            scores[band][label] = values
    return scores


def matched_phase_jerk_windows(before, after, phase, labels=('target','encoder')):
    bins = np.floor((phase-phase[0])/PHASE_JERK_WINDOW_S).astype(int)
    windows = []
    for number in np.unique(bins):
        current = bins == number
        windows.append(dict(start_s=float(phase[0]+number*PHASE_JERK_WINDOW_S),
                            end_s=float(min(phase[-1],phase[0]+(number+1)*PHASE_JERK_WINDOW_S)),
                            source_samples=int(current.sum()),
                            bands=matched_jerk_band_statistics(before,after,current,labels=labels)))
    return windows


def matched_phase_jerk(actions):
    """Report jerk where both runs cover the same original Quest samples."""
    before,after = (actions[name]['action_jerk_by_bandwidth'].get('on_raw_phase')
                    for name in ('reference','candidate'))
    if before is None or after is None:
        return None
    phase = np.asarray(actions['reference']['raw_quest_phase_s'])
    return dict(windows=matched_phase_jerk_windows(before,after,phase),
                method='Differentiate on each real 50 Hz replay clock, then compare jerk '
                'magnitudes at the same original Quest phase samples. Summaries of those phase samples '
                'are distinct from action-wide jerk on the wall clock.')


def matched_recorded_repeats(actions, labels, session):
    """Map the operator's repeated movements to the original Quest sample clock."""
    reference = actions['reference']
    channel, clip = reference['channel'], reference['clip']
    label_bytes = labels.read_bytes()
    repeats = sorted((row for row in json.loads(label_bytes) if row['arm']==channel and row['family']==clip),
                     key=lambda row:row['replay_from'])
    if not repeats or len({row['clip_id'] for row in repeats})!=len(repeats):
        raise ValueError(f'{clip}: missing repeat labels or duplicate repeat IDs')
    if any(a['replay_until']>b['replay_from'] for a,b in zip(repeats,repeats[1:])):
        raise ValueError(f'{clip}: overlapping recorded repeats')
    start, stop = repeats[0]['replay_from'], repeats[-1]['replay_until']
    events = session/channel/'events.jsonl'
    source = []
    event_digest = hashlib.sha256()
    with events.open('rb') as stream:
        for line in stream:
            event_digest.update(line)
            row = json.loads(line)
            if row['event']=='quest_input' and start<=row['sequence']<stop:
                source.append((row['sequence'],row['quest_sample_s']))
    sequences = np.array([sequence for sequence,_ in source])
    stamps = np.array([stamp for _,stamp in source])
    raw_phase = np.asarray(reference['raw_quest_phase_s'])
    if (not source or np.any(np.diff(sequences)<=0) or np.any(np.diff(stamps)<=0.)
            or not np.array_equal(raw_phase,stamps-stamps[0])):
        raise ValueError(f'{clip}: Quest repeat labels do not match the full-path source clock')
    before = reference['action_jerk_by_bandwidth'].get('on_raw_phase')
    after = actions['candidate']['action_jerk_by_bandwidth'].get('on_raw_phase')
    if not before or not after:
        raise ValueError(f'{clip}: regenerate both full-path metrics with per-source-sample jerk')
    windows = []
    for repeat in repeats:
        first, until = repeat['replay_from'],repeat['replay_until']
        selected = (first<=sequences) & (sequences<until)
        if not selected.any():
            raise ValueError(f'{clip}: empty repeat {repeat["clip_id"]}')
        windows.append(dict(clip_id=repeat['clip_id'],original_split=repeat['split'],first_sequence=first,
                            until_sequence=until,tracking=matched_phase_tracking(actions,selected),
                            bands=matched_jerk_band_statistics(before,after,selected)))
    return dict(windows=windows,labels=str(labels.resolve()),labels_sha256=hashlib.sha256(label_bytes).hexdigest(),
                quest_events=str(events.resolve()),quest_events_sha256=event_digest.hexdigest(),
                method='Use the original half-open sequence windows, compare only matched samples after physical-clock '
                       'jerk estimation, and report each recorded repeat separately. Both plans use the full route.')


def compare_native_phase_reports(reference, candidate, *, allow_retiming=False):
    reports = {}
    for name,path in (('reference',reference),('candidate',candidate)):
        data = path.read_bytes()
        report = json.loads(data)
        rounds = report['rounds']
        if len(rounds)!=1 or not rounds[0].get('on_raw_phase'):
            raise ValueError(f'{name} requires a single physical capture with source-phase metrics')
        reports[name] = dict(path=str(path.resolve()),sha256=hashlib.sha256(data).hexdigest(),
                             channel=report['channel'],interrupted_forward_only=bool(report.get('interrupted_forward_only')),
                             **rounds[0])
    before,after = (reports[key] for key in ('reference','candidate'))
    signature = 'raw_pose_reference_sha256' if allow_retiming else 'reference_phase_sha256'
    identity = ('channel',signature,'raw_phase_s')
    if not before.get(signature) or any(before.get(key)!=after.get(key) for key in identity):
        raise ValueError('physical CAN captures require matching arm, original poses and requested phase alignment')
    phase = np.asarray(before['raw_phase_s'])
    count = len(phase)
    labels = ('command','native_can','sdk_cache')
    bands = matched_jerk_band_statistics(before['on_raw_phase'],after['on_raw_phase'],np.ones(count,dtype=bool),
                                         labels=labels)
    windows = matched_phase_jerk_windows(before['on_raw_phase'],after['on_raw_phase'],phase,labels=labels)
    return dict(channel=before['channel'],**{signature:before[signature]},source_samples=count,
                reports={name:{key:row[key] for key in ('path','sha256','aligned_samples','submit_to_feedback',
                                                       'interrupted_forward_only')}
                         for name,row in reports.items()},bands=bands,windows=windows,
                method='Use common original Quest samples and the same filter in both physical captures. '
                       'Compare submitted targets, native encoder arrival times and SDK snapshots independently.')


def compare_paired_return_reports(reference, candidate):
    before,after = (json.loads(path.read_text()) for path in (reference,candidate))
    if (before['channel']!=after['channel'] or any(report.get('paired') is not True or len(report['rounds'])!=1
                                                   for report in (before,after))):
        raise ValueError('paired return comparison requires two complete captures for the same arm')
    base,trial = (report['rounds'][0] for report in (before,after))
    left,right = (run['return_target_sha256'] for run in (base,trial))
    common = next((i for i,(a,b) in enumerate(zip(left,right)) if a!=b),min(len(left),len(right)))
    if not common:
        raise ValueError('paired returns have no common prefix of moving targets')

    scores = [{band:{label:{metric:values[:common] for metric,values in metrics.items()}
                            for label,metrics in labels.items()}
                    for band,labels in run['on_moving_target'].items()} for run in (base,trial)]
    labels = ('command','native_can','sdk_cache')
    bands = matched_jerk_band_statistics(*scores,np.ones(common,dtype=bool),labels=labels)
    return dict(channel=before['channel'],common_moving_targets=common,
                return_moving_targets=dict(reference=len(left),candidate=len(right)),
                return_s=dict(reference=base['nominal_return_s'],candidate=trial['nominal_return_s']),
                reports={label:dict(path=str(path.resolve()),sha256=hashlib.sha256(path.read_bytes()).hexdigest())
                         for label,path in (('reference',reference),('candidate',candidate))},bands=bands,
                method='Filter on each physical 50 Hz clock and compare the common prefix of moving joint targets. '
                       'Repeated stationary targets and the changed bridge to the new HOLD are excluded.')


def compare_fixed_phase_reports(reference, candidate, *, allow_retiming=False, repeat_labels=None, quest_session=None):
    reports = {}
    for name,path in (('candidate',candidate),('reference',reference)):
        data = path.read_bytes()
        report = json.loads(data)
        if not (report['completed'] and report['execute']):
            raise ValueError('fixed-phase comparison requires two completed physical runs')
        actions = report['full_path_input_tracking']['rounds']
        if name=='reference':
            selected = reports['candidate']['action']
            actions = [action for action in actions
                       if (action['channel'],action['clip'])==(selected['channel'],selected['clip'])]
        if len(actions)!=1:
            raise ValueError(f'{name} must contain one completed result for the selected clip')
        action, = actions
        outcome, = (row for row in report['rounds'] if row['folder']==action['folder'] and row['return_verified'])
        reports[name] = dict(path=str(path.resolve()),sha256=hashlib.sha256(data).hexdigest(),action=action,outcome=outcome)
    before, after = (reports[k]['action'] for k in ('reference','candidate'))
    signature = 'raw_pose_reference_sha256' if allow_retiming else 'reference_phase_sha256'
    identity = ('channel','clip',signature)
    if not allow_retiming:
        identity += ('scheduled_duration_s',)
    if not before.get(signature) or any(before.get(key)!=after.get(key) for key in identity):
        raise ValueError('the two results must share the same clip, Quest poses, and requested phase alignment')
    if any('raw_quest_phase_s' not in action for action in (before,after)):
        raise ValueError('regenerate both reports with --full-path-qualification to compare common Quest samples')

    metrics = ('target_to_feedback_delay_ms','angular_target_to_feedback_delay_ms','submit_pauses_over_40_ms',
               'end_tail_max_mm','end_settle_confirmed_ms','return_final_tcp_error_mm','return_final_joint_error_deg')
    runs = {}
    for name,record in reports.items():
        action, outcome = record['action'], record['outcome']
        runs[name] = dict(input_metrics=dict(path=record['path'],sha256=record['sha256']),
                          scheduled_duration_s=action['scheduled_duration_s'],
                          tracking=action['encoder_to_quest'],bandwidth=action['action_jerk_by_bandwidth']['bands'],
                          action_sdk_to_encoder_delay=action.get('action_sdk_to_encoder_delay'),
                          action_error_components=action.get('action_error_components'),
                          maximum_test_submit_gap_ms=outcome['maximum_test_submit_gap_ms'],
                          **{key:outcome['measurement'].get(key) for key in metrics})
    actions = {name:record['action'] for name,record in reports.items()}
    result = dict(**{key:before[key] for key in identity}, measurements=runs,
                  common_quest_phase_tracking=matched_phase_tracking(actions))
    matched_jerk = matched_phase_jerk(actions)
    if matched_jerk is not None:
        result['common_quest_phase_jerk'] = matched_jerk
    if repeat_labels is not None:
        result['recorded_repeats'] = matched_recorded_repeats(actions,repeat_labels,quest_session)
    return result


def trace_dynamics(position_mm, joints_rad, angular_rad_s):
    """Return derivative norms on the 50 Hz clock, trimming filter endpoints."""
    traces = (('tcp_mm',position_mm,1),('joint_rad',joints_rad,1),('tcp_angular_rad',angular_rad_s,0))
    result = {}
    for kind,values,base_order in traces:
        for order,label in enumerate(('velocity','acceleration','jerk')):
            derivative = savgol_filter(values,7,3,deriv=order+base_order,delta=DT,axis=0)[3:-3]
            result[f'{kind}_{label}_s{order+1}'] = np.linalg.norm(derivative,axis=1)
    return result


def jerk_analysis_filters():
    filters = {f'{frequency}_hz':butter(4,frequency,fs=1/DT,output='sos') for frequency in (2,4,8)}
    return dict(filters,seven_point_only=None)


def aligned_jerk_bands(position_mm, joints_rad, rotation, filters):
    """Use the same derivative and bands for any signals on the 50 Hz grid."""
    angular = (rotation[1:]*rotation[:-1].inv()).as_rotvec()/DT
    for name,sos in filters.items():
        values = (position_mm,joints_rad,angular)
        if sos is not None:
            values = tuple(sosfiltfilt(sos,data,axis=0) for data in values)
        yield name,{key:series for key,series in trace_dynamics(*values).items() if '_jerk_' in key}


def jerk_on_source_phase(series, key, clock, scheduled, phase, source_phase, points):
    centers = clock[3:-4]+DT/2 if key.startswith('tcp_angular_') else clock[3:-3]
    # Use the first occurrence when the source phase plateaus during a hold.
    covered, indices = np.unique(np.interp(centers,scheduled,phase),return_index=True)
    support = (covered[0]<=source_phase) & (source_phase<=covered[-1]) & ~np.isfinite(points)
    points[support] = np.interp(source_phase[support],covered,series[indices])


def jerk_by_bandwidth(commands, measured, *, phase_reference=None):
    """Use matched contiguous 50 Hz spans for each analysis bandwidth."""
    filters = jerk_analysis_filters()
    bands = {name:{'target':defaultdict(list),'encoder':defaultdict(list)} for name in filters}
    if phase_reference is not None:
        stamps, phase, raw_phase = phase_reference
        origin = min(min(commands),min(measured))
        scheduled = (np.asarray(stamps)-origin)*1e-9
        phase_bands = {band:{label:{} for label in labels} for band,labels in bands.items()}
    for t, command, feedback in align(commands,measured):
        if len(command[0])<36:
            continue
        for label,trace in zip(('target','encoder'),(command,feedback),strict=True):
            for name,metrics in aligned_jerk_bands(*trace,filters):
                for key, series in metrics.items():
                    bands[name][label][key].extend(series)
                    if phase_reference is not None:
                        points = phase_bands[name][label].setdefault(key,np.full(len(raw_phase),np.nan))
                        jerk_on_source_phase(series,key,t,scheduled,phase,raw_phase,points)
    report = dict(sample_hz=1/DT,
                  method='Seven-point cubic Savitzky–Golay, optionally after an offline zero-phase fourth-order '
                         'Butterworth filter. Filter variants use only the same contiguous spans.',
                  bands={band:{label:{key:percentiles(data) for key,data in metrics.items()}
                               for label,metrics in entries.items()}
                         for band,entries in bands.items()})
    if phase_reference is not None:
        report['on_raw_phase'] = {band:{label:{key:[float(v) if np.isfinite(v) else None for v in values]
                                             for key,values in metrics.items()}
                                        for label,metrics in entries.items()}
                                 for band,entries in phase_bands.items()}
    return report


def measure_round(folder):
    commands,measured = {},{}
    control_ticks,submit_delays = [],[]
    submissions = []
    test_end,recovery = [],[]
    for row in read_rows(folder/'events.jsonl'):
        if row['event']=='research_waypoint' and row['phase']=='test':
            if row['sent_ns'] is not None:
                commands[row['sent_ns']] = (row['q_target'],row['tcp'])
                submissions.append(row)
                if row.get('tick_ns') is not None:
                    control_ticks.append(row['tick_ns'])
                    submit_delays.append((row['sent_ns']-row['tick_ns'])/1e6)
            measured[row['measured_ns']] = (row['q_observed'],row['measured_tcp'])
        elif row['event']=='research_feedback' and row['phase']=='test':
            measured[row['measured_ns']] = (row['q'],row['tcp'])
        elif row['event']=='research_feedback' and row['phase']=='test_end':
            test_end.append(row)
        elif row['event']=='research_feedback' and row['phase']=='start_verified':
            recovery.append(row)
    if len(commands)<2 or len(measured)<2:
        return None
    pos,rot,dynamics = [],[],defaultdict(list)
    delay_terms,angular_delay_terms = np.zeros((16,3)),np.zeros((16,3))
    length = 0
    for t,command,actual in align(commands,measured):
        length += len(t)*DT
        cp,_,cr = command
        ap,aq,ar = actual
        pos.extend(np.linalg.norm(cp-ap,axis=1))
        rot.extend(np.rad2deg((cr.inv()*ar).magnitude()))
        angular = (ar[1:]*ar[:-1].inv()).as_rotvec()/DT
        requested_angular = (cr[1:]*cr[:-1].inv()).as_rotvec()/DT
        for key,values in trace_dynamics(ap,aq,angular).items():
            dynamics[key].extend(values)
        accumulate_delay(delay_terms,np.diff(cp,axis=0),np.diff(ap,axis=0))
        if np.linalg.norm(requested_angular)/np.sqrt(len(requested_angular))>=np.deg2rad(1.):
            accumulate_delay(angular_delay_terms,requested_angular,angular)
    delay,corr = peak_delay(delay_terms)
    angular_delay,angular_corr = peak_delay(angular_delay_terms)
    clock_reference = 'scheduled_tick_ns' if all((r.get('stages') or {}).get('scheduled_tick_ns') is not None
                                                 for r in submissions) else 'tick_ns'
    reference = {(r['stages'][clock_reference] if clock_reference=='scheduled_tick_ns' else r['tick_ns']):
                 (r['q_target'],r['tcp']) for r in submissions} if len(control_ticks)==len(submissions) else {}
    control_lag = motion_lag(reference,measured) if len(reference)>1 else {}
    submits = intervals_ms(sorted(commands))
    feedback = intervals_ms(sorted(measured))
    tail = np.array([r['tcp'] for r in test_end])
    result = dict(
        duration_for_comparison_s=round(length,3),
        target_to_feedback_delay_ms=delay,delay_correlation=corr,
        angular_target_to_feedback_delay_ms=angular_delay,angular_delay_correlation=angular_corr,
        submit_interval_ms=percentiles(submits),
        submit_interval_spread_ms=float(np.percentile(submits,95)-np.percentile(submits,5)),
        control_tick_interval_ms=percentiles(intervals_ms(control_ticks)),
        control_tick_to_submit_ms=percentiles(submit_delays),
        control_tick_to_submit_p50_ms=float(np.median(submit_delays)) if submit_delays else None,
        control_delay_reference=clock_reference if control_lag else None,
        submit_pauses_over_40_ms=int(np.count_nonzero(submits>40.)),
        feedback_interval_ms=percentiles(feedback),tcp_rmse_mm=float(np.mean(np.square(pos))**.5) if pos else None,
        rot_rmse_deg=float(np.mean(np.square(rot))**.5) if rot else None,
        measures={name:percentiles(v) for name,v in dynamics.items()},
    )
    result.update(control_lag)
    if len(tail):
        displacement = np.linalg.norm(tail[:,:3,3]-tail[0,:3,3],axis=1)*1000
        result['end_tail_max_mm'] = float(max(displacement))
        rotation = Rotation.from_matrix(tail[:,:3,:3])
        result['end_tail_max_deg'] = float(np.max(np.rad2deg((rotation[0].inv()*rotation).magnitude())))
        result['end_settle_confirmed_ms'] = (test_end[-1]['measured_ns']-max(commands))/1e6
        result['end_pose_error_mm'] = test_end[-1]['pos_error_mm']
        result['end_first_feedback_relative_to_submit_ms'] = (test_end[0]['measured_ns']-max(commands))/1e6
    if recovery:
        end = recovery[-1]
        result['return_final_tcp_error_mm'] = end['pos_error_mm']
        result['return_final_joint_error_deg'] = float(np.rad2deg(end['joint_error_rad']))
    result['recorded_stop_windows'] = measure_recorded_stops(folder, submissions, measured)
    source_latency = native_source_latency(folder,submissions)
    if source_latency is not None:
        result['native_source_latency'] = source_latency
    retimed = retimed_input_tracking(folder,submissions,commands,measured)
    if retimed is not None:
        result['retimed_input_tracking'] = retimed
    motion = measure_recorded_motion(folder,submissions,commands,measured)
    if motion is not None:
        result['recorded_motion'] = motion
    return result


JERK_METRICS = ('tcp_mm_jerk_s3','joint_rad_jerk_s3','tcp_angular_rad_jerk_s3')


def repeatability(audit_rows, measurements):
    """Keep identical command streams and the same pacing in one repeatability group."""
    groups = defaultdict(list)
    for row in audit_rows:
        ident = row.get('target_payload_sha256')
        if ident and row['folder'] in measurements:
            groups[row['channel'],ident,row['forward_submit_offset_ms'],row.get('forward_min_submit_ms',0.)].append(row['folder'])
    result = []
    for (channel,digest,offset,spacing),folders in groups.items():
        if len(folders)<2:
            continue
        spread = {}
        for metric in JERK_METRICS:
            values = [measurements[f]['measures'][metric]['p95'] for f in folders
                      if measurements[f]['measures'].get(metric) is not None]
            if len(values)>1:
                spread[metric] = dict(min=min(values),median=median(values),max=max(values))
        result.append(dict(channel=channel,target_payload_sha256=digest,forward_submit_offset_ms=offset,
                           forward_min_submit_ms=spacing,
                           compared_folders=folders,measured_jerk_p95=spread))
    return result


def paired_effects(pairs, measurements):
    result = []
    for pair in pairs:
        a,b = measurements.get(pair['baseline']),measurements.get(pair['trial'])
        if a is None or b is None:
            continue
        deltas = {key:b[key]-a[key] for key in ('submit_interval_spread_ms','control_tick_to_submit_p50_ms',
                                                'control_to_feedback_delay_ms','angular_control_to_feedback_delay_ms',
                                                'end_tail_max_mm','end_pose_error_mm')
                  if a.get(key) is not None and b.get(key) is not None}
        ratios = {key:b['measures'][key]['p95']/a['measures'][key]['p95'] for key in JERK_METRICS
                  if a['measures'].get(key) and b['measures'].get(key) and a['measures'][key]['p95']>1e-9}
        result.append(dict(turn=pair['turn'],baseline_first=pair['baseline_first'],
                           delta=deltas,jerk_p95_ratio=ratios))
    return result


def compare(batch_run):
    meta = json.loads((batch_run/'result.json').read_text())
    report = dict(execute=meta['execute'],completed=meta['completed'],
                  method='MOVE_J return and encoder receive timestamps. Aligned at 50 Hz with linear '
                         'position and joint interpolation and SO(3) SLERP; >120 ms gaps excluded. '
                         'Submission pauses count raw SDK return intervals longer than 40 ms; '
                         'retimed batches that intentionally submit slower must read this count with their schedule. '
                         'Recorded stop windows use submitted Quest sequence IDs, with measured tail, final error '
                         'relative to the last target in that window, and settling within 0.5 mm/1 deg for 200 ms. '
                         'Control-to-feedback uses the same target sequence assigned to scheduled ticks when present, '
                         'or actual loop starts in older logs; it includes host processing after that time origin. '
                         'Centered seven-sample cubic Savitzky-Golay; edge samples discarded. Angular '
                         'lag uses SO(3) increments and at least 1 deg/s RMS commanded motion.',
                  rounds=[], medians=[])
    report['command_audit'] = command_audit(batch_run,meta)
    scores = defaultdict(list)
    for trial in meta['rounds']:
        if not trial.get('return_verified'):
            continue
        result = measure_round(batch_run/trial['folder'])
        if result is not None:
            report['rounds'].append(dict(**trial,measurement=result))
            scores[(trial['channel'],trial['candidate'])].append(result)
    for (channel,candidate),rows in scores.items():
        metrics = defaultdict(list)
        for row in rows:
            for key in ('target_to_feedback_delay_ms','angular_target_to_feedback_delay_ms','tcp_rmse_mm','rot_rmse_deg',
                        'control_to_feedback_delay_ms','angular_control_to_feedback_delay_ms','control_tick_to_submit_p50_ms',
                        'end_tail_max_mm','end_tail_max_deg','end_settle_confirmed_ms','end_pose_error_mm',
                        'return_final_tcp_error_mm','return_final_joint_error_deg','submit_interval_spread_ms'):
                if row.get(key) is not None:
                    metrics[key].append(row[key])
            for name,value in row['measures'].items():
                if value is not None:
                    metrics[name+'_p95'].append(value['p95'])
        report['medians'].append(dict(channel=channel,candidate=candidate,round_count=len(rows),
                                      measurement={key:median(values) for key,values in metrics.items()}))
    baselines = {r['channel']:r for r in report['medians'] if r['candidate'] in BASELINE_CANDIDATES}
    measurements = {r['folder']:r['measurement'] for r in report['rounds']}
    report['same_command_repeatability'] = repeatability(report['command_audit']['rounds'],measurements)
    decisions = []
    for case in report['medians']:
        if case['candidate'] in BASELINE_CANDIDATES or case['channel'] not in baselines:
            continue
        baseline = baselines[case['channel']]
        a,b = baseline['measurement'],case['measurement']
        guard = []
        for key,tolerance in (('tcp_rmse_mm',.5),('rot_rmse_deg',.5),('end_tail_max_mm',.5),
                              ('target_to_feedback_delay_ms',20.),('end_tail_max_deg',.5),
                              ('angular_target_to_feedback_delay_ms',20.)):
            if key=='angular_target_to_feedback_delay_ms' and key not in a:
                continue
            if key not in a or key not in b:
                guard.append(f'missing {key}')
            elif b[key]-a[key]>tolerance:
                guard.append(key)
        ratio = {key:b[key]/a[key] for key in (metric+'_p95' for metric in JERK_METRICS)
                 if key in a and key in b and a[key]>1e-9}
        paired_commands = [p for p in report['command_audit']['pairs']
                           if p['channel']==case['channel'] and p['candidate']==case['candidate']]
        different = any(p['test_sequences_match'] and p['identical_target_payloads'] is False
                        and p['identical_planned_joints'] is False for p in paired_commands)
        paired = paired_effects(paired_commands,measurements)
        cadence_delta = [p['delta']['submit_interval_spread_ms'] for p in paired
                         if 'submit_interval_spread_ms' in p['delta']]
        submit_delta = [p['delta']['control_tick_to_submit_p50_ms'] for p in paired
                        if 'control_tick_to_submit_p50_ms' in p['delta']]
        timing_pairs = [p for p in paired_commands if p['submit_offset_delta_ms'] or p['submit_spacing_delta_ms']]
        timing_only = bool(timing_pairs)
        if timing_only:
            for key in ('control_to_feedback_delay_ms','angular_control_to_feedback_delay_ms'):
                if key=='angular_control_to_feedback_delay_ms' and key not in a:
                    continue
                if key not in a or key not in b:
                    guard.append(f'missing {key}')
                elif b[key]-a[key]>DT*1000:
                    guard.append(key)
        paced = (timing_only and len(cadence_delta)==len(timing_pairs)==len(paired_commands)
                 and all(p['test_sequences_match'] and p['identical_target_payloads'] is True for p in timing_pairs)
                 and all(delta<0 for delta in cadence_delta))
        earlier = (meta['execute'] and meta['completed'] and len(paired_commands)>=2
                   and len(submit_delta)==len(paired_commands) and all(delta<0 for delta in submit_delta)
                   and all(p['submit_offset_delta_ms']<0 and p['identical_planned_joints'] is True
                           and p['identical_target_payloads'] is True for p in paired_commands))
        command_effect = 'distinct' if different else 'insufficient logs'
        if paired_commands and all(p['identical_target_payloads'] is True for p in paired_commands):
            command_effect = 'identical target payloads'
        if paced:
            command_effect = 'same payloads, measured pacing change'
        elif timing_only:
            command_effect = 'timing-only effect unverified'
        processing = (meta['execute'] and meta['completed'] and len(paired_commands)>=2
                      and all(p['collision_reuse_enabled'] and not p['submit_offset_delta_ms'] and not p['submit_spacing_delta_ms']
                              and p['identical_target_payloads'] is True and p['identical_planned_joints'] is True
                              and p['geometry_ready_p95_delta_ms'] is not None and p['geometry_ready_p95_delta_ms']<0
                              for p in paired_commands))
        recommend = (len(ratio)==3 and max(ratio.values())<=1.05 and median(ratio.values())<.95
                     and not guard and min(baseline['round_count'],case['round_count'])>=2 and meta['completed']
                     and (paced if timing_only else different))
        decisions.append(dict(channel=case['channel'],candidate=case['candidate'],
                              jerk_ratio=ratio,regressions=guard,command_effect=command_effect,
                              submit_interval_spread_delta_ms=cadence_delta,
                              baseline_submitted_first_by_pair=[p['baseline_first'] for p in paired_commands],
                              paired_measurements=paired,
                              earlier_submission_verified=earlier,
                              processing_effect_verified=processing,
                              prefer_for_this_batch=recommend))
    report['batch_decisions'] = decisions
    return report


def sustained_motion(velocity, start, end, direction=None):
    """Find the first sustained crossing in the valid derivative region."""
    for i in range(max(3,start),min(end,len(velocity)-3)-PHASE_MIN_SAMPLES+1):
        sign = np.sign(velocity[i]) if direction is None else direction
        if np.all(sign*velocity[i:i+PHASE_MIN_SAMPLES] >= PHASE_SPEED_MM_S):
            return i
    return None


def translation_phases(rows):
    """Compare onset and first reverse direction against the same mapped hand trace."""
    if len(rows)<9:
        return None
    ideal = np.asarray([row['ideal_tcp'] for row in rows])[:,:3,3]*1000
    axis = int(np.argmax(np.ptp(ideal,axis=0)))
    command = np.asarray([row['tcp'] for row in rows])[:,axis,3]*1000
    reference = savgol_filter(ideal[:,axis],7,3,deriv=1,delta=DT)
    onset = sustained_motion(reference,0,len(reference))
    if onset is None:
        return dict(axis='XYZ'[axis],events={})
    direction = np.sign(reference[onset])
    reversal = sustained_motion(reference,onset+PHASE_MIN_SAMPLES,len(reference),-direction)
    second_onset = (sustained_motion(reference,reversal+PHASE_MIN_SAMPLES,len(reference),direction)
                    if reversal is not None else None)
    traces = {'command':command}
    if 'modeled_pose' in rows[0]:
        traces['modeled_feedback'] = np.asarray([row['modeled_pose'] for row in rows])[:,axis,3]*1000
    events = {}
    for name,frame,sign,next_frame in (('onset',onset,direction,reversal),('reversal',reversal,-direction,second_onset)):
        if frame is None:
            continue
        start = max(3,frame-3)
        end = min(len(reference)-3,frame+round(PHASE_MAX_LAG_S/DT)+PHASE_MIN_SAMPLES,
                  len(reference) if next_frame is None else next_frame)
        measurement = dict(input_elapsed_s=rows[frame]['elapsed_s'],direction=int(sign))
        if 'sequence' in rows[frame]:
            measurement['sequence'] = rows[frame]['sequence']
        for label,positions in traces.items():
            velocity = savgol_filter(positions,7,3,deriv=1,delta=DT)
            detected = sustained_motion(velocity,start,end,sign)
            derivatives = [savgol_filter(positions,7,3,deriv=order,delta=DT)[start:end] for order in (2,3)]
            measurement[label] = dict(
                lag_ms=None if detected is None else round((detected-frame)*DT*1000.,3),
                acceleration_p95_mm_s2=percentiles(np.abs(derivatives[0]))['p95'],
                jerk_p95_mm_s3=percentiles(np.abs(derivatives[1]))['p95'],
            )
        events[name] = measurement
    return dict(axis='XYZ'[axis],events=events)


def centered_angular_velocity(poses):
    rotations = Rotation.from_matrix(poses[:,:3,:3])
    step = (rotations[1:]*rotations[:-1].inv()).as_rotvec()/DT
    return np.vstack((step[0], .5*(step[:-1]+step[1:]), step[-1]))


def mixed_motion(rows):
    """Measure fixed intervals of simultaneous translation and wrist rotation."""
    if len(rows)<9:
        return None
    ideal = np.asarray([row['ideal_tcp'] for row in rows])
    linear = savgol_filter(ideal[:,:3,3]*1000,7,3,deriv=1,delta=DT,axis=0)
    angular = savgol_filter(centered_angular_velocity(ideal),7,3,axis=0)
    active = ((np.linalg.norm(linear,axis=1)>=MIXED_LINEAR_MM_S) &
              (np.rad2deg(np.linalg.norm(angular,axis=1))>=MIXED_ANGULAR_DEG_S))
    active[:3] = active[-3:] = False
    points = np.flatnonzero(active)
    runs = [run for run in np.split(points,np.flatnonzero(np.diff(points)>1)+1) if len(run)>=PHASE_MIN_SAMPLES]
    report = dict(windows=[dict(first_elapsed_s=rows[run[0]]['elapsed_s'],last_elapsed_s=rows[run[-1]]['elapsed_s'],
                                samples=len(run)) for run in runs], samples=sum(map(len,runs)))
    if 'sequence' in rows[0]:
        for window,run in zip(report['windows'],runs):
            window.update(first_sequence=rows[run[0]]['sequence'],last_sequence=rows[run[-1]]['sequence'])
    if not runs:
        return report
    points = np.concatenate(runs)
    ideal_rotation = Rotation.from_matrix(ideal[points,:3,:3])
    for label,pose_key,joint_key in (('command','tcp','q'),('modeled_feedback','modeled_pose','modeled_joints_rad')):
        if pose_key not in rows[0]:
            continue
        actual = np.asarray([row[pose_key] for row in rows])
        joints = np.asarray([row[joint_key] for row in rows])
        pos = np.linalg.norm((actual[points,:3,3]-ideal[points,:3,3])*1000,axis=1)
        rot = np.rad2deg((ideal_rotation.inv()*Rotation.from_matrix(actual[points,:3,:3])).magnitude())
        jerk = ((actual[:,:3,3]*1000,3),(centered_angular_velocity(actual),2),(joints,3))
        p95 = [percentiles(np.linalg.norm(savgol_filter(traces,7,3,deriv=order,delta=DT,axis=0)[points],
                                         axis=1))['p95'] for traces,order in jerk]
        report[label] = dict(tcp_rmse_mm=float(np.mean(pos**2)**.5), rotation_rmse_deg=float(np.mean(rot**2)**.5),
                             tcp_jerk_p95_mm_s3=p95[0], angular_jerk_p95_rad_s3=p95[1], joint_jerk_p95_rad_s3=p95[2])
    return report


def measure_recorded_motion(folder, submissions, commands, measured):
    """Transfer recorded input phase markers to the scheduled ticks of a real trial."""
    manifest = json.loads((folder/'manifest.json').read_text())
    plan_path = manifest.get('research_plan')
    if not plan_path or not Path(plan_path).is_file():
        return None
    plan = json.loads(Path(plan_path).read_text())
    label = plan.get('source_clip_label','').lower()
    if not any(name in label for name in ('lift and wrist rotation','translation and reversal')):
        return None
    experiment = Path(plan['source_experiment'])
    source_results = experiment/'results.json'
    if not source_results.is_file():
        return None
    results = json.loads(source_results.read_text())
    source = next((experiment/r['log'] for r in results
                   if source_clip_matches(plan,r) and r['candidate']=='current'),None)
    if source is None or not source.is_file():
        return None
    rows = list(read_rows(source))
    if len(rows)<9 or any((r.get('stages') or {}).get('scheduled_tick_ns') is None for r in submissions):
        return None
    clock_zero = min(min(commands),min(measured))
    sequence = np.array([r['sequence'] for r in submissions])
    ticks = np.array([r['stages']['scheduled_tick_ns']-clock_zero for r in submissions])*1e-9
    spans = list(align(commands,measured))
    if 'lift and wrist rotation' in label:
        windows = mixed_motion(rows)['windows']
        measured_windows = []
        for window in windows:
            first,last = window['first_sequence'],window['last_sequence']
            if sequence[0]>first or sequence[-1]<last:
                continue
            begin = ticks[np.searchsorted(sequence,first)]
            after = np.searchsorted(sequence,last,side='right')
            end = ticks[after] if after<len(ticks) else ticks[-1]+DT
            errors,jerk = [],[]
            for t,(cp,_,cr),(ap,_,ar) in spans:
                indices = np.flatnonzero((t>=begin)&(t<end)&(np.arange(len(t))>=3)&(np.arange(len(t))<len(t)-3))
                if indices.size:
                    pe = np.linalg.norm(cp[indices]-ap[indices],axis=1)
                    re = np.rad2deg((cr[indices].inv()*ar[indices]).magnitude())
                    errors.extend(zip(pe,re))
                    derivative = savgol_filter(ap,7,3,deriv=3,delta=DT,axis=0)
                    jerk.extend(np.linalg.norm(derivative[indices],axis=1))
            if errors:
                position,angle = np.sqrt(np.mean(np.square(errors),axis=0))
                measured_windows.append(dict(**window,feedback_samples=len(errors),tcp_rmse_mm=float(position),
                                             rotation_rmse_deg=float(angle),tcp_jerk_p95_mm_s3=percentiles(jerk)['p95']))
        return dict(kind='mixed',method='Transfer the recorded 35 mm/s and 20 deg/s input overlap by Quest sequence '
                                        'to scheduled replay ticks. Compare simultaneous target and encoder states at 50 Hz.',
                    windows=measured_windows)
    events = translation_phases(rows)
    axis = 'XYZ'.index(events['axis'])
    scale = plan.get('dense_route_time_scale',plan.get('time_scale',1.))
    scheduled = {row['stages']['scheduled_tick_ns']:commands[row['sent_ns']] for row in submissions}
    available = {}
    for name,phase in events['events'].items():
        seq = phase['sequence']
        if seq<sequence[0] or seq>sequence[-1]:
            continue
        stamp = ticks[np.searchsorted(sequence,seq)]
        record = dict(sequence=seq,direction=phase['direction'],command_crossing_from_marker_ms=None,
                      feedback_crossing_from_marker_ms=None)
        begin_s,end_s = stamp-.06*scale,stamp+PHASE_MAX_LAG_S*scale
        begin_ns,end_ns = clock_zero+round(begin_s*1e9),clock_zero+round(end_s*1e9)
        window_reference = {ns:value for ns,value in scheduled.items() if begin_ns<=ns<end_ns}
        window_feedback = {ns:value for ns,value in measured.items() if begin_ns<=ns<end_ns}
        if len(window_reference)>1 and len(window_feedback)>1:
            record.update(motion_lag(window_reference,window_feedback))
        for t,(cp,_,_),(ap,_,_) in spans:
            start = max(3,np.searchsorted(t,begin_s))
            end = min(len(t)-3,np.searchsorted(t,end_s))
            for key,pos in (('command_crossing_from_marker_ms',cp),('feedback_crossing_from_marker_ms',ap)):
                if record[key] is not None:
                    continue
                speed = savgol_filter(pos[:,axis],7,3,deriv=1,delta=DT)
                crossing = sustained_motion(speed*scale,start,end,phase['direction'])
                if crossing is not None:
                    record[key] = float((t[crossing]-stamp)*1000)
        available[name] = record
    return dict(kind='translation and reversal',axis=events['axis'],events=available,
                method='Use scheduled time of the recorded input crossing. Find the same direction for three '
                       '50 Hz samples at 20 mm/s divided by the replay slowdown. The signed crossing offset '
                       'locates the threshold relative to the recorded marker. Feedback lag uses the velocity '
                       'correlation of scheduled targets and encoders inside the same marker window.')


def compare_offline_phases(folder, *, all_clips=False):
    results = json.loads((folder/'results.json').read_text())
    def compare_clips(label, analyzer):
        return [dict(arm=r['arm'],press=r['press'],clip_id=r.get('clip_id'),split=r['split'],candidate=r['candidate'],
                     phases=analyzer(list(read_rows(folder/r['log']))),stops=r.get('stop_metrics',[]))
                for r in results if all_clips or label in r['label'].lower()]

    return dict(
        selection='all replay clips' if all_clips else 'clips with matching phase labels',
        method='Use the dominant base-axis input and the '
               'original 50 Hz grid. Centered 7-sample cubic Savitzky-Golay derivatives, edge samples omitted. '
               'Onset and first reverse require 3 consecutive samples above 20 mm/s in the same direction. '
               'Compare crossings from 60 ms before to 300 ms after the input event, bounded by the next '
               'input reversal. A missing crossing has a null delay. Dynamic peaks use that same interval. '
               'Command stop metrics use separately marked windows.',
        clips=compare_clips('translation and reversal',translation_phases),
        mixed_method=('Cartesian and angular speeds of the mapped hand on the 50 Hz grid. Use only runs '
                      'of at least 3 samples with speed >=35 mm/s and >=20 deg/s. Measure both position '
                      'and rotation errors and record command and modeled feedback jerk on exactly those samples.'),
        mixed_clips=compare_clips('lift and wrist rotation',mixed_motion),
    )


def main():
    p = argparse.ArgumentParser(description='Measure physical research rounds or marked offline movement phases.')
    p.add_argument('run',type=Path)
    p.add_argument('--output',type=Path,required=True)
    mode = p.add_mutually_exclusive_group()
    mode.add_argument('--offline-phases',action='store_true',help='compare onset, reversal and mixed motion in replay logs')
    mode.add_argument('--all-offline-phases',action='store_true',help='detect those phases in every replay clip')
    mode.add_argument('--command-audit',action='store_true',help='compare planned joints and captured CAN payloads')
    mode.add_argument('--preview-budget',action='store_true',help='inspect remaining deadline budget in a hardware preview')
    mode.add_argument('--fixed-phase-reference',type=Path,
                      help='compare the candidate metrics JSON to these reference metrics at identical input phases')
    mode.add_argument('--retimed-phase-reference',type=Path,
                      help='compare different replay clocks at shared original Quest pose samples')
    mode.add_argument('--native-phase-reference',type=Path,
                      help='compare native CAN capture metrics at the same original Quest samples')
    mode.add_argument('--native-retimed-phase-reference',type=Path,
                      help='compare native CAN captures with different clocks at shared original Quest poses')
    mode.add_argument('--paired-return-reference',type=Path,
                      help='compare paired raw CAN return results at common moving targets')
    p.add_argument('--reference-run',type=Path,help='compare post-ready submission durations from a real run')
    p.add_argument('--full-path-qualification',type=Path,nargs='+',
                   help='score physical full-path rounds against original 1:1 Quest poses after entry')
    p.add_argument('--repeat-labels',type=Path,help='score marked repeat windows in a physical phase comparison')
    p.add_argument('--quest-session',type=Path,help='original session used to verify repeat sequence and sample times')
    p.add_argument('--interrupted-forward',action='store_true',
                   help='analyze a complete forward path after a failed return as diagnostic evidence only')
    args = p.parse_args()
    if args.reference_run and not args.preview_budget:
        p.error('--reference-run requires --preview-budget')
    offline = args.offline_phases or args.all_offline_phases
    paired = args.fixed_phase_reference or args.retimed_phase_reference
    native = args.native_phase_reference or args.native_retimed_phase_reference
    if (args.repeat_labels is not None or args.quest_session is not None) and not (
            paired and args.repeat_labels is not None and args.quest_session is not None):
        p.error('--repeat-labels and --quest-session require a paired physical phase comparison and each other')
    if args.full_path_qualification and (offline or args.command_audit or args.preview_budget or paired
                                         or native or args.paired_return_reference):
        p.error('--full-path-qualification requires the physical round metrics mode')
    if args.interrupted_forward and not args.full_path_qualification:
        p.error('--interrupted-forward requires --full-path-qualification')
    if offline:
        report = compare_offline_phases(args.run, all_clips=args.all_offline_phases)
    elif args.command_audit:
        report = command_audit(args.run,json.loads((args.run/'result.json').read_text()))
    elif args.preview_budget:
        report = preview_budget(args.run,args.reference_run)
    elif native:
        report = compare_native_phase_reports(native,args.run,allow_retiming=bool(args.native_retimed_phase_reference))
    elif args.paired_return_reference:
        report = compare_paired_return_reports(args.paired_return_reference,args.run)
    elif paired:
        report = compare_fixed_phase_reports(paired,args.run,allow_retiming=bool(args.retimed_phase_reference),
                                             repeat_labels=args.repeat_labels,quest_session=args.quest_session)
    else:
        report = compare(args.run)
        if args.full_path_qualification:
            report['full_path_input_tracking'] = full_path_tracking(args.run,args.full_path_qualification,
                                                                  interrupted_forward=args.interrupted_forward)
    with args.output.open('x') as out:
        json.dump(report,out,indent=2,allow_nan=False)
        out.write('\n')
    print(args.output.resolve())


if __name__=='__main__':
    main()
