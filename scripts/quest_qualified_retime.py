#!/usr/bin/env python3
"""Compare local clock changes on the full, physically verified Quest paths."""

import argparse
from itertools import product
import json
from pathlib import Path

import numpy as np
from scipy.interpolate import PchipInterpolator
from scipy.ndimage import gaussian_filter1d, maximum_filter1d
from scipy.signal import butter, savgol_filter, sosfiltfilt
from scipy.spatial.transform import Rotation

from auto_research_teleop import configured_model, sha256
from nero_research_round import (Corridor, Limits, MeshEnvelope, ResearchRejected,
                                 START_TOL_M, START_TOL_RAD, SWEEP_DIRECTIONS)
from nero_safe_teleop import CONTROL_PERIOD_S, JOINT_MARGIN_RAD, MotionRejected, load_site_rotation
from quest_calibrate import installed_mounts
from quest_clearance_preview import peer_distance, scheduled_error
from quest_episode import document
from quest_joint_retime import terminal_replay_duration
from quest_joint_smoothing_ab import smooth_joint_positions
from quest_research_batch import current_hold, load_batch, save_batch
from quest_swept_motion import (geometry_bounds, measured_pacing_stress, qualified_clock, recorded_rebase_stress,
                                transfer_joint_error)
from quest_timing_report import percentiles, read_rows


PERIOD = CONTROL_PERIOD_S
JERK_KEYS = ('tcp_linear_mm_s3', 'tcp_angular_deg_s3', 'joint_max_deg_s3')
TRACKING_TOLERANCE = (('position_rmse_mm', .25), ('rotation_rmse_deg', .15),
                      ('position_peak_error_mm', .5), ('rotation_peak_error_deg', .3))
RETIME_JERK_BANDS_HZ = (2, 4, 8)


def read(path):
    return json.loads(path.read_text())


def phase_poses(model, joints):
    return np.asarray([model.pose(target).homogeneous for target in joints])


def derivative(values, order):
    return savgol_filter(values, 7, 3, deriv=order, delta=PERIOD, axis=0)


def clock_dynamics(joints, poses):
    xyz = poses[:, :3, 3] * 1000.
    rotation = poses[:, :3, :3]
    increments = rotation[1:] @ rotation[:-1].transpose(0, 2, 1)
    angular_velocity = np.rad2deg(Rotation.from_matrix(increments).as_rotvec()) / PERIOD
    return xyz, angular_velocity, np.rad2deg(joints)


def clock_jerk(xyz, angular_velocity, joints_deg):
    linear = np.linalg.norm(derivative(xyz, 3), axis=1)
    angular = np.linalg.norm(derivative(angular_velocity, 2), axis=1)
    joint = np.max(np.abs(derivative(joints_deg, 3)), axis=1)
    return linear, angular, joint


def measured_clock(joints, poses):
    xyz, angular_velocity, joints_deg = clock_dynamics(joints,poses)
    linear, angular, joint = clock_jerk(xyz,angular_velocity,joints_deg)
    jerk = {name: percentiles(data[3:-3]) for name, data in zip(JERK_KEYS, (linear, angular, joint))}
    summary = dict(
        duration_s=(len(joints) - 1) * PERIOD,
        peak_tcp_step_speed_mm_s=float(np.linalg.norm(np.diff(xyz, axis=0), axis=1).max() / PERIOD),
        peak_joint_step_speed_deg_s=(np.abs(np.diff(joints_deg, axis=0)).max(axis=0) / PERIOD).tolist(),
        peak_sampled_joint_acceleration_deg_s2=np.abs(derivative(joints_deg, 2)).max(axis=0).tolist(),
        jerk=jerk,
    )
    channels = (linear, np.interp(np.arange(len(joints)), np.arange(len(angular)) + .5, angular), joint)
    return summary, np.column_stack(channels)


def bandlimited_clock_jerk(joints, poses, filters):
    signals = clock_dynamics(joints,poses)
    bounds, curves = {}, []
    for frequency, sos in filters.items():
        linear, angular, joint = clock_jerk(*(sosfiltfilt(sos,s,axis=0) for s in signals))
        bounds[frequency] = np.array([np.percentile(v[3:-3],95) for v in (linear,angular,joint)])
        angular = np.interp(np.arange(len(linear)),np.arange(len(angular))+.5,angular)
        curves.append(np.column_stack((linear,angular,joint)))
    return bounds, np.array(curves)


def jerk_band_filters():
    return {hz:butter(4,hz,fs=1/PERIOD,output='sos') for hz in RETIME_JERK_BANDS_HZ}


def band_jerk_ratios(scores, budgets):
    return {hz:(values/np.maximum(1e-8,budgets[hz])).tolist() for hz,values in scores.items()}


def clock_bounds(joints, poses, joint_speed, tcp_speed, joint_acceleration):
    # Convert local speed and acceleration ratios to minimum seconds per old second.
    velocities = np.abs(derivative(np.rad2deg(joints), 1)) / joint_speed
    accelerations = np.abs(derivative(np.rad2deg(joints), 2)) / joint_acceleration
    linear = np.linalg.norm(derivative(poses[:, :3, 3] * 1000., 1), axis=1) / tcp_speed
    return np.maximum.reduce((velocities.max(axis=1), np.sqrt(accelerations.max(axis=1)), linear))


def warp(old_clock, demand, blend, smoothing_s, terminal_s, minimum_scale=.63, fixed_prefix_s=.30):
    """Integrate a smoothed positive time scale while holding both clock ends fixed."""
    per_tick = maximum_filter1d(demand, size=2 * round(smoothing_s / PERIOD) + 1, mode='nearest')
    scale = gaussian_filter1d(np.clip(per_tick, minimum_scale, 1.32), smoothing_s / PERIOD, mode='nearest')
    # Actual release dwell is separate from the source phase assigned to the final 50 ms.
    distance_from_fixed = np.minimum(old_clock - fixed_prefix_s, old_clock[-1] - terminal_s - old_clock)
    fraction = np.clip(distance_from_fixed / .45, 0., 1.)
    taper = fraction**2 * (3. - 2. * fraction)
    scale = 1. + blend * taper * (scale - 1.)
    intervals = (scale[1:] + scale[:-1]) * (.5 * PERIOD)
    weights = (taper[1:] + taper[:-1]) * .5
    duration = intervals.sum()
    tick_count = round(float(duration) / PERIOD)
    if tick_count >= len(old_clock) - 1 or weights.sum() == 0.:
        return None
    intervals += weights * ((tick_count * PERIOD - duration) / weights.sum())
    if np.any(intervals <= 0.):
        return None
    return PchipInterpolator(np.r_[0., np.cumsum(intervals)], old_clock)(np.linspace(0., intervals.sum(), tick_count + 1))


def local_limits(record, model, limits, baseline):
    tcp = record.get('planned_tcp_speed_mm_s', baseline['peak_tcp_step_speed_mm_s'])
    joints = record.get('planned_joint_speed_deg_s', baseline['peak_joint_step_speed_deg_s'])
    tcp = min(limits.tcp_speed_mm_s, model.linear_speed * 1000., tcp)
    joints = np.minimum.reduce((np.rad2deg(model.joint_speed), np.full(7, limits.joint_speed_deg_s), joints))
    return tcp, joints


def quality_ratios(summary, baseline, tcp_speed, joint_speed, joint_acc):
    jerk = max(summary['jerk'][key][stat] / max(baseline['jerk'][key][stat], 1e-8)
               for key in JERK_KEYS for stat in ('p95','max'))
    speed = max(summary['peak_tcp_step_speed_mm_s'] / tcp_speed,
                max(np.asarray(summary['peak_joint_step_speed_deg_s']) / joint_speed))
    acceleration = max(np.asarray(summary['peak_sampled_joint_acceleration_deg_s2']) / joint_acc)
    return jerk, speed, acceleration


def repeated_terminal_ticks(joints):
    # Match the NERO SDK MOVE_J fields after the normal joint-range check.
    payload = np.rint(joints * (180. / np.pi) * 1000.)
    different = np.flatnonzero(np.any(payload != payload[-1], axis=1))
    return len(joints) - int(different[-1]) - 2 if len(different) else 0


def fixed_phase_source(path, folder, plan, split, phase):
    candidate = read(path)
    q = np.asarray(candidate['q_rad'])
    original = np.asarray(plan['q_rad'])
    if (candidate.get('method')!='fixed-phase-smoothing' or candidate['channel']!=plan['channel']
            or Path(candidate['original_qualification']).resolve()!=folder.resolve()
            or candidate['original_qualification_sha256']!=sha256(folder/'qualification.json')
            or candidate['action_start_tick']!=split or candidate['period_s']!=PERIOD
            or not np.array_equal(phase,candidate['input_phase_s']) or q.shape!=original.shape
            or not np.array_equal(q[:split+4],original[:split+4]) or not np.array_equal(q[-4:],original[-4:])):
        raise ValueError('smoothing source must match the frozen qualification, entry, and fixed phases')
    return q[split:]


def retained_jerk_budget(reference, smoothed):
    return {key:float(np.sqrt(reference['jerk'][key]['p95']*smoothed['jerk'][key]['p95'])) for key in JERK_KEYS}


def compare(folder, output, compact_terminal, terminal_only, smoothing_source=None, *, preserve_smoothed_bands=False):
    plan, record, phase = qualified_clock(folder)
    timeline = read(folder/'test_timeline.json')
    clip = record['clip']
    limits = Limits(**plan['limits'])
    experiment = read(Path(plan['source_experiment'])/'experiment.json')
    model = configured_model(experiment['device_manifest'][plan['channel']])
    if plan['certified_adjacent_clearance']:
        model.certify_adjacent_clearance()
    anchor = np.asarray(plan['start_q_rad'])
    split = record['test_start_tick']
    initial = np.asarray(plan['q_rad'][:split])
    old = np.asarray(plan['q_rad'][split:])
    old_pose = phase_poses(model, old)
    raw_phase = np.asarray(timeline['raw_phase_s'])
    reference = [model.pin.SE3(value[:3,:3], value[:3,3]) for value in np.asarray(timeline['raw_target_tcp'])]
    baseline, old_jerk = measured_clock(old, old_pose)
    baseline['tracking'] = scheduled_error(model,dict(joint_rad=old,phase_s=phase),reference,raw_phase)
    baseline['terminal_50ms_s'] = terminal_replay_duration(phase, PERIOD)
    baseline['identical_terminal_intervals'] = repeated_terminal_ticks(old)
    source_info = None
    band_budget, band_curves = {}, None
    jerk_budget = {key:baseline['jerk'][key]['p95'] for key in JERK_KEYS}
    if smoothing_source is not None:
        old = fixed_phase_source(smoothing_source,folder,plan,split,phase)
        old_pose = phase_poses(model,old)
        smoothed, old_jerk = measured_clock(old,old_pose)
        jerk_budget = retained_jerk_budget(baseline,smoothed)
        source_info = dict(path=str(smoothing_source.resolve()),sha256=sha256(smoothing_source))
        if preserve_smoothed_bands:
            filters = jerk_band_filters()
            band_budget, band_curves = bandlimited_clock_jerk(old,old_pose,filters)
            source_info['preserve_jerk_bands_hz'] = list(filters)
    tcp_speed, joint_speed = local_limits(record, model, limits, baseline)
    joint_acc = np.rad2deg(model.joint_acc)
    speed_floor = clock_bounds(old, old_pose, joint_speed, tcp_speed, joint_acc)
    p95 = np.array([jerk_budget[key] for key in JERK_KEYS])
    peak = np.array([baseline['jerk'][key]['max'] for key in JERK_KEYS])
    old_clock = np.arange(len(old)) * PERIOD
    shape = PchipInterpolator(old_clock, old, axis=0)
    compact = terminal_only or (compact_terminal and baseline['terminal_50ms_s']>2.)
    terminal_s = .12 if compact else baseline['terminal_50ms_s'] + .25
    prefix_s = old_clock[-1]-baseline['terminal_50ms_s'] if terminal_only and compact else .30
    terminal_weights = np.clip((phase - phase[-1] + .02) / .015, 0., 1.)
    minimum_scale = .63 - .46 * terminal_weights if compact else .63
    fixed_count = np.searchsorted(old_clock,prefix_s,side='right')
    reports, accepted = [], []
    blends = (.05,.10,.20,.40,.65,.90) if band_budget else (.20,.40,.65,.90)
    if compact:
        blends += (1.,)
    for smoothing in (.16, .35, .65):
        for jerk_quantile in ((.85,1.,1.5,2.5,4.) if band_budget else (1.5,2.5,4.)):
            jerk_demand = np.cbrt((old_jerk / np.maximum(1e-8, np.minimum(p95 * jerk_quantile, peak))).max(axis=1))
            if band_budget:
                band_guidance = np.maximum(1e-8,np.array(list(band_budget.values()))*jerk_quantile)
                band_demand = np.cbrt((band_curves/band_guidance[:,None,:]).max(axis=(0,2)))
                jerk_demand = np.maximum(jerk_demand,band_demand)
            base = np.maximum(speed_floor, jerk_demand)
            for blend in blends:
                time = warp(old_clock, base, blend, smoothing, terminal_s, minimum_scale,prefix_s)
                if time is None:
                    continue
                time[:fixed_count] = old_clock[:fixed_count]
                time[-1] = old_clock[-1]
                q = shape(time)
                q[:fixed_count], q[-1] = old[:fixed_count], old[-1]
                duplicate = repeated_terminal_ticks(q) if compact else 0
                if duplicate:
                    q, time = q[:-duplicate], time[:-duplicate]
                    q[-1], time[-1] = old[-1], old_clock[-1]
                pose = phase_poses(model, q)
                summary, _ = measured_clock(q, pose)
                new_phase = np.interp(time, old_clock, phase)
                summary['terminal_50ms_s'] = terminal_replay_duration(new_phase, PERIOD)
                jerk_ratio, speed_ratio, acc_ratio = quality_ratios(summary,baseline,tcp_speed,joint_speed,joint_acc)
                result = dict(smoothing_s=smoothing, jerk_guidance_multiple=jerk_quantile,
                              blend=blend, worst_jerk_ratio=jerk_ratio, peak_speed_ratio=speed_ratio,
                              peak_sampled_acceleration_ratio=acc_ratio,
                              omitted_identical_terminal_intervals=duplicate, **summary)
                reports.append(result)
                if band_budget:
                    band_scores, _ = bandlimited_clock_jerk(q,pose,filters)
                    ratios = band_jerk_ratios(band_scores,band_budget)
                    result['smoothed_band_p95_ratios'] = ratios
                    if any(max(values)>1.001 for values in ratios.values()):
                        continue
                if (jerk_ratio <= 1.001 and speed_ratio <= 1. and acc_ratio <= 1.
                        and (source_info is None or all(summary['jerk'][key]['p95']<=1.001*jerk_budget[key]
                                                        for key in JERK_KEYS))
                        and summary['terminal_50ms_s'] <= baseline['terminal_50ms_s'] + PERIOD):
                    accepted.append((result, q, new_phase))
    corridor = Corridor(model, anchor, limits, joint_stop_deg=plan.get('joint_excursion_stop_deg'))
    chosen = None
    for result, q, new_phase in sorted(accepted,key=lambda row:row[0]['duration_s']):
        metrics = scheduled_error(model,dict(joint_rad=q,phase_s=new_phase),reference,raw_phase)
        result['tracking'] = metrics
        if any(metrics[key]>baseline['tracking'][key]+tol for key,tol in TRACKING_TOLERANCE):
            result['rejection'] = 'phase-aligned tracking'
            continue
        try:
            for before, after in zip(q, q[1:]):
                corridor.step(before, after, PERIOD)
                corridor.path(after, before)
        except (ResearchRejected,MotionRejected) as error:
            result['rejection'] = str(error)
            continue
        result['phase_aligned_tracking_passed'] = True
        chosen = result
        document(output/f'{clip}_candidate.json',
                 dict(clip=clip, channel=plan['channel'], original_qualification=str(folder.resolve()),
                      original_qualification_sha256=sha256(folder/'qualification.json'),
                      action_start_tick=len(initial), q_rad=np.vstack((initial,q)).tolist(),
                      input_phase_s=new_phase.tolist(), period_s=PERIOD, analysis_only=True,
                      **({'retimed_smoothing_source':source_info} if source_info else {})))
        break
    return dict(clip=clip, channel=plan['channel'], qualification=str(folder.resolve()), baseline=baseline,
                tcp_speed_mm_s=float(tcp_speed), joint_speed_deg_s=joint_speed.tolist(), evaluations=reports,
                compact_terminal=compact, fixed_prefix_s=float(prefix_s), selected=chosen,
                **({'retimed_smoothing_source':source_info,'retained_p95_jerk_budget':jerk_budget} if source_info else {}),
                **({'smoothed_band_p95_budgets':{hz:dict(zip(JERK_KEYS,values.tolist()))
                                                 for hz,values in band_budget.items()}} if band_budget else {}))


def compare_fixed_phase(folder, output, *, preserve_bands=False):
    plan, record, phase = qualified_clock(folder)
    timeline = read(folder/'test_timeline.json')
    origin = np.asarray(plan['start_q_rad'])
    clip, channel, split = record['clip'], plan['channel'], record['test_start_tick']
    waypoints = np.asarray(plan['q_rad'])
    old = waypoints[split:]
    limits = Limits(**plan['limits'])
    model = configured_model(read(Path(plan['source_experiment'])/'experiment.json')['device_manifest'][channel])
    if plan['certified_adjacent_clearance'] and not model.certify_adjacent_clearance():
        raise ValueError('adjacent link certificate unavailable')
    corridor = Corridor(model,origin,limits,joint_stop_deg=plan.get('joint_excursion_stop_deg'))
    lower = np.maximum(model.lower+JOINT_MARGIN_RAD,origin-corridor.joint_stop_rad)
    upper = np.minimum(model.upper-JOINT_MARGIN_RAD,origin+corridor.joint_stop_rad)
    raw_phase = np.asarray(timeline['raw_phase_s'])
    reference = [model.pin.SE3(value[:3,:3],value[:3,3]) for value in np.asarray(timeline['raw_target_tcp'])]
    old_pose = phase_poses(model,old)
    baseline, _ = measured_clock(old,old_pose)
    filters = jerk_band_filters() if preserve_bands else None
    band_budget, _ = bandlimited_clock_jerk(old,old_pose,filters) if filters else (None,None)
    baseline['tracking'] = scheduled_error(model,dict(joint_rad=old,phase_s=phase),reference,raw_phase)
    tcp_speed, joint_speed = local_limits(record,model,limits,baseline)
    joint_acceleration = np.rad2deg(model.joint_acc)
    step_use = np.maximum(np.linalg.norm(np.diff(old_pose[:,:3,3],axis=0),axis=1)*1000./(PERIOD*tcp_speed),
                          np.max(np.abs(np.rad2deg(np.diff(old,axis=0)))/(PERIOD*joint_speed),axis=1))
    fast_samples = maximum_filter1d(np.r_[step_use,0.]>=.99,size=9,mode='constant')
    evaluations, admissible = [], []
    peak_limits = np.array([baseline['jerk'][key]['max'] for key in JERK_KEYS])

    def assess(penalty, mask, *, refit=False):
        trial = smooth_joint_positions(old,penalty,hold_boundary=False,fixed_edges=4,fixed_samples=mask)
        interior = trial[4:-4]
        limit_samples = np.count_nonzero(np.any((interior<lower)|(interior>upper),axis=1))
        np.clip(interior,lower,upper,out=interior)
        pose = phase_poses(model,trial)
        summary, jerk = measured_clock(trial,pose)
        summary['tracking'] = scheduled_error(model,dict(joint_rad=trial,phase_s=phase),reference,raw_phase)
        jerk_ratio,speed_ratio,acc_ratio = quality_ratios(summary,baseline,tcp_speed,joint_speed,joint_acceleration)
        score = max(summary['jerk'][key]['p95']/max(baseline['jerk'][key]['p95'],1e-8) for key in JERK_KEYS)
        row = dict(penalty=penalty,joint_box_projected_samples=int(limit_samples),
                   preserved_fast_samples=0 if mask is None or refit else int(mask.sum()),
                   refit_retained_samples=int(mask.sum()) if refit else 0,
                   worst_p95_jerk_ratio=score,worst_jerk_ratio=jerk_ratio,
                   peak_speed_ratio=speed_ratio,peak_sampled_acceleration_ratio=acc_ratio,**summary)
        evaluations.append(row)
        if band_budget is not None:
            bands,_ = bandlimited_clock_jerk(trial,pose,filters)
            row['band_p95_ratios'] = band_jerk_ratios(bands,band_budget)
        if score>=.98 or jerk_ratio>1.001 or speed_ratio>1. or acc_ratio>1.:
            row['rejection'] = 'jerk, speed or acceleration'
        elif any(summary['tracking'][key]>baseline['tracking'][key]+tol for key,tol in TRACKING_TOLERANCE):
            row['rejection'] = 'phase-aligned tracking'
        elif band_budget is not None and not band_budgets_met(row['band_p95_ratios']):
            row['rejection'] = 'multi-band jerk budget'
        else:
            admissible.append((score,row,trial))
        return row, jerk

    penalties = (8.,64.,512.,4096.,32768.,262144.)
    options = ((penalty, mask) for mask in (None, fast_samples) for penalty in penalties)
    refits = []
    for penalty, mask in options:
        trial, jerk = assess(penalty,mask)
        if mask is None and trial['worst_p95_jerk_ratio']<.98 and trial['worst_jerk_ratio']>1.001:
            # Some paths are already smooth around a hard limit. Hold their
            # original shape near any new peak and smooth the rest again.
            peaks = np.any(jerk>peak_limits*1.001,axis=1)
            peaks[:3] = peaks[-3:] = False
            refits.append((penalty,peaks))
    if not admissible:
        for penalty, peaks in refits:
            for width in (13,25,51):
                retained = maximum_filter1d(peaks,size=width,mode='constant') | fast_samples
                assess(penalty,retained,refit=True)
    choice = None
    for _, row, trial in sorted(admissible,key=lambda item:item[0]):
        try:
            for before,after in zip(trial,trial[1:]):
                corridor.step(before,after,PERIOD)
                corridor.path(after,before)
        except (ResearchRejected,MotionRejected) as error:
            row['rejection'] = str(error)
            continue
        candidate = dict(
            clip=clip,channel=channel,original_qualification=str(folder.resolve()),
            original_qualification_sha256=sha256(folder/'qualification.json'),action_start_tick=split,
            q_rad=np.vstack((waypoints[:split],trial)).tolist(),input_phase_s=phase.tolist(),period_s=PERIOD,
            analysis_only=True,method='fixed-phase-smoothing',penalty=row['penalty'])
        if filters is not None:
            candidate['preserve_jerk_bands_hz'] = list(filters)
        document(output/f'{clip}_candidate.json',candidate)
        choice = row
        break
    return dict(clip=clip,channel=channel,qualification=str(folder.resolve()),baseline=baseline,
                evaluations=evaluations,selected=choice)


def tracking_peak_correction(model, q, desired, response_threshold_mm, *, locked_axes=None):
    """Compute damped world-frame position corrections with a zero rotation request."""
    error = desired-phase_poses(model,q)[:,:3,3]
    norm_mm = np.linalg.norm(error,axis=1)*1000.
    weight = np.clip(norm_mm/response_threshold_mm-1.,0.,1.)
    correction = np.zeros_like(q)
    free = np.ones(q.shape[1],dtype=bool) if locked_axes is None else ~locked_axes
    regularization = .025**2*np.eye(np.count_nonzero(free))
    for index in np.flatnonzero(weight):
        jac = model.pin.computeFrameJacobian(model.model,model.data,q[index],model.frame,
                                            model.pin.ReferenceFrame.LOCAL_WORLD_ALIGNED)[:,free]
        jac[3:] *= .14
        target = np.r_[error[index]*weight[index],np.zeros(3)]
        correction[index,free] = np.linalg.solve(jac.T@jac+regularization,jac.T@target)
    return correction


def tracking_edge_taper(samples, width_s):
    index = np.arange(samples)
    phase = np.clip(np.minimum(index-3,samples-4-index)*PERIOD/width_s,0.,1.)
    return phase**3*(10.+phase*(-15.+6.*phase))


def band_budgets_met(ratios):
    return all(max(values)<=1.001 for values in ratios.values())


def refine_fixed_phase(folder, output):
    plan,record,phase = qualified_clock(folder)
    source = read(Path(plan['source_experiment'])/'experiment.json')['device_manifest']
    clip,channel,split = record['clip'],plan['channel'],record['test_start_tick']
    model = configured_model(source[channel])
    start = np.asarray(plan['start_q_rad'])
    whole = np.asarray(plan['q_rad'])
    q = whole[split:]
    timeline = read(folder/'test_timeline.json')
    raw_phase = np.asarray(timeline['raw_phase_s'])
    raw_pose = np.asarray(timeline['raw_target_tcp'])
    reference = [model.pin.SE3(target[:3,:3],target[:3,3]) for target in raw_pose]
    desired = np.column_stack([np.interp(phase,raw_phase,axis) for axis in raw_pose[:,:3,3].T])
    threshold_mm = 3.5
    limits = Limits(**plan['limits'])
    corridor = Corridor(model,start,limits,joint_stop_deg=plan.get('joint_excursion_stop_deg'))
    lower = np.maximum(model.lower+JOINT_MARGIN_RAD,start-corridor.joint_stop_rad)
    upper = np.minimum(model.upper-JOINT_MARGIN_RAD,start+corridor.joint_stop_rad)
    near_limit = ((q-lower<.0001) | (upper-q<.0001)).any(axis=0)
    corrections = [(np.zeros(q.shape[1],dtype=bool),tracking_peak_correction(model,q,desired,threshold_mm))]
    if near_limit.any() and not near_limit.all():
        corrections.append((near_limit,tracking_peak_correction(model,q,desired,threshold_mm,locked_axes=near_limit)))
    baseline_pose = phase_poses(model,q)
    baseline,_ = measured_clock(q,baseline_pose)
    baseline['tracking'] = scheduled_error(model,dict(joint_rad=q,phase_s=phase),reference,raw_phase)
    filters = jerk_band_filters()
    budget,_ = bandlimited_clock_jerk(q,baseline_pose,filters)
    tcp_speed,joint_speed = local_limits(record,model,limits,baseline)
    acceleration = np.rad2deg(model.joint_acc)
    up = load_site_rotation(channel)[:,1]
    envelope = MeshEnvelope(model,start,up,record['mesh_reserved_limit_mm'])
    evaluations,accepted = [],[]
    taper = tracking_edge_taper(len(q),.60)
    for (locked,raw_correction),width in product(corrections,(.32,.55,.85,1.2)):
        correction = gaussian_filter1d(raw_correction,width/PERIOD,axis=0)*taper[:,None]
        modified = np.flatnonzero(np.any(correction,axis=1))
        if not len(modified):
            continue
        for fraction in (.08,.16,.20,.22,.24,.35):
            candidate = q+fraction*correction
            pose = phase_poses(model,candidate)
            summary,_ = measured_clock(candidate,pose)
            summary['tracking'] = scheduled_error(model,dict(joint_rad=candidate,phase_s=phase),reference,raw_phase)
            scores,_ = bandlimited_clock_jerk(candidate,pose,filters)
            ratios = band_jerk_ratios(scores,budget)
            jerk,speed,accel = quality_ratios(summary,baseline,tcp_speed,joint_speed,acceleration)
            peak = summary['tracking']['position_peak_error_mm']
            row = dict(correction_width_s=width,correction_fraction=fraction,
                       locked_axes=(np.flatnonzero(locked)+1).tolist(),peak_jerk_ratio=jerk,
                       peak_speed_ratio=speed,peak_acceleration_ratio=accel,band_p95_ratios=ratios,**summary)
            evaluations.append(row)
            if (peak>=baseline['tracking']['position_peak_error_mm']-.1 or not band_budgets_met(ratios)
                    or jerk>1.001 or speed>1. or accel>1.
                    or any(summary['tracking'][key]>baseline['tracking'][key]+tol for key,tol in TRACKING_TOLERANCE)):
                row['rejection'] = 'tracking, smoothness or speed budget'
                continue
            sweep = np.max([envelope.displacement_mm(candidate[index]) for index in modified],axis=0)
            row['modified_sample_sweep_mm'] = dict(zip(SWEEP_DIRECTIONS,sweep.tolist()))
            if np.any(sweep>envelope.limits_mm):
                row['rejection'] = 'reserved sweep'
                continue
            accepted.append((peak,row,np.vstack((whole[:split],candidate))))

    if plan['certified_adjacent_clearance'] and not model.certify_adjacent_clearance():
        raise ValueError('adjacent link certificate unavailable')
    choice = None
    for _,row,candidate in sorted(accepted,key=lambda item:item[0]):
        try:
            for before,after in zip(candidate,candidate[1:]):
                corridor.step(before,after,PERIOD)
        except (ResearchRejected,MotionRejected) as error:
            row['rejection'] = str(error)
            continue
        bounds = geometry_bounds(model,model.geom,candidate,up=up,mesh_vertices=True)
        sweep = {name:max(mesh[name+'_bound_mm'] for mesh in bounds) for name in SWEEP_DIRECTIONS}
        row['continuous_sweep_mm'] = sweep
        if any(sweep[name]>record['mesh_reserved_limit_mm'][name] for name in SWEEP_DIRECTIONS):
            row['rejection'] = 'between-sample reserved sweep'
            continue
        document(output/f'{clip}_candidate.json',dict(
            clip=clip,channel=channel,original_qualification=str(folder.resolve()),
            original_qualification_sha256=sha256(folder/'qualification.json'),action_start_tick=split,
            q_rad=candidate.tolist(),input_phase_s=phase.tolist(),period_s=PERIOD,
            analysis_only=True,method='fixed-phase-tracking-refinement'))
        choice = row
        break
    return dict(clip=clip,channel=channel,qualification=str(folder.resolve()),baseline=baseline,
                correction_threshold_mm=threshold_mm,evaluations=evaluations,selected=choice)


def physical_waypoints(entry, original):
    events = Path(entry['events']).resolve()
    run = events.parent.parent
    executed = read(run/'result.json')
    batch_dir = Path(executed['batch'])
    batch, digest = load_batch(batch_dir)
    manifest = read(events.with_name('manifest.json'))
    used = Path(manifest['research_plan']).resolve()
    if (not entry['return_verified'] or not executed['completed'] or not executed['execute']
            or not manifest['research_return_verified'] or digest!=executed['batch_sha256']
            or used not in {(batch_dir/item['file']).resolve() for item in batch['plans']}
            or read(used)['q_rad']!=original['q_rad']):
        raise ValueError('encoder replay requires the matching completed physical round')
    rows = {leg:[] for leg in ('test','return')}
    for event in read_rows(events):
        if event['event']=='research_waypoint' and event['sent_ns'] is not None and event['phase'] in rows:
            rows[event['phase']].append(event)
    for leg, q in (('test',original['q_rad']),('return',original['q_rad'][::-1])):
        if [row['q_target'] for row in rows[leg]]!=q:
            raise ValueError(f'physical {leg} targets differ from the qualification')
    return rows


def screen(candidate_file, physical_index, output):
    record = read(candidate_file)
    refined = record.get('method')=='fixed-phase-tracking-refinement'
    fixed_phase = refined or record.get('method')=='fixed-phase-smoothing'
    original = Path(record['original_qualification'])
    plan, certificate, old_phase = qualified_clock(original)
    if (sha256(original/'qualification.json')!=record['original_qualification_sha256']
            or record['channel']!=plan['channel'] or record['clip']!=certificate['clip']
            or record['period_s']!=PERIOD or record['action_start_tick']!=certificate['test_start_tick']):
        raise ValueError('candidate does not match its original qualification')
    channel, clip, peer_channel = plan['channel'], certificate['clip'], certificate['peer_channel']
    experiment = read(Path(plan['source_experiment'])/'experiment.json')['device_manifest']
    model, peer = (configured_model(experiment[arm]) for arm in (channel,peer_channel))
    if not model.certify_adjacent_clearance():
        raise ValueError('adjacent link certificate unavailable')
    active_hold, peer_hold = (current_hold(arm) for arm in (channel,peer_channel))
    start, old = np.asarray(plan['start_q_rad']), np.asarray(plan['q_rad'])
    held, peer_q = (np.asarray(read(path/'manifest.json')['final_hold_joints_rad'])
                    for path in (active_hold,peer_hold))
    if (np.max(np.abs(held-start))>START_TOL_RAD
            or np.linalg.norm(model.pose(held).translation-model.pose(start).translation)>START_TOL_M
            or np.max(np.abs(peer_q-certificate['peer_q_rad']))>START_TOL_RAD):
        raise ValueError('current HOLD archives differ from the validated start')
    q, phase = np.asarray(record['q_rad']), np.asarray(record['input_phase_s'])
    split = certificate['test_start_tick']
    if fixed_phase and (not np.array_equal(phase,old_phase) or len(q)!=len(old)
                        or not np.array_equal(q[:split+4],old[:split+4])
                        or not np.array_equal(q[-4:],old[-4:])):
        raise ValueError('fixed-phase smoothing must preserve all phases and four samples at both action ends')
    if (not np.array_equal(q[:split+1],old[:split+1]) or not np.array_equal(q[-1],old[-1])
            or len(q)!=split+len(phase) or (not fixed_phase and np.any(np.diff(phase)<=0.))
            or not np.array_equal(phase[[0,-1]],old_phase[[0,-1]])):
        raise ValueError('candidate changes the entry, endpoint or full source phase')
    limits = Limits(**plan['limits'])
    original_timeline = read(original/'test_timeline.json')
    raw_phase = np.asarray(original_timeline['raw_phase_s'])
    raw_target = np.asarray(original_timeline['raw_target_tcp'])
    fit = [model.pin.SE3(target[:3,:3],target[:3,3]) for target in raw_target]
    retimed_poses = phase_poses(model,q[split:])
    summary, _ = measured_clock(q[split:],retimed_poses)
    baseline, _ = measured_clock(old[split:],phase_poses(model,old[split:]))
    smoothing_source = record.get('retimed_smoothing_source')
    if smoothing_source:
        source = Path(smoothing_source['path'])
        if sha256(source)!=smoothing_source['sha256']:
            raise ValueError('smoothing source changed since the local clock comparison')
        smoothed = fixed_phase_source(source,original,plan,split,old_phase)
        smoothed_poses = phase_poses(model,smoothed)
        smoothed_summary,_ = measured_clock(smoothed,smoothed_poses)
        retained = retained_jerk_budget(baseline,smoothed_summary)
        if any(summary['jerk'][key]['p95']>1.001*retained[key] for key in JERK_KEYS):
            raise ValueError('retiming does not preserve its fixed-phase jerk improvement budget')
        if 'preserve_jerk_bands_hz' in smoothing_source:
            filters = jerk_band_filters()
            if smoothing_source['preserve_jerk_bands_hz']!=list(filters):
                raise ValueError('unexpected fixed-phase jerk analysis frequencies')
            budgets,_ = bandlimited_clock_jerk(smoothed,smoothed_poses,filters)
            scores,_ = bandlimited_clock_jerk(q[split:],retimed_poses,filters)
            ratios = band_jerk_ratios(scores,budgets)
            if any(max(values)>1.001 for values in ratios.values()):
                raise ValueError('retiming does not preserve fixed-phase jerk across its analysis bands')
            summary['smoothed_band_p95_ratios'] = ratios
    summary['tracking'] = scheduled_error(model,dict(joint_rad=q[split:],phase_s=phase),fit,raw_phase)
    old_tracking = scheduled_error(model,dict(joint_rad=old[split:],phase_s=old_phase),fit,raw_phase)
    if refined or 'preserve_jerk_bands_hz' in record:
        filters = jerk_band_filters()
        if record.get('preserve_jerk_bands_hz',list(filters))!=list(filters):
            raise ValueError('unexpected fixed-phase jerk analysis frequencies')
        old_bands,_ = bandlimited_clock_jerk(old[split:],phase_poses(model,old[split:]),filters)
        new_bands,_ = bandlimited_clock_jerk(q[split:],retimed_poses,filters)
        ratios = band_jerk_ratios(new_bands,old_bands)
        if not band_budgets_met(ratios):
            raise ValueError('fixed-phase candidate exceeded its original jerk band budgets')
        summary['smoothed_band_p95_ratios'] = ratios
    summary['terminal_50ms_s'] = terminal_replay_duration(phase,PERIOD)
    tcp_speed, joint_speed = local_limits(certificate,model,limits,baseline)
    jerk_ratio, speed_ratio, acc_ratio = quality_ratios(summary,baseline,tcp_speed,joint_speed,np.rad2deg(model.joint_acc))
    p95_ratio = max(summary['jerk'][key]['p95']/max(baseline['jerk'][key]['p95'],1e-8) for key in JERK_KEYS)
    improvement = p95_ratio<.98 if fixed_phase else summary['duration_s']<baseline['duration_s']
    if refined:
        improvement = summary['tracking']['position_peak_error_mm']<old_tracking['position_peak_error_mm']-.1
    if (not improvement or jerk_ratio>1.001 or speed_ratio>1. or acc_ratio>1.
            or summary['terminal_50ms_s']>terminal_replay_duration(old_phase,PERIOD)+PERIOD
            or any(summary['tracking'][key]>old_tracking[key]+tol for key,tol in TRACKING_TOLERANCE)):
        raise ValueError('candidate did not reproduce the timing and tracking screen')
    corridor = Corridor(model,start,limits,joint_stop_deg=plan.get('joint_excursion_stop_deg'))
    for before,after in zip(q,q[1:]):
        corridor.step(before,after,PERIOD)
        corridor.path(after,before)
    up = load_site_rotation(channel)[:,1]
    meshes = geometry_bounds(model,model.geom,q,up=up,mesh_vertices=True)
    sweep = {axis:max(mesh[axis+'_bound_mm'] for mesh in meshes) for axis in SWEEP_DIRECTIONS}
    mounts = {arm:model.pin.SE3(value[:3,:3],value[:3,3]) for arm,value in installed_mounts().items()}
    clearance = peer_distance(model,mounts[channel],q,meshes,peer,mounts[peer_channel],peer_q)
    if (any(sweep[axis]>certificate['mesh_reserved_limit_mm'][axis] for axis in SWEEP_DIRECTIONS)
            or clearance['minimum_clearance_lower_mm']<=0.):
        raise ValueError('retimed route did not pass the reserved mesh clearance')
    entry, = [row for row in read(physical_index)['clips'] if row['clip']==clip and row['channel']==channel]
    observed = physical_waypoints(entry,plan)
    candidate = 'fixed-phase-smoothing' if fixed_phase else 'local-clock'
    chosen = dict(plan,q_rad=q.tolist(),stationary_peer_q_rad=peer_q.tolist(),retained_ticks=len(q),
                  candidate=f'{clip.lower()}-{candidate}-preview',zero_motion_only=True)
    if not fixed_phase:
        source_indices = np.clip(np.searchsorted(old_phase,phase,side='right')-1,0,len(old_phase)-1)
        chosen['quest_sequences'] = plan['quest_sequences'][:split] + np.asarray(plan['quest_sequences'][split:])[source_indices].tolist()
    pacing = measured_pacing_stress(model,chosen,observed,split)
    envelope = MeshEnvelope(model,start,up,certificate['mesh_stop_mm'])
    residuals = {}
    for leg,items in observed.items():
        measured = np.asarray([row['q_observed'] for row in items])
        aligned = measured if leg=='test' else measured[::-1]
        residual = aligned-old
        if not fixed_phase:
            residual = transfer_joint_error(residual,split,split,old_phase,phase)
        adjusted = q + residual
        sweeps = np.asarray([envelope.displacement_mm(target) for target in adjusted])
        lead = np.max(np.abs(q-adjusted) / (2*PERIOD*model.joint_speed),axis=1)
        residuals[leg] = dict(
            peak_mm=dict(zip(SWEEP_DIRECTIONS,sweeps.max(axis=0).tolist())),
            mesh_exceedances=int(np.any(sweeps>envelope.limits_mm,axis=1).sum()),
            peak_encoder_lead_ratio=float(lead.max()), lead_exceedances=int((lead>1.).sum()),
        )
    timing_passed = all(not row['points_over_deadline'] for leg in ('test','return')
                        for row in pacing[leg]['recorded_cost_sequence'])
    rebased = None
    if fixed_phase and not timing_passed:
        rebased = recorded_rebase_stress(model,chosen,plan,observed)
        timing_passed = all(not row['points_over_deadline'] for leg in ('test','return')
                            for row in rebased[leg]['recorded_cost_sequence'])
    passed = timing_passed and all(not row['mesh_exceedances'] and not row['lead_exceedances']
                                   for row in residuals.values())
    output.mkdir(parents=True,exist_ok=False)
    document(output/'screen.json',dict(
        clip=clip, channel=channel, candidate=str(candidate_file.resolve()), candidate_sha256=sha256(candidate_file),
        original=str(original.resolve()), physical_events=entry['events'],
        active_hold=str(active_hold), peer_hold=str(peer_hold), entire_arm_sweep_mm=sweep,
        peer_clearance=clearance, residual_stress=residuals, measured_pacing_stress=pacing,
        rebased_pacing_stress=rebased,
        passed=passed, waypoints_per_leg=len(q), motor_output=False,
        residual_method='Transfer physical per-phase joint residuals and replay recorded timing costs independently. '
                        'This is a static stress comparison on archived feedback.',
    ))
    if not passed:
        raise ValueError('retimed route exceeded feedback or observed timing stress checks')

    comparison = dict(same_limits=plan['limits'], archived_feedback_check_sha256=sha256(output/'screen.json'),
                      original_qualification_sha256=sha256(original/'qualification.json'))
    test_mode = ('fixed-phase-tracking-physical-residual-screened' if refined
                 else 'fixed-phase-smoothing-physical-residual-screened' if fixed_phase
                 else 'local-retiming-physical-residual-screened')
    summary.update(tcp_jerk_mm_s3=summary['jerk']['tcp_linear_mm_s3'],
                   tcp_angular_jerk_deg_s3=summary['jerk']['tcp_angular_deg_s3'],
                   joint_jerk_deg_s3=summary['jerk']['joint_max_deg_s3'])
    new_certificate = dict(certificate, whole_tick_count=len(q), mesh_bound_mm=sweep, peer_clearance=clearance,
                           peer_hold=str(peer_hold), peer_q_rad=peer_q.tolist(),
                           test_mode=test_mode, test=summary,
                           timed_checks=[dict(test_mode=test_mode,mesh_bound_mm=sweep,peer_clearance=clearance)],
                           local_clock_comparison=dict(reference_duration_s=baseline['duration_s'],
                                                       duration_delta_s=summary['duration_s']-baseline['duration_s'],
                                                       meets_reference_jerk=True),
                           retiming_comparison=comparison)
    if 'joint_excursion_stop_deg' in new_certificate:
        new_certificate.update(planned_peak_joint_excursion_deg=np.rad2deg(np.max(np.abs(q-start),axis=0)).tolist(),
                               planned_joint_span_deg=np.rad2deg(np.ptp(q,axis=0)).tolist())
    # The standard batch authorizer binds the plan to this recomputed scope.
    # A preview batch cannot itself send motion.
    document(output/'qualification.json',new_certificate)
    on_phase = np.column_stack([np.interp(raw_phase,phase,col) for col in q[split:].T])
    document(output/'test_timeline.json',dict(original_timeline,
        scheduled_input_phase_s=phase.tolist(),scheduled_tcp=retimed_poses.tolist(),
        planned_tcp_at_raw_phase=phase_poses(model,on_phase).tolist()))
    batch_metadata = dict(stationary_peer=peer_channel,qualification_sha256=sha256(output/'qualification.json'),
                          screen_sha256=comparison['archived_feedback_check_sha256'])
    name = 'preview_batch'
    if 'diagnostic_tcp_radius_mm' in certificate:
        name = 'diagnostic_virtual_batch'
        batch_metadata['diagnostic_tcp_radius_mm'] = certificate['diagnostic_tcp_radius_mm']
    save_batch(output/name,[chosen],plan['limits'],'listed',**batch_metadata)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('index', type=Path, help='index containing clip IDs and their latest qualified paths')
    parser.add_argument('--clip', action='append', default=[], help='restrict to a listed trajectory')
    terminal = parser.add_mutually_exclusive_group()
    terminal.add_argument('--compact-terminal', action='store_true',
                          help='allow extra compression near a terminal phase that already takes more than two seconds')
    terminal.add_argument('--terminal-only', action='store_true',
                          help='keep the old clock through the start of the last 50 ms of the Quest recording')
    terminal.add_argument('--smooth-fixed-clock', action='store_true',
                          help='compare third-difference smoothing while preserving each accepted Quest phase')
    terminal.add_argument('--refine-fixed-clock',action='store_true',
                          help='reduce peak translation error while preserving phases and the jerk budgets')
    terminal.add_argument('--retime-smoothed-index',type=Path,
                          help='retime the fixed-phase candidates listed in an all-eight plan comparison JSON')
    parser.add_argument('--screen-candidate',type=Path,
                        help='screen one candidate file using the index of completed physical replays')
    parser.add_argument('--preserve-smoothed-bands',action='store_true',
                        help='also preserve the smoothed trajectory p95 jerk at 2, 4 and 8 Hz')
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    if args.preserve_smoothed_bands and not (args.retime_smoothed_index or args.smooth_fixed_clock):
        parser.error('--preserve-smoothed-bands requires --retime-smoothed-index or --smooth-fixed-clock')
    if args.screen_candidate:
        screen(args.screen_candidate,args.index,args.output)
        return
    rows = [row for row in read(args.index)['clips'] if not args.clip or row['clip'] in args.clip]
    if not rows or set(args.clip)-{row['clip'] for row in rows}:
        parser.error('unknown clip selection')
    smoothing = ({row['clip']:Path(row['candidate']) for row in read(args.retime_smoothed_index)['cases']}
                 if args.retime_smoothed_index else {})
    if args.retime_smoothed_index and any(row['clip'] not in smoothing for row in rows):
        parser.error('smoothing comparison index lacks a selected candidate')
    args.output.mkdir(parents=True,exist_ok=False)
    results = []
    for row in rows:
        print(f'RETIME {row["clip"]}',flush=True)
        folder = Path(row['qualification'])
        if args.smooth_fixed_clock:
            results.append(compare_fixed_phase(folder,args.output,preserve_bands=args.preserve_smoothed_bands))
        elif args.refine_fixed_clock:
            results.append(refine_fixed_phase(folder,args.output))
        else:
            results.append(compare(folder,args.output,args.compact_terminal or args.terminal_only,args.terminal_only,
                                   smoothing.get(row['clip']),preserve_smoothed_bands=args.preserve_smoothed_bands))
    document(args.output/'result.json', dict(
        index=str(args.index.resolve()), index_sha256=sha256(args.index), results=results,
        method=('Smooth the accepted 50 Hz joint path at fixed phases. Preserve four samples at each action end. '
                if args.smooth_fixed_clock else
                'Reduce peak phase-matched position error with smoothed damped joint corrections and preserve '
                'the 2, 4 and 8 Hz jerk budgets of the starting path. Preserve all phases, entry and action ends. '
                if args.refine_fixed_clock else
                'Reparameterize fixed-phase smoothed candidates while keeping part of their p95 jerk improvement. '
                if args.retime_smoothed_index else
                'Reparameterize the accepted 50 Hz joint path. Preserve endpoints, approach and terminal dwell. ')+
                ('Also preserve smoothed p95 jerk after 2, 4 and 8 Hz analysis filters. '
                 if args.preserve_smoothed_bands else '')+
                'Compare all three 50 Hz jerk peaks and p95, sampled speed and acceleration, and raw phase '
               'position and rotation errors. Candidate paths require separate full clearance and feedback checks.',
        actions_applied_to_robot=False,
    ))


if __name__=='__main__':
    main()
