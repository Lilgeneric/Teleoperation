#!/usr/bin/env python3
"""Add local speed-pacing headroom to a guarded full-route Quest replay."""

import argparse
from dataclasses import asdict
import json
import math
from pathlib import Path

import numpy as np
from scipy.interpolate import PchipInterpolator
from scipy.ndimage import gaussian_filter1d, maximum_filter1d
from scipy.spatial.transform import Rotation

from auto_research_teleop import configured_model, sha256
from quest_bimanual_full_screen import stand_box_clearance, validate_synchronized_route
from quest_bimanual_metrics import full_route_phases
from quest_bimanual_preview import plan_inputs
from quest_bimanual_scope import archived_route_folders, plan_wrist_scopes, route_corridor
from quest_episode import CHANNELS, document
from quest_qualified_retime import bandlimited_clock_jerk, jerk_band_filters, phase_poses
from quest_swept_motion import qualified_clock


def minimum_step_intervals(corridors, routes):
    intervals = []
    for arm,q in routes.items():
        corridor = corridors[arm]
        poses = [corridor.model.pose(point) for point in q]
        intervals.append([corridor.minimum_step_time(a,b,old_pose,new_pose)
                          for a,b,old_pose,new_pose in zip(q,q[1:],poses,poses[1:])])
    return np.max(intervals,axis=0)


def resample_leg(paths, demand, cap_s, *, blend_window=21, blend_sigma=4.):
    """Slow the common clock near binding steps and keep each leg's exact endpoints."""
    if demand.size==0:
        return paths,np.zeros(1)
    required = np.maximum(1.,demand/cap_s)
    widened = maximum_filter1d(required,size=blend_window,mode='nearest')
    interval = np.maximum(required,gaussian_filter1d(widened,blend_sigma,mode='nearest'))
    clock = np.r_[0.,np.cumsum(interval)]
    progress = PchipInterpolator(clock,np.arange(len(clock)))(np.linspace(0.,clock[-1],math.ceil(clock[-1])+1))
    progress[0],progress[-1] = 0.,len(clock)-1.
    routes = {arm:np.column_stack([np.interp(progress,np.arange(len(q)),joint) for joint in q.T])
              for arm,q in paths.items()}
    return routes,progress


def retime(plan, source, cap_ms, *, blend_window=21, blend_sigma=4.):
    period = plan['control_period_s']
    if plan.get('analysis_only') is not True or not math.isfinite(cap_ms) or not 0.<cap_ms<period*1000.:
        raise ValueError('pacing reserve requires a full-route plan and a positive bound below one control period')
    if blend_window<1 or blend_window%2==0 or not math.isfinite(blend_sigma) or blend_sigma<=0.:
        raise ValueError('pacing blend requires an odd positive window and a positive finite sigma')
    limits,_,sources,_,mounts,forward,old = plan_inputs(plan,require_current_hold=False,allow_analysis_only=True)
    wrists = plan_wrist_scopes(plan)
    models = {arm:configured_model(sources[arm]) for arm in CHANNELS}
    corridors = {arm:route_corridor(models[arm],old[arm][0],limits,wrists.get(arm)) for arm in CHANNELS}
    entry, dwell = plan['entry_ticks'],plan['dwell_ticks']
    action_end = forward-dwell
    anchors = ((0,entry),(entry,action_end-1),(forward-1,len(old['can1'])-1))
    legs = [{arm:q[lo:hi+1] for arm,q in old.items()} for lo,hi in anchors]
    demand = [minimum_step_intervals(corridors,leg) for leg in legs]
    cap_s = cap_ms/1000.
    working_cap = cap_s
    for _ in range(4):
        (approach,_),(action,phase),(back,_) = [
            resample_leg(leg,need,working_cap,blend_window=blend_window,blend_sigma=blend_sigma)
            for leg,need in zip(legs,demand,strict=True)]
        outbound = {arm:np.vstack((approach[arm][:-1],action[arm],old[arm][action_end:forward])) for arm in CHANNELS}
        joined = {arm:np.vstack((outbound[arm],back[arm][1:])) for arm in CHANNELS}
        maximum = float(minimum_step_intervals(corridors,joined).max())
        if maximum<=cap_s:
            break
        working_cap *= .999*cap_s/maximum
    else:
        raise ValueError('the recomputed minimum step intervals exceed the requested pacing bound')

    checks = {}
    for arm,folder in archived_route_folders(plan).items():
        model = models[arm]
        if not model.certify_adjacent_clearance():
            raise ValueError(f'{arm}: adjacent geometry certificate failed')
        original,_,_ = qualified_clock(folder)
        route = dict(planning=dict(model=model,mount=mounts[arm],plan=dict(
            original,start_q_rad=old[arm][0].tolist(),limits=asdict(corridors[arm].limits))))
        checks[arm],_ = validate_synchronized_route(route,joined[arm],corridor=corridors[arm])
    separation = stand_box_clearance(models,joined,mounts)
    if separation['lower_mm']<=0.:
        raise ValueError('retimed full-route mesh sweeps require independent-phase clearance')
    source_phase = np.asarray(plan['source_phase_s'])
    if phase[-1]!=len(source_phase)-1:
        raise ValueError('retimed action phase no longer matches the frozen original input')
    return dict(plan,entry_ticks=len(approach['can1'])-1,
                source_phase_s=np.interp(phase,np.arange(len(source_phase)),source_phase).tolist(),
                forward_rad={arm:q.tolist() for arm,q in outbound.items()},return_rad={arm:q.tolist() for arm,q in back.items()},
                comparison=checks,peer_clearance_roundtrip=separation,
                pacing_reserve=dict(source=dict(path=str(source.resolve()),sha256=sha256(source)),
                                    max_step_interval_ms=maximum*1000.,requested_ms=cap_ms,
                                    dilation_window_ticks=blend_window,gaussian_sigma_ticks=blend_sigma,
                                    nominal_duration_s=(len(joined['can1'])-1)*period))


def compare_active(baseline, candidate):
    """Score route changes on a common set of original Quest samples."""
    plans = [json.loads(path.read_text()) for path in (baseline,candidate)]
    if plans[0]['source_arms']!=plans[1]['source_arms'] or any(plan['translation_gain']!=1. for plan in plans):
        raise ValueError('both plans must use the same source frames and unit gain')
    phases = [full_route_phases(plan) for plan in plans]
    _,_,sources,_,_,_,_ = plan_inputs(plans[1],require_current_hold=False,allow_analysis_only=True)
    filters = jerk_band_filters()
    results = {}
    for arm,source in sources.items():
        model = configured_model(source)
        windows = [per_arm[arm] for per_arm in phases]
        _,_,raw,reference = windows[0]
        if not np.array_equal(raw,windows[1][2]) or not np.array_equal(reference,windows[1][3]):
            raise ValueError('the original reference pose sequence changed')
        lo = max(phase[3] for _,phase,_,_ in windows)
        hi = min(phase[-4] for _,phase,_,_ in windows)
        matched = (lo<=raw) & (raw<=hi)
        if not np.any(matched):
            raise ValueError(f'{arm}: no common original Quest samples within both active spans')
        scores = []
        for plan,(start,phase,_,_) in zip(plans,windows,strict=True):
            q = np.asarray(plan['forward_rad'][arm][start:start+len(phase)])
            _,jerk = bandlimited_clock_jerk(q,phase_poses(model,q),filters)
            aligned = np.column_stack([np.interp(raw[matched],phase,joint) for joint in q.T])
            pose = phase_poses(model,aligned)
            linear = np.linalg.norm(pose[:,:3,3]-reference[matched,:3,3],axis=1)*1000.
            angle = (Rotation.from_matrix(reference[matched,:3,:3]).inv()*Rotation.from_matrix(pose[:,:3,:3])).magnitude()
            scores.append(dict(samples=int(matched.sum()),planned_position_rms_mm=float(np.sqrt(np.mean(linear**2))),
                               planned_position_peak_mm=float(linear.max()),
                               planned_orientation_rms_deg=float(np.rad2deg(np.sqrt(np.mean(angle**2)))),
                               jerk_p95={hz:[float(np.percentile(np.interp(raw[matched],phase,series),95))
                                             for series in curves.T]
                                         for hz,curves in zip(filters,jerk,strict=True)}))
        before,after = scores
        change = {hz:((np.asarray(after['jerk_p95'][hz])/np.maximum(before['jerk_p95'][hz],1e-8)-1.)*100.).tolist()
                  for hz in filters}
        results[arm] = dict(old=before,candidate=after,change_jerk_pct_p95=change)
    return dict(analysis_only=True,motion_output=False,by_arm=results,
                baseline=dict(path=str(baseline.resolve()),sha256=sha256(baseline)),
                candidate=dict(path=str(candidate.resolve()),sha256=sha256(candidate)),
                method='Score both 50 Hz plans on common original Quest samples after band-limited differentiation.',
                jerk_order_units=['TCP mm/s^3','TCP deg/s^3','maximum joint deg/s^3'])


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('plan',type=Path)
    mode = parser.add_mutually_exclusive_group(required=True)
    mode.add_argument('--max-step-interval-ms',type=float)
    mode.add_argument('--compare-to',type=Path,help='use this plan as the reference for a same-source motion comparison')
    parser.add_argument('--blend-window-ticks',type=int,default=21,help='odd width of the local pacing envelope')
    parser.add_argument('--blend-sigma-ticks',type=float,default=4.,help='Gaussian smoothing of the pacing envelope')
    parser.add_argument('--output',type=Path,required=True)
    args = parser.parse_args()
    if args.output.exists():
        parser.error('use a new pacing plan output file')
    result = (compare_active(args.compare_to,args.plan) if args.compare_to is not None
              else retime(json.loads(args.plan.read_text()),args.plan,args.max_step_interval_ms,
                          blend_window=args.blend_window_ticks,blend_sigma=args.blend_sigma_ticks))
    document(args.output,result)
    print(args.output.resolve())


if __name__=='__main__':
    main()
