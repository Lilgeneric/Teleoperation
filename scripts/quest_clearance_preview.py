#!/usr/bin/env python3
"""Qualify a full rebased trajectory and its entry path for zero-motion preview."""

import argparse
from dataclasses import asdict
import json
import math
from pathlib import Path
from types import SimpleNamespace

import hppfcl
import numpy as np
from scipy.interpolate import PchipInterpolator

from auto_research_teleop import configured_model, load_arm, sha256
from nero_research_round import Corridor, Limits, WRIST_RESEARCH_CLIPS
from nero_safe_teleop import CONTROL_PERIOD_S, JOINT_MARGIN_RAD, load_site_rotation
from quest_calibrate import installed_mounts
from quest_clearance_rebase import raw_reference, shifted_poses
from quest_episode import document
from quest_joint_retime import (analyze, angular_jerk_stats, bounded_joint_curve, constrained_clock,
                                fitted_bounded_cubic, match_jerk, smooth_velocity_clock,
                                terminal_replay_duration)
from quest_research_batch import current_hold, save_batch
from quest_swept_motion import geometry_bounds
from quest_trajectory_ik import errors


def geometry_pos(model,mount,data,q):
    model.pin.updateGeometryPlacements(model.model,model.data,model.geom,data,q)
    return [mount*placement for placement in data.oMg]


def positioned_bounds(obj,pose):
    box = obj.geometry.aabb_local
    lower,upper = np.asarray(box.min_),np.asarray(box.max_)
    extent = np.abs(pose.rotation)@(.5*(upper-lower))
    center = pose.act(.5*(upper+lower))
    return center-extent,center+extent


def peer_distance(active,mount,route,mesh_bounds,peer,peer_mount,peer_q):
    """Check both robots on the calibrated stand and account for joint interpolation."""
    data = active.pin.GeometryData(active.geom)
    objects = [obj for obj in active.geom.geometryObjects]
    opposite = [obj for obj in peer.geom.geometryObjects]
    peer_poses = geometry_pos(peer,peer_mount,peer.pin.GeometryData(peer.geom),peer_q)
    for obj in (*objects,*opposite):
        obj.geometry.computeLocalAABB()
    static_lower,static_upper = np.asarray([positioned_bounds(obj,pose)
                                            for obj,pose in zip(opposite,peer_poses)]).transpose(1,0,2)
    fixed_transforms = [hppfcl.Transform3f(pose.rotation,pose.translation) for pose in peer_poses]
    request = hppfcl.DistanceRequest()
    request.rel_err = request.abs_err = 0.
    result = hppfcl.DistanceResult()
    best = float('inf')
    closest = {}
    distance_checks = 0
    for index,q in enumerate(route):
        poses = geometry_pos(active,mount,data,q)
        for obj,pose,extent in zip(objects,poses,mesh_bounds):
            if obj.parentJoint==0:
                continue
            lower,upper = positioned_bounds(obj,pose)
            travel = extent['arc_margin_mm']/1000.
            offset = np.maximum(np.maximum(lower-static_upper,static_lower-upper),0.)
            bbox = np.linalg.norm(offset,axis=1)
            transform = None
            for j in np.argsort(bbox):
                if bbox[j]>0. and bbox[j]-travel>=best:
                    break
                if transform is None:
                    transform = hppfcl.Transform3f(pose.rotation,pose.translation)
                result.clear()
                distance = hppfcl.distance(obj.geometry,transform,opposite[j].geometry,fixed_transforms[j],request,result)
                if not np.isfinite(distance):
                    raise ValueError('invalid peer mesh distance')
                distance_checks += 1
                if distance-travel<best:
                    best = distance-travel
                    closest = dict(active=obj.name,peer=opposite[j].name,tick=index,
                                   mesh_distance_mm=float(distance*1000.),interpolation_margin_mm=travel*1000.)
                if best<=0.:
                    return dict(minimum_clearance_lower_mm=float(best*1000.),distance_checks=distance_checks,
                                closest_pair=closest)
    if not closest:
        raise ValueError('no active peer mesh pair was checked')
    return dict(minimum_clearance_lower_mm=float(best*1000.),distance_checks=distance_checks,closest_pair=closest)


def timing(model,trace,limits,use_sampled_jerk=True,*,corridor_start=None):
    choices = analyze(model,trace,limits,corridor_start=corridor_start)
    allowed = [('uniform',choices['uniform'])]
    if use_sampled_jerk:
        summary,path = choices['matched-jerk']
        if summary['jerk_matches_uniform']:
            allowed.append(('matched-jerk',(summary,path)))
    valid = [(name,summary,path) for name,(summary,path) in allowed if not summary['first_rejection']]
    if not valid:
        raise ValueError('no time schedule passed the joint and TCP checks')
    return min(valid,key=lambda entry:entry[1]['duration_s'])


def scheduled_error(model,schedule,reference,raw_phase):
    q = np.asarray(schedule['joint_rad'])
    phase = np.asarray(schedule['phase_s'])
    in_phase = np.column_stack([np.interp(raw_phase,phase,joint) for joint in q.T])
    error = errors(model,in_phase,reference)
    return {key:error[key] for key in ('position_rmse_mm','position_peak_error_mm',
                                      'rotation_rmse_deg','rotation_peak_error_deg')}


def passes_tracking(fit,baseline):
    return (fit['position_rmse_mm']<=baseline['position_rmse_mm']+.25 and
            fit['rotation_rmse_deg']<=baseline['rotation_rmse_deg']+.15)


def spline_comparison(model,path,limits,jerk_reference,reference,raw_phase,baseline,clock_spacings,corridor_start):
    phase = np.asarray(path['phase_s'])
    q = np.asarray(path['joints_rad'])
    corridor = Corridor(model,corridor_start,limits)
    choices = []
    trials = []
    for degree,stride in ((3,2),(3,3),(3,4),(5,3)):
        shape = bounded_joint_curve(phase,q,degree,stride)
        optimized,slopes = constrained_clock(model,shape,phase,limits)
        for clock in clock_spacings:
            label = f'{degree}-degree-stride-{stride}-clock-{clock or 0:g}'
            summary,schedule = match_jerk(model,shape,phase,optimized,slopes,corridor,jerk_reference,
                                          clock_smoothing_s=clock,statistics=('p95','max'))
            fit = scheduled_error(model,schedule,reference,raw_phase)
            acceptable = passes_tracking(fit,baseline)
            trials.append(dict(label=label,tracking=fit,tracking_accepted=acceptable,**summary))
            if not summary['first_rejection'] and summary['jerk_matches_reference'] and acceptable:
                choices.append((label,dict(summary,tracking=fit),schedule))
    return sorted(choices,key=lambda entry:entry[1]['duration_s']),trials


def local_clock_comparison(model,path,limits,jerk_reference,reference,raw_phase,baseline,strides,corridor_start,
                           reference_timeline=None,terminal_strategy=None,*,joint_box_deg=None):
    phase = np.asarray(path['phase_s'])
    q = np.asarray(path['joints_rad'])
    corridor = Corridor(model,corridor_start,limits,joint_stop_deg=joint_box_deg)
    choices,trials = [],[]
    excursion = np.deg2rad(limits.joint_deg if joint_box_deg is None else joint_box_deg)
    lower = np.maximum(corridor_start-excursion,model.lower+JOINT_MARGIN_RAD)
    upper = np.minimum(corridor_start+excursion,model.upper-JOINT_MARGIN_RAD)
    terminal_limit = None
    terminal_reference = None
    if reference_timeline is not None:
        recorded_phase = np.asarray(reference_timeline['scheduled_input_phase_s'])
        period = reference_timeline['scheduled_period_s']
        terminal_limit = terminal_replay_duration(recorded_phase,period)+4*CONTROL_PERIOD_S
        if terminal_strategy is not None:
            recorded_clock = np.arange(len(recorded_phase))*period
            rate = PchipInterpolator(recorded_clock,recorded_phase).derivative()(recorded_clock)
            rate[[0,-1]] = 0.
            terminal_reference = recorded_phase,rate
    shapes = [('pchip',PchipInterpolator(phase,q,axis=0),.12)]
    try:
        shapes.append(('bounded-cubic',fitted_bounded_cubic(phase,q,lower,upper),None))
    except ValueError as error:
        trials.append(dict(label='bounded-cubic',error=str(error)))
    for name,shape,endpoint_smoothing in shapes:
        for stride in strides:
            for use_jerk in (False,True):
                label = f'{name}-local-clock-{stride}' + ('-jerk-guide' if use_jerk else '')
                guide = jerk_reference['joint_jerk_deg_s3']['max'] if use_jerk else None
                try:
                    inverse_phase,time,speeds = smooth_velocity_clock(model,shape,phase,limits,stride,
                                                                       joint_jerk_deg_s3=guide,
                                                                       terminal_reference=terminal_reference,
                                                                       terminal_strategy=terminal_strategy)
                    summary,schedule = match_jerk(model,shape,inverse_phase,time,speeds,corridor,jerk_reference,
                                                  statistics=('p95','max'),include_angular=True,
                                                  clock_smoothing_s=endpoint_smoothing)
                except ValueError as error:
                    trials.append(dict(label=label,error=str(error)))
                    continue
                fit = scheduled_error(model,schedule,reference,raw_phase)
                acceptable = passes_tracking(fit,baseline)
                terminal = terminal_replay_duration(schedule['phase_s'],CONTROL_PERIOD_S)
                timely = terminal_limit is None or terminal<=terminal_limit
                summary.update(terminal_50ms_replay_s=terminal,terminal_accepted=timely)
                trials.append(dict(label=label,tracking=fit,tracking_accepted=acceptable,**summary))
                if not summary['first_rejection'] and summary['jerk_matches_reference'] and acceptable and (
                        timely or terminal_strategy is None):
                    choices.append((label,dict(summary,tracking=fit),schedule))
    return sorted(choices,key=lambda entry:entry[1]['duration_s']),trials


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('rebase',type=Path)
    parser.add_argument('--clip',required=True)
    parser.add_argument('--output',type=Path,required=True)
    parser.add_argument('--spline-reference',type=Path,
                        help='compare bounded splines against jerk in an earlier qualification.json')
    parser.add_argument('--require-spline-match',action='store_true',
                        help='require a spline satisfying the reference jerk checks for the full plan')
    parser.add_argument('--clock-smoothing-s',type=float,nargs='+',default=(0.,.08,.16),
                        help='sweep clock spline knot spacing in seconds, with zero retaining the Hermite clock')
    parser.add_argument('--local-clock-stride',type=int,nargs='+',
                        help='compare local phase-speed splines at these source-sample strides')
    parser.add_argument('--match-terminal-phase',action='store_true',
                        help='also match the supplied replay clock at the end of the Quest recording')
    parser.add_argument('--terminal-strategy',choices=('floor','blend'),default='floor',
                        help='match with a local minimum rate or blend directly to the supplied rate')
    parser.add_argument('--tcp-speed-mm-s',type=float,default=100.,help='TCP speed limit used for the checked schedule')
    parser.add_argument('--joint-speed-deg-s',type=float,default=30.,help='joint speed limit used for the checked schedule')
    parser.add_argument('--planned-tcp-speed-mm-s',type=float,
                        help='tighter TCP speed target used during retiming')
    parser.add_argument('--planned-joint-speed-deg-s',type=float,nargs=7,
                        metavar=('J1','J2','J3','J4','J5','J6','J7'),
                        help='tighter per-joint speed targets used during retiming')
    parser.add_argument('--diagnostic-radius',action='store_true',
                        help='retime with the fit study’s larger TCP radius')
    parser.add_argument('--diagnostic-joint-range',action='store_true',
                        help='retime the fit study’s larger joint ranges offline')
    parser.add_argument('--propose-wrist-stop-deg',type=float,nargs=3,metavar=('J5','J6','J7'),
                        help='export a read-only L2 or R2 qualification for these wrist stops')
    args = parser.parse_args()
    if any(not math.isfinite(value) or value<0. for value in args.clock_smoothing_s):
        parser.error('clock smoothing spacing must be finite and nonnegative')
    if args.local_clock_stride and any(value<1 for value in args.local_clock_stride):
        parser.error('local-clock strides must be positive')
    if args.match_terminal_phase and not (args.local_clock_stride and args.spline_reference):
        parser.error('--match-terminal-phase needs --local-clock-stride and --spline-reference')
    if args.require_spline_match and not (args.spline_reference or args.local_clock_stride):
        parser.error('--require-spline-match needs a spline comparison')
    if args.planned_tcp_speed_mm_s is not None and not 0.<args.planned_tcp_speed_mm_s<=args.tcp_speed_mm_s:
        parser.error('planned TCP speed must be positive and within the replay speed limit')
    if args.planned_joint_speed_deg_s and any(not 0.<value<=args.joint_speed_deg_s
                                              for value in args.planned_joint_speed_deg_s):
        parser.error('planned per-joint speeds must be positive and within the replay speed limit')
    diagnostics = json.loads((args.rebase/'results.json').read_text())
    fitted_directory = Path(diagnostics['source'])
    fitted = json.loads((fitted_directory/'results.json').read_text())
    experiment = Path(fitted['source'])
    source = json.loads((experiment/'experiment.json').read_text())
    clip = next(row for row in diagnostics['clips'] if row['clip']==args.clip)
    reference = next(row for row in fitted['clips'] if row['id']==args.clip)
    radius = reference['radius_mm']
    joint_limit = reference['results'][0]['joint_bound_deg']
    channel = clip['channel']
    axis_diagnostic = None
    wrist_stop = None
    if args.propose_wrist_stop_deg is not None:
        if (not args.diagnostic_joint_range or WRIST_RESEARCH_CLIPS.get(channel)!=args.clip
                or args.tcp_speed_mm_s>50. or args.joint_speed_deg_s>20.
                or any(not 0.<stop<=60. for stop in args.propose_wrist_stop_deg)):
            parser.error('wrist scope requires a diagnostic L2 or R2 fit, TCP ≤50 mm/s, joints ≤20°/s and wrist stops ≤60°')
        wrist_stop = [joint_limit]*4+args.propose_wrist_stop_deg
    if args.diagnostic_radius:
        radius = diagnostics.get('diagnostic_tcp_radius_mm')
        if radius is None or radius<=reference['radius_mm']:
            parser.error('the fit study must contain a larger diagnostic TCP radius')
        if wrist_stop is not None and (args.clip!='R2' or radius>125.):
            parser.error('a combined wrist and TCP proposal requires an R2 fit within 125 mm')
    if args.diagnostic_joint_range:
        axis_diagnostic = np.array(diagnostics['diagnostic_joint_deg'],dtype=float)
        if axis_diagnostic.shape!=(7,) or not np.all(np.isfinite(axis_diagnostic)) or np.any(axis_diagnostic<=0.) or (
                not joint_limit<axis_diagnostic.max()<=90.):
            parser.error('the fit study must contain seven positive diagnostic ranges and a wider joint range')
    if args.diagnostic_radius or args.diagnostic_joint_range:
        admitted = [row for row in clip['fits'] if max(row['mesh_excess_mm'].values())<=0.]
    else:
        admitted = [row for row in clip['fits'] if row['admitted']]
    if not admitted:
        raise ValueError('no candidate passed the clearance search')
    candidate = min(admitted,key=lambda row:row['fit_errors']['position_rmse_mm'])
    path = json.loads((args.rebase/candidate['trace']).read_text())
    peer_channel = 'can1' if channel=='can0' else 'can0'
    model = configured_model(source['device_manifest'][channel])
    if args.planned_tcp_speed_mm_s is not None:
        model.linear_speed = min(model.linear_speed,args.planned_tcp_speed_mm_s/1000.)
    if args.planned_joint_speed_deg_s:
        model.joint_speed = np.minimum(model.joint_speed,np.deg2rad(args.planned_joint_speed_deg_s))
    peer = configured_model(source['device_manifest'][peer_channel])
    if not model.certify_adjacent_clearance():
        raise ValueError('adjacent mesh certificate failed')
    peer_hold = current_hold(peer_channel)
    peer_snapshot = json.loads((peer_hold/'manifest.json').read_text())
    peer_q = np.array(peer_snapshot['final_hold_joints_rad'])
    peer.validate(peer_q,measured=True)
    args.output.mkdir(parents=True,exist_ok=False)

    base_limits = Limits(radius,180.,joint_limit,args.tcp_speed_mm_s,args.joint_speed_deg_s,10)
    entry_limits = Limits(radius,180.,joint_limit,min(25.,args.tcp_speed_mm_s),
                          min(12.,args.joint_speed_deg_s),10)
    limit_record = asdict(base_limits)
    if axis_diagnostic is not None:
        # These limits are consumed only by the offline clock calculation.
        # Check the selected path against every axis before exporting a wrist proposal.
        base_limits = SimpleNamespace(**dict(limit_record,joint_deg=float(axis_diagnostic.max())))
        entry_limits = SimpleNamespace(**dict(asdict(entry_limits),joint_deg=float(axis_diagnostic.max())))
    ramp = dict(phase_s=(np.arange(len(path['approach_rad']))*CONTROL_PERIOD_S).tolist(),
                joints_rad=path['approach_rad'])
    old_start = np.asarray(path['approach_rad'][0])
    entry_kind,entry_stats,entry = timing(model,ramp,entry_limits,use_sampled_jerk=False)
    test_kind,test_stats,test = timing(model,path,base_limits,corridor_start=old_start)
    source_clip = next(row for row in source['clips'] if row['clip_id']==args.clip)
    events = load_arm(Path(source['session']),channel)
    raw,raw_phase = raw_reference(model,old_start,events,source['device_manifest'][channel],
                                  dict(reference,press=source_clip['press']))
    old_tool = model.pose(old_start)
    test_start = np.asarray(path['target_tcp'][0])
    raw[:,:3,:3] = raw[:,:3,:3]@old_tool.rotation.T@test_start[:3,:3]
    targets = shifted_poses(model,raw,test_start[:3,3]-old_tool.translation)
    baseline = scheduled_error(model,test,targets,raw_phase)
    test_options = [(test_kind,dict(test_stats,tracking=baseline),test)]
    if args.spline_reference or args.local_clock_stride:
        jerk_reference = test_stats
        if args.spline_reference:
            benchmark = json.loads(args.spline_reference.read_text())
            if benchmark['clip']!=args.clip or benchmark['channel']!=channel:
                parser.error('jerk reference must use the same source clip and arm')
            jerk_reference = benchmark['test']
        if args.local_clock_stride:
            reference_timeline = None
            if args.spline_reference:
                reference_timeline = json.loads(args.spline_reference.with_name('test_timeline.json').read_text())
                if 'tcp_angular_jerk_deg_s3' not in jerk_reference:
                    raw_tcp = np.asarray(reference_timeline['scheduled_tcp'])
                    jerk_reference = dict(jerk_reference,tcp_angular_jerk_deg_s3=angular_jerk_stats(raw_tcp[:,:3,:3]))
                jerk_reference = dict(jerk_reference,terminal_50ms_replay_s=terminal_replay_duration(
                    reference_timeline['scheduled_input_phase_s'],reference_timeline['scheduled_period_s']))
            choices,trials = local_clock_comparison(model,path,base_limits,jerk_reference,targets,raw_phase,
                                                    baseline,tuple(dict.fromkeys(args.local_clock_stride)),old_start,
                                                    reference_timeline,
                                                    args.terminal_strategy if args.match_terminal_phase else None,
                                                    joint_box_deg=axis_diagnostic)
        else:
            clock_spacings = tuple(value or None for value in dict.fromkeys(args.clock_smoothing_s))
            choices,trials = spline_comparison(model,path,base_limits,jerk_reference,targets,
                                              raw_phase,baseline,clock_spacings,old_start)
        document(args.output/'spline_comparison.json',dict(
            benchmark=str(args.spline_reference.resolve()) if args.spline_reference else test_kind,
            local_clock=bool(args.local_clock_stride),jerk_reference=jerk_reference,baseline_tracking=baseline,
            terminal_matching=args.terminal_strategy if args.match_terminal_phase else None,
            baseline_duration_s=test_stats['duration_s'],candidates=trials))
        if args.require_spline_match:
            if not choices:
                raise ValueError('no spline matched the reference jerk and tracking bounds')
            test_options = choices
        else:
            test_options = [option for option in choices if option[1]['duration_s']<test_stats['duration_s']]+test_options
    dwell = [entry['joint_rad'][-1]]*round(.30/CONTROL_PERIOD_S)
    up = load_site_rotation(channel)[:,1]
    axes = ('down','horizontal','up')
    site_clearance = dict(zip(axes,diagnostics['clearance_mm']))
    reserved = {axis:value-diagnostics['reserve_mm'] for axis,value in site_clearance.items()}
    mesh_stop = {axis:(site_clearance[axis]+reserved[axis])/2 for axis in axes}
    mounts = {arm:model.pin.SE3(matrix[:3,:3],matrix[:3,3]) for arm,matrix in installed_mounts().items()}
    timed_checks = []
    for test_kind,test_stats,test in test_options:
        combined = np.asarray(entry['joint_rad']+dwell+test['joint_rad'][1:])
        joint_offsets = np.rad2deg(np.max(np.abs(combined-old_start),axis=0))
        if ((axis_diagnostic is not None and np.any(joint_offsets>axis_diagnostic+1e-7))
                or (wrist_stop is not None and np.any(joint_offsets>wrist_stop))):
            directional = peer_check = None
            confirmed = False
            timed_checks.append(dict(test_mode=test_kind,planned_peak_joint_excursion_deg=joint_offsets.tolist(),
                                     rejected='joint excursion'))
            continue
        mesh = geometry_bounds(model,model.geom,combined,up=up,mesh_vertices=True)
        directional = {axis:max(obj[axis+'_bound_mm'] for obj in mesh) for axis in axes}
        peer_check = peer_distance(model,mounts[channel],combined,mesh,peer,mounts[peer_channel],peer_q)
        timed_checks.append(dict(test_mode=test_kind,mesh_bound_mm=directional,peer_clearance=peer_check))
        confirmed = (all(directional[axis]<=limit for axis,limit in reserved.items()) and
                     peer_check['minimum_clearance_lower_mm']>0.)
        if confirmed:
            break
    phase_index = np.clip(np.searchsorted(path['phase_s'],test['phase_s'],side='right')-1,0,len(path['sequence'])-1)
    test_sequence=np.asarray(path['sequence'])[phase_index].tolist()
    sequences = [test_sequence[0]]*(len(entry['joint_rad'])+len(dwell))+test_sequence[1:]
    report = dict(clip=args.clip,channel=channel,trace=candidate['trace'],source=str(args.rebase.resolve()),
                  entry_mode=entry_kind,entry=entry_stats,test_mode=test_kind,test=test_stats,
                  test_start_tick=len(entry['joint_rad'])+len(dwell)-1,whole_tick_count=len(combined),
                  mesh_bound_mm=directional,mesh_reserved_limit_mm=reserved,mesh_site_limit_mm=site_clearance,
                  mesh_stop_mm=mesh_stop,
                  peer_channel=peer_channel,peer_hold=str(peer_hold),peer_q_rad=peer_q.tolist(),peer_clearance=peer_check,
                  timed_checks=timed_checks)
    if args.planned_joint_speed_deg_s:
        report['planned_joint_speed_deg_s'] = args.planned_joint_speed_deg_s
    if args.planned_tcp_speed_mm_s is not None:
        report['planned_tcp_speed_mm_s'] = args.planned_tcp_speed_mm_s
    if args.diagnostic_radius:
        report.update(configured_tcp_radius_mm=reference['radius_mm'],diagnostic_tcp_radius_mm=radius)
    if axis_diagnostic is not None:
        report.update(configured_joint_excursion_deg=joint_limit,diagnostic_joint_excursion_deg=axis_diagnostic.tolist(),
                      planned_peak_joint_excursion_deg=joint_offsets.tolist(),
                      planned_joint_span_deg=np.rad2deg(np.ptp(combined,axis=0)).tolist(),
                      purpose='offline timing and sweep diagnosis')
    if wrist_stop is not None:
        report['joint_excursion_stop_deg'] = wrist_stop
    if args.local_clock_stride:
        report['local_clock_comparison'] = dict(reference_duration_s=jerk_reference['duration_s'],
                                               duration_delta_s=test_stats['duration_s']-jerk_reference['duration_s'],
                                               meets_reference_jerk=bool(test_stats.get('jerk_matches_reference')))
    document(args.output/'qualification.json',report)
    if not confirmed:
        raise ValueError('timed path did not pass the mounted robot clearance checks')
    reference_q = np.column_stack([np.interp(raw_phase,test['phase_s'],joint)
                                   for joint in np.asarray(test['joint_rad']).T])
    document(args.output/'test_timeline.json',dict(
        raw_phase_s=raw_phase.tolist(),raw_target_tcp=[pose.homogeneous.tolist() for pose in targets],
        planned_tcp_at_raw_phase=[model.pose(q).homogeneous.tolist() for q in reference_q],
        scheduled_input_phase_s=np.asarray(test['phase_s']).tolist(),
        scheduled_tcp=[model.pose(q).homogeneous.tolist() for q in test['joint_rad']],
        scheduled_period_s=CONTROL_PERIOD_S))
    if axis_diagnostic is not None and wrist_stop is None:
        return
    plan = dict(schema=1,channel=channel,start_q_rad=combined[0].tolist(),q_rad=combined.tolist(),
                quest_sequences=sequences,limits=limit_record,certified_adjacent_clearance=True,
                stationary_peer_q_rad=peer_q.tolist(),mesh_stop_mm=mesh_stop,
                zero_motion_only=True,enforce_submit_speed=True,source_experiment=str(experiment),source_clip_id=args.clip,
                candidate='rebased-full',retained_ticks=len(combined),source_ticks=reference['raw_samples'],
                trim_reason=None)
    if wrist_stop is not None:
        plan.update(joint_excursion_stop_deg=wrist_stop,requires_workspace_confirmation=True)
        if args.diagnostic_radius:
            plan['tcp_radius_override_mm'] = radius
    if args.diagnostic_radius:
        save_batch(args.output/'diagnostic_virtual_batch',[plan],limit_record,'listed',
                   stationary_peer=peer_channel,diagnostic_tcp_radius_mm=radius,
                   qualification_sha256=sha256(args.output/'qualification.json'))
    else:
        save_batch(args.output/'preview_batch',[plan],limit_record,'listed',stationary_peer=peer_channel,
                   qualification_sha256=sha256(args.output/'qualification.json'))


if __name__=='__main__':
    main()
