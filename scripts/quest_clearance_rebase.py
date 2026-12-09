#!/usr/bin/env python3
"""Search for full-path 1:1 replay starts within a measured site's directional clearance."""

import argparse
import json
import math
from pathlib import Path

import numpy as np
from scipy.interpolate import PchipInterpolator
from scipy.optimize import least_squares, minimize
from scipy.spatial import ConvexHull, QhullError, distance
from scipy.spatial.transform import Rotation

from auto_research_teleop import ARMS, configured_model, load_arm
from nero_research_round import Corridor, Limits, ResearchRejected
from nero_safe_teleop import CONTROL_PERIOD_S, JOINT_MARGIN_RAD, MotionRejected, load_site_rotation
from quest_episode import document
from quest_stance import fixed_target, head_relative_grip
from quest_swept_motion import geometry_bounds, rigid_tcp_vertices
from quest_trajectory_ik import errors, fit, geometry_check, residual_jacobian


def hull_vertices(points):
    try:
        return points[ConvexHull(points).vertices]
    except QhullError:
        return np.unique(points,axis=0)


def rigid_envelope(model,reference,anchor,rotation):
    """Collect exact sampled rigid-mesh extents relative to the original HOLD."""
    start = model.pose(anchor)
    polygons = [np.zeros((1,2))]
    vertical_low = vertical_high = 0.
    for _,tcp_points in rigid_tcp_vertices(model,anchor):
        initial = tcp_points@start.rotation.T+start.translation
        transformed = tcp_points@reference[:,:3,:3].transpose(0,2,1)+reference[:,:3,3][:,None,:]
        displacement = (transformed-initial).reshape(-1,3)@rotation
        vertical_low = min(vertical_low,float(displacement[:,1].min()))
        vertical_high = max(vertical_high,float(displacement[:,1].max()))
        polygons.append(hull_vertices(displacement[:,[0,2]]))
    return hull_vertices(np.vstack(polygons)),vertical_low,vertical_high


def offset_requirements(horizontal,vertical_low,vertical_high,clearance):
    """Find the minimum nominal offset, with separate certificates for impossible envelopes."""
    down,side,up = clearance
    low,high = -down-vertical_low,up-vertical_high
    diameter = float(np.max(distance.pdist(horizontal))) if len(horizontal)>1 else 0.
    record = dict(vertical_offset_interval_mm=[1000*low,1000*high],horizontal_diameter_mm=1000*diameter)
    if low>high or diameter>2*side+1e-9:
        record['rejection'] = 'rigid wrist exceeds the directional clearance span'
        return None,record
    if np.linalg.norm(horizontal,axis=1).max()<=side:
        xy = np.zeros(2)
    else:
        solved = minimize(lambda x:.5*(x@x),-horizontal.mean(axis=0),jac=lambda x:x,method='SLSQP',
                          constraints=[dict(type='ineq',fun=lambda x:side**2-np.square(horizontal+x).sum(axis=1),
                                            jac=lambda x:-2*(horizontal+x))],
                          options=dict(ftol=1e-13,maxiter=150))
        xy = solved.x
        if not solved.success or np.linalg.norm(horizontal+xy,axis=1).max()>side+1e-8:
            record['rejection'] = 'no verified horizontal shift from the optimizer'
            return None,record
    shift = np.array([xy[0],np.clip(0.,low,high),xy[1]])
    record['minimum_operator_offset_mm'] = (1000*shift).tolist()
    return shift,record


def raw_reference(model,anchor,events,source,clip):
    first,last = clip['source_first_sequence'],clip['source_last_sequence']
    rows = [row for row in events['quest_input'] if first<=row['sequence']<=last]
    if not rows or rows[0]['sequence']!=first or rows[-1]['sequence']!=last or len(rows)!=clip['raw_samples']:
        raise ValueError('source rows disagree with the fitted clip')
    press = next(row for row in events['quest_input'] if row['sequence']==clip['press'])
    axes = max((row for row in events['axes_ready'] if row['host_monotonic_ns']<=press['received_ns']),
               key=lambda row:row['host_monotonic_ns'],default=source)
    basis = np.asarray(axes['base_from_head'])
    translation = np.asarray(axes.get('translation_from_head',axes['base_from_head']))
    hands = [head_relative_grip(row['transforms'],ARMS[clip['channel']][0]) for row in rows]
    start = model.pose(anchor)
    targets = np.asarray([fixed_target(hands[0],hand,start,basis,1.,source['rotation'],translation).homogeneous
                          for hand in hands])
    time = np.asarray([row['quest_sample_s'] for row in rows])
    return targets,time-time[0]


def solve_start(model,start,offset,limits,*,start_rotation=None):
    target = model.pose(start)
    target.translation += offset
    if start_rotation is not None:
        target.rotation = start_rotation
    radius = math.radians(limits.joint_deg)
    lower = np.maximum(model.lower+JOINT_MARGIN_RAD,start-radius)
    upper = np.minimum(model.upper-JOINT_MARGIN_RAD,start+radius)
    posture_weight = .002

    def residual(q):
        error,_ = residual_jacobian(model,q,target,.14)
        return np.r_[error,posture_weight*(q-start)]

    def derivative(q):
        _,jacobian = residual_jacobian(model,q,target,.14)
        return np.vstack((jacobian,posture_weight*np.eye(len(start))))

    solved = least_squares(residual,start,jac=derivative,bounds=(lower,upper),max_nfev=80,
                           ftol=1e-9,xtol=1e-9,gtol=1e-9)
    error = errors(model,[solved.x],[target])
    record = dict(position_mm=error['position_peak_error_mm'],rotation_deg=error['rotation_peak_error_deg'],
                  peak_joint_shift_deg=float(np.max(np.abs(np.rad2deg(solved.x-start)))))
    if record['position_mm']>.4 or record['rotation_deg']>.35:
        record['rejection'] = 'start pose precision outside 0.4 mm / 0.35 degrees'
        return None,record
    corridor = Corridor(model,start,limits)
    try:
        corridor.check(solved.x)
        corridor.path(start,solved.x)
        corridor.path(solved.x,start)
    except (MotionRejected,ResearchRejected) as exc:
        record['rejection'] = str(exc)
        return None,record
    return solved.x,record


def shifted_poses(model,targets,offset):
    return [model.pin.SE3(pose[:3,:3],pose[:3,3]+offset) for pose in targets]


def test_shift(model,base_q,anchor,shift,trace,reference,raw_phase,limits,rotation,clearance):
    phase = np.asarray(trace['phase_s'])
    raw_pose = shifted_poses(model,reference,shift)
    targets = shifted_poses(model,np.asarray(trace['target_tcp']),shift)
    seeds = dict(original=base_q,shifted=base_q+anchor-base_q[0])
    path,attempts = fit(model,anchor,targets,seeds,limits.joint_deg,75,.18,original_hold=base_q[0])
    report,route = check_rebased_path(model,base_q[0],path,targets,raw_pose,phase,raw_phase,
                                      trace['sequence'],limits,rotation,clearance)
    report['attempts'] = attempts
    return report,route


def check_rebased_path(model,hold,path,targets,raw_pose,phase,raw_phase,sequences,limits,rotation,clearance):
    geometry = geometry_check(model,hold,path,limits,phase)
    raw_path = PchipInterpolator(phase,path,axis=0)(raw_phase)
    raw_geometry = geometry_check(model,hold,raw_path,limits,raw_phase)
    approach = np.linspace(hold,path[0],max(2,math.ceil(np.max(np.abs(path[0]-hold))/.01)+1))
    entry = geometry_check(model,hold,approach,limits,np.arange(len(approach))*CONTROL_PERIOD_S)
    # Check the complete excursion against the original HOLD, including the entry
    # ramp, instead of centering the external clearance at the prepositioned arm.
    dense_phase = np.unique(np.r_[raw_phase,phase,np.linspace(phase[0],phase[-1],4*len(phase))])
    dense_q = PchipInterpolator(phase,path,axis=0)(dense_phase)
    scope_q = np.vstack((approach,dense_q[1:]))
    meshes = geometry_bounds(model,model.geom,scope_q,up=rotation[:,1],mesh_vertices=True)
    summary = {axis:max(mesh[axis+'_bound_mm'] for mesh in meshes) for axis in ('down','horizontal','up')}
    exceeds = {axis:float(summary[axis]-1000*limit) for axis,limit in zip(('down','horizontal','up'),clearance)}
    admitted = all(check['first_geometry_rejection'] is None for check in (entry,geometry,raw_geometry))
    report = dict(fit_errors=errors(model,raw_path,raw_pose),geometry=geometry,entry_geometry=entry,
                  original_sample_geometry=raw_geometry,mesh_bounds_mm=summary,mesh_excess_mm=exceeds,
                  joint_span_from_original_hold_deg=float(np.max(np.abs(np.rad2deg(scope_q-hold)))),
                  admitted=admitted and max(exceeds.values())<=0.)
    return report,dict(phase_s=phase.tolist(),joints_rad=path.tolist(),approach_rad=approach.tolist(),
                       target_tcp=[t.homogeneous.tolist() for t in targets],sequence=sequences)


def wrist_centering(model,q,trace,reference,raw_phase,limits,rotation,nominal,reserved,output,clip,channel):
    """Shift the starting wrist angle and keep the same base-relative hand rotations."""
    poses = np.asarray(trace['target_tcp'])
    r0 = poses[0,:3,:3]
    center = Rotation.from_matrix(reference[:,:3,:3]@r0.T).mean()
    angle = float(np.rad2deg(center.magnitude()))
    result = dict(clip=clip,channel=channel,center_angle_deg=angle,trials=[],fits=[])
    for fraction in (.25,.50,.75,1.):
        roll = Rotation.from_rotvec(-fraction*center.as_rotvec()).as_matrix()
        offset = r0.T@roll@r0
        scheduled = poses.copy()
        raw = reference.copy()
        scheduled[:,:3,:3] = scheduled[:,:3,:3]@offset
        raw[:,:3,:3] = raw[:,:3,:3]@offset
        lateral,low,high = rigid_envelope(model,np.concatenate((scheduled,raw)),q[0],rotation)
        shift,requirements = offset_requirements(lateral,low,high,nominal)
        candidate = dict(fraction=fraction,initial_turn_deg=fraction*angle,rigid_nominal=requirements)
        result['trials'].append(candidate)
        if shift is None:
            continue
        if np.linalg.norm(shift)*1000.>limits.tcp_mm:
            candidate['start_rejection'] = 'minimum translation already outside TCP radius'
            continue
        anchor,quality = solve_start(model,q[0],rotation@shift,limits,start_rotation=scheduled[0,:3,:3])
        candidate['start'] = quality
        if anchor is None:
            continue
        metrics,path = test_shift(model,q,anchor,rotation@shift,dict(trace,target_tcp=scheduled.tolist()),
                                  raw,raw_phase,limits,rotation,reserved)
        filename = f'{clip}_{fraction:.2f}.json'
        document(output/filename,path)
        candidate.update(path=metrics,trace=filename)
        result['fits'].append(dict(trace=filename,fit_errors=metrics['fit_errors'],admitted=metrics['admitted'],
                                   operator_offset_mm=(1000*shift).tolist(),
                                   operator_wrist_offset_deg=np.rad2deg(-fraction*rotation.T@center.as_rotvec()).tolist()))
    return result


def refine_wrist(model,q,trace,reference,raw_phase,limits,rotation,reserved,seed,angles,output):
    """Recheck promising local start rotations on the full trajectory."""
    shift = rotation@np.asarray(seed['operator_offset_mm'])/1000.
    poses = np.asarray(trace['target_tcp'])
    r0 = poses[0,:3,:3]
    result = dict(clip=seed['clip'],channel=seed['channel'],seed_trace=seed['trace'],starts=[],fits=[])
    for angles_deg in angles:
        axis_angle = rotation@np.deg2rad(angles_deg)
        correction = r0.T@Rotation.from_rotvec(axis_angle).as_matrix()@r0
        scheduled = poses.copy()
        raw = reference.copy()
        scheduled[:,:3,:3] = scheduled[:,:3,:3]@correction
        raw[:,:3,:3] = raw[:,:3,:3]@correction
        anchor,quality = solve_start(model,q[0],shift,limits,start_rotation=scheduled[0,:3,:3])
        result['starts'].append(dict(operator_wrist_offset_deg=angles_deg,**quality))
        if anchor is None:
            continue
        metrics,path = test_shift(model,q,anchor,shift,dict(trace,target_tcp=scheduled.tolist()),
                                  raw,raw_phase,limits,rotation,reserved)
        filename = f'{seed["clip"]}_{len(result["fits"])+1:02d}.json'
        document(output/filename,path)
        result['fits'].append(dict(trace=filename,operator_offset_mm=seed['operator_offset_mm'],
                                   operator_wrist_offset_deg=angles_deg,**metrics))
        fit_errors = metrics['fit_errors']
        print(seed['clip'],angles_deg,round(fit_errors['position_rmse_mm'],3),
              round(fit_errors['rotation_rmse_deg'],3),'admitted',metrics['admitted'],flush=True)
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('fit',type=Path)
    parser.add_argument('--output',type=Path,required=True)
    parser.add_argument('--clearance-mm',type=float,nargs=3,metavar=('DOWN','HORIZONTAL','UP'),required=True)
    parser.add_argument('--reserve-mm',type=float,default=10.)
    parser.add_argument('--fit-attempts',type=int,default=5)
    parser.add_argument('--wrist-centering',action='store_true',help='compare start rotations while preserving orientation increments')
    parser.add_argument('--refine-from',type=Path,help='local wrist search from a previously admitted rebase directory')
    parser.add_argument('--wrist-rotation',type=float,action='append',nargs=3,metavar=('RIGHT','UP','BACK'),
                        help='rotation-vector offsets in degrees in calibrated operator axes, repeatable')
    parser.add_argument('--clip',action='append',help='restrict the study to named complete source clips')
    parser.add_argument('--operator-offset-mm',type=float,action='append',nargs=3,metavar=('RIGHT','UP','BACK'),
                        help='explicit candidate entry translations, used instead of a previous rebase')
    parser.add_argument('--target-joint-excursion-deg',type=float,
                        help='smaller target travel for encoder headroom inside the existing joint limit')
    parser.add_argument('--diagnostic-tcp-radius-mm',type=float,
                        help='what-if TCP radius for offline screening only')
    args = parser.parse_args()
    reserve = args.reserve_mm
    if not math.isfinite(reserve) or reserve<0 or not all(math.isfinite(lim) and lim>reserve for lim in args.clearance_mm):
        parser.error('clearance must exceed the nonnegative reserve in every direction')
    if args.fit_attempts<1:
        parser.error('perform at least one full inverse-kinematics attempt')
    local_wrist = bool(args.refine_from or args.operator_offset_mm)
    if (local_wrist!=bool(args.wrist_rotation) or (local_wrist and args.wrist_centering)
            or (args.refine_from and args.operator_offset_mm)):
        parser.error('use --wrist-rotation with either --refine-from or --operator-offset-mm')
    if args.wrist_rotation and any(not np.isfinite(angle).all() for angle in args.wrist_rotation):
        parser.error('wrist rotations must be finite')
    if args.operator_offset_mm and any(not np.isfinite(offset).all() for offset in args.operator_offset_mm):
        parser.error('entry translations must be finite')
    if args.target_joint_excursion_deg is not None and not 0.<args.target_joint_excursion_deg<=30.:
        parser.error('target joint excursion must be within (0, 30] degrees')
    if args.diagnostic_tcp_radius_mm is not None and not 0.<args.diagnostic_tcp_radius_mm<=300.:
        parser.error('diagnostic TCP radius must be within (0, 300] mm')
    nominal = np.asarray(args.clearance_mm)/1000.
    reserved = nominal-reserve/1000.
    prior = json.loads((args.fit/'results.json').read_text())
    if args.clip and not set(args.clip)<=set(clip['id'] for clip in prior['clips']):
        parser.error('the fit does not contain each selected clip')
    experiment = Path(prior['source'])
    source = json.loads((experiment/'experiment.json').read_text())
    labels = {row['clip_id']:row for row in source['clips']}
    report = dict(source=str(args.fit.resolve()),clearance_mm=args.clearance_mm,reserve_mm=reserve,clips=[])
    if args.target_joint_excursion_deg is not None:
        report['target_joint_excursion_deg'] = args.target_joint_excursion_deg
    if args.diagnostic_tcp_radius_mm is not None:
        report['diagnostic_tcp_radius_mm'] = args.diagnostic_tcp_radius_mm
    refine = {}
    if args.refine_from:
        previous = json.loads((args.refine_from/'results.json').read_text())
        if Path(previous['source']).resolve()!=args.fit.resolve():
            parser.error('refinement must use the same original fit')
        for row in previous['clips']:
            admitted = [entry for entry in row['fits'] if entry['admitted']]
            if admitted:
                seed = min(admitted,key=lambda entry:entry['fit_errors']['position_rmse_mm'])
                refine[row['clip']] = dict(seed,clip=row['clip'],channel=row['channel'])
        if not refine:
            parser.error('no admitted start pose to refine')
        report['seed_rebase'] = str(args.refine_from.resolve())
    args.output.mkdir(parents=True,exist_ok=False)
    arms = {}
    for clip in prior['clips']:
        if args.clip and clip['id'] not in args.clip:
            continue
        if args.refine_from and clip['id'] not in refine:
            continue
        channel = clip['channel']
        manifest = source['device_manifest'][channel]
        if channel not in arms:
            model = configured_model(manifest)
            model.certify_adjacent_clearance()
            arms[channel] = (model,load_arm(Path(source['session']),channel),load_site_rotation(channel))
        model,events,rotation = arms[channel]
        chosen = clip['results'][0]
        trace = json.loads((args.fit/chosen['trace']).read_text())
        q = np.asarray(trace['joints_rad'])
        reference,raw_phase = raw_reference(model,q[0],events,manifest,dict(clip,press=labels[clip['id']]['press']))
        joint_bound = chosen['joint_bound_deg']
        if args.target_joint_excursion_deg is not None:
            joint_bound = min(joint_bound,args.target_joint_excursion_deg)
        radius = clip['radius_mm'] if args.diagnostic_tcp_radius_mm is None else args.diagnostic_tcp_radius_mm
        limits = Limits(radius,180.,joint_bound,100.,30.,10)
        if args.refine_from:
            outcome = refine_wrist(model,q,trace,reference,raw_phase,limits,rotation,reserved,
                                   refine[clip['id']],args.wrist_rotation,args.output)
            report['clips'].append(outcome)
            document(args.output/'results.json',report)
            continue
        if args.operator_offset_mm:
            outcome = dict(clip=clip['id'],channel=channel,starts=[],fits=[])
            for index,position in enumerate(args.operator_offset_mm,1):
                folder = args.output/f'{clip["id"]}_offset_{index:02d}'
                folder.mkdir()
                seed = dict(clip=clip['id'],channel=channel,trace=chosen['trace'],operator_offset_mm=position)
                attempt = refine_wrist(model,q,trace,reference,raw_phase,limits,rotation,reserved,seed,
                                       args.wrist_rotation,folder)
                outcome['starts'].extend(dict(start,operator_offset_mm=position) for start in attempt['starts'])
                outcome['fits'].extend(dict(proposal,trace=str(Path(folder.name)/proposal['trace']))
                                       for proposal in attempt['fits'])
            report['clips'].append(outcome)
            document(args.output/'results.json',report)
            continue
        if args.wrist_centering:
            outcome = wrist_centering(model,q,trace,reference,raw_phase,limits,rotation,nominal,reserved,
                                      args.output,clip['id'],channel)
            report['clips'].append(outcome)
            document(args.output/'results.json',report)
            continue
        both_grids = np.concatenate((reference,np.asarray(trace['target_tcp'])))
        displacement = (both_grids[:,:3,3]-model.pose(q[0]).translation)@rotation
        diameter = float(np.max(distance.pdist(displacement)))
        result = dict(clip=clip['id'],channel=channel,site_tcp_radius_mm=clip['radius_mm'],
                      tested_tcp_radius_mm=radius,
                      tcp_diameter_mm=diameter*1000.,starts=[],fits=[])
        report['clips'].append(result)
        if diameter*1000.>2*radius+1e-6:
            result['rejection'] = 'TCP diameter exceeds the tested workspace diameter'
            document(args.output/'results.json',report)
            continue
        lateral,bottom,top = rigid_envelope(model,both_grids,q[0],rotation)
        minimum,requirements = offset_requirements(lateral,bottom,top,reserved)
        unreserved,nominal_requirements = offset_requirements(lateral,bottom,top,nominal)
        result.update(rigid_reserved=requirements,rigid_unreserved=nominal_requirements)
        if unreserved is None:
            document(args.output/'results.json',report)
            continue
        # Explore small changes of the suggested offset within the same fixture.
        # Some equivalent minimum-translation poses are near a joint boundary.
        seed = minimum if minimum is not None else unreserved
        vertical_interval = np.asarray(nominal_requirements['vertical_offset_interval_mm'])/1000.
        heights = np.unique([seed[1],np.mean(vertical_interval),np.clip(0.,*vertical_interval)])
        offsets = [np.array([seed[0]+x,y,seed[2]+z]) for y in heights
                   for x in (-.040,-.020,-.010,0.,.010,.020,.040)
                   for z in (-.040,-.020,-.010,0.,.010,.020,.040)]
        viable = []
        for position in sorted(offsets,key=np.linalg.norm):
            side = np.linalg.norm(lateral+position[[0,2]],axis=1).max()
            tcp_radius = np.linalg.norm(displacement+position,axis=1).max()
            if side>nominal[1]+1e-8 or 1000*tcp_radius>radius+1e-6:
                continue
            anchor,quality = solve_start(model,q[0],rotation@position,limits)
            result['starts'].append(dict(operator_offset_mm=(1000*position).tolist(),**quality))
            if anchor is not None:
                # Retain some margin for both a different elbow posture and interpolation.
                score = max((side-reserved[1])*1000,0.)+.1*np.linalg.norm(position)*1000
                viable.append((score,position,anchor))
        for index,(_,position,anchor) in enumerate(sorted(viable,key=lambda item:item[0])[:args.fit_attempts],1):
            fitted,path = test_shift(model,q,anchor,rotation@position,trace,reference,raw_phase,limits,rotation,reserved)
            fitted['within_stated_mesh_limits'] = all(
                fitted['mesh_bounds_mm'][axis]<=1000*limit
                for axis,limit in zip(('down','horizontal','up'),nominal)
            )
            name = f'{clip["id"]}_{index:02d}.json'
            document(args.output/name,path)
            result['fits'].append(dict(operator_offset_mm=(1000*position).tolist(),trace=name,**fitted))
            print(clip['id'],index,np.round(position*1000,1),fitted['mesh_bounds_mm'],
                  'admitted',fitted['admitted'],flush=True)
        document(args.output/'results.json',report)
    if not (args.output/'results.json').exists():
        document(args.output/'results.json',report)


if __name__=='__main__':
    main()
