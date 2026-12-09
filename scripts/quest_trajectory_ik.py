#!/usr/bin/env python3
"""Fit whole recorded Quest poses with a joint-bounded, continuous offline IK path."""

import argparse
import json
import math
from pathlib import Path

import numpy as np
from scipy.interpolate import PchipInterpolator
from scipy.optimize import least_squares
from scipy.sparse import block_diag, csr_matrix, eye, kron, vstack

from auto_research_teleop import ARMS, clutch_segments, configured_model, load_arm, replay_window
from nero_research_round import Corridor, Limits, ResearchRejected
from nero_safe_teleop import JOINT_MARGIN_RAD, MotionRejected, ROOT
from quest_episode import document
from quest_geometry_screen import site_radii
from quest_input_retime import sample_path, simulate
from quest_stance import fixed_target, head_relative_grip
from quest_timing_report import read_rows


def residual_jacobian(model,q,target,rotation_weight):
    pin=model.pin
    pose=model.pose(q)
    relative=target.rotation.T@pose.rotation
    local=pin.computeFrameJacobian(model.model,model.data,q,model.frame,pin.ReferenceFrame.LOCAL_WORLD_ALIGNED)
    value=np.r_[pose.translation-target.translation,rotation_weight*pin.log3(relative)]
    jac=np.vstack((local[:3], rotation_weight*pin.Jlog3(relative)@pose.rotation.T@local[3:]))
    return value,jac


class TrajectoryObjective:
    def __init__(self,model,anchor,targets,difference_weights):
        self.model,self.anchor,self.targets=model,anchor,targets
        self.difference_weights = [(degree,weight) for degree,weight in enumerate(difference_weights,1) if weight]
        identity=np.eye(len(targets))[:,1:]
        differences = [csr_matrix(np.diff(identity,n=degree,axis=0)*weight)
                       for degree,weight in self.difference_weights]
        self.continuity=kron(vstack(differences),eye(len(anchor)),format='csr')
        self.previous=None

    def update(self,x):
        if self.previous is not None and np.array_equal(x,self.previous):
            return
        self.previous=x.copy()
        q=np.vstack((self.anchor,x.reshape(-1,len(self.anchor))))
        pairs=[residual_jacobian(self.model,pose,target,.14)
               for pose,target in zip(q[1:],self.targets[1:])]
        residuals,jacobians=zip(*pairs)
        differences = [np.diff(q,n=degree,axis=0).ravel()*weight for degree,weight in self.difference_weights]
        self.error=np.concatenate((*residuals,*differences))
        self.jacobian=vstack((block_diag(jacobians,format='csr'),self.continuity),format='csr')

    def residual(self,x):
        self.update(x)
        return self.error

    def derivative(self,x):
        self.update(x)
        return self.jacobian


def fit(model,anchor,targets,seeds,excursion,max_evaluations,third_difference_weight=0.,*,original_hold=None):
    bound=math.radians(excursion)
    center = anchor if original_hold is None else original_hold
    lower=np.maximum(center-bound,model.lower+JOINT_MARGIN_RAD)
    upper=np.minimum(center+bound,model.upper-JOINT_MARGIN_RAD)
    if np.any(lower>=upper) or np.any((anchor<lower-1e-10) | (anchor>upper+1e-10)):
        raise ValueError('joint envelope does not admit a movable path')
    objective=TrajectoryObjective(model,anchor,targets,(.010,.030,third_difference_weight))
    bounds=(np.tile(lower,len(targets)-1),np.tile(upper,len(targets)-1))
    best=None
    attempts=[]
    for name,seed in seeds.items():
        result=least_squares(objective.residual,np.clip(seed[1:],lower,upper).ravel(),
                             jac=objective.derivative,bounds=bounds,method='trf',tr_solver='lsmr',
                             max_nfev=max_evaluations,ftol=1e-6,xtol=1e-6,gtol=1e-7)
        attempts.append(dict(seed=name,evaluations=result.nfev,cost=float(result.cost),converged=bool(result.success)))
        if best is None or result.cost<best.cost:
            best=result
    return np.vstack((anchor,best.x.reshape(-1,len(anchor)))),attempts


def alternate_posture(model,anchor,offset_deg):
    """Move in the local redundancy direction while holding the starting TCP."""
    target=model.pose(anchor)
    jac=model.pin.computeFrameJacobian(model.model,model.data,anchor,model.frame,model.pin.ReferenceFrame.LOCAL)
    axis=np.linalg.svd(jac,full_matrices=True)[2][-1]
    # Keep the sign of branch labels reproducible if LAPACK changes SVD sign.
    axis*=math.copysign(1.,axis[np.argmax(np.abs(axis))])
    requested=math.radians(offset_deg)/np.max(np.abs(axis))
    window=math.radians(10.)
    lower=np.maximum(anchor-window,model.lower+JOINT_MARGIN_RAD)
    upper=np.minimum(anchor+window,model.upper-JOINT_MARGIN_RAD)
    if np.any(lower>=upper):
        raise ValueError('alternate posture cannot fit in the starting joint corridor')

    def objective(q):
        value,_=residual_jacobian(model,q,target,.14)
        return np.r_[value,.14*(axis@(q-anchor)-requested)]

    solved=least_squares(objective,np.clip(anchor+requested*axis,lower,upper),bounds=(lower,upper),
                         max_nfev=50,gtol=1e-10)
    actual=model.pose(solved.x)
    position_mm=float(np.linalg.norm(actual.translation-target.translation)*1000.)
    angle_deg=float(np.rad2deg(np.linalg.norm(model.pin.log3(target.rotation.T@actual.rotation))))
    record=dict(requested_offset_deg=offset_deg,position_mm=position_mm,rotation_deg=angle_deg,
                joint_peak_offset_deg=float(np.max(np.abs(np.rad2deg(solved.x-anchor)))))
    if position_mm>.25 or angle_deg>.25:
        record['rejection']='alternate posture precision failed'
        return None,record
    corridor=Corridor(model,anchor,Limits(45.,12.,10.,70.,20.,10))
    try:
        corridor.check(solved.x)
        corridor.path(anchor,solved.x)
        corridor.path(solved.x,anchor)
    except (MotionRejected,ResearchRejected) as exc:
        record['rejection']=str(exc)
        return None,record
    return solved.x,record


def errors(model,path,targets):
    positions,rotations=[],[]
    for q,target in zip(path,targets):
        tcp=model.pose(q)
        positions.append(float(np.linalg.norm(tcp.translation-target.translation)*1000.))
        rotations.append(float(np.rad2deg(np.linalg.norm(model.pin.log3(target.rotation.T@tcp.rotation)))))
    return dict(position_rmse_mm=float(np.sqrt(np.mean(np.square(positions)))),
                position_peak_error_mm=max(positions),
                rotation_rmse_deg=float(np.sqrt(np.mean(np.square(rotations)))),
                rotation_peak_error_deg=max(rotations),
                position_error_mm=positions,rotation_error_deg=rotations)


def geometry_check(model,origin,path,limits,phase):
    corridor=Corridor(model,origin,limits)
    pose=model.pose(path[0])
    time_floor=[]
    failure=None
    for i,(before,after) in enumerate(zip(path,path[1:]),1):
        try:
            next_pose=corridor.check(after)
            corridor.path(before,after)
            corridor.path(after,before)
        except (MotionRejected,ResearchRejected) as exc:
            failure=dict(tick=i,original_phase_s=float(phase[i]),reason=str(exc))
            break
        time_floor.append(corridor.minimum_step_time(before,after,pose,next_pose))
        pose=next_pose
    raw_intervals=np.diff(phase)[:len(time_floor)]
    lower_time=float(np.maximum(raw_intervals,time_floor).sum())
    scale=max(1.,max(np.asarray(time_floor)/raw_intervals,default=1.))
    return dict(first_geometry_rejection=failure,verified_steps=len(time_floor),
                piecewise_speed_time_floor_s=lower_time if failure is None else None,
                uniform_speed_time_floor_s=float(phase[-1]*scale) if failure is None else None)


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('experiment',type=Path,help='offline experiment used for source labels and nominal IK seed')
    parser.add_argument('--clip',action='append',required=True)
    parser.add_argument('--joint-deg',type=float,nargs='+',default=(30.,))
    parser.add_argument('--anchor-offset',type=float,nargs='+',default=(0.,),
                        help='offline signed maximum-joint offsets along the starting pose null space')
    parser.add_argument('--max-evaluations',type=int,default=75)
    parser.add_argument('--third-difference-weight',type=float,default=0.,
                        help='penalty on third joint differences in source phase (metres per radian)')
    parser.add_argument('--output',type=Path,required=True)
    args=parser.parse_args()
    if args.max_evaluations<1:
        parser.error('at least one optimization evaluation is required')
    if not all(math.isfinite(bound) and 0.<bound<=30. for bound in args.joint_deg):
        parser.error('joint excursion must stay within the 30 degree research limit')
    if not all(math.isfinite(offset) and abs(offset)<=10. for offset in args.anchor_offset):
        parser.error('alternate starting postures must stay within 10 degrees')
    if not math.isfinite(args.third_difference_weight) or args.third_difference_weight<0.:
        parser.error('third-difference weight must be nonnegative and finite')
    source=json.loads((args.experiment/'experiment.json').read_text())
    results=json.loads((args.experiment/'results.json').read_text())
    chosen={item['clip_id']:item for item in results if item['candidate']=='current' and item['clip_id'] in args.clip}
    if set(chosen)!=set(args.clip):
        parser.error('each requested clip must have a current result')
    out=args.output.resolve()
    out.mkdir(parents=True,exist_ok=False)
    radii=site_radii(json.loads((ROOT/'config/live_site.json').read_text()))
    session=Path(source['session'])
    report=dict(method=('Fit the full original phase at 50 Hz with a sparse joint-bounded least-squares solver. '
                        'Keep the initial pose fixed and penalize joint steps and curvature. Check all original '
                        'Quest samples against a shape-preserving interpolation of the resulting joint path. '
                        'Time floors use position and joint velocity only, with no acceleration or jerk. '
                        'This study issues no CAN frames and does not establish real environment clearance.'),
                source=str(args.experiment.resolve()),difference_weights_m_rad=[.010,.030,args.third_difference_weight],
                clips=[])
    for arm in dict.fromkeys(item['arm'] for item in chosen.values()):
        device=source['device_manifest'][arm]
        model=configured_model(device)
        model.certify_adjacent_clearance()
        events=load_arm(session,arm)
        presses={(s[0]['sequence'],r['sequence']):(s,r) for s,r in clutch_segments(events['quest_input'],arm)}
        for name,item in chosen.items():
            if item['arm']!=arm:
                continue
            original_anchor=np.asarray(item['initial_q_rad'])
            samples,release=presses[item['press'],item['release']]
            rows,_=replay_window(samples,release,item)
            hands,phase,sequence=sample_path(rows,arm,1)
            raw_phase=np.array([r['quest_sample_s'] for r in rows])-rows[0]['quest_sample_s']
            raw=[head_relative_grip(r['transforms'],ARMS[arm][0]) for r in rows]
            axes=max((r for r in events['axes_ready'] if r['host_monotonic_ns']<=samples[0]['received_ns']),
                     key=lambda r:r['host_monotonic_ns'],default=device)
            basis=np.asarray(axes['base_from_head'])
            translation=np.asarray(axes.get('translation_from_head',axes['base_from_head']))
            rotate=device['rotation']
            existing=list(read_rows(args.experiment/item['log']))
            previous_phase=np.asarray([r['sample_s'] for r in existing])-rows[0]['quest_sample_s']
            current=np.column_stack([np.interp(phase,previous_phase,col) for col in np.asarray([r['q'] for r in existing]).T])
            slow_hands,slow_phase,_=sample_path(rows,arm,5)
            clip=dict(id=name,channel=arm,initial_joints_rad=original_anchor.tolist(),source_first_sequence=rows[0]['sequence'],
                      source_last_sequence=rows[-1]['sequence'],raw_samples=len(rows),control_samples=len(phase),
                      raw_phase_s=raw_phase.tolist(),
                      radius_mm=radii[arm],results=[],starting_postures=[])
            for offset in args.anchor_offset:
                anchor,posture=(alternate_posture(model,original_anchor,offset) if offset else
                                (original_anchor,dict(requested_offset_deg=0.,position_mm=0.,rotation_deg=0.,joint_peak_offset_deg=0.)))
                clip['starting_postures'].append(posture)
                if anchor is None:
                    continue
                start=model.pose(anchor)
                targets=[fixed_target(hands[0],h,start,basis,1.,rotate,translation) for h in hands]
                raw_targets=[fixed_target(hands[0],h,start,basis,1.,rotate,translation) for h in raw]
                slower,_=simulate(model,anchor,dict(basis=basis,translation_basis=translation,rotation=rotate,
                                                   posture_origin_rad=anchor.tolist(),ik_iterations=3),slow_hands)
                retimed=np.column_stack([np.interp(phase,slow_phase[:len(slower)],col) for col in slower.T])
                seeds=dict(current=current+anchor-original_anchor,retimed=retimed)
                for excursion in args.joint_deg:
                    limits=Limits(radii[arm],180.,excursion,100.,30.,10)
                    fitted,attempts=fit(model,anchor,targets,seeds,excursion,args.max_evaluations,args.third_difference_weight)
                    raw_fitted=PchipInterpolator(phase,fitted,axis=0)(raw_phase)
                    metrics=errors(model,raw_fitted,raw_targets)
                    geometry=geometry_check(model,anchor,fitted,limits,phase)
                    raw_check=geometry_check(model,anchor,raw_fitted,limits,raw_phase)
                    suffix=f'{excursion:g}deg' if not offset else f'{excursion:g}deg_start_{offset:+g}'
                    record=dict(joint_bound_deg=excursion,starting_posture_offset_deg=offset,metrics=metrics,
                                geometry=geometry,original_sample_geometry=raw_check,attempts=attempts,
                                peak_joint_offset_deg=float(np.max(np.abs(np.rad2deg(fitted-anchor)))),
                                trace=f'{name}_{suffix}.json')
                    document(out/record['trace'],dict(phase_s=phase.tolist(),sequence=sequence,joints_rad=fitted.tolist(),
                                                      target_tcp=[t.homogeneous.tolist() for t in targets]))
                    clip['results'].append(record)
                    print(name,offset,excursion,'RMSE',round(metrics['position_rmse_mm'],3),
                          round(metrics['rotation_rmse_deg'],3),'geometry',raw_check['first_geometry_rejection'],flush=True)
            report['clips'].append(clip)
    document(out/'results.json',report)


if __name__=='__main__':
    main()
