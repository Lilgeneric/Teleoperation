#!/usr/bin/env python3
"""Fit a relocated Quest path and its clutch-start joints together, offline."""

import argparse
import json
import math
from pathlib import Path

import numpy as np
from scipy.optimize import least_squares
from scipy.sparse import block_diag, csr_matrix, diags, hstack, kron, vstack

from auto_research_teleop import configured_model, load_arm
from nero_research_round import Limits
from nero_safe_teleop import JOINT_MARGIN_RAD, load_site_rotation
from quest_clearance_rebase import check_rebased_path, hull_vertices, raw_reference
from quest_episode import document


def offsets(poses):
    """The source displacement and base-frame rotation increment at every sample."""
    return poses[:,:3,3]-poses[0,:3,3], poses[:,:3,:3]@poses[0,:3,:3].T


def referenced_poses(pin,anchor,poses):
    positions,rotations = offsets(poses)
    return [pin.SE3(rotation@anchor.rotation,anchor.translation+position)
            for position,rotation in zip(positions,rotations)]


class MeshClearancePenalty:
    """Guide joint fitting away from the directional limits of the original HOLD."""

    def __init__(self,model,hold,up,clearance):
        self.model = model
        self.up = up
        self.clearance = clearance
        local = {}
        for obj in model.geom.geometryObjects:
            if obj.parentJoint:
                points = np.asarray(obj.geometry.vertices())
                local.setdefault(obj.parentJoint,[]).append(points@obj.placement.rotation.T+obj.placement.translation)
        model.pin.forwardKinematics(model.model,model.data,hold)
        self.meshes = []
        for joint,shapes in local.items():
            points = hull_vertices(np.vstack(shapes))
            placement = model.data.oMi[joint]
            reference = points@placement.rotation.T+placement.translation
            self.meshes.append((joint,points,reference))

    def evaluate(self,q):
        model,pin = self.model,self.model.pin
        pin.computeJointJacobians(model.model,model.data,q)
        excess = np.zeros(3)
        derivatives = np.zeros((3,len(q)))
        for joint,points,reference in self.meshes:
            placement = model.data.oMi[joint]
            relative = points@placement.rotation.T
            delta = relative+placement.translation-reference
            height = delta@self.up
            lateral = delta-height[:,None]*self.up
            radius = np.linalg.norm(lateral,axis=1)
            indices = np.array([height.argmin(),radius.argmax(),height.argmax()])
            margins = np.array([-height[indices[0]],radius[indices[1]],height[indices[2]]])-self.clearance
            active = np.flatnonzero(margins>excess)
            if not len(active):
                continue
            jacobian = pin.getJointJacobian(model.model,model.data,joint,pin.ReferenceFrame.LOCAL_WORLD_ALIGNED)
            gradients = np.stack((-self.up,np.zeros(3),self.up))
            if 1 in active:
                gradients[1] = lateral[indices[1]]/radius[indices[1]]
            for axis in active:
                offset = relative[indices[axis]]
                point_jacobian = jacobian[:3]+np.cross(jacobian[3:].T,offset).T
                derivatives[axis] = gradients[axis]@point_jacobian
            excess[active] = margins[active]
        return excess,derivatives


class JointStartObjective:
    """Retain every source increment while allowing a single shared starting pose."""

    def __init__(self,model,hold,poses,radius_m,mesh_penalty=None,joint_velocity_weight=None,rotation_weight=.14):
        self.model = model
        self.hold = hold
        self.hold_position = model.pose(hold).translation.copy()
        self.positions,self.rotations = offsets(poses)
        self.mesh_penalty = mesh_penalty
        self.radius = radius_m if mesh_penalty is None else max(.001,radius_m-.003)
        self.radial_weight = 3. if mesh_penalty is None else 8.
        self.rotation_weight = rotation_weight
        velocity_weights = np.full(len(hold),.010) if joint_velocity_weight is None else joint_velocity_weight
        difference_weights = (velocity_weights,np.full(len(hold),.030),np.full(len(hold),.18))
        identity = np.eye(len(poses))
        differences = [kron(csr_matrix(np.diff(identity,n=degree,axis=0)),diags(weights),format='csr')
                       for degree,weights in enumerate(difference_weights,1)]
        self.continuity = vstack(differences,format='csr')
        self.previous = None

    def update(self,x):
        if self.previous is not None and np.array_equal(x,self.previous):
            return
        self.previous = x.copy()
        model = self.model
        pin = model.pin
        q = x.reshape(-1,len(self.hold))
        poses = [model.pose(point) for point in q]
        jacobians = [pin.computeFrameJacobian(model.model,model.data,point,model.frame,
                                              pin.ReferenceFrame.LOCAL_WORLD_ALIGNED) for point in q]
        anchor,anchor_j = poses[0],jacobians[0]
        pose_errors,anchor_derivatives,waypoint_derivatives = [],[],[]
        clearance_errors,clearance_derivatives = [],[]
        for i,(pose,jacobian) in enumerate(zip(poses,jacobians)):
            radial = pose.translation-self.hold_position
            distance = np.linalg.norm(radial)
            by_radius = self.radial_weight*max(0.,distance-self.radius)
            radial_gradient = (self.radial_weight*(radial@jacobian[:3])/distance if distance>self.radius
                               else np.zeros(len(self.hold)))
            if self.mesh_penalty is None:
                clearance_errors.append(np.array([by_radius]))
                clearance_derivatives.append(radial_gradient[None,:])
            else:
                bounds,gradient = self.mesh_penalty.evaluate(q[i])
                clearance_errors.append(np.r_[by_radius,8.*bounds])
                clearance_derivatives.append(np.vstack((radial_gradient,8.*gradient)))
            if i==0:
                continue
            rotation = self.rotations[i]
            error_rotation = (rotation@anchor.rotation).T@pose.rotation
            derivative = self.rotation_weight*pin.Jlog3(error_rotation)@pose.rotation.T
            pose_errors.append(np.r_[pose.translation-anchor.translation-self.positions[i],
                                     self.rotation_weight*pin.log3(error_rotation)])
            anchor_derivatives.append(np.vstack((-anchor_j[:3],-derivative@rotation@anchor_j[3:])))
            waypoint_derivatives.append(np.vstack((jacobian[:3],derivative@jacobian[3:])))
        coupling = hstack((csr_matrix(np.vstack(anchor_derivatives)),block_diag(waypoint_derivatives)),format='csr')
        self.error = np.concatenate((*pose_errors,*clearance_errors,self.continuity@x))
        self.jacobian = vstack((coupling,block_diag(clearance_derivatives),self.continuity),format='csr')

    def residual(self,x):
        self.update(x)
        return self.error

    def derivative(self,x):
        self.update(x)
        return self.jacobian


def fit_joint_start(model,hold,poses,seed,limits,repeats,max_evaluations,mesh_penalty=None,
                    diagnostic_joint_deg=None,diagnostic_tcp_radius_mm=None,joint_velocity_weight=None,rotation_weight=.14):
    joint_bound = np.deg2rad(limits.joint_deg if diagnostic_joint_deg is None else diagnostic_joint_deg)
    lower = np.maximum(hold-joint_bound,model.lower+JOINT_MARGIN_RAD)
    upper = np.minimum(hold+joint_bound,model.upper-JOINT_MARGIN_RAD)
    rng = np.random.default_rng(20261208)
    fit_radius = limits.tcp_mm if diagnostic_tcp_radius_mm is None else diagnostic_tcp_radius_mm
    objective = JointStartObjective(model,hold,poses,fit_radius/1000.,mesh_penalty,joint_velocity_weight,rotation_weight)
    bounds = np.tile(lower,len(poses)),np.tile(upper,len(poses))
    for repeat in range(repeats):
        offset = np.zeros(len(hold)) if repeat==0 else rng.uniform(-.65,.65,len(hold))*joint_bound
        solved = least_squares(objective.residual,np.clip(seed+offset,lower,upper).ravel(),
                               jac=objective.derivative,bounds=bounds,method='trf',tr_solver='lsmr',
                               max_nfev=max_evaluations,ftol=1e-6,xtol=1e-6,gtol=1e-7)
        yield solved.x.reshape(seed.shape),dict(evaluations=solved.nfev,cost=float(solved.cost),
                                                 converged=bool(solved.success),
                                                 seed_offsets_deg=np.rad2deg(offset).tolist())


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('fit',type=Path)
    parser.add_argument('--clip',action='append',required=True)
    parser.add_argument('--clearance-mm',type=float,nargs=3,required=True,metavar=('DOWN','HORIZONTAL','UP'))
    parser.add_argument('--reserve-mm',type=float,default=10.)
    parser.add_argument('--repeats',type=int,default=6)
    parser.add_argument('--max-evaluations',type=int,default=85)
    parser.add_argument('--constrain-fit-clearance',action='store_true',
                        help='guide least squares with the modeled directional mesh limits')
    parser.add_argument('--fit-buffer-mm',type=float,default=4.,
                        help='numerical inward mesh guide inside the independently checked clearance')
    parser.add_argument('--diagnostic-joint-deg',type=float,nargs='+',
                        help='offline fit bounds, one value or J1 through J7, with original admission checks')
    parser.add_argument('--diagnostic-tcp-radius-mm',type=float,
                        help='offline fit radius with original hard TCP admission checks')
    parser.add_argument('--joint-velocity-weight',type=float,nargs=7,metavar=('J1','J2','J3','J4','J5','J6','J7'),
                        help='per-joint first-difference residual weights in metres per radian')
    parser.add_argument('--rotation-weight',type=float,default=.14,help='orientation residual weight in metres per radian')
    parser.add_argument('--seed-rebase',type=Path,help='warm-start from an admitted path on the same input clock')
    parser.add_argument('--output',type=Path,required=True)
    args = parser.parse_args()
    clearance = np.asarray(args.clearance_mm)-args.reserve_mm
    if not np.isfinite(clearance).all() or np.any(clearance<=0.) or args.reserve_mm<0.:
        parser.error('clearance must exceed the nonnegative reserve in every direction')
    if min(args.repeats,args.max_evaluations)<1:
        parser.error('at least one repeat and one optimization evaluation are required')
    if not math.isfinite(args.fit_buffer_mm) or not 0.<=args.fit_buffer_mm<clearance.min():
        parser.error('fit buffer must be nonnegative and leave positive directional clearance')
    diagnostic = args.diagnostic_joint_deg
    if diagnostic is not None:
        if len(diagnostic) not in (1,7) or any(not 0.<value<=90. for value in diagnostic):
            parser.error('diagnostic joint excursion requires one or seven values in (0, 90] degrees')
        diagnostic = diagnostic[0] if len(diagnostic)==1 else diagnostic
    if args.diagnostic_tcp_radius_mm is not None and not 0.<args.diagnostic_tcp_radius_mm<=300.:
        parser.error('diagnostic TCP radius must be within (0, 300] mm')
    if args.joint_velocity_weight and any(not math.isfinite(value) or value<0. for value in args.joint_velocity_weight):
        parser.error('joint velocity weights must be finite and nonnegative')
    if not math.isfinite(args.rotation_weight) or args.rotation_weight<=0.:
        parser.error('rotation weight must be finite and positive')
    prior = json.loads((args.fit/'results.json').read_text())
    experiment = Path(prior['source'])
    source = json.loads((experiment/'experiment.json').read_text())
    labels = {row['clip_id']:row for row in source['clips']}
    if not set(args.clip)<=set(clip['id'] for clip in prior['clips']):
        parser.error('the fit does not contain each selected clip')
    warm = None
    if args.seed_rebase:
        warm = json.loads((args.seed_rebase/'results.json').read_text())
        if Path(warm['source'])!=args.fit.resolve():
            parser.error('warm start and input must come from the same fitted experiment')
    args.output.mkdir(parents=True,exist_ok=False)
    result = dict(source=str(args.fit.resolve()),clearance_mm=args.clearance_mm,reserve_mm=args.reserve_mm,
                  method=('Joint-box-constrained least squares at the original 50 Hz phases. Fit the first '
                          'TCP and the subsequent joint path together. Targets retain all source increments. '
                          'A soft TCP radius penalty guides the search. The final check uses the existing '
                          'hard corridor and full mesh bounds relative to the original HOLD. No hardware output.'),
                  mesh_clearance_guide=args.constrain_fit_clearance,fit_buffer_mm=args.fit_buffer_mm,
                  diagnostic_joint_deg=diagnostic,diagnostic_tcp_radius_mm=args.diagnostic_tcp_radius_mm,
                  joint_velocity_weight=args.joint_velocity_weight,rotation_weight=args.rotation_weight,
                  seed_rebase=str(args.seed_rebase.resolve()) if args.seed_rebase else None,clips=[])
    for clip in prior['clips']:
        name,channel = clip['id'],clip['channel']
        if name not in args.clip:
            continue
        manifest = source['device_manifest'][channel]
        model = configured_model(manifest)
        if not model.certify_adjacent_clearance():
            raise ValueError('adjacent clearance certificate did not cover a configured pair')
        rotation = load_site_rotation(channel)
        hold = np.asarray(clip['initial_joints_rad'])
        first = clip['results'][0]
        limits = Limits(clip['radius_mm'],180.,min(29.5,first['joint_bound_deg']),100.,30.,10)
        trace = json.loads((args.fit/first['trace']).read_text())
        phase,poses,seed = (np.asarray(trace[key]) for key in ('phase_s','target_tcp','joints_rad'))
        if warm:
            candidates = [row for saved in warm['clips'] if saved['clip']==name for row in saved['fits'] if row['admitted']]
            if not candidates:
                raise ValueError(f'{name} has no admitted warm start')
            best = min(candidates,key=lambda row:row['fit_errors']['position_rmse_mm'])
            path = json.loads((args.seed_rebase/best['trace']).read_text())
            if path['phase_s']!=trace['phase_s'] or path['approach_rad'][0]!=hold.tolist():
                raise ValueError(f'{name} warm start has changed input phase or HOLD')
            seed = np.asarray(path['joints_rad'])
        events = load_arm(Path(source['session']),channel)
        raw,raw_phase = raw_reference(model,hold,events,manifest,dict(clip,press=labels[name]['press']))
        trial = dict(clip=name,channel=channel,fits=[])
        result['clips'].append(trial)
        # The mesh guide is kept slightly inward to balance fit residuals.
        # Admission relies on the separate hard checks below.
        guide = (MeshClearancePenalty(model,hold,rotation[:,1],(clearance-args.fit_buffer_mm)/1000.)
                 if args.constrain_fit_clearance else None)
        for index,(path,attempt) in enumerate(fit_joint_start(model,hold,poses,seed,limits,
                                                               args.repeats,args.max_evaluations,guide,
                                                               diagnostic,args.diagnostic_tcp_radius_mm,
                                                               args.joint_velocity_weight,args.rotation_weight),1):
            anchor = model.pose(path[0])
            planned = referenced_poses(model.pin,anchor,poses)
            raw_targets = referenced_poses(model.pin,anchor,raw)
            check,route = check_rebased_path(model,hold,path,planned,raw_targets,phase,raw_phase,trace['sequence'],
                                             limits,rotation,clearance/1000.)
            filename = f'{name}_{index:02d}.json'
            document(args.output/filename,route)
            original = model.pose(hold)
            wrist = np.rad2deg(rotation.T@model.pin.log3(anchor.rotation@original.rotation.T))
            offset = 1000.*rotation.T@(anchor.translation-original.translation)
            trial['fits'].append(dict(trace=filename,attempt=attempt,operator_offset_mm=offset.tolist(),
                                      operator_wrist_offset_deg=wrist.tolist(),**check))
            print(name,index,*(round(check['fit_errors'][key],3) for key in ('position_rmse_mm','rotation_rmse_deg')),
                  'admitted',check['admitted'],flush=True)
            document(args.output/'results.json',result)


if __name__=='__main__':
    main()
