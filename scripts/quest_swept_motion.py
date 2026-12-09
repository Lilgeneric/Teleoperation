#!/usr/bin/env python3
"""Estimate the full modeled arm's movement from HOLD along nominal research waypoints."""

import argparse
from itertools import product
import json
from pathlib import Path
from time import perf_counter_ns

import numpy as np

from auto_research_teleop import configured_model, sha256
from nero_research_round import Corridor, Limits, MeshEnvelope, SWEEP_DIRECTIONS
from nero_safe_teleop import CONTROL_PERIOD_S, load_site_rotation
from quest_episode import document
from quest_research_batch import load_batch
from quest_timing_report import read_rows


def revolute_mesh_radii(model, geometry):
    """Yield conservative point radii about each mesh's ancestor axes."""
    if any(joint.shortname() not in ('JointModelRX','JointModelRY','JointModelRZ') for joint in
           list(model.model.joints)[1:]):
        raise ValueError('joint arc-length bounds require a revolute chain')
    for obj in geometry.geometryObjects:
        obj.geometry.computeLocalAABB()
        bounds = obj.geometry.aabb_local
        corners = np.array(list(product(*zip(bounds.min_,bounds.max_))))
        if not np.isfinite(corners).all():
            raise ValueError(f'invalid local bounds for {obj.name}')
        joint = obj.parentJoint
        point_radius = max(np.linalg.norm(obj.placement.act(point)) for point in corners)
        radius = point_radius
        radii = np.zeros(model.model.nq)
        ancestors = []
        while joint:
            index = model.model.idx_qs[joint]
            length = np.linalg.norm(model.model.jointPlacements[joint].translation)
            radii[index] = radius
            ancestors.append((index,length))
            radius += length
            joint = model.model.parents[joint]
        yield obj,corners,radii,ancestors,point_radius


def joint_box_mesh_travel(model, max_excursion_rad):
    """Bound mesh travel from HOLD for any joint pose within an angular box."""
    excursion = np.asarray(max_excursion_rad,dtype=float)
    if excursion.shape!=(model.model.nq,) or not np.isfinite(excursion).all() or np.any(excursion<0.):
        raise ValueError('joint excursion box must contain one finite nonnegative value per axis')
    return {obj.name:float(1000.*(radii@excursion))
            for obj,_,radii,_,_ in revolute_mesh_radii(model,model.geom)}


def swept_boxes(model, path, mount):
    """Enclose each link's joint interpolants in the calibrated stand frame."""
    from scipy.spatial import ConvexHull

    transform = model.pin.SE3(mount[:3,:3],mount[:3,3])
    data = model.pin.GeometryData(model.geom)
    steps = np.abs(np.diff(path,axis=0))
    meshes = []
    for obj,_,radii,_,_ in revolute_mesh_radii(model,model.geom):
        points = np.unique(np.asarray(obj.geometry.vertices()),axis=0)
        vertices = points[ConvexHull(points).vertices]
        # Each point of a joint segment lies within this distance of an endpoint.
        meshes.append((obj.name,vertices,float((steps@radii).max(initial=0.))/2.))
    lower = np.full((len(meshes),3),np.inf)
    upper = np.full_like(lower,-np.inf)
    for q in path:
        model.pin.updateGeometryPlacements(model.model,model.data,model.geom,data,q)
        for row,((_,vertices,_),placement) in enumerate(zip(meshes,data.oMg,strict=True)):
            pose = transform*placement
            points = vertices@pose.rotation.T+pose.translation
            lower[row] = np.minimum(lower[row],points.min(axis=0))
            upper[row] = np.maximum(upper[row],points.max(axis=0))
    return {name:(1000.*(a-margin),1000.*(b+margin))
            for (name,_,margin),a,b in zip(meshes,lower,upper,strict=True)}


def peer_box_bounds(mesh_boxes):
    pairs = []
    for left,(a,b) in mesh_boxes['can1'].items():
        for right,(c,d) in mesh_boxes['can0'].items():
            gap = np.maximum(a-d,c-b)
            pairs.append(dict(left=left,right=right,axis_margins_mm=gap.tolist(),
                              clearance_lower_mm=float(np.linalg.norm(np.maximum(gap,0.)))))
    return pairs


def geometry_bounds(model,geometry,q,*,up=None,mesh_vertices=False,anchor=None):
    """Bound each shape's displacement and the joint arcs between sampled poses."""
    geometry_data = model.pin.GeometryData(geometry)
    steps = np.abs(np.diff(q,axis=0))
    boxes = []
    for obj,corners,radii,ancestors,point_radius in revolute_mesh_radii(model,geometry):
        # Each point of the linear joint segment is at most half a segment
        # from a sampled endpoint along that segment.
        arc = float(np.max(steps@radii,initial=0.))/2
        # A fixed link offset is rotated only by its ancestor joints. On a
        # unit joint segment, the second derivative of its world position
        # is bounded by its length times the square of their total turn.
        # The deviation from the endpoint chord is at most max(|p''|)/8.
        # Distance from HOLD, horizontal radius and per-axis bounds are
        # convex on the chord. Peer checks still use the endpoint arc.
        turn = np.zeros(len(steps))
        curvature = np.zeros(len(steps))
        for index,length in reversed(ancestors):
            curvature += length*turn**2
            turn += steps[:,index]
        chord = float(np.max(curvature+point_radius*turn**2,initial=0.))/8
        margin = min(arc,chord)
        points = np.asarray(obj.geometry.vertices()) if mesh_vertices else corners
        if not len(points) or not np.isfinite(points).all():
            raise ValueError(f'invalid mesh vertices for {obj.name}')
        boxes.append((obj.name,points,arc,margin))

    def world_points(configuration):
        model.pin.updateGeometryPlacements(model.model,model.data,geometry,geometry_data,configuration)
        return [points@placement.rotation.T+placement.translation
                for (_,points,_,_),placement in zip(boxes,geometry_data.oMg)]

    start = world_points(q[0] if anchor is None else anchor)
    xyz_min = np.zeros((len(boxes),3))
    xyz_max = np.zeros_like(xyz_min)
    radius = np.zeros(len(boxes))
    directional = np.zeros((len(boxes),3))
    for target in q[1:] if anchor is None else q:
        for i,(before,after) in enumerate(zip(start,world_points(target))):
            delta = after-before
            xyz_min[i] = np.minimum(xyz_min[i],delta.min(axis=0))
            xyz_max[i] = np.maximum(xyz_max[i],delta.max(axis=0))
            radius[i] = max(radius[i],np.linalg.norm(delta,axis=1).max())
            if up is not None:
                height = delta@up
                horizontal = delta-height[:,None]*up
                directional[i] = np.maximum(directional[i],[-height.min(),height.max(),
                                                             np.linalg.norm(horizontal,axis=1).max()])
    results = []
    for i,(name,_,arc,margin) in enumerate(boxes):
        bound = dict(name=name,arc_margin_mm=1000*arc,displacement_margin_mm=1000*margin,
                     radius_bound_mm=float(1000*(radius[i]+margin)),
                     xyz_min_mm=(1000*(xyz_min[i]-margin)).tolist(),
                     xyz_max_mm=(1000*(xyz_max[i]+margin)).tolist())
        if up is not None:
            down,above,side = (1000*(directional[i]+margin)).tolist()
            bound.update(down_bound_mm=down,up_bound_mm=above,horizontal_bound_mm=side)
        results.append(bound)
    return results


def rigid_tcp_vertices(model,anchor,*,geometry=None):
    """Yield each rigid wrist mesh's vertices in TCP coordinates."""
    if geometry is None:
        geometry = model.robot.visual_model
    data = model.pin.GeometryData(geometry)
    model.pin.updateGeometryPlacements(model.model,model.data,geometry,data,anchor)
    start = model.pose(anchor)
    wrist = model.model.frames[model.frame].parentJoint
    for obj,placement in zip(geometry.geometryObjects,data.oMg):
        if obj.parentJoint!=wrist:
            continue
        local = start.actInv(placement)
        vertices = np.asarray(obj.geometry.vertices())
        yield obj.name,vertices@local.rotation.T+local.translation


def rigid_tcp_displacement(model,targets,anchor,up):
    """Measure the known TCP poses' mesh travel independent of IK for rigid wrist bodies."""
    start = model.pose(anchor)
    results = []
    for name,tcp_points in rigid_tcp_vertices(model,anchor):
        original = tcp_points@start.rotation.T+start.translation
        down,side = 0.,0.
        for pose in targets:
            displacement = tcp_points@pose[:3,:3].T+pose[:3,3]-original
            vertical = displacement@up
            horizontal = displacement-vertical[:,None]*up
            down = max(down,-float(np.min(vertical)))
            side = max(side,float(np.linalg.norm(horizontal,axis=1).max()))
        results.append(dict(name=name,down_mm=down*1000.,horizontal_mm=side*1000.))
    return results


def wrist_position_error_floor(reference, start_tcp, tcp_vertices, up, limits_mm, angle_budget_rad):
    """Bound the correction needed to keep rigid wrist points inside the HOLD envelope."""
    original = tcp_vertices@start_tcp[:3,:3].T+start_tcp[:3,3]
    radius_mm = np.linalg.norm(tcp_vertices,axis=1)*1000.
    bounds = np.zeros((len(reference),len(SWEEP_DIRECTIONS)))
    for index,(pose,angle) in enumerate(zip(reference,angle_budget_rad,strict=True)):
        delta = (tcp_vertices@pose[:3,:3].T+pose[:3,3]-original)*1000.
        vertical = delta@up
        horizontal = np.linalg.norm(delta-vertical[:,None]*up,axis=1)
        # Rotating a vertex by at most angle can correct at most this chord length.
        orientation_allowance = 2.*radius_mm*np.sin(min(float(angle),np.pi)*.5)
        displacement = dict(down=-vertical,horizontal=horizontal,up=vertical)
        bounds[index] = [max(0.,float(np.max(displacement[name]-limits_mm[name]-orientation_allowance)))
                         for name in SWEEP_DIRECTIONS]
    return bounds


def qualified_wrist_tracking_floor(directory, rotation_tolerance_deg):
    plan,record,_ = qualified_clock(directory)
    source = json.loads((Path(plan['source_experiment'])/'experiment.json').read_text())
    model = configured_model(source['device_manifest'][plan['channel']])
    start = np.asarray(plan['start_q_rad'])
    timeline = json.loads((directory/'test_timeline.json').read_text())
    reference = np.asarray(timeline['raw_target_tcp'])
    planned = np.asarray(timeline['planned_tcp_at_raw_phase'])
    phases = np.asarray(timeline['raw_phase_s'])
    from scipy.spatial.transform import Rotation

    angles = (Rotation.from_matrix(reference[:,:3,:3]).inv()*Rotation.from_matrix(planned[:,:3,:3])).magnitude()
    budget = angles+np.deg2rad(rotation_tolerance_deg)
    vertices = np.concatenate([points for _,points in rigid_tcp_vertices(model,start,geometry=model.geom)])
    limits = record['mesh_reserved_limit_mm']
    floor = wrist_position_error_floor(reference,model.pose(start).homogeneous,vertices,
                                       load_site_rotation(plan['channel'])[:,1],limits,budget)
    errors = np.linalg.norm(reference[:,:3,3]-planned[:,:3,3],axis=1)*1000.
    peak = int(np.argmax(errors))
    return dict(clip=record['clip'],channel=plan['channel'],qualification=str(directory.resolve()),
                qualification_sha256=sha256(directory/'qualification.json'),sample_phase_s=phases.tolist(),
                planned_position_error_mm=errors.tolist(),orientation_budget_deg=np.rad2deg(budget).tolist(),
                position_error_floor_mm=floor.max(axis=1).tolist(),
                directional_floors_mm=dict(zip(SWEEP_DIRECTIONS,floor.T.tolist())),
                planned_peak_phase_s=float(phases[peak]),planned_peak_error_mm=float(errors[peak]),
                error_floor_at_planned_peak_mm=float(floor[peak].max()),maximum_error_floor_mm=float(floor.max()),
                reserved_sweep_mm=limits,rotation_tolerance_above_plan_deg=rotation_tolerance_deg,
                method='Necessary translation error for the modeled rigid wrist vertices at the original Quest '
                       'samples. Allow up to the planned rotation error plus the requested tolerance. The '
                       'directional mesh budgets are relative to HOLD and include the plan reserve. This bound '
                       'ignores remaining links, speeds and joint feasibility.')


def ideal_samples(fit):
    study = json.loads((fit/'results.json').read_text())
    source = json.loads((Path(study['source'])/'experiment.json').read_text())
    results = []
    for clip in study['clips']:
        model = configured_model(source['device_manifest'][clip['channel']])
        up = load_site_rotation(clip['channel'])[:,1]
        for result in clip['results']:
            trace = json.loads((fit/result['trace']).read_text())
            targets = np.asarray(trace['target_tcp'])
            anchor = np.asarray(trace['joints_rad'][0])
            results.append(dict(clip=clip['id'],channel=clip['channel'],trace=result['trace'],
                                down_axis_in_base=(-up).tolist(),poses=len(targets),
                                meshes=rigid_tcp_displacement(model,targets,anchor,up)))
    return dict(method=('Displacement of vertices on the rigid wrist and gripper at the fitted study\'s '
                        'unscaled reference poses, sampled at 50 Hz. No IK or joint interpolation.'),
                results=results)


def observed_motion(run):
    """Reconstruct the active arm sweep from the encoder samples of a physical batch."""
    result = json.loads((run/'result.json').read_text())
    if not result['execute']:
        raise ValueError('encoder mesh audit requires a physical replay')
    batch_path = Path(result['batch'])
    batch,digest = load_batch(batch_path)
    if digest!=result['batch_sha256']:
        raise ValueError('the executed batch has changed')
    available = {(batch_path/entry['file']).resolve() for entry in batch['plans']}
    rounds = []
    for trial in result['rounds']:
        folder = run/trial['folder']
        manifest_file = folder/'manifest.json'
        if not manifest_file.is_file():
            continue
        manifest = json.loads(manifest_file.read_text())
        plan_file = Path(manifest['research_plan']).resolve()
        if plan_file not in available:
            raise ValueError('physical worker used a plan outside the recorded batch')
        plan = json.loads(plan_file.read_text())
        channel = plan['channel']
        source = json.loads((Path(plan['source_experiment'])/'experiment.json').read_text())
        model = configured_model(source['device_manifest'][channel])
        hold = np.asarray(plan.get('recovery_goal_q_rad',plan['start_q_rad']))
        feedback,submitted = {},{}
        for row in read_rows(folder/'events.jsonl'):
            event = row['event']
            if event=='research_ready':
                feedback[row['measured_ns']] = row['q_measured_rad']
            elif event=='research_waypoint':
                feedback[row['measured_ns']] = row['q_observed']
                if row['sent_ns'] is not None:
                    submitted.setdefault(row['phase'],[]).append(row)
            elif event=='research_feedback':
                feedback[row['measured_ns']] = row['q']
        if not feedback:
            continue
        samples = np.asarray([feedback[tick] for tick in sorted(feedback)])
        up = load_site_rotation(channel)[:,1]
        meshes = geometry_bounds(model,model.geom,samples,up=up,mesh_vertices=True,anchor=hold)
        directions = {axis:max(mesh[axis+'_bound_mm'] for mesh in meshes) for axis in ('down','horizontal','up')}
        speeds = {}
        for phase,rows in submitted.items():
            stamps = np.array([row['sent_ns'] for row in rows])
            interval = np.diff(stamps)*1e-9
            if not len(interval):
                continue
            if np.any(interval<=0.):
                raise ValueError(f'physical {phase} submissions are out of order')
            position = np.asarray([row['tcp'] for row in rows])[:,:3,3]
            joints = np.asarray([row['q_target'] for row in rows])
            speeds[phase] = dict(tcp_peak_mm_s=float(np.max(np.linalg.norm(np.diff(position,axis=0),axis=1)/interval))*1000.,
                                 joint_peak_deg_s=float(np.rad2deg(np.max(np.abs(np.diff(joints,axis=0))/interval[:,None]))))
        rounds.append(dict(folder=trial['folder'],channel=channel,clip=plan['source_clip_id'],
                           plan_sha256=sha256(plan_file),encoder_samples=len(samples),
                           return_verified=trial.get('return_verified',False),direction_bound_mm=directions,
                           recovery_verified=trial.get('recovery_verified',False),
                           observed_joint_peak_deg=float(np.rad2deg(np.abs(samples-hold).max())),
                           submitted_motion=speeds,mesh=meshes))
    return dict(batch_sha256=digest,completed=result['completed'],rounds=rounds,
                scope='Full-arm modeled sweep along recorded encoder samples and their linear joint interpolants, '
                      'relative to the original research HOLD for replay and one-way recovery. '
                      'Submission speeds use the actual SDK return clock. '
                      'The interpolants and calibrated robot model are the basis for this reconstruction.')


def qualified_clock(folder):
    certificate = folder/'qualification.json'
    record = json.loads(certificate.read_text())
    preview = folder/('diagnostic_virtual_batch' if 'diagnostic_tcp_radius_mm' in record else 'preview_batch')
    batch,_ = load_batch(preview)
    entry, = batch['plans']
    if batch['qualification_sha256']!=sha256(certificate):
        raise ValueError('the replay qualification has changed')
    plan = json.loads((preview/entry['file']).read_text())
    timeline = json.loads((folder/'test_timeline.json').read_text())
    phase = np.asarray(timeline['scheduled_input_phase_s'])
    if record['test_start_tick']+len(phase)!=len(plan['q_rad']):
        raise ValueError('the clock and joint path have different lengths')
    return plan,record,phase


def transfer_joint_error(residual, old_split, new_split, old_phase, new_phase):
    """Keep the observed residual at the same source phase through retiming."""
    inbound = np.linspace(0.,1.,old_split+1)
    new_inbound = np.linspace(0.,1.,new_split+1)[:-1]
    return np.column_stack([np.r_[np.interp(new_inbound,inbound,error[:old_split+1]),
                                 np.interp(new_phase,old_phase,error[old_split:])]
                            for error in residual.T])


def submission_projection(step_s, period_s, ready_s, tail_s):
    """Apply constant or per-point check and commit costs on a nominal clock."""
    elapsed = []
    previous = -float('inf')
    ready = np.broadcast_to(ready_s,(len(step_s),))
    tail = np.broadcast_to(tail_s,(len(step_s),))
    for index,(step,check_cost,commit_cost) in enumerate(zip(step_s,ready,tail)):
        scheduled = index*period_s
        previous = max(scheduled+check_cost,previous+step)+commit_cost
        elapsed.append(previous-scheduled)
    hard_deadline = 2*CONTROL_PERIOD_S
    maximum = float(max(elapsed))
    return dict(maximum_completion_ms=1000*maximum,minimum_margin_ms=1000*(hard_deadline-maximum),
                points_over_deadline=int(sum(t>hard_deadline for t in elapsed)))


def rebased_submission_projection(step_s, period_s, costs):
    """Replay the same schedule rebase used by the supervised fixed-path loop."""
    scheduled = 0.
    previous = -float('inf')
    receipts, elapsed = [], []
    for step,(wake,prepare,commit) in zip(step_s,costs,strict=True):
        tick = max(scheduled,previous)+wake
        previous = max(tick+prepare,previous+step)+commit
        receipts.append(previous)
        elapsed.append(previous-scheduled)
        scheduled = max(scheduled,tick)+period_s
    return np.asarray(receipts),np.asarray(elapsed)


def recorded_rebase_stress(model, plan, source, observed):
    """Reconstruct physical timestamps before stress-testing a same-length candidate."""
    corridor = Corridor(model,np.asarray(source['q_rad'][0]),Limits(**source['limits']))

    def steps(path):
        q = np.asarray(path)
        poses = [model.pose(point) for point in q]
        return np.asarray([corridor.minimum_step_time(a,b,x,y) for a,b,x,y in zip(q,q[1:],poses,poses[1:])])

    old, new = steps(source['q_rad']), steps(plan['q_rad'])
    report = {}
    for phase,interval,old_steps,new_steps in (('test',CONTROL_PERIOD_S,old,new),
                                                ('return',2*CONTROL_PERIOD_S,old[::-1],new[::-1])):
        rows = observed[phase]
        if any('submit_timing_ready_ns' in row['stages'] for row in rows):
            raise ValueError('rebased replay requires a fixed-interval source without an added submission phase')
        origin = rows[0]['stages']['scheduled_tick_ns']
        due, tick, ready, sent = (np.asarray(values,dtype=np.int64)-origin for values in
                                    ([row['stages']['scheduled_tick_ns'] for row in rows],
                                     [row['tick_ns'] for row in rows],
                                     [row['stages']['geometry_ready_ns'] for row in rows],
                                     [row['sent_ns'] for row in rows]))
        release = np.asarray([max(row['stages']['geometry_ready_ns'],row['stages'].get('speed_bound_ready_ns',0))-origin
                              for row in rows],dtype=np.int64)
        previous = np.r_[due[0],sent[:-1]]
        wake = tick-np.maximum(due,previous)
        costs = np.column_stack((wake,ready-tick,sent-release))*1e-9
        if np.any(costs < 0.):
            raise ValueError(f'{phase}: negative timing cost in the recorded control loop')
        reconstructed, _ = rebased_submission_projection(np.r_[0.,old_steps],interval,costs)
        max_reconstruction_error_ms = float(np.max(np.abs(reconstructed-sent*1e-9))*1000.)
        if max_reconstruction_error_ms>.01:
            raise ValueError(f'{phase}: control rebase could not reproduce the physical log')
        comparisons = []
        for offset in np.arange(8)*len(rows)//8:
            receipts, elapsed = rebased_submission_projection(np.r_[0.,new_steps],interval,np.roll(costs,-offset,axis=0))
            deadline = 2*CONTROL_PERIOD_S
            comparisons.append(dict(source_offset_points=int(offset),
                                    minimum_margin_ms=float((deadline-elapsed.max())*1000.),
                                    points_over_deadline=int(np.count_nonzero(elapsed>deadline)),
                                    longest_interval_ms=float(np.diff(receipts).max()*1000.)))
        report[phase] = dict(calibration_max_error_ms=max_reconstruction_error_ms,recorded_cost_sequence=comparisons)
    return report


def measured_pacing_stress(model, plan, observed, test_start_tick):
    """Use the source run's check and commit costs with the candidate speed floor."""
    q = np.asarray(plan['q_rad'])
    corridor = Corridor(model,q[0],Limits(**plan['limits']))
    poses = [model.pose(point) for point in q]
    step = [corridor.minimum_step_time(a,b,x,y) for a,b,x,y in zip(q,q[1:],poses,poses[1:])]
    outcomes = {}
    for phase,intervals,period in (('test',step,CONTROL_PERIOD_S),('return',step[::-1],2*CONTROL_PERIOD_S)):
        with_first = [0.,*intervals]
        times = []
        for row in observed[phase]:
            stage = row['stages']
            release = max(stage['geometry_ready_ns'],stage.get('speed_bound_ready_ns',0),stage.get('pacing_ready_ns',0))
            times.append(((stage['geometry_ready_ns']-stage['scheduled_tick_ns'])/1e9,
                          (row['sent_ns']-release)/1e9))
        times = np.asarray(times)
        results = []
        for percentile in (50,95,99,100):
            ready,tail = np.percentile(times,percentile,axis=0)
            check = submission_projection(with_first,period,ready,tail)
            results.append(dict(source_percentile=percentile,readiness_ms=1000*ready,commit_tail_ms=1000*tail,**check))
        offsets = np.unique(np.arange(8)*len(times)//8)
        recorded = []
        for offset in offsets:
            costs = times[(np.arange(len(with_first))+offset)%len(times)]
            check = submission_projection(with_first,period,*costs.T)
            recorded.append(dict(source_offset_points=int(offset),**check))
        outcomes[phase] = dict(sum_minimum_step_s=sum(intervals),max_minimum_step_ms=1000*max(intervals),
                               scheduled_interval_ms=1000*period,scenarios=results,recorded_cost_sequence=recorded)
    return dict(method=('Consecutive target intervals from the guarded step-speed calculation. Repeat measured '
                        'readiness and post-release commit percentiles or apply their measured paired sequence '
                        'at eight cyclic offsets on a nominal host clock in each leg. This screen does not '
                        'simulate scheduler recovery or actuator response.'),
                action_only_minimum_step_s=sum(step[test_start_tick:]),**outcomes)


def feedback_stress(run, baseline, candidates, *, with_pacing=False):
    """Replay recorded encoder error through the mesh gate without opening CAN."""
    plan,source_record,phase = qualified_clock(baseline)
    channel,clip = plan['channel'],plan['source_clip_id']
    result = json.loads((run/'result.json').read_text())
    batch_path = Path(result['batch'])
    batch,digest = load_batch(batch_path)
    passes = [trial for trial in result['rounds'] if trial['channel']==channel and trial['return_verified']
              and trial['candidate']==f'{clip.lower()}-paced-full']
    if not result['execute'] or digest!=result['batch_sha256'] or not passes:
        raise ValueError('feedback stress requires a matching physical qualified round')
    source = json.loads((Path(plan['source_experiment'])/'experiment.json').read_text())
    model = configured_model(source['device_manifest'][channel])
    up = load_site_rotation(channel)[:,1]
    start = np.asarray(plan['start_q_rad'])
    q = np.asarray(plan['q_rad'])
    rows = []
    for trial in passes:
        folder = run/trial['folder']
        manifest = json.loads((folder/'manifest.json').read_text())
        executed_path = Path(manifest['research_plan']).resolve()
        if executed_path not in {(batch_path/entry['file']).resolve() for entry in batch['plans']}:
            raise ValueError('physical worker used a path outside the executed batch')
        executed = json.loads(executed_path.read_text())
        if any(executed[key]!=plan[key] for key in ('q_rad','quest_sequences','start_q_rad','stationary_peer_q_rad')):
            raise ValueError('physical waypoints differ from the supplied baseline')
        events = list(read_rows(folder/'events.jsonl'))
        legs = {leg:[r for r in events if r['event']=='research_waypoint' and r['phase']==leg]
                for leg in ('test','return')}
        for leg,targets in (('test',q),('return',q[::-1])):
            if not np.array_equal(np.asarray([r['q_target'] for r in legs[leg]]),targets):
                raise ValueError(f'incomplete physical {leg} waypoints')
        rows.append((trial['folder'],legs))

    outcomes = []
    for candidate in candidates:
        alternative,record,new_phase = qualified_clock(candidate)
        if any(alternative[key]!=plan[key] for key in ('source_experiment','channel','source_clip_id','start_q_rad')):
            raise ValueError('feedback stress candidates must share the recorded clip and starting HOLD')
        stop = record['mesh_stop_mm']
        mesh = MeshEnvelope(model,start,up,stop)
        alternate_q = np.asarray(alternative['q_rad'])
        durations = []

        def screen(configurations, leg_rows=None):
            values = []
            for configuration in configurations:
                before = perf_counter_ns()
                values.append(mesh.displacement_mm(configuration))
                durations.append((perf_counter_ns()-before)/1e6)
            displacements = np.asarray(values)
            exceedances = np.flatnonzero(np.any(displacements>mesh.limits_mm,axis=1))
            report = dict(peak_mm=dict(zip(SWEEP_DIRECTIONS,displacements.max(axis=0).tolist())),
                          over_stop_samples=len(exceedances),first_over_stop=None)
            if len(exceedances):
                i = int(exceedances[0])
                report['first_over_stop'] = dict(index=i,mm=dict(zip(SWEEP_DIRECTIONS,values[i].tolist())))
                if leg_rows is not None:
                    report['first_over_stop']['measured_ns'] = leg_rows[i]['measured_ns']
            return report

        passes_report = []
        for folder,legs in rows:
            pass_report = dict(folder=folder)
            for leg in ('test','return'):
                measured = np.asarray([r['q_observed'] for r in legs[leg]])
                residual = measured-q if leg=='test' else measured[::-1]-q
                transferred = alternate_q+transfer_joint_error(residual,source_record['test_start_tick'],
                                                               record['test_start_tick'],phase,new_phase)
                pass_report[leg] = dict(original_encoder=screen(measured,legs[leg]),
                                        candidate_with_recorded_error=screen(transferred if leg=='test' else transferred[::-1]))
            if with_pacing:
                pass_report['pacing_stress'] = measured_pacing_stress(model,alternative,legs,record['test_start_tick'])
            passes_report.append(pass_report)
        outcomes.append(dict(candidate=str(candidate.resolve()),stop_mm=stop,nominal=screen(alternate_q),
                             model_check_p95_ms=float(np.percentile(durations,95)),rounds=passes_report))
    return dict(channel=channel,clip=clip,executed_batch_sha256=digest,outcomes=outcomes,
                method=('Carry the same per-joint, per-waypoint position residual to the candidate using original '
                        'Quest phase after approach and normalized waypoint progress during approach. Forward and '
                        'return residuals are applied independently. Check samples with the runtime mesh envelope. '
                        'This is an offline stress case using observed error, without a plant model or continuous bound.'))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('batch',type=Path)
    parser.add_argument('--output',type=Path,required=True)
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument('--ideal-fit',action='store_true',help='screen the fitted study’s ideal target wrist meshes')
    mode.add_argument('--observed-run',action='store_true',help='reconstruct the encoder sweep of a physical replay')
    mode.add_argument('--wrist-tracking-floor-deg',type=float,metavar='DEGREES',
                      help='bound position error using a qualification and a rotation tolerance above the plan')
    mode.add_argument('--feedback-stress',type=Path,nargs='+',metavar='QUALIFICATION',
                      help='transfer the batch’s encoder residuals from its qualification to candidate qualifications')
    parser.add_argument('--with-pacing',action='store_true',
                        help='also test candidate clocks against measured readiness and post-release costs')
    args = parser.parse_args()
    if args.with_pacing and not args.feedback_stress:
        parser.error('--with-pacing requires --feedback-stress')
    if args.wrist_tracking_floor_deg is not None:
        if not np.isfinite(args.wrist_tracking_floor_deg) or args.wrist_tracking_floor_deg<0.:
            parser.error('--wrist-tracking-floor-deg requires a finite nonnegative tolerance')
        document(args.output,qualified_wrist_tracking_floor(args.batch,args.wrist_tracking_floor_deg))
        return
    if args.feedback_stress:
        baseline,*candidates = args.feedback_stress
        if not candidates:
            parser.error('--feedback-stress requires a baseline and at least one candidate qualification')
        document(args.output,feedback_stress(args.batch,baseline,candidates,with_pacing=args.with_pacing))
        return
    if args.ideal_fit:
        document(args.output,ideal_samples(args.batch))
        return
    if args.observed_run:
        document(args.output,observed_motion(args.batch))
        return
    batch,digest = load_batch(args.batch)
    report = dict(batch_sha256=digest,scope=('Bound linear joint segments of the nominal plan relative to HOLD, '
                                            'including modeled collision and visual geometry. External objects, '
                                            'cable movement and differences in encoder tracking are separate.'),
                  plans=[])
    for entry in batch['plans']:
        plan = json.loads((args.batch/entry['file']).read_text())
        source = json.loads((Path(plan['source_experiment'])/'experiment.json').read_text())
        model = configured_model(source['device_manifest'][plan['channel']])
        q = np.asarray(plan['q_rad'])
        up = load_site_rotation(plan['channel'])[:,1]
        meshes = {name:geometry_bounds(model,geometry,q,up=up) for name,geometry in
                  [('collision',model.geom),('visual',model.robot.visual_model)]}
        if not meshes['collision'] or not meshes['visual']:
            raise ValueError('the configured model is missing arm geometry')
        radii = [mesh['radius_bound_mm'] for group in meshes.values() for mesh in group]
        report['plans'].append(dict(channel=plan['channel'],clip=plan['source_clip_id'],base_up=up.tolist(),
                                    max_radius_bound_mm=max(radii),meshes=meshes))
        print(plan['channel'],plan['source_clip_id'],f'{max(radii):.2f} mm nominal mesh travel',flush=True)
    document(args.output,report)


if __name__=='__main__':
    main()
