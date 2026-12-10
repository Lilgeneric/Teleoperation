#!/usr/bin/env python3
"""Screen full archived single-arm routes together without opening CAN."""

import argparse
from collections import defaultdict
import json
import math
from pathlib import Path

import hppfcl
import numpy as np

from auto_research_teleop import configured_model, load_arm, sha256
from nero_research_round import Corridor, Limits, ResearchRejected, SWEEP_DIRECTIONS
from nero_safe_teleop import CONTROL_PERIOD_S, MotionRejected, load_site_rotation
from quest_calibrate import installed_mounts
from quest_clearance_preview import geometry_pos
from quest_episode import document
from quest_qualified_retime import (JERK_KEYS, bandlimited_clock_jerk, jerk_band_filters,
                                  phase_poses, physical_waypoints)
from quest_swept_motion import geometry_bounds, peer_box_bounds, qualified_clock, swept_boxes


def hold_meshes(model, mount, start, travel):
    data = model.pin.GeometryData(model.geom)
    transform = model.pin.SE3(mount[:3,:3],mount[:3,3])
    poses = geometry_pos(model,transform,data,start)
    return [(obj.name,obj.geometry,hppfcl.Transform3f(pose.rotation,pose.translation),travel[obj.name])
            for obj,pose in zip(model.geom.geometryObjects,poses,strict=True)]


def load_route(entry, source, sample_stamps, mount):
    folder = Path(entry['qualification'])
    certificate = folder/'qualification.json'
    if sha256(certificate)!=entry['qualification_sha256']:
        raise ValueError(f'{folder}: qualification changed')
    plan,record,phase = qualified_clock(folder)
    observed = physical_waypoints(entry,plan)
    experiment = json.loads((Path(plan['source_experiment'])/'experiment.json').read_text())
    model = configured_model(experiment['device_manifest'][entry['channel']])
    start = np.asarray(plan['start_q_rad'])
    target = np.asarray(plan['q_rad'])
    encoder = np.asarray([row['q_observed'] for leg in ('test','return') for row in observed[leg]])
    sweeps = [geometry_bounds(model,model.geom,q,mesh_vertices=True,anchor=start) for q in (target,encoder)]
    mesh_travel = {a['name']:max(a['radius_bound_mm'],b['radius_bound_mm']) for a,b in zip(*sweeps,strict=True)}
    meshes = hold_meshes(model,mount,start,mesh_travel)
    source_phase = np.array([sample_stamps[seq] for seq in range(source['replay_from'],source['replay_until'])])
    raw = np.asarray(json.loads((folder/'test_timeline.json').read_text())['raw_phase_s'])
    if not np.array_equal(raw,source_phase-source_phase[0]) or np.any(np.diff(phase)<=0.):
        raise ValueError(f'{entry["clip"]}: archived action does not match the marked continuous source clock')
    return dict(phase=phase, raw_phase=raw, first_stamp=source_phase[0], meshes=meshes,
                test_duration_s=(len(phase)-1)*CONTROL_PERIOD_S, samples=dict(target=len(target),encoder=len(encoder)),
                entry_s=record['test_start_tick']*CONTROL_PERIOD_S, qualification_sha256=entry['qualification_sha256'],
                physical_events_sha256=sha256(Path(entry['events'])),
                planning=dict(model=model,mount=mount,target=target,split=record['test_start_tick'],plan=plan))


def shared_clock(phases):
    """Find one replay clock that respects both archived phase rates."""
    if any(len(phase)<2 or not np.isfinite(phase).all() or np.any(np.diff(phase)<=0.) for phase in phases):
        raise ValueError('each archived phase must be finite and strictly increasing')
    if min(phase[-1] for phase in phases)<=max(phase[0] for phase in phases):
        raise ValueError('shared replay needs a positive source-time overlap')
    combined = np.unique(np.concatenate(phases))
    clocks = np.asarray([np.interp(combined,phase,np.arange(len(phase))*CONTROL_PERIOD_S) for phase in phases])
    required = np.diff(clocks,axis=1).max(axis=0)
    if np.any(required<=0):
        raise ValueError('a shared replay requires overlapping, strictly increasing source phases')
    return combined, np.r_[0.,np.cumsum(required)]


def shared_clock_length(phases):
    """Integrate the slower archived phase rate wherever source times overlap."""
    combined = np.unique(np.concatenate(phases))
    clocks = np.asarray([np.interp(combined,phase,np.arange(len(phase))*CONTROL_PERIOD_S) for phase in phases])
    required = np.diff(clocks,axis=1).max(axis=0)
    overlap = min(p[-1] for p in phases)-max(p[0] for p in phases)
    return dict(shared_action_lower_s=float(required.sum()), original_overlap_s=float(max(0.,overlap)))


def independent_peer_clearance(left, right):
    """Apply the two mesh travel bounds to each exact mesh distance at HOLD."""
    request = hppfcl.DistanceRequest()
    request.rel_err = request.abs_err = 0.
    closest = None
    for left_name,left_geom,left_pose,left_move in left:
        for right_name,right_geom,right_pose,right_move in right:
            result = hppfcl.DistanceResult()
            distance = 1000.*hppfcl.distance(left_geom,left_pose,right_geom,right_pose,request,result)
            if not np.isfinite(distance):
                raise ValueError('invalid distance between archived HOLD meshes')
            lower = distance-left_move-right_move
            if closest is None or lower<closest['lower_mm']:
                closest = dict(left=left_name,right=right_name,lower_mm=lower,distance_at_hold_mm=distance,
                               left_travel_mm=left_move,right_travel_mm=right_move)
    if closest is None:
        raise ValueError('no stand-mounted mesh pairs available')
    return closest


def stand_box_clearance(models, paths, mounts, radial=None):
    boxes = {arm:swept_boxes(model,paths[arm],mounts[arm]) for arm,model in models.items()}
    closest = min(peer_box_bounds(boxes),key=lambda row:row['clearance_lower_mm'])
    result = dict(left=closest['left'],right=closest['right'],lower_mm=closest['clearance_lower_mm'],
                  method='stand-frame swept boxes')
    if radial is not None:
        result['radial_lower_mm'] = radial['lower_mm']
    return result


def synchronized_actions(routes, phases, stretch):
    """Sample the original pair of motions on one finite, uniformly stretched clock."""
    if not math.isfinite(stretch) or stretch<1.:
        raise ValueError('the shared clock must preserve or extend the required duration')
    source, elapsed = shared_clock(phases)
    count = math.ceil(elapsed[-1]*stretch/CONTROL_PERIOD_S)
    samples = np.linspace(0.,elapsed[-1],count+1)
    source_samples = np.interp(samples,elapsed,source)
    actions = [np.column_stack([np.interp(source_samples,phase,joint) for joint in target.T])
               for target,phase in zip(routes,phases,strict=True)]
    return source_samples,actions


def validate_synchronized_route(route, target, *, corridor=None):
    model,mount,plan = (route['planning'][key] for key in ('model','mount','plan'))
    start = np.asarray(plan['start_q_rad'])
    limits = Limits(**plan['limits'])
    channel = plan['channel']
    if corridor is None:
        corridor = Corridor(model,start,limits,joint_stop_deg=plan.get('joint_excursion_stop_deg'))
    if not np.array_equal(target[0],start):
        raise ResearchRejected(f'{channel}: synchronized plan does not begin at archived HOLD')
    corridor.check(target[0])
    for first,second in zip(target,target[1:]):
        corridor.step(first,second,CONTROL_PERIOD_S)
    padded = np.vstack((target[:1],target,target[-1:]))
    acceleration = np.abs(np.diff(padded,n=2,axis=0))/CONTROL_PERIOD_S**2
    if np.any(acceleration>model.joint_acc+1e-9):
        raise ResearchRejected(f'{channel}: synchronized finite-difference joint acceleration exceeds device limit')
    mesh = geometry_bounds(model,model.geom,target,up=load_site_rotation(channel)[:,1],mesh_vertices=True,anchor=start)
    sweep = {axis:max(obj[f'{axis}_bound_mm'] for obj in mesh) for axis in SWEEP_DIRECTIONS}
    if any(sweep[axis]>plan['mesh_stop_mm'][axis] for axis in SWEEP_DIRECTIONS):
        raise ResearchRejected(f'{channel}: synchronized sweep exceeds archived stop threshold')
    travel = {obj['name']:obj['radius_bound_mm'] for obj in mesh}
    xyz = np.asarray([model.pose(q).translation for q in target])
    return dict(mesh_swept_mm=sweep,max_tcp_speed_mm_s=float(np.linalg.norm(np.diff(xyz,axis=0),axis=1).max()
                                                             *1000/CONTROL_PERIOD_S),
                max_joint_speed_deg_s=float(np.rad2deg(np.abs(np.diff(target,axis=0)).max())/CONTROL_PERIOD_S),
                max_joint_acc_deg_s2=float(np.rad2deg(acceleration.max()))), hold_meshes(model,mount,start,travel)


def action_jerk(route, action, phase, source_samples):
    """Differentiate in physical time, then score at the same original Quest samples."""
    model = route['planning']['model']
    filters = jerk_band_filters()
    _, curves = bandlimited_clock_jerk(action,phase_poses(model,action),filters)
    # The angular signal is already on the same grid as the other two.
    return {hz:np.array([np.percentile(np.interp(source_samples,phase,signal),95)
                        for signal in band.T])
            for hz,band in zip(filters,curves,strict=True)}


def shared_candidate(routes, phases):
    plans = [r['planning'] for r in routes]
    for route in routes:
        if not route['planning']['model'].certify_adjacent_clearance():
            raise ValueError('adjacent clearance certificate failed')
    entries = [p['target'][:p['split']] for p in plans]
    old_actions = [p['target'][p['split']:] for p in plans]
    entry_steps = max(map(len,entries))
    entries = [np.vstack((np.repeat(entry[:1],entry_steps-len(entry),axis=0),entry)) for entry in entries]
    raw_samples = [route['raw_phase']+phase[0] for route,phase in zip(routes,phases,strict=True)]
    raw_samples = [raw[(raw>phase[3]) & (raw<phase[-4])] for raw,phase in zip(raw_samples,phases,strict=True)]
    reference_jerk = [action_jerk(route,action,phase,raw)
                      for route,action,phase,raw in zip(routes,old_actions,phases,raw_samples,strict=True)]
    failures = []
    for stretch in (1.,1.025,1.05,1.075,1.10,1.15,1.20,1.35,1.60,2.):
        phase,actions = synchronized_actions(old_actions,phases,stretch)
        jerk = [action_jerk(route,action,phase,raw)
                for route,action,raw in zip(routes,actions,raw_samples,strict=True)]
        ratios = [max(np.max(candidate[hz]/np.maximum(1e-8,reference[hz])) for hz in reference)
                  for candidate,reference in zip(jerk,reference_jerk,strict=True)]
        if max(ratios)>1.001:
            failures.append(dict(stretch=stretch,reason='planned p95 jerk above archived route',
                                 worst_band_ratios=dict(zip((p['plan']['channel'] for p in plans),ratios,strict=True))))
            continue
        targets = [np.vstack((entry,action)) for entry,action in zip(entries,actions,strict=True)]
        try:
            checks,meshes = zip(*(validate_synchronized_route(route,target)
                                  for route,target in zip(routes,targets,strict=True)))
            peer = independent_peer_clearance(*meshes)
            if peer['lower_mm']<=0.:
                groups = {arm:(route['planning'],target) for arm,route,target in
                          zip((p['plan']['channel'] for p in plans),routes,targets,strict=True)}
                peer = stand_box_clearance({arm:r['model'] for arm,(r,_) in groups.items()},
                                           {arm:t for arm,(_,t) in groups.items()},
                                           {arm:r['mount'] for arm,(r,_) in groups.items()},peer)
            if peer['lower_mm']<=0:
                raise ResearchRejected('synchronized sweep has no positive independent-phase clearance bound')
        except (ResearchRejected,MotionRejected) as error:
            failures.append(dict(stretch=stretch,reason=str(error)))
            continue
        for check,reference,candidate,raw in zip(checks,reference_jerk,jerk,raw_samples,strict=True):
            check['common_quest_samples'] = len(raw)
            check['archived_action_p95_jerk'] = {hz:dict(zip(JERK_KEYS,v.tolist(),strict=True))
                                                for hz,v in reference.items()}
            check['synchronized_action_p95_jerk'] = {hz:dict(zip(JERK_KEYS,v.tolist(),strict=True))
                                                    for hz,v in candidate.items()}
        return dict(stretch=stretch,entry_steps=entry_steps,action_steps=len(phase),
                    action_s=(len(phase)-1)*CONTROL_PERIOD_S,degraded_rate_attempts=failures,
                    sample_hz=1./CONTROL_PERIOD_S,
                    jerk_method='Zero-phase fourth-order Butterworth and seven-point cubic Savitzky–Golay. '
                                'Compare jerk at the common original Quest samples in each arm\'s action.',
                    overlap_s=float(max(0.,min(p[-1] for p in phases)-max(p[0] for p in phases))),
                    source_phase_s=phase.tolist(),independent_peer_clearance=peer,
                    routes={p['plan']['channel']:dict(check,target_rad=target.tolist())
                            for p,check,target in zip(plans,checks,targets,strict=True)})
    return dict(degraded_rate_attempts=failures)


def screen(index, session, labels, pair=None):
    rows = json.loads(index.read_text())['clips']
    marks = {row['clip_id']:row for row in json.loads(labels.read_text())}
    channels = defaultdict(dict)
    mounts = installed_mounts()
    for channel in ('can1','can0'):
        stamps = {row['sequence']:row['quest_sample_s'] for row in load_arm(session,channel)['quest_input']}
        for entry in rows:
            clip = entry['clip']
            if entry['channel']==channel and (pair is None or clip in pair):
                if clip in channels[channel] or marks[clip]['arm']!=channel:
                    raise ValueError(f'{clip}: duplicate or inconsistent reference entries')
                channels[channel][clip] = load_route(entry,marks[clip],stamps,mounts[channel])
    cases = []
    candidate = None
    for left_clip,left in channels['can1'].items():
        for right_clip,right in channels['can0'].items():
            zero = min(left['first_stamp'],right['first_stamp'])
            absolute = [route['phase'] + (route['first_stamp']-zero) for route in (left,right)]
            clock = shared_clock_length(absolute)
            clearance = independent_peer_clearance(left['meshes'],right['meshes'])
            cases.append(dict(left=left_clip,right=right_clip,clearance=clearance,**clock))
            if pair:
                if [left_clip,right_clip]!=pair:
                    raise ValueError('give the selected pair in left, right order')
                candidate = shared_candidate((left,right),absolute)
    if pair and candidate is None:
        raise ValueError('selected pair does not exist in the physical index')
    return dict(analysis_only=True, motion_output=False, index=str(index.resolve()), index_sha256=sha256(index),
                session=str(session.resolve()), labels_sha256=sha256(labels),
                method='Screen combined modeled sweeps of archived target and encoder polylines at arbitrary relative '
                       'phases. A positive bound applies to those joint interpolants on the calibrated stand. '
                       'For timing, no arm may advance its original Quest phase faster than on its archived plan. '
                       'Neither analysis includes actual simultaneous feedback, dynamic response, cables or site obstacles.',
                routes={clip:{k:v for k,v in route.items() if k not in ('phase','raw_phase','first_stamp','meshes','planning')}
                        for entries in channels.values() for clip,route in entries.items()}, pairs=cases,
                synchronized_candidate=candidate)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('index',type=Path)
    parser.add_argument('--session',type=Path,required=True)
    parser.add_argument('--labels',type=Path,required=True)
    parser.add_argument('--pair',nargs=2,metavar=('LEFT','RIGHT'),help='construct and validate one offline shared-clock pair')
    parser.add_argument('--output',type=Path,required=True)
    args = parser.parse_args()
    document(args.output,screen(args.index,args.session,args.labels,pair=args.pair))


if __name__=='__main__':
    main()
