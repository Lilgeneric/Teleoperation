#!/usr/bin/env python3
"""Generate a read-only shared-clock 1:1 pilot from simultaneous Quest poses."""

import argparse
from dataclasses import asdict
import json
import math
from pathlib import Path

import numpy as np

from auto_research_teleop import ARMS, clutch_segments, configured_model, load_arm, sha256
from nero_research_round import Corridor, Limits
from nero_safe_teleop import CONTROL_PERIOD_S, MotionRejected, load_site_rotation
from quest_calibrate import installed_mounts
from quest_clearance_preview import peer_distance
from quest_episode import document
from quest_input_retime import evaluate, sample_path, simulate
from quest_research_batch import current_hold
from quest_stance import fixed_target
from quest_swept_motion import geometry_bounds


def peak_joint_acceleration(q):
    rates = np.diff(q,axis=0)/CONTROL_PERIOD_S
    rest = np.zeros((1,q.shape[1]))
    return np.max(np.abs(np.diff(rates,axis=0,prepend=rest,append=rest)),axis=0)/CONTROL_PERIOD_S


def synchronized_return(paths, corridors):
    """Replay each outward route in reverse with a shared, eased progress clock."""
    count = len(next(iter(paths.values())))
    coordinates = np.arange(count)
    for intervals in range(2*(count-1), 8*(count-1)+1, count-1):
        u = np.linspace(0.,1.,intervals+1)
        phase = (count-1)*(1.-u**3*(10.+u*(-15.+6.*u)))
        reverse = {arm:np.column_stack([np.interp(phase,coordinates,joint) for joint in q.T])
                   for arm,q in paths.items()}
        # Keep the recorded end and starting HOLD bit-for-bit at the endpoints.
        for arm,q in reverse.items():
            q[0],q[-1] = paths[arm][-1],paths[arm][0]
        try:
            for arm,q in reverse.items():
                corridor = corridors[arm]
                for a,b in zip(q,q[1:]):
                    corridor.step(a,b,CONTROL_PERIOD_S)
                if np.any(peak_joint_acceleration(q)>corridor.model.joint_acc+1e-8):
                    raise ValueError(f'{arm} return exceeds a joint acceleration limit')
        except (ValueError,MotionRejected) as error:
            last_rejection = error
        else:
            return reverse
    raise ValueError(f'shared return did not pass: {last_rejection}')


def paired_geometry(corridors, routes, transforms):
    """Bound separation over both arm sweeps, including different route phases."""
    meshes, at_hold, mounts = {}, {}, {}
    for arm,corridor in corridors.items():
        model = corridor.model
        matrix = transforms[arm]
        mounts[arm] = model.pin.SE3(matrix[:3,:3],matrix[:3,3])
        meshes[arm] = geometry_bounds(model,model.geom,routes[arm],up=load_site_rotation(arm)[:,1],mesh_vertices=True)
    for arm,peer in (('can1','can0'),('can0','can1')):
        model,opposite = corridors[arm].model,corridors[peer].model
        anchor = routes[arm][:1]
        fixed = geometry_bounds(model,model.geom,anchor)
        at_hold[arm] = peer_distance(model,mounts[arm],anchor,fixed,opposite,mounts[peer],routes[peer][0])
    clearance = min(r['minimum_clearance_lower_mm'] for r in at_hold.values())
    clearance -= sum(max(mesh['radius_bound_mm'] for mesh in arm_meshes) for arm_meshes in meshes.values())
    if clearance<=0.:
        raise ValueError('no positive modeled peer clearance over independent outbound and return phases')
    return meshes,at_hold,clearance


def build(session, first, last, scale, hold_manifests):
    limits = Limits(25.,8.,6.,50.,20.,10)
    paths, corridors, outcomes = {}, {}, {}
    holds, sources = {}, {}
    clock = None
    for arm in ARMS:
        archive = hold_manifests[arm]
        hold = json.loads(archive.read_text())
        if hold['channel']!=arm or not hold.get('enabled_by_this_session') or not all(hold['final_enabled_feedback']):
            raise ValueError(f'{arm} requires a verified owned HOLD')
        anchor = np.asarray(hold['final_hold_joints_rad'])
        holds[arm] = dict(manifest=str(archive.resolve()), sha256=sha256(archive), q_rad=anchor.tolist())
        manifest = json.loads((session/arm/'manifest.json').read_text())
        model = configured_model(manifest)
        events = load_arm(session,arm)
        segment = next((frames for frames,_ in clutch_segments(events['quest_input'],arm)
                        if frames[0]['sequence']<=first<last<=frames[-1]['sequence']),())
        rows = [row for row in segment if first<=row['sequence']<=last]
        if [row['sequence'] for row in rows]!=list(range(first,last+1)):
            raise ValueError(f'{arm} window is outside a continuous recorded clutch')
        marks = [(row['sequence'],row['quest_sample_s']) for row in rows]
        if clock is not None and clock!=marks:
            raise ValueError('both arms must use the same recorded Quest clock')
        clock = marks
        axes = next((row for row in reversed(events['axes_ready'])
                     if row['host_monotonic_ns']<=rows[0]['received_ns']),None)
        if axes is None or not manifest['rotation']:
            raise ValueError(f'{arm} requires recorded heading and rotation tracking')
        config = dict(rotation=True, basis=axes['base_from_head'],
                      translation_basis=axes.get('translation_from_head',axes['base_from_head']),
                      posture_origin_rad=anchor.tolist(),ik_iterations=3)
        sources[arm] = dict(events_sha256=sha256(session/arm/'events.jsonl'),
                            manifest_sha256=sha256(session/arm/'manifest.json'),
                            clutch_config=config)
        hand,phase,sequences = sample_path(rows,arm,scale)
        # Dwell at the last source pose so that both models can settle before reversing.
        dwell = math.ceil(.4/CONTROL_PERIOD_S)
        hand = np.concatenate((hand,np.repeat(hand[-1:],dwell,axis=0)))
        q,failure = simulate(model,anchor,config,hand,limits)
        start = model.pose(anchor)
        mapped = [fixed_target(hand[0],h,start,np.asarray(config['basis']),1.,True,
                               np.asarray(config['translation_basis'])) for h in hand]
        outcome = evaluate(model,anchor,q,mapped,limits,failure)
        if not outcome['complete']:
            raise ValueError(f'{arm} outbound failed: {outcome["first_rejection"]}')
        peak = peak_joint_acceleration(q)
        if np.any(peak>model.joint_acc+1e-8):
            raise ValueError(f'{arm} outbound exceeds a joint acceleration limit')
        outcome['outbound_joint_acceleration_deg_s2'] = np.rad2deg(peak).tolist()
        paths[arm],outcomes[arm],corridors[arm] = q,outcome,Corridor(model,anchor,limits)
    reverse = synchronized_return(paths,corridors)
    routes = {}
    for arm,q in paths.items():
        model = corridors[arm].model
        route = np.concatenate((q,reverse[arm][1:]))
        peak = peak_joint_acceleration(route)
        if np.any(peak>model.joint_acc+1e-8):
            raise ValueError(f'{arm} joined outward and return route exceeds a joint acceleration limit')
        routes[arm] = route
        outcomes[arm]['return_joint_acceleration_deg_s2'] = np.rad2deg(peak_joint_acceleration(reverse[arm])).tolist()
    transforms = installed_mounts()
    meshes,at_hold,clearance = paired_geometry(corridors,routes,transforms)
    return dict(zero_motion_only=True,source=str(session.resolve()),source_arms=sources,source_frames=clock,
                source_phase_s=phase.tolist(),mounts={arm:matrix.tolist() for arm,matrix in transforms.items()},
                source_sequences=sequences,control_period_s=CONTROL_PERIOD_S,nominal_time_scale=scale,
                dwell_ticks=dwell,translation_gain=1.,limits=asdict(limits),holds=holds,
                comparison=outcomes,mesh_bounds=meshes,peer_clearance_at_hold=at_hold,
                modeled_peer_clearance_lower_mm=clearance,
                forward_rad={arm:q.tolist() for arm,q in paths.items()},
                return_rad={arm:q.tolist() for arm,q in reverse.items()})


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('session',type=Path)
    parser.add_argument('--window',nargs=2,type=int,required=True,metavar=('FIRST','LAST'))
    parser.add_argument('--scale',type=int,default=8)
    parser.add_argument('--left-hold',type=Path,help='archived can1 HOLD manifest (default: current HOLD)')
    parser.add_argument('--right-hold',type=Path,help='archived can0 HOLD manifest (default: current HOLD)')
    parser.add_argument('--output',type=Path,required=True)
    args = parser.parse_args()
    if not 1<=args.scale<=20 or not 0<args.window[0]<args.window[1]:
        parser.error('use an ordered window and a time scale between 1 and 20')
    if args.output.exists():
        parser.error('use a new output file')
    holds = {'can1':args.left_hold or current_hold('can1')/'manifest.json',
             'can0':args.right_hold or current_hold('can0')/'manifest.json'}
    document(args.output,build(args.session,*args.window,args.scale,holds))


if __name__ == '__main__':
    main()
