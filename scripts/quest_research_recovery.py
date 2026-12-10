#!/usr/bin/env python3
"""Prepare a checked single-segment return from an interrupted mesh-guarded replay."""

import argparse
from dataclasses import asdict, replace
import json
import math
from pathlib import Path

import numpy as np

from auto_research_teleop import configured_model, sha256
from nero_research_round import Limits, SWEEP_DIRECTIONS, preflight, recovery_hold_path
from nero_safe_teleop import CONTROL_PERIOD_S, load_site_rotation
from quest_calibrate import installed_mounts
from quest_clearance_preview import peer_distance
from quest_episode import document
from quest_research_batch import load_batch, save_batch
from quest_swept_motion import geometry_bounds


def prepare(incident, output, *, preview_only=False):
    result = json.loads((incident/'result.json').read_text())
    if not result['execute'] or result['completed'] or not result['rounds']:
        raise ValueError('recovery needs a stopped physical research run')
    stopped = result['rounds'][-1]
    if stopped['return_verified'] or not stopped['actions_applied'] or not stopped['returncode']:
        raise ValueError('there is no interrupted motion to recover')
    batch_path = Path(result['batch'])
    batch,digest = load_batch(batch_path)
    if digest!=result['batch_sha256']:
        raise ValueError('interrupted batch no longer matches the recorded digest')
    manifest_path = (incident/stopped['folder']/'manifest.json').resolve()
    manifest = json.loads(manifest_path.read_text())
    plan_path = Path(manifest['research_plan']).resolve()
    if plan_path not in {(batch_path/entry['file']).resolve() for entry in batch['plans']}:
        raise ValueError('interrupted worker did not use a plan in the recorded batch')
    old = json.loads(plan_path.read_text())
    channel = old['channel']
    peer_channel = 'can0' if channel=='can1' else 'can1'
    hold = np.asarray(manifest['final_hold_joints_rad'])
    origin = np.asarray(old['start_q_rad'])
    if hold.shape!=(7,) or not np.isfinite(hold).all():
        raise ValueError('interrupted run did not retain a valid fault HOLD')
    mesh_stop = old['mesh_stop_mm']
    stationary_peer = np.asarray(old['stationary_peer_q_rad'])
    experiment = json.loads((Path(old['source_experiment'])/'experiment.json').read_text())
    model,peer = (configured_model(experiment['device_manifest'][arm]) for arm in (channel,peer_channel))
    if not model.certify_adjacent_clearance():
        raise ValueError('adjacent clearance certificate failed')
    peer.validate(stationary_peer,measured=True)

    # A direct segment stays within the two endpoint joint boxes. Its Cartesian
    # corridor and directional mesh coverage are checked independently below.
    limits = replace(Limits(**old['limits']),tcp_speed_mm_s=10.,joint_speed_deg_s=5.)
    count = max(2,math.ceil(float(np.abs(origin-hold).max())/.005)+1)
    straight = np.linspace(hold,origin,count)
    positions = np.array([model.pose(sample).translation for sample in straight])
    # The quintic progress law has a maximum slope of 1.875. Hold back
    # 20 percent from the hard send-time speed limits for pacing overhead.
    tcp_travel = float(np.linalg.norm(np.diff(positions,axis=0),axis=1).max())*(count-1)
    joint_travel = float(np.abs(origin-hold).max())
    duration = 1.875*max(tcp_travel/.008,joint_travel/math.radians(4.))
    intervals = math.ceil(duration/CONTROL_PERIOD_S)
    t = np.linspace(0.,1.,intervals+1)
    progress = t**3*(10.+t*(-15.+6.*t))
    q = hold+progress[:,None]*(origin-hold)
    q[0],q[-1] = hold,origin
    # Reverse for the geometry anchor. The interpolated segments are identical.
    mesh = geometry_bounds(model,model.geom,q[::-1],up=load_site_rotation(channel)[:,1],mesh_vertices=True)
    sweep = {axis:max(obj[axis+'_bound_mm'] for obj in mesh) for axis in SWEEP_DIRECTIONS}
    if any(sweep[axis]>mesh_stop[axis] for axis in SWEEP_DIRECTIONS):
        raise ValueError('direct return exceeds the interrupted run’s mesh stop threshold')
    mounts = {arm:model.pin.SE3(matrix[:3,:3],matrix[:3,3]) for arm,matrix in installed_mounts().items()}
    peer_check = peer_distance(model,mounts[channel],q,mesh,peer,mounts[peer_channel],stationary_peer)
    if peer_check['minimum_clearance_lower_mm']<=0.:
        raise ValueError('direct return does not have a positive peer clearance bound')
    bound = asdict(limits)
    operation = 'recovery-preview' if preview_only else 'recovery'
    plan = dict(schema=1,operation=operation,channel=channel,candidate='direct-held-to-original',
                source_experiment=old['source_experiment'],source_clip_id=old['source_clip_id'],limits=bound,
                start_q_rad=hold.tolist(),recovery_goal_q_rad=origin.tolist(),q_rad=q.tolist(),
                quest_sequences=[old['quest_sequences'][0]]*len(q),retained_ticks=len(q),source_ticks=count,trim_reason=None,
                recovery_hold_manifest=str(manifest_path),recovery_hold_sha256=sha256(manifest_path),
                stationary_peer_q_rad=stationary_peer.tolist(),mesh_stop_mm=mesh_stop,
                certified_adjacent_clearance=True)
    if old.get('requires_workspace_confirmation'):
        plan['requires_workspace_confirmation'] = True
    if not preview_only:
        if manifest.get('error')=='research session stopped':
            plan['recovery_peer_feedback_stop'] = dict(interlock_sha256=sha256(incident/'motion_inhibited.json'),
                                                       result_sha256=sha256(incident/'result.json'))
        recovery_hold_path(plan)
    # Exercise the same motion checks used by the worker, with no CAN access.
    preflight(plan,channel,model,CONTROL_PERIOD_S)
    save_batch(output,[plan],bound,'listed',interrupted_batch_sha256=digest)
    tcp = np.array([model.pose(sample).translation for sample in q])
    document(output/'qualification.json',dict(path='direct joint segment',source=str(incident.resolve()),
             duration_s=intervals*CONTROL_PERIOD_S,waypoints=len(q),
             planned_tcp_speed_peak_mm_s=float(1000*np.linalg.norm(np.diff(tcp,axis=0),axis=1).max()/CONTROL_PERIOD_S),
             planned_joint_speed_peak_deg_s=float(np.rad2deg(np.abs(np.diff(q,axis=0)).max())/CONTROL_PERIOD_S),
             measured_origin_offset_mm=float(1000*np.linalg.norm(
                 model.pose(hold).translation-model.pose(origin).translation)),
             measured_origin_max_joint_offset_deg=float(np.rad2deg(np.abs(hold-origin).max())),
             mesh_bound_mm=sweep,mesh_stop_mm=mesh_stop,peer_clearance=peer_check))


if __name__=='__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('incident',type=Path)
    parser.add_argument('--output',type=Path,required=True)
    parser.add_argument('--preview-only',action='store_true',help='prepare a recovery path that cannot send motion')
    args = parser.parse_args()
    prepare(args.incident,args.output,preview_only=args.preview_only)
