#!/usr/bin/env python3
"""Prepare a short rest-to-rest trial on a qualified relocated entry path."""

import argparse
from dataclasses import asdict
import json
import math
from pathlib import Path

import numpy as np

from auto_research_teleop import configured_model
from nero_research_round import Corridor, Limits
from nero_safe_teleop import CONTROL_PERIOD_S, load_site_rotation
from quest_calibrate import installed_mounts
from quest_clearance_preview import peer_distance, timing
from quest_episode import document
from quest_research_batch import load_batch, save_batch
from quest_swept_motion import geometry_bounds


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('qualification',type=Path,help='directory with the full read-only qualification')
    parser.add_argument('--fraction',type=float,required=True,help='fraction along the already checked entry joint segment')
    parser.add_argument('--output',type=Path,required=True)
    args = parser.parse_args()
    if not math.isfinite(args.fraction) or not 0.<args.fraction<=1.:
        parser.error('fraction must be in (0, 1]')
    record = json.loads((args.qualification/'qualification.json').read_text())
    parent = args.qualification/'preview_batch'
    batch,digest = load_batch(parent)
    entry, = batch['plans']
    full = json.loads((parent/entry['file']).read_text())
    if not full.get('zero_motion_only'):
        parser.error('start with the full read-only plan')
    source = json.loads((Path(full['source_experiment'])/'experiment.json').read_text())
    trace = json.loads((Path(record['source'])/record['trace']).read_text())
    channel,peer_channel = full['channel'],record['peer_channel']
    model,peer = (configured_model(source['device_manifest'][arm]) for arm in (channel,peer_channel))
    if not model.certify_adjacent_clearance():
        raise ValueError('adjacent mesh certificate failed')
    approach = np.asarray(trace['approach_rad'])
    origin = approach[0]
    if (not np.array_equal(origin,full['q_rad'][0])
            or not np.array_equal(approach[-1],full['q_rad'][record['entry']['ticks']-1])):
        raise ValueError('the source entry no longer matches the full qualification')
    prefix = origin+args.fraction*(approach-origin)
    limits = Limits(60.,15.,12.,25.,12.,10)
    staged = dict(joints_rad=prefix.tolist(),phase_s=(CONTROL_PERIOD_S*np.arange(len(prefix))).tolist())
    clock,stats,schedule = timing(model,staged,limits,use_sampled_jerk=False)
    q = np.asarray(schedule['joint_rad'])
    corridor = Corridor(model,origin,limits)
    for prior,target in zip(q,q[1:]):
        corridor.step(prior,target,CONTROL_PERIOD_S)
        corridor.path(target,prior)
    mesh = geometry_bounds(model,model.geom,q,up=load_site_rotation(channel)[:,1],mesh_vertices=True)
    bound = max(obj['radius_bound_mm'] for obj in mesh)
    if bound>67.:
        raise ValueError(f'entry exceeds the short trial’s 67 mm model mesh envelope ({bound:.2f} mm)')
    mounts = {arm:model.pin.SE3(matrix[:3,:3],matrix[:3,3]) for arm,matrix in installed_mounts().items()}
    peer_check = peer_distance(model,mounts[channel],q,mesh,peer,mounts[peer_channel],np.asarray(record['peer_q_rad']))
    if peer_check['minimum_clearance_lower_mm']<=0.:
        raise ValueError('entry does not have a positive peer clearance bound')
    bound_record = asdict(limits)
    plan = dict(schema=1,channel=channel,candidate='entry-pilot',source_clip_id=full['source_clip_id']+'-approach',
                source_experiment=full['source_experiment'],limits=bound_record,start_q_rad=q[0].tolist(),
                q_rad=q.tolist(),quest_sequences=[full['quest_sequences'][0]]*len(q),
                retained_ticks=len(q),source_ticks=len(prefix),trim_reason=None,
                stationary_peer_q_rad=record['peer_q_rad'],
                certified_adjacent_clearance=True,enforce_submit_speed=True)
    save_batch(args.output,[plan],bound_record,'listed',parent_plan_sha256=digest)
    document(args.output/'qualification.json',dict(
        timing=stats,clock=clock,max_mesh_displacement_mm=bound,peer_clearance=peer_check,
        peer_q_rad=record['peer_q_rad'],fraction_of_entry_joint_segment=args.fraction))


if __name__=='__main__':
    main()
