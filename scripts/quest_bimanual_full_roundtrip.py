#!/usr/bin/env python3
"""Build a passive round-trip plan from an archived full shared-clock comparison."""

import argparse
from dataclasses import asdict, fields
import json
import math
from pathlib import Path

import numpy as np

from auto_research_teleop import configured_model, load_arm, sha256
from nero_research_round import Limits, START_TOL_M, START_TOL_RAD
from nero_safe_teleop import CONTROL_PERIOD_S, vector7
from quest_bimanual_full_screen import (hold_meshes, independent_peer_clearance, stand_box_clearance,
                                       synchronized_actions, validate_synchronized_route)
from quest_bimanual_pilot import peak_joint_acceleration, synchronized_return
from quest_bimanual_scope import confirmed_wrist_scope, route_corridor
from quest_calibrate import installed_mounts
from quest_episode import CHANNELS, document
from quest_qualified_retime import physical_waypoints
from quest_research_batch import current_hold
from quest_swept_motion import joint_box_mesh_travel, peer_box_bounds, qualified_clock, swept_boxes


def original_route(entry, mark, session):
    archive = Path(entry['qualification'])
    if sha256(archive/'qualification.json')!=entry['qualification_sha256']:
        raise ValueError('archived qualification changed')
    plan,record,phase = qualified_clock(archive)
    physical_waypoints(entry,plan)
    arm = plan['channel']
    stamps = {row['sequence']:row['quest_sample_s'] for row in load_arm(session,arm)['quest_input']}
    source = [(seq,stamps[seq]) for seq in range(mark['replay_from'],mark['replay_until'])]
    raw = np.asarray(json.loads((archive/'test_timeline.json').read_text())['raw_phase_s'])
    sampled = np.array([t-source[0][1] for _,t in source])
    if arm!=mark['arm'] or not np.array_equal(raw,sampled):
        raise ValueError(f'{arm}: archived plan does not use the marked Quest clock')
    split = record['test_start_tick']
    return plan,split,phase,source


def build(screen_path, labels, *, wrist_scopes=False):
    screen = json.loads(screen_path.read_text())
    if screen['analysis_only'] is not True or screen['motion_output'] is not False:
        raise ValueError('expected a full shared-clock analysis')
    index = Path(screen['index'])
    if sha256(index)!=screen['index_sha256'] or sha256(labels)!=screen['labels_sha256']:
        raise ValueError('recorded qualification index or labels changed')
    session = Path(screen['session'])
    pair, = screen['pairs']
    selected = dict(zip(CHANNELS,(pair['left'],pair['right']),strict=True))
    rows = {row['clip']:row for row in json.loads(index.read_text())['clips']}
    marks = {row['clip_id']:row for row in json.loads(labels.read_text())}
    original = {arm:original_route(rows[clip],marks[clip],session) for arm,clip in selected.items()}
    scoped = {arm:confirmed_wrist_scope(rows[clip],original[arm][0]) for arm,clip in selected.items()} if wrist_scopes else {}
    starts = [route[3][0][1] for route in original.values()]
    phases = [route[2]+(stamp-min(starts)) for route,stamp in zip(original.values(),starts,strict=True)]
    candidate = screen['synchronized_candidate']
    paths = {arm:np.asarray(route[0]['q_rad']) for arm,route in original.items()}
    phase,actions = synchronized_actions([paths[arm][original[arm][1]:] for arm in CHANNELS],phases,
                                         candidate['stretch'])
    if not np.array_equal(phase,candidate['source_phase_s']):
        raise ValueError('shared source clock no longer matches the analysis')
    archived_entry = max(route[1] for route in original.values())
    if archived_entry!=candidate['entry_steps']:
        raise ValueError('shared entry length differs from the analysis')

    # Replay from the exact current HOLD after a short, checked bridge to the archived start.
    t = np.arange(30)/30
    bridge = t**3*(10.+t*(-15.+6.*t))
    entry_ticks = len(bridge)+archived_entry
    dwell_ticks = math.ceil(.8/CONTROL_PERIOD_S)
    mounts = installed_mounts()
    outbound, holds, sources, checks, corridors = {}, {}, {}, {}, {}
    common = Limits(**{field.name:min(route[0]['limits'][field.name] for route in original.values())
                       for field in fields(Limits)})
    for arm,action in zip(CHANNELS,actions,strict=True):
        _,split,_,frames = original[arm]
        old = paths[arm]
        entry = np.vstack((np.repeat(old[:1],archived_entry-split,axis=0),old[:split]))
        archive_target = np.vstack((entry,action))
        if not np.array_equal(archive_target,candidate['routes'][arm]['target_rad']):
            raise ValueError(f'{arm}: archived waypoints differ from the shared-clock analysis')
        hold_path = current_hold(arm)/'manifest.json'
        hold = json.loads(hold_path.read_text())
        if hold['channel']!=arm or not hold['enabled_by_this_session'] or hold['final_enabled_feedback']!=[True]*7:
            raise ValueError(f'{arm}: expected an owned, enabled HOLD')
        start = vector7(hold['final_hold_joints_rad'])
        inputs = session/arm
        model = configured_model(json.loads((inputs/'manifest.json').read_text()))
        if not model.certify_adjacent_clearance():
            raise ValueError(f'{arm}: adjacent geometry certificate failed')
        if (np.max(np.abs(start-old[0]))>START_TOL_RAD
                or np.linalg.norm(model.pose(start).translation-model.pose(old[0]).translation)>START_TOL_M):
            raise ValueError(f'{arm}: owned HOLD differs from the archived route start')
        approach = start+bridge[:,None]*(old[0]-start)
        outbound[arm] = np.vstack((approach,archive_target))
        corridors[arm] = route_corridor(model,start,common,scoped.get(arm))
        holds[arm] = dict(manifest=str(hold_path.resolve()),sha256=sha256(hold_path),q_rad=start.tolist())
        sources[arm] = dict(manifest_sha256=sha256(inputs/'manifest.json'),events_sha256=sha256(inputs/'events.jsonl'),
                            source_frames=frames)
    reverse = synchronized_return(outbound,corridors)

    mesh_travel, full_path = {}, {}
    for arm in CHANNELS:
        corridor = corridors[arm]
        plan = dict(original[arm][0],start_q_rad=corridor.start.tolist(),limits=asdict(corridor.limits))
        outbound[arm] = np.vstack((outbound[arm],np.repeat(outbound[arm][-1:],dwell_ticks,axis=0)))
        joined = np.vstack((outbound[arm],reverse[arm][1:]))
        full_path[arm] = joined
        if (not np.array_equal(joined[-1],corridor.start)
                or np.any(peak_joint_acceleration(joined)>corridor.model.joint_acc+1e-8)):
            raise ValueError(f'{arm}: invalid full round-trip acceleration or final pose')
        route = dict(planning=dict(model=corridor.model,mount=mounts[arm],plan=plan))
        checks[arm],mesh_travel[arm] = validate_synchronized_route(route,joined,corridor=corridor)
        boxes = joint_box_mesh_travel(corridor.model,np.abs(joined-corridor.start).max(axis=0)+START_TOL_RAD)
        checks[arm]['joint_box_max_mesh_travel_mm'] = max(boxes.values())
    separation = independent_peer_clearance(*(mesh_travel[arm] for arm in CHANNELS))
    if separation['lower_mm']<=0.:
        separation = stand_box_clearance({arm:c.model for arm,c in corridors.items()},full_path,mounts,separation)
    if separation['lower_mm']<=0.:
        raise ValueError('no positive peer bound over the modeled round trip')
    result = dict(analysis_only=True,zero_motion_only=True,translation_gain=1.,
                control_period_s=CONTROL_PERIOD_S,limits=asdict(common),
                comparison=checks,peer_clearance_roundtrip=separation,
                original_screen=dict(path=str(screen_path.resolve()),sha256=sha256(screen_path)),
                source=str(session.resolve()),source_arms=sources,holds=holds,
                mounts={arm:mount.tolist() for arm,mount in mounts.items()},
                source_phase_s=phase.tolist(),entry_ticks=entry_ticks,dwell_ticks=dwell_ticks,
                forward_rad={arm:q.tolist() for arm,q in outbound.items()},
                return_rad={arm:q.tolist() for arm,q in reverse.items()})
    if scoped:
        result['wrist_scopes'] = scoped
    return result


def envelope(path):
    from quest_bimanual_preview import plan_inputs

    plan = json.loads(path.read_text())
    if plan.get('analysis_only') is not True:
        raise ValueError('expected an analysis-only full round-trip plan')
    _,_,sources,_,mounts,_,routes = plan_inputs(plan,require_current_hold=False,allow_analysis_only=True)
    mesh_boxes = {arm:swept_boxes(configured_model(sources[arm]),routes[arm],mounts[arm]) for arm in CHANNELS}
    pairs = peer_box_bounds(mesh_boxes)
    return dict(analysis_only=True,motion_output=False,plan=str(path.resolve()),plan_sha256=sha256(path),
                tightest_pair=min(pairs,key=lambda row:row['clearance_lower_mm']),
                peer_pairs=pairs,
                mesh_boxes_mm={arm:{name:dict(lower=lo.tolist(),upper=hi.tolist()) for name,(lo,hi) in boxes.items()}
                               for arm,boxes in mesh_boxes.items()})


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('artifact',type=Path)
    operation = parser.add_mutually_exclusive_group(required=True)
    operation.add_argument('--labels',type=Path,help='construct a passive plan from this screen and label file')
    operation.add_argument('--inspect-envelope',action='store_true',help='bound a passive round trip in the stand frame')
    parser.add_argument('--wrist-scopes',action='store_true',help='bind the exact archived per-arm L2/R2 motion scopes')
    parser.add_argument('--output',type=Path,required=True)
    args = parser.parse_args()
    if args.inspect_envelope and args.wrist_scopes:
        parser.error('--wrist-scopes applies when constructing a plan with --labels')
    result = envelope(args.artifact) if args.inspect_envelope else build(args.artifact,args.labels,wrist_scopes=args.wrist_scopes)
    document(args.output,result)


if __name__=='__main__':
    main()
