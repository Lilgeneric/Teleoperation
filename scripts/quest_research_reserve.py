#!/usr/bin/env python3
"""Derive a common waypoint prefix after a zero-motion joint excursion stop."""

import argparse
from hashlib import sha256
import json
from pathlib import Path

import numpy as np

from nero_research_round import decode_plan
from quest_episode import CHANNELS, document
from quest_research_batch import load_batch
from quest_timing_report import read_rows


def certified_prefix(folder, start, excursion):
    count = 0
    first_outside = None
    for row in read_rows(folder/'events.jsonl'):
        if row['event']!='research_waypoint':
            continue
        if row['sent_ns'] is not None:
            raise ValueError('expected a zero-motion waypoint trace')
        if row['phase']!='test':
            continue
        if row['index']!=count:
            raise ValueError('expected an uninterrupted zero-motion waypoint trace')
        q = np.asarray(row['q_target'],dtype=float)
        if q.shape!=(7,) or not np.isfinite(q).all():
            raise ValueError('invalid joint waypoint in preview trace')
        if first_outside is None and np.max(np.abs(q-start))>excursion:
            first_outside = count
        count += 1
    return count if first_outside is None else first_outside


def prepare(source, preview, channel, reserve_deg, output):
    batch,digest = load_batch(source)
    result = json.loads((preview/'result.json').read_text())
    inhibit = json.loads((preview/'motion_inhibited.json').read_text())
    if (result['execute'] or result['completed'] or result['batch_sha256']!=digest
            or inhibit['channel']!=channel or inhibit['reason']!='research joint excursion outside approved corridor'):
        raise ValueError('requires a matching zero-motion preview stopped at the selected arm’s joint excursion limit')
    limit = batch['limits']['joint_deg']
    if not 0<reserve_deg<limit:
        raise ValueError('planning reserve must be inside the existing joint excursion limit')
    items = [(entry,json.loads((source/entry['file']).read_text())) for entry in batch['plans']
             if entry['channel']==channel]
    if not items or len({plan['press'] for _,plan in items})!=1:
        raise ValueError('expected one comparison segment for the selected arm')
    by_candidate = {entry['candidate']:decode_plan(plan,channel)[1] for entry,plan in items}
    count = min(len(plan['q_rad']) for _,plan in items)
    reviewed = []
    for round_ in result['rounds']:
        if round_['channel']!=channel:
            continue
        if round_.get('actions_applied') or round_.get('return_verified') or round_['candidate'] not in by_candidate:
            raise ValueError('invalid preview round for the selected arm')
        folder = preview/round_['folder']
        prefix = certified_prefix(folder,by_candidate[round_['candidate']],np.deg2rad(limit-reserve_deg))
        count = min(count,prefix)
        reviewed.append(str(folder/'events.jsonl'))
    if not reviewed or count<2:
        raise ValueError('preview has no usable prefix within the planning reserve')
    queued = []
    for entry,plan in items:
        for key in ('q_rad','quest_sequences'):
            plan[key] = plan[key][:count]
        if plan.get('closed_loop') is not None:
            plan['closed_loop']['samples'] = plan['closed_loop']['samples'][:count]
        reason = 'common input prefix within the joint excursion reserve measured in a zero-motion preview'
        plan['retained_ticks'] = count
        plan['trim_reason'] = reason
        plan['derivation'] = dict(source_batch_sha256=digest,previous_zero_motion_events=reviewed,
                                  joint_reserve_deg=reserve_deg,parent_plan_sha256=entry['sha256'])
        decode_plan(plan,channel)
        queued.append((entry,plan,reason))
    output.mkdir(parents=True,exist_ok=False)
    entries = []
    for entry,plan,reason in queued:
        path = output/entry['file']
        document(path,plan)
        entries.append(dict(entry,sha256=sha256(path.read_bytes()).hexdigest(),retained_ticks=count,trim_reason=reason))
    document(output/'batch.json',dict(batch,plans=entries))
    print(f'{output.resolve()}: {count} waypoints for each of {len(entries)} candidates')


if __name__=='__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('source_batch',type=Path)
    parser.add_argument('zero_motion_preview',type=Path)
    parser.add_argument('--arm',choices=CHANNELS,required=True)
    parser.add_argument('--joint-reserve-deg',type=float,required=True)
    parser.add_argument('--output',type=Path,required=True)
    args = parser.parse_args()
    try:
        prepare(args.source_batch,args.zero_motion_preview,args.arm,args.joint_reserve_deg,args.output)
    except (OSError,ValueError,KeyError) as error:
        parser.exit(2,f'{error}\n')
