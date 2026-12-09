#!/usr/bin/env python3
"""Compare cadence and target traces per original Quest clip in dual preview logs."""

import argparse
from collections import defaultdict
from itertools import groupby
import json
from pathlib import Path

import numpy as np
from scipy.signal import savgol_filter
from scipy.spatial.transform import Rotation

from quest_raw_preview import control_cadence
from quest_research_metrics import DT, align
from quest_timing_report import percentiles, read_rows


def proposal_motion(proposals):
    dynamics = defaultdict(list)
    for _, rows in groupby(proposals, key=lambda r: r['anchor_sequence']):
        rows = list(rows)
        stamps = np.array([r['host_monotonic_ns'] for r in rows],dtype=np.int64)
        # Keep holds, long pauses and reanchors out of interpolation. They
        # remain visible in the separate interval/coverage metrics.
        for segment in np.split(np.arange(len(rows)), np.flatnonzero(np.diff(stamps) > 40_000_000) + 1):
            if len(segment) < 9:
                continue
            commands = {stamps[i]: (rows[i]['q_target'], rows[i]['tcp']) for i in segment}
            for _,(xyz,q,rot),_ in align(commands,commands):
                angular = (rot[1:]*rot[:-1].inv()).as_rotvec()/DT
                for name, values, deriv in (('tcp_mm_s3',xyz,3),('joint_rad_s3',q,3),
                                            ('tcp_angular_rad_s3',angular,2)):
                    jerk = savgol_filter(values,7,3,deriv=deriv,delta=DT,axis=0)[3:-3]
                    dynamics[name].extend(np.linalg.norm(jerk,axis=1))
    return {name: dict(samples=len(values),**percentiles(values)) for name,values in dynamics.items() if values}


def measure(events, clip):
    low, high = clip['replay_from'], clip['replay_until']-1
    source = {r['sequence']:r for r in events['quest_input'] if low <= r['sequence'] <= high}
    proposals = [r for r in events['proposed_target'] if r['quest_sequence'] in source]
    if {low,high} - source.keys() or not proposals:
        return dict(covered=False,reason='missing raw endpoints or proposals'),{}
    start,end = (source[k]['received_ns'] for k in (low,high))
    ticks = [r['tick_ns'] for r in events['control_tick'] if start <= r['tick_ns'] <= end]
    submitted = np.array([r['host_monotonic_ns'] for r in proposals],dtype=np.int64)
    gaps = np.diff(submitted)/1e6
    head,tail = (source[proposals[0]['quest_sequence']]['received_ns']-start)/1e6, (
        end-source[proposals[-1]['quest_sequence']]['received_ns'])/1e6
    interruptions = [r['reason'] for r in events['follow_interrupted'] if start <= r['host_monotonic_ns'] <= end]
    ideal = np.array([r['ideal_tcp'] for r in proposals])
    actual = np.array([r['tcp'] for r in proposals])
    error_mm = np.linalg.norm((actual[:, :3, 3] - ideal[:, :3, 3])*1000,axis=1)
    error_deg = np.rad2deg((Rotation.from_matrix(ideal[:, :3, :3]).inv() *
                           Rotation.from_matrix(actual[:, :3, :3])).magnitude())
    latency = [(r['host_monotonic_ns']-source[r['quest_sequence']]['received_ns'])/1e6 for r in proposals]
    result = dict(covered=max(head,tail)<=40. and not interruptions, edge_gap_ms=[head,tail],
                  interruptions=interruptions, proposal_intervals_ms=percentiles(gaps),
                  proposal_pauses_over_40_ms=int(np.count_nonzero(gaps>40.)),
                  proposal_count=len(proposals), input_to_proposal_ms=percentiles(latency),
                  target_jerk=proposal_motion(proposals),
                  tick_time_s=[(tick-start)/1e9 for tick in ticks],
                  grid_drift_trace_ms=[(tick-ticks[0])/1e6-index*DT*1000 for index,tick in enumerate(ticks)])
    result.update(control_cadence(events,start,end))
    errors = {r['quest_sequence']:(float(pos),float(rot)) for r,pos,rot in zip(proposals,error_mm,error_deg)}
    return result,errors


def review(run, labels, expected_variants=('relative-clock','absolute-clock')):
    manifest = json.loads((run/'result.json').read_text())
    if not manifest['completed']:
        raise ValueError('cadence comparison is incomplete')
    indexed = defaultdict(dict)
    for trial in manifest['rounds']:
        folder = run/trial['folder']
        mode = json.loads((folder/'manifest.json').read_text())
        if mode['actions_applied_to_robot'] or mode['preview_frames_sent']:
            raise ValueError('cadence comparison must contain zero-motion previews')
        labels_in_window = [clip for clip in labels if clip['arm']==trial['arm'] and any(
            w['press']==trial['press'] and w['press']<clip['replay_until']<=w['release']+1 for w in manifest['clips'])]
        if not labels_in_window:
            continue
        events = defaultdict(list)
        for row in read_rows(folder/'events.jsonl'):
            if row['event'] in ('quest_input','proposed_target','follow_interrupted','control_tick','control_cadence_rebased'):
                events[row['event']].append(row)
        for clip in labels_in_window:
            indexed[clip['clip_id'],trial['repeat']][trial['variant']] = measure(events,clip)
    results = []
    for (label,repeat),variants in sorted(indexed.items()):
        if set(variants) != set(expected_variants):
            raise ValueError(f'{label}/{repeat}: missing or unexpected preview variant')
        common = set.intersection(*(set(errors) for _,errors in variants.values()))
        result = dict(clip=label,repeat=repeat,exact_common_input_sequences=len(common),variants={})
        for name,(measurement,errors) in variants.items():
            if common:
                pos,rot = np.sqrt(np.mean(np.square([errors[key] for key in sorted(common)]),axis=0))
                measurement.update(common_source_target_rmse_mm=float(pos),common_source_target_rmse_deg=float(rot))
            result['variants'][name] = measurement
        results.append(result)
    if {row['clip'] for row in results} != {clip['clip_id'] for clip in labels}:
        raise ValueError('cadence log does not contain every labeled clip')
    return results


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('run',type=Path)
    parser.add_argument('labels',type=Path)
    parser.add_argument('--variants',nargs=2,default=('relative-clock','absolute-clock'),
                        metavar=('BASELINE','CANDIDATE'))
    parser.add_argument('--output',type=Path,required=True)
    args = parser.parse_args()
    labels = json.loads(args.labels.read_text())
    data = dict(run=str(args.run.resolve()), clip_definition=str(args.labels.resolve()),
                method=('Compare zero-motion targets on the original labeled sequences. Pose RMSE compares the '
                        'candidate TCP to the output of the unit-gain clutch on common Quest sequences. '
                        'Jerk uses proposal times on a 50 Hz grid, 7-point cubic Savitzky–Golay, with gaps '
                        '>40 ms and reanchors split before interpolation. No physical tracking is inferred.'),
                results=review(args.run,labels,args.variants))
    with args.output.open('x') as stream:
        json.dump(data,stream,indent=2,allow_nan=False)
        stream.write('\n')


if __name__ == '__main__':
    main()
