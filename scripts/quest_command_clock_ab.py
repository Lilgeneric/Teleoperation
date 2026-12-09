#!/usr/bin/env python3
"""Separate waypoint shape and measured submission clock in a fixed-phase A/B."""

import argparse
import json
from pathlib import Path

import numpy as np

from auto_research_teleop import sha256
from nero_safe_teleop import CONTROL_PERIOD_S
from quest_episode import document
from quest_research_metrics import jerk_by_bandwidth
from quest_swept_motion import qualified_clock
from quest_timing_report import percentiles, read_rows


def load_action(run, qualification):
    batch = json.loads((run/'result.json').read_text())
    plan, certificate, phase = qualified_clock(qualification)
    if not batch['execute'] or not batch['completed'] or len(batch['rounds'])!=1:
        raise ValueError(f'{run}: expected one completed physical replay')
    trial, = batch['rounds']
    if not trial['return_verified'] or trial['channel']!=plan['channel']:
        raise ValueError(f'{run}: physical arm or verified return disagrees with the qualification')
    start = certificate['test_start_tick']
    path = run/trial['folder']/'events.jsonl'
    rows = [row for row in read_rows(path) if row['event']=='research_waypoint' and row['phase']=='test'
            and row['index']>=start]
    if (len(rows)!=len(phase) or any(row['index']!=i or row['q_target']!=plan['q_rad'][i]
                                   or row['sequence']!=plan['quest_sequences'][i] or row['sent_ns'] is None
                                   or row.get('deadline_missed') for i,row in enumerate(rows,start))):
        raise ValueError(f'{run}: submitted forward path does not match the qualified targets')
    timeline = json.loads((qualification/'test_timeline.json').read_text())
    return dict(clip=certificate['clip'],channel=plan['channel'],phase=phase,timeline=timeline,rows=rows,
                events=str(path.resolve()),events_sha256=sha256(path))


def clock_diagnostics(rows):
    """Assign interval variation to successive stages of a submission."""
    names = ('scheduled tick','wake','geometry','latest feedback and geometry','SDK entry','SDK completion')
    stamps = np.asarray([(row['stages']['scheduled_tick_ns'],row['tick_ns'],row['stages']['geometry_ready_ns'],
                          row['stages']['latest_geometry_ready_ns'],row['stages']['sdk_start_ns'],row['sent_ns'])
                         for row in rows])
    if np.any(np.diff(stamps,axis=1)<0) or np.any(np.diff(stamps[:,0])<=0):
        raise ValueError('submission stage stamps are out of order')
    intervals = np.diff(stamps[:, -1])*1e-6
    segments_ms = np.column_stack((np.diff(stamps[:,0]),np.diff(np.diff(stamps,axis=1),axis=0)))*1e-6
    centered = intervals-intervals.mean()
    total = centered@centered
    # Covariance shares add to one when the interval varies. A negative share
    # means that the stage canceled variation introduced by earlier stages.
    shares = centered@segments_ms/total if total>0 else np.zeros(len(names))
    return dict(interval_ms=percentiles(intervals),interval_std_ms=float(np.std(intervals)),
                variation_share=dict(zip(names,shares.tolist(),strict=True)))


def submit_offset_stress(case):
    """Replay archived preparation costs with the existing forward pacing rule."""
    rows = case['rows']
    scheduled = np.asarray([row['stages']['scheduled_tick_ns'] for row in rows])
    origin = scheduled[0]
    scheduled -= origin
    tick = np.asarray([row['tick_ns']-origin for row in rows])
    geometry = np.asarray([row['stages']['geometry_ready_ns']-origin for row in rows])
    deadline = np.asarray([row['stages']['deadline_ns']-origin for row in rows])
    sent = np.asarray([row['sent_ns']-origin for row in rows])
    speed_ready = np.asarray([row['stages'].get('speed_bound_ready_ns',origin)-origin for row in rows])
    step = np.r_[0,speed_ready[1:]-sent[:-1]]
    tail = sent-np.maximum(geometry,speed_ready)
    if np.any(tail<0) or np.any(step<0):
        raise ValueError('expected a non-paced physical run with the speed release timestamps')
    waypoints = [(row['q_target'],row['tcp']) for row in rows]
    raw_phase = np.asarray(case['timeline']['raw_phase_s'])
    results = []
    for offset_ms in (0,4,6,8,10,12,14):
        projected = np.empty_like(sent)
        projected[0] = sent[0]
        for i in range(1,len(projected)):
            offset = offset_ms*1_000_000 if i<len(projected)-1 else 0
            projected[i] = max(geometry[i],tick[i]+offset,projected[i-1]+step[i])+tail[i]
        if offset_ms==0 and not np.array_equal(projected,sent):
            raise ValueError('the non-paced projection does not reproduce the recorded clock')
        intervals = np.diff(projected)*1e-6
        margin = (deadline-projected)*1e-6
        trace = dict(zip(projected,waypoints,strict=True))
        bands = jerk_by_bandwidth(trace,trace,phase_reference=(scheduled,case['phase'],raw_phase))['on_raw_phase']
        results.append(dict(offset_ms=offset_ms,interval_std_ms=float(np.std(intervals)),
                            interval_p95_ms=float(np.percentile(intervals,95)),
                            max_interval_ms=float(intervals.max()),minimum_deadline_margin_ms=float(margin.min()),
                            deadlines_exceeded=int((margin<0).sum()),
                            projected_jerk_p95={band:{name:float(np.nanpercentile(np.asarray(values,dtype=float),95))
                                                      for name,values in stats['target'].items()}
                                                for band,stats in bands.items()}))
    return results


def crossover(reference, candidate):
    cases = {'reference':reference,'candidate':candidate}
    phase = reference['phase']
    raw_phase = np.asarray(reference['timeline']['raw_phase_s'])
    if (any(reference[k]!=candidate[k] for k in ('clip','channel')) or not np.array_equal(phase,candidate['phase'])
            or any(reference['timeline'][k]!=candidate['timeline'][k] for k in ('raw_phase_s','raw_target_tcp'))):
        raise ValueError('the two actions must have identical Quest poses and assigned phases')
    clocks = {}
    for name,case in cases.items():
        scheduled = np.asarray([row['stages']['scheduled_tick_ns'] for row in case['rows']])
        sent = np.asarray([row['sent_ns'] for row in case['rows']])
        clocks[name] = (scheduled-scheduled[0],sent-scheduled[0])
    nominal = np.arange(len(phase))*round(CONTROL_PERIOD_S*1e9)
    clocks['uniform'] = (nominal,nominal)
    series = {}
    for name,case in cases.items():
        waypoints = [(row['q_target'],row['tcp']) for row in case['rows']]
        for clock,(scheduled,sent) in clocks.items():
            if np.any(np.diff(sent)<=0):
                raise ValueError(f'{clock}: expected increasing submission times')
            trace = dict(zip(sent,waypoints,strict=True))
            bands = jerk_by_bandwidth(trace,trace,phase_reference=(scheduled,phase,raw_phase))['on_raw_phase']
            series[f'{name}_{clock}'] = {band:metrics['target'] for band,metrics in bands.items()}
    first = next(iter(series.values()))
    table = {}
    for band,metrics in first.items():
        table[band] = {}
        for stat in metrics:
            data = {name:np.asarray(bands[band][stat],dtype=float) for name,bands in series.items()}
            common = np.logical_and.reduce([np.isfinite(values) for values in data.values()])
            if not common.any():
                raise ValueError(f'{band} {stat}: no common original Quest samples')
            table[band][stat] = dict(samples=int(common.sum()),p95={name:float(np.percentile(values[common],95))
                                                                      for name,values in data.items()})
    report = dict(clip=reference['clip'],channel=reference['channel'],motion_output=False,
                  method='Replay the recorded command values on both recorded submission clocks and a uniform 50 Hz '
                         'clock. Compare jerk p95 on the same original Quest samples across all six cases. '
                         'The clock swap is an offline command diagnostic. Encoder response requires physical data.',
                  input_samples=len(raw_phase),cases={name:{key:case[key] for key in ('events','events_sha256')}
                                                     for name,case in cases.items()},
                  clocks={name:clock_diagnostics(case['rows']) for name,case in cases.items()},bands=table)
    if not any('pacing_ready_ns' in row['stages'] for row in candidate['rows']):
        report.update(candidate_offset_stress=submit_offset_stress(candidate),
                      offset_stress_method='Keep archived tick, geometry, effective post-release cost and deadline '
                                           'values. Recalculate the minimum-speed release from the projected previous '
                                           'send. Physical feedback and preparation times can change during a paced trial.')
    return report


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--reference',type=Path,nargs=2,metavar=('BATCH','QUALIFICATION'),required=True)
    parser.add_argument('--candidate',type=Path,nargs=2,metavar=('BATCH','QUALIFICATION'),required=True)
    parser.add_argument('--output',type=Path,required=True)
    args = parser.parse_args()
    reference = load_action(*args.reference)
    candidate = load_action(*args.candidate)
    document(args.output,crossover(reference,candidate))


if __name__=='__main__':
    main()
