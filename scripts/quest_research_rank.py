#!/usr/bin/env python3
"""Select an offline smoothness candidate on tune clips, then check held-out clips."""
import argparse
from collections import defaultdict
import json
from pathlib import Path
from statistics import median

from nero_safe_teleop import CONTROL_PERIOD_S
from quest_timing_report import read_rows


def compare(base, trial):
    """Read metrics on identical clips and flag accuracy or responsiveness regressions."""
    guard = []
    pos = trial['rms']['pos_error_mm']-base['rms']['pos_error_mm']
    ang = trial['rms']['rot_error_deg']-base['rms']['rot_error_deg']
    if pos>max(.5,.1*base['rms']['pos_error_mm']):
        guard.append('position RMSE')
    if ang>max(.5,.1*base['rms']['rot_error_deg']):
        guard.append('orientation RMSE')
    modeled_delta = None
    if 'modeled_tcp_rmse_mm' in base and 'modeled_tcp_rmse_mm' in trial:
        modeled_delta = trial['modeled_tcp_rmse_mm']-base['modeled_tcp_rmse_mm']
        if modeled_delta>max(.5,.1*base['modeled_tcp_rmse_mm']):
            guard.append('modeled feedback position RMSE')
    before = base.get('tcp_linear_group_lag_ms')
    after = trial.get('tcp_linear_group_lag_ms')
    lag = None if before is None or after is None else after-before
    if after is None and before is not None:
        guard.append('motion correlation')
    if lag is not None and lag>CONTROL_PERIOD_S*1000:
        guard.append('additional lag')
    before_ang = base.get('tcp_angular_group_lag_ms')
    after_ang = trial.get('tcp_angular_group_lag_ms')
    angular_lag = None if before_ang is None or after_ang is None else after_ang-before_ang
    if before_ang is not None and after_ang is None:
        guard.append('angular motion correlation')
    if angular_lag is not None and angular_lag>CONTROL_PERIOD_S*1000:
        guard.append('additional angular lag')
    if trial['proposal_pauses_over_40ms']>base['proposal_pauses_over_40ms']:
        guard.append('additional proposal pauses')
    tail = []
    trial_stops = {(s['window']['start'],s['window']['end']):s['result'] for s in trial.get('stop_metrics',[])}
    for stop in base.get('stop_metrics',[]):
        start,end = stop['window']['start'],stop['window']['end']
        reference,candidate = stop['result'],trial_stops.get((start,end))
        if reference and candidate:
            tail.append(candidate['max_residual_mm']-reference['max_residual_mm'])
            for metric, reason in (('final_position_error_mm', 'stop position error'),
                                   ('final_rotation_error_deg', 'stop orientation error')):
                before_error,after_error = reference.get(metric),candidate.get(metric)
                if before_error is not None and (after_error is None or after_error-before_error>max(.5,.1*before_error)):
                    if reason not in guard:
                        guard.append(reason)
        elif reference:
            guard.append('missing stop tail')
    if tail and max(tail)>.5:
        guard.append('stop tail')
    quality = {}
    for metric in ('tcp_jerk_mm_s3','tcp_angular_jerk_rad_s3','joint_jerk_rad_s3'):
        if metric in base and base[metric]['p95']>1e-6:
            if metric in trial:
                quality[metric] = trial[metric]['p95']/base[metric]['p95']
            else:
                guard.append(f'missing {metric}')
    return dict(press_sequence=trial['press'],clip_id=trial.get('clip_id'),arm=trial['arm'],split=trial['split'],
                position_rmse_delta_mm=pos,rotation_rmse_delta_deg=ang,lag_delta_ms=lag,angular_lag_delta_ms=angular_lag,
                modeled_feedback_rmse_delta_mm=modeled_delta,tail_delta_mm=tail,jerk_ratio=quality,regressions=guard)


def rank_scope(baseline, variants):
    scored = []
    for name,observations in variants.items():
        clips = [compare(baseline[k],row) for k,row in observations.items()]
        missing = baseline.keys()-observations.keys()
        tune = [r for r in clips if r['split']=='tune']
        holdout = [r for r in clips if r['split']=='validation']
        ratios = [k for r in tune for k in r['jerk_ratio'].values()]
        score = median(ratios) if ratios else None
        tune_ok = bool(tune) and all(not r['regressions'] for r in tune) and score is not None and score<1.
        validation_ok = bool(holdout) and all(not r['regressions'] for r in holdout)
        scored.append(dict(candidate=name,tune_median_jerk_ratio=score,
                           tune_admissible=tune_ok and not any(k[2]=='tune' for k in missing),
                           validation_admissible=validation_ok and not any(k[2]=='validation' for k in missing),
                           missing_clips=sorted(missing,key=lambda k:(k[0],str(k[1]),k[2])),clips=clips))
    scores = sorted(scored,key=lambda r: (not r['tune_admissible'],
                                            float('inf') if r['tune_median_jerk_ratio'] is None
                                            else r['tune_median_jerk_ratio']))
    selected = next((r for r in scores if r['tune_admissible']),None)
    return dict(selected_on_tune=selected['candidate'] if selected else None,
                accepted_on_holdout=selected['candidate'] if selected and selected['validation_admissible'] else None,
                candidates=scores)


def group_results(rows):
    observations = defaultdict(dict)
    for row in rows:
        key = (row['arm'],row.get('clip_id',row['press']),row['split'])
        candidate = observations[row['candidate']]
        if key in candidate:
            raise ValueError(f'duplicate {row["candidate"]} result for {key}')
        candidate[key] = row
    baseline = observations.pop('current', {})
    if not baseline or any(candidate.keys()-baseline.keys() for candidate in observations.values()):
        raise ValueError('every clip needs a matching current baseline')
    return baseline,observations


def verify_identical_targets(rows, directory):
    """Check command equality independently of the smoothness or timing score."""
    baseline,candidates = group_results(rows)
    fields = ('sequence','t_ns','q','blocked','proposal')

    def targets(row):
        file = row['log']
        if Path(file).name!=file:
            raise ValueError(f'invalid target log name: {file}')
        points = [tuple(item[field] for field in fields) for item in read_rows(directory/file)]
        if not points or len(points)!=row['ticks']:
            raise ValueError(f'incomplete target log: {file}')
        return points

    if not candidates:
        raise ValueError('target verification requires a candidate')
    counts = []
    for key,reference in baseline.items():
        expected = targets(reference)
        for name,clips in candidates.items():
            if key not in clips:
                raise ValueError(f'{name} has no target log for {key}')
            actual = targets(clips[key])
            if actual!=expected:
                difference = next((i for i,(a,b) in enumerate(zip(expected,actual),1) if a!=b),
                                  min(len(actual),len(expected))+1)
                raise ValueError(f'{name} changes {key} at control point {difference}')
        counts.append(dict(arm=key[0],clip=key[1],split=key[2],control_points=len(expected)))
    return dict(fields=list(fields),candidates=list(candidates),clips=counts,
                total_control_points=sum(item['control_points'] for item in counts))


def rank(rows):
    baseline,observations = group_results(rows)

    result = rank_scope(baseline,observations)
    result['by_arm'] = {
        arm:rank_scope({k:v for k,v in baseline.items() if k[0]==arm},
                       {name:{k:v for k,v in rows.items() if k[0]==arm} for name,rows in observations.items()})
        for arm in sorted({k[0] for k in baseline})
    }
    result['score'] = ('Median of paired per-clip p95 TCP linear, TCP angular, and joint jerk ratios on tune. '
                       'Filter regressions: TCP/rotation RMSE > max(10%,0.5 mm/deg), extra linear or angular lag >20 ms, '
                       'new pause >40 ms, loss of motion correlation or >0.5 mm increase in stop tail. '
                       'When the baseline records final tracking at a stop, require a matching reading '
                       'and apply the TCP/rotation error thresholds to that reading too. '
                       'Tuning and validation each require all corresponding baseline clips.')
    return result


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('experiment',type=Path)
    p.add_argument('--output',required=True,type=Path)
    p.add_argument('--require-identical-targets',action='store_true',
                   help='require identical input sequence, tick, joint target and proposal state in all clips')
    args = p.parse_args()
    try:
        rows = json.loads((args.experiment/'results.json').read_text())
        result = rank(rows)
        if args.require_identical_targets:
            result['identical_targets'] = verify_identical_targets(rows,args.experiment)
    except (OSError,ValueError,KeyError) as error:
        p.error(str(error))
    with args.output.open('x') as out:
        json.dump(result,out,indent=2,allow_nan=False)
        out.write('\n')
    print(args.output.resolve())


if __name__=='__main__':
    main()
