#!/usr/bin/env python3
"""Compare endpoint-preserving joint smoothing at identical Quest replay times."""

import argparse
import json
import math
from pathlib import Path

import numpy as np
from scipy.signal import savgol_filter
from scipy.sparse import eye
from scipy.sparse.linalg import spsolve

from auto_research_teleop import configured_model
from nero_research_round import Limits
from nero_safe_teleop import CONTROL_PERIOD_S
from quest_episode import document
from quest_input_retime import evaluate, simulate
from quest_research_batch import current_hold, load_batch, save_batch
from quest_stance import fixed_target


def smooth_joint_positions(q,penalty,hold_boundary,*,fixed_edges=1,fixed_samples=None):
    """Keep exact endpoint samples while penalizing third differences."""
    if fixed_edges<1 or len(q)<2*fixed_edges:
        raise ValueError('not enough samples for both fixed edges')
    fixed = np.zeros(len(q),dtype=bool) if fixed_samples is None else np.array(fixed_samples,dtype=bool,copy=True)
    if fixed.shape!=(len(q),):
        raise ValueError('one fixed-sample flag is required per waypoint')
    fixed[:fixed_edges] = fixed[-fixed_edges:] = True
    free = np.flatnonzero(~fixed)
    if not len(free):
        return q.copy()
    identity = eye(len(q),format='csr')
    if hold_boundary:
        identity = identity[np.clip(np.arange(-2,len(q)+2),0,len(q)-1)]
    differences = identity[3:]-3.*identity[2:-1]+3.*identity[1:-2]-identity[:-3]
    interior = differences[:,free]
    held = q.copy()
    held[free] = 0.
    boundary = differences@held
    regularization = eye(interior.shape[1],format='csc')+penalty*(interior.T@interior)
    result = q.copy()
    rhs = q[free]-penalty*(interior.T@boundary)
    result[free] = spsolve(regularization.tocsc(),rhs).reshape(rhs.shape)
    return result


def path_metrics(model,anchor,q,reference,limits,failure):
    result = evaluate(model,anchor,q,reference,limits,failure)
    if len(q)<7:
        return result
    tcp = np.asarray([model.pose(joint).translation for joint in q])*1000
    result['endpoint_step_tcp_mm_s'] = (np.linalg.norm(np.diff(tcp,axis=0)[[0,-1]],axis=1)/CONTROL_PERIOD_S).tolist()
    for key,signal in (('tcp_mm_s3',tcp),('joint_deg_s3',np.rad2deg(q))):
        data = np.pad(signal,((3,3),(0,0)),mode='edge')
        jerk = savgol_filter(data,7,3,deriv=3,delta=CONTROL_PERIOD_S,axis=0)[3:-3]
        norm = np.linalg.norm(jerk,axis=1) if key.startswith('tcp') else np.max(np.abs(jerk),axis=1)
        result[key] = dict(p95=float(np.percentile(norm,95.)),peak=float(np.max(norm)))
        if len(q)>14:
            # Same interior support as the native encoder comparison.
            result[key]['interior_p95'] = float(np.percentile(norm[7:-7],95.))
    return result


def candidate_score(base,smooth,require_interior):
    if not (base['complete'] and smooth['complete'] and 'tcp_mm_s3' in smooth):
        return None
    if (smooth['unscaled_position_rmse_mm'] > base['unscaled_position_rmse_mm']+.5 or
            smooth['unscaled_rotation_rmse_deg'] > base['unscaled_rotation_rmse_deg']+.25):
        return None
    ratio = max(smooth[axis]['p95']/max(base[axis]['p95'],1e-10) for axis in ('tcp_mm_s3','joint_deg_s3'))
    if require_interior and any(
        'interior_p95' not in base[axis] or smooth[axis]['interior_p95']>base[axis]['interior_p95']
        for axis in ('tcp_mm_s3','joint_deg_s3')
    ):
        return None
    return ratio if ratio<.95 else None


def comparison(source,entry,limits,penalties,require_interior):
    original = json.loads((source/entry['file']).read_text())
    if not original.get('closed_loop') or not original.get('input_source_phase_s'):
        raise ValueError('a retimed closed-loop source is required')
    record = json.loads((Path(original['source_experiment'])/'experiment.json').read_text())
    channel = entry['channel']
    hold = current_hold(channel)
    manifest = json.loads((hold/'manifest.json').read_text())
    if manifest['channel']!=channel or manifest.get('final_enabled_feedback')!=[True]*7:
        raise ValueError('an owned enabled HOLD is required')
    anchor = np.asarray(manifest['final_hold_joints_rad'])
    model = configured_model(record['device_manifest'][channel])
    if original.get('certified_adjacent_clearance') and not model.certify_adjacent_clearance():
        raise ValueError('adjacent collision pair certification failed')
    settings = dict(original['closed_loop'],posture_origin_rad=anchor.tolist())
    hands = np.asarray([pose for _,pose in settings['samples']])
    basis = np.asarray(settings['basis'])
    translation = np.asarray(settings['translation_basis'])
    start = model.pose(anchor)
    reference = [fixed_target(hands[0],hand,start,basis,1.,settings['rotation'],translation) for hand in hands]
    base,failure = simulate(model,anchor,settings,hands,limits)
    baseline = path_metrics(model,anchor,base,reference,limits,failure)
    metrics = dict(channel=channel,source_clip_id=original['source_clip_id'],
                   source_hold=str(hold),baseline=baseline,candidates=[])
    if not baseline['complete'] or len(base)<7:
        return metrics,[]
    choices = []
    for boundary in ('held','interior'):
        for penalty in penalties:
            q = smooth_joint_positions(base,penalty,hold_boundary=boundary=='held')
            measures = path_metrics(model,anchor,q,reference,limits,None)
            score = candidate_score(baseline,measures,require_interior)
            metrics['candidates'].append(dict(penalty=penalty,boundary=boundary,score=score,**measures))
            if score is not None:
                choices.append((score,penalty,boundary,q))
    if not choices:
        return metrics,[]
    _,penalty,boundary,q = min(choices,key=lambda candidate:candidate[0])
    metrics['selected_penalty'] = penalty
    metrics['selected_boundary'] = boundary
    plan = dict(original,recorded_input=settings,start_q_rad=anchor.tolist())
    del plan['closed_loop'],plan['bounded_planner']
    contestants = [dict(plan,candidate='fixed-baseline',q_rad=base.tolist()),
                   dict(plan,candidate=f'third-difference-{boundary}-{penalty:g}',q_rad=q.tolist())]
    return metrics,contestants


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('source',type=Path,help='a retimed research batch with original Quest poses')
    parser.add_argument('--penalty',type=float,nargs='+',default=(.5,2.,8.,32.,128.,512.))
    parser.add_argument('--score-full-window-only',action='store_true',
                        help='reproduce the original comparison without the interior jerk condition')
    parser.add_argument('--output',type=Path,required=True)
    args = parser.parse_args()
    if not all(math.isfinite(p) and p>0 for p in args.penalty):
        parser.error('third-difference penalties must be positive and finite')
    batch,digest = load_batch(args.source)
    if len({entry['channel'] for entry in batch['plans']})!=len(batch['plans']):
        parser.error('provide one original source plan per arm')
    limits = Limits(**batch['limits'])
    report = dict(batch_sha256=digest,require_interior=not args.score_full_window_only,
                  method=('Keep the 50 Hz clock, Quest samples, starting and ending joint '
                                              'positions. Penalize third differences within the path, optionally '
                                              'including adjacent stationary periods at the endpoints. '
                                              'Use seven-point third-order Savitzky–Golay at 50 Hz for jerk. '
                                              'Retain the original Quest motion for tracking error.'),arms=[])
    trials = []
    for entry in batch['plans']:
        metrics,contestants = comparison(args.source,entry,limits,args.penalty,not args.score_full_window_only)
        report['arms'].append(metrics)
        trials.extend(contestants)
    args.output.mkdir(parents=True,exist_ok=False)
    document(args.output/'comparison.json',report)
    if trials:
        save_batch(args.output/'paired',trials,batch['limits'],'alternate-per-arm',source_batch_sha256=digest)


if __name__=='__main__':
    main()
