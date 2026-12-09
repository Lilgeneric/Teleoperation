#!/usr/bin/env python3
"""Compare paired MOVE_J and encoder timing on the shared replay clock."""

import argparse
import json
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation, Slerp

from auto_research_teleop import configured_model, load_arm, sha256
from quest_bimanual_envelope import archived_route_folders
from quest_bimanual_preview import plan_inputs
from quest_episode import CHANNELS, document
from quest_input_retime import sample_path
from quest_research_metrics import (DT, MAX_GAP, align, encoder_trace_on_quest_phase, motion_lag, pose_tracking_errors,
                                    trace_dynamics, tracking_error_components, window_excursion)
from quest_stance import fixed_target
from quest_timing_report import intervals_ms, percentiles, read_rows


def paths(plan, models):
    references = {}
    first, last = (plan['source_frames'][i][0] for i in (0, -1))
    for arm, model in models.items():
        events = load_arm(Path(plan['source']), arm)
        source = [r for r in events['quest_input'] if first <= r['sequence'] <= last]
        hand, phase, sequences = sample_path(source, arm, plan['nominal_time_scale'])
        if not np.array_equal(phase, plan['source_phase_s']) or list(sequences) != plan['source_sequences']:
            raise ValueError(f'{arm} replay phase differs from the archived plan')
        hand = np.concatenate((hand, np.repeat(hand[-1:], plan['dwell_ticks'], axis=0)))
        origin = model.pose(plan['holds'][arm]['q_rad'])
        cfg = plan['source_arms'][arm]['clutch_config']
        references[arm] = [fixed_target(hand[0], h, origin, np.asarray(cfg['basis']), 1., True,
                                       np.asarray(cfg['translation_basis'])).homogeneous for h in hand]
    return references


def full_route_phases(plan):
    """Return each arm's active route offset, local phase and original pose samples."""
    folders = archived_route_folders(plan)
    frames = {arm:np.asarray(plan['source_arms'][arm]['source_frames'])[:,1] for arm in CHANNELS}
    origin = min(clock[0] for clock in frames.values())
    phase = np.asarray(plan['source_phase_s'])
    references = {}
    for arm,folder in folders.items():
        timeline = json.loads((folder/'test_timeline.json').read_text())
        raw_phase = np.asarray(timeline['raw_phase_s'])
        if not np.array_equal(raw_phase,frames[arm]-frames[arm][0]):
            raise ValueError(f'{arm} full-route reference clock differs from the original marked samples')
        poses = np.asarray(timeline['raw_target_tcp'])
        local = phase-(frames[arm][0]-origin)
        first = int(np.searchsorted(local,raw_phase[0],side='left'))
        end = int(np.searchsorted(local,raw_phase[-1],side='right'))
        references[arm] = plan['entry_ticks']+first,local[first:end],raw_phase,poses
    return references


def full_route_paths(phases):
    """Recover each arm's original 1:1 reference on its part of the shared clock."""
    references = {}
    for arm,(first,phase,raw_phase,poses) in phases.items():
        query = np.clip(phase,raw_phase[0],raw_phase[-1])
        sampled = np.tile(np.eye(4),(len(query),1,1))
        sampled[:,:3,:3] = Slerp(raw_phase,Rotation.from_matrix(poses[:,:3,:3]))(query).as_matrix()
        sampled[:,:3,3] = np.column_stack([np.interp(query,raw_phase,poses[:,axis,3]) for axis in range(3)])
        references[arm] = first,sampled
    return references


def audit_rounds(files):
    for file in files:
        entries = None
        for row in read_rows(file):
            event = row['event']
            if event == 'paired_start_verified':
                if entries is not None:
                    raise ValueError('new paired start before the preceding round ended')
                entries = (row, [])
            if event == 'paired_sdk_waypoint':
                if entries is None or row['tick'] != len(entries[1]):
                    raise ValueError('paired waypoint sequence is incomplete')
                entries[1].append(row)
            if event in ('paired_return_verified', 'paired_sdk_stop'):
                if entries is None:
                    if event == 'paired_return_verified':
                        raise ValueError('paired return has no paired start')
                    yield None, [], None
                else:
                    yield *entries, row if event == 'paired_return_verified' else None
                entries = None
        if entries is not None:
            yield *entries, None


def summary(rows):
    receipts = np.array([[r['receipts_ns'][c] for c in CHANNELS] for r in rows], dtype=np.int64)
    completion = receipts.max(axis=1)
    due = np.array([r['due_ns'] for r in rows], dtype=np.int64)
    deadlines = np.array([r['deadline_ns'] for r in rows], dtype=np.int64)
    gaps = intervals_ms(completion)
    return dict(samples=len(rows), deadline_misses=int(np.count_nonzero(completion >= deadlines)),
                first_to_last_pair_completed_s=float((completion[-1]-completion[0])/1e9),
                pauses_over_40_ms=int(np.count_nonzero(gaps > 40.)),
                min_pair_deadline_margin_ms=float(np.min(deadlines-completion)/1e6),
                pair_completion_interval_ms=percentiles(gaps),
                scheduled_to_pair_complete_ms=percentiles((completion-due)/1e6),
                can1_to_can0_sdk_return_ms=percentiles((receipts[:, 1]-receipts[:, 0])/1e6))


def arm_metrics(rows, start, end, arm, model, route, ideal, forward, dwell, *, reference_start=0, source_phase=None):
    if any(not np.array_equal(r['target_q_rad'][arm], route[r['tick']]) for r in rows):
        raise ValueError(f'{arm} submitted targets differ from the archived route')
    samples = (t['feedback'][arm] for r in rows for t in r['transfers'].values())
    encoders = {s['measured_ns']: np.asarray(s['q_rad']) for s in samples}
    measured = {t: (q, model.pose(q).homogeneous) for t, q in encoders.items()}
    targets = [(q, model.pose(q).homogeneous) for q in route[:len(rows)]]
    receipts = [r['receipts_ns'][arm] for r in rows]
    commands = dict(zip(receipts, targets, strict=True))
    lookup = {r['due_ns']: target for r, target in zip(rows, targets)}
    reference = {r['due_ns']: (target[0], pose)
                 for r,target,pose in zip(rows[reference_start:],targets[reference_start:],ideal)}
    clock = np.array(sorted(measured), dtype=np.int64)
    result = dict(unique_encoder_samples=len(clock), encoder_interval_ms=percentiles(intervals_ms(clock)))
    transfers = [r['transfers'][arm] for r in rows]
    result['min_submission_gate_margin_ms'] = min(t['first_frame_cutoff_ns']-t['gate_ns']
                                                  for t in transfers)/1e6
    target_xyz = np.asarray([p[:3, 3] for _, p in targets])
    if len(receipts) >= 2:
        steps_s = intervals_ms(receipts)/1000
        if np.any(steps_s <= 0):
            raise ValueError(f'{arm} SDK return timestamps must increase')
        result['submitted_step_speed'] = dict(
            tcp_max_mm_s=float(np.max(1000*np.linalg.norm(np.diff(target_xyz, axis=0), axis=1)/steps_s)),
            joint_max_deg_s=float(np.max(np.rad2deg(np.abs(np.diff(route[:len(rows)], axis=0)))/steps_s[:, None])))
    if len(clock) >= 2 and len(rows) >= 2:
        result.update(encoder_to_submitted=pose_tracking_errors(commands, measured),
                      encoder_to_scheduled_1to1=pose_tracking_errors(reference, measured) if len(reference)>=2 else {},
                      submitted_to_encoder_lag=motion_lag(commands, measured),
                      scheduled_to_encoder_lag=motion_lag(lookup, measured))
        if source_phase is not None and len(reference)>=2:
            phase,raw_phase = source_phase
            phase = phase[:len(reference)]
            planned = {stamp:lookup[stamp] for stamp in reference}
            result.update(raw_quest_phase_s=raw_phase.tolist(),
                          encoder_on_quest_phase=encoder_trace_on_quest_phase(reference,measured,phase),
                          action_error_components=tracking_error_components(reference,planned,commands,measured,phase,DT))
        dynamics = {}
        for _, _, (xyz, joints, rot) in align(commands, measured):
            angular = (rot[1:]*rot[:-1].inv()).as_rotvec()/DT
            for key, values in trace_dynamics(xyz, joints, angular).items():
                dynamics.setdefault(key, []).extend(values)
        result['encoder_dynamics'] = {key: percentiles(values) for key, values in dynamics.items()}
    if len(rows) >= forward:
        # The route scheduler independently verifies the bilateral dwell before reversing.
        a, b = rows[forward-dwell]['due_ns'], rows[forward-1]['due_ns']
        poses = [measured[t][1] for t in clock if a <= t <= b]
        result['turn_dwell'] = dict(samples=len(poses), excursion=window_excursion(poses) if poses else None)
    if len(rows) > forward:
        join = rows[forward-1]['due_ns']
        anchor_index = int(np.searchsorted(clock, join, side='right')-1)
        if anchor_index >= 0 and join-clock[anchor_index] <= MAX_GAP*1e9:
            previous = clock[anchor_index]
            anchor = measured[previous][1][:3, 3]
            for stamp in clock[anchor_index+1:]:
                if stamp-previous > MAX_GAP*1e9:
                    break
                if np.linalg.norm(measured[stamp][1][:3, 3]-anchor) >= .001:
                    result['return_feedback_displacement'] = dict(threshold_mm=1., time_from_join_ms=(stamp-join)/1e6)
                    break
                previous = stamp
    if end is not None:
        q = np.asarray(end['q_rad'][arm])
        baseline = np.asarray(start['q_rad'][arm])
        origin = route[0]
        result['return'] = dict(max_joint_error_deg=float(np.rad2deg(np.max(np.abs(q-origin)))),
                                tcp_error_mm=float(1000*np.linalg.norm(model.pose(q).translation -
                                                                     model.pose(origin).translation)),
                                max_joint_drift_from_run_start_deg=float(np.rad2deg(np.max(np.abs(q-baseline)))))
    measured_xyz = np.asarray([measured[t][1][:3, 3] for t in clock])
    origin_xyz = targets[0][1][:3, 3]
    traces = dict(target_xyz_mm=1000*(target_xyz-origin_xyz),
                  encoder_xyz_mm=1000*(measured_xyz-origin_xyz), encoder_ns=clock)
    return result, traces


def analyze(batch, output, virtual):
    report = json.loads((batch/'result.json').read_text())
    if virtual:
        if report.get('virtual_can') is not True or report['physical_can_frames'] != 0:
            raise ValueError('virtual CAN result required')
        window = report['windows'][0]
        preview = Path(window['preview'])/'result.json'
        if sha256(preview) != window['preview_sha256']:
            raise ValueError('virtual preview digest changed')
        scope = json.loads(preview.read_text())
        path = Path(scope['plan'])
        expected = scope['plan_sha256']
        rounds = window['rounds']
        files = [Path(r['folder'])/'events.jsonl' for r in rounds]
        phases = [r['pace_ms'] for r in rounds]
    else:
        if report.get('execute') is not True:
            raise ValueError('real paired execution result required')
        approved = report['qualification']
        if sha256(Path(approved['path'])) != approved['sha256']:
            raise ValueError('executed qualification digest changed')
        scope = json.loads(Path(approved['path']).read_text())['scope']
        path, expected = Path(scope['plan']['path']), scope['plan']['sha256']
        rounds = report['rounds']
        files = [batch/'events.jsonl'] if (batch/'events.jsonl').is_file() else []
        phases = [r['phase_ms'] for r in rounds]
    if sha256(path) != expected:
        raise ValueError('archived paired route digest changed')
    plan = json.loads(path.read_text())
    full_route = plan.get('analysis_only') is True
    _, _, manifests, _, _, forward, routes = plan_inputs(plan, require_current_hold=False,
                                                        allow_analysis_only=full_route)
    models = {arm: configured_model(source) for arm, source in manifests.items()}
    ideal,source_phase = {},{}
    if any(r['completed_pairs'] for r in rounds):
        if full_route:
            active_phases = full_route_phases(plan)
            ideal = full_route_paths(active_phases)
            source_phase = {arm:values[1:3] for arm,values in active_phases.items()}
        else:
            ideal = {arm:(0,poses) for arm,poses in paths(plan,models).items()}
    compared, series = [], []
    for phase, trial, (start, rows, end) in zip(phases, rounds, audit_rounds(files), strict=True):
        if trial['completed_pairs'] != len(rows) or trial['return_verified'] != (end is not None):
            raise ValueError('paired audit and round result disagree')
        result = dict(phase_ms=phase, return_verified=end is not None, samples=len(rows))
        if rows:
            result.update(summary(rows))
            results = {c:arm_metrics(rows,start,end,c,models[c],routes[c],ideal[c][1],forward,
                                    plan['dwell_ticks'],reference_start=ideal[c][0],source_phase=source_phase.get(c))
                       for c in CHANNELS}
            result['arms'] = {c: record for c, (record, _) in results.items()}
            zero = rows[0]['due_ns']
            scheduled = [(r['due_ns']-zero)/1e9 for r in rows]
            traces = {}
            for arm, (_, trace) in results.items():
                receipts = [r['receipts_ns'][arm] for r in rows]
                traces[arm] = dict(target_xyz_mm=trace['target_xyz_mm'].tolist(),
                                   encoder_xyz_mm=trace['encoder_xyz_mm'].tolist(),
                                   encoder_s=((trace['encoder_ns']-zero)/1e9).tolist(),
                                   sdk_return_s=[(stamp-zero)/1e9 for stamp in receipts],
                                   sdk_interval_ms=intervals_ms(receipts).tolist())
            series.append(dict(phase_ms=phase, scheduled_s=scheduled, arms=traces,
                               return_start_s=scheduled[forward] if len(rows)>forward else None))
        compared.append(result)
    output.mkdir(parents=True, exist_ok=False)
    kind = 'Virtual CAN / model feedback' if virtual else 'Physical CAN / encoder feedback'
    document(output/'plot_series.json', dict(kind=kind, max_interpolated_gap_s=MAX_GAP, rounds=series))
    document(output/'metrics.json', dict(kind=kind, completed=report['completed'], rounds=compared,
                                        batch=str(batch.resolve()), plan_sha256=expected,
                                        plan_frequency_hz=1/DT, analysis_frequency_hz=1/DT,
                                        max_interpolated_gap_ms=1000*MAX_GAP,
                                        reference_scope='Original active phase for each arm' if full_route else 'Forward and dwell',
                                        derivatives='Seven-point cubic Savitzky–Golay on 50 Hz contiguous spans',
                                        lag_reference='Replay clock or observed SDK return. The recorded input '
                                                      'is retimed. Live Quest transport is outside this measurement.'))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('batch', type=Path)
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--virtual', action='store_true', help='render the first approved virtual CAN window')
    args = parser.parse_args()
    analyze(args.batch, args.output, args.virtual)


if __name__ == '__main__':
    main()
