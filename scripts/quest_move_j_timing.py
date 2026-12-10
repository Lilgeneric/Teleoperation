#!/usr/bin/env python3
"""Inspect real MOVE_J timing and exercise the first-frame cutoff on virtual CAN."""

import argparse
from collections import Counter
import json
from pathlib import Path
from unittest.mock import patch

from quest_timing_report import percentiles, read_rows


def submission_stages(path):
    pending, submissions = [], []
    for event in read_rows(path):
        if event['event'] == 'sent_frame' and event['operation'] == 'target':
            pending.append(event)
        if event['event'] != 'arm_command':
            continue
        end = event['sent_ns']
        start = end - round(event['can_submit_s'] * 1e9)
        # A previous partial or faulted scope must not contribute to this call.
        frames = [f for f in pending if start <= f['host_monotonic_ns'] <= end]
        pending.clear()
        previous = submissions[-1] if submissions else None
        anchor = event['anchor_sequence']
        gap = (end - previous['end_ns']) / 1e6 if previous and anchor == previous['anchor'] else None
        data = dict(sequence=event['quest_sequence'], anchor=anchor, start_ns=start, end_ns=end,
                    submit_ms=(end - start) / 1e6, same_anchor_gap_ms=gap,
                    frames=[dict(id=f['id'], audit_ms=(f['host_monotonic_ns'] - start) / 1e6,
                                 send_start_ms=(f['send_start_ns'] - start) / 1e6 if 'send_start_ns' in f else None,
                                 send_return_ms=(f['send_return_ns'] - start) / 1e6 if 'send_return_ns' in f else None)
                            for f in frames])
        if frames:
            data['first_frame_audit_ms'] = data['frames'][0]['audit_ms']
        submissions.append(data)
    return submissions


def breakdown(session):
    arms = {channel: submission_stages(session / channel / 'events.jsonl') for channel in ('can1', 'can0')}
    long = {channel: [row for row in rows if (row['same_anchor_gap_ms'] or 0) > 40]
            for channel, rows in arms.items()}
    return dict(source=str(session.resolve()),
                method=('Associate target-frame audits with the recorded MOVE_J scope start and return. '
                        'Without send_start_ns, the first audit measures the combined scope setup, SDK work, '
                        'kernel send, scheduling and log-lock wait up to the first audit stamp.'),
                channels={channel: dict(submissions=len(rows), frame_counts=Counter(len(r['frames']) for r in rows),
                                        submit_ms=percentiles(r['submit_ms'] for r in rows),
                                        first_frame_audit_ms=percentiles(r['first_frame_audit_ms'] for r in rows
                                                                         if 'first_frame_audit_ms' in r),
                                        largest_submissions=sorted(rows, key=lambda r: r['submit_ms'], reverse=True)[:12])
                          for channel, rows in arms.items()},
                overlapping_long_submissions=[dict(can1=a,can0=b) for a in long['can1'] for b in long['can0']
                                              if max(a['start_ns'],b['start_ns']) < min(a['end_ns'],b['end_ns'])])


def replay(experiment):
    import numpy as np
    from pyAgxArm import AgxArmFactory, ArmModel, NeroFW, create_agx_arm_config
    from nero_safe_teleop import CommandGuard, CONTROL_PERIOD_S, TargetStartExpired, submit_move_j

    burst_ids = [0x155, 0x156, 0x157, 0x170]
    deadline_offset = round(2 * CONTROL_PERIOD_S * 1e9)
    arm = AgxArmFactory.create_arm(create_agx_arm_config(robot=ArmModel.NERO,firmeware_version=NeroFW.V121,
                                                        interface='virtual',channel='quest_deadline_replay'))
    arm.connect(start_read_thread=False)
    arm.set_auto_set_motion_mode_enabled(False)
    items = json.loads((experiment / 'results.json').read_text())
    results = []
    now = 0
    in_send_stall = 0
    frames = []

    def sender(frame, **_):
        nonlocal now
        if not frames:
            now += in_send_stall
        frames.append((frame.arbitration_id, bytes(frame.data).hex()))

    try:
        guard = CommandGuard(sender, lambda *_args, **_kwargs: None)
        arm.get_context().get_comm().send = guard
        with patch('nero_safe_teleop.time.monotonic_ns', side_effect=lambda: now):
            for item in (x for x in items if x['candidate'] == 'current'):
                rows = [r for r in read_rows(experiment / item['log']) if r['proposal']]
                middle = len(rows) // 2
                counts = Counter()
                for index, row in enumerate(rows):
                    q = np.asarray(row['q'])
                    tick = row['t_ns']
                    deadline = tick + deadline_offset
                    payloads = {}
                    situations = ('clean', 'pre_send_64ms', 'in_send_82ms') if index == middle else ('clean',)
                    for situation in situations:
                        for name, cutoff in (('original', None), ('cutoff', deadline)):
                            frames.clear()
                            now = tick + 3_000_000 + (64_000_000 if situation == 'pre_send_64ms' else 0)
                            in_send_stall = 82_000_000 if situation == 'in_send_82ms' else 0
                            try:
                                completed = submit_move_j(arm,guard,q,cutoff)
                            except TargetStartExpired:
                                if frames or situation != 'pre_send_64ms' or name != 'cutoff':
                                    raise ValueError('unexpected first-frame expiry')
                                counts[f'{situation}_{name}_cancelled'] += 1
                                continue
                            if [aid for aid,_ in frames] != burst_ids:
                                raise ValueError('expected complete MOVE_J frame sequence')
                            if situation == 'pre_send_64ms' and name == 'cutoff':
                                raise ValueError('late first frame reached virtual sender')
                            payloads.setdefault(situation, list(frames))
                            if payloads[situation] != frames:
                                raise ValueError('cutoff changed the encoded payload of an accepted burst')
                            counts[f'{situation}_{name}_accepted'] += 1
                            counts[f'{situation}_{name}_accepted_after_cutoff'] += int(completed > deadline)
                results.append(dict(clip_id=item['clip_id'], source_log=item['log'], proposals=len(rows), counts=counts))
    finally:
        arm.disconnect()
    return dict(source=str(experiment.resolve()), results=results, physical_can=False,
                method=('Real pyAgxArm encoding, virtual interface, and an intercepted sender. Preserve 50 Hz '
                        'tick timestamps and saved targets. Insert one 64 ms pre-sender delay and one 82 ms '
                        'delay inside the first sender call per clip. This injects timing independently of '
                        'actual host or CAN behavior and does not simulate physical tracking or HOLD recovery.'))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('mode', choices=('breakdown', 'replay'))
    parser.add_argument('source', type=Path)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    result = (breakdown if args.mode == 'breakdown' else replay)(args.source)
    args.output.parent.mkdir(parents=True, exist_ok=True)
    with args.output.open('x') as stream:
        json.dump(result,stream,indent=2,allow_nan=False)
        stream.write('\n')
    print(args.output.resolve())


if __name__ == '__main__':
    main()
