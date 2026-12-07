"""Replay recorded Quest clutch segments through the live planner, without opening CAN or ADB."""
import argparse
import json
from pathlib import Path
import sys
import time

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT/'scripts'))
from nero_safe_teleop import ClutchReference, CONTROL_PERIOD_S, DeviceEnvelope, GripFilter, Model


def percentiles(samples):
    return {key: round(float(np.percentile(samples, pct)), 3)
            for key, pct in [('median', 50), ('p95', 95), ('max', 100)]}


def replay(folder, smoothing=True):
    config = json.loads((folder/'manifest.json').read_text())
    model = Model()
    limits = config['device_limits']['joints']
    model.lower = np.maximum(model.lower, [j['min_angle_limit'] for j in limits])
    model.upper = np.minimum(model.upper, [j['max_angle_limit'] for j in limits])
    model.joint_speed = np.array([j['max_joint_spd'] for j in limits])
    if smoothing:model.joint_acc = np.array([j['max_joint_acc'] for j in limits])
    model.linear_speed = config['device_limits']['flange']['end_max_linear_vel']
    basis = np.array(config['base_from_head'] if 'base_from_head' in config else config['base_from_quest'])
    position_map = np.array(config.get('translation_from_head',config.get('translation_from_quest',basis)))
    old_ms, new_ms, old_mm, new_mm, recoveries = [], [], [], [], []
    anchor = None
    input_timeout=config.get('control_settings',{}).get('input_timeout_ms',300.)/1000
    planner = None
    stationary = projected = skipped = 0
    acceleration,filter_distance, filter_angle = [],[],[]
    prev_sample = prev_sent = previous_velocity = previous_dt = None
    for line in (folder/'events.jsonl').open():
        row = json.loads(line)
        if row['event']=='axes_ready':
            basis = np.array(row['base_from_head'] if 'base_from_head' in row else row['base_from_quest'])
            position_map = np.array(row.get('translation_from_head',row.get('translation_from_quest',basis)))
        if row['event'] == 'arm_command':
            sent = row
            continue
        if row['event'] != 'target':
            continue
        if sent['quest_sequence'] != row['quest_sequence']:
            raise ValueError('unmatched recorded command')
        hand = np.array(row.get('control_hand',row['quest']))
        sample_stamp=sent.get('quest_sample_s',row.get('quest_sample_s'))
        if sample_stamp is None:
            sample_stamp=sent.get('quest_received_ns',sent['sent_ns'])*1e-9
        fresh_anchor = (row['anchor_sequence'] != anchor or prev_sample is None or
                        not 0 <= sample_stamp-prev_sample <= input_timeout)
        if fresh_anchor:
            q = np.array(row['q_observed'])
            if planner is None:
                origin=config.get('initial_joints_rad',q)
                window=config.get('control_settings',{}).get('posture_window_deg',0)
                planner=DeviceEnvelope(model,origin,posture_window_deg=window)
            planner.last=planner.hold_at(q)
            planner.velocity=np.zeros(7)
            ref = ClutchReference(hand, model.pose(q), basis, config['rotation'], position_map)
            grip=GripFilter(model.pin,hand,sample_stamp,input_timeout)
            previous_velocity=None
            anchor = row['anchor_sequence']
        used=grip.sample(hand,sample_stamp) if smoothing else hand
        filter_distance.append(1000*np.linalg.norm(used[:3,3]-hand[:3,3]))
        filter_angle.append(np.degrees(np.linalg.norm(model.pin.log3(used[:3,:3].T@hand[:3,:3]))))
        current_old = np.array(row['tcp'])[:3,3]
        previous_new = model.pose(planner.last)
        # A new press starts at the measured real arm. Within each segment,
        # ideal feedback echoes our last command, not the old controller's path.
        observed = planner.last.copy()
        duplicate = not fresh_anchor and sent['quest_sequence'] == previous_sequence
        if duplicate:
            command,reason = observed,None
            skipped += 1
        else:
            start = time.perf_counter()
            _, target = ref.targets(used)
            command, reason = planner.plan(target, observed, sent['loop_dt_s'])
            new_ms.append((time.perf_counter()-start)*1000)
        pose = model.pose(command)
        if not duplicate:ref.commit(used,target,pose,bool(reason))
        if reason:
            projected += 1
        if np.any(np.abs(command-observed) > model.joint_speed*CONTROL_PERIOD_S+1e-10):
            raise AssertionError('waypoint exceeds device speed per tick')
        if not fresh_anchor:
            dt=(sent['sent_ns']-prev_sent)*1e-9
            velocity=(command-observed)/dt
            if previous_velocity is not None and 0<dt<.04 and 0<previous_dt<.04:
                acceleration.append(np.max(np.abs(velocity-previous_velocity))*2/(dt+previous_dt))
            previous_velocity,previous_dt=velocity,dt
            old_step = np.linalg.norm(current_old-previous_old)*1000
            new_step = np.linalg.norm(pose.translation-previous_new.translation)*1000
            old_mm.append(old_step)
            new_mm.append(new_step)
            if new_step > model.linear_speed*CONTROL_PERIOD_S*1000+1e-6:
                raise AssertionError('waypoint exceeds TCP speed per tick')
            if previous_block and not sent.get('blocked'):
                recoveries.append(dict(sequence=sent['quest_sequence'],
                                       old_mm=round(old_step,3),new_mm=round(new_step,3)))
            if reason and new_step < .001:
                stationary += 1
        previous_block = bool(sent.get('blocked'))
        previous_old = current_old
        previous_sequence = sent['quest_sequence']
        prev_sample,prev_sent=sample_stamp,sent['sent_ns']
        old_ms.append(sent['planning_s']*1000)
    return dict(source=str(folder), samples=len(old_ms), new_plans=len(new_ms), old_planning_ms=percentiles(old_ms),
                new_planning_ms=percentiles(new_ms), old_tcp_step_mm=percentiles(old_mm),
                new_tcp_step_mm=percentiles(new_mm), old_block_recoveries=recoveries,
                projected=projected, projected_stationary=stationary, repeated_input_sequences=skipped,
                smoothing=smoothing,joint_acc_rad_s2=percentiles(acceleration) if acceleration else None,
                tcp_path_mm=round(float(np.sum(new_mm)),2),filter_displacement_mm=percentiles(filter_distance),
                filter_rotation_deg=percentiles(filter_angle))


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('folders', nargs='+', type=Path)
    parser.add_argument('--output', type=Path)
    parser.add_argument('--compare-smoothing',action='store_true')
    args = parser.parse_args()
    result = dict(method='offline recorded hand poses, ideal one-step encoder echo within each clutch; planning time excludes CAN and servo',
                  channels=[replay(path.resolve(),smoothing) for path in args.folders
                            for smoothing in ((False,True) if args.compare_smoothing else (True,))])
    document = json.dumps(result, indent=2, allow_nan=False)
    if args.output:
        args.output.write_text(document+'\n')
    print(document)
