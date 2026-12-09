#!/usr/bin/env python3
"""Find larger unscaled Quest subsegments and check a denser, faster replay."""

import argparse
from dataclasses import asdict
import json
import math
from pathlib import Path

import numpy as np

from auto_research_teleop import ARMS, clutch_segments, configured_model, load_arm, replay
from nero_research_round import Corridor, Limits, ResearchRejected, decode_plan
from nero_safe_teleop import CONTROL_PERIOD_S, MotionRejected, ROOT
from quest_episode import document
from quest_research_batch import dense_waypoints, save_batch


def screen_clip(clip, samples, release, events, manifest, model, origin, limits, max_scale):
    corridor = Corridor(model, origin, limits)
    start_pose = corridor.check(origin)
    ranked = []
    for index in range(clip['replay_from']-samples[0]['sequence'],clip['replay_until']-samples[0]['sequence']-35,10):
        end = clip['replay_until']-samples[0]['sequence']
        ending = samples[end] if end<len(samples) else release
        rows,_ = replay(samples[index:end],ending,events,manifest,clip['arm'],'current',model=model,start_pose=origin)
        if not rows or not np.array_equal(rows[0]['q'],origin):
            continue
        previous,old_pose = origin,start_pose
        speeds, joint_speeds, distances, errors, rotations = [], [], [], [], []
        maximum_time = 0.
        for offset,row in enumerate(rows):
            q = np.asarray(row['q'])
            try:
                pose = corridor.check(q)
                corridor.path(previous,q)
            except (ResearchRejected,MotionRejected):
                break
            dt = CONTROL_PERIOD_S
            maximum_time = max(maximum_time,corridor.minimum_step_time(previous,q,old_pose,pose))
            # Reserve a small interval margin for the observed encoder and paced return.
            scale = max(1,math.ceil(1.08*maximum_time/dt))
            if scale>max_scale:
                break
            speeds.append(float(np.linalg.norm(pose.translation-old_pose.translation)*1000/dt))
            joint_speeds.append(float(np.rad2deg(np.max(np.abs(q-previous)))/dt))
            distances.append(float(np.linalg.norm(pose.translation-start_pose.translation)*1000))
            errors.append(row['pos_error_mm'])
            rotations.append(row['rot_error_deg'])
            previous,old_pose = q,pose
            if offset<21 or max(distances)<22.:
                continue
            source_s = (row['t_ns']-rows[0]['t_ns'])/1e9
            rmse = float(np.sqrt(np.mean(np.square(errors))))
            rotation_rmse = float(np.sqrt(np.mean(np.square(rotations))))
            peak_speed = max(speeds)/scale
            result = dict(clip=clip['clip_id'],arm=clip['arm'],press=clip['press'],source_from=rows[0]['sequence'],
                          source_until=row['sequence'],source_s=source_s,replay_s=source_s*scale,
                          time_scale=scale,planned_radius_mm=max(distances),planned_peak_tcp_mm_s=peak_speed,
                          planned_peak_joint_deg_s=max(joint_speeds)/scale,
                          raw_target_rmse_mm=rmse,raw_target_rotation_rmse_deg=rotation_rmse)
            # Reward larger actual motion, a useful peak speed and retained time.
            # The original mapped target remains available as the error reference.
            score = (source_s**.7 * max(distances) * max(peak_speed,1.)**.35 /
                     (1.+rmse/13.+rotation_rmse/12.) / scale**.25)
            ranked.append((score,result,rows[:offset+1]))
    return max(ranked,key=lambda result:result[0],default=None)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('session',type=Path)
    parser.add_argument('labels',type=Path)
    parser.add_argument('--output',type=Path,required=True)
    parser.add_argument('--tcp-mm',type=float,required=True)
    parser.add_argument('--rotation-deg',type=float,required=True)
    parser.add_argument('--joint-deg',type=float,required=True)
    parser.add_argument('--tcp-speed-mm-s',type=float,required=True)
    parser.add_argument('--joint-speed-deg-s',type=float,required=True)
    parser.add_argument('--maximum-retime',type=int,default=5,choices=range(1,21))
    parser.add_argument('--certified-adjacent-clearance',action='store_true',
                        help='reuse only collision pairs with a verified full-range separation bound')
    args = parser.parse_args()
    limits=Limits(args.tcp_mm,args.rotation_deg,args.joint_deg,args.tcp_speed_mm_s,args.joint_speed_deg_s,10)
    labels=json.loads(args.labels.read_text())
    winners={}
    scans=[]
    holds={}
    models={}
    origins={}
    configs={}
    for arm in ARMS:
        held=Path((ROOT/'.state'/f'{arm}.hold').read_text().strip())
        hold=json.loads((held/'manifest.json').read_text())
        if hold['channel']!=arm or not all(hold['final_enabled_feedback']):
            raise ValueError('expanded offline screen requires an owned enabled HOLD reference')
        holds[arm]=str(held)
        origins[arm]=np.asarray(hold['final_hold_joints_rad'])
        manifest=json.loads((args.session/arm/'manifest.json').read_text())
        configs[arm]=manifest
        models[arm]=configured_model(manifest)
        if args.certified_adjacent_clearance:
            models[arm].certify_adjacent_clearance()
        events=load_arm(args.session,arm)
        segments={s[0]['sequence']:(s,r) for s,r in clutch_segments(events['quest_input'],arm)}
        for clip in (row for row in labels if row['arm']==arm):
            samples,release=segments[clip['press']]
            chosen=screen_clip(clip,samples,release,events,manifest,models[arm],origins[arm],limits,args.maximum_retime)
            if chosen is not None:
                scans.append(chosen[1])
                if arm not in winners or chosen[0]>winners[arm][0]:
                    winners[arm]=chosen
                print(clip['clip_id'],chosen[1],flush=True)
            else:
                scans.append(dict(clip=clip['clip_id'],arm=arm,admissible=False))
                print(clip['clip_id'],'no expanded window under selected limits',flush=True)
    if not winners:
        raise ValueError('no expanded paths under selected limits')
    trials=[]
    selected_labels=[]
    for arm,(_,metadata,rows) in winners.items():
        model,anchor=models[arm],origins[arm]
        label=next(c for c in labels if c['arm']==arm and c['clip_id']==metadata['clip'])
        selected_labels.append(dict(label,replay_from=metadata['source_from'],replay_until=metadata['source_until']+1))
        plan=dict(schema=1,channel=arm,candidate='expanded-current',press=metadata['press'],source_clip_id=metadata['clip'],
                  source_clip_label=label['label'],
                  limits=asdict(limits),start_q_rad=anchor.tolist(),q_rad=[r['q'] for r in rows],
                  quest_sequences=[r['sequence'] for r in rows],source_experiment=str(args.output.resolve()),
                  retained_ticks=len(rows),source_ticks=len(rows),trim_reason=None,enforce_submit_speed=True)
        dense_waypoints(plan,model,Corridor(model,anchor,limits),metadata['time_scale'])
        decode_plan(plan,arm)
        trials.append(plan)
    save_batch(args.output,trials,asdict(limits),'listed',source_holds=holds,selection='expanded unscaled recorded subsegments')
    document(args.output/'experiment.json',dict(session=str(args.session.resolve()),device_manifest=configs,clips=selected_labels))
    source_results=[]
    for label in selected_labels:
        filename=f'{label["clip_id"]}_selected.jsonl'
        with (args.output/filename).open('x') as stream:
            for row in winners[label['arm']][2]:
                stream.write(json.dumps(row,allow_nan=False)+'\n')
        source_results.append(dict(label,candidate='current',log=filename))
    document(args.output/'results.json',source_results)
    document(args.output/'expanded_selection.json',dict(limits=asdict(limits),attempts=scans,
                                                        selected={arm:r[1] for arm,r in winners.items()},source_holds=holds))


if __name__=='__main__':
    main()
