#!/usr/bin/env python3
"""Compare retiming Quest poses before planning and retiming joint output afterwards."""

import argparse
from dataclasses import asdict
import json
import math
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation, Slerp

from auto_research_teleop import ARMS, clutch_segments, configured_model, load_arm, replay_window
from nero_research_round import Corridor, Limits, ResearchRejected, decode_plan, planning_speed_limits
from nero_safe_teleop import CONTROL_PERIOD_S, MotionRejected, ResearchClutch, ROOT
from quest_episode import document
from quest_research_batch import save_batch
from quest_stance import fixed_target, head_relative_grip


def sample_path(rows, arm, scale):
    """Interpolate a recorded press in Quest time, keeping an original-frame index."""
    stamps = np.asarray([r['quest_sample_s'] for r in rows])
    if len(stamps)<2 or not np.all(np.diff(stamps)>0):
        raise ValueError('retiming requires at least two strictly ordered Quest poses')
    source = stamps - stamps[0]
    intervals = math.ceil(source[-1]/CONTROL_PERIOD_S)*scale
    phase = np.linspace(0.,source[-1],intervals+1)
    poses = np.asarray([head_relative_grip(row['transforms'],ARMS[arm][0]) for row in rows])
    interpolated = np.repeat(np.eye(4)[None],len(phase),axis=0)
    interpolated[:,:3,3] = np.column_stack([np.interp(phase,source,col) for col in poses[:,:3,3].T])
    interpolated[:,:3,:3] = Slerp(source,Rotation.from_matrix(poses[:,:3,:3]))(phase).as_matrix()
    earlier = np.searchsorted(source,phase,side='right')-1
    return interpolated,phase,[rows[i]['sequence'] for i in earlier]


def simulate(model, anchor, data, path, limits=None):
    inputs = [[i*CONTROL_PERIOD_S,pose.tolist()] for i,pose in enumerate(path)]
    motion = dict(data,samples=inputs)
    step_limits = planning_speed_limits({'bounded_planner':True},limits) if limits else None
    planner = ResearchClutch(model,anchor,motion,len(inputs),step_speed_limits=step_limits)
    output = [anchor]
    try:
        planner(0,anchor)
        for i in range(1,len(inputs)):
            output.append(planner(i,output[-1]))
    except MotionRejected as error:
        return np.asarray(output),str(error)
    return np.asarray(output),None


def evaluate(model, anchor, joints, mapped, plan_limits, planner_failure):
    corridor = Corridor(model,anchor,plan_limits)
    tcp = [model.pose(q) for q in joints]
    actual_xyz = np.asarray([p.translation for p in tcp])
    target_xyz = np.asarray([p.translation for p in mapped[:len(tcp)]])
    linear_error=np.linalg.norm(actual_xyz-target_xyz,axis=1)*1000
    angular_error=np.rad2deg([np.linalg.norm(model.pin.log3(p.rotation.T@r.rotation))
                             for p,r in zip(tcp,mapped)])
    failure=None
    for i,(prior,q) in enumerate(zip(joints,joints[1:]),1):
        try:
            corridor.step(prior,q,CONTROL_PERIOD_S)
        except (MotionRejected,ResearchRejected) as error:
            failure=dict(tick=i,reason=str(error))
            break
    if failure is None and planner_failure:
        failure=dict(tick=len(joints),reason=planner_failure)
    speed = np.linalg.norm(np.diff(actual_xyz,axis=0),axis=1)*1000/CONTROL_PERIOD_S
    distance=np.linalg.norm(actual_xyz-actual_xyz[0],axis=1)*1000
    return dict(covered_ticks=len(joints),reference_ticks=len(mapped),
                first_rejection=failure, complete=bool(failure is None and len(joints)==len(mapped) and len(joints)>1),
                unscaled_position_rmse_mm=float(np.sqrt(np.mean(linear_error**2))),
                unscaled_rotation_rmse_deg=float(np.sqrt(np.mean(angular_error**2))),
                unscaled_max_position_error_mm=float(linear_error.max()),
                tcp_radius_mm=float(distance.max()),
                peak_tcp_mm_s=float(max(speed,default=0.)),
                peak_joint_deg_s=float(np.rad2deg(np.max(np.abs(np.diff(joints,axis=0))))/CONTROL_PERIOD_S
                                      if len(joints)>1 else 0.),
                peak_rotation_deg=float(max(np.rad2deg(np.linalg.norm(model.pin.log3(tcp[0].rotation.T@p.rotation)))
                                            for p in tcp)))


def compare_path(rows, arm, model, anchor, data, limits, scales):
    native,_,_=sample_path(rows,arm,1)
    nominal,error=simulate(model,anchor,data,native)
    out=[]
    choice=[]
    for scale in scales:
        hand,phase,sequences=sample_path(rows,arm,scale)
        start=model.pose(anchor)
        basis=np.asarray(data['basis'])
        translation=np.asarray(data['translation_basis'])
        mapped=[fixed_target(hand[0],h,start,basis,1.,data['rotation'],translation) for h in hand]
        old_grid=np.arange(len(nominal))*scale
        new_grid=np.arange(old_grid[-1]+1)
        after=np.column_stack([np.interp(new_grid,old_grid,col) for col in nominal.T])
        prior=evaluate(model,anchor,after,mapped,limits,error)
        free,free_error=(nominal,error) if scale==1 else simulate(model,anchor,data,hand)
        bounded,bounded_error=simulate(model,anchor,data,hand,limits)
        slow=evaluate(model,anchor,free,mapped,limits,free_error)
        safe=evaluate(model,anchor,bounded,mapped,limits,bounded_error)
        out.append(dict(scale=scale,source_duration_s=float(phase[-1]),scheduled_duration_s=(len(hand)-1)*CONTROL_PERIOD_S,
                        after_planner=prior, before_planner=slow, before_bounded_planner=safe))
        if (safe['complete'] and safe['tcp_radius_mm']>=24. and safe['unscaled_position_rmse_mm']<=7.
                and safe['unscaled_rotation_rmse_deg']<=6.):
            choice.append((out[-1],bounded,hand,sequences,phase))
    return out,choice


def scan_expanded(label, rows, model, anchor, config, limits, scales):
    arm=label['arm']
    raw=np.asarray([head_relative_grip(row['transforms'],ARMS[arm][0]) for row in rows])
    positions=raw[:,:3,3]
    rotations=Rotation.from_matrix(raw[:,:3,:3])
    windows=[]
    for i in range(0,len(rows)-13,5):
        distances=np.linalg.norm(positions[i:]-positions[i],axis=1)*1000
        wrist=np.rad2deg((rotations[i].inv()*rotations[i:]).magnitude())
        outside=np.flatnonzero((distances>limits.tcp_mm-2.)|(wrist>limits.rotation_deg-1.))
        count=int(outside[0]) if outside.size else len(distances)
        if count<13 or max(distances[:count])<27.:
            continue
        duration=rows[i+count-1]['quest_sample_s']-rows[i]['quest_sample_s']
        windows.append((max(distances[:count])*duration**.35,i,count))
    attempts=[]
    options=[]
    basis=np.asarray(config['basis'])
    translation=np.asarray(config['translation_basis'])
    start=model.pose(anchor)
    for _,i,count in sorted(windows,reverse=True)[:7]:
        window=rows[i:i+count]
        local=dict(label,replay_from=window[0]['sequence'],replay_until=window[-1]['sequence']+1)
        for scale in scales:
            hand,phase,sequences=sample_path(window,arm,scale)
            mapped=[fixed_target(hand[0],h,start,basis,1.,config['rotation'],translation) for h in hand]
            joints,reason=simulate(model,anchor,config,hand,limits)
            result=evaluate(model,anchor,joints,mapped,limits,reason)
            quality=(result['complete'] and result['tcp_radius_mm']>=25. and
                     result['unscaled_position_rmse_mm']<=7. and result['unscaled_rotation_rmse_deg']<=6.)
            attempts.append(dict(first=local['replay_from'],last=local['replay_until']-1,scale=scale,qualified=quality,**result))
            if quality:
                # Prefer using verified travel and speed while keeping both
                # modalities close to the unit-gain Quest reference.
                rank=(result['tcp_radius_mm']*result['peak_tcp_mm_s']**.45 /
                      (1.+result['unscaled_position_rmse_mm']/7.+result['unscaled_rotation_rmse_deg']/6.))
                options.append((rank,local,window,scale,joints,hand,sequences,phase,result))
    best=max(options,key=lambda item:item[0],default=None)
    return attempts,best


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('session',type=Path)
    parser.add_argument('labels',type=Path)
    parser.add_argument('--expanded',type=Path,required=True,help='expanded selection report for a matched comparison')
    parser.add_argument('--output',type=Path,required=True)
    parser.add_argument('--scales',type=int,nargs='+',default=(1,2,3,4,5,6))
    parser.add_argument('--scan-expanded',action='store_true',help='check additional locally feasible 1:1 portions')
    args=parser.parse_args()
    if not all(1<=s<=20 for s in args.scales):
        parser.error('time scales must be 1..20')
    root=args.output.resolve()
    root.mkdir(parents=True,exist_ok=False)
    labels=json.loads(args.labels.read_text())
    expanded=json.loads(args.expanded.read_text())
    selected=expanded['selected']
    hardware_limits=Limits(**expanded['limits'])
    data=dict(method=('Use original head-relative Quest poses and 1:1 rigid mapping. Resample the source with '
                      'linear position interpolation and shortest-arc SLERP. Compare retiming native joint output '
                      'with planning at the slower pose speed, with and without the research planning bounds. '
                      'At each output tick use the same source phase for target error. The underlying order and poses '
                      'are unchanged. Encoders in this offline experiment follow the previous candidate target.'),
              source=str(args.session.resolve()),full=[],expanded_windows=[],local_search=[],source_holds={},mesh_certificates={})
    viable={}
    discovered={}
    configs={}
    for arm in ARMS:
        held=Path((ROOT/'.state'/f'{arm}.hold').read_text().strip())
        manifest=json.loads((held/'manifest.json').read_text())
        if manifest['channel']!=arm or not all(manifest['final_enabled_feedback']):
            raise ValueError('owned enabled HOLD required for retiming comparison')
        anchor=np.asarray(manifest['final_hold_joints_rad'])
        data['source_holds'][arm]=str(held)
        configs[arm]=json.loads((args.session/arm/'manifest.json').read_text())
        model=configured_model(configs[arm])
        data['mesh_certificates'][arm]=model.certify_adjacent_clearance()
        events=load_arm(args.session,arm)
        presses={(s[0]['sequence'],r['sequence']):(s,r) for s,r in clutch_segments(events['quest_input'],arm)}
        maximum_radius=100. if arm=='can0' else 300.
        # An enclosing sphere is an offline necessary condition only. Live
        # plans below use the expanded batch's narrower, verified limits.
        full_limits=Limits(maximum_radius,180.,30.,100.,30.,10)
        for label in (r for r in labels if r['arm']==arm):
            samples,release=presses[label['press'],label['release']]
            start_ns=samples[0]['received_ns']
            axes=max((r for r in events['axes_ready'] if r['host_monotonic_ns']<=start_ns),
                     key=lambda r:r['host_monotonic_ns'],default=configs[arm])
            config=dict(rotation=configs[arm]['rotation'],basis=axes['base_from_head'],
                        translation_basis=axes.get('translation_from_head',axes['base_from_head']),
                        posture_origin_rad=anchor.tolist(),ik_iterations=3)
            rows,_=replay_window(samples,release,label)
            full,_=compare_path(rows,arm,model,anchor,config,full_limits,args.scales)
            data['full'].append(dict(clip=label['clip_id'],arm=arm,limits=asdict(full_limits),comparisons=full))
            print(label['clip_id'],'whole captured segment analyzed',flush=True)
            if args.scan_expanded:
                attempts,best=scan_expanded(label,rows,model,anchor,config,hardware_limits,args.scales)
                data['local_search'].append(dict(clip=label['clip_id'],arm=arm,attempts=attempts))
                if best is not None and (arm not in discovered or best[0]>discovered[arm][0]):
                    discovered[arm]=(best[0],best,config)
            pick=selected.get(arm)
            if pick is not None and pick['clip']==label['clip_id']:
                local=dict(label,replay_from=pick['source_from'],replay_until=pick['source_until']+1)
                rows,_=replay_window(samples,release,local)
                scores,choices=compare_path(rows,arm,model,anchor,config,hardware_limits,args.scales)
                data['expanded_windows'].append(dict(clip=label['clip_id'],arm=arm,limits=asdict(hardware_limits),
                                                      comparison_source=local,comparisons=scores))
                if choices:
                    best=min(choices,key=lambda item:item[0]['before_bounded_planner']['unscaled_position_rmse_mm'])
                    score,q,poses,sequences,phase=best
                    viable[arm]=(local,config,score,q,poses,sequences,phase)
        if args.scan_expanded:
            viable.pop(arm,None)
            if arm in discovered:
                _,(_,local,window,scale,q,poses,sequences,phase,_),config=discovered[arm]
                scores,_=compare_path(window,arm,model,anchor,config,hardware_limits,[scale])
                viable[arm]=(local,config,scores[0],q,poses,sequences,phase)
                data['local_search_selected_'+arm]=dict(window=local,comparison=scores[0])
        del events
    document(root/'comparison.json',data)
    if not viable:
        return
    batch=root/'matched_expanded_candidate'
    trials=[]
    clips=[]
    for arm,(label,config,score,q,poses,sequences,phase) in viable.items():
        closed=dict(config,samples=[[i*CONTROL_PERIOD_S,p.tolist()] for i,p in enumerate(poses)])
        plan=dict(schema=1,channel=arm,candidate='retimed-input',press=label['press'],source_clip_id=label['clip_id'],
                  source_clip_label=label['label'],source_experiment=str(batch),limits=asdict(hardware_limits),
                  start_q_rad=q[0].tolist(),q_rad=q.tolist(),quest_sequences=sequences,source_ticks=len(q),
                  retained_ticks=len(q),trim_reason=None,closed_loop=closed,bounded_planner=True,enforce_submit_speed=True,
                  certified_adjacent_clearance=bool(data['mesh_certificates'][arm]),
                  input_source_phase_s=phase.tolist(),input_time_scale=score['scale'])
        decode_plan(plan,arm)
        clips.append(label)
        trials.append(plan)
    save_batch(batch,trials,asdict(hardware_limits),'listed',source_holds=data['source_holds'])
    document(batch/'experiment.json',dict(session=data['source'],device_manifest=configs,clips=clips))


if __name__=='__main__':
    main()
