"""Generate a self-contained offline player (images remain local to the episode)."""
import bisect
from html import escape
from collections import defaultdict
import json
import os
from pathlib import Path
from urllib.parse import quote

import numpy as np

from quest_episode import CHANNELS, document, rows
from quest_metrics import metrics, NAMES
from quest_stance import head_relative_grip, map_translation

def xyz(matrix):
    return np.asarray(matrix)[:3,3].tolist()


def load_episode(folder):
    cameras=defaultdict(list)
    state=defaultdict(list)
    commands=defaultdict(list)
    for e in rows(folder/'observations.jsonl'):
        t=e['t_ns']
        if e['event']=='image':
            cameras[e['camera']].append((t,e['image_path']))
        elif e['event']=='feedback':
            state[e['channel']].append((t,xyz(e['tcp']),e['gripper_width_m']))
    packets={}
    channel_configs={}
    for ch in CHANNELS:
        manifest=folder.parent/ch/'manifest.json'
        if manifest.is_file():
            channel_configs[ch]=json.loads(manifest.read_text())
    for e in rows(folder/'observations.jsonl'):
        if e['event']=='quest_input':
            packets[e['channel'],e['sequence']]=e
    anchors={}
    for e in rows(folder/'commands.jsonl'):
        if e['event']=='arm_command':
            ch=e['channel']
            key=(ch,e['anchor_sequence'])
            hand=xyz(e['ideal_tcp'])
            cfg=channel_configs.get(ch,{})
            if cfg.get('up_check_mm'):
                side=cfg['hand'][0]
                ref=packets.get(key)
                now=packets.get((ch,e['quest_sequence']))
                if e['quest_sequence']==e['anchor_sequence']:
                    anchors[key]=hand[:]
                if ref and now and key in anchors:
                    hand=anchors[key][:]
                    hand[2]+=now['transforms'][side][1][3]-ref['transforms'][side][1][3]
            commands[ch].append((e['t_ns'],e['quest_received_ns'],hand,xyz(e['tcp']),e['anchor_sequence']))
    return cameras,state,commands


def historical(folder):
    from nero_safe_teleop import Model
    model=Model()
    manifest=json.loads((folder/'manifest.json').read_text())
    capture=(folder/'control_events.jsonl').exists()
    if capture:
        control=Path(manifest['sources']['executed_control'])
        config=json.loads((control/'manifest.json').read_text())
    else:
        config=manifest
    channel=config['channel']
    gain=config.get('translation_gain',config.get('control_settings',{}).get('translation_gain',.15))
    cameras=defaultdict(list)
    if capture:
        for e in rows(folder/'observations.jsonl'):
            if 'image_path' in e:
                cameras[Path(e['image_path']).parts[1]].append((e['host_monotonic_ns'],e['image_path']))
    state=defaultdict(list)
    commands=defaultdict(list)
    anchor=None
    received=None
    for e in rows(folder/('control_events.jsonl' if capture else 'events.jsonl')):
        t=e['host_monotonic_ns']
        if e['event']=='quest_input':
            received=t
        elif e['event']=='feedback':
            ts=t-round(e.get('SDK_joint_age_s',0)*1e9)
            state[channel].append((ts,model.pose(e['q']).translation.tolist(),e.get('gripper_width_m')))
        elif e['event'] in ('position_hold','CAN_feedback_paused'):
            anchor=None
        elif e['event']=='target':
            if 'ideal_tcp' in e:
                commands[channel].append((t,received or t,xyz(e['ideal_tcp']),xyz(e['tcp']),e['anchor_sequence']))
                continue
            hand=np.array(e['quest'])
            if anchor is None:
                anchor=(hand.copy(), model.pose(e['q_observed']), t)
            ref,tcp,seq=anchor
            commands[channel].append((t,received or t,map_translation(ref,hand,tcp,gain).translation.tolist(),
                                      model.pose(e['q_target']).translation.tolist(),seq))
    return cameras,state,commands


def full_rate_hand(folder,ch):
    """Map the independent Quest stream inside each recorded clutch, including skipped control ticks."""
    manifest=folder.parent/ch/'manifest.json'
    # A split episode may already be complete while its arm workers still run.
    cfg=json.loads(manifest.read_text()) if manifest.is_file() else {}
    if cfg and cfg.get('input_source')!='Quest Browser WebXR local-floor grip pose':return {}
    side=cfg['hand'][0] if cfg else ('l' if ch=='can1' else 'r')
    events=folder.parent/ch/'events.jsonl'
    if not events.is_file():return {}
    headings=[e for e in rows(events) if e['event']=='axes_ready']
    if not headings:return {}
    packets={e['sequence']:e for e in rows(folder/'observations.jsonl')
             if e['event']=='quest_input' and e['channel']==ch and side in e['transforms']}
    sequence=sorted(packets)
    groups=defaultdict(list)
    for e in rows(folder/'commands.jsonl'):
        if e['event']=='arm_command' and e['channel']==ch:groups[e['anchor_sequence']].append(e)
    result={}
    for anchor,cmd in groups.items():
        first=cmd[0]
        i=bisect.bisect_right([e['host_monotonic_ns'] for e in headings],first['sent_ns'])-1
        ref=packets.get(first['quest_sequence'])
        if i<0 or not ref:continue
        axes=headings[i]
        body=axes.get('control_input_frame')=='head_relative_grip'
        rotation=np.array(axes['translation_from_head'] if body else axes.get('translation_from_quest',axes['base_from_quest']))*cfg.get('translation_gain',1.)
        def hand_position(packet):
            poses=packet['transforms']
            return head_relative_grip(poses,side)[:3,3] if body else np.asarray(poses[side])[:3,3]
        if body and 'head' not in ref['transforms']:continue
        ref_hand=hand_position(ref)
        ref_tcp=np.array(first['ideal_tcp'])[:3,3]
        begin=bisect.bisect_left(sequence,anchor)
        end=bisect.bisect_right(sequence,cmd[-1]['quest_sequence'])
        samples=[]
        for seq in sequence[begin:end]:
            packet=packets[seq]
            if body and 'head' not in packet['transforms']:continue
            delta=hand_position(packet)-ref_hand
            samples.append((packet['t_ns'],(ref_tcp+rotation@delta).tolist()))
        if samples:result[anchor]=samples
    return result


def replay(folder, output=None):
    output=(output or (folder/'replay.html')).resolve()
    output.parent.mkdir(parents=True,exist_ok=True)
    legacy=not (folder/'commands.jsonl').is_file()
    images,states,commands=historical(folder) if legacy else load_episode(folder)
    camera_data={}
    for camera,frames in images.items():
        camera_data[camera]=[(t,quote(os.path.relpath(folder/f,output.parent))) for t,f in frames]
    plot_links=[]
    full_tracks={}
    for ch,cmd in commands.items():
        samples=sorted(states[ch])
        times=[r[0] for r in samples]
        segments=[]
        raw_hand=full_rate_hand(folder,ch) if not legacy else {}
        segment_anchors=[]
        seq=None
        for t,received,hand,goal,anchor in cmd:
            if anchor != seq:
                segments.append({k:[] for k in NAMES})
                seq=anchor
                segment_anchors.append(anchor)
            segments[-1]['hand'].append((received,hand))
            segments[-1]['command'].append((t,goal))
        for s,anchor_id in zip(segments,segment_anchors):
            if anchor_id in raw_hand:s['hand']=raw_hand[anchor_id]
            lo=bisect.bisect_left(times,min(s['command'][0][0],s['hand'][0][0]))
            hi=bisect.bisect_right(times,s['command'][-1][0])
            s['measured']=[(t,p) for t,p,_ in samples[max(0,lo-1):hi+1]]
        full_tracks[ch]=[point for segment in segments for point in segment['hand']]
        name=output.parent/(output.stem+'_'+ch)
        result=metrics(segments,name)
        if name.with_suffix('.png').exists():
            plot_links.append(f'<h2>{ch}</h2><img class="plot" src="{quote(name.with_suffix(".png").name)}">')
        if result['pairs']:
            plot_links.append('<pre>'+json.dumps(result,indent=2)+'</pre>')
    tracks={'RGB '+k:list(v) for k,v in camera_data.items()}
    for ch,samples in states.items():
        tracks[ch+' measured (m), gripper (m)']=[(t,[p,g]) for t,p,g in samples]
    for ch,samples in commands.items():
        tracks[ch+' sent TCP (m)']=[(t,p) for t,_,_,p,_ in samples]
        tracks[ch+' mapped Quest (m)']=full_tracks[ch]
    if not legacy:
        input_channel=next(iter(commands),None)
        for e in rows(folder/'observations.jsonl'):
            if e['event']=='feedback' and e.get('q') is not None:
                tracks.setdefault(e['channel']+' 实测关节 J1–J7 (°)',[]).append((e['t_ns'],np.degrees(e['q']).tolist()))
            if e['event']=='quest_input' and input_channel is None:input_channel=e['channel']
            if e['event']=='quest_input' and e['channel']==input_channel:
                for side,m in e['transforms'].items():
                    tracks.setdefault('Quest '+side+' source pose (4×4, m)',[]).append((e['t_ns'],m))
                tracks.setdefault('Quest buttons',[]).append((e['t_ns'],e['buttons']))
        for e in rows(folder/'commands.jsonl'):
            if e['event']=='arm_command' and e.get('q_target') is not None:
                tracks.setdefault(e['channel']+' 下发关节 J1–J7 (°)',[]).append((e['t_ns'],np.degrees(e['q_target']).tolist()))
            if e['event'] in ('gripper_target','gripper_hold'):
                tracks.setdefault(e['channel']+' sent gripper (m)',[]).append((e['t_ns'],e['width_m']))
    if not any(tracks.values()):
        raise RuntimeError('no samples in episode')
    start=min(min(t for t,_ in data) for data in tracks.values() if data)
    for k,data in tracks.items():
        tracks[k]=sorted([((t-start)/1e9,v) for t,v in data],key=lambda r:r[0])
    page=Path(__file__).with_name('quest_player.html').read_text()
    page=page.replace('/*TRACKS*/',json.dumps(tracks,separators=(',',':'),allow_nan=False).replace('<','\\u003c'))
    caption='历史记录使用主机审计时间估算输入时刻。' if legacy else '图像、手柄、下发及反馈按主机单调时间回看。'
    if not legacy and (folder/'manifest.json').is_file():
        fault=json.loads((folder/'manifest.json').read_text()).get('motion_inhibited')
        if fault:
            elapsed=max(0.,(fault['t_ns']-start)*1e-9)
            caption+=f" 从 {elapsed:.2f} s 起运动已锁定。{escape(fault['channel'])} · {escape(fault['reason'])}"
    page=page.replace('<!--PLOTS-->',''.join(plot_links)).replace('<!--CLOCK-->',caption)
    # The workstation may open a completed replay while another request is building it.
    import tempfile
    with tempfile.NamedTemporaryFile(mode='w',encoding='utf-8',dir=output.parent,delete=False) as stage:
        stage.write(page)
    Path(stage.name).replace(output)
    print(output)
