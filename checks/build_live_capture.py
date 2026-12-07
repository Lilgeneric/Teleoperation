#!/usr/bin/env python3
"""Extract simultaneous observed RGB/VR/arm state and audited live commands."""
import argparse
from collections import Counter, defaultdict
from datetime import datetime, timezone
import json
import os
from pathlib import Path
import re
import shutil

from PIL import Image


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--observations',type=Path,required=True)
    p.add_argument('--control',type=Path,required=True)
    p.add_argument('--output',type=Path,required=True)
    args=p.parse_args()
    obs,ctrl,out=args.observations.resolve(),args.control.resolve(),args.output.resolve()
    control_manifest=json.loads((ctrl/'manifest.json').read_text())
    if control_manifest.get('input_source')!='live_Quest' or not control_manifest.get('actions_applied_to_robot'):
        p.error('requires audited real Quest live motion; excludes simulated input and preview')
    controls=[json.loads(l) for l in (ctrl/'events.jsonl').open()]
    targets=[e for e in controls if e['event']=='target']
    if not targets:p.error('no actual targets')
    begin=targets[0]['host_monotonic_ns']-2_000_000_000
    end=targets[-1]['host_monotonic_ns']+1_000_000_000
    out.mkdir(exist_ok=False)
    selected=[e for e in controls if begin<=e['host_monotonic_ns']<=end]
    with (out/'control_events.jsonl').open('w') as f:
        for e in selected:f.write(json.dumps(e)+'\n')
    counts=Counter();times=defaultdict(list);images=defaultdict(list)
    pattern=re.compile(r'"host_monotonic_ns"\s*:\s*(\d+)')
    with (obs/'events.jsonl').open() as src,(out/'observations.jsonl').open('w') as dst:
        for line in src:
            match=pattern.search(line)
            if not match or not begin<=int(match[1])<=end:continue
            event=json.loads(line);topic=event.get('topic','')
            # Original ROS proposed goals are not the executed commands.
            if not any(s in topic for s in ['/feedback/','/quest/','/cameras/']):continue
            counts[topic]+=1;times[topic].append(event['host_monotonic_ns'])
            if 'image_path' in event:
                relative=Path(event['image_path'])
                if relative.is_absolute() or '..' in relative.parts:raise ValueError('unsafe image path')
                source,target=obs/relative,out/relative
                target.parent.mkdir(parents=True,exist_ok=True)
                try:os.link(source,target)
                except OSError:shutil.copyfile(source,target)
                images[relative.parts[1]].append(target)
            dst.write(line)
    required=[f'/teleop/dryrun/cameras/camera_{c}/image_raw/compressed' for c in 'abc']
    required+=[f'/teleop/dryrun/quest/{name}' for name in ['left_handle_pose','right_handle_pose','quest_buttons']]
    required+=[f'/teleop/dryrun/arm_{side}/feedback/{name}' for side in 'ab' for name in ['joint_states','status','tcp_pose']]
    missing=[t for t in required if len(times[t])<2]
    common=max(0,min(max(times[t]) for t in required)-max(min(times[t]) for t in required))/1e9 if not missing else 0
    rates={t:round((len(ts)-1)*1e9/(max(ts)-min(ts)),2) for t,ts in times.items() if len(ts)>1}
    gaps={t:round(max(b-a for a,b in zip(sorted(ts),sorted(ts)[1:]))/1e9,4) for t,ts in times.items() if len(ts)>1}
    jpeg={}
    for camera,paths in images.items():
        sizes=[]
        for path in [paths[0],paths[-1]]:
            with Image.open(path) as im:sizes.append(list(im.size));im.verify()
        jpeg[camera]={'count':len(paths),'first_last_dimensions':sizes}
    result={'mode':'live_teleoperation_capture','created_utc':datetime.now(timezone.utc).isoformat(),
        'actions_applied_to_robot':True,'input_source':'live_Quest','depth_recorded':False,
        'sources':{'observations':str(obs),'executed_control':str(ctrl)},
        'alignment':'same-host monotonic receive timestamps; wall clock and ROS headers retained; no hardware exposure synchronization',
        'control_log':'control_events.jsonl','observation_log':'observations.jsonl',
        'actual_target_count':len(targets),'counts':dict(counts),'rates_Hz':rates,'max_gap_s':gaps,
        'common_required_stream_interval_s':round(common,3),'missing_streams':missing,'JPEG_checks':jpeg,
        'physical_mapping_viewer_facing_robot':{'can1':'left','can0':'right'},
        'capture_passed':not missing and common>=10 and len(jpeg)==3,
        'control_session_end':control_manifest.get('error','normal'),
        'note':'Audited sent joint targets and observed feedback are separate. Boundary-limited bring-up sample; no task success annotation. Camera roles/extrinsics remain uncalibrated.'}
    (out/'manifest.json').write_text(json.dumps(result,indent=2)+'\n')
    print(json.dumps(result,indent=2))
    return 0 if result['capture_passed'] else 1


if __name__=='__main__':raise SystemExit(main())
