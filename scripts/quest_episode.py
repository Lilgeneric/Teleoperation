"""Split audited worker streams by acquisition/commit time on CLOCK_MONOTONIC."""
from collections import defaultdict
import json
from pathlib import Path

from PIL import Image
from quest_interlock import read_interlock
from quest_world import INPUT_GAP_S

CAMERAS = ('camera_a', 'camera_b', 'camera_c')
CHANNELS = ('can1', 'can0')


def rows(path,offset=0):
    with path.open('rb') as stream:
        if offset:
            stream.seek(offset-1)
            if stream.read(1)!=b'\n':stream.readline()
        for line in stream:
            if line.endswith(b'\n'):
                yield json.loads(line)


def document(path, data):
    tmp = path.with_suffix('.tmp')
    tmp.write_text(json.dumps(data, indent=2, allow_nan=False) + '\n')
    tmp.replace(path)


def finalize(folder, start, end, selected,event_offsets=None,*, recording_end=None):
    times = defaultdict(list)
    counters = defaultdict(int)
    quest_frames = defaultdict(int)
    bad_images = []
    actions = []
    observations = []
    for channel in CHANNELS:
        raw = folder.parent/channel/'events.jsonl'
        if not raw.exists():
            continue
        for e in rows(raw,(event_offsets or {}).get(channel,0)):
            kind = e['event']
            t = e.get('received_ns', e.get('measured_ns', e.get('sent_ns', e['host_monotonic_ns'])))
            if not start <= t < end:
                continue
            e.update(channel=channel, t_ns=t)
            if kind == 'quest_input':
                # Preserve each worker's input record for exact command/packet joins.
                quest_frames[channel] += 1
                for key in ('head','r','l'):
                    if key in e['transforms']:
                        times[channel + '/quest/' + key].append(t)
                observations.append(e)
            elif kind == 'feedback':
                observations.append(e)
                times[channel + '/feedback'].append(t)
                if e.get('gripper_width_m') is not None:
                    times[channel + '/gripper_feedback'].append(e.get('gripper_measured_ns') or t)
            elif kind in ('arm_command', 'position_hold', 'gripper_target', 'gripper_hold'):
                e.pop('width_observed_m', None)
                actions.append(e)
                counters[channel + '/' + kind] += 1
                if kind in ('arm_command','position_hold'):
                    times[channel + '/command'].append(t)
                if kind in ('gripper_hold','gripper_target'):
                    times[channel + '/gripper_command'].append(t)
    camera_log = folder/'images.jsonl'
    if camera_log.exists():
        for e in rows(camera_log):
            if not start <= e['t_ns'] < end:
                continue
            try:
                with Image.open(folder/e['image_path']) as im:
                    im.load()
                    if im.size != (e['width'], e['height']):
                        raise ValueError('unexpected dimensions')
            except (OSError, ValueError) as exc:
                bad_images.append([e['image_path'], str(exc)])
                continue
            times[e['camera']].append(e['t_ns'])
            observations.append(e)
    for name, data in [('observations', observations), ('commands', actions)]:
        temp = folder/(name + '.part')
        with temp.open('w') as out:
            for row in sorted(data, key=lambda x:x['t_ns']):
                out.write(json.dumps(row, separators=(',', ':'), allow_nan=False) + '\n')
        temp.replace(folder/(name + '.jsonl'))
    required = list(CAMERAS)
    for c in CHANNELS:
        required.extend([c + '/feedback', c + '/gripper_feedback'])
    for c in selected:
        required.extend(c + '/' + s for s in ('quest/r','quest/l','command','gripper_command'))
    missing = [key for key in required if len(times[key]) < 2]
    first = max(min(times[k]) for k in required) if not missing else None
    last = min(max(times[k]) for k in required) if not missing else None
    overlap = (last-first)*1e-9 if not missing else 0.
    streams = {}
    for key, stamps in times.items():
        t = sorted(set(stamps))
        if len(t) > 1:
            streams[key] = dict(count=len(stamps), unique=len(t), first_ns=t[0], last_ns=t[-1],
                rate_hz=(len(t)-1)*1e9/(t[-1]-t[0]), max_gap_s=max(b-a for a,b in zip(t,t[1:]))*1e-9)
    actual = {c: sum(e['event']=='arm_command' and e['channel']==c and not e.get('blocked')
                     and first is not None and first<=e['t_ns']<=last for e in actions) for c in selected}
    quest_coverage = {}
    for c in selected:
        quest_coverage[c] = {}
        for pose in ('head', 'r', 'l'):
            stamps = sorted(set(times[f'{c}/quest/{pose}']))
            points = [start, *stamps, end]
            gaps = [[a,b] for a,b in zip(points,points[1:]) if b-a > INPUT_GAP_S*1e9]
            quest_coverage[c][pose] = dict(
                received_frames=quest_frames[c], pose_frames=len(stamps), gaps_ns=gaps)
    result = dict(clock='host monotonic ns', start_ns=start, end_ns=end, selected=selected,
                  missing=missing, invalid_images=bad_images, streams=streams,
                  common_start_ns=first, common_end_ns=last, common_s=max(0,overlap),
                  quest_input_coverage=quest_coverage, quest_gap_threshold_s=INPUT_GAP_S,
                  sent=dict(counters), reachable_commands_in_overlap=actual,
                  streams_overlap=overlap>0 and not bad_images and all(actual.values()))
    if recording_end is not None:
        result.update(recording_end)
    interlock=read_interlock(folder.parent)
    if interlock and interlock['t_ns']<end:
        result['motion_inhibited']=interlock
    document(folder/'manifest.json', result)
    print(f"{folder}: common {max(0,overlap):.3f}s; missing={missing}; actions={actual}", flush=True)
    return result
