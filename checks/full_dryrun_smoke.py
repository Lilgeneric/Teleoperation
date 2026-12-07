"""Bounded live Quest + passive NERO + three RGB acquisition verification.

Launches only the project's guarded dry-run entry point. Never adds a robot
command publisher or changes hardware state on shutdown.
"""
from collections import defaultdict
from datetime import datetime, timezone
import json
import os
from pathlib import Path
import signal
import subprocess
import time

from PIL import Image

root = Path(__file__).resolve().parents[1]
log_path = root / 'reports/full_dryrun_smoke.log'
required = [f'/teleop/dryrun/cameras/camera_{c}/image_raw/compressed' for c in 'abc']
required += [f'/teleop/dryrun/quest/{n}' for n in
             ('left_handle_pose', 'right_handle_pose', 'quest_buttons')]
required += [f'/teleop/dryrun/arm_{a}/feedback/{n}' for a in 'ab'
             for n in ('joint_states', 'tcp_pose', 'status')]
folder = None
ready_at = None
fresh_duration = 0.0
stream_last = {}
stream_counts = defaultdict(int)
event_offset = 0
adb_at_start = subprocess.check_output([str(root / "scripts/adb.sh"), "devices", "-l"], text=True, timeout=8)
started = time.monotonic()
with log_path.open('w') as log:
    process = subprocess.Popen([str(root / 'scripts/start_dryrun.sh')], cwd=root,
                               stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
    try:
        deadline = started + 120
        while process.poll() is None and time.monotonic() < deadline:
            text = log_path.read_text(errors='replace')
            if folder is None:
                for line in text.splitlines():
                    if 'Dry-run data: ' in line:
                        folder = Path(line.split('Dry-run data: ', 1)[1].strip())
                        print('Episode:', folder, flush=True)
                        break
            if folder is not None:
                try:
                    # Follow completed JSONL records instead of treating old counts
                    # as evidence that a device is still streaming.
                    with (folder / 'events.jsonl').open() as events:
                        events.seek(event_offset)
                        while True:
                            line = events.readline()
                            if not line or not line.endswith('\n'):
                                break
                            event = json.loads(line)
                            event_offset = events.tell()
                            topic = event['topic']
                            if topic in required:
                                stream_last[topic] = event['host_monotonic_ns']
                                stream_counts[topic] += 1
                    fresh = all(stream_counts[t] >= 20 and
                                time.monotonic_ns() - stream_last.get(t, 0) < 1000000000
                                for t in required)
                    if fresh:
                        if ready_at is None:
                            ready_at = time.monotonic()
                            print('All requested streams fresh; verifying 15 continuous seconds', flush=True)
                        if time.monotonic() - ready_at >= 15:
                            fresh_duration = time.monotonic() - ready_at
                            break
                    else:
                        ready_at = None
                except (FileNotFoundError, json.JSONDecodeError):
                    pass
            time.sleep(.5)
    finally:
        if process.poll() is None:
            process.send_signal(signal.SIGINT)
        try:
            process.wait(timeout=15)
        except subprocess.TimeoutExpired:
            os.killpg(process.pid, signal.SIGTERM)
            process.wait(timeout=5)

node_errors = [line for line in log_path.read_text(errors='replace').splitlines()
               if '[ERROR]' in line or 'Traceback (most recent call last)' in line]
result = {'adb_devices_at_start': adb_at_start,
          'quest_transport': {'mode': 'wifi' if os.environ.get('QUEST_IP') else 'usb',
                              'endpoint': os.environ.get('QUEST_IP', '') + ':5555' if os.environ.get('QUEST_IP') else None},
          'continuous_fresh_streams_s': round(fresh_duration, 3), 'node_errors': node_errors, 'time_utc': datetime.now(timezone.utc).isoformat(),
          'episode': str(folder) if folder else None,
          'input_source': 'live hardware only; no replay', 'exit_code': process.returncode,
          'elapsed_s': round(time.monotonic() - started, 2),
          'requested_modalities': ['three RGB cameras', 'Quest controller poses and buttons',
                                   'two NERO observed states'],
          'depth_recorded': False, 'actions_applied_to_robot': False}
if folder is not None:
    manifest = json.loads((folder / 'manifest.json').read_text())
    result['topic_counts'] = manifest.get('topic_counts', {})
    result['image_counts'] = manifest.get('image_counts', {})
    result['missing_streams'] = [t for t in required if result['topic_counts'].get(t, 0) < 20]
    times = defaultdict(list)
    statuses = defaultdict(list)
    links = defaultdict(list)
    for line in (folder / 'events.jsonl').open():
        event = json.loads(line)
        topic = event['topic']
        times[topic].append(event['host_monotonic_ns'])
        if topic.endswith('/feedback/status'):
            statuses[topic].append(json.loads(event['message']['data']))
        elif topic.endswith('/feedback/link'):
            links[topic].append(json.loads(event['message']['data']))
    if all(times[t] for t in required):
        begin = max(times[t][0] for t in required)
        end = min(times[t][-1] for t in required)
        result['common_live_interval_s'] = max(0, round((end - begin) / 1e9, 3))
        result['counts_in_common_interval'] = {
            t: sum(begin <= stamp <= end for stamp in times[t]) for t in required}
    else:
        result['common_live_interval_s'] = 0
    result['observed_feedback_hz'] = {
        t: round((len(ts) - 1) * 1e9 / (ts[-1] - ts[0]), 2)
        for t, ts in times.items() if len(ts) > 1 and ts[-1] > ts[0]}
    result['motor_enable_feedback_all_false'] = len(statuses) == 2 and all(
        s.get('joint_enabled') == [False] * 7 for samples in statuses.values() for s in samples)
    audits = [sample for samples in links.values() for sample in samples]
    result['CAN_audit_query_only'] = len(links) == 2 and bool(audits) and all(
        not sample.get('blocked_frames') and sample.get('read_only') is True
        and sample.get('transmitted_frames') == [{'id': '0x4af', 'data': '01'}]
        for sample in audits)
    result['latest_arm_status'] = {t: samples[-1] for t, samples in statuses.items()}
    images = {}
    for camera in 'abc':
        name = 'camera_' + camera
        paths = sorted((folder / 'images' / name).glob('*.jpg'))
        shapes = []
        for path in paths[:1] + paths[-1:]:
            with Image.open(path) as im:
                im.verify()
            with Image.open(path) as im:
                shapes.append(list(im.size))
        images[name] = {'count': len(paths), 'first_last_dimensions': shapes}
    result['JPEG_verification'] = images
    result['passed'] = (process.returncode == 0 and not node_errors and not result['missing_streams']
                        and result['common_live_interval_s'] >= 10
                        and fresh_duration >= 15
                        and result['motor_enable_feedback_all_false']
                        and result['CAN_audit_query_only']
                        and all(v['count'] >= 20 for v in images.values()))
else:
    result['passed'] = False
(root / 'reports/full_dryrun_smoke.json').write_text(json.dumps(result, indent=2) + '\n')
print(json.dumps(result, indent=2), flush=True)
raise SystemExit(0 if result['passed'] else 1)
