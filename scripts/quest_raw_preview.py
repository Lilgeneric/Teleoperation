#!/usr/bin/env python3
"""Run timed zero-motion A/B through the production Quest reader and planner."""

import argparse
from concurrent.futures import ThreadPoolExecutor
from contextlib import ExitStack
import fcntl
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
import os
from pathlib import Path
import secrets
from statistics import median, quantiles
import subprocess
import sys
import threading
import time

from quest_episode import CHANNELS, document
from nero_safe_teleop import CONTROL_PERIOD_S
from quest_session import ROOT, STATE
from quest_timing_report import analyze, percentiles, read_rows


def capture_frames(session):
    metadata = json.loads((session/'smoothness_capture.json').read_text())
    return list(read_rows(session/metadata['quest_frames']))


def windows(frames, clips, pre_roll_s=.6):
    stamps = {r['sequence']:r['received_ns'] for r in frames}
    for clip in clips:
        after = stamps[clip['press']]-round(pre_roll_s*1e9)
        before = stamps[clip['release']]+550_000_000
        selected = [r for r in frames if after<=r['received_ns']<=before]
        if (not selected or selected[0]['sequence']>=clip['press']
                or selected[-1]['sequence']<=clip['release']):
            raise ValueError('A/B clip requires recorded data before press and after release')
        if 'arm' not in clip:
            overlap = [r for r in selected if clip['press']<=r['sequence']<=clip['release']]
            if len(overlap)!=clip['release']-clip['press']+1 or not all(both_gripped(r['frame']) for r in overlap):
                raise ValueError('paired window requires contiguous frames with both grips active and tracked')
        yield clip,selected


def both_gripped(frame):
    hands = frame['hands']
    return frame['visible'] and frame['head'] is not None and all(
        side in hands and hands[side]['primary'] and not hands[side]['secondary'] for side in ('left','right'))


def stream(scope, frames, channels, send_timing=None):
    tokens = {channel:secrets.token_hex(16) for channel in channels}
    paths = {f'/{token}/stream':channel for channel,token in tokens.items()}
    stopping = threading.Event()
    registered = set()
    lock = threading.Lock()
    start = None

    def begin():
        nonlocal start
        start = time.monotonic_ns()+150_000_000

    ready = threading.Barrier(len(tokens),action=begin,timeout=8.)

    class Source(BaseHTTPRequestHandler):
        def do_GET(self):
            with lock:
                if self.path not in paths or self.path in registered:
                    self.send_error(404)
                    return
                registered.add(self.path)
            self.send_response(200)
            self.send_header('Content-Type','application/x-ndjson')
            self.end_headers()
            first = frames[0]['received_ns']
            trace = None if send_timing is None else send_timing[paths[self.path]]
            try:
                ready.wait()
                for row in frames:
                    target = start+row['received_ns']-first
                    if stopping.wait(max(0.,(target-time.monotonic_ns())/1e9)):
                        break
                    # The application sees the original relative arrival time;
                    # replay is shifted to the current host monotonic epoch.
                    payload = (row['sequence'],target/1e9,row['frame'])
                    encoded = (json.dumps(payload,separators=(',',':'))+'\n').encode()
                    if trace is None:
                        self.wfile.write(encoded)
                    else:
                        started = time.monotonic_ns()
                        self.wfile.write(encoded)
                        trace.append((row['sequence'],target,started,time.monotonic_ns()))
                stopping.wait(1.)
            except (BrokenPipeError,ConnectionResetError,threading.BrokenBarrierError):
                pass

        def log_message(self,fmt,*args):
            pass

    server = ThreadingHTTPServer(('127.0.0.1',0),Source)
    worker = threading.Thread(target=server.serve_forever,kwargs={'poll_interval':.05},daemon=True)
    worker.start()
    scope.callback(server.server_close)
    scope.callback(server.shutdown)
    scope.callback(ready.abort)
    scope.callback(stopping.set)
    return {channel:f'{server.server_port}/{token}' for channel,token in tokens.items()}


def configurations(compare, channels, phase_ms=10.):
    baseline = dict.fromkeys(channels,3)
    if compare=='collision-cache':
        return (('ik3',baseline,False,0.,0.),('cache',baseline,True,0.,0.))
    if compare=='planner-cache':
        return (('fresh-geometry',baseline,False,0.,0.),('cached-geometry',baseline,True,0.,0.))
    if compare=='adjacent-clearance':
        return (('fresh-geometry',baseline,False,0.,0.),('certified-geometry',baseline,False,0.,0.))
    if compare=='device-clearance':
        return (('device-mesh',baseline,False,0.,0.),('device-certified',baseline,False,0.,0.))
    if compare=='clearance-reuse':
        return (('certified-geometry',baseline,False,0.,0.),('reused-clearance',baseline,False,0.,0.))
    if compare=='hold-clearance':
        return (('full-geometry',baseline,False,0.,0.),('hold-clearance',baseline,False,0.,0.))
    if compare=='feedback-lead-reserve':
        return (('lead0',baseline,False,0.,0.),('lead-reserve',baseline,False,0.,0.))
    if compare=='control-cadence':
        return (('relative-clock',baseline,False,0.,0.),('absolute-clock',baseline,False,0.,0.))
    if compare=='world-stream':
        return (('world-threaded',baseline,False,0.,0.),('world-event-loop',baseline,False,0.,0.))
    if compare=='audit-buffering':
        return (('line-audit',baseline,False,0.,0.),('buffered-audit',baseline,False,0.,0.))
    if compare=='queued-audit':
        return (('line-audit',baseline,False,0.,0.),('queued-audit',baseline,False,0.,0.))
    if compare=='worker-affinity':
        return (('shared-cpus',baseline,False,0.,0.),('separate-cpus',baseline,False,0.,0.))
    if compare=='task-ramp':
        return (('joint-ramp',baseline,False,0.,0.),('task-ramp-25',baseline,False,0.,0.))
    if compare=='submit-phase':
        return (('phase0',baseline,False,0.,0.),(f'phase{phase_ms:g}',baseline,False,phase_ms,0.))
    if compare=='submission-spacing':
        return (('phase0',baseline,False,0.,0.),('phase10',baseline,False,10.,0.),
                ('spacing15',baseline,False,0.,15.))
    changed = {**baseline,'can0':2} if len(channels)==2 else dict.fromkeys(channels,2)
    return (('ik3',baseline,False,0.,0.),('right-ik2' if len(channels)==2 else 'ik2',changed,False,0.,0.))


def worker_cpu_sets(values, available):
    masks = {}
    for value in values:
        channel,sep,raw = value.partition(':')
        if not sep or channel not in CHANNELS or channel in masks:
            raise ValueError('specify one CPU list per arm as CAN:CPU[,CPU]')
        cpus = [int(cpu) for cpu in raw.split(',')]
        if len(set(cpus))!=len(cpus) or not set(cpus)<=available:
            raise ValueError('worker CPU list must contain distinct available CPU numbers')
        masks[channel] = sorted(cpus)
    if set(masks)!=set(CHANNELS) or set(masks['can0']) & set(masks['can1']):
        raise ValueError('affinity comparison needs separate CPUs for both arms')
    return masks


def stream_via_world(scope,frames,channels,threaded,send_timing):
    import asyncio

    from quest_world import FrameHub, _serve_world_http
    from quest_world_stream_ab import send_original_intervals

    if any(after['sequence']!=before['sequence']+1 for before,after in zip(frames,frames[1:])):
        raise ValueError('loopback Quest replay requires contiguous host sequences, including the pre-roll')
    hub = FrameHub()
    hub.sequence = frames[0]['sequence']-1
    token = secrets.token_urlsafe(16)
    port = scope.enter_context(_serve_world_http(hub,token,threaded_stream=threaded))
    endpoint = f'{port}/{token}'
    stop = threading.Event()

    def publish():
        with hub.condition:
            if not hub.condition.wait_for(lambda:stop.is_set() or hub.stream_subscribers==len(channels),timeout=12.):
                raise RuntimeError('all controllers must subscribe before the loopback Quest replay')
        if stop.is_set():
            return
        sent = asyncio.run(send_original_intervals(endpoint,frames,stop))
        if send_timing is not None:
            for row in sent:
                for channel in channels:
                    send_timing[channel].append((row['source_sequence'],row['due_ns'],
                                                 row['send_ns'],row['send_end_ns']))

    def cancel():
        stop.set()
        with hub.condition:
            hub.condition.notify_all()

    sender = scope.enter_context(ThreadPoolExecutor(max_workers=1))
    scope.callback(cancel)
    return dict.fromkeys(channels,endpoint),sender.submit(publish)


def replay_workers(frames, paths, budgets, cache, phase_ms, spacing_ms, reserve_channels=(), *,
                   absolute_cadence=False, audit_mode=None, adjacent_clearance=False, affinity=None, task_ramp=False,
                   clearance_reuse=False, device_clearance=None, world_threaded=None, record_raw=False):
    duration = (frames[-1]['received_ns']-frames[0]['received_ns'])/1e9+.45
    if len(paths)>1:
        duration += 2.  # Both firmware queries and subscriptions must finish before shared playback.
    def save_send_timing(trace):
        for channel,path in paths.items():
            if path.is_dir():
                with (path/'replay_send_timing.json').open('x') as stream_file:
                    json.dump({'columns': ('sequence','scheduled_ns','send_start_ns','send_end_ns'),
                               'frames': trace[channel]}, stream_file)

    with ExitStack() as scope:
        send_timing = None
        if audit_mode:
            send_timing = {channel:[] for channel in paths}
            scope.callback(save_send_timing,send_timing)
        source = None
        if world_threaded is None:
            endpoints = stream(scope,frames,paths,send_timing)
        else:
            endpoints,source = stream_via_world(scope,frames,paths,world_threaded,send_timing)
        workers = []
        observed_affinity = {}
        try:
            for channel,path in paths.items():
                command = [sys.executable,'-u',str(ROOT/'scripts/nero_safe_teleop.py'),
                           '--channel',channel,'--profile','device','--rotation','--timing-audit',
                           '--log-directory',str(path),'--duration',str(duration)]
                if record_raw:
                    command.append('--capture-quest-frames')
                if device_clearance is None:
                    command.extend(('--preview-ik-iterations',str(budgets[channel])))
                else:
                    command.extend(('--clutch','button','--translation-gain','1','--headset-mode','worn',
                                    '--gripper','--gripper-max-width-mm','100','--gripper-open-mm','100'))
                    if device_clearance:
                        command.append('--certified-adjacent-clearance')
                if cache:
                    command.append('--preview-collision-cache')
                if adjacent_clearance:
                    command.append('--preview-adjacent-clearance')
                if clearance_reuse:
                    command.append('--preview-clearance-reuse')
                if channel in reserve_channels:
                    command.append('--preview-feedback-lead-reserve')
                if absolute_cadence:
                    command.append('--preview-absolute-cadence')
                if task_ramp:
                    command.append('--preview-task-ramp')
                if audit_mode:
                    command.extend(('--preview-audit-mode',audit_mode))
                if phase_ms == 10. and channel == 'can0':
                    command.append('--right-submit-phase')
                elif phase_ms and (len(paths)==1 or channel=='can0'):
                    command.extend(('--preview-submit-offset-ms',str(phase_ms)))
                if spacing_ms:
                    command.extend(('--preview-min-submit-ms',str(spacing_ms)))
                if affinity and channel in affinity:
                    command = ['taskset','--cpu-list',','.join(map(str,affinity[channel])),*command]
                env = dict(os.environ,QUEST_WORLD_ENDPOINT=endpoints[channel],
                           NERO_SESSION_PARENT=str(os.getpid()),NERO_KEEP_OBSERVING='0')
                log = scope.enter_context(path.with_suffix('.log').open('x'))
                print('RAW PREVIEW',path.name,flush=True)
                workers.append(subprocess.Popen(command,env=env,stdout=log,stderr=subprocess.STDOUT))
            deadline = time.monotonic()+duration+25
            while any(w.poll() is None for w in workers):
                if source is not None and source.done():
                    source.result()
                if (STATE/'stop_live').exists():
                    raise RuntimeError('operator STOP is set')
                if any(w.returncode for w in workers):
                    break
                if time.monotonic()>deadline:
                    raise RuntimeError('zero-motion preview timed out, see worker logs')
                if affinity is not None:
                    for (channel,path),worker in zip(paths.items(),workers):
                        if channel not in observed_affinity and path.is_dir() and worker.poll() is None:
                            try:
                                observed_affinity[channel] = sorted(os.sched_getaffinity(worker.pid))
                            except ProcessLookupError:
                                pass
                time.sleep(.02)
            if any(w.returncode for w in workers):
                raise RuntimeError('zero-motion preview worker failed, see worker logs')
            if source is not None:
                if not source.done():
                    raise RuntimeError('preview workers stopped before the loopback Quest replay completed')
                source.result()
            if affinity is not None and (set(observed_affinity)!=set(paths) or
                    any(observed_affinity[c]!=cpus for c,cpus in affinity.items())):
                raise RuntimeError('could not verify the worker CPU masks')
        finally:
            for worker in workers:
                if worker.poll() is None:
                    worker.terminate()
            for worker in workers:
                try:
                    worker.wait(timeout=2)
                except subprocess.TimeoutExpired:
                    worker.kill()
                    worker.wait()
    return observed_affinity


def measured_scope(path, press, release):
    """Use only the intended overlap, referenced to the shared monotonic epoch."""
    result = json.loads((path/'manifest.json').read_text())
    if result['actions_applied_to_robot'] or result['preview_frames_sent']:
        raise RuntimeError('unexpected motion in raw replay preview')
    timing,series = analyze(path,None)
    _,source,proposals,_,events,_ = series
    window = [r for r in proposals if press<=r['quest_sequence']<=release]
    targets = {r['quest_sequence']:r['host_monotonic_ns'] for r in window}
    if not targets:
        raise RuntimeError(f'{path}: recorded press produced no device preview targets')
    covered = False
    if {press,release,min(targets),max(targets)}<=source.keys():
        start,end = (source[s]['received_ns'] for s in (press,release))
        first,last = (source[s]['received_ns'] for s in (min(targets),max(targets)))
        # A 50 Hz reader can use a sample up to two normal ticks from an edge.
        edge_head_ms,edge_tail_ms = (first-start)/1e6,(end-last)/1e6
        interruptions = [r['reason'] for r in events['follow_interrupted']
                         if start<=r['host_monotonic_ns']<=end]
        covered = max(edge_head_ms,edge_tail_ms)<=40 and not interruptions
        timing.update(window_start_gap_ms=edge_head_ms,window_end_gap_ms=edge_tail_ms,
                      window_follow_interruptions=interruptions)
        timing.update(control_cadence(events, start, end))
    timing.update(window_targets=len(targets),window_expiries=sum(
        press<=r.get('quest_sequence',-1)<=release for r in events['waypoint_expired']),
        window_covered=covered,
        input_to_proposal_ms=percentiles((stamp-source[s]['received_ns'])/1e6 for s,stamp in targets.items() if s in source))
    if result['control_settings'].get('certified_adjacent_clearance'):
        if not result.get('adjacent_clearance_certificates'):
            raise RuntimeError(f'{path}: certified geometry candidate ran without a certificate')
        timing['adjacent_clearance_startup_ms'] = result['adjacent_clearance_startup_ms']
    window_gaps = [(b['host_monotonic_ns']-a['host_monotonic_ns'])/1e6 for a,b in zip(window,window[1:])]
    same_anchor_gaps = [gap for a,b,gap in zip(window,window[1:],window_gaps)
                        if a['anchor_sequence']==b['anchor_sequence']]
    timing.update(window_proposal_intervals_ms=percentiles(window_gaps),
                  window_pauses_over_40_ms=sum(gap>40. for gap in window_gaps))
    if len(same_anchor_gaps)>1:
        splits = quantiles(same_anchor_gaps,n=20,method='inclusive')
        timing['window_proposal_interval_width_ms'] = round(splits[-1]-splits[0],3)
    minimum = result['control_settings'].get('preview_min_submit_ms',0.)
    if result['control_settings'].get('preview_submit_offset_ms') or minimum:
        waits = {r['quest_sequence']:r for r in events['preview_submit_wait']}
        proposed = {s for s in targets if s in waits}
        timing.update(submit_waits=sum(press<=s<=release for s in waits),
                      proposals_after_wait=len(proposed),
                      cancelled_waits=sum(press<=r['quest_sequence']<=release for r in events['preview_submit_cancelled']),
                      proposals_from_tick_ms=percentiles((targets[s]-waits[s]['tick_ns'])/1e6 for s in proposed))
    if minimum:
        intervals = [(row['host_monotonic_ns']-row['stages']['spacing_previous_ns'])/1e6 for row in window
                     if 'spacing_previous_ns' in row.get('stages',{})]
        timing.update(spacing_checked=len(intervals),spacing_minimum_observed_ms=min(intervals,default=None),
                      spacing_violations=sum(interval<minimum for interval in intervals))
    return timing,targets,source


def verify_raw_capture(path, frames, decoded, decoded_count):
    from quest_world_stream_ab import body_digest

    capture = path/'quest_frames.jsonl'
    recorded = list(read_rows(capture))
    expected_ids = [row['sequence'] for row in frames]
    if (expected_ids!=[row['sequence'] for row in recorded]
            or len(recorded)!=decoded_count or set(expected_ids)!=decoded.keys()):
        raise ValueError(f'{path}: missing, repeated or unexpected raw and decoded replay frames')
    expected = body_digest(row['frame'] for row in frames)
    actual = body_digest(row['frame'] for row in recorded)
    if expected!=actual:
        raise ValueError(f'{path}: captured Quest payload differs from the archived source')
    for row in recorded:
        parsed = decoded[row['sequence']]
        if (parsed['received_ns']!=row['received_ns']
                or parsed['reader_received_ns']!=row['reader_received_ns']
                or parsed['quest_sample_s']!=row['frame']['device_ms']/1000):
            raise ValueError(f'{path}: raw Quest frame clocks differ from the decoded event at {row["sequence"]}')
    return dict(frames=len(recorded),path=capture.name,browser_payload_sha256=actual,
                first_sequence=expected_ids[0],last_sequence=expected_ids[-1])


def control_cadence(events, start, end):
    ticks = [r for r in events.get('control_tick', ()) if start <= r['tick_ns'] <= end]
    gaps = [(b['tick_ns']-a['tick_ns'])/1e6 for a,b in zip(ticks,ticks[1:])]
    period_ms = CONTROL_PERIOD_S*1000
    return dict(window_control_tick_intervals_ms=percentiles(gaps),
                window_control_tick_jitter_ms=percentiles(abs(gap-period_ms) for gap in gaps),
                window_control_grid_drift_ms=sum(gap-period_ms for gap in gaps),
                window_control_cadence_rebases=sum(start <= r['tick_ns'] <= end
                                                    for r in events.get('control_cadence_rebased', ())))


def paired_timing(arms):
    (timing_left,left,source_left),(timing_right,right,source_right) = arms['can1'],arms['can0']
    common = left.keys() & right.keys()
    shared_input = source_left.keys() & source_right.keys()
    if not shared_input or any(source_left[s]['received_ns']!=source_right[s]['received_ns'] for s in shared_input):
        raise RuntimeError('left and right readers did not receive the same replay epoch')
    return dict(shared_input_frames=len(shared_input),same_sequence_proposals=len(common),
                both_windows_covered=timing_left['window_covered'] and timing_right['window_covered'],
                absolute_same_sequence_proposal_skew_ms=percentiles(abs(left[s]-right[s])/1e6 for s in common))


def compare_paired_run(folder, report, variants=('ik3','right-ik2')):
    pairs = {}
    release = {c['press']:c['release'] for c in report['clips']}
    for row in report['rounds']:
        key = (row['press'],row['repeat'],row['variant'])
        pairs.setdefault(key,{})[row['arm']] = measured_scope(folder/row['folder'],row['press'],release[row['press']])
    records = []
    for press,repeat in sorted({(p,r) for p,r,_ in pairs}):
        base,trial = (pairs[press,repeat,v] for v in variants)
        delta = {}
        for arm in ('can1','can0'):
            a,b = base[arm][0],trial[arm][0]
            delta[arm] = dict(input_to_proposal_p95_ms=b['input_to_proposal_ms']['p95']-a['input_to_proposal_ms']['p95'],
                              window_pause_count_delta=b['window_pauses_over_40_ms']-a['window_pauses_over_40_ms'],
                              baseline_window_end_gap_ms=a.get('window_end_gap_ms'),
                              trial_window_end_gap_ms=b.get('window_end_gap_ms'),
                              baseline_interruptions=a.get('window_follow_interruptions',[]),
                              trial_interruptions=b.get('window_follow_interruptions',[]))
            if variants == ('relative-clock','absolute-clock'):
                for key in ('window_control_tick_jitter_ms','window_proposal_intervals_ms'):
                    baseline, candidate = a.get(key), b.get(key)
                    if baseline is not None and candidate is not None:
                        delta[arm][key+'_p95_delta'] = round(candidate['p95']-baseline['p95'],3)
                delta[arm]['control_grid_drift_ms_delta'] = round(
                    b['window_control_grid_drift_ms']-a['window_control_grid_drift_ms'],3)
        a,b = paired_timing(base),paired_timing(trial)
        records.append(dict(press=press,repeat=repeat,
                            comparable=a['both_windows_covered'] and b['both_windows_covered'],
                            baseline=a,trial=b,arms=delta))
    usable = [r for r in records if r['comparable']]
    delta = {arm:round(median(r['arms'][arm]['input_to_proposal_p95_ms'] for r in usable),3)
             for arm in ('can1','can0')} if usable else {}
    return dict(sense='Trial minus baseline; incomplete grip windows excluded from aggregate.',
                comparisons=records,usable_pairs=len(usable),median_input_to_proposal_p95_delta_ms=delta)


def compare_phase_run(report, baseline_variant='phase0'):
    groups = {}
    for trial in report['rounds']:
        key = trial['arm'],trial['press'],trial['repeat']
        groups.setdefault(key,{})[trial['variant']] = trial['diagnostics']
    result = []
    for (arm,press,repeat),variants in sorted(groups.items()):
        if baseline_variant not in variants:
            continue
        baseline = variants[baseline_variant]
        for candidate,trial in sorted(variants.items()):
            if candidate==baseline_variant:
                continue
            gaps = [d.get('window_proposal_intervals_ms',d['milliseconds']['same_anchor_target_interval_ms'])
                    for d in (baseline,trial)]
            widths = [d.get('window_proposal_interval_width_ms') for d in (baseline,trial)]
            result.append(dict(arm=arm,press=press,repeat=repeat,candidate=candidate,
                               comparable=baseline['window_covered'] and trial['window_covered'],
                               input_to_proposal_p95_delta_ms=round(trial['input_to_proposal_ms']['p95']-
                                                                   baseline['input_to_proposal_ms']['p95'],3),
                               proposal_interval_p95_delta_ms=round(gaps[1]['p95']-gaps[0]['p95'],3) if all(gaps) else None,
                               window_interval_width_delta_ms=round(widths[1]-widths[0],3) if None not in widths else None,
                               pause_count_delta=trial.get('window_pauses_over_40_ms',trial['pauses_over_40_ms'])-
                                                 baseline.get('window_pauses_over_40_ms',baseline['pauses_over_40_ms']),
                               expiry_count_delta=trial['window_expiries']-baseline['window_expiries']))
    return dict(completed=report.get('completed',False),comparisons=result,
                comparable_pairs=sum(row['comparable'] for row in result))


def run(args):
    if (STATE/'stop_live').exists():
        raise RuntimeError('operator STOP is set')
    audit_comparison = args.compare in ('audit-buffering','queued-audit')
    if audit_comparison and args.fixed_audit_mode is not None:
        raise ValueError('choose either an audit comparison or a fixed audit mode')
    if args.bimanual_window:
        if args.clip or args.compare not in ('ik-iterations','submit-phase','feedback-lead-reserve','control-cadence',
                                            'audit-buffering','queued-audit','planner-cache','adjacent-clearance',
                                            'worker-affinity','task-ramp','clearance-reuse','hold-clearance',
                                            'device-clearance','world-stream'):
            raise ValueError('choose a supported paired comparison for a bimanual window')
        clips = []
        for window in args.bimanual_window:
            press,release = map(int,window.split(':'))
            if release<=press:
                raise ValueError('paired windows must have a positive sequence span')
            clips.append(dict(press=press,release=release))
    else:
        labels = json.loads(args.clips.read_text())
        clips = [r for r in labels if (not args.clip or f'{r["arm"]}:{r["press"]}' in args.clip)]
        if not clips or any(r['arm'] not in CHANNELS for r in clips):
            raise ValueError('no matching valid clips')
    if args.repeats<1:
        raise ValueError('repeats must be positive')
    if args.compare=='world-stream' and args.world_stream_transport is not None:
        raise ValueError('choose either the world-stream comparison or a fixed Quest transport')
    affinity = None
    if args.compare=='worker-affinity':
        if not args.bimanual_window:
            raise ValueError('worker-affinity requires a bimanual window')
        affinity = worker_cpu_sets(args.worker_cpus,os.sched_getaffinity(0))
    elif args.worker_cpus:
        raise ValueError('--worker-cpus requires --compare worker-affinity')
    arms_dir = args.output.resolve()
    arms_dir.mkdir(parents=True,exist_ok=False)
    cases = list(windows(capture_frames(args.session.resolve()),clips,args.pre_roll_s))
    report = dict(session=str(args.session.resolve()),clips=clips,pre_roll_s=args.pre_roll_s,rounds=[],completed=False)
    if args.world_stream_transport:
        report['world_stream_transport'] = args.world_stream_transport
    if args.fixed_audit_mode:
        report['fixed_audit_mode'] = args.fixed_audit_mode
    if args.record_raw:
        report['capture_quest_frames'] = True
    if args.bimanual_window:
        report['paired'] = []
    with (STATE/'single_arm_executor.motion.lock').open('a') as lock:
        fcntl.flock(lock,fcntl.LOCK_EX|fcntl.LOCK_NB)
        for repeat in range(1,args.repeats+1):
            for clip,frames in cases:
                channels = CHANNELS if args.bimanual_window else (clip['arm'],)
                variants = configurations(args.compare,channels,args.phase_ms)
                shift = (repeat-1)%len(variants)
                for variant,budgets,cache,phase_ms,spacing_ms in (*variants[shift:],*variants[:shift]):
                    if (STATE/'stop_live').exists():
                        raise RuntimeError('operator STOP is set')
                    paths = {c:arms_dir/f'{repeat:02d}_{c}_{clip["press"]}_{variant}' for c in channels}
                    reserve_channels = channels if (variant=='lead-reserve' or args.compare in
                                                    ('control-cadence','audit-buffering','queued-audit','planner-cache','adjacent-clearance',
                                                     'worker-affinity','task-ramp','clearance-reuse','hold-clearance',
                                                     'world-stream')) else ()
                    absolute_cadence = variant=='absolute-clock'
                    audit_mode = args.fixed_audit_mode
                    if audit_comparison:
                        audit_mode = variant.removesuffix('-audit')
                    elif audit_mode is None and args.compare in ('planner-cache','adjacent-clearance','worker-affinity',
                                                                  'task-ramp','clearance-reuse','hold-clearance',
                                                                  'world-stream'):
                        audit_mode = 'line'
                    assigned_cpus = affinity if variant=='separate-cpus' else ({} if affinity else None)
                    transport = args.world_stream_transport
                    if args.compare=='world-stream':
                        transport = variant.removeprefix('world-')
                    try:
                        observed_cpus = replay_workers(frames,paths,budgets,cache,phase_ms,spacing_ms,reserve_channels,
                                                       absolute_cadence=absolute_cadence,audit_mode=audit_mode,
                                                       adjacent_clearance=variant in ('certified-geometry','reused-clearance'),
                                                       affinity=assigned_cpus,task_ramp=variant=='task-ramp-25',
                                                       clearance_reuse=variant in ('reused-clearance','hold-clearance'),
                                                       device_clearance=(variant=='device-certified')
                                                       if args.compare=='device-clearance' else None,
                                                       world_threaded=None if transport is None else transport=='threaded',
                                                       record_raw=args.record_raw)
                        arms = {c:measured_scope(p,clip['press'],clip['release']) for c,p in paths.items()}
                        if args.record_raw:
                            for channel,(diagnostics,_,decoded) in arms.items():
                                diagnostics['raw_capture_verified'] = verify_raw_capture(
                                    paths[channel],frames,decoded,diagnostics['quest_samples'])
                    except (OSError,RuntimeError,ValueError,subprocess.SubprocessError) as error:
                        report['failed_round'] = dict(press=clip['press'],repeat=repeat,variant=variant,
                                                      folders={c:p.name for c,p in paths.items()},error=str(error))
                        document(arms_dir/'result.json',report)
                        raise
                    if args.bimanual_window:
                        report['paired'].append(dict(press=clip['press'],release=clip['release'],repeat=repeat,
                                                     variant=variant,**paired_timing(arms)))
                    for channel,path in paths.items():
                        report['rounds'].append(dict(arm=channel,press=clip['press'],repeat=repeat,variant=variant,
                                                    iterations=budgets[channel],phase_ms=phase_ms,spacing_ms=spacing_ms,
                                                    feedback_lead_reserve=channel in reserve_channels,
                                                    absolute_cadence=absolute_cadence,
                                                    **({'audit_mode':audit_mode} if audit_mode else {}),
                                                    **({'world_stream_transport':transport} if transport else {}),
                                                    **({'worker_cpus':observed_cpus[channel]} if observed_cpus else {}),
                                                    folder=path.name,diagnostics=arms[channel][0]))
                    document(arms_dir/'result.json',report)
    report['completed'] = True
    document(arms_dir/'result.json',report)
    if args.bimanual_window:
        variants = ('phase0',f'phase{args.phase_ms:g}') if args.compare=='submit-phase' else ('ik3','right-ik2')
        if args.compare=='feedback-lead-reserve':
            variants = ('lead0','lead-reserve')
        if args.compare=='control-cadence':
            variants = ('relative-clock','absolute-clock')
        if args.compare=='audit-buffering':
            variants = ('line-audit','buffered-audit')
        if args.compare=='queued-audit':
            variants = ('line-audit','queued-audit')
        if args.compare=='planner-cache':
            variants = ('fresh-geometry','cached-geometry')
        if args.compare=='adjacent-clearance':
            variants = ('fresh-geometry','certified-geometry')
        if args.compare=='device-clearance':
            variants = ('device-mesh','device-certified')
        if args.compare=='clearance-reuse':
            variants = ('certified-geometry','reused-clearance')
        if args.compare=='hold-clearance':
            variants = ('full-geometry','hold-clearance')
        if args.compare=='worker-affinity':
            variants = ('shared-cpus','separate-cpus')
        if args.compare=='task-ramp':
            variants = ('joint-ramp','task-ramp-25')
        if args.compare=='world-stream':
            variants = ('world-threaded','world-event-loop')
        document(arms_dir/'comparison.json',compare_paired_run(arms_dir,report,variants))
    elif args.compare=='feedback-lead-reserve':
        document(arms_dir/'comparison.json',compare_phase_run(report,'lead0'))
    elif args.compare=='control-cadence':
        document(arms_dir/'comparison.json',compare_phase_run(report,'relative-clock'))
    elif args.compare in ('audit-buffering','queued-audit'):
        document(arms_dir/'comparison.json',compare_phase_run(report,'line-audit'))
    elif args.compare in ('planner-cache','adjacent-clearance'):
        document(arms_dir/'comparison.json',compare_phase_run(report,'fresh-geometry'))
    elif args.compare=='device-clearance':
        document(arms_dir/'comparison.json',compare_phase_run(report,'device-mesh'))
    elif args.compare=='clearance-reuse':
        document(arms_dir/'comparison.json',compare_phase_run(report,'certified-geometry'))
    elif args.compare=='hold-clearance':
        document(arms_dir/'comparison.json',compare_phase_run(report,'full-geometry'))
    elif args.compare=='task-ramp':
        document(arms_dir/'comparison.json',compare_phase_run(report,'joint-ramp'))
    elif args.compare=='world-stream':
        document(arms_dir/'comparison.json',compare_phase_run(report,'world-threaded'))
    elif args.compare in ('submit-phase','submission-spacing'):
        document(arms_dir/'comparison.json',compare_phase_run(report))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('session',type=Path)
    source = parser.add_mutually_exclusive_group(required=True)
    source.add_argument('--clips',type=Path)
    source.add_argument('--bimanual-window',action='append',metavar='FIRST:LAST',help='both hands active in this sequence interval')
    parser.add_argument('--clip',action='append',metavar='CAN:PRESS_SEQUENCE')
    parser.add_argument('--output',type=Path,required=True)
    parser.add_argument('--repeats',type=int,default=1)
    parser.add_argument('--pre-roll-s',type=float,default=.6,help='replay context before the scored window')
    parser.add_argument('--phase-ms',type=float,default=10.,help='candidate offset for the submit-phase comparison')
    parser.add_argument('--compare',choices=('ik-iterations','collision-cache','submit-phase','submission-spacing',
                                             'feedback-lead-reserve','control-cadence','audit-buffering','planner-cache',
                                             'adjacent-clearance','worker-affinity','queued-audit','task-ramp',
                                             'clearance-reuse','hold-clearance','device-clearance','world-stream'),
                        default='ik-iterations')
    parser.add_argument('--worker-cpus',action='append',default=[],metavar='CAN:CPU[,CPU]',
                        help='specify a distinct CPU list for each arm in the worker-affinity comparison')
    parser.add_argument('--world-stream-transport',choices=('threaded','event-loop'),
                        help='use the same real loopback Quest transport for both comparison arms')
    parser.add_argument('--fixed-audit-mode',choices=('line','buffered','queued'),
                        help='use the same audit mode for every variant of a non-audit comparison')
    parser.add_argument('--record-raw',action='store_true',
                        help='record the raw Quest frame stream in both zero-motion variants')
    args = parser.parse_args()
    if not .6 <= args.pre_roll_s <= 60:
        parser.error('--pre-roll-s must be between 0.6 and 60 seconds')
    if not 0 < args.phase_ms < 20:
        parser.error('--phase-ms must be between 0 and 20 ms')
    try:
        run(args)
    except (OSError,RuntimeError,ValueError,subprocess.SubprocessError) as error:
        parser.exit(2,f'{error}\n')


if __name__=='__main__':
    main()
