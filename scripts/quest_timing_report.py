#!/usr/bin/env python3
"""Join Quest input, NERO control, SDK submission and feedback on host monotonic time."""

import argparse
from collections import Counter, defaultdict
import json
from pathlib import Path

import numpy as np


def read_rows(path):
    with path.open() as stream:
        for line in stream:
            yield json.loads(line)


def percentiles(values):
    data = list(values)
    if not data:
        return None
    return {name: round(float(value), 3) for name, value in
            zip(('p50', 'p95', 'p99', 'max'), np.percentile(data, [50, 95, 99, 100]))}


def intervals_ms(stamps):
    return np.diff(np.array(list(stamps), dtype=np.int64)) / 1e6


def analyze(folder, raw_path):
    events = defaultdict(list)
    for row in read_rows(folder/'events.jsonl'):
        key = row['event']
        if key not in ('sent_frame', 'gripper_target', 'proposed_gripper_target', 'target'):
            events[key].append(row)
    source = events['quest_input']
    feedback = events['feedback']
    submitted = events['arm_command']
    targets = submitted or events['proposed_target']
    time_field = 'sent_ns' if submitted else 'host_monotonic_ns'
    source_by_sequence = {row['sequence']: row for row in source}
    # Intentional release and reanchor are counted through separate state events.
    gaps = [(a[time_field], b[time_field], (b[time_field]-a[time_field])/1e6)
            for a, b in zip(targets, targets[1:]) if a['anchor_sequence'] == b['anchor_sequence']]
    feedback_stamps = sorted({r['measured_ns'] for r in feedback})
    feedback_gaps = intervals_ms(feedback_stamps)
    samples = {}
    for name, rows, key in (
        ('xr_interval_ms', source, 'xr_frame_interval_s'),
        ('host_input_interval_ms', source, 'host_frame_interval_s'),
        ('control_dt_while_planning_ms', targets, 'loop_dt_s'),
        ('ik_and_waypoint_checks_ms', targets, 'planning_s'),
        ('move_j_submit_ms', submitted, 'can_submit_s'),
        ('host_input_to_move_j_ms', submitted, 'input_to_commit_s'),
        ('feedback_age_ms', feedback, 'SDK_joint_age_s'),
        ('expired_control_cycle_ms', events['waypoint_expired'], 'planning_cycle_s'),
    ):
        samples[name] = percentiles(row[key]*1000 for row in rows if row.get(key) is not None)
    samples['control_tick_interval_ms'] = percentiles(intervals_ms(r['tick_ns'] for r in events['control_tick']))
    samples['observed_feedback_interval_ms'] = percentiles(feedback_gaps)
    samples['same_anchor_target_interval_ms'] = percentiles(g[2] for g in gaps)
    samples['hub_to_arm_input_audit_ms'] = percentiles((r['host_monotonic_ns']-r['received_ns'])/1e6 for r in source)
    samples['hub_to_arm_stream_read_ms'] = percentiles((r['reader_received_ns']-r['received_ns'])/1e6
                                                      for r in source if r.get('reader_received_ns') is not None)
    for name,start,end in (('feedback_recheck_ms','feedback_start_ns','input_recheck_start_ns'),
                           ('input_recheck_ms','input_recheck_start_ns','geometry_recheck_start_ns'),
                           ('geometry_recheck_ms','geometry_recheck_start_ns','expiration_check_ns'),
                           ('final_fault_check_ms','expiration_check_ns','final_fault_check_ns')):
        records = (r.get('stages',{}) for r in (*targets,*events['waypoint_expired']))
        samples[name] = percentiles((s[end]-s[start])/1e6 for s in records if start in s and end in s)
    state_events = ('quest_input_paused', 'quest_input_resumed', 'follow_interrupted', 'waypoint_expired',
                    'waypoint_shortened_for_feedback', 'arm_first_frame_cancelled', 'CAN_feedback_paused', 'CAN_feedback_latched',
                    'target_blocked', 'target_reachable', 'clutch_released', 'motion_inhibited', 'fault')
    tail = sorted(gaps, key=lambda g: g[2], reverse=True)[:5]
    result = dict(channel=folder.name, target_kind='move_j_submit' if submitted else 'planned_target',
                  quest_samples=len(source), targets=len(targets), feedback_samples=len(feedback_stamps),
                  milliseconds=samples, same_anchor_intervals=len(gaps),
                  pauses_over_40_ms=sum(g[2]>40 for g in gaps), pauses_over_100_ms=sum(g[2]>100 for g in gaps),
                  longest_same_anchor_gaps=tail,
                  feedback_intervals_over_100_ms=int(np.count_nonzero(feedback_gaps>100)),
                  states={key:len(events[key]) for key in state_events},
                  hold_reasons=Counter(row.get('reason') for row in events['position_hold']),
                  expiry_events=events['waypoint_expired'], fault_events=events['fault'])
    if raw_path is not None:
        result['raw_capture'] = summarize_raw(read_rows(raw_path), submitted)
    return result, (source, source_by_sequence, targets, feedback, events, time_field)


def summarize_raw(frames, submitted):
    """Bound callback latency using the host challenge and the return packet."""
    bounds, points, last_buttons = {}, {}, {}
    edges, tracking_losses = Counter(), Counter()
    count = 0
    for row in frames:
        count += 1
        frame = row['frame']
        for side in ('left', 'right'):
            hand = frame['hands'].get(side)
            previous = last_buttons.pop(side, None)
            if hand is None:
                if previous is not None:
                    tracking_losses[side] += 1
                continue
            current = (hand['primary'], hand['secondary'])
            if previous is not None:
                for key, was, now in zip(('primary', 'secondary'), previous, current):
                    if now != was:
                        action = 'press' if now else 'release'
                        edges[f'{side}_{key}_{action}'] += 1
            last_buttons[side] = current
        if not frame.get('transport_ack_valid') or not all(key in frame for key in
                ('websocket_received_ns', 'ack_client_ms', 'send_ms', 'callback_ms')):
            continue
        # Bound drift by intersecting nearby samples only.
        epoch = (frame.get('connection_epoch'), frame['generation'], frame['websocket_received_ns']//1_000_000_000)
        received_ms = frame['websocket_received_ns']/1e6
        lo = int(frame['ack'])/1e6-frame['ack_client_ms']
        hi = received_ms-frame['send_ms']
        if lo > hi:
            continue
        points[row['sequence']] = (epoch, frame['callback_ms'], received_ms)
        if epoch in bounds:
            old_lo, old_hi = bounds[epoch]
            lo, hi = max(lo,old_lo), min(hi,old_hi)
        bounds[epoch] = (lo,hi)

    def latency_limits(point, endpoint_ms):
        epoch, callback_ms, _ = point
        lo, hi = bounds[epoch]
        if lo <= hi:
            return max(0.,endpoint_ms-callback_ms-hi), max(0.,endpoint_ms-callback_ms-lo)
        return None

    def band(rows):
        return dict(samples=len(rows), lower=percentiles(a for a,_ in rows), upper=percentiles(b for _,b in rows))

    host = [v for p in points.values() if (v := latency_limits(p,p[2])) is not None]
    commit = [v for r in submitted if (p := points.get(r['quest_sequence'])) is not None
              and (v := latency_limits(p,r['sent_ns']/1e6)) is not None]
    return dict(frames=count, button_edges=edges, tracking_losses=tracking_losses,
                callback_to_host_arrival_ms=band(host), callback_to_move_j_ms=band(commit),
                clock_windows_consistent=sum(lo<=hi for lo,hi in bounds.values()), clock_windows=len(bounds))


def concurrent_input_timing(series_by_arm):
    """Restrict cross-arm timing to frames actually tracked and gripped on both sides."""
    rows,_,left_targets,_,_,left_clock = series_by_arm['can1']
    _,right_source,right_targets,_,_,right_clock = series_by_arm['can0']
    left = {r['quest_sequence']:r[left_clock] for r in left_targets}
    right = {r['quest_sequence']:r[right_clock] for r in right_targets}
    windows = []
    active = []
    for row in rows:
        sequence = row['sequence']
        buttons = row['buttons']
        matched = right_source.get(sequence)
        gripped = (buttons.get('X') and buttons.get('A') and not buttons.get('Y') and not buttons.get('B')
                   and {'l','r','head'}<=row['transforms'].keys())
        if not (matched and matched['received_ns']==row['received_ns'] and gripped):
            if active:
                windows.append(active)
                active = []
            continue
        if active and (sequence!=active[-1]['sequence']+1 or not 0<row['received_ns']-active[-1]['received_ns']<=50_000_000
                       or row.get('input_generation')!=active[-1].get('input_generation')):
            windows.append(active)
            active = []
        active.append(row)
    if active:
        windows.append(active)
    result = []
    skew = []
    for window in windows:
        sequences = {r['sequence'] for r in window}
        common = sequences & left.keys() & right.keys()
        matched_skew = [abs(right[s]-left[s])/1e6 for s in common]
        skew.extend(matched_skew)
        result.append(dict(first=window[0]['sequence'],last=window[-1]['sequence'],input_frames=len(window),
                           span_ms=(window[-1]['received_ns']-window[0]['received_ns'])/1e6,
                           left_targets=len(sequences & left.keys()),right_targets=len(sequences & right.keys()),
                           same_sequence_targets=len(common),absolute_same_sequence_skew_ms=percentiles(matched_skew)))
    return dict(target_kind={'can1':left_clock,'can0':right_clock},windows=result,
                same_sequence_targets=len(skew),absolute_same_sequence_skew_ms=percentiles(skew))


def render(series_by_name, path, focus, window_s):
    import matplotlib.pyplot as plt

    fig, axes = plt.subplots(3,len(series_by_name),figsize=(7*len(series_by_name),8),squeeze=False,
                             sharex=True,layout='constrained')
    for col,(channel,series) in enumerate(series_by_name.items()):
        source,lookup,targets,feedback,events,time_field = series
        timing,delays,motion = axes[:,col]
        timing.set_title(channel)
        def relative(ns):
            return (ns-focus)/1e9

        def selected(rows,key):
            return [r for r in rows if abs(relative(r[key]))<=window_s]

        def dots(axis,rows,clock,key,label):
            rows = [r for r in rows if r.get(key) is not None]
            if rows:
                axis.plot([relative(r[clock]) for r in rows],[r[key]*1000 for r in rows],'.-',
                          label=label,markersize=2,linewidth=.75)

        active_source = selected(source,'received_ns')
        active_targets = selected(targets,time_field)
        active_feedback = selected(feedback,'measured_ns')
        dots(timing,active_source,'received_ns','xr_frame_interval_s','Quest interval')
        dots(timing,active_source,'received_ns','host_frame_interval_s','Host receipt interval')
        target_label = 'MOVE_J submit' if time_field=='sent_ns' else 'Preview target'
        for rows,clock,name in ((active_targets,time_field,target_label+' interval'),
                                (active_feedback,'measured_ns','Observed feedback interval')):
            stamps = sorted({r[clock] for r in rows})
            timing.plot([relative(s) for s in stamps[1:]],intervals_ms(stamps),'.-',label=name,linewidth=.75)
        dots(delays,active_targets,time_field,'input_to_commit_s','Receipt to MOVE_J')
        dots(delays,active_targets,time_field,'planning_s','IK + checks')
        dots(delays,active_targets,time_field,'can_submit_s','MOVE_J call')
        dots(delays,active_feedback,'measured_ns','SDK_joint_age_s','Feedback age')
        if active_source:
            delays.plot([relative(r['received_ns']) for r in active_source],
                        [(r['host_monotonic_ns']-r['received_ns'])/1e6 for r in active_source],
                        '.-',label='Hub to arm input audit',markersize=2,linewidth=.75)
        expires = selected(events['waypoint_expired'],'host_monotonic_ns')
        dots(delays,expires,'host_monotonic_ns','planning_cycle_s','Expired cycle')
        geometry = [r['stages'] for r in (*active_targets,*expires)
                    if {'geometry_recheck_start_ns','expiration_check_ns'} <= r.get('stages',{}).keys()]
        if geometry:
            delays.plot([relative(s['expiration_check_ns']) for s in geometry],
                        [(s['expiration_check_ns']-s['geometry_recheck_start_ns'])/1e6 for s in geometry],
                        '.-',label='Geometry recheck',markersize=2,linewidth=.75)
        if active_feedback:
            stacks = [(active_targets,'ideal_tcp',time_field,'Mapped hand'),(active_targets,'tcp',time_field,target_label),
                      (active_feedback,'tcp','measured_ns','Measured TCP')]
            xyz = np.array([r['tcp'] for r in active_feedback])[:,:3,3]
            dim = int(np.argmax(np.ptp(xyz,axis=0)))
            for rows,key,clock,label in stacks:
                samples = [r for r in rows if key in r]
                if not samples:
                    continue
                stamps = [lookup.get(r.get('quest_sequence'),{}).get('received_ns',r[clock]) if key=='ideal_tcp'
                          else r[clock] for r in samples]
                motion.plot([relative(t) for t in stamps],[(r[key][dim][3]-xyz[0,dim])*1000 for r in samples],
                            '.-',label=label,markersize=2,linewidth=.8)
            motion.set_ylabel(f'Base {"XYZ"[dim]} (mm)')
        timing.set_ylabel('Interval (ms)')
        delays.set_ylabel('Duration (ms)')
        motion.set_xlabel('Host time relative to event (s)')
        for axis in (timing,delays,motion):
            axis.axvline(0.,color='0.45',linestyle=':',linewidth=1)
            axis.set_xlim(-window_s,window_s)
            axis.grid(alpha=.2)
            handles,labels = axis.get_legend_handles_labels()
            if handles:
                axis.legend(handles,labels,loc='upper left',fontsize=8,ncol=2)
    fig.savefig(path,dpi=140)
    plt.close(fig)


def render_experiment(source, output):
    import matplotlib.pyplot as plt

    clips = defaultdict(list)
    for result in json.loads((source/'results.json').read_text()):
        clips[(result['arm'],result.get('clip_id',result['press']))].append(result)
    for index, variants in enumerate(clips.values(),1):
        fig, axes = plt.subplots(3,1,figsize=(8,7),sharex=True,layout='constrained')
        for case in variants:
            rows = list(read_rows(source/case['log']))
            if not rows:
                continue
            t = np.array([r['elapsed_s'] for r in rows])
            xyz = np.array([r['tcp'] for r in rows])[:,:3,3]*1000
            ideal = np.array([r['ideal_tcp'] for r in rows])[:,:3,3]*1000
            dim = int(np.argmax(np.ptp(ideal,axis=0)))
            if not axes[0].lines:
                axes[0].plot(t,ideal[:,dim]-ideal[0,dim],'--',color='0.45',label='Mapped hand')
            axes[0].plot(t,xyz[:,dim]-ideal[0,dim],label=case['candidate'])
            axes[1].plot(t,[r['pos_error_mm'] for r in rows])
            axes[2].plot(t,[r['rot_error_deg'] for r in rows])
            axes[0].set_ylabel(f'Base {"XYZ"[dim]} (mm)')
        first = variants[0]
        axes[0].set_title(f'{first["arm"]} · {first["label"]} · {first["split"]}')
        axes[0].legend(fontsize=9)
        axes[1].set_ylabel('TCP error (mm)')
        axes[2].set_ylabel('Rotation error (deg)')
        axes[2].set_xlabel('Host time since window start (s)')
        for axis in axes:
            axis.grid(alpha=.2)
        fig.savefig(output/f'{index:03d}_{first["arm"]}.png',dpi=140)
        plt.close(fig)


def render_research(source, output):
    import matplotlib.pyplot as plt

    def orientation_change(poses, reference):
        trace = np.einsum('ij,nij->n',reference,poses[:,:3,:3])
        return np.rad2deg(np.arccos(np.clip((trace-1.)/2.,-1.,1.)))

    groups = defaultdict(list)
    manifest = json.loads((source/'result.json').read_text())
    metrics=source/'metrics.json'
    tracking={}
    if metrics.is_file():
        scores = json.loads(metrics.read_text())
        tracking={r['folder']:r['measurement'].get('retimed_input_tracking',{}).get('scheduled_reference')
                  for r in scores['rounds']}
        tracking.update({r['folder']:r['scheduled_reference']
                         for r in scores.get('full_path_input_tracking',{}).get('rounds',[])})
    for trial in manifest['rounds']:
        if not trial.get('return_verified'):
            continue
        rows = [r for r in read_rows(source/trial['folder']/'events.jsonl') if r['event']=='research_waypoint']
        if rows:
            groups[trial['channel']].append((trial,rows))
    for channel, trials in groups.items():
        example = np.array([r['tcp'] for r in trials[0][1]])
        has_rotation = np.max(orientation_change(example,example[0,:3,:3]))>1.
        fig, axes = plt.subplots(4 if has_rotation else 3,1,figsize=(9,10 if has_rotation else 8),
                                 sharex=True,layout='constrained')
        dim = int(np.argmax(np.ptp(example[:,:3,3],axis=0)))
        colors = dict(zip(sorted({trial['candidate'] for trial,_ in trials}),plt.rcParams['axes.prop_cycle'].by_key()['color']))
        labeled = set()
        showed_input = False
        for trial,rows in trials:
            zero = rows[0]['sent_ns']
            key = trial['candidate']
            color = colors[key]
            targets = np.asarray([r['tcp'] for r in rows])
            measured = np.asarray([r['measured_tcp'] for r in rows])
            q = targets[:,dim,3]*1000
            feedback = measured[:,dim,3]*1000
            desired_t = np.array([r['sent_ns']-zero for r in rows])/1e9
            feedback_t = np.array([r['measured_ns']-zero for r in rows])/1e9
            label = key if key not in labeled else None
            labeled.add(key)
            axes[0].plot(desired_t,q-q[0],linestyle='--',color=color,alpha=.45)
            axes[0].plot(feedback_t,feedback-q[0],color=color,alpha=.75,label=label)
            raw = tracking.get(trial['folder'])
            if raw:
                ideal=np.asarray([r['ideal_tcp'] for r in raw])
                ideal_t=np.asarray([r['t_ns']-zero for r in raw])/1e9
                axes[0].plot(ideal_t,ideal[:,dim,3]*1000-q[0],ls=':',color='.2',lw=1.35,
                             label=None if showed_input else '1:1 mapped Quest input')
                showed_input=True
            test = np.array([r['phase']=='test' for r in rows])
            in_view = test & (feedback_t>=0.)
            axes[1].plot(feedback_t[in_view],feedback[in_view]-np.interp(feedback_t[in_view],desired_t,q),
                         color=color,alpha=.75)
            if has_rotation:
                ref_rotation = targets[0,:3,:3]
                axes[2].plot(desired_t,orientation_change(targets,ref_rotation),ls='--',color=color,alpha=.45)
                axes[2].plot(feedback_t,orientation_change(measured,ref_rotation),color=color,alpha=.75)
                if raw:
                    axes[2].plot(ideal_t,orientation_change(ideal,ref_rotation),ls=':',color='.2',lw=1.35)
            for phase,style in ((test,'-'),(~test,'--')):
                times = desired_t[phase]
                axes[-1].plot(times[1:],np.diff(times)*1000,color=color,alpha=.65,ls=style)
        axes[0].set_title(f'{channel} · tested routes and automatic return')
        axes[0].set_ylabel(f'Base {"XYZ"[dim]} (mm)')
        axes[1].set_ylabel('Test-axis error (mm)')
        if has_rotation:
            axes[2].set_ylabel('Orientation change (deg)')
        axes[-1].set_ylabel('MOVE_J interval (ms)\nReturn dashed')
        axes[-1].set_xlabel('Host time from first test submission (s)')
        axes[0].legend(title='Encoder feedback; targets dashed')
        for axis in axes:
            axis.grid(alpha=.2)
        fig.savefig(output/f'{channel}.png',dpi=140)
        plt.close(fig)


def render_research_preview(source, output):
    import matplotlib.pyplot as plt

    manifest = json.loads((source/'result.json').read_text())
    if manifest['execute']:
        raise ValueError('this plot requires a zero-motion research preview')
    batch = json.loads((Path(manifest['batch'])/'batch.json').read_text())
    limit = batch['limits']['joint_deg']
    groups = defaultdict(list)
    for trial in manifest['rounds']:
        events = list(read_rows(source/trial['folder']/'events.jsonl'))
        start = next((r['q_start_rad'] for r in events if r['event']=='research_ready'),None)
        rows = [r for r in events if r['event']=='research_waypoint']
        if start is not None and rows:
            if any(r['sent_ns'] is not None for r in rows):
                raise ValueError('unexpected submission in zero-motion trace')
            groups[trial['channel']].append((trial,rows,start))
    for channel,trials in groups.items():
        fig,axes = plt.subplots(2,1,figsize=(9,6),sharex=True,layout='constrained')
        for trial,rows,start in trials:
            split = np.array([r['phase']=='test' for r in rows])
            timestamps = np.array([r['tick_ns'] for r in rows],dtype=np.int64)
            seconds = (timestamps-timestamps[0])/1e9
            targets = np.asarray([r['q_target'] for r in rows])
            excursion = np.rad2deg(np.max(np.abs(targets-start),axis=1))
            line, = axes[0].plot(seconds[split],excursion[split],label=trial['candidate'])
            axes[0].plot(seconds[~split],excursion[~split],ls='--',color=line.get_color())
            for phase in (split,~split):
                times = seconds[phase]
                axes[1].plot(times[1:],np.diff(times)*1000,color=line.get_color())
        axes[0].axhline(limit,color='black',ls=':',label='Joint excursion limit')
        axes[0].legend(title='Proposed targets, return dashed')
        axes[0].set_title(f'{channel} · 50 Hz zero-motion qualification')
        axes[0].set_ylabel('Largest joint excursion (deg)')
        axes[1].set_ylabel('Preview tick interval (ms)')
        axes[1].set_xlabel('Host time from first preview waypoint (s)')
        for axis in axes:
            axis.grid(alpha=.2)
        fig.savefig(output/f'{channel}.png',dpi=140)
        plt.close(fig)


def render_geometry_screen(source, output):
    import matplotlib.pyplot as plt

    result = json.loads(source.read_text())['results']
    if not result:
        raise ValueError('geometry screen has no clips')
    columns = [[clip for clip in result if clip['channel'] == channel] for channel in ('can1', 'can0')]
    fig, axes = plt.subplots(max(map(len, columns)), 2, figsize=(11.5, 9), squeeze=False,
                             sharey='row', layout='constrained')
    variants = (('current', 'Current reference, original limits', '#4b55ac'),
                ('geometry_only', 'Geometric IK, free timing', '#107259'),
                ('speed_checked', 'Geometric IK, original timing', '#b95922'))
    for column, clips in enumerate(columns):
        for index, axis in enumerate(axes[:, column]):
            if index >= len(clips):
                axis.set_visible(False)
                continue
            clip = clips[index]
            times = [r['elapsed_s'] for r in clip['timeline']]
            for name, label, color in variants:
                axis.plot(times, [r['variants'][name]['position_error_mm'] for r in clip['timeline']],
                          label=label, color=color, lw=1.35)
            bound = clip['raw_minimum_peak_error']['bounds'][-1]
            axis.set_title(f'{clip["clip_id"]}  ·  Peak error ≥ {bound["two_tick_error_at_least_mm"]:.1f} mm'
                           f' at {bound["tcp_speed_mm_s"]:g} mm/s', loc='left', fontsize=10)
            axis.grid(alpha=.18)
    for axis in axes[:, 0]:
        axis.set_ylim(bottom=0)
    handles, labels = next(axis.get_legend_handles_labels() for axis in axes.flat if axis.has_data())
    fig.legend(handles, labels, loc='outside upper center', ncol=3, fontsize=9)
    fig.supylabel('TCP position error (mm)')
    fig.supxlabel('Time from first control tick (s)')
    fig.suptitle('Eight recorded Quest paths · offline IK and speed screen', fontsize=14)
    fig.savefig(output/'geometry_screen.png', dpi=150)
    plt.close(fig)


def render_control_cadence(source, output):
    import matplotlib.pyplot as plt

    cases = defaultdict(list)
    for row in json.loads(source.read_text())['results']:
        cases[row['clip']].append(row)
    groups = [[key for key in cases if key.startswith(side)] for side in ('L','R')]
    count = max(map(len, groups))
    if not count:
        raise ValueError('no labeled control cadence traces')
    fig, axes = plt.subplots(count, 2, figsize=(11.5,8.5), sharey='row', squeeze=False, layout='constrained')
    variants = (('relative-clock','Relative wait','#4b55ac'),('absolute-clock','Absolute schedule','#b95922'))
    for column, group in enumerate(groups):
        for index, axis in enumerate(axes[:,column]):
            if index>=len(group):
                axis.set_visible(False)
                continue
            clip = group[index]
            for i,row in enumerate(cases[clip]):
                for variant,label,color in variants:
                    m = row['variants'][variant]
                    if 'grid_drift_trace_ms' not in m:
                        continue
                    axis.plot(m['tick_time_s'],m['grid_drift_trace_ms'],ls='-' if i==0 else '--',
                              label=label if i==0 else None,color=color,lw=1.35)
            axis.set_title(clip,loc='left')
            axis.grid(alpha=.18)
    legend_axis = next(axis for axis in axes.flat if axis.get_legend_handles_labels()[0])
    legend_axis.legend(loc='upper left',fontsize=9)
    fig.suptitle('Control tick drift on eight recorded Quest paths · zero-motion preview',fontsize=14)
    fig.supylabel('Drift from first tick + n × 20 ms (ms)')
    fig.supxlabel('Time from first source frame in each clip (s) · repeat 2 dashed')
    fig.savefig(output/'control_cadence.png',dpi=150)
    plt.close(fig)


def render_host_pause(source, output):
    import matplotlib.pyplot as plt

    report = json.loads(source.read_text())
    result = report['results']
    variants = report.get('variants') or ('line-audit','buffered-audit')
    stage_labels = {
        'replay_schedule_to_send':'Scheduled → socket send', 'replay_socket_write':'Replay socket write',
        'source_send_to_reader':'Socket send → reader', 'reader_to_audit_entry':'Reader → audit entry',
        'control_tick_to_audit_entry':'Control tick → audit entry', 'audit_lock':'Audit lock',
        'planning_and_waypoint_checks':'IK and waypoint planning',
        'audit_serialize':'Audit serialization', 'audit_write':'Audit write',
    }
    if any(run['audit_mode']=='queued' for run in result):
        stage_labels['audit_enqueue'] = 'Audit enqueue'
    fig, layout = plt.subplots(1,len(variants),figsize=(5.5*len(variants),5),sharey=True,sharex=True,
                               squeeze=False,layout='constrained')
    axes = layout[0]
    end_ms = 40.
    for axis,variant in zip(axes,variants):
        title = variant.replace('-',' ').title()
        runs = [run for run in result if run.get('variant',run['audit_mode']+'-audit')==variant]
        intervals = [run['longest_proposal_interval'] for run in runs if run.get('longest_proposal_interval')]
        if not intervals:
            intervals = [pause for run in runs for pause in run['pauses']]
        longest = max(intervals,key=lambda row:row['ms'],default=None)
        axis.set_yticks(list(range(len(stage_labels))),list(stage_labels.values()))
        if longest is None:
            axis.set_title(f'{title} · no intervals over 40 ms')
            continue
        end_ms = max(end_ms,longest['ms'])
        start,end = longest['start_ns'],longest['end_ns']
        axis.axvspan(0.,longest['ms'],color='.92')
        for channel,offset,color in (('can1',-.11,'#4b55ac'),('can0',.11,'#b95922')):
            stages = longest['overlapping_stages'].get(channel,{})
            for i,stage in enumerate(stage_labels):
                if stage not in stages:
                    continue
                span = stages[stage]
                left = (max(start,span['start_ns'])-start)/1e6
                right = (min(end,span['end_ns'])-start)/1e6
                axis.hlines(i+offset,left,right,color=color,lw=4)
        tag = longest['kind'].replace('_',' ')
        axis.set_title(f'{title} · {longest["channel"]} {tag}\n{longest["ms"]:.2f} ms')
        axis.grid(axis='x',alpha=.2)
    axes[0].set_xlim(-1.,end_ms+1.)
    axes[0].invert_yaxis()
    for label,color in (('can1 · left','#4b55ac'),('can0 · right','#b95922')):
        axes[0].plot([],[],color=color,lw=3,label=label)
    axes[0].legend(loc='lower right',fontsize=8)
    fig.supxlabel('Time from start of observed interval (ms) · longest overlap per stage and arm')
    fig.suptitle('Host timing around the longest candidate intervals · zero motion',fontsize=13)
    fig.savefig(output/'host_pause.png',dpi=150)
    plt.close(fig)


def render_input_retime(source,output):
    import matplotlib.pyplot as plt

    report=json.loads(source.read_text())
    arms=[[row for row in report['full'] if row['arm']==arm] for arm in ('can1','can0')]
    rows=max(map(len,arms))
    if not rows:
        raise ValueError('input retiming report contains no full captured paths')
    figure,axes=plt.subplots(rows,2,figsize=(10.5,8.5),sharey='row',squeeze=False,layout='constrained')
    variants=(('after_planner','Retime planned joints','#4b55ac'),('before_planner','Retime Quest input','#107259'),
              ('before_bounded_planner','Retime Quest input with speed bounds','#b95922'))
    for column,clips in enumerate(arms):
        for index,axis in enumerate(axes[:,column]):
            if index>=len(clips):
                axis.set_visible(False)
                continue
            clip=clips[index]
            for name,label,color in variants:
                values=[r for r in clip['comparisons'] if r[name]['covered_ticks']==r[name]['reference_ticks']]
                axis.plot([r['scale'] for r in values],[r[name]['unscaled_position_rmse_mm'] for r in values],
                          color=color,lw=1.5,label=label)
                passing=[r for r in values if r[name]['complete']]
                axis.scatter([r['scale'] for r in passing],[r[name]['unscaled_position_rmse_mm'] for r in passing],
                             color=color,marker='o',s=18)
            axis.set_title(clip['clip'],loc='left')
            axis.set_xticks(sorted({r['scale'] for r in clip['comparisons']}))
            axis.grid(alpha=.2)
    axes[0,0].legend(loc='upper right',fontsize=8)
    figure.suptitle('Where retiming changes 1:1 tracking · eight complete Quest inputs',fontsize=14)
    figure.supylabel('TCP position RMSE over the captured window (mm)')
    figure.supxlabel('Time scale · dots denote an admissible simulated path')
    figure.savefig(output/'input_retime.png',dpi=150)
    plt.close(figure)


def render_joint_retime(source,output):
    import matplotlib.pyplot as plt

    report = json.loads(source.read_text())
    clips = report['clips']
    if not clips:
        raise ValueError('joint retiming report contains no paths')
    figure,axes = plt.subplots(2,len(clips),figsize=(11,6),sharex=True,squeeze=False,layout='constrained')
    methods = [('uniform','Uniform','#687585'),('constrained','Speed and acceleration constrained','#b95922'),
               ('matched-jerk','Matched to baseline jerk','#107259')]
    for column,clip in enumerate(clips):
        progress,speed = axes[:,column]
        progress.set_title(f'{clip["clip"]} · {clip["original_duration_s"]:.2f} s Quest recording',loc='left')
        for name,label,color in methods:
            entry = clip['variants'][name]
            trace = json.loads((source.parent/entry['trace']).read_text())
            elapsed = np.asarray(trace['time_s'])
            phase = np.asarray(trace['phase_s'])
            tcp = np.asarray(trace['tcp_xyz_m'])
            tcp_speed = np.linalg.norm(np.gradient(tcp,elapsed,axis=0),axis=1)*1000
            progress.plot(elapsed,100*(phase-phase[0])/(phase[-1]-phase[0]),
                          lw=1.6,color=color,label=label)
            speed.plot(elapsed,tcp_speed,lw=1.1,color=color,alpha=.85)
        for axis in (progress,speed):
            axis.grid(alpha=.23)
            axis.set_xlim(left=0.)
        speed.set_xlabel('Scheduled playback time (s)')
    axes[0,0].set_ylabel('Recorded motion phase (%)')
    axes[1,0].set_ylabel('Planned TCP speed (mm/s)')
    axes[0,0].legend(loc='lower right',fontsize=8)
    figure.suptitle('One joint path per clip, three playback clocks · 50 Hz offline plans',fontsize=14)
    figure.savefig(output/'joint_retime.png',dpi=150)
    plt.close(figure)


def render_rebased_path(source,output):
    import matplotlib.pyplot as plt

    timed = json.loads(source.read_text())
    rebased = json.loads((Path(timed['source'])/'results.json').read_text())
    original = json.loads((Path(rebased['source'])/'results.json').read_text())
    previous = next(clip for clip in original['clips'] if clip['id']==timed['clip'])
    clip = next(clip for clip in rebased['clips'] if clip['clip']==timed['clip'])
    candidate = next(item for item in clip['fits'] if item['trace']==timed['trace'])
    phase = previous['raw_phase_s']
    current = previous['results'][0]['metrics']
    fit = candidate['fit_errors']

    fig,axes = plt.subplots(1,3,figsize=(13,4),layout='constrained')
    for axis,key,label in zip(axes[:2],('position_error_mm','rotation_error_deg'),
                              ('TCP position error (mm)','Wrist angle error (deg)')):
        axis.plot(phase,current[key],color='#687585',label='Original HOLD fit')
        axis.plot(phase,fit[key],color='#107259',label='Rebased fit')
        axis.set(xlabel='Original Quest time (s)',ylabel=label)
        axis.grid(alpha=.2)
    axes[0].legend(fontsize=8)
    axes[1].sharex(axes[0])
    directions = ('down','horizontal','up')
    indexes = np.arange(len(directions))
    limits = [timed['mesh_reserved_limit_mm'][direction] for direction in directions]
    values = [timed['mesh_bound_mm'][direction] for direction in directions]
    axes[2].barh(indexes,limits,color='#dbe4ec',height=.63,
                 label=f'Site clearance less {rebased["reserve_mm"]:g} mm reserve')
    bars = axes[2].barh(indexes,values,color='#107259',height=.34,label='Mesh displacement bound')
    axes[2].bar_label(bars,fmt='%.1f',padding=3,fontsize=8)
    axes[2].set(xlabel='Displacement from original HOLD (mm)',yticks=indexes,yticklabels=directions)
    axes[2].legend(fontsize=7,loc='lower right')
    fig.suptitle(f'{timed["clip"]} · whole 1:1 Quest input with a different clutch start',fontsize=14)
    fig.savefig(output/'rebased_path.png',dpi=145)
    plt.close(fig)


def render_bimanual_preview(source, output):
    import matplotlib.pyplot as plt

    report = json.loads((source/'result.json').read_text())
    if (not report['completed'] or report['execute'] or any(report['transmitted_frames'].values())
            or len({row['target_sha256'] for row in report['rounds']})!=1):
        raise ValueError('expected a completed paired preview with identical targets and zero CAN output')
    fig,axes = plt.subplots(2,2,figsize=(12,6.6),sharex=True,layout='constrained')
    joint,delays,intervals,skew = axes.flat
    colors = {'full':'#5b6979','certified':'#037c70'}
    labeled = set()
    for trial in report['rounds']:
        rows = [r for r in read_rows(source/trial['events']) if r['event']=='paired_waypoint']
        due = np.array([r['due_ns'] for r in rows],dtype=np.int64)
        ready = np.array([r['ready_ns'] for r in rows],dtype=np.int64)
        x = (due-due[0])/1e9
        if not labeled:
            for arm,label,c in (('can1','Left X · can1','#7543a3'),('can0','Right A · can0','#cc6321')):
                q = np.array([r['arms'][arm]['target_q_rad'] for r in rows])
                excursion = np.rad2deg(np.max(np.abs(q-q[0]),axis=1))
                joint.plot(x,excursion,color=c,label=label)
            return_start = next(t for t,r in zip(x,rows) if r['phase']=='return')
            for axis in axes.flat:
                axis.axvline(return_start,color='#aeb6bb',linestyle='--',linewidth=.9)
            joint.text(.99,.94,'Dashed line marks return',transform=joint.transAxes,ha='right',va='top',fontsize=8)
        geometry = trial['geometry']
        label = ('Full mesh' if geometry=='full' else 'Certified clearance') if geometry not in labeled else None
        labeled.add(geometry)
        color = colors[geometry]
        delays.plot(x,(ready-due)/1e6,color=color,alpha=.74,linewidth=.8,label=label)
        intervals.plot(x[1:],np.diff(ready)/1e6,color=color,alpha=.74,linewidth=.8)
        offset = [abs(r['arms']['can1']['measured_ns']-r['arms']['can0']['measured_ns'])/1e6 for r in rows]
        skew.plot(x,offset,color=color,alpha=.7,linewidth=.8)
    for ax,title,y in ((joint,'Largest planned joint excursion per arm','Degrees from HOLD'),
                       (delays,'Both candidates ready after the shared tick','Milliseconds'),
                       (intervals,'Interval between ready pairs','Milliseconds'),
                       (skew,'Passive encoder sample skew','Milliseconds')):
        ax.set(title=title,ylabel=y)
        ax.grid(alpha=.18)
    intervals.axhline(20.,linestyle=':',linewidth=.85,color='#aeb6bb')
    joint.legend(loc='lower right',fontsize=8)
    delays.legend(loc='upper right',fontsize=8)
    fig.suptitle('NERO bimanual shared-clock route · live CAN feedback, zero motion',fontsize=14)
    fig.supxlabel('Scheduled time from the first paired tick (s)')
    fig.savefig(output/'bimanual_preview.png',dpi=150)
    plt.close(fig)


def render_bimanual_motion(source, output):
    import matplotlib.pyplot as plt

    series = json.loads((source/'plot_series.json').read_text())
    kind = series['kind']
    if not series['rounds']:
        raise ValueError('paired report has no submitted waypoints')

    figure, axes = plt.subplots(4, 2, figsize=(12, 8.7), sharex=True, layout='constrained')
    colors = {0: '#1e6eaf', 5: '#bc5b23'}
    phase_count = len({trial['phase_ms'] for trial in series['rounds']})
    round_colors = ('#1e6eaf', '#bc5b23', '#647c38', '#784ba0')
    channels = ('can1', 'can0')
    for index, trial in enumerate(series['rounds'], 1):
        phase = trial['phase_ms']
        t = np.asarray(trial['scheduled_s'])
        if index == 1 and trial['return_start_s'] is not None:
            for axis in axes.flat:
                axis.axvline(trial['return_start_s'], color='#a0a9ad', lw=.85, ls='--')
        color = colors.get(phase, '#4e5761')
        if phase_count == 1:
            color = round_colors[(index-1) % len(round_colors)]
        label = f'{phase:g} ms, round {index}'
        for col, arm in enumerate(channels):
            axis = axes[0, col]
            trace = trial['arms'][arm]
            receipt_t = trace.get('sdk_return_s', t)
            axis.plot(receipt_t[1:], trace['sdk_interval_ms'], color=color, alpha=.68, lw=1,
                      label=label)
            encoder_t = np.asarray(trace['encoder_s'])
            target_xyz = np.asarray(trace['target_xyz_mm'])
            encoder_xyz = np.asarray(trace['encoder_xyz_mm'])
            splits = np.split(np.arange(len(encoder_t)),
                              np.flatnonzero(np.diff(encoder_t) > series['max_interpolated_gap_s'])+1)
            for i, name in enumerate('XYZ'):
                axis = axes[i+1, col]
                if index == 1:
                    axis.plot(t, target_xyz[:, i], '--', color='#30353b', lw=.9, label='Target')
                for span in splits:
                    axis.plot(encoder_t[span], encoder_xyz[span, i], color=color, alpha=.68, lw=1)
                axis.set_ylabel(f'{name} from HOLD (mm)')
    for col, name in enumerate(('Left · can1', 'Right · can0')):
        axes[0, col].set(title=name, ylabel='SDK return interval (ms)')
        axes[0, col].axhline(20., color='#606060', lw=.8, ls=':')
        axes[0, col].legend(fontsize=8, loc='best')
        axes[1, col].legend(fontsize=8, loc='best')
        axes[-1, col].set_xlabel('Time from first scheduled waypoint (s)')
    comparison = 'A/B' if phase_count>1 else 'single phase'
    figure.suptitle(f'Paired MOVE_J {comparison} · {kind}')
    figure.savefig(output/'paired_timing.png', dpi=150)
    plt.close(figure)


def world_stream_tail(plt, source, output, rounds, focus):
    channels = ('can1','can0')
    selected = max((r for r in rounds if r['mode']==focus),
                   key=lambda r:max(r['arms'][c]['publish_to_reader_ms']['max'] for c in channels))
    comparison = next(r for r in rounds if r['mode']!=focus
                      and r['window']==selected['window'] and r['pair']==selected['pair'])
    rows_by_mode = {r['mode']:{c:list(read_rows(source/r['folder']/f'{c}.jsonl')) for c in channels}
                    for r in (selected,comparison)}
    long = max((r for rows in rows_by_mode[focus].values() for r in rows),
               key=lambda r:r['reader_ns']-r['received_ns'])
    sent = json.loads((source/selected['folder']/'sent.json').read_text())
    due = {r['source_sequence']:r['due_ns'] for r in sent}
    origin = due[long['source_sequence']]
    fig,axes = plt.subplots(2,2,figsize=(10,6),sharex=True,sharey='row',layout='constrained')
    colors = {'threaded':'#6c5b80','event-loop':'#037a70'}
    for i,(arm,title) in enumerate(zip(channels,('Left · can1','Right · can0'))):
        for mode,by_arm in rows_by_mode.items():
            rows = by_arm[arm]
            x = np.array([due[r['source_sequence']]-origin for r in rows])/1e9
            lag = [(r['reader_ns']-r['received_ns'])/1e6 for r in rows]
            axes[0,i].plot(x,lag,color=colors[mode],label=mode,lw=1.2)
            axes[1,i].plot(x[1:],intervals_ms(r['reader_ns'] for r in rows),color=colors[mode],lw=1.2)
        axes[0,i].set(title=title,ylabel='Hub publication to reader (ms)')
        axes[1,i].set(ylabel='Interval between reader frames (ms)',xlabel=f'Time relative to longest {focus} delay (s)')
        axes[0,i].legend(fontsize=8)
        for axis in axes[:,i]:
            axis.axvline(0.,color='#868b90',ls='--',lw=.85)
            axis.set_xlim(-.6,.6)
            axis.grid(alpha=.18)
    fig.suptitle(f'Quest loopback transport · source sequence {long["source_sequence"]}')
    fig.savefig(output/f'quest_stream_{focus}_tail.png',dpi=150)
    plt.close(fig)


def render_world_stream(source, output):
    import matplotlib.pyplot as plt

    report = json.loads((source/'result.json').read_text())
    if not report['completed']:
        raise ValueError('Quest stream comparison did not complete')
    for focus in ('threaded','event-loop'):
        world_stream_tail(plt,source,output,report['rounds'],focus)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('session',type=Path)
    parser.add_argument('--output',type=Path,required=True,help='new report directory')
    parser.add_argument('--plot',action='store_true')
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument('--experiment',action='store_true',help='plot an offline experiment directory')
    mode.add_argument('--research-run',action='store_true',help='plot physically submitted research trials')
    mode.add_argument('--research-preview',action='store_true',help='plot waypoint limits and cadence in zero-motion qualification')
    mode.add_argument('--geometry-screen',action='store_true',help='plot an offline geometry-screen JSON report')
    mode.add_argument('--control-cadence',action='store_true',help='plot a zero-motion cadence review')
    mode.add_argument('--host-pause',action='store_true',help='plot sender, reader and audit timing around preview pauses')
    mode.add_argument('--input-retime',action='store_true',help='plot the full captured paths in a Quest retiming report')
    mode.add_argument('--joint-retime',action='store_true',help='plot clocks and speeds in a joint retiming report')
    mode.add_argument('--rebased-path',action='store_true',help='plot whole-path tracking and directional clearance')
    mode.add_argument('--bimanual-preview',action='store_true',help='plot a passive shared-clock bimanual route')
    mode.add_argument('--bimanual-motion',action='store_true',help='plot paired SDK and encoder event timing')
    mode.add_argument('--world-stream',action='store_true',help='plot both readers through an actual loopback Quest stream')
    parser.add_argument('--event-ns',type=int,help='plot center, host monotonic ns')
    parser.add_argument('--window-s',type=float,default=1.)
    args = parser.parse_args()
    if args.window_s<=0:
        parser.error('--window-s must be positive')
    source = args.session.resolve()
    if args.experiment:
        args.output.mkdir(parents=True,exist_ok=False)
        render_experiment(source,args.output)
        print(args.output.resolve())
        return
    if args.research_run:
        args.output.mkdir(parents=True,exist_ok=False)
        render_research(source,args.output)
        print(args.output.resolve())
        return
    if args.research_preview:
        args.output.mkdir(parents=True,exist_ok=False)
        render_research_preview(source,args.output)
        print(args.output.resolve())
        return
    if args.geometry_screen:
        args.output.mkdir(parents=True,exist_ok=False)
        render_geometry_screen(source,args.output)
        print(args.output.resolve())
        return
    if args.control_cadence:
        args.output.mkdir(parents=True,exist_ok=False)
        render_control_cadence(source,args.output)
        print(args.output.resolve())
        return
    if args.host_pause:
        args.output.mkdir(parents=True,exist_ok=False)
        render_host_pause(source,args.output)
        print(args.output.resolve())
        return
    if args.input_retime:
        args.output.mkdir(parents=True,exist_ok=False)
        render_input_retime(source,args.output)
        print(args.output.resolve())
        return
    if args.joint_retime:
        args.output.mkdir(parents=True,exist_ok=False)
        render_joint_retime(source,args.output)
        print(args.output.resolve())
        return
    if args.rebased_path:
        args.output.mkdir(parents=True,exist_ok=False)
        render_rebased_path(source,args.output)
        print(args.output.resolve())
        return
    if args.bimanual_preview:
        args.output.mkdir(parents=True,exist_ok=False)
        render_bimanual_preview(source,args.output)
        print(args.output.resolve())
        return
    if args.bimanual_motion:
        args.output.mkdir(parents=True,exist_ok=False)
        render_bimanual_motion(source,args.output)
        print(args.output.resolve())
        return
    if args.world_stream:
        args.output.mkdir(parents=True,exist_ok=False)
        render_world_stream(source,args.output)
        print(args.output.resolve())
        return
    arms = [source/c for c in ('can1','can0') if (source/c/'events.jsonl').is_file()]
    if not arms:
        parser.error('session has no arm events')
    args.output.mkdir(parents=True,exist_ok=False)
    diagnostics,plots = {},{}
    raw_path = next(iter(source.glob('can*/quest_frames.jsonl')),None)
    for folder in arms:
        diagnostics[folder.name],plots[folder.name] = analyze(folder,raw_path)
    expiries = [r['host_monotonic_ns'] for a in diagnostics.values() for r in a['expiry_events']]
    gaps = [g for a in diagnostics.values() for g in a['longest_same_anchor_gaps']]
    focus = args.event_ns or (min(expiries) if expiries else max(gaps,key=lambda g:g[2])[1] if gaps else None)
    result = dict(session=str(source),diagnostics=diagnostics,plot_center_ns=focus,
                  definition='MOVE_J completion is SDK call return. Feedback time is the logged last joint packet timestamp.')
    if len(plots)==2:
        result['concurrent_input'] = concurrent_input_timing(plots)
    (args.output/'timing.json').write_text(json.dumps(result,indent=2,allow_nan=False)+'\n')
    if args.plot and focus is not None:
        render(plots,args.output/'timing.png',focus,args.window_s)
    print(args.output.resolve())


if __name__ == '__main__':
    main()
