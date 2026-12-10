#!/usr/bin/env python3
"""Locate dual Quest preview pauses in source, reader, control and audit time."""

import argparse
from collections import defaultdict
import json
from pathlib import Path

from quest_timing_report import percentiles, read_rows


def indexed_profile(path, name, rows):
    profile = json.loads((path/name).read_text())
    return (dict(zip(profile['columns'], row, strict=True)) for row in profile[rows])


def load_worker(path):
    events = defaultdict(list)
    traced = ('quest_input','control_tick','proposed_target','plan_completed','waypoint_expired')
    for row in read_rows(path/'events.jsonl'):
        if row['event'] in traced:
            events[row['event']].append(row)
    audits = list(indexed_profile(path,'audit_timing.json','events'))
    sources = {r['sequence']:r for r in indexed_profile(path,'replay_send_timing.json','frames')}
    audited_by_time = {r['stamp_ns']:r for r in audits if r['event'] in traced}
    for name in traced:
        for row in events[name]:
            trace = audited_by_time.get(row['host_monotonic_ns'])
            if trace is None or trace['event']!=name:
                raise ValueError(f'{path}: {name} missing matching audit stamp')
    return events,audits,sources,audited_by_time


def intervals(events, audits, sources, audited_by_time, start, end):
    source_frames = [row for row in sources.values() if start<=row['scheduled_ns']<=end]
    quest = [r for r in events['quest_input'] if start<=r['received_ns']<=end]
    output = defaultdict(list)

    def add(stage, begin, finish, **detail):
        output[stage].append(dict(start_ns=begin,end_ns=finish,ms=(finish-begin)/1e6,**detail))

    for frame in source_frames:
        sequence = frame['sequence']
        add('replay_schedule_to_send',frame['scheduled_ns'],frame['send_start_ns'],sequence=sequence)
        add('replay_socket_write',frame['send_start_ns'],frame['send_end_ns'],sequence=sequence)
    for frame in quest:
        sequence = frame['sequence']
        if sequence not in sources or frame.get('reader_received_ns') is None:
            raise ValueError(f'Quest sequence {sequence} missing real replay sender or reader time')
        sent = sources[sequence]['send_start_ns']
        received = frame['reader_received_ns']
        trace = audited_by_time[frame['host_monotonic_ns']]
        add('source_send_to_reader',sent,received,sequence=sequence)
        add('reader_to_audit_entry',received,trace['entered_ns'],sequence=sequence)
    quest_by_sequence = {row['sequence']:row for row in quest}
    for proposal in events['proposed_target']:
        sequence = proposal['quest_sequence']
        frame = quest_by_sequence.get(sequence)
        if frame is not None:
            emitted = proposal['host_monotonic_ns']
            add('replay_send_to_proposal',sources[sequence]['send_start_ns'],emitted,sequence=sequence)
            add('reader_to_proposal',frame['reader_received_ns'],emitted,sequence=sequence)
    for trace in audits:
        if trace['entered_ns']>end or trace['written_ns']<start:
            continue
        info = {name:trace[name] for name in ('event','sequence','thread_id','thread_cpu_ns')}
        add('audit_lock',trace['entered_ns'],trace['stamp_ns'],**info)
        add('audit_serialize',trace['stamp_ns'],trace['encoded_ns'],**info)
        add('audit_write',trace['encoded_ns'],trace['written_ns'],**info)
    for tick in events['control_tick']:
        if start<=tick['tick_ns']<=end:
            trace = audited_by_time[tick['host_monotonic_ns']]
            add('control_tick_to_audit_entry',tick['tick_ns'],trace['entered_ns'])
    for plan in events['plan_completed']:
        duration_ns = round(plan['planning_s']*1e9)
        begin = plan.get('planning_start_ns')
        estimated = begin is None
        if estimated:
            begin = audited_by_time[plan['host_monotonic_ns']]['entered_ns']-duration_ns
        finish = begin+duration_ns
        if begin<=end and finish>=start:
            add('planning_and_waypoint_checks',begin,finish,sequence=plan['quest_sequence'],
                planning_cpu_ns=plan.get('planning_thread_cpu_ns'),estimated=estimated,
                **({'phase_cpu_ns':plan['planning_phase_cpu']} if 'planning_phase_cpu' in plan else {}))
    return output, len(source_frames), len(quest)


def stage_stats(stages):
    result = {}
    for name,rows in stages.items():
        if not rows:
            continue
        result[name] = dict(count=len(rows),ms=percentiles(r['ms'] for r in rows),
                            over_2_ms=sum(r['ms']>2 for r in rows),over_20_ms=sum(r['ms']>20 for r in rows),
                            longest=max(rows,key=lambda r:r['ms']))
        cpu = [(r['ms'],r['planning_cpu_ns']/1e6) for r in rows if r.get('planning_cpu_ns') is not None]
        if cpu:
            result[name]['planning_thread_cpu_ms'] = percentiles(c for _,c in cpu)
            result[name]['planning_wall_minus_cpu_ms'] = percentiles(max(0.,wall-c) for wall,c in cpu)
        if name=='planning_and_waypoint_checks':
            times = defaultdict(list)
            for row in rows:
                for phase,nanoseconds in row.get('phase_cpu_ns', {}).items():
                    if phase.endswith('_ns'):
                        times[phase.removesuffix('_ns')].append(nanoseconds/1e6)
            if times:
                result[name]['phase_thread_cpu_ms'] = {k:percentiles(v) for k,v in times.items()}
    return result


def overlapping_stages(stages, start, end):
    result = {}
    for name, rows in stages.items():
        overlaps = [(min(r['end_ns'],end)-max(r['start_ns'],start),r) for r in rows]
        if not overlaps:
            continue
        duration,row = max(overlaps,key=lambda pair:pair[0])
        if duration>1_000_000:
            result[name] = dict(overlap_ms=duration/1e6,**row)
    return result


def scoped_intervals(trial, events, start, end):
    for kind,time_key in (('control_tick','tick_ns'),('proposed_target','host_monotonic_ns')):
        ticks = [row[time_key] for row in events[kind] if start<=row[time_key]<=end]
        for before,after in zip(ticks,ticks[1:]):
            yield dict(channel=trial['arm'],kind=kind,start_ns=before,end_ns=after,ms=(after-before)/1e6)


def review(run):
    manifest = json.loads((run/'result.json').read_text())
    if not manifest['completed']:
        raise ValueError('audit comparison is incomplete')
    windows = {clip['press']:clip['release'] for clip in manifest['clips']}
    paired = defaultdict(dict)
    for trial in manifest['rounds']:
        path = run/trial['folder']
        mode = json.loads((path/'manifest.json').read_text())
        if mode['actions_applied_to_robot'] or mode['preview_frames_sent']:
            raise ValueError('host timing study requires zero output')
        log = load_worker(path)
        key = trial['repeat'],trial['press'],trial['audit_mode'],trial['variant']
        paired[key][trial['arm']] = trial,log
    results = []
    for (repeat,press,mode,variant), arms in sorted(paired.items()):
        bounds, metrics, stage_data, pauses, longest_proposals = None, {}, {}, [], []
        for channel,(trial,log) in arms.items():
            start,end = (log[2][sequence]['scheduled_ns'] for sequence in (press,windows[press]))
            if bounds is not None and bounds!=(start,end):
                raise ValueError('paired replay source schedules diverged')
            bounds = (start,end)
            stages,source_count,reader_count = intervals(*log,start,end)
            if mode=='queued':
                stages['audit_enqueue'] = stages.pop('audit_write',[])
            spans = list(scoped_intervals(trial,log[0],start,end))
            pauses.extend(span for span in spans if span['ms']>40.)
            longest = max((span for span in spans if span['kind']=='proposed_target'),
                          key=lambda span:span['ms'],default=None)
            if longest is not None:
                longest_proposals.append(longest)
            metrics[channel] = dict(folder=trial['folder'],source_frames=source_count,reader_frames=reader_count,
                                    waypoint_expiries=sum(start<=r['host_monotonic_ns']<=end
                                                          for r in log[0]['waypoint_expired']),
                                    stages=stage_stats(stages))
            stage_data[channel] = stages
        longest_proposal = max(longest_proposals,key=lambda span:span['ms'],default=None)
        detail = pauses.copy()
        if longest_proposal is not None and longest_proposal['ms']<=40.:
            detail.append(longest_proposal)
        for pause in detail:
            pause['overlapping_stages'] = {channel:overlapping_stages(stages,pause['start_ns'],pause['end_ns'])
                                           for channel,stages in stage_data.items()}
            pause['waypoint_expiries'] = {
                channel:[dict(sequence=r['quest_sequence'],planning_cycle_ms=r['planning_cycle_s']*1000)
                         for r in log[0]['waypoint_expired'] if pause['start_ns']<=r['host_monotonic_ns']<=pause['end_ns']]
                for channel,(_,log) in arms.items()
            }
        results.append(dict(repeat=repeat,press=press,audit_mode=mode,variant=variant,channels=metrics,
                            longest_proposal_interval=longest_proposal,
                            pauses=sorted(pauses,key=lambda row:row['ms'],reverse=True)))
    return dict(run=str(run.resolve()),variants=list(dict.fromkeys(t['variant'] for t in manifest['rounds'])),results=results,
                method=('All timestamps use the same host monotonic clock. Replay schedule, actual socket send, '
                        'reader ingress and audit steps are distinct. Slow spans are wall time, so a long span '
                        'around a write or lock can include host descheduling. Overlaps may describe the same '
                        'elapsed time and cannot be summed. Thread CPU is measured for the entire audit call. '
                        'In queued previews, the audit sink timing ends on enqueue, before the background write.'))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('run',type=Path)
    parser.add_argument('--output',type=Path,required=True)
    args = parser.parse_args()
    report = review(args.run)
    with args.output.open('x') as stream:
        json.dump(report,stream,indent=2,allow_nan=False)
        stream.write('\n')


if __name__=='__main__':
    main()
