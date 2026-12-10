#!/usr/bin/env python3
"""Measure paired pacing drift and replay the observed live scheduler costs offline."""

import argparse
import math
from pathlib import Path

import numpy as np

from auto_research_teleop import configured_model
from nero_pair_dispatch import DEADLINE_NS, ENCODER_AGE_NS, PERIOD_NS
from quest_bimanual_live import load, ref, verify_ref
from quest_bimanual_metrics import audit_rounds, full_route_phases
from quest_bimanual_preview import plan_inputs
from quest_bimanual_scope import plan_wrist_scopes, route_corridor
from quest_bimanual_sdk_trial import DEADLINE_TRACE_OFFSETS
from quest_episode import CHANNELS, document
from quest_research_metrics import jerk_by_bandwidth, matched_jerk_band_statistics
from quest_timing_report import percentiles, read_rows


def demand(plan):
    limits,_,sources,_,_,forward,routes = plan_inputs(plan,require_current_hold=False,
                                                     allow_analysis_only=plan.get('analysis_only') is True)
    wrist_scopes = plan_wrist_scopes(plan)
    step_ns = {}
    for arm in CHANNELS:
        model = configured_model(sources[arm])
        q = routes[arm]
        corridor = route_corridor(model,q[0],limits,wrist_scopes.get(arm))
        poses = [model.pose(point) for point in q]
        step_ns[arm] = np.r_[0,[math.ceil(corridor.minimum_step_time(a,b,old_pose,new_pose)*1e9)
                                for a,b,old_pose,new_pose in zip(q,q[1:],poses,poses[1:])]]
    return forward,routes,step_ns


def release_due(due, floor, receipts, step, tick):
    if tick==0:
        return due+floor
    return max(due+floor,*(receipts[c]+int(step[c][tick]) for c in CHANNELS))


def cost_trace(records, step, fault):
    result = []
    receipts = {}
    for r in records:
        tick,due = r['tick'],r['due_ns']
        release = release_due(due,0,receipts,step,tick)
        left,right = (r['transfers'][arm]['gate_ns'] for arm in CHANNELS)
        receipts = r['receipts_ns']
        values = dict(left_ready_after_release_ns=left-release,left_scope_ns=receipts['can1']-left,
                      between_ns=right-receipts['can1'],right_scope_ns=receipts['can0']-right)
        if min(values.values())<0:
            raise ValueError(f'negative duration in live paired trace at tick {tick}')
        result.append(values)
    due,tick = fault['due_ns'],fault['tick']
    release = release_due(due,0,receipts,step,tick)
    # The rejected tick has no SDK frames. Use the detection time as a
    # conservative bound on gate readiness and reuse the preceding scope costs.
    rejected = dict(result[-1],left_ready_after_release_ns=max(0,fault['detected_ns']-release))
    result.append(rejected)
    stop = dict(tick=tick,release_after_due_ms=(release-due)/1e6,
                ready_detection_after_release_ms=(fault['detected_ns']-release)/1e6,
                budget_left_at_detection_ms=(fault['deadline_ns']-fault['detected_ns'])/1e6,
                minimum_submit_interval_ms={c:int(step[c][tick])/1e6 for c in CHANNELS},
                previous_submit_after_due_ms={c:(receipts[c]-(due-PERIOD_NS))/1e6 for c in CHANNELS})
    return result,stop


def replay(step, trace, budget, floor_ms, offset, *, independent_release=False):
    floor = round(floor_ms*1e6)
    receipts, completions, margins, gates = {},[],[],[]
    count = len(step['can1'])
    for tick in range(count):
        due = tick*PERIOD_NS
        ready = release_due(due,floor,receipts,step,tick)
        left_release = right_release = ready
        if independent_release and tick:
            left_release,right_release = (max(due+floor,receipts[c]+int(step[c][tick])) for c in CHANNELS)
        cost = trace[(tick+offset)%len(trace)]
        left_gate = left_release+cost['left_ready_after_release_ns']
        left_return = left_gate+cost['left_scope_ns']
        right_gate = max(left_return,right_release)+cost['between_ns']
        both_return = right_gate+cost['right_scope_ns']
        end = due+DEADLINE_NS
        margin = min(end-left_gate-sum(budget.values())-1,end-right_gate-budget['can0']-1,end-both_return-1)
        gates.append(dict(tick=tick,left_release_after_due_ms=(left_release-due)/1e6,
                          right_release_after_due_ms=(right_release-due)/1e6,
                          completion_after_due_ms=(both_return-due)/1e6,margin_ms=margin/1e6))
        if margin<0:
            break
        receipts = dict(can1=left_return,can0=both_return)
        completions.append(both_return)
        margins.append(margin/1e6)
    return dict(floor_ms=floor_ms,offset=offset,independent_release=independent_release,completed=len(completions)==count,
                completed_pairs=len(completions),first_rejected_tick=None if len(completions)==count else len(completions),
                minimum_admission_margin_ms=min(margins) if margins else None,
                pair_completion_interval_ms=percentiles(np.diff(completions)/1e6),gates=gates)


def analyze(incident,candidates):
    result = load(incident/'result.json')
    if result['execute'] is not True or result['completed']:
        raise ValueError('expected an interrupted physical run')
    original = load(verify_ref(result['qualification']))
    path = verify_ref(original['scope']['plan'])
    fit = load(verify_ref(original['evidence']['fit']))
    budget = {c:math.ceil(fit['sdk_duration_ms'][c]['p99']*1e6) for c in CHANNELS}
    records = [x for x in read_rows(incident/'events.jsonl') if x['event']=='paired_sdk_waypoint']
    stopped = result['rounds'][-1]
    fault = stopped['fault']
    if (stopped['phase_ms']!=0 or stopped['completed_pairs']!=len(records) or fault['tick']!=len(records)
            or fault['transfers']):
        raise ValueError('expected the initial zero-phase run stopped before submitting a pair')
    base = load(path)
    _,reference,step = demand(base)
    for row in records:
        for arm in CHANNELS:
            if not np.array_equal(reference[arm][row['tick']],row['target_q_rad'][arm]):
                raise ValueError('physical trace payload differs from the frozen input plan')
    trace,stop = cost_trace(records,step,fault)
    reconstructed = replay(step,trace,budget,0.,0)
    if reconstructed['first_rejected_tick']!=fault['tick']:
        raise ValueError('replay did not reproduce the real first rejection')
    out = []
    for plan_path in candidates:
        plan = load(plan_path)
        if plan['source_frames']!=base['source_frames'] or plan['translation_gain']!=1.:
            raise ValueError('new paired replay must retain the exact original Quest input and unit mapping')
        fwd,routes,durations = demand(plan)
        values = [replay(durations,trace,budget,floor,offset,independent_release=independent)
                  for independent in (False,True) for floor in (0.,5.) for offset in DEADLINE_TRACE_OFFSETS]
        summary = {}
        for mode,independent in (('shared',False),('per_arm',True)):
            trials = [r for r in values if r['independent_release']==independent]
            passed = [r for r in trials if r['completed']]
            summary[mode] = dict(completed_scenarios=len(passed),total_scenarios=len(trials),
                                 minimum_admission_margin_ms=min(
                                     (r['minimum_admission_margin_ms'] for r in passed),default=None))
        out.append(dict(plan=ref(plan_path),time_scale=plan['nominal_time_scale'],
                        route_ticks=len(routes['can1']),outbound_ticks=fwd,
                        peak_minimum_submit_interval_ms={c:float(durations[c].max()/1e6) for c in CHANNELS},
                        release_comparison=summary,scenarios=values))
    return dict(method=('Reconstruct the live release from the fixed 20 ms clock and prior SDK return plus '
                        'required joint/TCP step pacing. Keep the recorded gate, SDK and between-arm residual '
                        'durations, including the rejected gate. Compare shared release with per-arm release '
                        'on the same shared cutoff and consecutive SDK group order. Timing only; '
                        'there is no new encoder motion or prediction of future OS stalls.'),
                incident=ref(incident/'result.json'),incident_events=ref(incident/'events.jsonl'),
                original=ref(path),stop=stop,
                observed_spans_ns=trace,calibration=reconstructed,candidates=out)


def completed_cost_trace(rows, *, independent_release):
    trace = []
    for row in rows:
        left, right = (row['transfers'][arm]['gate_ns'] for arm in CHANNELS)
        left_return, right_return = (row['receipts_ns'][arm] for arm in CHANNELS)
        releases = row['earliest_arm_release_ns']
        departure = releases['can1'] if independent_release else max(releases.values())
        phases = dict(left_ready_after_release_ns=left-departure, left_scope_ns=left_return-left,
                      between_ns=right-max(left_return,releases['can0']), right_scope_ns=right_return-right)
        if min(phases.values())<0:
            raise ValueError(f'negative release duration in physical trace at tick {row["tick"]}')
        trace.append(phases)
    return trace


def analyze_moving_prefix(trace_path, candidates):
    from quest_bimanual_sdk_trial import guarded_deadline_profile

    gates,sdk = guarded_deadline_profile(trace_path)
    incident = load(verify_ref(load(trace_path)['incident']))
    scope = load(verify_ref(incident['qualification']))['scope']
    budget = scope['sdk_budget_ns']
    costs = [dict(left_ready_after_release_ns=int(left_gate),left_scope_ns=int(left_sdk),
                  between_ns=int(right_gate),right_scope_ns=int(right_sdk))
             for (left_gate,right_gate),(left_sdk,right_sdk) in zip(gates,sdk,strict=True)]
    candidates_report = []
    for path in candidates:
        _,_,steps = demand(load(path))
        scenarios = []
        for offset in DEADLINE_TRACE_OFFSETS:
            row = replay(steps,costs,budget,0.,offset,independent_release=True)
            row['worst_gate'] = min(row.pop('gates'),key=lambda gate:gate['margin_ms'])
            scenarios.append(row)
        candidates_report.append(dict(plan=ref(path),scenarios=scenarios,
                                      completed_scenarios=sum(r['completed'] for r in scenarios),
                                      minimum_margin_ms=min(r['worst_gate']['margin_ms'] for r in scenarios)))
    return dict(analysis_only=True,motion_output=False,incident_trace=ref(trace_path),
                submitted_pairs=len(costs),sdk_budget_ns=budget,
                rejected_pair=incident['rounds'][0]['fault']['tick'],comparisons=candidates_report,
                method='Run each candidate at six phase offsets using actual completed-pair gate and SDK '
                       'durations. The rejected pair has no SDK duration and is retained separately as a fault.')


def after_guard_receipts(steps, costs, encoder_age, budget, floors_ms, offset):
    left, right = CHANNELS
    left_floor, right_floor = (round(floor*1e6) for floor in floors_ms)
    receipts = {arm:[] for arm in CHANNELS}
    deadline_margin, encoder_margin = math.inf, math.inf
    for tick, step in enumerate(zip(steps[left],steps[right],strict=True)):
        due = tick*PERIOD_NS
        releases = [max(due,receipts[arm][-1]+delta) if tick else due
                    for arm,delta in zip(CHANNELS,step,strict=True)]
        idx = (tick+offset)%len(costs)
        cost = costs[idx]
        left_ready = releases[0]+cost['left_ready_after_release_ns']
        left_issue = max(left_ready,due+left_floor)
        left_return = left_issue+cost['left_scope_ns']
        right_ready = max(left_return,releases[1])+cost['between_ns']
        right_issue = max(right_ready,due+right_floor)
        right_return = right_issue+cost['right_scope_ns']
        end = due+DEADLINE_NS
        sdk_slack = min(end-left_issue-sum(budget.values()),end-right_issue-budget[right],end-right_return)-1
        feedback_slack = ENCODER_AGE_NS-max(encoder_age[idx][left]+left_issue-left_ready,
                                            encoder_age[idx][right]+right_issue-right_ready)-1
        deadline_margin = min(deadline_margin,sdk_slack)
        encoder_margin = min(encoder_margin,feedback_slack)
        if min(sdk_slack,feedback_slack)<0:
            break
        receipts[left].append(left_return)
        receipts[right].append(right_return)
    count = len(receipts[left])
    return dict(offset=offset,completed=count==len(steps[left]),pairs=count,
                min_sdk_margin_ms=float(deadline_margin*1e-6),min_encoder_margin_ms=float(encoder_margin*1e-6),
                interval_ms={arm:percentiles(np.diff(times)*1e-6) for arm,times in receipts.items()},
                interval_std_ms={arm:float(np.std(np.diff(times)*1e-6)) if len(times)>1 else None
                                 for arm,times in receipts.items()},
                sdk_return_ns=receipts)


def analyze_after_guard(batch, candidates, floors):
    """Screen a hold after each last guard using the archived gate and SDK costs."""
    result = load(batch/'result.json')
    if (result['execute'] is not True or result['completed'] is not True or len(result['rounds'])!=1
            or result['rounds'][0]['phase_ms']!=0):
        raise ValueError('expected one completed physical round with 0 ms release')
    scope = load(verify_ref(result['qualification']))['scope']
    if scope['per_arm_release'] is not True:
        raise ValueError('after-guard timing requires an independent-release run')
    original_path = verify_ref(scope['plan'])
    original = load(original_path)
    _,original_routes,steps = demand(original)
    (_,rows,end), = audit_rounds([batch/'events.jsonl'])
    if end is None or len(rows)!=len(steps[CHANNELS[0]]) or any(
            not np.array_equal(row['target_q_rad'][arm],original_routes[arm][row['tick']])
            for row in rows for arm in CHANNELS):
        raise ValueError('complete paired audit and qualified routes must match')
    costs = completed_cost_trace(rows,independent_release=True)
    ages = [{arm:transfer['gate_ns']-min(s['measured_ns'] for s in transfer['feedback'].values())
             for arm,transfer in row['transfers'].items()} for row in rows]
    budget = scope['sdk_budget_ns']
    calibrated = after_guard_receipts(steps,costs,ages,budget,(0.,0.),0)
    observed = {arm:[row['receipts_ns'][arm]-rows[0]['due_ns'] for row in rows] for arm in CHANNELS}
    if not calibrated['completed'] or calibrated['sdk_return_ns']!=observed:
        raise ValueError('zero-floor replay did not reconstruct the physical schedule')

    plans = {}
    for path in candidates:
        plan = load(path)
        if plan['source_arms']!=original['source_arms'] or plan['translation_gain']!=1.:
            raise ValueError('candidate must retain the original Quest inputs and a unit translation mapping')
        _,routes,step = demand(plan)
        _,_,sources,_,_,_,_ = plan_inputs(plan,require_current_hold=False,allow_analysis_only=True)
        phases = full_route_phases(plan)
        waypoints = {}
        for arm,(first,phase,_,_) in phases.items():
            model = configured_model(sources[arm])
            waypoints[arm] = [(q,model.pose(q).homogeneous) for q in routes[arm][first:first+len(phase)]]
        baseline, trials = {}, []
        for pair in [(0.,0.),*(pair for pair in floors if any(pair))]:
            cases = [after_guard_receipts(step,costs,ages,budget,pair,o) for o in DEADLINE_TRACE_OFFSETS]
            zero = next(row for row in cases if row['offset']==0)
            matched = {}
            if zero['completed']:
                for arm,(first,phase,raw_phase,_) in phases.items():
                    stop = first+len(phase)
                    trace = dict(zip(zero['sdk_return_ns'][arm][first:stop],waypoints[arm],strict=True))
                    bands = jerk_by_bandwidth(trace,trace,phase_reference=(
                        np.arange(first,stop)*PERIOD_NS,phase,raw_phase))['on_raw_phase']
                    if not any(pair):
                        baseline[arm] = bands
                    if arm in baseline:
                        matched[arm] = matched_jerk_band_statistics(baseline[arm],bands,
                                                                    np.ones(len(raw_phase),dtype=bool),labels=('target',))
            for case in cases:
                case.pop('sdk_return_ns')
            trials.append(dict(floor_ms=pair,passed=sum(s['completed'] for s in cases),scenarios=cases,
                               minimum_sdk_margin_ms=min(s['min_sdk_margin_ms'] for s in cases),
                               minimum_encoder_margin_ms=min(s['min_encoder_margin_ms'] for s in cases),
                               matched_original_phase_command_jerk=matched))
        plans[path.stem] = dict(plan=ref(path),scenarios=trials)
    return dict(batch=ref(batch/'result.json'),sdk_budget_ns=budget,plans=plans,
                method='Offline fixed targets with independent speed release, then an absolute issue floor after '
                       'each guard. Retain measured gate and SDK durations, and add projected waiting to the '
                       'measured encoder age. Zero-floor projection reproduces the physical receipts.')


def analyze_completed(batch, candidates, *, floors=None):
    result = load(batch/'result.json')
    if (result['execute'] is not True or not result['completed'] or not result['rounds']
            or any(r['phase_ms'] != 0 or not r['return_verified'] for r in result['rounds'])):
        raise ValueError('expected completed physical rounds with 0 ms release')
    scope = load(verify_ref(result['qualification']))['scope']
    independent = scope['per_arm_release']
    plan_path = verify_ref(scope['plan'])
    baseline = load(plan_path)
    _, reference, steps = demand(baseline)
    budget = scope['sdk_budget_ns']
    event_path = batch/'events.jsonl'
    traces,variance = [],[]
    for trial, (_, rows, end) in zip(result['rounds'],audit_rounds([event_path]),strict=True):
        if end is None or len(rows) != trial['completed_pairs'] or len(rows) != len(reference['can1']):
            raise ValueError('physical target sequence or return is incomplete')
        for row in rows:
            for arm in CHANNELS:
                if not np.array_equal(reference[arm][row['tick']],row['target_q_rad'][arm]):
                    raise ValueError('physical trace payload differs from the frozen paired plan')
        costs = completed_cost_trace(rows,independent_release=independent)
        calibration = replay(steps,costs,budget,0.,0,independent_release=independent)
        observed = [max(row['receipts_ns'].values())-row['due_ns'] for row in rows]
        reconstructed = [round(gate['completion_after_due_ms']*1e6) for gate in calibration['gates']]
        if not calibration['completed'] or observed != reconstructed:
            raise ValueError('reconstructed paired receipts differ from the physical trace')
        traces.append(costs)
        markers = np.array([(row['due_ns'],row['transfers']['can1']['gate_ns'],row['receipts_ns']['can1'],
                             row['transfers']['can0']['gate_ns'],row['receipts_ns']['can0']) for row in rows])
        stages = np.diff(np.diff(markers,axis=1),axis=0).astype(float)
        stages -= stages.mean(axis=0)
        irregularity = stages.sum(axis=1)
        total = float(irregularity@irregularity)
        names = ('wake and geometry before left gate','left SDK','geometry and feedback before right gate','right SDK')
        variance.append(dict(zip(names,(irregularity@stages/total if total else np.zeros(4)).tolist(),strict=True)))

    comparisons = []
    def source_frames(plan):
        return plan.get('source_frames') or {arm:plan['source_arms'][arm]['source_frames'] for arm in CHANNELS}

    for path in candidates:
        plan = load(path)
        if source_frames(plan)!=source_frames(baseline) or plan['translation_gain']!=1.:
            raise ValueError('candidate must retain the same Quest frames and unit mapping')
        _, _, candidate_steps = demand(plan)
        scenarios = []
        for index,costs in enumerate(traces,1):
            for floor in floors or (0.,):
                for offset in DEADLINE_TRACE_OFFSETS:
                    scenario = replay(candidate_steps,costs,budget,floor,offset,independent_release=independent)
                    if floors is not None:
                        scenario.pop('gates')
                    scenarios.append(dict(round=index,**scenario))
        finished = [row for row in scenarios if row['completed']]
        comparisons.append(dict(plan=ref(path), route_ticks=len(candidate_steps['can1']), scenarios=scenarios,
                                completed_scenarios=len(finished), total_scenarios=len(scenarios),
                                minimum_admission_margin_ms=min((row['minimum_admission_margin_ms']
                                                                 for row in finished), default=None),
                                longest_completed_pair_interval_ms=max((row['pair_completion_interval_ms']['max']
                                                                        for row in finished), default=None)))
    return dict(physical_batch=ref(batch/'result.json'), physical_events=ref(event_path), baseline=ref(plan_path),
                method='Estimate release jitter using measured gate and SDK costs. Reconstruct observed paired '
                       'return times before replaying each cost trace at six offsets.',
                calibrated_rounds=len(traces),interval_variation_share=variance,comparisons=comparisons)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('incident',type=Path,help='paired SDK batch, or guarded trace manifest with --moving-prefix')
    parser.add_argument('plans',type=Path,nargs='+')
    source = parser.add_mutually_exclusive_group()
    source.add_argument('--completed',action='store_true',help='calibrate against completed 0 ms physical rounds')
    source.add_argument('--moving-prefix',action='store_true',help='stress with completed pairs before a guarded stop')
    parser.add_argument('--floor-ms',type=float,action='append',help='summarize specified release phases for a completed run')
    parser.add_argument('--after-guard-floor-ms',type=float,nargs=2,action='append',metavar=('LEFT','RIGHT'),
                        help='project candidate per-arm earliest SDK starts after the last feedback and geometry checks')
    parser.add_argument('--output',type=Path,required=True)
    args = parser.parse_args()
    if args.output.exists():
        parser.error('use a new deadline report path')
    if args.floor_ms and (not args.completed or any(not 0<=floor<20 for floor in args.floor_ms)):
        parser.error('--floor-ms requires --completed and a phase from 0 up to 20 ms')
    if args.after_guard_floor_ms:
        if (not args.completed or args.floor_ms
                or any(not 0<=floor<20 for pair in args.after_guard_floor_ms for floor in pair)):
            parser.error('--after-guard-floor-ms requires --completed and two phases from 0 up to 20 ms')
        report = analyze_after_guard(args.incident,args.plans,args.after_guard_floor_ms)
    elif args.completed:
        report = analyze_completed(args.incident,args.plans,floors=args.floor_ms)
    elif args.moving_prefix:
        report = analyze_moving_prefix(args.incident,args.plans)
    else:
        report = analyze(args.incident,args.plans)
    document(args.output,report)
