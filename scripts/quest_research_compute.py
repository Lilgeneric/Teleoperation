#!/usr/bin/env python3
"""Profile the research controller against recorded encoder samples without accessing CAN."""

import argparse
import json
import os
from pathlib import Path
import time

import numpy as np

from auto_research_teleop import configured_model, sha256
from nero_research_round import ResearchRejected, preflight, run_round
from nero_safe_teleop import CONTROL_PERIOD_S, ResearchClutch
from quest_timing_report import percentiles, read_rows


class WaypointPoseReuse:
    """Memoize exact FK inputs for one offline replay waypoint."""

    def __init__(self, pose):
        self.calculate = pose
        self.cache = {}
        self.requests = 0
        self.hits = 0

    def __call__(self, q):
        self.requests += 1
        if not isinstance(q,np.ndarray) or q.dtype!=np.float64 or q.shape!=(7,):
            return self.calculate(q)
        key = q.tobytes()
        pose = self.cache.get(key)
        if pose is None:
            pose = self.calculate(q)
            self.cache[key] = pose.copy()
            return pose
        self.hits += 1
        return pose.copy()


def profile(plan, trace, *, realtime=False, geometry_reuse='none'):
    plan_data = json.loads(plan.read_text())
    source = json.loads((Path(plan_data['source_experiment'])/'experiment.json').read_text())
    channel = plan_data['channel']
    model = configured_model(source['device_manifest'][channel])
    plan_data['reuse_waypoint_collision'] = geometry_reuse in ('collision','both')
    checked = preflight(plan_data,channel,model,CONTROL_PERIOD_S)
    start = np.asarray(plan_data['start_q_rad'])
    planner = ResearchClutch(model,start,plan_data['closed_loop'],len(plan_data['q_rad']))
    pose_reuse = None
    if geometry_reuse in ('fk','both'):
        pose_reuse = WaypointPoseReuse(model.pose)
        model.pose = pose_reuse
    rows = [row for row in read_rows(trace) if row['event']=='research_waypoint']
    forward = [row for row in rows if row['phase']=='test']
    back = [row for row in rows if row['phase']=='return']
    expected = list(enumerate(plan_data['quest_sequences']))
    if ([(row['index'],row['sequence']) for row in forward] != expected
            or [(row['index'],row['sequence']) for row in back] != list(enumerate(reversed(plan_data['quest_sequences'])))):
        raise ValueError('the encoder trace must contain the full matching forward and return sequence')
    forward_q = np.asarray([row['q_observed'] for row in forward])
    back_q = np.asarray([row['q_observed'] for row in back])
    # Preview performs two initial reads, one at the test endpoint and one at
    # the return endpoint. Use exactly the recorded observation at every waypoint.
    samples = iter([forward_q[0],forward_q[0],*forward_q,back_q[0],*back_q,back_q[-1]])
    virtual_now = 0.
    targets, durations, geometry = [], [], {'test':[], 'return':[]}
    wall_start = cpu_start = plan_cpu = plan_wall = 0
    pose_requests = pose_hits = 0

    def wait(duration):
        nonlocal virtual_now
        virtual_now += duration

    def virtual_clock():
        return virtual_now

    clock,sleep = (time.monotonic,time.sleep) if realtime else (virtual_clock,wait)

    def read():
        nonlocal wall_start,cpu_start,pose_requests,pose_hits
        wall_start = time.perf_counter_ns()
        cpu_start = time.thread_time_ns()
        if pose_reuse is not None:
            pose_reuse.cache.clear()
            pose_requests,pose_hits = pose_reuse.requests,pose_reuse.hits
        return next(samples),round(clock()*1e9)

    def plan_target(index, measured):
        nonlocal plan_cpu,plan_wall
        before_wall = time.perf_counter_ns()
        before_cpu = time.thread_time_ns()
        target = planner(index,measured)
        plan_cpu = time.thread_time_ns()-before_cpu
        plan_wall = time.perf_counter_ns()-before_wall
        return target

    def audit(event, **fields):
        if event!='research_waypoint':
            return
        wall = time.perf_counter_ns()-wall_start
        cpu = time.thread_time_ns()-cpu_start
        phase = fields['phase']
        geometry[phase].append([fields[key] for key in ('q_target','tcp','measured_tcp')])
        if phase!='test':
            return
        targets.append(fields['q_target'])
        stages = fields['stages']
        tick_late = fields['tick_ns']-stages['scheduled_tick_ns']
        durations.append(dict(index=fields['index'],sequence=fields['sequence'],wall_ms=wall/1e6,cpu_ms=cpu/1e6,
                              wall_over_cpu_ms=(wall-cpu)/1e6,plan_wall_ms=plan_wall/1e6,plan_cpu_ms=plan_cpu/1e6,
                              tick_lateness_ms=tick_late/1e6,
                              fk_requests=pose_reuse.requests-pose_requests if pose_reuse is not None else None,
                              fk_hits=pose_reuse.hits-pose_hits if pose_reuse is not None else None))

    error = None
    try:
        run_round(plan_data,channel,model,execute=False,read=read,commit=None,begin=lambda:None,audit=audit,
                  stop=lambda:False,period=CONTROL_PERIOD_S,plan_target=plan_target,checked=checked,clock=clock,wait=sleep)
    except ResearchRejected as exc:
        error = str(exc)
    target_q = np.asarray(targets)
    source_q = np.asarray([row['q_target'] for row in forward[:len(targets)]])
    timings = {key:percentiles(row[key] for row in durations) for key in
               ('wall_ms','cpu_ms','wall_over_cpu_ms','plan_wall_ms','plan_cpu_ms','tick_lateness_ms')}
    geometry_identical = all(geometry[phase]==[[row[key] for key in ('q_target','tcp','measured_tcp')] for row in expected]
                             for phase,expected in (('test',forward),('return',back)))
    return dict(completed=error is None,error=error,waypoints=len(targets),expected_waypoints=len(forward),
                geometry_reuse=geometry_reuse,identical_forward_and_return_geometry=geometry_identical,
                identical_to_source=bool(np.array_equal(target_q,source_q)) if targets else None,
                max_difference_from_source_deg=float(np.rad2deg(np.max(np.abs(target_q-source_q)))) if targets else None,
                timings=timings,worst_wall_point=max(durations,key=lambda row:row['wall_ms'],default=None),
                samples=durations)


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('plan',type=Path)
    p.add_argument('events',type=Path)
    p.add_argument('--output',required=True,type=Path)
    p.add_argument('--realtime',action='store_true',help='wait for the plan tick intervals on the host clock')
    p.add_argument('--geometry-reuse',choices=('none','fk','collision','both'),default='none',
                   help='test exact reuse within one waypoint')
    args = p.parse_args()
    result = profile(args.plan,args.events,realtime=args.realtime,geometry_reuse=args.geometry_reuse)
    result.update(plan_sha256=sha256(args.plan),events_sha256=sha256(args.events),
                  scheduler='host monotonic' if args.realtime else 'virtual',
                  cpu_affinity=sorted(os.sched_getaffinity(0)),
                  thread_environment={key:os.environ.get(key) for key in
                                      ('OPENBLAS_NUM_THREADS','OMP_NUM_THREADS','MKL_NUM_THREADS')},
                  method='Replay through run_round using recorded encoder samples. Wall and calling-thread CPU '
                         'time span each test waypoint from mock encoder read to the audit callback. Live encoder '
                         'I/O, final feedback checks and CAN are absent.')
    with args.output.open('x') as handle:
        json.dump(result,handle,indent=2,allow_nan=False)
        handle.write('\n')
    print(args.output.resolve())
    return 0 if result['completed'] else 2


if __name__=='__main__':
    raise SystemExit(main())
