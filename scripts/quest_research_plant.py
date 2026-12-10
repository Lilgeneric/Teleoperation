#!/usr/bin/env python3
"""Fit a joint response and test sensitivity to MOVE_J timing without hardware."""
import argparse
from collections import deque
import json
import math
from pathlib import Path

import numpy as np

from quest_timing_report import percentiles, read_rows


class JointResponse:
    """Hold the latest delayed command and integrate each interval exactly."""

    def __init__(self,initial,initial_t,delay_s,tau_s):
        self.position = np.asarray(initial,dtype=float).copy()
        self.target = self.position.copy()
        self.t = initial_t
        self.delay_s = delay_s
        self.tau_s = tau_s
        if not math.isfinite(delay_s) or delay_s<0 or not math.isfinite(tau_s) or tau_s<=0:
            raise ValueError('invalid actuator response parameters')
        self.commands = deque()

    def command(self,t,q):
        self.commands.append((t+self.delay_s,np.array(q,copy=True)))

    def sample(self,t):
        while self.commands and self.commands[0][0]<=t:
            stamp,target = self.commands.popleft()
            self._advance(max(self.t,stamp))
            self.target = target
        self._advance(t)
        return self.position.copy()

    def _advance(self,t):
        if t<self.t:
            raise ValueError('actuator sample clock moved backward')
        self.position += (self.target-self.position)*-math.expm1(-(t-self.t)/self.tau_s)
        self.t = t


def observations(folder, *, phase='test'):
    commands,feedback = {},{}
    endpoint_phase = {'test':'test_end','return':'start_verified'}[phase]
    for row in read_rows(folder/'events.jsonl'):
        if row['event']=='research_waypoint' and row['phase']==phase:
            if row.get('sent_ns') is not None:
                commands[row['sent_ns']] = row['q_target']
            feedback[row['measured_ns']] = row['q_observed']
        elif row['event']=='research_feedback' and row['phase'] in (phase,endpoint_phase):
            feedback[row['measured_ns']] = row['q']
    if len(commands)<10 or len(feedback)<10:
        raise ValueError(f'{folder}: too few submitted waypoints or feedback samples to fit')
    start = min(feedback)
    times = [(stamp-start)/1e9 for stamp in sorted(feedback)]
    qs = np.array([feedback[stamp] for stamp in sorted(feedback)])
    targets = [((stamp-start)/1e9,commands[stamp]) for stamp in sorted(commands)]
    return times,qs,targets


def residual(record,delay,tau):
    times,observed,targets = record
    plant = JointResponse(observed[0],times[0],delay,tau)
    for t,q in targets:
        plant.command(t,q)
    predicted = np.array([plant.sample(t) for t in times])
    return float(np.square(predicted-observed).sum()),observed.size


def rmse(trials,delay,tau):
    summaries = [residual(trial,delay,tau) for trial in trials]
    return math.degrees(math.sqrt(sum(s for s,_ in summaries)/sum(n for _,n in summaries)))


def rate_limited_error(distance, dt, tau, speed):
    """Remaining distance under proportional response with a velocity cap."""
    linear_time = np.maximum(0., (distance/speed) - tau)
    after_linear = distance - np.minimum(speed,distance/tau)*np.minimum(dt,linear_time)
    return after_linear*np.exp(-np.maximum(0., dt-linear_time)/tau)


def rate_fit_grid(record, delays, constants, speeds):
    """Evaluate the same irregular send/receive clock for all parameter choices."""
    times,observed,targets = record
    shape = (len(constants),len(speeds),observed.shape[1])
    tau = np.asarray(constants)[:,None,None]
    max_speed = np.asarray(speeds)[None,:,None]
    grid = []
    for delay in delays:
        position = np.broadcast_to(observed[0],shape).copy()
        target = observed[0]
        command_stamps = np.array([stamp+delay for stamp,_ in targets])
        summed_error = np.zeros(shape)
        time = times[0]
        command = 0

        def advance(stamp):
            error = target-position
            return target-np.sign(error)*rate_limited_error(np.abs(error),stamp-time,tau,max_speed)

        for sample,q in zip(times,observed):
            while command<len(targets) and command_stamps[command]<=sample:
                stamp = max(time,command_stamps[command])
                position = advance(stamp)
                time = stamp
                target = targets[command][1]
                command += 1
            position = advance(sample)
            time = sample
            summed_error += (position-q)**2
        grid.append(summed_error)
    return np.asarray(grid)


def fit_axis_response(source):
    """Fit rate-limited and uncapped model variants with whole-round holdouts."""
    batch = json.loads((source/'result.json').read_text())
    if not batch['execute'] or not batch['completed']:
        raise ValueError('axis response needs recorded physical rounds with a verified return')
    delays_ms = np.arange(0.,101.,10.)
    constants_ms = np.array([15.,25.,40.,60.,85.,120.,180.,250.,350.])
    speeds_deg_s = np.array([8.,10.,12.,14.,16.,18.,22.,26.,35.,45.,np.inf])
    diagnostics = {}
    for arm in sorted({row['channel'] for row in batch['rounds']}):
        trials = [row for row in batch['rounds'] if row['channel']==arm and row.get('return_verified')]
        if len(trials)<2:
            raise ValueError(f'{arm}: axis response requires at least two complete rounds')
        inputs = [observations(source/row['folder']) for row in trials]
        counts = np.array([len(record[0]) for record in inputs])
        scores = np.asarray([rate_fit_grid(record,delays_ms/1000.,constants_ms/1000.,np.deg2rad(speeds_deg_s))
                             for record in inputs])

        def choose(tune, verify, capped):
            objective = tune if capped else tune[:,:,-1:]
            result = []
            for joint in range(scores.shape[-1]):
                delay,constant,rate = np.unravel_index(objective[...,joint].argmin(),objective.shape[:-1])
                rate = int(rate) if capped else len(speeds_deg_s)-1
                result.append(dict(joint=joint+1,delay_ms=delays_ms[delay],time_constant_ms=constants_ms[constant],
                                   rate_deg_s=None if rate==len(speeds_deg_s)-1 else speeds_deg_s[rate],
                                   validation_rmse_deg=math.degrees(math.sqrt(verify[delay,constant,rate,joint]))))
            return result

        folds = []
        for val,row in enumerate(trials):
            train = np.arange(len(trials))!=val
            tune = scores[train].sum(axis=0)/counts[train].sum()
            verify = scores[val]/counts[val]
            folds.append(dict(held_out_folder=row['folder'],held_out_candidate=row['candidate'],
                              tuned_on=[trial['folder'] for i,trial in enumerate(trials) if train[i]],
                              rate_limited=choose(tune,verify,True),uncapped=choose(tune,verify,False)))
        diagnostics[arm] = folds
    return dict(batch=str(source.resolve()),model=('Delayed zero-order hold, independent first-order joints. '
                'Fit the rate cap and time constant to complete other rounds, then evaluate the held-out round '
                'at its original encoder times. Rates are effective response parameters for this model.'),
                grid=dict(delay_ms=delays_ms.tolist(),time_constant_ms=constants_ms.tolist(),
                          finite_speed_caps_deg_s=speeds_deg_s[:-1].tolist(),includes_uncapped_case=True),
                channels=diagnostics)


def fit(source):
    batch = json.loads((source/'result.json').read_text())
    if not batch['execute'] or not batch['completed']:
        raise ValueError('a successfully completed supervised batch is required')
    report = {}
    for channel in {r['channel'] for r in batch['rounds']}:
        rows = [r for r in batch['rounds'] if r['channel']==channel and r.get('return_verified')]
        turns = sorted({r['turn'] for r in rows})
        if len(turns)<2:
            raise ValueError(f'{channel}: fit requires at least two complete turns')
        tune,validation = [],[]
        for row in rows:
            target = validation if row['turn']==turns[-1] else tune
            target.append(observations(source/row['folder']))
        grid = [(d/1000,t/1000) for d in range(0,121,10) for t in range(5,126,10)]
        (delay,tau) = min(grid,key=lambda pair:rmse(tune,*pair))
        report[channel] = dict(delay_s=delay,tau_s=tau,
                               tune_rmse_deg=rmse(tune,delay,tau),
                               validation_rmse_deg=rmse(validation,delay,tau),
                               validation_immediate_rmse_deg=rmse(validation,0.,.001),
                               tune_turns=turns[:-1],validation_turn=turns[-1])
    return dict(batch=str(source.resolve()),model='Delayed zero-order hold followed by first-order joint response.',
                use='Fit and validation on supervised, bounded, retimed playback: offline sensitivity aid.',
                channels=report)


def compare_cadence(record, response, model, nominal_period_s=None, *, control_ticks=None, completion_floor_ms=0.):
    """Replay the same positions and duration with recorded and evenly spaced sends."""
    from scipy.signal import savgol_filter
    from quest_research_metrics import DT, MAX_GAP, centered_angular_velocity

    measured_t, measured_q, targets = record
    sent_t = np.array([stamp for stamp,_ in targets])
    grid = np.arange(max(measured_t[0],sent_t[0]),min(measured_t[-1],sent_t[-1]),DT)
    if (len(grid)<9 or np.max(np.diff(measured_t))>MAX_GAP or np.max(np.diff(sent_t))>MAX_GAP):
        raise ValueError('cadence comparison requires continuous command and feedback coverage')
    joints = np.array([q for _,q in targets])
    observed = np.column_stack([np.interp(grid,measured_t,v) for v in measured_q.T])

    def replay(times):
        plant = JointResponse(measured_q[0],measured_t[0],response['delay_s'],response['tau_s'])
        for stamp,q in zip(times,joints):
            plant.command(stamp,q)
        return np.array([plant.sample(stamp) for stamp in grid])

    def jerk(q):
        pose = np.asarray([model.pose(v).homogeneous for v in q])
        traces = ((q,3,'joint_rad_s3'),(pose[:,:3,3]*1000,3,'tcp_mm_s3'),
                  (centered_angular_velocity(pose),2,'tcp_angular_rad_s3'))
        return {key:percentiles(np.linalg.norm(savgol_filter(data,7,3,deriv=order,delta=DT,axis=0)[3:-3],
                                               axis=1))['p95'] for data,order,key in traces}

    uniform_t = np.linspace(sent_t[0],sent_t[-1],len(sent_t))
    recorded,uniform = replay(sent_t),replay(uniform_t)
    gaps = np.diff(sent_t)*1000
    report = dict(samples=len(grid),submit_interval_ms=percentiles(gaps),
                  submit_interval_spread_ms=float(np.percentile(gaps,95)-np.percentile(gaps,5)),
                  submit_pauses_over_40_ms=int(np.count_nonzero(gaps>40.)),
                  phase_error_vs_uniform_ms=percentiles((sent_t-uniform_t)*1000),
                  duration_extra_vs_nominal_ms=(float((sent_t[-1]-sent_t[0]-nominal_period_s*(len(sent_t)-1))*1000)
                                                if nominal_period_s is not None else None),
                  modeled_joint_rmse_deg=float(np.rad2deg(np.sqrt(np.mean((recorded-observed)**2)))),
                  jerk_p95=dict(measured=jerk(observed),recorded_schedule=jerk(recorded),uniform_schedule=jerk(uniform)))
    if completion_floor_ms:
        if control_ticks is None or len(control_ticks)!=len(sent_t):
            raise ValueError('cannot model a completion floor without matching control ticks')
        paced = np.maximum(sent_t,control_ticks+completion_floor_ms/1000.)
        paced[[0,-1]] = sent_t[[0,-1]]
        spacing = np.diff(paced)*1000
        if np.any(spacing<=0.):
            raise ValueError('modeled completion floor would reorder submissions')
        report['completion_floor'] = dict(offset_ms=completion_floor_ms,added_mean_ms=float(np.mean(paced-sent_t)*1000),
                                          added_ms=percentiles((paced-sent_t)*1000),interval_ms=percentiles(spacing),
                                          interval_spread_ms=float(np.percentile(spacing,95)-np.percentile(spacing,5)),
                                          modeled_jerk_p95=jerk(replay(paced)))
    return report


def cadence_report(batch_run, fit_path, completion_floor_ms=0.):
    from nero_safe_teleop import CONTROL_PERIOD_S, Model

    batch = json.loads((batch_run/'result.json').read_text())
    if not batch['execute']:
        raise ValueError('physical command and encoder timestamps are required')
    responses = json.loads(fit_path.read_text())['channels']
    model = Model()
    reports = []
    for trial in batch['rounds']:
        if not trial.get('return_verified'):
            continue
        folder = batch_run/trial['folder']
        manifest = json.loads((folder/'manifest.json').read_text())
        plan = manifest.get('research_plan')
        period = None
        if plan and Path(plan).is_file():
            period = CONTROL_PERIOD_S*json.loads(Path(plan).read_text()).get('time_scale',1.)
        response = responses[trial['channel']]
        record = observations(folder)
        ticks = None
        if completion_floor_ms:
            controlled = sorted((r['sent_ns'],r['tick_ns']) for r in read_rows(folder/'events.jsonl')
                                if r['event']=='research_waypoint' and r['phase']=='test' and r['sent_ns'] is not None)
            if len(controlled)!=len(record[2]):
                raise ValueError(f'{folder}: control ticks do not align with the submitted sequence')
            ticks = np.asarray([stamp for stamp,_ in record[2]])+np.asarray([tick-sent for sent,tick in controlled])*1e-9
        reports.append(dict(channel=trial['channel'],folder=trial['folder'],candidate=trial['candidate'],
                            nominal_period_s=period,**compare_cadence(record,response,model,period,control_ticks=ticks,
                                                                    completion_floor_ms=completion_floor_ms)))
    if not reports:
        raise ValueError('no physical rounds with verified return')
    return dict(batch=str(batch_run.resolve()),response_fit=str(fit_path.resolve()),complete_batch=batch['completed'],
                method='Hold commands and replay duration fixed. Move only the timestamps to an even grid. '
                       'Project the fitted first-order response through FK. Compare on a common 50 Hz grid '
                       'with a centered seven-point cubic Savitzky-Golay derivative. '
                       'Recordings stop at the last forward submission. A completion floor delays early interior '
                       'submissions only, preserving first and last sends and assuming unchanged workload. '
                       'Results measure model sensitivity.',rounds=reports)


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('batch_run',type=Path)
    p.add_argument('--output',type=Path,required=True)
    mode = p.add_mutually_exclusive_group()
    mode.add_argument('--cadence-model',type=Path,help='use an existing response fit to test command timing sensitivity')
    mode.add_argument('--axis-response',action='store_true',help='compare capped and uncapped per-axis fits with whole-round holdouts')
    p.add_argument('--completion-floor-ms',type=float,default=0.,help='model an absolute lower bound after each control tick')
    args = p.parse_args()
    if not 0<=args.completion_floor_ms<20. or (args.completion_floor_ms and not args.cadence_model):
        p.error('completion floor must be below 20 ms and requires --cadence-model')
    if args.cadence_model:
        result = cadence_report(args.batch_run,args.cadence_model,args.completion_floor_ms)
    elif args.axis_response:
        result = fit_axis_response(args.batch_run)
    else:
        result = fit(args.batch_run)
    with args.output.open('x') as stream:
        json.dump(result,stream,indent=2,allow_nan=False)
        stream.write('\n')
    print(args.output.resolve())


if __name__=='__main__':
    main()
