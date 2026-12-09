#!/usr/bin/env python3
"""Estimate measured feedback headroom for complete qualified read-only replay paths."""

import argparse
import json
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation

from auto_research_teleop import configured_model
from nero_research_round import Corridor, Limits, MeshEnvelope, SWEEP_DIRECTIONS
from nero_safe_teleop import CONTROL_PERIOD_S, load_site_rotation
from quest_episode import document
from quest_research_batch import load_batch
from quest_research_metrics import motion_lag, pose_tracking_errors
from quest_research_plant import JointResponse, observations, rmse
from quest_timing_report import percentiles, read_rows


def measured_record(folder):
    batch = json.loads((folder/'result.json').read_text())
    if not batch['execute'] or not batch['completed']:
        raise ValueError('a completed physical pilot is required')
    rounds = []
    for trial in batch['rounds']:
        if not trial['return_verified']:
            raise ValueError('a physical pilot lacks a verified return')
        path = folder/trial['folder']
        trust = observations(path)
        feedback_age = [(row.get('stages',{}).get('initial_feedback_ns',row['tick_ns'])-row['measured_ns'])*1e-6
                        for row in read_rows(path/'events.jsonl')
                        if row['event']=='research_waypoint' and row['phase']=='test']
        rounds.append((trial['channel'],trust,feedback_age))
    return rounds


def fit_response(records):
    fit_grid = [(delay/1000.,tau/1000.) for delay in range(0,76,5) for tau in range(5,101,5)]
    holdout = []
    for i in range(len(records)):
        tune = [record for j,record in enumerate(records) if j!=i]
        best = min(fit_grid,key=lambda params:rmse(tune,*params))
        holdout.append(dict(tune_delay_s=best[0],tune_tau_s=best[1],holdout_rmse_deg=rmse([records[i]],*best)))
    delay,tau = min(fit_grid,key=lambda params:rmse(records,*params))
    return dict(delay_s=delay,tau_s=tau,rmse_deg=rmse(records,delay,tau),leave_one_pilot_out=holdout)


def modeled_phase(model,targets,period,feedback_age,delay,tau,*,origin,tracking_start=None,mesh=None):
    clock = np.arange(len(targets))*period
    simulated = JointResponse(targets[0],-feedback_age,delay,tau)
    for stamp,q in zip(clock,targets):
        simulated.command(stamp,q)
    encoder_clock = clock-feedback_age
    if tracking_start is None:
        measured = np.asarray([simulated.sample(stamp) for stamp in encoder_clock])
    else:
        settling = clock[-1]+period*np.arange(1,1+round(.30/period))
        pose_clock = np.unique(np.r_[encoder_clock,clock,settling])
        all_positions = np.asarray([simulated.sample(stamp) for stamp in pose_clock])
        measured = all_positions[np.searchsorted(pose_clock,encoder_clock)]
    ratios = np.abs(targets-measured)/(2*CONTROL_PERIOD_S*model.joint_speed)
    tick,joint = np.unravel_index(np.argmax(ratios),ratios.shape)
    command_offset = np.rad2deg(np.max(np.abs(targets-origin)))
    measured_offset = np.rad2deg(np.max(np.abs(measured-origin)))
    result = dict(maximum_lead_ratio=float(ratios[tick,joint]),maximum_lead_tick=int(tick),joint=int(joint+1),
                  ticks_over_hard_lead=int(np.count_nonzero(ratios.max(axis=1)>1.)),
                  command_peak_from_hold_deg=float(command_offset),modeled_peak_from_hold_deg=float(measured_offset))
    if mesh is not None:
        sweep = np.stack([mesh.displacement_mm(q) for q in measured])
        peak = sweep.max(axis=0)
        result['modeled_mesh_samples'] = dict(peak_mm=dict(zip(SWEEP_DIRECTIONS,peak.tolist())),
                   minimum_stop_margin_mm=dict(zip(SWEEP_DIRECTIONS,(mesh.limits_mm-peak).tolist())),
                   ticks_over_stop=int(np.count_nonzero(np.any(sweep>mesh.limits_mm,axis=1))))
    if tracking_start is not None:
        times = np.rint(clock[tracking_start:]*1e9).astype(np.int64)
        command = targets[tracking_start:]
        output = all_positions[np.searchsorted(pose_clock,clock[tracking_start:])]
        reference = {t:(q,model.pose(q).homogeneous) for t,q in zip(times,command)}
        response = {t:(q,model.pose(q).homogeneous) for t,q in zip(times,output)}
        tail = all_positions[np.searchsorted(pose_clock,np.r_[clock[-1],settling])]
        tail_pose = np.stack([model.pose(q).homogeneous for q in tail])
        tail_rotation = Rotation.from_matrix(tail_pose[:,:3,:3])
        result['test_tracking'] = dict(
            errors=pose_tracking_errors(reference,response),lag=motion_lag(reference,response),
            tail_mm=float(1000.*np.linalg.norm(tail_pose[:,:3,3]-tail_pose[0,:3,3],axis=1).max()),
            tail_deg=float(np.rad2deg((tail_rotation[0].inv()*tail_rotation).magnitude().max())))
    return result


def analyze_plan(folder,pilot_rounds,pilot_models,with_tracking=False,with_sweep=False):
    batch,digest = load_batch(folder)
    (entry,) = batch['plans']
    plan = json.loads((folder/entry['file']).read_text())
    if not plan.get('zero_motion_only'):
        raise ValueError('provide the qualified full read-only replay')
    source = json.loads((Path(plan['source_experiment'])/'experiment.json').read_text())
    model = configured_model(source['device_manifest'][plan['channel']])
    q = np.asarray(plan['q_rad'])
    corridor = Corridor(model,q[0],Limits(**plan['limits']))
    channel = plan['channel']
    mesh = None
    if with_sweep:
        mesh = MeshEnvelope(model,q[0],load_site_rotation(channel)[:,1],plan['mesh_stop_mm'])
    if channel not in pilot_models:
        same_arm = [record for arm,*record in pilot_rounds if arm==channel]
        if len(same_arm)<2:
            raise ValueError('two independently completed physical pilots of this arm are required')
        fit = fit_response([observation for observation,ages in same_arm])
        ages = percentiles([age for observation,group in same_arm for age in group])
        pilot_models[channel] = fit,ages
    fit,ages = pilot_models[channel]
    age = max(0.,ages['p95'])/1000.
    tracking_start = None
    if with_tracking:
        qualification = json.loads((folder.parent/'qualification.json').read_text())
        if qualification['whole_tick_count']!=len(q):
            raise ValueError('qualification length differs from the read-only plan')
        tracking_start = qualification['test_start_tick']
        if not 0<=tracking_start<len(q)-8:
            raise ValueError('qualification has too few test samples to measure tracking')
    scenarios = []
    for label,additional in (('fitted',0.),('20-ms-extra-drive-delay',.020),('40-ms-extra-drive-delay',.040)):
        delay = fit['delay_s']+additional
        tau = fit['tau_s']
        forward = modeled_phase(model,q,CONTROL_PERIOD_S,age,delay,tau,origin=q[0],tracking_start=tracking_start,mesh=mesh)
        backward = modeled_phase(model,q[::-1],2*CONTROL_PERIOD_S,age,delay,tau,origin=q[0],mesh=mesh)
        scenarios.append(dict(label=label,forward=forward,return_path=backward))
    poses = [model.pose(point) for point in q]
    minimum_sent_interval = [corridor.minimum_step_time(a,b,x,y)*1000.
                             for a,b,x,y in zip(q,q[1:],poses,poses[1:])]
    return dict(clip=plan['source_clip_id'],arm=plan['channel'],batch_sha256=digest,fit=fit,
                measured_pilot_encoder_age_ms=ages,minimum_inter_submit_ms=percentiles(minimum_sent_interval),
                minimum_joint_target_headroom_deg=plan['limits']['joint_deg']-float(np.rad2deg(np.abs(q-q[0]).max())),
                scenarios=scenarios)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('preview_batch',type=Path,nargs='+')
    parser.add_argument('--pilot',type=Path,action='append',required=True)
    parser.add_argument('--output',type=Path,required=True)
    parser.add_argument('--with-tracking',action='store_true',
                        help='also model TCP error, phase delay and tail over the 300 ms endpoint hold')
    parser.add_argument('--with-sweep',action='store_true',
                        help='also screen modeled encoder poses against the plan’s directional mesh stop values')
    args = parser.parse_args()
    pilots = [record for folder in args.pilot for record in measured_record(folder)]
    models = {}
    report = dict(method=('Offline sensitivity of the existing 40 ms encoder lead guard. Fit a delayed '
                          'first-order joint response to real short entry pilots and validate across pilots. '
                          'The full path uses measured pilot p95 encoder age and nominal 20/40 ms submission '
                          'intervals. Extra response latency is a sensitivity case. Optional mesh checks use '
                          'modeled samples at the planned encoder times, with the original HOLD as origin.'),
                  pilots=[str(folder.resolve()) for folder in args.pilot],
                  results=[analyze_plan(folder,pilots,models,args.with_tracking,args.with_sweep) for folder in args.preview_batch])
    document(args.output,report)


if __name__=='__main__':
    main()
