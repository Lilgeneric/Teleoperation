#!/usr/bin/env python3
"""Simulate paired MOVE_J timing with models validated on physical single-arm logs."""

import argparse
import hashlib
import json
import math
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation

from auto_research_teleop import configured_model, sha256
from nero_feedback import JOINT_IDS, SOFT_LIMITS
from nero_research_round import ENDPOINT_DWELL_S, ENDPOINT_TIMEOUT_S, Limits, START_TOL_M, START_TOL_RAD
from quest_bimanual_scope import plan_wrist_scopes, route_corridor
from nero_safe_teleop import CONTROL_PERIOD_S
from quest_bimanual_pilot import paired_geometry
from quest_calibrate import installed_mounts
from quest_episode import CHANNELS, document
from quest_research_metrics import motion_lag, pose_tracking_errors, trace_dynamics, window_excursion
from quest_research_plant import JointResponse, observations, rate_fit_grid
from quest_swept_motion import joint_box_mesh_travel
from quest_timing_report import percentiles, read_rows


PERIOD_NS = round(CONTROL_PERIOD_S*1e9)
DEADLINE_NS = 2*PERIOD_NS


def response_fit(records):
    """Fit equally weighted whole trajectories and test each untouched trajectory."""
    if len(records)<2:
        raise ValueError('response fit needs at least two verified trajectories per arm')
    delays = np.arange(0.,.101,.01)
    constants = np.array([5.,10.,15.,25.,40.,60.,85.,120.,180.,250.,350.])/1000.
    scores = np.stack([rate_fit_grid(record,delays,constants,[np.inf])[:,:,0,:]/len(record[0])
                       for _,record in records])

    def parameters(cost, mode):
        if mode=='shared':
            best = np.unravel_index(cost.mean(axis=-1).argmin(),cost.shape[:2])
            return np.full(7,best[0]),np.full(7,best[1])
        best = cost.reshape((-1,7)).argmin(axis=0)
        return np.unravel_index(best,cost.shape[:2])

    folds = []
    for i,(name,_) in enumerate(records):
        train = scores[np.arange(len(records))!=i].mean(axis=0)
        chosen = {mode:parameters(train,mode) for mode in ('shared','per-axis')}
        mse = {mode:scores[i,delay,tau,np.arange(7)] for mode,(delay,tau) in chosen.items()}
        folds.append(dict(held_out_clip=name,fit_clips=[c for j,(c,_) in enumerate(records) if j!=i],
                          rmse_deg={mode:float(np.rad2deg(np.sqrt(errors.mean()))) for mode,errors in mse.items()},
                          per_joint_rmse_deg={mode:np.rad2deg(np.sqrt(errors)).tolist() for mode,errors in mse.items()}))
    held_out = {mode:math.sqrt(sum(row['rmse_deg'][mode]**2 for row in folds)/len(folds))
                for mode in ('shared','per-axis')}
    mode = min(held_out,key=held_out.get)
    d,t = parameters(scores.mean(axis=0),mode)
    return dict(selected=mode,delay_s=delays[d].tolist(),tau_s=constants[t].tolist(),
                held_out_rmse_deg=held_out,folds=folds)


def fit_archive(archive):
    acceptance = json.loads(archive.read_text())
    records = {arm:[] for arm in CHANNELS}
    returns = {arm:[] for arm in CHANNELS}
    sdk_ms = {arm:[] for arm in CHANNELS}
    evidence = {}
    for row in acceptance['clips']:
        clip,arm = row['clip'],row['channel']
        path = Path(row['events']).resolve()
        manifest = json.loads((path.parent/'manifest.json').read_text())
        if (row['return_verified'] is not True or manifest['mode']!='live'
                or manifest['channel']!=arm or not manifest['research_return_verified']
                or not manifest['actions_applied_to_robot'] or clip in evidence):
            raise ValueError(f'{clip}: response fitting requires unique, physically verified round trips')
        records[arm].append((clip,observations(path.parent)))
        returns[arm].append((clip,observations(path.parent,phase='return')))
        evidence[clip] = dict(events=str(path),sha256=sha256(path))
        for event in read_rows(path):
            if event['event']=='research_waypoint' and event['sent_ns'] is not None:
                stamps = event['stages']
                duration = stamps['sdk_end_ns']-stamps['sdk_start_ns']
                if duration<=0:
                    raise ValueError(f'{clip}: inconsistent physical SDK timing')
                sdk_ms[arm].append(duration/1e6)
    models = {arm:response_fit(records[arm]) for arm in CHANNELS}
    for arm,model in models.items():
        model['independent_return_validation'] = []
        for clip,(stamps,observed,targets) in returns[arm]:
            plant = AxisResponse(observed[0],stamps[0],model,0.)
            for stamp,q in targets:
                plant.command(stamp,q)
            replay = np.array([plant.sample(stamp) for stamp in stamps])
            rmse = float(np.rad2deg(np.sqrt(np.mean((observed-replay)**2))))
            model['independent_return_validation'].append(dict(clip=clip,rmse_deg=rmse,samples=len(stamps)))
    return dict(acceptance=str(archive.resolve()),acceptance_sha256=sha256(archive),logs=evidence,
                implementation_sha256=sha256(Path(__file__)),models=models,
                sdk_duration_ms={arm:percentiles(x) for arm,x in sdk_ms.items()},
                sdk_sample_count={arm:len(x) for arm,x in sdk_ms.items()})


class AxisResponse:
    def __init__(self, initial, start_s, fitted, extra_delay_s):
        self.joints = [JointResponse([q],start_s,d+extra_delay_s,t)
                       for q,d,t in zip(initial,fitted['delay_s'],fitted['tau_s'])]

    def command(self, seconds, target):
        for joint,value in zip(self.joints,target):
            joint.command(seconds,[value])

    def sample(self, seconds):
        return np.array([joint.sample(seconds)[0] for joint in self.joints])


def build_timing(rows):
    if len(rows)<2:
        raise ValueError('paired preview has too few waypoints')
    epoch = rows[0]['due_ns']
    due = np.array([r['due_ns']-epoch for r in rows],dtype=np.int64)
    ready = np.array([r['ready_ns']-epoch for r in rows],dtype=np.int64)
    if (not np.array_equal(due,np.arange(len(rows))*PERIOD_NS)
            or np.any(ready<due) or np.any(ready>=due+DEADLINE_NS) or np.any(np.diff(ready)<=0)):
        raise ValueError('paired preview violates its shared clock or deadline')
    taps = {}
    for arm in CHANNELS:
        read_ns = np.array([r['arms'][arm]['read_ns']-epoch for r in rows],dtype=np.int64)
        sample_ns = np.array([r['arms'][arm]['measured_ns']-epoch for r in rows],dtype=np.int64)
        if np.any(read_ns>ready) or np.any(sample_ns>read_ns) or np.any(np.diff(sample_ns)<0):
            raise ValueError(f'{arm}: inconsistent passive encoder availability clock')
        taps[arm] = read_ns,sample_ns
    return due,ready,taps


def verify_targets(rows, plan, trial):
    digest = hashlib.sha256()
    forward = len(plan['forward_rad']['can1'])
    routes = {arm:np.array(plan['forward_rad'][arm]+plan['return_rad'][arm][1:]) for arm in CHANNELS}
    if any(v.shape!=(len(rows),7) or not np.isfinite(v).all() for v in routes.values()):
        raise ValueError('paired logs do not cover both full waypoint sequences')
    for i,r in enumerate(rows):
        if r['tick']!=i or r['phase']!=('outbound' if i<forward else 'return'):
            raise ValueError('missing or misordered paired waypoint')
        for arm,q in routes.items():
            if not np.array_equal(q[i],r['arms'][arm]['target_q_rad']):
                raise ValueError(f'{arm} differs from the archived paired target at tick {i}')
            digest.update(q[i].astype('<f8',copy=False).tobytes())
    if digest.hexdigest()!=trial['target_sha256']:
        raise ValueError('paired target digest differs from the preview result')
    return routes,forward


def settle(plants, targets, corridors, start_ns, encoder_age_ns):
    """Require both modeled encoders in tolerance for the existing endpoint dwell."""
    stable_since = None
    peaks = {arm:dict(joint_deg=0.,tcp_mm=0.) for arm in CHANNELS}
    reference = {arm:corridors[arm].model.pose(target).translation for arm,target in targets.items()}
    stamps = range(int(start_ns),int(start_ns+ENDPOINT_TIMEOUT_S*1e9)+1,PERIOD_NS)
    for stamp in stamps:
        inside = True
        for arm in CHANNELS:
            q = plants[arm].sample((stamp-encoder_age_ns[arm])/1e9)
            p = corridors[arm].check(q,measured=True).translation
            joint = float(np.max(np.abs(q-targets[arm])))
            tcp = float(np.linalg.norm(p-reference[arm]))
            inside &= joint<=START_TOL_RAD and tcp<=START_TOL_M
            peaks[arm]['joint_deg'] = max(peaks[arm]['joint_deg'],math.degrees(joint))
            peaks[arm]['tcp_mm'] = max(peaks[arm]['tcp_mm'],tcp*1000.)
        stable_since = (stamp if stable_since is None else stable_since) if inside else None
        if stable_since is not None and stamp-stable_since>=round(ENDPOINT_DWELL_S*1e9):
            return dict(verified=True,settled_ms=(stable_since-start_ns)/1e6,dwell_verified_ms=(stamp-start_ns)/1e6,
                        error_before_settling=peaks)
    return dict(verified=False,error_before_settling=peaks)


def tracking(arm, corridor, q, due, completion, fit, extra_delay, stop_tick):
    plant = AxisResponse(q[0],0.,fit,extra_delay)
    for stamp,target in zip(completion,q):
        plant.command(stamp/1e9,target)
    reference, predicted = {},{}
    for stamp,target in zip(due,q):
        actual = plant.sample(stamp/1e9)
        reference[stamp] = (target,corridor.model.pose(target).homogeneous)
        predicted[stamp] = (actual,corridor.model.pose(actual).homogeneous)
    measured_q, measured_tcp = (np.asarray(values) for values in zip(*predicted.values()))
    rotations = Rotation.from_matrix(measured_tcp[:,:3,:3])
    omega = (rotations[1:]*rotations[:-1].inv()).as_rotvec()/CONTROL_PERIOD_S
    dynamics = trace_dynamics(measured_tcp[:,:3,3]*1000.,measured_q,omega)
    return dict(arm=arm,errors=pose_tracking_errors(reference,predicted),lag=motion_lag(reference,predicted),
                dynamics_50hz={key:percentiles(values) for key,values in dynamics.items()},
                after_terminal_input=window_excursion(measured_tcp[stop_tick:]))


def simulate(routes, forward, dwell, timing, corridors, fit, sdk_ms, floor_ms, extra_delay_s, *,
             with_tracking=True, report_joint_delta=False):
    due,ready,taps = timing
    poses = {arm:[corridors[arm].model.pose(q) for q in route] for arm,route in routes.items()}
    step_time = {arm:[0]+[math.ceil(corridors[arm].minimum_step_time(a,b,x,y)*1e9)
                         for a,b,x,y in zip(q,q[1:],poses[arm],poses[arm][1:])] for arm,q in routes.items()}
    duration = {arm:round(sdk_ms[arm]*1e6) for arm in CHANNELS}
    offset = dict(zip(CHANNELS,np.cumsum([duration[arm] for arm in CHANNELS])))
    plants = {arm:AxisResponse(q[0],min(0.,taps[arm][1][0]/1e9),fit[arm],extra_delay_s)
              for arm,q in routes.items()}
    completions = {arm:[] for arm in CHANNELS}
    lead = {arm:[] for arm in CHANNELS}
    age = {arm:[] for arm in CHANNELS}
    encoder_age_ns = {}
    joint_delta = {arm:np.zeros(7) for arm in CHANNELS}
    turn_error = {}
    turn_stable_since = None
    turn_stable_ns = 0
    rejection = None
    for i,(scheduled,prepared) in enumerate(zip(due,ready)):
        release = max(prepared,scheduled+round(floor_ms*1e6))
        if i:
            release = max(release,completions[CHANNELS[-1]][-1],
                          *(completions[arm][-1]+step_time[arm][i]-offset[arm] for arm in CHANNELS))
        done = {arm:int(release+offset[arm]) for arm in CHANNELS}
        if max(done.values())>=scheduled+DEADLINE_NS:
            rejection = dict(tick=i,reason='shared deadline leaves insufficient time for both SDK writes',
                             modeled_completion_ms=float((max(done.values())-scheduled)/1e6))
            break
        turn_stamps = []
        turn_inside = True
        for arm in CHANNELS:
            read_ns,sample_ns = taps[arm]
            prior = np.searchsorted(read_ns,release,side='right')-1
            sample = sample_ns[prior] if prior>=0 else None
            if sample is None or not 0<=release-sample<round(SOFT_LIMITS[JOINT_IDS[-1]]*1e9):
                rejection = dict(tick=i,arm=arm,reason='missing or stale encoder before paired release')
                break
            age[arm].append(float((release-sample)/1e6))
            encoder_age_ns[arm] = int(release-sample)
            corridor = corridors[arm]
            q = plants[arm].sample(sample/1e9)
            target = routes[arm][i]
            if report_joint_delta:
                joint_delta[arm] = np.maximum(joint_delta[arm],np.abs(q-target))
            ratio = float(np.max(np.abs(target-q)/(corridor.model.joint_speed*2*CONTROL_PERIOD_S)))
            lead[arm].append(ratio)
            try:
                corridor.check(q,measured=True)
                corridor.check_latest_feedback(q,q,target,2*CONTROL_PERIOD_S)
                corridor.path(q,target,measured=True)
            except (RuntimeError,ValueError) as error:
                rejection = dict(tick=i,arm=arm,reason=str(error),lead_ratio=ratio)
                break
            if forward-dwell-1<=i<forward:
                joint = float(np.max(np.abs(q-routes[arm][forward-1])))
                tcp = float(np.linalg.norm(corridor.model.pose(q).translation-poses[arm][forward-1].translation))
                turn_error[arm] = dict(joint_deg=math.degrees(joint),tcp_mm=tcp*1000.)
                turn_inside &= joint<=START_TOL_RAD and tcp<=START_TOL_M
                turn_stamps.append(int(sample))
        if rejection:
            break
        if turn_stamps:
            turn_stable_since = (max(turn_stamps) if turn_stable_since is None else turn_stable_since) if turn_inside else None
            turn_stable_ns = max(0,min(turn_stamps)-turn_stable_since) if turn_stable_since is not None else 0
        if i==forward-1 and turn_stable_ns<round(ENDPOINT_DWELL_S*1e9):
            rejection = dict(tick=i,reason='outbound endpoint did not remain in tolerance for both arms',
                             stable_ms=turn_stable_ns/1e6)
            break
        # Both arms must pass all checks before either virtual command is applied.
        for arm in CHANNELS:
            plants[arm].command(done[arm]/1e9,routes[arm][i])
            completions[arm].append(done[arm])
    accepted = len(completions[CHANNELS[0]])
    outcome = dict(accepted_pairs=accepted,planned_pairs=len(due),rejection=rejection,
                   endpoint_before_return=turn_error,endpoint_shared_stable_ms=turn_stable_ns/1e6,return_check=None,
                   max_lead_ratio={arm:max(lead[arm],default=None) for arm in CHANNELS},
                   feedback_age_ms={arm:percentiles(age[arm]) for arm in CHANNELS})
    if accepted:
        last_completions = np.asarray(completions[CHANNELS[-1]],dtype=np.int64)
        intervals = np.diff(last_completions)/1e6
        outcome.update(modeled_pair_completion_delay_ms=percentiles((last_completions-due[:accepted])/1e6),
                       modeled_completion_intervals_ms=percentiles(intervals),
                       modeled_pauses_over_40_ms=int(np.count_nonzero(intervals>40.)))
    if accepted==len(due):
        try:
            outcome['return_check'] = settle(plants,{arm:q[-1] for arm,q in routes.items()},corridors,
                                             last_completions[-1],encoder_age_ns)
        except (ValueError,RuntimeError) as error:
            outcome['rejection'] = dict(tick=len(due),reason=str(error))
        if with_tracking and outcome['return_check'] and outcome['return_check']['verified']:
            outcome['tracking'] = {arm:tracking(arm,corridors[arm],routes[arm][:forward],due[:forward],
                                                completions[arm][:forward],fit[arm],extra_delay_s,
                                                forward-dwell-1) for arm in CHANNELS}
    outcome['complete'] = bool(outcome['return_check'] and outcome['return_check']['verified'])
    if report_joint_delta:
        outcome['maximum_encoder_to_target_joint_delta_rad'] = {arm:q.tolist() for arm,q in joint_delta.items()}
    return outcome


def compare(preview, fit, floors_ms, geometry, *, swept_envelope=None):
    report_path = preview/'result.json'
    report = json.loads(report_path.read_text())
    if not report['completed'] or report['execute'] or any(report['transmitted_frames'].values()):
        raise ValueError('paired comparison requires a completed passive CAN preview')
    plan_path = Path(report['plan'])
    if sha256(plan_path)!=report['plan_sha256']:
        raise ValueError('paired plan changed after the preview')
    plan = json.loads(plan_path.read_text())
    analysis_only = bool(plan.get('analysis_only'))
    if analysis_only and report.get('analysis_only') is not True:
        raise ValueError('full-route response requires a completed analysis-only passive preview')
    if swept_envelope is not None:
        envelope = json.loads(swept_envelope.read_text())
        if (not analysis_only or envelope['analysis_only'] is not True or envelope['motion_output'] is not False
                or envelope['plan_sha256']!=report['plan_sha256']):
            raise ValueError('swept envelope differs from the analysis-only preview plan')
    limits = Limits(**plan['limits'])
    wrist_scopes = plan_wrist_scopes(plan)
    corridors = {}
    transforms = installed_mounts()
    for arm in CHANNELS:
        if not np.array_equal(transforms[arm],plan['mounts'][arm]):
            raise ValueError('mount calibration changed after the paired preview')
        manifest = Path(plan['source'])/arm/'manifest.json'
        if sha256(manifest)!=plan['source_arms'][arm]['manifest_sha256']:
            raise ValueError('device settings changed after the preview')
        model = configured_model(json.loads(manifest.read_text()))
        if not model.certify_adjacent_clearance():
            raise ValueError('no adjacent mesh clearance proof for modeled path checks')
        corridors[arm] = route_corridor(model,plan['forward_rad'][arm][0],limits,wrist_scopes.get(arm))
    holds = {arm:np.asarray(plan['forward_rad'][arm][:1]) for arm in CHANNELS}
    _,_,hold_clearance = paired_geometry(corridors,holds,transforms)
    mesh_boxes = {}
    for arm in CHANNELS:
        q = np.asarray(plan['forward_rad'][arm]+plan['return_rad'][arm][1:])
        # Each first-order axis stays in the convex hull of its start and queued targets.
        # Include the existing per-axis HOLD tolerance in this displacement envelope.
        excursion = np.max(np.abs(q-q[0]),axis=0)+START_TOL_RAD
        bounds = joint_box_mesh_travel(corridors[arm].model,excursion)
        mesh_boxes[arm] = dict(joint_deg=np.rad2deg(excursion).tolist(),mesh_travel_mm=bounds,
                               maximum_mesh_travel_mm=max(bounds.values()))
    separation = hold_clearance-sum(box['maximum_mesh_travel_mm'] for box in mesh_boxes.values())
    if separation<=0. and not analysis_only:
        raise ValueError('no independent-phase clearance under the modeled encoder joint boxes')
    cases = []
    for trial in report['rounds']:
        if geometry is not None and trial['geometry']!=geometry:
            continue
        log = preview/trial['events']
        rows = [r for r in read_rows(log) if r['event']=='paired_waypoint']
        routes,forward = verify_targets(rows,plan,trial)
        timing = build_timing(rows)
        for label,extra,stat in (('fitted',0.,'p95'),('delay-plus-20-ms',.020,'p99')):
            sdk_ms = {arm:fit['sdk_duration_ms'][arm][stat] for arm in CHANNELS}
            for pace in (0.,*floors_ms):
                outcome = simulate(routes,forward,plan['dwell_ticks'],timing,corridors,fit['models'],sdk_ms,pace,extra,
                                   report_joint_delta=analysis_only)
                if analysis_only:
                    # Keep the commanded path boundary, then subtract a conservative mesh displacement
                    # induced by the largest modeled feedback-to-target offsets in this scenario.
                    travel = {}
                    for arm in CHANNELS:
                        delta = outcome['maximum_encoder_to_target_joint_delta_rad'][arm]
                        travel[arm] = joint_box_mesh_travel(corridors[arm].model,delta)
                    maximum_travel = {arm:max(meshes.values()) for arm,meshes in travel.items()}
                    outcome['modeled_sample_mesh_deviation_bound_mm'] = maximum_travel
                    outcome['modeled_linear_feedback_peer_clearance_mm'] = (
                        plan['peer_clearance_roundtrip']['lower_mm']-sum(maximum_travel.values()))
                    if swept_envelope is not None:
                        gaps = []
                        for pair in envelope['peer_pairs']:
                            padding = travel['can1'][pair['left']]+travel['can0'][pair['right']]
                            axis = np.asarray(pair['axis_margins_mm'])-padding
                            gaps.append(float(np.linalg.norm(np.maximum(axis,0.))))
                        outcome['modeled_aabb_feedback_peer_clearance_lower_mm'] = min(gaps)
                cases.append(dict(repeat=trial['repeat'],geometry=trial['geometry'],scenario=label,
                                  release_floor_ms=pace,sdk_duration_ms=sdk_ms,preview_log_sha256=sha256(log),**outcome))
    if not cases:
        raise ValueError('preview has no rounds for the selected geometry mode')
    result = dict(preview=str(preview.resolve()),preview_sha256=sha256(report_path),analysis_only=analysis_only,
                  modeled_encoder_joint_boxes=mesh_boxes,modeled_peer_clearance_lower_mm=separation,cases=cases)
    if swept_envelope is not None:
        result['swept_envelope'] = dict(path=str(swept_envelope.resolve()),sha256=sha256(swept_envelope))
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    sub = parser.add_subparsers(dest='action',required=True)
    fit = sub.add_parser('fit',help='fit and validate from accepted physical round trips')
    fit.add_argument('acceptance',type=Path)
    run = sub.add_parser('compare',help='simulate both encoder and virtual submission clocks')
    run.add_argument('fit',type=Path)
    run.add_argument('preview',type=Path,nargs='+')
    run.add_argument('--floor-ms',type=float,action='append',help='positive pacing floor to compare against zero')
    run.add_argument('--geometry',choices=('full','certified'),help='use only this preview geometry mode')
    run.add_argument('--swept-envelope',type=Path,help='expand each nominal full-route mesh envelope by modeled feedback')
    for action in (fit,run):
        action.add_argument('--output',type=Path,required=True)
    args = parser.parse_args()
    if args.output.exists():
        parser.error('use a new output file')
    if args.action=='fit':
        result = fit_archive(args.acceptance)
    else:
        floors_ms = list(dict.fromkeys(args.floor_ms or [10.]))
        if any(not 0.<floor<20. for floor in floors_ms):
            parser.error('shared release floor must be between 0 and 20 ms')
        fitted = json.loads(args.fit.read_text())
        result = dict(simulated=True,execute=False,fit=str(args.fit.resolve()),fit_sha256=sha256(args.fit),
                      implementation_sha256=sha256(Path(__file__)),
                      method=('Replay both candidate clocks and passive encoder availability chronologies. '
                              'Commands incur sequential SDK durations measured on separate physical rounds. '
                              'Encoders are fitted independent delayed first-order axes. Added 20 ms response '
                              'delay and p99 SDK durations are a sensitivity case, not a hardware bound.'),
                      results=[compare(path,fitted,floors_ms,args.geometry,swept_envelope=args.swept_envelope)
                               for path in args.preview])
    document(args.output,result)
    print(args.output.resolve(),flush=True)


if __name__=='__main__':
    main()
