#!/usr/bin/env python3
"""Check a paired Quest route on one clock with strictly passive CAN feedback."""

import argparse
from contextlib import ExitStack, contextmanager
from dataclasses import dataclass
import fcntl
import hashlib
import json
from pathlib import Path
import signal
import subprocess
from threading import Event
import time

import can
import numpy as np
from pyAgxArm import ArmModel, resolve_firmware_profile

from auto_research_teleop import configured_model, sha256
from nero_drive_check import DriveFeedbackError, snapshot, startup_problem
from nero_faults import DriveFault, DriverFaultMonitor, motion_inhibit_reason
from nero_feedback import FeedbackGate, JOINT_IDS, REQUIRED_IDS, SOFT_LIMITS
from nero_gripper import GRIPPER_ID, GripperFaultMonitor
from nero_pair_dispatch import GUARDED_PREPARATION_LEAD_NS, EncoderSample, PairRejected, wait_until
from nero_readonly import connect_guarded
from nero_research_round import ENDPOINT_DWELL_S, Limits, ResearchAuditLog, START_TOL_M, START_TOL_RAD
from nero_safe_teleop import CONTROL_PERIOD_S, vector7
from quest_bimanual_pilot import paired_geometry, peak_joint_acceleration
from quest_bimanual_scope import plan_wrist_scopes, route_corridor
from quest_calibrate import installed_mounts
from quest_episode import CHANNELS as ARMS, document
from quest_interlock import latch_interlock, read_interlock, stop_file_signature
from quest_research_batch import current_hold
from quest_session import ROOT, STATE
from quest_timing_report import percentiles, read_rows


PERIOD_NS = round(CONTROL_PERIOD_S*1e9)
PREVIEW_ERRORS = (OSError,ValueError,RuntimeError,KeyError,TypeError,subprocess.SubprocessError,can.CanError,
                  KeyboardInterrupt)


def plan_inputs(plan, *, require_current_hold=True, allow_analysis_only=False):
    if (plan['zero_motion_only'] is not True or plan['translation_gain']!=1.
            or plan['control_period_s']!=CONTROL_PERIOD_S):
        raise PairRejected('paired preview requires a read-only unit-gain plan at 50 Hz')
    if plan.get('analysis_only') and not allow_analysis_only:
        raise PairRejected('full-route analysis is limited to passive preview')
    if 'wrist_scopes' in plan and (plan.get('analysis_only') is not True or not allow_analysis_only):
        raise PairRejected('paired wrist scopes require full-route analysis')
    limits = Limits(**plan['limits'])
    forward, reverse, sources, profiles, holds = {}, {}, {}, {}, {}
    transforms = installed_mounts()
    session = Path(plan['source'])
    for arm in ARMS:
        declared = plan['holds'][arm]
        archive = Path(declared['manifest'])
        if sha256(archive)!=declared['sha256']:
            raise PairRejected('plan HOLD archive changed',arm)
        if require_current_hold and archive.resolve()!=(current_hold(arm)/'manifest.json').resolve():
            raise PairRejected('plan HOLD archive differs from current owned HOLD',arm)
        hold = json.loads(archive.read_text())
        origin = vector7(hold['final_hold_joints_rad'])
        if (hold['channel']!=arm or not hold['enabled_by_this_session'] or hold['final_enabled_feedback']!=[True]*7
                or not np.array_equal(origin,vector7(declared['q_rad']))):
            raise PairRejected('invalid owned HOLD in the paired plan',arm)
        if not np.array_equal(transforms[arm],plan['mounts'][arm]):
            raise PairRejected('installed mount calibration differs from the plan',arm)
        files = session/arm
        source = plan['source_arms'][arm]
        for field,file in (('manifest_sha256','manifest.json'),('events_sha256','events.jsonl')):
            if sha256(files/file)!=source[field]:
                raise PairRejected('recorded source differs from the paired plan',arm)
        sources[arm] = json.loads((files/'manifest.json').read_text())
        firmware = hold['firmware']['software_version']
        if sources[arm]['firmware']['software_version']!=firmware:
            raise PairRejected('source firmware differs from the owned HOLD',arm)
        profiles[arm] = resolve_firmware_profile(ArmModel.NERO,firmware)
        holds[arm] = str(archive)
        fwd = np.asarray(plan['forward_rad'][arm],dtype=float)
        rev = np.asarray(plan['return_rad'][arm],dtype=float)
        for leg in (fwd,rev):
            if leg.ndim!=2 or leg.shape[1]!=7 or len(leg)<2 or not np.isfinite(leg).all():
                raise PairRejected('expected at least two finite seven-joint targets per leg',arm)
        if not (np.array_equal(fwd[0],origin) and np.array_equal(rev[-1],origin) and np.array_equal(fwd[-1],rev[0])):
            raise PairRejected('outbound and return must join at their endpoints and begin and end at the owned HOLD',arm)
        forward[arm],reverse[arm] = fwd,rev
    if len({len(q) for q in forward.values()})!=1 or len({len(q) for q in reverse.values()})!=1:
        raise PairRejected('both arms must use the same number of ticks in each leg')
    source_phase = np.asarray(plan['source_phase_s'],dtype=float)
    entry_ticks = plan.get('entry_ticks',0)
    if (source_phase.ndim!=1 or len(source_phase)<2 or source_phase[0]!=0.
            or not np.isfinite(source_phase).all() or np.any(np.diff(source_phase)<=0.)
            or type(entry_ticks) is not int or entry_ticks<0 or (entry_ticks and not plan.get('analysis_only'))
            or type(plan['dwell_ticks']) is not int or plan['dwell_ticks']<1
            or entry_ticks+len(source_phase)+plan['dwell_ticks']!=len(forward['can1'])):
        raise PairRejected('recorded source phase does not span the paired outbound clock')
    routes = {arm:np.concatenate((forward[arm],reverse[arm][1:])) for arm in ARMS}
    return limits,profiles,sources,holds,transforms,len(forward['can1']),routes


@dataclass(frozen=True)
class FeedbackPort:
    arm: object
    guard: object
    read: object
    ready: object
    check_fault: object


@contextmanager
def feedback_port(arm_name, profile):
    gate = FeedbackGate(extra_limits={GRIPPER_ID:.2})
    drives, gripper = DriverFaultMonitor(), GripperFaultMonitor()

    def observe(frame):
        drives.observe(frame)
        gripper.observe(frame)
        gate.observe(frame)

    arm, guard = connect_guarded(arm_name,profile,rx_ids=(*REQUIRED_IDS,GRIPPER_ID),receive_observer=observe)
    try:
        def check_fault():
            try:
                drives.raise_if_fault()
            except DriveFault as error:
                raise PairRejected(str(error),arm_name,details=error.snapshot) from error
            if gripper.faulted:
                raise PairRejected('gripper drive fault',arm_name,details=gripper.snapshot())
            if arm.has_comm_error():
                raise PairRejected('CAN transport error',arm_name)

        def read():
            check_fault()
            state = gate.snapshot()
            joint = arm.get_joint_angles()
            if not state.fresh or joint is None:
                raise PairRejected('encoder feedback unavailable: '+state.reason,arm_name,details=state.ages_s)
            measured,age = gate.sample_timing(JOINT_IDS[-1],joint.timestamp)
            if not 0<=age<SOFT_LIMITS[JOINT_IDS[-1]]:
                raise PairRejected('SDK joint cache is stale',arm_name,details={'age_s':age})
            try:
                drive_report = snapshot(arm,drives,gripper,feedback_gate=gate)
            except DriveFeedbackError as error:
                raise PairRejected(str(error),arm_name,details=dict(feedback_ages_s=error.feedback_ages_s,
                    wall_feedback_ages_s=error.wall_feedback_ages_s)) from error
            except RuntimeError as error:
                raise PairRejected(str(error),arm_name) from error
            problem = startup_problem(drive_report)
            if problem or not all(code & 0x40 for code in drive_report['codes'].values()):
                raise PairRejected(problem.reason if problem else 'one or more joints left the owned HOLD',arm_name,
                                   details=drive_report)
            return EncoderSample(vector7(joint.msg).copy(),round(measured*1e9),time.monotonic_ns())

        def ready():
            check_fault()
            return gate.snapshot().fresh

        yield FeedbackPort(arm,guard,read,ready,check_fault)
    finally:
        arm.disconnect()


@contextmanager
def passive_feedback(arm_name, profile):
    with feedback_port(arm_name,profile) as port:
        yield port.read,port.ready,port.guard


def read_pair(readers, corridors, verified=None):
    samples = {arm:readers[arm]() for arm in ARMS}
    for arm,sample in samples.items():
        corridor = corridors[arm]
        try:
            prior = verified.get(arm) if verified is not None else None
            if prior is not None and np.array_equal(prior[0],sample.q):
                pose = prior[1]
            else:
                pose = corridor.check(sample.q,measured=True)
                if verified is not None:
                    verified[arm] = sample.q.copy(),pose
            if (np.max(np.abs(sample.q-corridor.start))>START_TOL_RAD
                    or np.linalg.norm(pose.translation-corridor.initial.translation)>START_TOL_M):
                raise PairRejected('stationary encoder differs from planned HOLD',arm,
                                   details={'q_rad':sample.q.tolist(),'hold_rad':corridor.start.tolist()})
        except PairRejected:
            raise
        except (ValueError,RuntimeError) as error:
            raise PairRejected(str(error),arm) from error
    return samples


def stable_hold(readers, corridors, stop, clock, wait):
    if stop():
        raise PairRejected('paired preview stopped before HOLD check')
    first = clock()
    beginning = read_pair(readers,corridors)
    samples = beginning
    next_tick = first
    while clock()-first<round(ENDPOINT_DWELL_S*1e9):
        next_tick += PERIOD_NS
        wait_until(next_tick,stop,clock,wait)
        samples = read_pair(readers,corridors)
    if any(samples[arm].measured_ns<=beginning[arm].measured_ns for arm in ARMS):
        raise PairRejected('no new paired encoder samples during HOLD check')
    if stop():
        raise PairRejected('paired preview stopped during HOLD check')
    return samples


def load_virtual_feedback(path, plan_path, mesh_envelope, routes):
    report = json.loads(path.read_text())
    if (report['completed'] is not True or report['analysis_only'] is not True or report['virtual_can'] is not True
            or report['physical_can_frames']!=0 or report['paired_mesh_envelope']['sha256']!=sha256(mesh_envelope)):
        raise PairRejected('expected a completed guarded virtual trial for the same mesh envelope')
    window, = report['windows']
    matched = Path(window['preview'])/'result.json'
    if sha256(matched)!=window['preview_sha256'] or json.loads(matched.read_text())['plan_sha256']!=sha256(plan_path):
        raise PairRejected('virtual feedback is for a different paired plan')
    matches = [trial for trial in window['rounds'] if trial['pace_ms']==0.
               and trial.get('trace_offset') in (None,0)]
    if not matches:
        raise PairRejected('virtual feedback has no zero-phase reference round')
    trial = min(matches,key=lambda row:row.get('repeat',1))
    if not trial['return_verified'] or not trial.get('mesh_guards'):
        raise PairRejected('virtual trial did not complete the full guarded return')
    log = Path(trial['folder'])/'events.jsonl'
    traces = {arm:[] for arm in ARMS}
    count = 0
    for row in read_rows(log):
        if row['event']!='paired_sdk_waypoint':
            continue
        if (row['tick']!=count or count>=len(routes['can1'])
                or any(not np.array_equal(row['target_q_rad'][arm],routes[arm][count]) for arm in ARMS)):
            raise PairRejected('virtual feedback does not match the exact paired target sequence')
        for gate in ARMS:
            traces[gate].append({arm:vector7(row['transfers'][gate]['feedback'][arm]['q_rad']) for arm in ARMS})
        count += 1
    if count!=len(routes['can1']):
        raise PairRejected('virtual feedback does not cover the full paired plan')
    return traces,dict(trial=str(path.resolve()),trial_sha256=sha256(path),
                       events=str(log.resolve()),events_sha256=sha256(log))


def run_clock(routes, forward_ticks, corridors, readers, stop, audit, *, release_floor_ns=0,
              preparation_lead_ns=0,clock=time.monotonic_ns, wait=time.sleep, virtual_feedback=None):
    """Publish one audit row only after both candidates clear the same deadline."""
    if virtual_feedback is not None:
        for corridor in corridors.values():
            corridor.mesh_envelope.reset_measurements()
    verified_hold = {} if virtual_feedback is not None else None
    verified_shadow = {}
    before = stable_hold(readers,corridors,stop,clock,wait)
    audit('paired_hold_before',q_rad={arm:s.q.tolist() for arm,s in before.items()})
    start = clock()+PERIOD_NS
    timing, ready_times, read_skew, feedback_skew = [], [], [], []
    encoder_stamps = {arm:[sample.measured_ns] for arm,sample in before.items()}
    encoder_ages = {arm:[] for arm in ARMS}
    max_drift = {arm:0. for arm in ARMS}
    target_hash = hashlib.sha256()
    for i in range(len(routes['can1'])):
        due = start+i*PERIOD_NS
        preparation_due = due-preparation_lead_ns
        wait_until(preparation_due,stop,clock,wait)
        wake = clock()
        wake_cpu = time.thread_time_ns()
        if wake>=due+2*PERIOD_NS:
            raise PairRejected('shared tick started after its deadline',details={'tick':i,'late_ns':wake-due})
        read_pair(readers,corridors,verified_hold)
        initial_feedback = clock()
        initial_feedback_cpu = time.thread_time_ns()
        prepared = {}
        shadow_start = virtual_feedback[ARMS[-1]][max(0,i-1)] if virtual_feedback is not None else None
        for arm in ARMS:
            q = routes[arm][i]
            try:
                if i:
                    corridors[arm].step(routes[arm][i-1],q,CONTROL_PERIOD_S)
                else:
                    corridors[arm].check(q)
                if shadow_start is not None:
                    prior = verified_shadow.get(arm)
                    if prior is None or not np.array_equal(prior,shadow_start[arm]):
                        corridors[arm].check(shadow_start[arm],measured=True)
                        verified_shadow[arm] = shadow_start[arm]
                    corridors[arm].path(shadow_start[arm],q,measured=True)
            except (ValueError,RuntimeError) as error:
                raise PairRejected(str(error),arm,details={'tick':i}) from error
            prepared[arm] = clock()
        phases = {}
        if shadow_start is not None:
            phases['prepare_done_ns'] = prepared[ARMS[-1]]
            phases['stages'] = dict(wake_cpu_ns=wake_cpu,initial_feedback_checked_ns=initial_feedback,
                                    initial_feedback_checked_cpu_ns=initial_feedback_cpu,
                                    candidate_checked_cpu_ns=time.thread_time_ns(),gates={})
        if release_floor_ns or preparation_lead_ns:
            wait_until(due+release_floor_ns,stop,clock,wait)
        if shadow_start is not None:
            # Exercise the moving-encoder geometry of both dispatcher gates.
            # The actual CAN encoder samples above and between gates stay at HOLD.
            for gate_index,gate in enumerate(ARMS):
                stage = phases['stages']['gates'][gate] = dict(start_ns=clock(),start_cpu_ns=time.thread_time_ns())
                latest = read_pair(readers,corridors,verified_hold)
                stage.update(feedback_checked_ns=clock(),feedback_checked_cpu_ns=time.thread_time_ns())
                for arm in ARMS:
                    q = virtual_feedback[gate][i][arm]
                    try:
                        prior = verified_shadow.get(arm)
                        if prior is None or not np.array_equal(prior,q):
                            corridors[arm].check(q,measured=True)
                            verified_shadow[arm] = q
                        if arm in ARMS[gate_index:]:
                            corridors[arm].check_latest_feedback(q,shadow_start[arm],routes[arm][i],
                                                                 2*CONTROL_PERIOD_S,latest_geometry_verified=True)
                    except (ValueError,RuntimeError) as error:
                        raise PairRejected(str(error),arm,details={'tick':i,'virtual_gate':gate}) from error
                stage.update(ready_ns=clock(),ready_cpu_ns=time.thread_time_ns())
                if not gate_index:
                    phases['left_gate_ready_ns'] = stage['ready_ns']
        else:
            latest = read_pair(readers,corridors,verified_hold)
        for arm,sample in latest.items():
            stamps = encoder_stamps[arm]
            if sample.measured_ns<stamps[-1]:
                raise PairRejected('encoder timestamp regressed during the paired preview',arm,details={'tick':i})
            if sample.measured_ns>stamps[-1]:
                stamps.append(sample.measured_ns)
            encoder_ages[arm].append((sample.read_ns-sample.measured_ns)/1e6)
        if stop():
            raise PairRejected('paired preview stopped before releasing the pair',details={'tick':i})
        ready = clock()
        if ready>=due+2*PERIOD_NS:
            raise PairRejected('both candidates missed their shared deadline',details={'tick':i,'late_ns':ready-due})
        timing.append((ready-due)/1e6)
        ready_times.append(ready)
        read_skew.append(abs(latest['can1'].read_ns-latest['can0'].read_ns)/1e6)
        feedback_skew.append(abs(latest['can1'].measured_ns-latest['can0'].measured_ns)/1e6)
        arm_rows = {}
        for arm,sample in latest.items():
            q = routes[arm][i]
            target_hash.update(q.astype('<f8',copy=False).tobytes())
            drift = float(np.rad2deg(np.max(np.abs(sample.q-corridors[arm].start))))
            max_drift[arm] = max(max_drift[arm],drift)
            arm_rows[arm] = dict(target_q_rad=q.tolist(), q_measured_rad=sample.q.tolist(),
                                 measured_ns=sample.measured_ns, read_ns=sample.read_ns,
                                 candidate_checked_ns=prepared[arm], hold_error_deg=drift)
        audit('paired_waypoint',tick=i,phase='outbound' if i<forward_ticks else 'return',due_ns=due,
              preparation_due_ns=preparation_due,wake_ns=wake,ready_ns=ready,arms=arm_rows,**phases)
    after = stable_hold(readers,corridors,stop,clock,wait)
    audit('paired_hold_after',q_rad={arm:s.q.tolist() for arm,s in after.items()})
    result = dict(shared_ticks=len(timing), target_sha256=target_hash.hexdigest(),
                due_to_pair_ready_ms=percentiles(timing), paired_ready_interval_ms=percentiles(np.diff(ready_times)/1e6),
                sdk_read_skew_ms=percentiles(read_skew), encoder_sample_skew_ms=percentiles(feedback_skew),
                encoder_sample_age_ms={arm:percentiles(encoder_ages[arm]) for arm in ARMS},
                encoder_observed_interval_ms={arm:percentiles(np.diff(encoder_stamps[arm])/1e6) for arm in ARMS},
                hold_error_peak_deg=max_drift, stationary_hold_verified_before_after=True)
    if virtual_feedback is not None:
        result['mesh_guards'] = {arm:corridor.mesh_envelope.summary() for arm,corridor in corridors.items()}
    return result


def preflight(sources, limits, routes, transforms, certified, stop, *, full_route_analysis=False, wrist_scopes=None):
    if wrist_scopes and (not full_route_analysis or set(wrist_scopes)!=set(ARMS)):
        raise PairRejected('independent wrist bounds require a full paired route')
    corridors, certificates = {}, {}
    for arm,q in routes.items():
        if stop():
            raise PairRejected('operator STOP during paired geometry preflight')
        model = configured_model(sources[arm])
        if certified:
            certificates[arm] = model.certify_adjacent_clearance()
            if not certificates[arm]:
                raise PairRejected('no adjacent collision pair passed the certificate',arm)
        corridor = route_corridor(model,q[0],limits,wrist_scopes.get(arm) if wrist_scopes else None)
        corridor.check(q[0])
        for a,b in zip(q,q[1:]):
            if stop():
                raise PairRejected('operator STOP during paired path preflight')
            corridor.step(a,b,CONTROL_PERIOD_S)
        if np.any(peak_joint_acceleration(q)>model.joint_acc+1e-8):
            raise PairRejected('paired route exceeds device joint acceleration',arm)
        corridors[arm] = corridor
    if full_route_analysis:
        from quest_swept_motion import peer_box_bounds, swept_boxes

        boxes = {arm:swept_boxes(corridors[arm].model,q,transforms[arm]) for arm,q in routes.items()}
        clearance = min(row['clearance_lower_mm'] for row in peer_box_bounds(boxes))
        if clearance<=0.:
            raise PairRejected('no positive independent-phase clearance across the full swept mesh boxes')
    else:
        _,_,clearance = paired_geometry(corridors,routes,transforms)
    return corridors,certificates,clearance


def preview(plan_path, output, repeats, geometry, stop_requested, *, inspect_latched_stop=False,
            mesh_envelope=None, virtual_feedback=None):
    plan_bytes = plan_path.read_bytes()
    report = dict(plan=str(plan_path.resolve()),plan_sha256=hashlib.sha256(plan_bytes).hexdigest(),
                  completed=False,execute=False,transmitted_frames={},rounds=[])
    output.mkdir(parents=True,exist_ok=False)
    mode = ('full','certified') if geometry=='compare' else (geometry,)
    connections = {}
    stop_file = STATE/'stop_live'
    retained_stop = stop_file_signature(stop_file) if inspect_latched_stop else None
    if retained_stop is not None:
        report['retained_stop'] = retained_stop

    def stop():
        return (stop_requested() or stop_file_signature(stop_file)!=retained_stop
                or read_interlock(output) is not None)

    def record_failure(error):
        report['error'] = str(error) or 'operator interrupted paired preview'
        report['interlock'] = latch_interlock(output,getattr(error,'arm','both'),report['error'],
                                              details=getattr(error,'details',None))

    try:
        with ExitStack() as scope:
            for name in ('single_arm_executor',*ARMS):
                lock = scope.enter_context((STATE/(name+'.motion.lock')).open('a'))
                try:
                    fcntl.flock(lock,fcntl.LOCK_EX|fcntl.LOCK_NB)
                except BlockingIOError as error:
                    raise PairRejected(f'{name} is owned by another session') from error
            if stop():
                raise PairRejected('operator STOP before paired preview')
            site = json.loads((ROOT/'config/live_site.json').read_text())
            for arm in ARMS:
                reason = motion_inhibit_reason(site,arm)
                if reason:
                    raise PairRejected(str(reason),arm)
            plan = json.loads(plan_bytes)
            limits,profiles,sources,holds,transforms,forward_ticks,routes = plan_inputs(plan,allow_analysis_only=True)
            wrist_scopes = plan_wrist_scopes(plan)
            report['analysis_only'] = bool(plan.get('analysis_only'))
            if mesh_envelope is not None:
                if not report['analysis_only'] or virtual_feedback is None:
                    raise PairRejected('mesh guard timing requires an analysis-only plan and virtual encoder trace')
                shadow,report['virtual_feedback'] = load_virtual_feedback(virtual_feedback,plan_path,mesh_envelope,routes)
            else:
                shadow = None
            preparation_lead = GUARDED_PREPARATION_LEAD_NS if shadow is not None else 0
            report['preparation_lead_ns'] = preparation_lead
            report['hold_archives'] = holds
            report['qualification'] = {}
            corridors_by_mode = {}
            for variant in mode:
                corridors_by_mode[variant],certificates,clearance = preflight(
                    sources,limits,routes,transforms,variant=='certified',stop,
                    full_route_analysis=report['analysis_only'],wrist_scopes=wrist_scopes)
                report['qualification'][variant] = dict(certificates=certificates,modeled_peer_clearance_lower_mm=clearance)
                if mesh_envelope is not None:
                    from quest_bimanual_envelope import guarded_corridors

                    corridors_by_mode[variant],guard_scope = guarded_corridors(corridors_by_mode[variant],plan_path,
                                                                               mesh_envelope,transforms,routes,stop=stop)
                    report['qualification'][variant]['mesh_guard_scope'] = guard_scope
            if stop():
                raise PairRejected('operator STOP during paired preflight')
            for arm in ARMS:
                connections[arm] = scope.enter_context(passive_feedback(arm,profiles[arm]))
            readers = {arm:connection[0] for arm,connection in connections.items()}
            init_deadline = time.monotonic()+3.
            while not all(connection[1]() for connection in connections.values()):
                if stop() or time.monotonic()>=init_deadline:
                    raise PairRejected('both arms did not supply fresh initial feedback')
                time.sleep(.02)
            for repeat in range(1,repeats+1):
                order = mode if repeat%2 else mode[::-1]
                for variant in order:
                    folder = output/f'{repeat:02d}_{variant}.jsonl'
                    log = ResearchAuditLog(folder.open('x',buffering=65536))
                    round_result = dict(repeat=repeat,geometry=variant,events=folder.name,audited_ticks=0)
                    report['rounds'].append(round_result)

                    def audit(event, **fields):
                        log.check()
                        log.write(json.dumps(dict(event=event,host_monotonic_ns=time.monotonic_ns(),**fields),
                                             allow_nan=False)+'\n')
                        if event=='paired_waypoint':
                            round_result['audited_ticks'] += 1

                    try:
                        round_result.update(run_clock(routes,forward_ticks,corridors_by_mode[variant],readers,stop,audit,
                                                      virtual_feedback=shadow,preparation_lead_ns=preparation_lead))
                    except PREVIEW_ERRORS as error:
                        record_failure(error)
                        raise
                    finally:
                        if error := log.close():
                            round_result['audit_error'] = error
                    if 'audit_error' in round_result:
                        raise PairRejected(round_result['audit_error'])
            if len({r['target_sha256'] for r in report['rounds']})!=1:
                raise PairRejected('paired target payloads differed between preview rounds')
            if any(connection[2].sent or connection[2].blocked for connection in connections.values()):
                raise PairRejected('unexpected CAN transmission attempt during paired preview')
            if stop():
                raise PairRejected('operator STOP changed during paired preview finalization')
            report['completed'] = True
    except PREVIEW_ERRORS as error:
        if 'interlock' not in report:
            record_failure(error)
    finally:
        report['transmitted_frames'] = {arm:connection[2].sent for arm,connection in connections.items()}
        report['blocked_frame_attempts'] = {arm:connection[2].blocked for arm,connection in connections.items()}
        document(output/'result.json',report)
    return report


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('plan',type=Path)
    parser.add_argument('--output',type=Path,required=True)
    parser.add_argument('--repeats',type=int,default=1)
    parser.add_argument('--geometry',choices=('full','certified','compare'),default='compare')
    parser.add_argument('--inspect-latched-stop',action='store_true',
                        help='read-only encoder inspection while retaining the existing software STOP')
    parser.add_argument('--mesh-envelope',type=Path,help='check the stage and directional boundaries at both gates')
    parser.add_argument('--virtual-feedback',type=Path,help='replay a guarded virtual trial alongside real stationary feedback')
    args = parser.parse_args()
    if args.repeats<1:
        parser.error('repeats must be positive')
    if bool(args.mesh_envelope)!=bool(args.virtual_feedback):
        parser.error('--mesh-envelope and --virtual-feedback must be supplied together')
    interrupted = Event()
    for signum in (signal.SIGINT,signal.SIGTERM):
        signal.signal(signum,lambda *_:interrupted.set())
    report = preview(args.plan,args.output,args.repeats,args.geometry,interrupted.is_set,
                     inspect_latched_stop=args.inspect_latched_stop,mesh_envelope=args.mesh_envelope,
                     virtual_feedback=args.virtual_feedback)
    print(args.output.resolve()/'result.json',flush=True)
    if not report['completed']:
        print(report['error'],flush=True)
    return 0 if report['completed'] else 2


if __name__=='__main__':
    raise SystemExit(main())
