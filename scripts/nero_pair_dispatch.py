"""Clocked, guarded two-port MOVE_J coordination. Device setup belongs to the caller."""

from dataclasses import dataclass
import math
import time

import numpy as np

from nero_feedback import JOINT_IDS, SOFT_LIMITS
from nero_research_round import ENDPOINT_DWELL_S, ENDPOINT_TIMEOUT_S, ResearchRejected, START_TOL_M, START_TOL_RAD
from nero_safe_teleop import CONTROL_PERIOD_S, CommandGuard, submit_move_j
from quest_episode import CHANNELS


PERIOD_NS = round(CONTROL_PERIOD_S*1e9)
DEADLINE_NS = 2*PERIOD_NS
GUARDED_PREPARATION_LEAD_NS = 8_000_000
ENCODER_AGE_NS = round(SOFT_LIMITS[JOINT_IDS[-1]]*1e9)
DWELL_NS = round(ENDPOINT_DWELL_S*1e9)
TARGET_IDS = (0x155,0x156,0x157,0x170)


class PairRejected(ResearchRejected):
    def __init__(self, reason, arm='both', *, details=None):
        super().__init__(reason)
        self.arm = arm
        self.details = details


@dataclass(frozen=True)
class EncoderSample:
    q: np.ndarray
    measured_ns: int
    read_ns: int


class MoveJPort:
    """Bind an already configured SDK arm to exact-target frame scopes."""

    def __init__(self, arm, reader, stopped, audit, *, sender=None, max_speed=10, clock_ns=time.monotonic_ns):
        self.arm = arm
        self.read = reader
        self.clock_ns = clock_ns
        self.transfer = None
        comm = arm.get_context().get_comm()
        raw_send = comm.send if sender is None else sender

        def tracked_send(frame, timeout=None):
            position = len(self.transfer['attempted_ids'])
            setup = self.guard.operation=='setup'
            expected = (0x151,) if setup else TARGET_IDS
            if position>=len(expected) or frame.arbitration_id!=expected[position]:
                raise PairRejected('SDK produced an unexpected paired CAN frame sequence')
            if setup and (frame.data[1]!=255 or frame.data[2]!=max_speed):
                raise PairRejected('paired setup may only set the approved speed in the existing mode')
            if position==0 and self.guard.operation!='hold' and stopped():
                raise PairRejected('paired stop before the first CAN frame')
            key = hex(frame.arbitration_id)
            self.transfer['attempted_ids'].append(key)
            result = raw_send(frame,timeout=timeout)
            self.transfer['returned_ids'].append(key)
            return result

        def before_scope(operation):
            if operation!='hold' and stopped():
                raise PairRejected('paired stop before the SDK frame group')

        self.guard = CommandGuard(tracked_send,audit,max_speed=max_speed,before_scope=before_scope,
                                  timing_audit=True,clock_ns=clock_ns)
        comm.send = self.guard

    def set_held_speed(self, transfer):
        transfer.update(attempted_ids=[],returned_ids=[])
        self.transfer = transfer
        try:
            with self.guard.scope('setup'):
                self.arm.set_speed_percent(self.guard.max_speed)
            if transfer['returned_ids']!=['0x151']:
                raise PairRejected('SDK did not send the complete paired speed setup')
        finally:
            self.transfer = None

    def submit(self, target, first_deadline_ns, transfer):
        transfer.update(attempted_ids=[],returned_ids=[])
        self.transfer = transfer
        try:
            completed = submit_move_j(self.arm,self.guard,target,first_deadline_ns,transfer)
            self.require_complete_transfer()
            return completed
        finally:
            self.transfer = None

    def hold(self, q, transfer):
        transfer.update(attempted_ids=[],returned_ids=[])
        self.transfer = transfer
        try:
            with self.guard.scope('hold',q):
                self.arm.move_j(q.tolist())
            self.require_complete_transfer()
        finally:
            self.transfer = None

    def require_complete_transfer(self):
        if len(self.transfer['returned_ids'])!=len(TARGET_IDS):
            raise PairRejected('SDK returned without the complete paired MOVE_J frame group')


def wait_until(deadline, stopped, clock, wait):
    while True:
        if stopped():
            raise PairRejected('paired session stopped')
        remaining = deadline-clock()
        if remaining<=0:
            return
        wait(min(.01,remaining/1e9))


def checked_encoder(arm, port, corridor, clock, last_stamp=None, verified=None):
    try:
        sample = port.read()
        now = clock()
        if not sample.measured_ns<=sample.read_ns<=now or now-sample.measured_ns>=ENCODER_AGE_NS:
            raise PairRejected('paired encoder unavailable or stale',arm)
        if last_stamp is not None and sample.measured_ns<last_stamp:
            raise PairRejected('paired encoder time moved backward',arm)
        # Only the deterministic geometry result is reusable. Read the port
        # and verify drive state, timestamp and age on every gate.
        if verified is not None and np.array_equal(sample.q,verified[0].q):
            pose = verified[1]
        else:
            pose = corridor.check(sample.q,measured=True)
        return sample,pose
    except PairRejected:
        raise
    except (ValueError,RuntimeError,OSError) as error:
        raise PairRejected(str(error),arm) from error


def endpoint_close(sample, pose, target, target_pose):
    return bool(np.max(np.abs(sample.q-target))<=START_TOL_RAD
                and np.linalg.norm(pose.translation-target_pose.translation)<=START_TOL_M)


def update_shared_dwell(stable_since, readings, endpoint, endpoint_poses):
    if not all(endpoint_close(*readings[arm],endpoint[arm],endpoint_poses[arm]) for arm in CHANNELS):
        return None,0
    stamps = [sample.measured_ns for sample,_ in readings.values()]
    start = max(stamps) if stable_since is None else stable_since
    return start,max(0,min(stamps)-start)


def run_pair(routes, forward_ticks, dwell_ticks, corridors, ports, send_budget_ns, release_floor_ns,
             stop, audit, trip, *, prepare=None, clock=time.monotonic_ns, wait=time.sleep, one_way=False,
             per_arm_release=False, preparation_lead_ns=0):
    """Check and send a finite paired path. Stop both on any rejected or partial pair."""
    if (not 0<=release_floor_ns<PERIOD_NS or not 0<=preparation_lead_ns<PERIOD_NS
            or any(send_budget_ns[arm]<=0 for arm in CHANNELS)):
        raise ValueError('invalid paired release phase or SDK budget')
    count = len(routes[CHANNELS[0]])
    if count<2 or any(len(routes[arm])!=count for arm in CHANNELS):
        raise ValueError('paired route needs matching waypoint counts')
    closed_path = all(np.array_equal(routes[arm][0],routes[arm][-1]) for arm in CHANNELS)
    valid_phases = (dwell_ticks==0 and forward_ticks==count and count>=2 and not closed_path if one_way
                    else 1<=dwell_ticks<forward_ticks<count and closed_path)
    if not valid_phases:
        raise ValueError('paired route requires a common forward dwell and return to both origins')
    last_stamps = dict.fromkeys(CHANNELS)
    verified = {}
    last_receipts = dict.fromkeys(CHANNELS)
    touched = set()
    uncertain = set()
    transfers = {}
    releases = {}
    stages = {}
    tick = None
    due = deadline = None
    completed_pairs = 0

    def locked():
        if stop():
            raise PairRejected('paired session stopped')

    def read_both():
        locked()
        readings = {}
        for arm in CHANNELS:
            readings[arm] = checked_encoder(arm,ports[arm],corridors[arm],clock,last_stamps[arm],verified.get(arm))
            verified[arm] = readings[arm]
            last_stamps[arm] = readings[arm][0].measured_ns
        return readings

    def settle(endpoint, label, require_initial=False):
        expected = {arm:corridors[arm].model.pose(endpoint[arm]) for arm in CHANNELS}
        begin = clock()
        due = begin+round(ENDPOINT_TIMEOUT_S*1e9)
        stable = None
        while clock()<due:
            readings = read_both()
            stable,duration = update_shared_dwell(stable,readings,endpoint,expected)
            if require_initial and stable is None:
                raise PairRejected('a paired start is outside its owned HOLD tolerance')
            if duration>=DWELL_NS:
                locked()
                audit(label,dwell_ns=duration,q_rad={arm:sample.q.tolist() for arm,(sample,_) in readings.items()})
                return readings
            wait_until(min(due,clock()+PERIOD_NS),stop,clock,wait)
        raise PairRejected('both encoders did not settle at the paired endpoint')

    def check_lead(readings, targets, prepared, pending):
        for arm in pending:
            q = readings[arm][0].q
            try:
                corridors[arm].check_latest_feedback(q,prepared[arm][0].q,targets[arm],2*CONTROL_PERIOD_S,
                                                     latest_geometry_verified=True)
            except (ValueError,RuntimeError) as error:
                raise PairRejected(str(error),arm) from error

    try:
        start = {arm:routes[arm][0] for arm in CHANNELS}
        last_pose = {arm:corridors[arm].check(start[arm]) for arm in CHANNELS}
        settle(start,'paired_start_verified',require_initial=True)
        epoch = clock()+PERIOD_NS
        endpoint = {arm:routes[arm][forward_ticks-1] for arm in CHANNELS}
        endpoint_poses = {arm:corridors[arm].model.pose(endpoint[arm]) for arm in CHANNELS}
        turn_stable = None
        for tick in range(count):
            transfers = {}
            releases = {}
            stages = dict(gates={})
            due = epoch+tick*PERIOD_NS
            deadline = due+DEADLINE_NS
            # Only preparation moves ahead. Each fresh gate still runs after
            # its original release, with the same encoder and SDK cutoffs.
            stages['preparation_due_ns'] = due-preparation_lead_ns
            wait_until(stages['preparation_due_ns'],stop,clock,wait)
            stages['wake_ns'] = clock()
            stages['wake_cpu_ns'] = time.thread_time_ns()
            prepared = read_both()
            stages['initial_feedback_checked_ns'] = clock()
            stages['initial_feedback_checked_cpu_ns'] = time.thread_time_ns()
            targets = {arm:routes[arm][tick] for arm in CHANNELS}
            poses = {}
            for arm in CHANNELS:
                corridor = corridors[arm]
                q = targets[arm]
                release = due+release_floor_ns
                if tick:
                    previous = routes[arm][tick-1]
                    poses[arm] = corridor.step(previous,q,CONTROL_PERIOD_S)
                    minimum = corridor.minimum_step_time(previous,q,last_pose[arm],poses[arm])
                    release = max(release,last_receipts[arm]+math.ceil(minimum*1e9))
                else:
                    poses[arm] = corridor.check(q)
                corridor.path(prepared[arm][0].q,q,measured=True)
                releases[arm] = release
            if prepare is not None:
                prepare(tick,due)
            stages['candidate_checked_ns'] = clock()
            stages['candidate_checked_cpu_ns'] = time.thread_time_ns()
            if per_arm_release:
                left,right = CHANNELS
                first = max(stages['candidate_checked_ns'],releases[left])
                earliest_right = max(releases[right],first+send_budget_ns[left])
                projected_completion = earliest_right+send_budget_ns[right]
            else:
                release = max(releases.values())
                projected_completion = release+sum(send_budget_ns.values())
            if projected_completion>=deadline:
                raise PairRejected('not enough paired deadline after speed pacing')
            if not per_arm_release:
                wait_until(release,stop,clock,wait)
            for i,arm in enumerate(CHANNELS):
                if per_arm_release:
                    wait_until(releases[arm],stop,clock,wait)
                pending = CHANNELS[i:]
                gate = stages['gates'][arm] = dict(start_ns=clock(),start_cpu_ns=time.thread_time_ns())
                latest = read_both()
                gate['feedback_checked_ns'] = clock()
                gate['feedback_checked_cpu_ns'] = time.thread_time_ns()
                check_lead(latest,targets,prepared,pending)
                if not one_way and i==0 and forward_ticks-dwell_ticks-1<=tick<forward_ticks:
                    turn_stable,dwell = update_shared_dwell(turn_stable,latest,endpoint,endpoint_poses)
                    if tick==forward_ticks-1 and dwell<DWELL_NS:
                        raise PairRejected('both arms must settle before reversing the paired route')
                sdk_cutoff = deadline-sum(send_budget_ns[p] for p in pending)-1
                encoder_cutoff = min(sample.measured_ns for sample,_ in latest.values())+ENCODER_AGE_NS-1
                first_cutoff = min(sdk_cutoff,encoder_cutoff)
                locked()
                gate_ns = clock()
                gate.update(ready_ns=gate_ns,ready_cpu_ns=time.thread_time_ns(),
                            sdk_cutoff_ns=sdk_cutoff,encoder_cutoff_ns=encoder_cutoff)
                if gate_ns>encoder_cutoff:
                    raise PairRejected('paired encoder expired during pre-submit geometry',arm)
                if gate_ns>sdk_cutoff:
                    raise PairRejected('insufficient shared deadline for remaining SDK groups',arm)
                transfer = transfers[arm] = dict(
                    gate_ns=gate_ns,first_frame_cutoff_ns=first_cutoff,
                    feedback={side:dict(q_rad=sample.q.tolist(),measured_ns=sample.measured_ns,read_ns=sample.read_ns)
                              for side,(sample,_) in latest.items()})
                try:
                    receipt = ports[arm].submit(targets[arm],first_cutoff,transfer)
                except Exception as error:
                    if transfer.get('attempted_ids'):
                        touched.add(arm)
                        uncertain.add(arm)
                    raise PairRejected(str(error),arm) from error
                touched.add(arm)
                last_receipts[arm] = receipt
                last_pose[arm] = poses[arm]
                if receipt>=deadline:
                    raise PairRejected('SDK group returned after the shared deadline',arm)
            locked()
            phase = 'recovery' if one_way else 'outbound' if tick<forward_ticks else 'return'
            audit('paired_sdk_waypoint',tick=tick,phase=phase,
                  due_ns=due,deadline_ns=deadline,receipts_ns=dict(last_receipts),transfers=transfers,
                  earliest_arm_release_ns=releases,stages=stages,
                  target_q_rad={arm:q.tolist() for arm,q in targets.items()})
            completed_pairs += 1
        settle(endpoint if one_way else start,'paired_return_verified')
        return dict(completed=True,completed_pairs=completed_pairs,return_verified=True)
    except (Exception,KeyboardInterrupt) as error:
        fault = dict(reason=str(error) or 'paired session interrupted',arm=getattr(error,'arm','both'),
                     tick=tick,due_ns=due,deadline_ns=deadline,detected_ns=clock(),transfers=transfers,
                     completed_pairs=completed_pairs,feedback_fault=getattr(error,'details',None),
                     earliest_arm_release_ns=releases,stages=stages)
        holds = {}
        try:
            trip(fault)
        finally:
            # A bus with an incomplete or unknown write remains under firmware
            # protection. On other armed buses use a verified measured HOLD.
            if touched:
                for arm in CHANNELS:
                    if arm in uncertain:
                        holds[arm] = dict(held=False,reason='target write outcome uncertain')
                        continue
                    transfer = {}
                    try:
                        sample,_ = checked_encoder(arm,ports[arm],corridors[arm],clock,last_stamps[arm])
                        corridors[arm].check(sample.q)
                        ports[arm].hold(sample.q,transfer)
                        holds[arm] = dict(held=True,q_rad=sample.q.tolist(),transfer=transfer)
                    except Exception as hold_error:
                        holds[arm] = dict(held=False,reason=str(hold_error),transfer=transfer)
        audit('paired_sdk_stop',fault=fault,holds=holds)
        return dict(completed=False,completed_pairs=completed_pairs,return_verified=False,fault=fault,holds=holds)
