"""Validated finite MOVE_J trials and replay of the checked route back to the start.

Called by nero_safe_teleop after normal device, feedback and HOLD initialization.
There is no device connection or enable operation in this module.
"""
from collections import OrderedDict
from dataclasses import dataclass
import hashlib
import json
import math
from pathlib import Path
from queue import Empty, SimpleQueue
from threading import Thread
import time

import numpy as np

# Use the existing two-period encoder lead and the existing hard cycle deadline.
START_TOL_RAD = math.radians(.25)
START_TOL_M = .002
ENDPOINT_DWELL_S = .30
ENDPOINT_TIMEOUT_S = 4.
RECOVERY_OPERATIONS = ('recovery-preview','recovery')
SWEEP_DIRECTIONS = ('down','horizontal','up')
WRIST_RESEARCH_CLIPS = {'can1':'L2','can0':'R2'}


class ResearchRejected(ValueError):
    """A plan or observation failed research validation."""


class ResearchAuditLog:
    """Write the finite research audit in order without blocking CAN submissions."""

    def __init__(self, stream):
        self.stream = stream
        self.pending = SimpleQueue()
        self.error = None
        self.writer = Thread(target=self._write,name='research-audit',daemon=True)
        self.writer.start()

    def write(self, line):
        self.pending.put(line)

    def check(self):
        # Check between commands so an audit fault cannot split a CAN frame group.
        if self.error:
            raise ResearchRejected(f'research audit failed: {self.error}')
        if self.pending.qsize()>2048:
            raise ResearchRejected('research audit writer is falling behind')

    def _write(self):
        next_flush = time.monotonic()+.20
        try:
            while True:
                try:
                    line = self.pending.get(timeout=max(0.,next_flush-time.monotonic()))
                except Empty:
                    self.stream.flush()
                    next_flush = time.monotonic()+.20
                    continue
                if line is None:
                    break
                self.stream.write(line)
                if time.monotonic()>=next_flush:
                    self.stream.flush()
                    next_flush = time.monotonic()+.20
        except OSError as error:
            self.error = str(error)
        finally:
            try:
                self.stream.close()
            except OSError as error:
                self.error = self.error or str(error)

    def close(self):
        self.pending.put(None)
        self.writer.join(timeout=2.)
        if self.writer.is_alive():
            self.error = self.error or 'timed out flushing the research audit'
        return self.error


@dataclass(frozen=True)
class Limits:
    tcp_mm: float
    rotation_deg: float
    joint_deg: float
    tcp_speed_mm_s: float
    joint_speed_deg_s: float
    controller_speed_percent: int

    def __post_init__(self):
        for name, maximum in (('tcp_mm',300.),('rotation_deg',180.),('joint_deg',30.),
                              ('tcp_speed_mm_s',100.),('joint_speed_deg_s',30.)):
            value = getattr(self,name)
            if not math.isfinite(value) or not 0 < value <= maximum:
                raise ValueError(f'{name} must be finite and in (0, {maximum:g}]')
        if type(self.controller_speed_percent) is not int or not 1 <= self.controller_speed_percent <= 100:
            raise ValueError('controller_speed_percent must be an integer in 1..100')


class MeshEnvelope:
    """Check the arm's modeled vertex displacement from its agreed HOLD."""
    def __init__(self, model, start, up, limits_mm):
        from scipy.spatial import ConvexHull

        self.pin = model.pin
        self.model = model.model
        self.data = self.model.createData()
        self.geometry = model.geom
        self.geometry_data = self.pin.GeometryData(self.geometry)
        self.up = np.asarray(up)
        self.limits_mm = np.array([limits_mm[axis] for axis in SWEEP_DIRECTIONS])
        vertices = []
        for obj in self.geometry.geometryObjects:
            points = np.asarray(obj.geometry.vertices())
            # Displacement is affine in a vertex. Height and horizontal
            # distance attain their extrema on the local convex hull.
            vertices.append(points[ConvexHull(points).vertices])
        if not vertices:
            raise ResearchRejected('no meshes available for the research envelope')
        self.vertices = vertices
        self.baseline = tuple(self.world_points(start))

    def world_points(self, q):
        self.pin.updateGeometryPlacements(self.model,self.data,self.geometry,self.geometry_data,q)
        return (points@placement.rotation.T+placement.translation
                for points,placement in zip(self.vertices,self.geometry_data.oMg))

    def displacement_mm(self, q):
        return self.displacement_at_points_mm(self.world_points(q))

    def displacement_at_points_mm(self, points):
        delta = np.concatenate([after-before for after,before in zip(points,self.baseline,strict=True)])
        height = np.einsum('ij,j->i',delta,self.up)
        horizontal = delta-height[:,None]*self.up
        side = math.sqrt(float(np.einsum('ij,ij->i',horizontal,horizontal).max()))
        return 1000.*np.array([-height.min(),side,height.max()])

    def check(self, q, *, measured):
        displacement = self.displacement_mm(q)
        if np.any(displacement>self.limits_mm):
            index = int(np.argmax(displacement-self.limits_mm))
            label = 'encoder' if measured else 'planned'
            raise ResearchRejected(f'{label} {SWEEP_DIRECTIONS[index]} mesh displacement '
                                   f'{displacement[index]:.2f} mm exceeds '
                                   f'{self.limits_mm[index]:.2f} mm stop threshold')


class Corridor:
    """Validate the FK of measured, commanded and intervening joint positions."""
    def __init__(self, model, start, limits, recovery_goal=None, mesh_envelope=None, *, joint_stop_deg=None):
        self.model = model
        self.start = np.array(start,copy=True)
        self.initial = model.pose(start)
        self.limits = limits
        self.joint_stop_rad = np.deg2rad(limits.joint_deg if joint_stop_deg is None else joint_stop_deg)
        self.mesh_envelope = mesh_envelope
        self.centers = [(self.start,self.initial)]
        if recovery_goal is not None:
            self.centers.append((recovery_goal,model.pose(recovery_goal)))

    def check(self, q, *, measured=False):
        q = self.model.validate(q,measured=measured)
        if self.mesh_envelope is not None:
            self.mesh_envelope.check(q,measured=measured)
        pose = self.model.pose(q)
        for center,initial in self.centers:
            excursion = np.abs(q-center)
            if np.any(excursion>self.joint_stop_rad+1e-10):
                message = 'research joint excursion outside approved corridor'
                if np.ndim(self.joint_stop_rad):
                    axis = np.argmax(excursion-self.joint_stop_rad)
                    origin = 'encoder' if measured else 'target'
                    actual,limit = np.rad2deg([excursion[axis],self.joint_stop_rad[axis]])
                    message += f' ({origin} J{axis+1} {actual:.3f}° > {limit:.3f}°)'
                raise ResearchRejected(message)
            if np.linalg.norm(pose.translation-initial.translation)*1000 > self.limits.tcp_mm + 1e-7:
                raise ResearchRejected('research TCP excursion outside approved corridor')
            rotation = self.model.pin.log3(initial.rotation.T@pose.rotation)
            if np.linalg.norm(rotation) > math.radians(self.limits.rotation_deg) + 1e-10:
                raise ResearchRejected('research orientation outside approved corridor')
        return pose

    def path(self, start, end, *, measured=False):
        distance = np.max(np.abs(end-start))
        pieces = max(1,math.ceil(distance/.02))
        for index in range(1,pieces):
            self.check(start+(end-start)*(index/pieces),measured=measured)

    def step(self, before, after, dt):
        old = self.model.pose(before)
        new = self.check(after)
        speed = np.minimum(self.model.joint_speed,math.radians(self.limits.joint_speed_deg_s))
        if np.any(np.abs(after-before) > speed*dt + 1e-10):
            raise ResearchRejected('research joint step exceeds speed limit')
        tcp_speed = min(self.model.linear_speed,self.limits.tcp_speed_mm_s/1000)
        if np.linalg.norm(new.translation-old.translation) > tcp_speed*dt + 1e-10:
            raise ResearchRejected('research TCP step exceeds speed limit')
        self.path(before,after)
        return new

    def minimum_step_time(self, before, after, old_pose, new_pose):
        speed = np.minimum(self.model.joint_speed,math.radians(self.limits.joint_speed_deg_s))
        tcp_speed = min(self.model.linear_speed,self.limits.tcp_speed_mm_s/1000)
        joint_time = np.max(np.abs(after-before)/speed)
        translation_time = np.linalg.norm(new_pose.translation-old_pose.translation)/tcp_speed
        return float(max(joint_time,translation_time))

    def check_latest_feedback(self, latest, checked, target, lead_s, *, latest_geometry_verified=False):
        # The caller checked the planned encoder sample and its path. Geometric
        # results transfer only when the latest encoder vector is exactly equal.
        moved = not np.array_equal(latest,checked)
        if moved and not latest_geometry_verified:
            self.check(latest,measured=True)
        if np.any(np.abs(target-latest)>self.model.joint_speed*lead_s+1e-10):
            raise ResearchRejected('research exceeded latest encoder lead')
        if moved:
            self.path(latest,target,measured=True)
        return moved


def decode_plan(plan, channel):
    if plan['schema'] != 1 or plan['channel'] != channel:
        raise ValueError('research plan schema or channel mismatch')
    operation = plan.get('operation','research')
    if operation not in ('research',*RECOVERY_OPERATIONS):
        raise ValueError('unsupported research operation')
    zero_motion = plan.get('zero_motion_only',False)
    if type(zero_motion) is not bool or (zero_motion and operation!='research'):
        raise ValueError('zero-motion restriction is a boolean research-only option')
    reuse_collision = plan.get('reuse_waypoint_collision',False)
    if type(reuse_collision) is not bool or (reuse_collision and operation!='research'):
        raise ValueError('collision reuse is a boolean research-only option')
    certified_clearance = plan.get('certified_adjacent_clearance',False)
    if type(certified_clearance) is not bool:
        raise ValueError('adjacent clearance certification must be a boolean')
    enforce_submit_speed = plan.get('enforce_submit_speed',False)
    if type(enforce_submit_speed) is not bool or (enforce_submit_speed and operation!='research'):
        raise ValueError('submit speed enforcement is a boolean research-only option')
    bounded = plan.get('bounded_planner',False)
    if type(bounded) is not bool or (bounded and (operation!='research' or not plan.get('closed_loop'))):
        raise ValueError('bounded planner requires closed-loop research')
    if 'mesh_stop_mm' in plan:
        mesh_stop = plan['mesh_stop_mm']
        if (not isinstance(mesh_stop,dict) or set(mesh_stop)!=set(SWEEP_DIRECTIONS)
                or any(type(value) not in (int,float) or not math.isfinite(value) or value<=0.
                       for value in mesh_stop.values())):
            raise ValueError('invalid research mesh stop thresholds')
    confirm_workspace = plan.get('requires_workspace_confirmation',False)
    if (type(confirm_workspace) is not bool or (confirm_workspace and
            ('mesh_stop_mm' not in plan or 'stationary_peer_q_rad' not in plan
             or not certified_clearance or plan.get('closed_loop')))):
        raise ValueError('a scoped workspace requires a checked fixed path and stationary peer')
    time_scale = plan.get('time_scale',1.)
    if not math.isfinite(time_scale) or not 1<=time_scale<=20:
        raise ValueError('research time scale must be in 1..20')
    submit_offset = plan.get('forward_submit_offset_s',0.)
    if type(submit_offset) not in (int,float) or not math.isfinite(submit_offset) or submit_offset<0:
        raise ValueError('research forward submit offset must be finite and nonnegative')
    submit_spacing = plan.get('forward_min_submit_s',0.)
    if type(submit_spacing) not in (int,float) or not math.isfinite(submit_spacing) or submit_spacing<0:
        raise ValueError('research minimum submit interval must be finite and nonnegative')
    if submit_spacing and (submit_offset or operation!='research'):
        raise ValueError('research minimum submit interval requires ordinary research without a fixed offset')
    limits = Limits(**plan['limits'])
    if 'joint_excursion_stop_deg' in plan:
        joint_stop = plan['joint_excursion_stop_deg']
        if (operation!='research' or not WRIST_RESEARCH_CLIPS.get(channel)
                or plan.get('source_clip_id')!=WRIST_RESEARCH_CLIPS[channel]
                or not confirm_workspace or not enforce_submit_speed or reuse_collision or plan.get('closed_loop') is not None
                or limits.tcp_speed_mm_s>50. or limits.joint_speed_deg_s>20.):
            raise ValueError('wrist scope requires a certified, speed-checked L2 or R2 route with operator confirmation')
        if (not isinstance(joint_stop,list) or len(joint_stop)!=7
                or any(type(value) not in (int,float) or not 0.<value<=ceiling
                       for value,ceiling in zip(joint_stop,[limits.joint_deg]*4+[60.]*3))):
            raise ValueError('invalid per-axis research joint excursion stops')
    if 'tcp_radius_override_mm' in plan:
        radius = plan['tcp_radius_override_mm']
        if ('joint_excursion_stop_deg' not in plan or channel!='can0'
                or type(radius) not in (int,float) or not 0.<radius<=125. or radius!=limits.tcp_mm):
            raise ValueError('combined TCP radius and wrist scope requires the checked R2 route within 125 mm')
    start = np.asarray(plan['start_q_rad'],dtype=float)
    targets = np.asarray(plan['q_rad'],dtype=float)
    if (start.shape!=(7,) or targets.ndim!=2 or targets.shape[1]!=7
            or not np.isfinite(start).all() or not np.isfinite(targets).all()):
        raise ValueError('research waypoints must have seven finite joint values')
    if 'stationary_peer_q_rad' in plan:
        peer = np.asarray(plan['stationary_peer_q_rad'],dtype=float)
        if peer.shape!=(7,) or not np.isfinite(peer).all():
            raise ValueError('certified stationary peer pose must have seven finite joint values')
    sequences = plan['quest_sequences']
    if not 2 <= len(targets) <= 30_000 or len(sequences) != len(targets):
        raise ValueError('research trajectory length or Quest sequence map is invalid')
    if not np.array_equal(start,targets[0]) or not any(np.any(q!=start) for q in targets):
        raise ValueError('research record must begin at its agreed start and include an excursion')
    if operation in RECOVERY_OPERATIONS:
        goal = np.asarray(plan.get('recovery_goal_q_rad'),dtype=float)
        if goal.shape!=(7,) or not np.array_equal(goal,targets[-1]) or np.array_equal(goal,start):
            raise ValueError('recovery path must end at the declared original start')
    if operation=='recovery' and (limits.tcp_speed_mm_s>10. or limits.joint_speed_deg_s>5.):
        raise ValueError('recovery exceeds its authorized speed limits')
    return limits,start,targets,sequences


def workspace_scope(plan):
    """The motion limits shown to the operator for one proposed route."""
    scope = dict(channel=plan['channel'],clip=plan['source_clip_id'],limits=plan['limits'],
                 mesh_stop_mm=plan['mesh_stop_mm'])
    if 'joint_excursion_stop_deg' in plan:
        scope['joint_excursion_stop_deg'] = plan['joint_excursion_stop_deg']
    if 'tcp_radius_override_mm' in plan:
        scope['tcp_radius_override_mm'] = plan['tcp_radius_override_mm']
    return scope


def confirmed_workspace(plan,path,confirmation):
    """Verify the exact supervised scope and return its TCP radius override, if any."""
    digest = hashlib.sha256(path.read_bytes()).hexdigest()
    if (not plan.get('requires_workspace_confirmation') or not isinstance(confirmation,dict)
            or confirmation.get('schema')!=1 or not isinstance(confirmation.get('plans'),dict)
            or not all(confirmation.get(key) is True for key in (
                'path_and_cables_clear','empty_gripper','supervised','estop_accessible'))
            or confirmation.get('plans',{}).get(digest)!=workspace_scope(plan)):
        raise ValueError('verified operator workspace scope required for this plan')
    if 'joint_excursion_stop_deg' in plan:
        return plan.get('tcp_radius_override_mm',0.)
    return plan['limits']['tcp_mm']


def planning_speed_limits(plan,limits):
    if plan.get('bounded_planner'):
        # Plan with pacing margin under the hard submitted-step checks.
        return .85*math.radians(limits.joint_speed_deg_s), .85*limits.tcp_speed_mm_s/1000.
    return None


def verify_stationary_peer_feedback_stop(incident, folder, channel, evidence):
    """Bind a return-only HOLD to the recorded feedback stop on the stationary arm."""
    interlock = (incident/'motion_inhibited.json').read_bytes()
    result = (incident/'result.json').read_bytes()
    if (hashlib.sha256(interlock).hexdigest()!=evidence.get('interlock_sha256')
            or hashlib.sha256(result).hexdigest()!=evidence.get('result_sha256') or not (incident/'stop').is_file()):
        raise ValueError('recorded peer feedback stop changed')
    fault, batch = json.loads(interlock), json.loads(result)
    peer = 'can0' if channel=='can1' else 'can1'
    rounds = batch.get('rounds',[])
    if (fault.get('channel')!=peer or fault.get('reason')!='monitored arm joint feedback unavailable or stale'
            or fault.get('details',{}).get('stage')!='during_worker' or batch.get('execute') is not True
            or batch.get('completed') is not False or not rounds):
        raise ValueError('recovery requires a recorded stationary peer feedback stop')
    last = rounds[-1]
    if (last.get('channel')!=channel or last.get('folder')!=folder.name
            or last.get('actions_applied') is not True or last.get('return_verified') is not False
            or not last.get('returncode') or not 0<last.get('return_waypoints',0)<last.get('test_waypoints',0)):
        raise ValueError('recovery requires the interrupted return from this incident')


def recovery_hold_path(plan):
    """Identify an owned interrupted HOLD for a separately approved return."""
    manifest = Path(plan['recovery_hold_manifest']).resolve()
    raw = manifest.read_bytes()
    if hashlib.sha256(raw).hexdigest()!=plan['recovery_hold_sha256']:
        raise ValueError('recovery HOLD record changed')
    record = json.loads(raw)
    if (manifest.name!='manifest.json' or record.get('mode')!='live' or record.get('channel')!=plan['channel']
            or not record.get('enabled_by_this_session') or record.get('final_enabled_feedback')!=[True]*7):
        raise ValueError('recovery requires the owned HOLD from the recorded incident')
    error = record.get('error')
    peer_stop = plan.get('recovery_peer_feedback_stop')
    if error=='research session stopped' and isinstance(peer_stop,dict):
        verify_stationary_peer_feedback_stop(manifest.parent.parent,manifest.parent,plan['channel'],peer_stop)
    elif error!='test: MOVE_J exceeded the waypoint deadline':
        raise ValueError('recovery requires a supported recorded interruption')
    hold = np.asarray(record.get('final_hold_joints_rad'),dtype=float)
    if hold.shape!=(7,) or not np.isfinite(hold).all() or np.max(np.abs(hold-plan['start_q_rad']))>START_TOL_RAD:
        raise ValueError('recovery start disagrees with the incident HOLD')
    return manifest.parent


def preflight(plan, channel, model, period):
    limits,start,targets,sequences = decode_plan(plan,channel)
    if plan.get('forward_submit_offset_s',0.)>=period:
        raise ValueError('research forward submit offset must be shorter than one control period')
    if plan.get('forward_min_submit_s',0.)>=period:
        raise ValueError('research minimum submit interval must be shorter than one control period')
    forward_period = period*plan.get('time_scale',1.)
    recovery_goal = targets[-1] if plan.get('operation') in RECOVERY_OPERATIONS else None
    mesh_envelope = None
    if 'mesh_stop_mm' in plan:
        from nero_safe_teleop import load_site_rotation

        mesh_anchor = start if recovery_goal is None else recovery_goal
        mesh_envelope = MeshEnvelope(model,mesh_anchor,load_site_rotation(channel)[:,1],plan['mesh_stop_mm'])
    corridor = Corridor(model,start,limits,recovery_goal,mesh_envelope,
                        joint_stop_deg=plan.get('joint_excursion_stop_deg'))
    for a,b in zip(targets,targets[1:]):
        corridor.step(a,b,forward_period)
    corridor.check(start)
    return start,targets,sequences,forward_period,corridor


def run_round(plan, channel, model, *, execute, read, commit, begin, audit, stop, period,
              plan_target=None, checked=None, clock=time.monotonic, wait=time.sleep):
    """Run the same clock and checks in preview and execute.

    read returns a freshly validated encoder vector and timestamp. commit
    receives the checked encoder vector for exact geometry reuse and fills in
    its feedback and submission timestamps around the guarded MOVE_J call.
    """
    operation = plan.get('operation','research')
    recovery = operation in RECOVERY_OPERATIONS
    if operation=='recovery-preview' and execute:
        raise ResearchRejected('recovery preview is read-only')
    if execute and plan.get('zero_motion_only'):
        raise ResearchRejected('research preview plan is read-only')
    start,targets,sequences,forward_period,corridor = checked if checked is not None else preflight(plan,channel,model,period)
    waypoint_deadline = 2*period
    submit_offset = plan.get('forward_submit_offset_s',0.)
    submit_spacing = plan.get('forward_min_submit_s',0.)
    enforce_submit_speed = plan.get('enforce_submit_speed',False)
    waypoint_collision = OrderedDict() if plan.get('reuse_waypoint_collision') else None
    first, first_stamp = read()
    corridor.check(first,measured=True)
    if (np.max(np.abs(first-start)) > START_TOL_RAD or
            np.linalg.norm(model.pose(first).translation-corridor.initial.translation) > START_TOL_M):
        raise ResearchRejected('recorded research start differs from fresh encoder position')
    corridor.path(first,start,measured=True)
    if execute:
        corridor.step(first,start,period)
    audit('research_ready',q_start_rad=start.tolist(),q_measured_rad=first.tolist(),measured_ns=first_stamp,
          planned_ticks=len(targets),execute=execute)
    if stop():
        raise ResearchRejected('research stop before first waypoint')
    begin()

    def wait_until(deadline):
        while not stop():
            left = deadline-clock()
            if left <= 0:
                return
            wait(min(.01,left))
        raise ResearchRejected('research session stopped')

    def settle(target, label):
        deadline = clock()+ENDPOINT_TIMEOUT_S
        stable_since = None
        target_pose = model.pose(target)
        last_stamp = None
        while clock()<deadline:
            if stop():
                raise ResearchRejected('research session stopped while settling')
            if waypoint_collision is not None:
                waypoint_collision.clear()
            measured, measured_stamp = read()
            pose = corridor.check(measured,measured=True)
            az = np.max(np.abs(measured-target))
            shift = np.linalg.norm(pose.translation-target_pose.translation)
            audit('research_feedback',phase=label,measured_ns=measured_stamp,q=measured.tolist(),
                  tcp=pose.homogeneous.tolist(),joint_error_rad=float(az),pos_error_mm=float(shift*1000))
            if not execute:
                return
            if az<=START_TOL_RAD and shift<=START_TOL_M:
                if measured_stamp!=last_stamp:
                    stable_since = measured_stamp if stable_since is None else stable_since
                    if measured_stamp-stable_since >= ENDPOINT_DWELL_S*1e9:
                        return
            else:
                stable_since = None
            last_stamp = measured_stamp
            wait_until(clock()+period)
        raise ResearchRejected(f'{label}: fresh encoder pose did not settle at the declared waypoint')

    def follow(path, ids, period, phase):
        next_tick = clock()
        sent_path = []
        previous = start
        previous_pose,previous_submit = None,None
        for index,(target,sequence) in enumerate(zip(path,ids)):
            wait_until(next_tick)
            tick = clock()
            due = next_tick+waypoint_deadline
            stages = dict(scheduled_tick_ns=round(next_tick*1e9),deadline_ns=round(due*1e9))
            try:
                if waypoint_collision is not None:
                    waypoint_collision.clear()
                measured, measured_stamp = read()
                stages['initial_feedback_ns'] = round(clock()*1e9)
                observed = corridor.check(measured,measured=True)
                pose = None
                if phase=='test' and plan_target is not None:
                    plan_start = clock()
                    proposed = plan_target(index,measured)
                    plan_end = clock()
                    stages['plan_complete_ns'] = round(plan_end*1e9)
                    audit('research_plan_completed',index=index,sequence=sequence,planning_s=plan_end-plan_start)
                    if index:
                        target = proposed
                        pose = corridor.step(previous,target,period)
                if execute and np.any(np.abs(target-measured)>model.joint_speed*waypoint_deadline+1e-10):
                    raise ResearchRejected(f'{phase}: waypoint exceeds existing encoder lead')
                if execute:
                    corridor.path(measured,target,measured=True)
                if clock()>due or stop():
                    raise ResearchRejected(f'{phase}: waypoint expired before submission')
                if pose is None:
                    pose = corridor.check(target)
                stages['geometry_ready_ns'] = round(clock()*1e9)
                pacing_forward = phase=='test' and (submit_offset or submit_spacing)
                if previous_submit is not None and (enforce_submit_speed or phase=='recovery' or pacing_forward):
                    # Spacing may shrink as the endpoint loses its pacing
                    # offset. Preserve the approved speed at actual sends.
                    minimum_time = corridor.minimum_step_time(previous,target,previous_pose,pose)
                    speed_ready = previous_submit+minimum_time
                    pacing = pacing_forward and index<len(targets)-1
                    release = speed_ready
                    if pacing:
                        timing_ready = previous_submit+submit_spacing if submit_spacing else tick+submit_offset
                        stages['submit_timing_ready_ns'] = round(timing_ready*1e9)
                        if submit_spacing:
                            stages['spacing_previous_ns'] = round(previous_submit*1e9)
                        release = max(timing_ready,speed_ready)
                    stages['speed_bound_ready_ns'] = round(speed_ready*1e9)
                    if release>due:
                        raise ResearchRejected(f'{phase}: waypoint expired while pacing submission')
                    wait_until(release)
                    if pacing:
                        stages['pacing_ready_ns'] = round(clock()*1e9)
                    if clock()>due or stop():
                        raise ResearchRejected(f'{phase}: waypoint expired while pacing submission')
                sent = commit(target,due,corridor,measured,stages) if execute else None
                # In preview the completed checks are the hypothetical send.
                # Preserve its time across logging, just as actual SDK sends do.
                submit_time = sent if execute else clock()
            except Exception as error:
                audit('research_waypoint_rejected',phase=phase,index=index,sequence=sequence,tick_ns=round(tick*1e9),
                      error=str(error),stages=stages)
                raise
            late = sent is not None and bool(sent>due)
            audit('research_waypoint',phase=phase,index=index,sequence=sequence,tick_ns=round(tick*1e9),
                  sent_ns=round(sent*1e9) if sent is not None else None,measured_ns=measured_stamp,
                  q_target=target.tolist(),q_observed=measured.tolist(),tcp=pose.homogeneous.tolist(),
                  measured_tcp=observed.homogeneous.tolist(),stages=stages,deadline_missed=late)
            if late:
                raise ResearchRejected(f'{phase}: MOVE_J exceeded the waypoint deadline')
            previous = target
            previous_pose = pose
            previous_submit = submit_time
            sent_path.append(target.copy())
            # Do not release a burst of overdue points. Keep spacing from the
            # last actual loop start when the scheduler runs late.
            next_tick = max(next_tick+period,tick+period)
        return sent_path

    previous_cache = None
    if waypoint_collision is not None:
        previous_cache = model.collision_cache
        model.collision_cache = waypoint_collision
    try:
        settle(start,'start_check')
        if recovery:
            follow(targets,sequences,forward_period,'recovery')
            settle(targets[-1],'recovery_goal_verified' if execute else 'recovery_goal_preview')
            audit('research_complete',return_verified=False,recovery_goal_previewed=not execute,recovery_verified=execute)
            return
        executed_path = follow(targets,sequences,forward_period,'test')
        settle(executed_path[-1],'test_end')
        # Return traverses exactly the checked joint polyline, in reverse and slower.
        follow(reversed(executed_path),reversed(sequences),2*forward_period,'return')
        settle(start,'start_verified')
        audit('research_complete',return_verified=execute)
    finally:
        if waypoint_collision is not None:
            model.collision_cache = previous_cache
