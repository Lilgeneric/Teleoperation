"""Check measured and commanded link motion against a paired route's fixed boundaries."""

from collections import OrderedDict
from dataclasses import replace
import json
from pathlib import Path
from time import perf_counter_ns, thread_time_ns

import numpy as np

from auto_research_teleop import sha256
from nero_research_round import Corridor, MeshEnvelope, ResearchRejected, SWEEP_DIRECTIONS
from nero_safe_teleop import CONTROL_PERIOD_S, load_site_rotation
from quest_bimanual_scope import archived_route_folders, plan_wrist_scopes, route_corridor
from quest_episode import CHANNELS
from quest_swept_motion import qualified_clock, revolute_mesh_radii
from quest_timing_report import percentiles


class PairedMeshEnvelope(MeshEnvelope):
    """Retain the archived directional limits and keep each link on its side."""

    def __init__(self, model, anchor, up, limits_mm, mount, side, lateral_limit_mm, *, reuse_vertex_bounds=True):
        super().__init__(model,anchor,up,limits_mm)
        self.lateral_axis = side*mount[1,:3]
        self.lateral_offset_mm = side*1000.*mount[1,3]
        self.lateral_limit_mm = side*lateral_limit_mm
        self.radii_mm = 1000.*np.stack([radii for _,_,radii,_,_ in revolute_mesh_radii(model,model.geom)])
        self.max_radius_mm = float(self.radii_mm.max())
        self.reuse_vertex_bounds = reuse_vertex_bounds
        self.planned_margins = {}
        self.cache = OrderedDict()
        self.reset_measurements()

    def reset_measurements(self):
        self.cache.clear()
        self.reference = None
        self.evaluations_ns = []
        self.certified_reuses = 0
        self.segment_exact_fallbacks = 0
        self.segments_checked = 0
        self.minimum_pose_margin = np.full(4,np.inf)
        self.minimum_segment_margin = np.full(4,np.inf)

    def exact_geometry(self, q):
        start_ns = perf_counter_ns()
        points = tuple(self.world_points(q))
        site = self.limits_mm-self.displacement_at_points_mm(points)
        lateral = max(float(np.einsum('ij,j->i',p,self.lateral_axis).max()) for p in points)
        margin = np.r_[site,self.lateral_limit_mm-self.lateral_offset_mm-1000.*lateral]
        self.evaluations_ns.append(perf_counter_ns()-start_ns)
        return margin

    def cache_targets(self, route, stop):
        planned = {}
        for q in route:
            if stop():
                raise ResearchRejected('stop during planned mesh margin preparation')
            key = q.tobytes()
            if key not in planned:
                margin = self.exact_geometry(q)
                self.require_margin(margin,'planned')
                margin.setflags(write=False)
                planned[key] = margin
        self.planned_margins = planned

    def margins(self, q, *, exact=False):
        key = q.tobytes()
        planned = self.planned_margins.get(key)
        if planned is not None:
            self.minimum_pose_margin = np.minimum(self.minimum_pose_margin,planned)
            return planned
        stored = self.cache.get(key)
        if stored is not None and (stored[1] or not exact):
            self.cache.move_to_end(key)
            return stored[0]
        margin = None
        computed_exactly = False
        if self.reuse_vertex_bounds and not exact and self.reference is not None:
            anchor,available = self.reference
            # A vertex can move by at most the sum of its ancestor joint arcs.
            # Signed plane distance and the norm of horizontal displacement are
            # 1-Lipschitz in that motion. Only reuse a directly measured anchor.
            displacement = float(np.max(self.radii_mm@np.abs(q-anchor)))+1e-9
            candidate = available-displacement
            if np.isfinite(candidate).all() and np.min(candidate)>=0.:
                margin = candidate
                self.certified_reuses += 1
        if margin is None:
            margin = self.exact_geometry(q)
            self.reference = q.copy(),margin
            computed_exactly = True
        self.minimum_pose_margin = np.minimum(self.minimum_pose_margin,margin)
        self.cache[key] = margin,computed_exactly
        self.cache.move_to_end(key)
        if len(self.cache)>8:
            self.cache.popitem(last=False)
        return margin

    @staticmethod
    def require_margin(margin, context):
        index = int(np.argmin(margin))
        if not np.isfinite(margin).all() or margin[index]<0.:
            face = (*SWEEP_DIRECTIONS,'peer lateral')[index]
            raise ResearchRejected(f'{context} {face} mesh boundary margin {margin[index]:.3f} mm')

    def check(self, q, *, measured):
        self.require_margin(self.margins(q),'encoder' if measured else 'planned')

    def check_segment(self, first, last, *, measured):
        # For a serial chain, each fixed link offset has a second derivative
        # bounded by its length times the square of total ancestor rotation.
        # Every point of the Cartesian chord of the endpoints stays inside the
        # convex directional and lateral bounds. Add at most max(|p''|)/8.
        rotation = float(np.abs(last-first).sum())
        allowance_mm = self.max_radius_mm*rotation**2/8.
        margin = np.minimum(self.margins(first),self.margins(last))-allowance_mm
        if self.reuse_vertex_bounds and np.min(margin)<0.:
            self.segment_exact_fallbacks += 1
            margin = np.minimum(self.margins(first,exact=True),self.margins(last,exact=True))-allowance_mm
        self.minimum_segment_margin = np.minimum(self.minimum_segment_margin,margin)
        self.segments_checked += 1
        self.require_margin(margin,'encoder-to-target path' if measured else 'target path')

    def summary(self):
        def named_margin(values):
            return dict(zip((*SWEEP_DIRECTIONS,'peer_lateral'),
                            (float(v) if np.isfinite(v) else None for v in values),strict=True))

        return dict(evaluations=len(self.evaluations_ns),segments_checked=self.segments_checked,
                    certified_reuses=self.certified_reuses,segment_exact_fallbacks=self.segment_exact_fallbacks,
                    cached_planned_poses=len(self.planned_margins),
                    endpoint_eval_wall_ms=percentiles(np.asarray(self.evaluations_ns)*1e-6),
                    minimum_pose_margin_mm=named_margin(self.minimum_pose_margin),
                    minimum_segment_margin_mm=named_margin(self.minimum_segment_margin))


class EnvelopeCorridor(Corridor):
    def __init__(self, model, start, limits, *, mesh_envelope, cache_planned_margins=False):
        super().__init__(model,start,limits,mesh_envelope=mesh_envelope)
        self.cache_planned_margins = cache_planned_margins
        self.planned_poses = {}
        self.planned_steps = set()

    def certify_targets(self, route, stop):
        if self.cache_planned_margins:
            self.mesh_envelope.cache_targets(route,stop)
        self.planned_poses[route[0].tobytes()] = super().check(route[0])
        for previous,q in zip(route,route[1:]):
            if stop():
                raise ResearchRejected('stop during planned mesh certificate')
            edge = previous.tobytes(),q.tobytes()
            if edge not in self.planned_steps:
                self.planned_poses[edge[1]] = super().step(previous,q,CONTROL_PERIOD_S)
                self.planned_steps.add(edge)
        self.mesh_envelope.reset_measurements()

    def check(self, q, *, measured=False):
        if not measured and (pose := self.planned_poses.get(q.tobytes())) is not None:
            return pose
        return super().check(q,measured=measured)

    def step(self, before, after, dt):
        if dt==CONTROL_PERIOD_S:
            edge = before.tobytes(),after.tobytes()
            if edge in self.planned_steps:
                return self.planned_poses[edge[1]]
        return super().step(before,after,dt)

    def path(self, start, end, *, measured=False):
        self.mesh_envelope.check_segment(start,end,measured=measured)
        super().path(start,end,measured=measured)


def guarded_corridors(corridors, plan_path, envelope_path, mounts, routes, *, stop=lambda:False,
                      reuse_vertex_bounds=True, recovery_speed_cap=None, cache_planned_margins=False):
    plan = json.loads(plan_path.read_text())
    certificate = json.loads(envelope_path.read_text())
    if (plan.get('analysis_only') is not True or certificate.get('analysis_only') is not True
            or certificate.get('motion_output') is not False or certificate['plan_sha256']!=sha256(plan_path)):
        raise ValueError('paired mesh guard requires a matching analysis-only envelope')
    boxes = certificate['mesh_boxes_mm']
    left_edge = max(mesh['upper'][1] for mesh in boxes['can1'].values())
    right_edge = min(mesh['lower'][1] for mesh in boxes['can0'].values())
    gap = right_edge-left_edge
    if not np.isfinite(gap) or gap<=0.:
        raise ValueError('no shared lateral axis separates the planned full-arm sweeps')
    # Keep half of the proven nominal gap and split the remaining excursion equally.
    sides = {'can1':(1.,left_edge+gap/4.),'can0':(-1.,right_edge-gap/4.)}
    wrist_scopes = plan_wrist_scopes(plan)
    site = {}
    for arm,folder in archived_route_folders(plan).items():
        record,_,_ = qualified_clock(folder)
        site[arm] = np.asarray(record['start_q_rad']),record['mesh_stop_mm']
    result = {}
    for arm,old in corridors.items():
        anchor,limits_mm = site[arm]
        side,limit = sides[arm]
        envelope = PairedMeshEnvelope(old.model,anchor,load_site_rotation(arm)[:,1],limits_mm,mounts[arm],side,limit,
                                      reuse_vertex_bounds=reuse_vertex_bounds)
        old.model.collision_cache = OrderedDict()
        if wrist_scopes:
            scoped = route_corridor(old.model,old.start,old.limits,wrist_scopes[arm])
            if recovery_speed_cap is not None:
                # Verify the return start at the measured HOLD, but keep the original scope origins.
                if len(old.centers)!=2:
                    raise ValueError('scoped retrace requires the incident HOLD and the original paired origin')
                scoped.centers = [old.centers[1],scoped.centers[1]]
            old = scoped
        limits = old.limits
        if recovery_speed_cap is not None:
            limits = replace(limits,
                             tcp_speed_mm_s=min(limits.tcp_speed_mm_s,recovery_speed_cap.tcp_speed_mm_s),
                             joint_speed_deg_s=min(limits.joint_speed_deg_s,recovery_speed_cap.joint_speed_deg_s))
        corridor = EnvelopeCorridor(old.model,old.start,limits,mesh_envelope=envelope,
                                    cache_planned_margins=cache_planned_margins)
        corridor.joint_stop_rad = old.joint_stop_rad
        corridor.centers = old.centers
        corridor.certify_targets(routes[arm],stop)
        result[arm] = corridor
    scope = dict(nominal_lateral_gap_mm=gap,reserved_gap_mm=gap/2.,
                       lateral_limits_mm={arm:limit for arm,(_,limit) in sides.items()},
                       site_limits_mm={arm:limits for arm,(_,limits) in site.items()},
                       vertex_displacement_certificate=reuse_vertex_bounds)
    if wrist_scopes:
        scope['wrist_scopes'] = wrist_scopes
    return result,scope


def time_recorded_checks(corridors, routes, gates, forward):
    phases = {gate:[] for gate in ('preparation',*CHANNELS)}
    elapsed, cpu = [], []
    verified = {}
    previous = gates[0][0]
    for tick,samples in enumerate(gates):
        started = perf_counter_ns()
        cpu_start = thread_time_ns()
        for arm,corridor in corridors.items():
            if arm not in verified or not np.array_equal(previous[arm],verified[arm]):
                corridor.check(previous[arm],measured=True)
                verified[arm] = previous[arm]
            if tick:
                corridor.step(routes[arm][tick-1],routes[arm][tick],CONTROL_PERIOD_S)
            corridor.path(previous[arm],routes[arm][tick],measured=True)
        stage = perf_counter_ns()
        phases['preparation'].append((stage-started)*1e-6)
        for gate_index,(gate,snapshot) in enumerate(zip(CHANNELS,samples,strict=True)):
            for arm,q in snapshot.items():
                if not np.array_equal(q,verified[arm]):
                    corridors[arm].check(q,measured=True)
                    verified[arm] = q
                if arm in CHANNELS[gate_index:]:
                    corridors[arm].check_latest_feedback(q,previous[arm],routes[arm][tick],
                                                         2*CONTROL_PERIOD_S,latest_geometry_verified=True)
            end = perf_counter_ns()
            phases[gate].append((end-stage)*1e-6)
            stage = end
        previous = samples[-1]
        elapsed.append((stage-started)*1e-6)
        cpu.append((thread_time_ns()-cpu_start)*1e-6)
    return dict(ticks=len(elapsed),geometry_wall_ms=percentiles(elapsed),geometry_thread_cpu_ms=percentiles(cpu),
                stage_wall_ms={gate:percentiles(times) for gate,times in phases.items()},
                outward_geometry_wall_ms=percentiles(elapsed[:forward]),
                return_geometry_wall_ms=percentiles(elapsed[forward:]),
                arms={arm:c.mesh_envelope.summary() for arm,c in corridors.items()})


def compare_recorded_checks(batch, *, include_interrupted_prefix=False, compare_planned_cache=False):
    """Measure geometry on recorded moving feedback and submitted targets."""
    from auto_research_teleop import configured_model
    from quest_bimanual_live import load, ref, verify_ref
    from quest_bimanual_metrics import audit_rounds
    from quest_bimanual_preview import plan_inputs

    result = load(batch/'result.json')
    if not result['execute'] or len(result['rounds'])!=1:
        raise ValueError('benchmark requires a single physical paired round')
    round_, = result['rounds']
    complete = result['completed'] and round_['return_verified']
    if not complete and not include_interrupted_prefix:
        raise ValueError('benchmark requires a verified return or explicit interrupted-prefix comparison')
    scope = load(verify_ref(result['qualification']))['scope']
    plan_path = verify_ref(scope['plan'])
    envelope_path = verify_ref(scope['mesh_envelope'])
    plan = load(plan_path)
    limits,_,sources,_,mounts,forward,routes = plan_inputs(plan,require_current_hold=False,
                                                          allow_analysis_only=True)
    wrist_scopes = plan_wrist_scopes(plan)
    audit = batch/'events.jsonl'
    (start,rows,end), = audit_rounds([audit])
    route_length = len(routes['can1'])
    if (start is None or not rows or len(rows)!=round_['completed_pairs'] or (end is not None)!=complete
            or len(rows)>route_length or (complete and len(rows)!=route_length)):
        raise ValueError('physical audit does not match the recorded completed targets and return')
    routes = {arm:q[:len(rows)] for arm,q in routes.items()}
    gates = []
    for tick,row in enumerate(rows):
        if any(not np.array_equal(row['target_q_rad'][arm],routes[arm][tick]) for arm in CHANNELS):
            raise ValueError('physical targets differ from the certified path')
        gates.append(tuple({arm:np.asarray(row['transfers'][gate]['feedback'][arm]['q_rad']) for arm in CHANNELS}
                           for gate in CHANNELS))

    cases = []
    order = ((True,False),(True,True),(True,True),(True,False)) if compare_planned_cache else (
        (False,False),(True,False))
    candidates = {}
    for reuse,cache in order:
        if (reuse,cache) in candidates:
            continue
        started = perf_counter_ns()
        models = {arm:configured_model(source) for arm,source in sources.items()}
        for arm,model in models.items():
            if not model.certify_adjacent_clearance():
                raise ValueError(f'{arm}: cannot restore the physical collision model')
        corridors = {arm:route_corridor(model,routes[arm][0],limits,wrist_scopes.get(arm)) for arm,model in models.items()}
        corridors,_ = guarded_corridors(corridors,plan_path,envelope_path,mounts,routes,reuse_vertex_bounds=reuse,
                                        cache_planned_margins=cache)
        candidates[reuse,cache] = corridors,(perf_counter_ns()-started)*1e-9
    for reuse,cache in order:
        corridors,preflight = candidates[reuse,cache]
        for corridor in corridors.values():
            corridor.mesh_envelope.reset_measurements()
            corridor.model.collision_cache.clear()
        timings = time_recorded_checks(corridors,routes,gates,forward)
        cases.append(dict(reuse_vertex_bounds=reuse,cached_planned_margins=cache,preflight_s=preflight,**timings))
    return dict(analysis_only=True,motion_output=False,events=ref(audit),plan=ref(plan_path),
                recorded_return_verified=complete,cases=cases,
                method='Replay both recorded moving encoder gates and use the previous pair for the preparation '
                       'snapshot. Time geometry only on one host; encoder reads, sleeps and CAN writes are excluded.')


if __name__=='__main__':
    import argparse
    from quest_episode import document

    parser = argparse.ArgumentParser(description=compare_recorded_checks.__doc__)
    parser.add_argument('batch',type=Path)
    parser.add_argument('--output',type=Path,required=True)
    parser.add_argument('--include-interrupted-prefix',action='store_true')
    parser.add_argument('--compare-planned-cache',action='store_true')
    args = parser.parse_args()
    document(args.output,compare_recorded_checks(args.batch,include_interrupted_prefix=args.include_interrupted_prefix,
                                                 compare_planned_cache=args.compare_planned_cache))
