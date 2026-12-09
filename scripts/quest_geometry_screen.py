#!/usr/bin/env python3
"""Offline IK screen on the unscaled targets of an existing Quest experiment."""

import argparse
import hashlib
import json
from pathlib import Path

import numpy as np
from scipy.optimize import least_squares
import scipy

from auto_research_teleop import ARMS, configured_model, head_relative_grip, load_arm, sha256
from nero_research_round import Corridor, Limits, ResearchRejected
from nero_safe_teleop import JOINT_MARGIN_RAD, MotionRejected, ROOT
from quest_timing_report import read_rows


def site_radii(site):
    radii = dict.fromkeys(site['workspace_100mm_clearance_confirmed_channels'], 100.)
    radii.update(site.get('workspace_clearance_mm', {}))
    return radii


def pose_residual(model, pose, target):
    return (pose.translation - target[:3, 3],
            model.pin.log3(target[:3, :3].T @ pose.rotation))


def speed_bound(xyz, seconds, sequence, origin, radius_mm, speed_mm_s):
    """Peak position-error lower bound for any trajectory at these times."""
    time = np.abs(seconds[:, None] - seconds)
    distance = np.linalg.norm(xyz[:, None] - xyz, axis=2)
    travel_deficit = (distance - speed_mm_s * time) / 2
    first, second = np.unravel_index(travel_deficit.argmax(), travel_deficit.shape)
    anchor_distance = np.linalg.norm(xyz - origin, axis=1)
    anchor_deficit = anchor_distance - np.minimum(radius_mm, speed_mm_s * seconds)
    anchor = anchor_deficit.argmax()
    return dict(tcp_speed_mm_s=speed_mm_s,
                peak_error_at_least_mm=float(max(0., travel_deficit[first, second], anchor_deficit[anchor])),
                two_tick_error_at_least_mm=float(travel_deficit[first, second]),
                two_tick_sequences=[sequence[first], sequence[second]],
                start_anchored_error_at_least_mm=float(max(0., anchor_deficit[anchor])),
                start_anchored_sequence=sequence[anchor])


def raw_reference(source, item):
    sequences = list(range(item['replay_from'], item['replay_until']))
    if len(sequences) < 2 or any(seq not in source for seq in sequences):
        raise ValueError(f'{item["clip_id"]}: incomplete raw source')
    selected = [source[seq] for seq in sequences]
    clock = np.array([row['quest_sample_s'] for row in selected])
    if not np.isfinite(clock).all() or (np.diff(clock) <= 0).any():
        raise ValueError(f'{item["clip_id"]}: invalid Quest clock')
    hand, follow, hold = ARMS[item['arm']]
    if any(not row['buttons'].get(follow) or row['buttons'].get(hold) for row in selected):
        raise ValueError(f'{item["clip_id"]}: raw source crosses a clutch edge')
    poses = np.array([head_relative_grip(row['transforms'], hand) for row in selected])
    return clock-clock[0], sequences, poses


def raw_speed_bounds(source, item, radius, speeds):
    elapsed, sequences, poses = raw_reference(source, item)
    positions = 1000 * poses[:, :3, 3]
    # The rigid unit-gain translation map preserves pairwise distances.
    return dict(samples=len(elapsed), quest_duration_s=float(elapsed[-1]),
                bounds=[speed_bound(positions, elapsed, sequences, positions[0], radius, speed)
                        for speed in speeds])


def ordered_time_floor(pair_time):
    """Accumulate the strongest necessary separation along ordered samples."""
    scheduled = np.zeros(len(pair_time))
    predecessors = np.zeros(len(pair_time), dtype=int)
    for end in range(1,len(pair_time)):
        elapsed = scheduled[:end]+pair_time[:end,end]
        predecessors[end] = elapsed.argmax()
        scheduled[end] = elapsed[predecessors[end]]
    chain = [len(pair_time)-1]
    while chain[-1]:
        chain.append(int(predecessors[chain[-1]]))
    return float(scheduled[-1]), chain[::-1]


def motion_bounds(elapsed, sequences, poses, tcp_mm_s, angular_deg_s):
    """Necessary timing for the same ordered 1:1 position and rotation samples."""
    xyz = poses[:, :3, 3]*1000.
    flattened = poses[:, :3, :3].reshape(len(poses),9)
    angle = np.rad2deg(np.arccos(np.clip((flattened@flattened.T-1.)/2.,-1.,1.)))
    np.fill_diagonal(angle,0.)
    distance = np.linalg.norm(xyz[:,None]-xyz[None,:],axis=2)
    rotation_deg = angle.diagonal(offset=1)
    translation_mm = distance.diagonal(offset=1)
    rotation_dt = rotation_deg/angular_deg_s
    translation_dt = translation_mm/tcp_mm_s
    elapsed_between = np.abs(elapsed[:,None]-elapsed)
    rotation_excess = (angle-angular_deg_s*elapsed_between)/2.
    first,last = np.unravel_index(rotation_excess.argmax(),rotation_excess.shape)
    translation_excess = (distance-tcp_mm_s*elapsed_between)/2.
    start_pos,end_pos = np.unravel_index(translation_excess.argmax(),translation_excess.shape)
    tolerances = []
    for position_mm, rotation_bound_deg in ((5.,5.),(10.,5.),(20.,10.)):
        pair_time = np.maximum.reduce(((distance-2.*position_mm)/tcp_mm_s,
                                       (angle-2.*rotation_bound_deg)/angular_deg_s,np.zeros_like(angle)))
        total, chain = ordered_time_floor(pair_time)
        tolerances.append(dict(position_tolerance_mm=position_mm,rotation_tolerance_deg=rotation_bound_deg,
                               minimum_duration_s=total,limiting_quest_sequences=[sequences[i] for i in chain]))
    return dict(tcp_cap_mm_s=tcp_mm_s,tcp_angular_speed_overestimate_deg_s=angular_deg_s,
                minimum_translation_only_s=float(translation_dt.sum()),
                minimum_rotation_only_s=float(rotation_dt.sum()),
                minimum_combined_s=float(np.maximum(translation_dt,rotation_dt).sum()),
                peak_target_angular_speed_deg_s=float(np.max(rotation_deg/np.diff(elapsed))),
                rotation_binding_intervals=int(np.count_nonzero(rotation_dt>translation_dt)),
                rotation_peak_error_at_least_deg=float(rotation_excess[first,last]),
                rotation_error_bound_quest_sequences=[sequences[first],sequences[last]],
                position_peak_error_at_least_mm=float(translation_excess[start_pos,end_pos]),
                position_error_bound_quest_sequences=[sequences[start_pos],sequences[end_pos]],
                duration_floor_with_pose_tolerance=tolerances)


def clip_motion_bounds(item, device, raw):
    elapsed,sequences,poses = raw_reference(raw,item)
    limits = device['device_limits']
    rated_tcp = 1000.*limits['flange']['end_max_linear_vel']
    rated_joints = np.rad2deg([j['max_joint_spd'] for j in limits['joints']])
    comparisons = []
    for tcp,joint in ((50.,20.),(80.,25.)):
        comparisons.append(dict(joint_speed_request_deg_s=joint,
                                **motion_bounds(elapsed,sequences,poses,min(tcp,rated_tcp),
                                                float(np.minimum(rated_joints,joint).sum()))))
    return dict(clip_id=item['clip_id'],channel=item['arm'],quest_duration_s=float(elapsed[-1]),
                quest_samples=len(elapsed),comparisons=comparisons)


def screen_step(corridor, previous, old_pose, target, baseline, dt, timed):
    model = corridor.model
    radius = corridor.limits.tcp_mm / 1000
    excursion = np.deg2rad(corridor.limits.joint_deg)
    lower = np.maximum(corridor.start - excursion, model.lower + JOINT_MARGIN_RAD)
    upper = np.minimum(corridor.start + excursion, model.upper - JOINT_MARGIN_RAD)
    if timed:
        step = np.minimum(model.joint_speed, np.deg2rad(corridor.limits.joint_speed_deg_s)) * dt
        lower = np.maximum(lower, previous - step)
        upper = np.minimum(upper, previous + step)
    lever = np.linalg.norm(model.tool.translation)
    tcp_speed = min(model.linear_speed, corridor.limits.tcp_speed_mm_s / 1000)

    def residual(pose, q):
        xyz, turn = pose_residual(model, pose, target)
        radial_excess = max(0., np.linalg.norm(pose.translation - corridor.initial.translation) - radius)
        step_excess = max(0., np.linalg.norm(pose.translation - old_pose.translation) - tcp_speed * dt) if timed else 0.
        return np.r_[xyz, lever * turn, 5 * radial_excess, 5 * step_excess, .002 * (q - previous)]

    def objective(q):
        return residual(model.pose(q), q)

    best_q, best_pose = previous, old_pose
    best_cost = np.linalg.norm(residual(old_pose, previous))
    seeds = (previous,) if timed else (previous, baseline, corridor.start)
    tried = set()
    for seed in seeds:
        seed = np.clip(seed, lower, upper)
        key = seed.tobytes()
        if key in tried:
            continue
        tried.add(key)
        result = least_squares(objective, seed, bounds=(lower, upper), max_nfev=25,
                               ftol=2e-5, xtol=1e-6, gtol=1e-6)
        # Recheck each actual endpoint and interpolated joint segment. When a
        # solver trial leaves the corridor, bisect toward the last valid point.
        valid, invalid = 0., 1.
        for attempt in range(13):
            fraction = 1. if attempt == 0 else (valid + invalid) / 2
            q = previous + fraction * (result.x - previous)
            try:
                if timed:
                    pose = corridor.step(previous, q, dt)
                else:
                    pose = corridor.check(q)
                    corridor.path(previous, q)
            except (MotionRejected, ResearchRejected):
                invalid = fraction
                continue
            valid = fraction
            cost = np.linalg.norm(residual(pose, q))
            if cost < best_cost:
                best_cost, best_q, best_pose = cost, q, pose
            if fraction == 1.:
                break
        xyz, turn = pose_residual(model, best_pose, target)
        if np.linalg.norm(xyz) <= .001 and np.linalg.norm(turn) <= np.deg2rad(.5):
            break
    return best_q, best_pose


def screen_clip(source, item, manifest, radius, raw):
    model = configured_model(manifest)
    initial_q = np.asarray(item['initial_q_rad'])
    limits = Limits(radius, 180., 30., 100., 30., 10)
    corridor = Corridor(model, initial_q, limits)
    initial_pose = corridor.check(initial_q)
    solvers = ('current', 'geometry_only', 'speed_checked')
    previous = {name: (initial_q, initial_pose) for name in solvers}
    rows = []
    previous_ns = first_ns = None
    for row in read_rows(source / item['log']):
        stamp = row['t_ns']
        first_ns = stamp if first_ns is None else first_ns
        dt = (stamp - previous_ns) / 1e9 if previous_ns is not None else 0.
        if previous_ns is not None and dt <= 0:
            raise ValueError(f'{item["log"]}: non-increasing control clock')
        target = np.asarray(row['ideal_tcp'])
        baseline = np.asarray(row['q'])
        record = dict(elapsed_s=(stamp - first_ns) / 1e9, sequence=row['sequence'],
                      ideal_xyz_mm=(1000 * target[:3, 3]).tolist(), variants={})
        for name in solvers:
            old_q, old_pose = previous[name]
            if name == 'current':
                # Preserve the previous target when an input tick had no proposal.
                q, pose = baseline, model.pose(baseline)
            elif dt:
                q, pose = screen_step(corridor, old_q, old_pose, target, baseline, dt, name == 'speed_checked')
            else:
                q, pose = old_q, old_pose
            xyz, turn = pose_residual(model, pose, target)
            record['variants'][name] = dict(
                position_error_mm=float(np.linalg.norm(xyz) * 1000),
                orientation_error_deg=float(np.rad2deg(np.linalg.norm(turn))),
                joint_excursion_deg=float(np.rad2deg(np.max(np.abs(q - initial_q)))),
                tcp_radius_mm=float(np.linalg.norm(pose.translation - initial_pose.translation) * 1000),
                step_slowdown=(corridor.minimum_step_time(old_q, q, old_pose, pose) / dt if dt else 0.),
                unchanged=bool(np.array_equal(old_q, q)),
            )
            previous[name] = q, pose
        rows.append(record)
        previous_ns = stamp
    if len(rows) < 2:
        raise ValueError(f'{item["log"]}: IK screen requires at least two ticks')

    summaries = {}
    for name in solvers:
        values = [row['variants'][name] for row in rows]
        pos = np.array([r['position_error_mm'] for r in values])
        rot = np.array([r['orientation_error_deg'] for r in values])
        summaries[name] = dict(position_rmse_mm=float(np.sqrt(np.mean(pos**2))),
                               orientation_rmse_deg=float(np.sqrt(np.mean(rot**2))),
                               position_peak_mm=float(pos.max()),
                               within_2mm_and_2deg_ticks=int(np.count_nonzero((pos <= 2.) & (rot <= 2.))),
                               unchanged_steps=sum(r['unchanged'] for r in values[1:]),
                               **{f'max_{key}': max(r[key] for r in values)
                                  for key in ('joint_excursion_deg', 'tcp_radius_mm', 'step_slowdown')})
    speeds = [min(float(model.linear_speed) * 1000, limit) for limit in (50., limits.tcp_speed_mm_s)]
    grid = np.array([row['elapsed_s'] for row in rows])
    grid_sequences = [row['sequence'] for row in rows]
    xyz = np.array([row['ideal_xyz_mm'] for row in rows])
    return dict(clip_id=item['clip_id'], channel=item['arm'], radius_mm=radius, source_log=item['log'],
                source_sha256=hashlib.sha256((source / item['log']).read_bytes()).hexdigest(),
                source_replay_window=[item['replay_from'], item['replay_until']],
                initial_q_rad=initial_q.tolist(), ticks=len(rows), summary=summaries, timeline=rows,
                raw_minimum_peak_error=raw_speed_bounds(raw, item, radius, speeds),
                grid_minimum_peak_error=[speed_bound(xyz, grid, grid_sequences, 1000 * initial_pose.translation,
                                                   radius, speed) for speed in speeds])


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('experiment', type=Path, help='existing experiment directory with the current configuration')
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--site', type=Path, default=ROOT / 'config/live_site.json')
    parser.add_argument('--motion-bounds-only',action='store_true',
                        help='calculate necessary time and pose error without solving IK')
    args = parser.parse_args()
    manifest_bytes = (args.experiment / 'experiment.json').read_bytes()
    experiment = json.loads(manifest_bytes)
    with (args.experiment / 'results.json').open() as stream:
        items = [item for item in json.load(stream) if item['candidate'] == 'current']
    if not items:
        parser.error('the experiment has no current-configuration results')
    session = Path(experiment['session'])
    arms = dict.fromkeys(item['arm'] for item in items)
    experiment_sha256 = hashlib.sha256(manifest_bytes).hexdigest()
    if args.motion_bounds_only:
        for arm in arms:
            if sha256(session/arm/'events.jsonl')!=experiment['event_sha256'][arm]:
                parser.error(f'{arm} recorded input differs from the selected experiment')
    raw = {arm: {r['sequence']: r for r in load_arm(session,arm)['quest_input']} for arm in arms}
    if args.motion_bounds_only:
        result = dict(
            source=str(args.experiment.resolve()),
            input_sha256=dict(experiment=experiment_sha256,recorded_events=experiment['event_sha256']),
            method=('Compute the sum of the necessary time for each pair of consecutive raw Quest poses. '
                    'Each interval needs at least the larger of its translation distance divided by the '
                    'TCP cap and its SO(3) angle divided by the sum of the seven allowed joint speeds. '
                    'The latter is an upper bound on TCP angular speed by the vector triangle inequality. '
                    'The fixed-clock peak pose error bounds are half the pairwise distance in excess of '
                    'available travel in each modality. For a finite error tolerance, deduct twice each '
                    'tolerance from the pair distance before accumulating the longest ordered chain '
                    'of necessary intervals. All are necessary bounds, even if the '
                    'rotation axes could align and with no acceleration, posture, or reach constraints.'),
            results=[clip_motion_bounds(item,experiment['device_manifest'][item['arm']],raw[item['arm']])
                     for item in items])
    else:
        site_bytes = args.site.read_bytes()
        radii = site_radii(json.loads(site_bytes))
        result = dict(
            method=('Per-tick warm-started nonlinear IK using the saved unscaled TCP poses and exact control ticks. '
                    'Geometry checks include the model joint margin, configured self-collision pairs, joint excursion, '
                    'TCP radius and interpolated joint segments. The extra speed-checked variant uses original '
                    'tick intervals and the device and research TCP/joint step limits. The geometry-only slowdown '
                    'is a necessary step-speed factor for the returned path. Neither solver models acceleration, '
                    'dynamics, environment collision, release/return, or CAN. Results are comparisons, not '
                    'global reachability proofs or replay plans.'),
            bound_method=('For fixed-clock comparison, half of each target displacement in excess of maximum '
                          'physical travel between the two ticks is a lower bound on the peak tracking error. '
                          'The start-anchored test also bounds travel from the supplied origin by the site radius. '
                          'Each result uses both the original Quest samples and the saved 50 Hz target grid. '
                          'The two-tick term allows a uniform delay. The start term assumes motion starts at the '
                          'specified clutch origin on the same clock.'),
            implementation_dependencies=dict(scipy=scipy.__version__, numpy=np.__version__),
            input_sha256=dict(experiment=experiment_sha256,
                              site=hashlib.sha256(site_bytes).hexdigest()),
            source=str(args.experiment.resolve()), site=str(args.site.resolve()), results=[],
        )
        for item in items:
            arm = item['arm']
            result['results'].append(screen_clip(args.experiment, item, experiment['device_manifest'][arm],
                                                 radii[arm], raw[arm]))
            print(item['clip_id'], {name: round(metrics['position_rmse_mm'], 2)
                                   for name, metrics in result['results'][-1]['summary'].items()}, flush=True)
    args.output.parent.mkdir(parents=True, exist_ok=True)
    with args.output.open('x') as stream:
        json.dump(result, stream, indent=2, allow_nan=False)
        stream.write('\n')


if __name__ == '__main__':
    main()
