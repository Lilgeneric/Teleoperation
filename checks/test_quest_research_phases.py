import json
from pathlib import Path
import sys
from types import SimpleNamespace

import numpy as np
import pytest
from scipy.interpolate import BSpline, CubicHermiteSpline, PchipInterpolator, make_interp_spline
from scipy.spatial.transform import Rotation

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'scripts'))
from auto_research_teleop import ProjectionCarryReference, TimestampGripFilter, replay_window
import quest_clearance_preview
import quest_research_batch
import quest_research_metrics
import quest_joint_retime
import quest_trajectory_ik
from quest_clearance_rebase import offset_requirements
from quest_geometry_screen import motion_bounds
from quest_joint_start_rebase import JointStartObjective, MeshClearancePenalty, referenced_poses
from quest_joint_smoothing_ab import smooth_joint_positions
from quest_research_batch import ordered_entries
from nero_research_round import ResearchRejected
from nero_safe_teleop import FollowInterruption, GripFilter
from quest_research_compute import WaypointPoseReuse
from quest_input_retime import sample_path
from quest_research_metrics import (DT, command_audit, measure_recorded_stops, mixed_motion, preview_budget,
                                    submission_timing, translation_phases)
from quest_research_plant import compare_cadence, rate_fit_grid
from quest_replay_feedback_screen import modeled_phase
from quest_swept_motion import geometry_bounds, rebased_submission_projection, submission_projection
from quest_trajectory_ik import geometry_check


def test_common_alignment_stays_inside_a_long_reference_span():
    start = 33_862_527_988
    step = 20_000_000
    end = start+2029*step
    sample = (np.zeros(7),np.eye(4))
    reference = dict.fromkeys(range(start,end+1,step),sample)
    measured = dict.fromkeys(range(0,end+step,step),sample)

    [(grid,_,_)] = list(quest_research_metrics.align(reference, measured))

    assert len(grid) == 2029
    assert grid[0] == pytest.approx(start*1e-9)
    assert grid[-1] == pytest.approx((end-step)*1e-9)


def test_native_retimed_comparison_requires_same_original_poses_and_matches_valid_samples(tmp_path):
    from quest_joint_can_capture import raw_pose_digest

    phase = np.array([0.,.12,.24,.36])
    poses = np.repeat(np.eye(4)[None],len(phase),axis=0)
    key = 'tcp_mm_jerk_s3'
    reference, candidate = (tmp_path/name for name in ('single.json','paired.json'))

    def save(path, clock, poses, samples):
        labels = {name:{key:samples} for name in ('command','native_can','sdk_cache')}
        row = dict(phase_ms=0,aligned_samples=100,submit_to_feedback={},raw_phase_s=phase.tolist(),
                   reference_phase_sha256=clock,raw_pose_reference_sha256=raw_pose_digest(phase,poses),
                   on_raw_phase={'8_hz':labels})
        path.write_text(json.dumps(dict(channel='can1',rounds=[row])))

    save(reference,'single-clock',poses,[20.,None,4.,8.])
    save(candidate,'paired-clock',poses,[None,99.,2.,4.])
    with pytest.raises(ValueError,match='requested phase alignment'):
        quest_research_metrics.compare_native_phase_reports(reference,candidate)
    comparison = quest_research_metrics.compare_native_phase_reports(reference,candidate,allow_retiming=True)
    assert comparison['bands']['8_hz']['native_can'][key] == pytest.approx(
        dict(samples=2,reference_p95=7.8,candidate_p95=3.9))

    poses[2,0,3] = .001
    save(candidate,'paired-clock',poses,[None,99.,2.,4.])
    with pytest.raises(ValueError,match='requested phase alignment'):
        quest_research_metrics.compare_native_phase_reports(reference,candidate,allow_retiming=True)


def test_return_jerk_pairs_the_shared_moving_waypoints_before_the_new_hold_bridge(tmp_path):
    reference,candidate = (tmp_path/name for name in ('reference.json','candidate.json'))
    key = 'joint_rad_jerk_s3'

    def save(path, hashes, samples):
        bands = {'8_hz':{label:{key:samples} for label in ('command','native_can','sdk_cache')}}
        run = dict(return_target_sha256=hashes,nominal_return_s=12.,on_moving_target=bands)
        path.write_text(json.dumps(dict(channel='can0',paired=True,rounds=[run])))

    save(reference,['first','second','third','old-bridge'],[None,1.,3.,100.])
    save(candidate,['first','second','third','new-bridge','more'],[10.,2.,4.,999.,999.])
    actual = quest_research_metrics.compare_paired_return_reports(reference,candidate)
    assert actual['common_moving_targets']==3
    assert actual['bands']['8_hz']['native_can'][key] == pytest.approx(
        dict(samples=2,reference_p95=2.9,candidate_p95=3.9))


def test_native_can_capture_skips_non_joint_frames_already_queued_at_start(monkeypatch,tmp_path):
    from contextlib import nullcontext
    from itertools import count
    from types import SimpleNamespace

    import quest_joint_can_capture as capture

    angular_frames = [capture.can.Message(arbitration_id=aid,is_extended_id=False,data=bytes(8))
                      for aid in capture.JOINT_IDS]
    pending = iter([capture.can.Message(arbitration_id=0x262,is_extended_id=False,data=bytes(8)),
                    capture.can.Message(arbitration_id=capture.JOINT_IDS[0],is_extended_id=True,data=bytes(8)),
                    *angular_frames])
    bus = SimpleNamespace(recv=lambda _:next(pending,None))
    ticks = count(step=.01)
    output = tmp_path/'capture.jsonl'
    monkeypatch.setattr(capture.can,'Bus',lambda **_:nullcontext(bus))
    monkeypatch.setattr(capture.signal,'signal',lambda *unused:None)
    monkeypatch.setattr(capture,'time',SimpleNamespace(monotonic=lambda:next(ticks),monotonic_ns=lambda:0,
                                                      time_ns=lambda:0))
    monkeypatch.setattr(sys,'argv',['capture','can0','--seconds','.08','--output',str(output)])
    assert capture.main()==0
    assert [json.loads(line)['id'] for line in output.read_text().splitlines()]==list(capture.JOINT_IDS)


def test_exact_grip_gain_preserves_constant_input_across_irregular_intervals():
    import pinocchio as pin

    class FixedBandwidthGrip(TimestampGripFilter):
        POSITION_BETA = 0.
        ROTATION_BETA = 0.

    pose = np.eye(4)
    direct = FixedBandwidthGrip(pin, pose, 0., signed_velocity=False, exact_gain=True)
    subdivided = FixedBandwidthGrip(pin, pose, 0., signed_velocity=False, exact_gain=True)
    target = pose.copy()
    target[0, 3] = .040
    target[:3, :3] = pin.exp3(np.array([.4, 0., 0.]))
    for stamp in (.008, .019, .041):
        subdivided.sample(target, stamp)
    expected = -np.expm1(-2*np.pi*direct.MIN_HZ*.041)
    np.testing.assert_allclose(subdivided.filtered, direct.sample(target, .041), atol=1e-13)
    assert direct.filtered[0, 3] == pytest.approx(.040*expected)
    assert pin.log3(direct.filtered[:3, :3])[0] == pytest.approx(.4*expected)


def test_signed_grip_speed_reduces_bandwidth_on_reversal_in_both_modalities():
    import pinocchio as pin

    pose = np.eye(4)
    pose[:3, :3] = pin.exp3(np.array([1.1, 0., 0.]))
    target = pose.copy()
    target[1, 3] = .040
    target[:3, :3] = pin.exp3(np.array([0., .4, 0.])) @ pose[:3, :3]
    signed = TimestampGripFilter(pin, pose, 0., signed_velocity=True, exact_gain=False)
    unsigned = TimestampGripFilter(pin, pose, 0., signed_velocity=False, exact_gain=False)
    np.testing.assert_allclose(signed.sample(target, .012), unsigned.sample(target, .012))
    signed.sample(pose, .025)
    unsigned.sample(pose, .025)
    assert np.all(signed.speed < unsigned.speed)
    before_pause = signed.filtered.copy()
    np.testing.assert_array_equal(signed.sample(target, .025), before_pause)
    with pytest.raises(FollowInterruption):
        signed.sample(target, 1.)
    np.testing.assert_array_equal(signed.filtered, before_pause)
    signed.reset(target, 1.)
    np.testing.assert_array_equal(signed.velocity, np.zeros((2, 3)))
    np.testing.assert_array_equal(signed.filtered, target)


def test_wrist_only_filter_preserves_baseline_translation_under_mixed_input():
    import pinocchio as pin

    pose = np.eye(4)
    baseline = GripFilter(pin, pose, 0.)
    wrist = TimestampGripFilter(pin, pose, 0., signed_velocity=(False,True), exact_gain=False)
    wrist.MIN_HZ = np.array([6.,4.])
    for stamp, displacement, angle in ((.011,.017,.017),(.026,.012,-.010),(.040,.008,-.019)):
        target = pose.copy()
        target[:3, 3] = [displacement,-2.*displacement,.5*displacement]
        target[:3, :3] = pin.exp3(np.array([0.,angle,0.]))
        expected = baseline.sample(target,stamp)
        filtered = wrist.sample(target,stamp)
        np.testing.assert_allclose(filtered[:3, 3],expected[:3, 3],atol=1e-15)
    assert not np.allclose(filtered[:3, :3],expected[:3, :3])


def test_native_pose_time_bound_adds_alternating_translation_and_rotation_limits():
    poses = np.tile(np.eye(4),(3,1,1))
    poses[1:, 0, 3] = .050
    poses[2, :3, :3] = Rotation.from_euler('z',-270.,degrees=True).as_matrix()
    result = motion_bounds(np.array([0.,.1,.2]), [10,11,12], poses, 50., 90.)
    assert result['minimum_translation_only_s'] == pytest.approx(1.)
    assert result['minimum_rotation_only_s'] == pytest.approx(1.)
    assert result['minimum_combined_s'] == pytest.approx(2.)
    assert result['rotation_binding_intervals'] == 1
    assert result['rotation_peak_error_at_least_deg'] == pytest.approx(40.5)
    assert result['rotation_error_bound_quest_sequences'] == [11,12]
    assert result['position_peak_error_at_least_mm'] == pytest.approx(22.5)
    assert result['position_error_bound_quest_sequences'] == [10,11]
    tight = result['duration_floor_with_pose_tolerance'][0]
    assert tight['minimum_duration_s'] == pytest.approx(40./50.+80./90.)
    assert tight['limiting_quest_sequences'] == [10,11,12]


@pytest.mark.parametrize(('next_x','expected_carry_mm'),[(.020,2.),(.010,0.),(.004,0.)])
def test_projection_carry_requires_continuing_input_in_the_same_direction(next_x,expected_carry_mm):
    import pinocchio as pin

    origin = np.eye(4)
    reference = ProjectionCarryReference(origin,pin.SE3.Identity(),np.eye(3),True,carry_limits=(.002,.01))
    hand = origin.copy()
    hand[0,3] = .01
    _,target = reference.targets(hand)
    accepted = pin.SE3(np.eye(3),np.array([.002,0.,0.]))
    reference.commit(hand,target,accepted,True,recoverable=True)
    following = hand.copy()
    following[0,3] = next_x
    ideal,_ = reference.targets(following)
    assert ideal.translation[0] == pytest.approx(next_x)
    assert reference.applied_carry[0]*1000. == pytest.approx(expected_carry_mm)


def test_waypoint_pose_reuse_keeps_cached_results_independent_of_returned_poses():
    calls = []

    def calculate(q):
        calls.append(q.copy())
        return np.eye(4)

    pose = WaypointPoseReuse(calculate)
    q = np.zeros(7)
    first = pose(q)
    first[0,3] = 1.
    second = pose(q.copy())
    second[0,3] = 2.
    assert pose(q)[0,3] == 0.
    assert (pose.requests,pose.hits,len(calls)) == (3,2,1)
    q[0] = 0.000001
    pose(q)
    pose.cache.clear()
    pose(q)
    assert (pose.requests,pose.hits,len(calls)) == (5,2,3)


def test_swept_chord_bounds_cover_dense_mixed_joint_segments():
    import hppfcl
    import pinocchio as pin

    model = pin.Model()
    a = model.addJoint(0,pin.JointModelRZ(),pin.SE3.Identity(),'a')
    b = model.addJoint(a,pin.JointModelRY(),pin.SE3(np.eye(3),np.array([.3,.1,.1])),'b')
    geometry = pin.GeometryModel()
    geometry.addGeometryObject(pin.GeometryObject('sample',b,pin.SE3(np.eye(3),np.array([.2,-.08,.1])),
                                                  hppfcl.Box(.07,.05,.04)))
    robot = SimpleNamespace(pin=pin,model=model,data=model.createData())
    q = np.array([[.1,.2],[.22,-.1],[.45,.02],[.25,-.12],[.08,.19]])
    dense = np.vstack([np.linspace(lo,hi,51)[:-1] for lo,hi in zip(q,q[1:])]+[q[-1:]])
    up = np.array([.1,-.2,1.])
    up /= np.linalg.norm(up)
    coarse, = geometry_bounds(robot,geometry,q,up=up)
    fine, = geometry_bounds(robot,geometry,dense,up=up)
    assert coarse['displacement_margin_mm'] < .6*coarse['arc_margin_mm']
    for k in ('radius_bound_mm','down_bound_mm','up_bound_mm','horizontal_bound_mm'):
        assert coarse[k]>=fine[k]-fine['displacement_margin_mm']
    assert np.all(np.asarray(coarse['xyz_min_mm'])<=np.asarray(fine['xyz_min_mm'])+fine['displacement_margin_mm'])
    assert np.all(np.asarray(coarse['xyz_max_mm'])>=np.asarray(fine['xyz_max_mm'])-fine['displacement_margin_mm'])


def test_rebased_geometry_uses_original_hold_but_times_the_actual_first_step():
    from nero_research_round import Limits

    def position(q):
        return SimpleNamespace(translation=np.array([q[0],0.,0.]),rotation=np.eye(3))

    model = SimpleNamespace(pose=position,validate=lambda q, measured=False: q,
                            pin=SimpleNamespace(log3=lambda _:np.zeros(3)),
                            joint_speed=np.full(7,2.),linear_speed=.2)
    limits = Limits(200.,90.,30.,50.,20.,10)
    origin = np.zeros(7)
    path = np.zeros((3,7))
    path[:,0] = [.19,0.,-.19]
    phase = np.array([0.,1.,2.])
    old = geometry_check(model,path[0],path,limits,phase)
    new = geometry_check(model,origin,path,limits,phase)
    assert old['first_geometry_rejection']['tick']==2
    assert new['first_geometry_rejection'] is None
    assert new['piecewise_speed_time_floor_s']==pytest.approx(7.6)


def test_rebased_fit_uses_one_joint_box_centered_on_original_hold(monkeypatch):
    hold = np.zeros(7)
    anchor = np.full(7,.3)
    model = SimpleNamespace(lower=np.full(7,-2.),upper=np.full(7,2.))
    seed = np.stack((anchor,np.full(7,-.3),np.full(7,-.4)))

    def least_squares(_objective,x,*,bounds,**unused):
        assert bounds[0] == pytest.approx(np.full(14,-np.deg2rad(29.5)))
        assert bounds[1] == pytest.approx(np.full(14,np.deg2rad(29.5)))
        return SimpleNamespace(x=x,nfev=1,cost=0.,success=True)

    monkeypatch.setattr(quest_trajectory_ik,'least_squares',least_squares)
    path,_ = quest_trajectory_ik.fit(model,anchor,[None]*3,{'original':seed},29.5,1,original_hold=hold)
    assert path == pytest.approx(seed)


@pytest.mark.parametrize('with_mesh',[False,True])
def test_joint_start_derivative_and_rebasing_preserve_relative_pose(with_mesh):
    from nero_safe_teleop import Model

    model = Model()
    hold = np.array([.2,1.0,-.9,1.6,.1,.4,.2])
    seed = hold+np.array([[.03,.02,-.03,.04,.05,-.02,.01],
                         [.15,-.11,.04,.13,-.18,.09,.08],
                         [.23,-.22,-.01,.11,-.24,.14,.02],
                         [.16,-.16,-.06,.11,-.17,.10,-.1]])
    source = np.stack([model.pose(q).homogeneous for q in seed[::-1]])
    relocated = referenced_poses(model.pin,model.pose(seed[0]),source)
    for pose,original in zip(relocated,source):
        assert pose.translation-relocated[0].translation == pytest.approx(original[:3,3]-source[0,:3,3])
        assert pose.rotation@relocated[0].rotation.T == pytest.approx(original[:3,:3]@source[0,:3,:3].T)
    mesh = MeshClearancePenalty(model,hold,np.array([0.,0.,1.]),np.full(3,.012)) if with_mesh else None
    weights = [.01,.01,.01,.01,.01,.07,.01] if with_mesh else None
    objective = JointStartObjective(model,hold,source,.04,mesh,weights)
    x = seed.ravel()
    step = np.linspace(-.4,.6,len(x))
    h = 1e-6
    numeric = (objective.residual(x+h*step)-objective.residual(x-h*step))/(2*h)
    assert objective.derivative(x)@step == pytest.approx(numeric,abs=1e-7)


@pytest.mark.parametrize('scope',['standard','radius','wrist','combined'])
def test_qualified_batch_preserves_path_pacing_and_peer_reference(tmp_path,scope):
    start = [0.] * 7
    stationary_peer = [.1] * 7
    axes = ('down','horizontal','up')
    mesh_stop = dict.fromkeys(axes,105.)
    channel,peer = ('can0','can1') if scope=='combined' else ('can1','can0')
    limits = dict(tcp_mm=125. if scope=='combined' else 200., rotation_deg=90., joint_deg=30., tcp_speed_mm_s=50.,
                  joint_speed_deg_s=20., controller_speed_percent=10)
    clip = {'wrist':'L2','combined':'R2'}.get(scope,'L3')
    plan = dict(schema=1, channel=channel, candidate='rebased-full', source_clip_id=clip,
                start_q_rad=start, q_rad=[start, [.001] + start[1:]], quest_sequences=[10, 11],
                retained_ticks=2, source_ticks=2, trim_reason=None, limits=limits, zero_motion_only=True,
                enforce_submit_speed=True, certified_adjacent_clearance=True, stationary_peer_q_rad=stationary_peer,
                mesh_stop_mm=mesh_stop)
    certificate = tmp_path/'qualification.json'
    report = dict(
        clip=clip, channel=channel, peer_channel=peer, peer_q_rad=stationary_peer, whole_tick_count=2,
        mesh_bound_mm=dict.fromkeys(axes,90.), mesh_reserved_limit_mm=dict.fromkeys(axes,100.),
        mesh_site_limit_mm=dict.fromkeys(axes,110.), mesh_stop_mm=mesh_stop,
        peer_clearance=dict(minimum_clearance_lower_mm=5.))
    proposed = scope in ('radius','combined')
    preview = tmp_path/('diagnostic_virtual_batch' if proposed else 'preview_batch')
    metadata = {}
    if proposed:
        report.update(configured_tcp_radius_mm=100.,diagnostic_tcp_radius_mm=limits['tcp_mm'])
        metadata['diagnostic_tcp_radius_mm'] = limits['tcp_mm']
    if scope in ('wrist','combined'):
        report['joint_excursion_stop_deg'] = [30]*4+[60,40,60]
        plan.update(joint_excursion_stop_deg=report['joint_excursion_stop_deg'],requires_workspace_confirmation=True)
    if scope=='combined':
        plan['tcp_radius_override_mm'] = limits['tcp_mm']
    quest_research_batch.document(certificate,report)
    quest_research_batch.save_batch(preview,[plan],limits,'listed',stationary_peer=peer,
                                   qualification_sha256=quest_research_batch.sha256(certificate),**metadata)
    output = tmp_path/'batch'
    args = SimpleNamespace(qualification=[tmp_path],output=output,propose_workspace=proposed)
    quest_research_batch.prepare_qualified(args)
    manifest,_ = quest_research_batch.load_batch(output)
    original,_ = quest_research_batch.load_batch(preview)
    copied = json.loads((output/manifest['plans'][0]['file']).read_text())
    untouched = json.loads((preview/original['plans'][0]['file']).read_text())
    assert untouched==plan
    expected = dict(plan,candidate=f'{clip.lower()}-paced-full')
    expected.pop('zero_motion_only')
    if proposed:
        expected['requires_workspace_confirmation'] = True
    assert copied==expected

    certificate.write_text(certificate.read_text()+' ')
    with pytest.raises(ValueError,match='matching single-path clearance qualification'):
        args.output = tmp_path/'rejected'
        quest_research_batch.prepare_qualified(args)


def test_phase_delay_uses_matching_direction_and_reports_missing_reversal():
    ticks = np.arange(100)
    departure = np.clip(ticks - 15, 0, 25)
    reversal = np.clip(ticks - 55, 0, 25)
    hand = .001 * (departure - reversal)
    command = np.r_[np.zeros(4), hand[:-4]]
    feedback = np.r_[np.zeros(7), departure[:-7]] * .001

    def tcp(x):
        pose = np.eye(4)
        pose[0, 3] = x
        return pose.tolist()

    rows = [dict(elapsed_s=i * DT, ideal_tcp=tcp(x), tcp=tcp(y), modeled_pose=tcp(z))
            for i, (x, y, z) in enumerate(zip(hand, command, feedback))]
    phases = translation_phases(rows)
    assert phases['axis'] == 'X'
    onset, reverse = (phases['events'][name] for name in ('onset', 'reversal'))
    assert (onset['direction'], reverse['direction']) == (1, -1)
    assert onset['command']['lag_ms'] == pytest.approx(80.)
    assert reverse['command']['lag_ms'] == pytest.approx(80.)
    assert onset['modeled_feedback']['lag_ms'] == pytest.approx(140.)
    assert reverse['modeled_feedback']['lag_ms'] is None


def test_replay_window_keeps_recorded_rows_and_exclusive_end():
    held = [{'sequence': i} for i in range(50,60)]
    release = {'sequence':60}
    selected, end = replay_window(held, release, dict(replay_from=54, replay_until=59))
    assert selected == held[4:9] and end is held[9]
    selected, end = replay_window(held, release, dict(replay_from=54, stops=[dict(start=58,end=60)]))
    assert selected == held[4:] and end is release
    with pytest.raises(ValueError, match='stop window outside replay bounds'):
        replay_window(held, release, dict(replay_from=54, stops=[dict(start=53,end=60)]))


def test_retiming_preserves_nonuniform_quest_timing_unscaled_positions_and_short_rotation_arc():
    rows=[]
    for sequence,elapsed,xyz,angle in [(100,0.,0.,170.),(101,.02,.03,180.),(102,.08,.06,-170.)]:
        pose=np.eye(4)
        pose[0,3]=xyz
        pose[:3,:3]=Rotation.from_euler('z',angle,degrees=True).as_matrix()
        rows.append(dict(quest_sample_s=elapsed,sequence=sequence,transforms={'head':np.eye(4),'r':pose}))
    poses,phase,sequences=sample_path(rows,'can0',2)
    assert len(poses)==9
    assert phase.tolist()==pytest.approx(np.arange(9)*.01)
    assert sequences==[100,100,101,101,101,101,101,101,102]
    assert poses[:,:3,3] == pytest.approx(np.c_[np.interp(phase,[0,.02,.08],[0,.03,.06]),np.zeros((9,2))])
    assert poses[2,:3,:3]==pytest.approx(Rotation.from_euler('z',180.,degrees=True).as_matrix())
    assert poses[-1]==pytest.approx(rows[-1]['transforms']['r'])


def test_phase_optimization_brakes_across_irregular_samples_and_respects_limits(monkeypatch):
    phase = np.array([0.,.02,.04,.055,.08,.095,.12])
    joint = np.c_[[0.,.001,.006,.018,.02,.018,.015],np.zeros((len(phase),6))]
    shape = PchipInterpolator(phase,joint,axis=0)
    model = SimpleNamespace(joint_speed=np.full(7,.2),joint_acc=np.full(7,3.),linear_speed=.08)
    limits = SimpleNamespace(joint_speed_deg_s=30.,tcp_speed_mm_s=100.)
    monkeypatch.setattr(quest_joint_retime,'tcp_speeds',lambda model,q,dq: np.abs(dq[:,0])*.3)

    time,slopes = quest_joint_retime.constrained_clock(model,shape,phase,limits)
    clock = CubicHermiteSpline(time,phase,slopes)
    assert slopes[0] == slopes[-1] == 0.
    assert clock(time) == pytest.approx(phase)
    samples = np.linspace(0.,time[-1],500)
    axis = clock(samples)
    assert np.all(np.diff(axis) > 0.)
    assert np.max(clock(samples,1)) <= 1. + 1e-12
    q,velocity,acceleration = quest_joint_retime.dynamics(shape,clock,samples)
    assert np.max(np.abs(velocity)) <= 1.05*model.joint_speed[0]
    assert np.max(np.abs(acceleration)) <= 1.05*model.joint_acc[0]
    assert q[[0,-1]] == pytest.approx(joint[[0,-1]])


def test_retimed_tracking_uses_scheduled_quest_targets_and_measured_encoder_pose(tmp_path):
    poses=np.repeat(np.eye(4)[None],24,axis=0)
    poses[:,0,3]=.001*np.arange(len(poses))
    plan=tmp_path/'plan.json'
    plan.write_text(json.dumps(dict(input_time_scale=5,input_source_phase_s=(np.arange(len(poses))*.004).tolist(),
        closed_loop=dict(samples=[[i*.02,pose.tolist()] for i,pose in enumerate(poses)],rotation=True,
                         basis=np.eye(3).tolist(),translation_basis=np.eye(3).tolist()))))
    (tmp_path/'manifest.json').write_text(json.dumps(dict(research_plan=str(plan))))
    submissions=[]
    commanded={}
    measured={}
    for i,pose in enumerate(poses):
        tick=i*20_000_000
        submissions.append(dict(index=i,q_target=[0.]*7,stages=dict(scheduled_tick_ns=tick)))
        commanded[tick]=([0.]*7,pose)
        actual=pose.copy()
        actual[0,3]-=.002
        measured[tick]=([0.]*7,actual)
    tracked=quest_research_metrics.retimed_input_tracking(tmp_path,submissions,commanded,measured)
    assert tracked['output_to_quest']['tcp_rmse_mm']==pytest.approx(0.)
    assert tracked['encoder_to_quest']['tcp_rmse_mm']==pytest.approx(2.)
    assert tracked['scheduled_reference'][-1]['ideal_tcp']==poses[-1].tolist()


def test_full_path_metrics_use_scheduled_phase_after_entry(tmp_path):
    entry_ticks = 3
    phase = np.linspace(0.,.16,17)
    poses = np.repeat(np.eye(4)[None],len(phase),axis=0)
    poses[:,0,3] = phase*.1
    joints = [[i*.001] + [0.]*6 for i in range(entry_ticks+len(phase))]
    limits = dict(tcp_mm=200.,rotation_deg=90.,joint_deg=30.,tcp_speed_mm_s=50.,
                  joint_speed_deg_s=20.,controller_speed_percent=10)
    plan = dict(schema=1,channel='can1',candidate='rebased-full',source_clip_id='L3',
                zero_motion_only=True,stationary_peer_q_rad=[.1]*7,limits=limits,
                start_q_rad=joints[0],q_rad=joints,quest_sequences=list(range(len(joints))),
                retained_ticks=len(joints),source_ticks=len(phase),trim_reason=None)
    cert = tmp_path/'qualification'
    preview = cert/'preview_batch'
    quest_research_batch.save_batch(preview,[plan],limits,'listed')
    write = quest_research_batch.document
    write(cert/'qualification.json',dict(channel='can1',clip='L3',test_start_tick=entry_ticks,
                                        test=dict(duration_s=(len(phase)-1)*.02)))
    write(cert/'test_timeline.json',dict(scheduled_input_phase_s=phase.tolist(),
                                        raw_phase_s=phase.tolist(),raw_target_tcp=poses.tolist()))
    actual_plan = tmp_path/'plan.json'
    write(actual_plan,{key:value for key,value in plan.items() if key!='zero_motion_only'})
    trial = tmp_path/'01_01_can1'
    trial.mkdir()
    write(tmp_path/'result.json',dict(execute=True,rounds=[dict(channel='can1',folder=trial.name,return_verified=True)]))
    write(trial/'manifest.json',dict(research_plan=str(actual_plan)))
    events = []
    for index,joint in enumerate(joints):
        tick = index*20_000_000
        pose = poses[index-entry_ticks].copy() if index>=entry_ticks else np.eye(4)
        observed = pose.copy()
        observed[0,3] -= .002 if index>=entry_ticks else 1.
        events.append(dict(event='research_waypoint',phase='test',index=index,sent_ns=tick,measured_ns=tick,
                           stages=dict(scheduled_tick_ns=tick),q_target=joint,tcp=pose.tolist(),
                           q_observed=joint,measured_tcp=observed.tolist()))
    (trial/'events.jsonl').write_text(''.join(json.dumps(row)+'\n' for row in events))
    (tracking,) = quest_research_metrics.full_path_tracking(tmp_path,[cert])['rounds']
    assert tracking['output_to_quest']['tcp_rmse_mm']==pytest.approx(0.)
    assert tracking['encoder_to_quest']['tcp_rmse_mm']==pytest.approx(2.)
    assert tracking['action_error_components']['metrics']['encoder_tracking']['position_rmse_mm']==pytest.approx(2.)
    assert tracking['scheduled_reference'][0]['t_ns']==entry_ticks*20_000_000
    assert tracking['scheduled_reference'][-1]['ideal_tcp']==poses[-1].tolist()
    (display,) = tracking['encoder_on_quest_phase']
    assert display['quest_phase_s'][1]==pytest.approx(phase[1])
    assert display['position_error_mm']==pytest.approx([2.]*len(display['quest_phase_s']))


def test_peak_error_components_use_signed_projections_on_the_same_clock():
    phase = np.arange(45)*DT

    def trace(offset, lateness=0.):
        points = {}
        for time in phase:
            pose = np.eye(4)
            pose[0,3] = .1*time+offset
            points[round((time+lateness)*1e9)] = ([0.]*7,pose)
        return points

    data = quest_research_metrics.tracking_error_components(
        trace(0.),trace(.002),trace(.002,.020),trace(.0025,.020),phase,DT)
    assert data['metrics']['total']['position_peak_mm']==pytest.approx(.5)
    assert data['metrics']['submission_timing']['position_rmse_mm']==pytest.approx(2.)
    assert data['peak_total_position']['projected_components_mm']==pytest.approx(
        dict(planning=2.,submission_timing=-2.,encoder_tracking=.5))


def test_feedback_clock_shift_selected_on_first_half_matches_independent_half():
    phase = np.arange(120)*DT
    reference = {}
    delayed = {}
    for t in phase:
        pose = np.eye(4)
        pose[0,3] = .040*np.sin(6.*t)
        pose[:3,:3] = Rotation.from_rotvec([0.,0.,.2*np.sin(7.*t)]).as_matrix()
        reference[round(t*1e9)] = ([0.]*7,pose)
        delayed[round((t+.040)*1e9)] = ([0.]*7,pose)
    data = quest_research_metrics.feedback_clock_sensitivity(reference,delayed)
    assert data['chosen_on_first_half_ms']==40
    assert data['second_half_at_chosen']['position_rmse_mm']==pytest.approx(0.,abs=1e-10)
    assert data['second_half_baseline']['rotation_rmse_deg']>1.


@pytest.mark.parametrize('fixed_edges',[1,4])
def test_smoothing_retains_joint_endpoints_and_reduces_interior_third_differences(fixed_edges):
    phase = np.linspace(0.,1.,51)
    q = np.zeros((len(phase),7))
    q[:,0] = .17*phase+.003*np.sin(phase*22*np.pi)
    q[:,1] = -.1*phase**2
    fixed = np.abs(phase-.5)<.05
    smoothed = smooth_joint_positions(q,8.,hold_boundary=False,fixed_edges=fixed_edges,fixed_samples=fixed)
    np.testing.assert_array_equal(smoothed[:fixed_edges],q[:fixed_edges])
    np.testing.assert_array_equal(smoothed[-fixed_edges:],q[-fixed_edges:])
    np.testing.assert_array_equal(smoothed[fixed],q[fixed])
    assert np.linalg.norm(np.diff(smoothed,n=3,axis=0)) < np.linalg.norm(np.diff(q,n=3,axis=0))


def test_measured_wakeup_rebases_the_next_deadline_without_compressing_speed_pacing():
    costs = [[0.,.003,.002],[.004,.004,.001],[0.,.001,.001]]
    receipts, latency = rebased_submission_projection([0.,.020,.020],.020,costs)
    assert receipts == pytest.approx([.005,.029,.050])
    assert latency == pytest.approx([.005,.009,.006])


def test_physical_jerk_bandwidth_reports_the_same_50_hz_support():
    commands, measured = {}, {}
    for index in range(201):
        t = index*DT
        stamp = round(t*1e9)
        command = np.eye(4)
        command[0,3] = .03*np.sin(2.*np.pi*t)
        encoder = command.copy()
        encoder[0,3] += .0002*np.sin(2.*np.pi*12.*t)
        commands[stamp] = np.zeros(7), command
        measured[stamp] = np.zeros(7), encoder
    phase = np.linspace(0.,2.,201)
    result = quest_research_metrics.jerk_by_bandwidth(
        commands,measured,phase_reference=(list(commands),phase,phase))
    raw = result['bands']['seven_point_only']['encoder']['tcp_mm_jerk_s3']['p95']
    filtered = result['bands']['2_hz']['encoder']['tcp_mm_jerk_s3']['p95']
    assert result['sample_hz'] == 50.
    assert 0. < filtered < raw
    per_phase = result['on_raw_phase']['2_hz']['encoder']['tcp_mm_jerk_s3']
    assert len(per_phase) == len(phase)
    assert per_phase[0] is None and per_phase[-1] is None
    assert per_phase[len(phase)//2] is not None


def test_phase_local_jerk_only_scores_the_same_recorded_samples():
    def action(encoder):
        band = dict(target={'tcp_mm_jerk_s3':encoder},encoder={'tcp_mm_jerk_s3':encoder})
        return dict(raw_quest_phase_s=[.04,.14,.24,.44],
                    action_jerk_by_bandwidth=dict(on_raw_phase={'2_hz':band}))

    paired = quest_research_metrics.matched_phase_jerk(dict(
        reference=action([100.,2.,3.,4.]),candidate=action([None,4.,None,8.])))
    first,second = paired['windows']
    assert first['source_samples'] == 3
    assert first['bands']['2_hz']['encoder']['tcp_mm_jerk_s3'] == dict(
        samples=1,reference_p95=2.,candidate_p95=4.)
    assert second['bands']['2_hz']['target']['tcp_mm_jerk_s3'] == dict(
        samples=1,reference_p95=4.,candidate_p95=8.)


def test_recorded_repeats_check_source_clock_and_exclude_shared_boundary(tmp_path):
    labels = tmp_path/'labels.json'
    labels.write_text(json.dumps([
        dict(arm='can1',family='L1',clip_id=name,split=split,replay_from=first,replay_until=until)
        for name,split,first,until in (('L1-1','tune',10,12),('L1-2','validation',12,14))
    ]))
    (tmp_path/'can1').mkdir()
    events = tmp_path/'can1'/'events.jsonl'
    clock = [4.,4.125,4.25,4.5]
    events.write_text(''.join(json.dumps(dict(event='quest_input',sequence=i,quest_sample_s=t))+'\n'
                             for i,t in enumerate(clock,10)))
    phase = [t-clock[0] for t in clock]

    def action(jerk):
        entries = {'tcp_mm_jerk_s3':jerk}
        return dict(channel='can1',clip='L1',raw_quest_phase_s=phase,
                    action_jerk_by_bandwidth=dict(on_raw_phase={'2_hz':dict(target=entries,encoder=entries)}),
                    encoder_on_quest_phase=[dict(quest_phase_s=phase,position_error_mm=[0.,0.,2.,2.],
                                                 rotation_error_deg=[0.,0.,.5,.5])])

    actions = dict(reference=action([100.,2.,3.,4.]),candidate=action([None,4.,30.,None]))
    windows = quest_research_metrics.matched_recorded_repeats(actions,labels,tmp_path)['windows']
    first,second = windows
    assert [r['tracking']['source_samples'] for r in windows] == [2,2]
    assert first['tracking']['measurements']['candidate']['tcp_rmse_mm'] == 0.
    assert second['tracking']['measurements']['candidate']['tcp_rmse_mm'] == 2.
    assert first['bands']['2_hz']['encoder']['tcp_mm_jerk_s3'] == dict(samples=1,reference_p95=2.,candidate_p95=4.)
    assert second['bands']['2_hz']['encoder']['tcp_mm_jerk_s3'] == dict(samples=1,reference_p95=3.,candidate_p95=30.)

    actions['reference']['raw_quest_phase_s'] = [0.,.125,.375,.5]
    with pytest.raises(ValueError, match='full-path source clock'):
        quest_research_metrics.matched_recorded_repeats(actions,labels,tmp_path)


def test_fixed_phase_comparison_checks_the_pose_and_phase_signature(tmp_path):
    def write(path, signature, duration=34.94):
        phase = [.0,.1,.2,.3]
        windows = [(0,2),(3,4)] if path.name=='before.json' else [(1,4)]
        trace = [dict(quest_phase_s=phase[a:b],position_error_mm=[2.]*len(phase[a:b]),
                      rotation_error_deg=[3.]*len(phase[a:b])) for a,b in windows]
        action = dict(folder='round', channel='can1', clip='L3', scheduled_duration_s=duration,
                      reference_phase_sha256=signature,raw_pose_reference_sha256='raw-a',encoder_to_quest={'tcp_rmse_mm': 1.5},
                      action_jerk_by_bandwidth={'bands': {}},raw_quest_phase_s=phase,encoder_on_quest_phase=trace)
        outcome = dict(folder='round', return_verified=True, maximum_test_submit_gap_ms=30., measurement={})
        path.write_text(json.dumps(dict(completed=True, execute=True, rounds=[outcome],
                                       full_path_input_tracking={'rounds': [action]})))

    before, after = tmp_path/'before.json', tmp_path/'after.json'
    write(before, 'source-a')
    write(after, 'source-b')
    with pytest.raises(ValueError, match='same clip, Quest poses'):
        quest_research_metrics.compare_fixed_phase_reports(before,after)
    write(after, 'source-b', 33.4)
    retimed = quest_research_metrics.compare_fixed_phase_reports(before,after,allow_retiming=True)
    assert retimed['measurements']['candidate']['scheduled_duration_s'] == 33.4
    write(after, 'source-a')
    result = quest_research_metrics.compare_fixed_phase_reports(before,after)
    assert result['clip'] == 'L3'
    assert result['measurements']['candidate']['tracking']['tcp_rmse_mm'] == 1.5
    assert result['common_quest_phase_tracking']['samples'] == 2
    assert result['common_quest_phase_tracking']['measurements']['candidate']['tcp_rmse_mm'] == 2.


def test_action_sdk_feedback_lag_uses_shared_support_on_irregular_clocks():
    def trace(period, lag):
        result = {}
        for time in np.arange(0., 2.4, period):
            pose = np.eye(4)
            phase = 7.*(time-lag)
            pose[0,3] = .03*np.sin(phase)
            pose[:3,:3] = Rotation.from_rotvec([0.,0.,.35*np.sin(phase)]).as_matrix()
            result[round(time*1e9)] = np.zeros(7),pose
        return result

    result = quest_research_metrics.action_sdk_feedback_lag(trace(.020,0.),trace(.017,.035))
    assert result['samples'] > 100
    assert result['translation']['lag_ms'] == pytest.approx(35.,abs=5.)
    assert result['rotation']['lag_ms'] == pytest.approx(35.,abs=5.)


def test_rigid_clearance_search_keeps_shape_and_finds_minimum_translation():
    horizontal = np.array([[-.1,0.],[.28,0.],[0.,.025]])
    shift,report = offset_requirements(horizontal,-.13,.05,(.10,.20,.20))
    assert shift == pytest.approx([-.08,.03,0.],abs=1e-8)
    assert np.linalg.norm(horizontal+shift[[0,2]],axis=1).max() == pytest.approx(.20)
    assert report['vertical_offset_interval_mm'] == pytest.approx([30.,150.])


def test_rigid_clearance_rejects_spans_no_translation_can_fit():
    horizontal = np.array([[-.21,0.],[.21,0.]])
    shift,report = offset_requirements(horizontal,-.04,.02,(.10,.20,.20))
    assert shift is None
    assert report['horizontal_diameter_mm'] == pytest.approx(420.)
    shift,report = offset_requirements(np.zeros((1,2)),-.16,.16,(.10,.20,.20))
    assert shift is None
    assert report['vertical_offset_interval_mm'] == pytest.approx([60.,40.])


def test_bounded_joint_spline_preserves_endpoints_and_joint_box():
    phase = np.linspace(0.,1.,31)
    q = np.c_[.2*np.sin(phase*7.2),np.linspace(-.3,.15,len(phase))]
    curve = quest_joint_retime.bounded_joint_curve(phase,q,degree=3,stride=4)
    assert curve(phase[[0,-1]]) == pytest.approx(q[[0,-1]],abs=1e-12)
    samples = curve(np.linspace(0.,1.,500))
    assert np.all(samples>=q.min(axis=0)-1e-12)
    assert np.all(samples<=q.max(axis=0)+1e-12)


def test_smoothed_phase_clock_starts_and_ends_without_velocity_or_acceleration():
    knots = np.array([0.,.04,.10,.35,.60,1.16])
    phases = np.array([0.,.01,.04,.09,.19,.36])
    clock = quest_joint_retime.phase_clock(knots,phases)
    smoothed = quest_joint_retime.smoothed_phase_clock(clock,knots[-1],.1)
    assert smoothed(knots[[0,-1]]) == pytest.approx(phases[[0,-1]],abs=1e-12)
    assert smoothed(knots[[0,-1]],1) == pytest.approx([0.,0.],abs=1e-11)
    assert smoothed(knots[[0,-1]],2) == pytest.approx([0.,0.],abs=1e-11)
    assert np.min(smoothed(np.linspace(0.,knots[-1],200),1)) >= -1e-12


def test_local_phase_quadrature_includes_rest_without_changing_path_phase():
    phase = np.r_[0.,.02,.12,.35,.7,.96,1.]
    time,speed = quest_joint_retime.integrate_phase_speed(lambda s:s*(1.-s),phase)
    assert time == pytest.approx(2.*np.arcsin(np.sqrt(phase)),abs=1e-10)
    assert speed[[0,-1]] == pytest.approx([0.,0.])
    clock = CubicHermiteSpline(time,phase,speed)
    stamps = np.linspace(time[0],time[-1],500)
    assert np.all(clock(stamps,1)>=-1e-12)
    assert clock(time) == pytest.approx(phase)


def test_local_phase_clock_obeys_speed_guide_and_preserves_all_source_samples(monkeypatch):
    phase = np.linspace(0.,1.,25)
    q = np.column_stack((.22*phase+.04*phase**3,np.zeros((len(phase),6))))
    shape = CubicHermiteSpline(phase,q,np.column_stack((.22+.12*phase**2,np.zeros((len(phase),6)))))
    model = SimpleNamespace(joint_speed=np.full(7,.15),joint_acc=np.full(7,1.),linear_speed=.05)
    limits = SimpleNamespace(joint_speed_deg_s=8.,tcp_speed_mm_s=45.)
    monkeypatch.setattr(quest_joint_retime,'tcp_speeds',lambda model,q,velocity:np.abs(velocity[:,0])*.3)
    refined,time,slopes = quest_joint_retime.smooth_velocity_clock(model,shape,phase,limits,4,
                                                                   joint_jerk_deg_s3=30.)
    assert refined[::2] == pytest.approx(phase)
    assert slopes[[0,-1]] == pytest.approx([0.,0.])
    clock = CubicHermiteSpline(time,refined,slopes)
    _,velocity,_ = quest_joint_retime.dynamics(shape,clock,np.linspace(time[0],time[-1],500),
                                               phase_bounds=(0.,1.))
    assert np.max(np.abs(velocity)) < 1.015*np.deg2rad(8.)


def test_terminal_clock_blending_preserves_baseline_finish_duration():
    phase = np.linspace(0.,1.,501)
    rate = np.sqrt(phase*(1.-phase))
    baseline = lambda s:s*(1.-s)
    blended = quest_joint_retime.blend_terminal_speed(lambda s:1.8*baseline(s),(phase,rate),1.)
    previous,_ = quest_joint_retime.integrate_phase_speed(baseline,phase)
    updated,_ = quest_joint_retime.integrate_phase_speed(blended,phase)
    old_tail = quest_joint_retime.terminal_replay_duration(phase,1.)
    assert old_tail == pytest.approx(25.)
    assert updated[-1]<previous[-1]
    assert updated[-1]-updated[-26] == pytest.approx(previous[-1]-previous[-26],abs=1e-4)


def test_angular_jerk_of_constant_base_frame_rate_is_zero():
    rotations = Rotation.from_rotvec(np.outer(np.linspace(0.,.5,51),[.3,.7,-.2])).as_matrix()
    report = quest_joint_retime.angular_jerk_stats(rotations)
    assert report['max'] == pytest.approx(0.,abs=1e-7)


def test_local_clock_checks_and_fits_with_the_same_axis_box(monkeypatch):
    origin = np.zeros(7)
    angles = [29,29,29,29,58,44.5,45.5]
    allowed = np.deg2rad(angles)
    model = SimpleNamespace(lower=np.full(7,-2.),upper=np.full(7,2.),pose=lambda _:object())
    path = dict(phase_s=[0.,.02,.04],joints_rad=np.zeros((3,7)))

    def fit(phase,q,lower,upper):
        assert lower==pytest.approx(-allowed)
        assert upper==pytest.approx(allowed)
        return PchipInterpolator(phase,q,axis=0)

    def check(_model,_shape,_phase,_time,_speed,corridor,*args,**kwargs):
        assert corridor.joint_stop_rad==pytest.approx(allowed)
        raise ValueError('end the test before the motion sweep')

    monkeypatch.setattr(quest_clearance_preview,'fitted_bounded_cubic',fit)
    monkeypatch.setattr(quest_clearance_preview,'smooth_velocity_clock',lambda *args,**kwargs:(None,None,None))
    monkeypatch.setattr(quest_clearance_preview,'match_jerk',check)
    choices,reports = quest_clearance_preview.local_clock_comparison(
        model,path,SimpleNamespace(joint_deg=58.),dict(joint_jerk_deg_s3=dict(max=1.)),
        None,None,None,(4,),origin,joint_box_deg=angles)
    assert not choices and len(reports)==4


def test_full_rate_bounded_cubic_preserves_rest_on_command_boundary():
    phase = np.arange(6)*.02
    q = np.column_stack(([.3,.3,.299,.18,.2,.2],[-.2,-.2,-.179,-.15,-.18,-.2]))
    lower,upper = np.full(2,-.2),np.full(2,.3)
    curve = quest_joint_retime.fitted_bounded_cubic(phase,q,lower,upper)
    domain = np.linspace(phase[0],phase[-1],500)
    dense = curve(domain)
    assert np.all((dense>=lower)&(dense<=upper))
    assert curve(phase[[0,-1]]) == pytest.approx(q[[0,-1]])
    assert curve(phase[[0,-1]],1) == pytest.approx(np.zeros((2,2)),abs=1e-12)
    interpolant = make_interp_spline(phase,q,bc_type='clamped',axis=0)
    assert np.any((interpolant(domain)<lower)|(interpolant(domain)>upper))
    clipped = BSpline(interpolant.t,np.clip(interpolant.c,lower,upper),3)
    assert np.linalg.norm(curve(phase)-q) <= np.linalg.norm(clipped(phase)-q)+1e-12


def test_feedback_timing_screen_models_pose_without_adding_encoder_age_to_motion():
    def pose(q):
        transform = np.eye(4)
        transform[0,3] = q[0]
        return SimpleNamespace(homogeneous=transform)

    model = SimpleNamespace(joint_speed=np.full(7,3.),pose=pose)
    q = np.zeros((65,7))
    q[:,0] = np.linspace(0.,.07,len(q))
    args = dict(period=.02,delay=.010,tau=.020,origin=q[0],tracking_start=5)
    fresh = modeled_phase(model,q,feedback_age=0.,**args)
    older = modeled_phase(model,q,feedback_age=.008,**args)
    assert older['maximum_lead_ratio'] > fresh['maximum_lead_ratio']
    assert older['test_tracking']['errors']['tcp_rmse_mm'] == pytest.approx(
        fresh['test_tracking']['errors']['tcp_rmse_mm'])
    assert older['test_tracking']['tail_mm']>0.


def test_retimed_phase_roundoff_stays_inside_clamped_spline():
    phase = np.linspace(0.,1.,20)
    shape = quest_joint_retime.bounded_joint_curve(phase,np.c_[phase,phase**2],degree=3,stride=2)

    def clock(time,order=0):
        if order==0:
            return np.nextafter(time,np.inf)
        return np.ones_like(time) if order==1 else np.zeros_like(time)

    position,velocity,acceleration = quest_joint_retime.dynamics(shape,clock,np.array([0.,1.]),
                                                                phase_bounds=(0.,1.))
    assert position == pytest.approx(np.array([[0.,0.],[1.,1.]]))
    assert np.isfinite(velocity).all() and np.isfinite(acceleration).all()


def test_fixed_replay_tracking_uses_original_recorded_input(tmp_path):
    poses = [np.eye(4).tolist() for _ in range(24)]
    for pose in poses[12:]:
        pose[0][3] = .01
    recorded = dict(samples=[[i*.02,pose] for i,pose in enumerate(poses)],rotation=True,
                    basis=np.eye(3).tolist(),translation_basis=np.eye(3).tolist())
    plan = tmp_path/'plan.json'
    plan.write_text(json.dumps(dict(recorded_input=recorded,input_time_scale=5,
                                   input_source_phase_s=(np.arange(24)*.004).tolist())))
    (tmp_path/'manifest.json').write_text(json.dumps(dict(research_plan=str(plan))))
    stamps = np.arange(24)*20_000_000
    submissions = [dict(index=i,q_target=[0.]*7,stages=dict(scheduled_tick_ns=int(t)))
                   for i,t in enumerate(stamps)]
    trace = {int(t):([0.]*7,np.eye(4).tolist()) for t in stamps}
    result = quest_research_metrics.retimed_input_tracking(tmp_path,submissions,trace,trace)
    assert result['scheduled_reference'][-1]['ideal_tcp'][0][3] == .01
    assert result['encoder_to_quest']['peak_position_error_mm'] == pytest.approx(10.)


def test_complete_batch_rejects_an_invalid_late_waypoint(tmp_path, monkeypatch):
    trace = tmp_path / 'current.jsonl'
    samples = [dict(t_ns=i*20_000_000, sequence=50+i, q=[i*.001]*7) for i in range(6)]
    trace.write_text(''.join(json.dumps(sample) + '\n' for sample in samples))
    (tmp_path / 'experiment.json').write_text(json.dumps(dict(device_manifest={'can0':{}})))
    (tmp_path / 'results.json').write_text(json.dumps([dict(
        arm='can0', press=50, candidate='current', log=trace.name, initial_q_rad=[0.]*7,
        label='full trajectory', split='validation')]))

    class TestCorridor:
        def __init__(self, *_):
            pass

        def step(self, previous, target, dt):
            if target[0] >= .004:
                raise ResearchRejected('research TCP excursion outside approved corridor')

    monkeypatch.setattr(quest_research_batch, 'Corridor', TestCorridor)
    monkeypatch.setattr(quest_research_batch, 'configured_model', lambda _: None)
    args = SimpleNamespace(experiment=tmp_path, output=tmp_path/'batch', clip=['can0:50'],
                           candidate=['current'], tcp_mm=22., rotation_deg=8., joint_deg=6.,
                           tcp_speed_mm_s=50., joint_speed_deg_s=15., controller_speed_percent=10,
                           time_scale=1., paired_submit_offset_ms=0., closed_loop=False,
                           dense_50hz=False, require_complete=True)
    with pytest.raises(ValueError, match=r'can0:50 current, Quest sequence 54, tick 4: research TCP'):
        quest_research_batch.prepare(args)
    assert not args.output.exists()
    args.require_complete = False
    quest_research_batch.prepare(args)
    planned, = json.loads((args.output/'batch.json').read_text())['plans']
    assert (planned['retained_ticks'], planned['source_ticks']) == (4,6)


def test_named_repeat_matches_only_its_own_window():
    plan = dict(channel='can0',press=50,source_clip_id='R2')
    assert not quest_research_metrics.source_clip_matches(plan,dict(arm='can0',press=50,clip_id='R1'))
    assert quest_research_metrics.source_clip_matches(plan,dict(arm='can0',press=50,clip_id='R2'))


def test_entry_pilot_has_no_recorded_stop_window(tmp_path):
    plan = tmp_path/'entry.json'
    plan.write_text(json.dumps(dict(source_experiment=str(tmp_path),channel='can1',source_clip_id='L3-approach')))
    (tmp_path/'manifest.json').write_text(json.dumps(dict(research_plan=str(plan))))
    (tmp_path/'experiment.json').write_text(json.dumps(dict(clips=[
        dict(arm='can1',press=10,clip_id='L3',stops=[dict(start=20,end=30)])])))
    assert quest_research_metrics.measure_recorded_stops(tmp_path,[],{}) == []


def test_recorded_stop_uses_hold_window_and_never_counts_a_trimmed_prefix(tmp_path):
    path = tmp_path/'plan.json'
    plan = dict(source_experiment=str(tmp_path),channel='can0',press=10,trim_reason=None)
    (tmp_path/'manifest.json').write_text(json.dumps(dict(research_plan=str(path))))
    (tmp_path/'experiment.json').write_text(json.dumps(dict(clips=[
        dict(arm='can0',press=10,release=40,stops=[dict(start=20,end=40)])])))
    target = np.eye(4).tolist()
    submissions = [dict(sequence=10+i,sent_ns=i*20_000_000,tcp=target) for i in range(30)]
    measured = {r['sent_ns']:([0.]*7,target) for r in submissions}
    path.write_text(json.dumps(plan))
    hold, = measure_recorded_stops(tmp_path,submissions,measured)
    assert hold['first_submit_ns'] == 200_000_000
    assert hold['result']['max_residual_mm'] == 0.
    assert hold['result']['settled_to_final_ms'] == 0.
    path.write_text(json.dumps(dict(plan,trim_reason='outside corridor')))
    hold, = measure_recorded_stops(tmp_path,submissions[:9],measured)
    assert hold['result'] is None


def test_mixed_metrics_use_only_the_same_input_translation_and_rotation_samples():
    ticks = np.arange(100)
    hand = np.repeat(np.eye(4)[None],len(ticks),axis=0)
    hand[:,0,3] = np.clip(ticks-10,0,35)*.001
    hand[:,:3,:3] = Rotation.from_rotvec(np.c_[np.zeros((len(ticks),2)),np.deg2rad(np.clip(ticks-30,0,40)*.8)]).as_matrix()
    command = hand.copy()
    command[:,0,3] += .001
    rows = [dict(elapsed_s=i*DT,ideal_tcp=x,tcp=y,q=np.zeros(7)) for i,(x,y) in enumerate(zip(hand,command))]
    result = mixed_motion(rows)
    window, = result['windows']
    assert 12<=result['samples']<=18
    assert window['first_elapsed_s'] == pytest.approx(.62,abs=.04)
    assert result['command']['tcp_rmse_mm'] == pytest.approx(1.)
    assert result['command']['rotation_rmse_deg'] == pytest.approx(0.)


def test_real_mixed_motion_uses_the_fixed_source_window_on_the_replay_clock(tmp_path):
    samples = np.arange(60)
    motion = np.clip(samples-10,0,30)
    poses = np.repeat(np.eye(4)[None],len(samples),axis=0)
    poses[:,0,3] = .001*motion
    poses[:,:3,:3] = Rotation.from_rotvec(np.c_[motion*0,motion*0,np.deg2rad(.8*motion)]).as_matrix()
    rows = [dict(sequence=int(i),elapsed_s=i*DT,ideal_tcp=pose.tolist(),tcp=pose.tolist(),q=[0.]*7)
            for i,pose in enumerate(poses)]
    (tmp_path/'results.json').write_text(json.dumps([dict(arm='can0',press=0,candidate='current',log='source.jsonl')]))
    (tmp_path/'source.jsonl').write_text(''.join(json.dumps(row)+'\n' for row in rows))
    plan = tmp_path/'plan.json'
    plan.write_text(json.dumps(dict(channel='can0',press=0,source_experiment=str(tmp_path),
                                    source_clip_label='Right lift and wrist rotation')))
    (tmp_path/'manifest.json').write_text(json.dumps(dict(research_plan=str(plan))))
    stamps = [i*20_000_000 for i in range(2*len(samples))]
    submitted = [dict(sequence=i//2,stages=dict(scheduled_tick_ns=stamp)) for i,stamp in enumerate(stamps)]
    commands = {stamp:([0.]*7,poses[i//2]) for i,stamp in enumerate(stamps)}
    actual = poses.copy()
    actual[:,0,3] += .001
    measured = {stamp:([0.]*7,actual[i//2]) for i,stamp in enumerate(stamps)}
    report = quest_research_metrics.measure_recorded_motion(tmp_path,submitted,commands,measured)
    window, = report['windows']
    assert window['feedback_samples'] == 2*window['samples']
    assert window['tcp_rmse_mm'] == pytest.approx(1.)
    assert window['rotation_rmse_deg'] == pytest.approx(0.)


def test_native_source_latency_separates_recorded_age_and_replay_drift(tmp_path):
    clock_plan = tmp_path/'plan.json'
    clock_plan.write_text(json.dumps(dict(quest_sequences=[5,7],time_scale=1.,closed_loop=dict(
        source_host_timing_ns=[[100_000_000,95_000_000],[120_000_000,115_000_000]]))))
    (tmp_path/'manifest.json').write_text(json.dumps(dict(research_plan=str(clock_plan))))
    submissions = [dict(index=0,sequence=5,sent_ns=513_000_000,stages=dict(scheduled_tick_ns=500_000_000)),
                   dict(index=1,sequence=7,sent_ns=535_000_000,stages=dict(scheduled_tick_ns=522_000_000))]
    latency = quest_research_metrics.native_source_latency(tmp_path,submissions)
    assert latency['source_age_at_recorded_tick_ms']['p50']==5.
    assert latency['scheduled_replay_drift_ms']['max']==2.
    assert latency['mapped_host_arrival_to_sdk_return_ms']['max']==20.


def test_command_audit_excludes_send_time_but_checks_payload(tmp_path):
    rounds = []
    for candidate,stamp,payload,position in (('current',100,'0102',.001),('same',111,'0102',.001),
                                             ('different',123,'0103',.002)):
        folder = tmp_path/candidate
        folder.mkdir()
        events = [dict(event='sent_frame',operation='target',id=1,data=payload,host_monotonic_ns=stamp),
                  dict(event='research_waypoint',phase='test',sequence=12,index=0,q_target=[position]*7)]
        (folder/'events.jsonl').write_text(''.join(json.dumps(row)+'\n' for row in events))
        rounds.append(dict(candidate=candidate,channel='can0',turn=1,folder=candidate))
    report = command_audit(tmp_path,dict(execute=True,completed=True,rounds=rounds))
    same,different = report['pairs']
    assert same['identical_planned_joints'] and same['identical_target_payloads']
    assert not different['identical_planned_joints'] and not different['identical_target_payloads']


def test_submission_timing_keeps_the_unmatched_frames_from_an_older_fault_log():
    events = [dict(event='research_plan_completed',index=0,sequence=12,host_monotonic_ns=3_000_000),
              dict(event='sent_frame',operation='target',host_monotonic_ns=5_000_000),
              dict(event='sent_frame',operation='target',host_monotonic_ns=7_000_000),
              dict(event='research_waypoint',phase='test',index=0,tick_ns=1_000_000,sent_ns=8_000_000),
              dict(event='research_plan_completed',index=1,sequence=15,host_monotonic_ns=28_000_000),
              dict(event='sent_frame',operation='target',host_monotonic_ns=40_000_000),
              dict(event='fault',error='deadline exceeded',host_monotonic_ns=61_000_000)]
    result = submission_timing(events)
    assert result['stages_ms']['tick_to_submit']['p95']==7.
    assert result['stages_ms']['plan_complete_to_first_can_frame']['p95']==2.
    assert result['unfinished_target_group']['index']==1
    assert result['unfinished_target_group']['target_frames']==1


def test_submission_timing_distinguishes_sends_from_gaps_between_frames():
    events = [dict(event='sent_frame', operation='target', host_monotonic_ns=5_000_000,
                   send_start_ns=3_000_000, send_return_ns=4_000_000),
              dict(event='sent_frame', operation='target', host_monotonic_ns=20_000_000,
                   send_start_ns=18_000_000, send_return_ns=19_000_000),
              dict(event='research_waypoint', phase='test', index=0, tick_ns=1_000_000, sent_ns=21_000_000)]
    stages = submission_timing(events)['stages_ms']
    assert stages['frame_send']['max']==1.
    assert stages['frame_send_return_to_audit']['max']==1.
    assert stages['between_frame_sends']['max']==14.


def test_preview_budget_uses_logged_deadline_and_measured_reference_tail(tmp_path):
    def write_run(name, rows, *, execute):
        batch = tmp_path/name
        folder = batch/'trial'
        folder.mkdir(parents=True)
        (batch/'result.json').write_text(json.dumps(dict(execute=execute,completed=True,rounds=[
            dict(folder=folder.name,channel='can0',candidate='current-paced',recovery_verified=execute)])))
        (folder/'manifest.json').write_text(json.dumps(dict(research_forward_submit_offset_s=.014)))
        (folder/'events.jsonl').write_text(''.join(json.dumps(row)+'\n' for row in rows))
        return batch

    waypoint = dict(event='research_waypoint',phase='test',sequence=12,index=0,tick_ns=1_000_000)
    preview = write_run('preview', [
        dict(event='research_plan_completed',index=0,planning_s=.022),
        dict(waypoint,stages=dict(deadline_ns=40_000_000,scheduled_tick_ns=0,initial_feedback_ns=1_500_000,
                                  plan_complete_ns=25_000_000,geometry_ready_ns=33_000_000,
                                  pacing_ready_ns=33_500_000)),
        dict(waypoint,index=1,stages=dict(deadline_ns=40_000_000,scheduled_tick_ns=0,geometry_ready_ns=10_000_000,
                                         speed_bound_ready_ns=32_000_000)),
    ], execute=False)
    reference = write_run('reference', [
        dict(waypoint,phase='recovery',sent_ns=20_000_000,stages=dict(geometry_ready_ns=10_000_000,
                                                                  speed_bound_ready_ns=12_000_000)),
        dict(waypoint,phase='recovery',sent_ns=15_000_000,stages=dict(geometry_ready_ns=10_000_000)),
    ], execute=True)
    trial, = preview_budget(preview,reference)['rounds']
    worst = trial['worst_point']
    assert worst['margin_ms'] == 6.5
    assert worst['tick_lateness_ms'] == 1.
    assert worst['planning_ms'] == 22.
    assert worst['post_plan_geometry_ms'] == 8.
    assert worst['floor_wait_ms'] == 0.
    assert worst['pacing_overrun_ms'] == .5
    assert trial['deadline_margin_ms']['max'] == 8.
    assert trial['reference_tail_samples'] == 2
    assert trial['reference_tail_exceeds_worst_margin'] == 1


def test_axis_response_keeps_send_delay_and_switches_from_constant_speed_to_decay():
    observed = np.array([[0.], [0.], [.1], [.3-.1*np.exp(-1.)]])
    record = ([0., .04, .14, .34], observed, [(0., np.array([.3]))])
    error = rate_fit_grid(record, [.04], [.1], [1.])
    assert error[0,0,0,0] == pytest.approx(0.,abs=1e-16)


def test_cadence_replay_changes_only_timing_when_the_input_is_already_periodic():
    def pose(q):
        tcp = np.eye(4)
        tcp[:3,3] = q[:3]
        return SimpleNamespace(homogeneous=tcp)

    t = np.arange(31)*DT
    q = np.zeros((len(t),7))
    q[:,0] = np.sin(t)*.01
    record = t,q,list(zip(t,q))
    result = compare_cadence(record,dict(delay_s=.01,tau_s=.02),SimpleNamespace(pose=pose),DT)
    assert result['duration_extra_vs_nominal_ms']==pytest.approx(0.)
    assert result['jerk_p95']['recorded_schedule']==result['jerk_p95']['uniform_schedule']


@pytest.mark.parametrize(('same_payload','delay_ms','preferred'), [(True,60.,True),(False,60.,False),(True,100.,False)])
def test_pacing_comparison_requires_identical_targets_and_bounded_host_delay(tmp_path,monkeypatch,
                                                                           same_payload,delay_ms,preferred):
    rounds = []
    for turn in (1,2):
        for candidate in ('current','current-paced'):
            paced = candidate.endswith('-paced')
            folder = tmp_path/f'{turn}-{candidate}'
            folder.mkdir()
            rounds.append(dict(folder=folder.name,channel='can0',candidate=candidate,turn=turn,return_verified=True))
            (folder/'manifest.json').write_text(json.dumps(dict(research_forward_submit_offset_s=.014 if paced else 0.)))
            changed = paced and not same_payload
            rows = [dict(event='research_waypoint',phase='test',sequence=2,index=0,q_target=[float(changed)]*7),
                    dict(event='sent_frame',operation='target',id=1,data=str(changed),host_monotonic_ns=1)]
            (folder/'events.jsonl').write_text(''.join(json.dumps(row)+'\n' for row in rows))
    (tmp_path/'result.json').write_text(json.dumps(dict(execute=True,completed=True,rounds=rounds)))

    def measure(folder):
        paced = folder.name.endswith('-paced')
        return dict(tcp_rmse_mm=.1,rot_rmse_deg=.1,end_tail_max_mm=.2,end_tail_max_deg=.1,
                    target_to_feedback_delay_ms=40.,control_to_feedback_delay_ms=delay_ms if paced else 60.,
                    submit_interval_spread_ms=5. if paced else 10.,
                    measures={metric:{'p95':80. if paced else 100.} for metric in
                              ('tcp_mm_jerk_s3','joint_rad_jerk_s3','tcp_angular_rad_jerk_s3')})

    monkeypatch.setattr(quest_research_metrics,'measure_round',measure)
    decision, = quest_research_metrics.compare(tmp_path)['batch_decisions']
    assert decision['prefer_for_this_batch'] is preferred


def test_counterbalance_reverses_only_the_candidates_within_each_arm():
    entries = [dict(channel=arm,candidate=candidate) for arm in ('can0','can1')
               for candidate in ('current','current-paced')]
    batch = dict(plans=entries,trial_order='alternate-per-arm')
    assert ordered_entries(batch,1)==entries
    assert ordered_entries(batch,2)==[entries[1],entries[0],entries[3],entries[2]]
    assert ordered_entries(batch,3)==entries
    assert ordered_entries(dict(plans=entries),2)==entries


def test_submission_projection_keeps_speed_floor_backlog_on_the_forward_clock():
    steps = [0., *([.019]*11)]
    forward = submission_projection(steps,.020,.006,.004)
    backward = submission_projection(steps,.040,.006,.004)
    assert forward['maximum_completion_ms']==pytest.approx(43.)
    assert forward['points_over_deadline']>0
    assert backward['maximum_completion_ms']==pytest.approx(10.)
    assert backward['points_over_deadline']==0


def test_submission_projection_keeps_check_and_commit_costs_paired():
    timeline = submission_projection([0.,.018,.018,.010],.020,
                                     [.002,.007,.003,.002],[.004,.006,.008,.001])
    assert timeline['maximum_completion_ms']==pytest.approx(19.)
    assert timeline['points_over_deadline']==0


def test_control_clock_includes_processing_before_command_submission():
    def trace(delay_ms):
        rows = {}
        for i in range(200):
            t = (i*20-delay_ms)/1000.
            pose = np.eye(4)
            pose[0,3] = .01*np.sin(2*t)+.002*np.sin(5*t)
            rows[i*20_000_000] = (np.zeros(7),pose)
        return rows

    actual = trace(60.)
    control = quest_research_metrics.motion_lag(trace(0.),actual)
    submit = quest_research_metrics.motion_lag(trace(20.),actual)
    assert control['control_to_feedback_delay_ms']==60.
    assert submit['control_to_feedback_delay_ms']==40.
