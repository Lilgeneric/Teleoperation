import json
from pathlib import Path
import sys

import numpy as np
import pytest
from scipy.spatial.transform import Rotation

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT/'scripts'))
from auto_research_teleop import DirectionRampEnvelope
from nero_safe_teleop import (DEVICE_FOLLOW_LIMIT_CENTERING_GAIN, DEVICE_FOLLOW_LIMIT_ROTATION_SCALE,
                              CollisionClearanceReuse, DeviceEnvelope, TaskRampEnvelope, FollowClutch, Model, MotionRejected,
                              FollowInterruption, JOINT_MARGIN_RAD, ClutchReference, GripFilter, map_translation)
from quest_trajectory_ik import residual_jacobian


def test_offline_pose_residual_jacobian_matches_linear_and_rotational_differences():
    model = device_model()
    q = np.array([.41,1.47,1.07,1.20,-.07,-.70,-.208])
    target = model.pose(q + [.02,-.045,.03,-.03,-.02,.03,.02])
    _, analytic = residual_jacobian(model,q,target,.14)
    epsilon = 1e-6
    finite_difference = np.column_stack([
        (residual_jacobian(model,q+delta,target,.14)[0]-
         residual_jacobian(model,q-delta,target,.14)[0])/(2*epsilon)
        for delta in np.eye(7)*epsilon
    ])
    assert analytic == pytest.approx(finite_difference,abs=1e-8)


def test_sampled_grip_filter_uses_short_rotation_and_drops_tracking_gap():
    import pinocchio as pin
    first=np.eye(4)
    first[:3,:3]=Rotation.from_euler('z',179,degrees=True).as_matrix()
    hand=first.copy()
    hand[0,3]=.01
    hand[:3,:3]=Rotation.from_euler('z',-179,degrees=True).as_matrix()
    filt=GripFilter(pin,first,8.)
    smooth=filt.sample(hand,8.02)
    assert 0<smooth[0,3]<.01
    assert 0<pin.log3(first[:3,:3].T@smooth[:3,:3])[2]<np.deg2rad(2)
    assert filt.sample(hand,8.02) is smooth
    with pytest.raises(FollowInterruption):filt.sample(hand,9.)
    filt.reset(hand,9.)
    assert filt.sample(hand,9.)==pytest.approx(hand)


def test_device_acceleration_ramps_from_hold_does_not_coast_with_zero_request():
    model=device_model()
    model.joint_acc=np.full(7,5.)
    q=np.array([.41,1.47,1.07,1.20,-.07,-.70,-.208])
    env=DeviceEnvelope(model,q)
    wanted=q.copy()
    wanted[0]+=.035
    goal=model.pose(wanted)
    command,_=env.plan(goal,q,.02)
    assert 0<max(abs(command-q))<=5*.02**2+1e-12
    stop,_=env.plan(model.pose(command),command,.02)
    assert stop==pytest.approx(command,abs=1e-10)


def test_encoder_lead_shrinks_only_existing_segment():
    model=device_model()
    start=np.array([.41,1.47,1.07,1.20,-.07,-.70,-.208])
    env=DeviceEnvelope(model,start)
    end=start.copy()
    end[0]+=.012
    observed=start.copy()
    observed[0]-=model.joint_speed[0]*.04-.005
    shortened=env.fit_latest_feedback(start,end,observed,.02)
    assert shortened[0]-start[0]==pytest.approx(.005)
    assert shortened[1:]==pytest.approx(start[1:])
    observed[0]-=.01
    assert env.fit_latest_feedback(start,end,observed,.02) is None


def test_blocked_waypoint_retains_prior_target_at_rounded_lead_boundary(monkeypatch):
    model = device_model()
    observed = np.array([.5148197694607674,1.4006092714329295,-1.5065856636140251,1.8299777207160546,
                         -.04569271981721155,.21219713045747057,.29852111526111014])
    env = DeviceEnvelope(model,observed)
    lead = model.joint_speed[0]*.04
    env.last[0] = observed[0]-lead
    assert abs(env.last[0]-observed[0])>lead
    previous = env.last.copy()
    wanted = previous.copy()
    wanted[2] += .02
    rejected = []

    def block_moving_goal(goal):
        assert not np.array_equal(goal,previous)
        rejected.append(goal.copy())
        raise MotionRejected('test collision')

    monkeypatch.setattr(env,'check',block_moving_goal)
    command, reason = env.plan(model.pose(wanted),observed,.02)
    assert rejected and reason=='joint path blocked'
    assert np.array_equal(command,previous)
    displaced = observed.copy()
    displaced[0] += .001
    with pytest.raises(FollowInterruption,match='feedback lead'):
        env.plan(model.pose(wanted),displaced,.02)


def test_planning_reserve_only_limits_new_outward_progress():
    model = device_model()
    observed = np.array([.41,1.47,1.07,1.20,-.07,-.70,-.208])
    reserve = np.deg2rad(.01)
    env = DeviceEnvelope(model,observed,feedback_lead_reserve_rad=reserve)
    hard_lower, hard_upper = env.feedback_lead_bounds(observed)
    lower, upper = env.feedback_lead_bounds(observed,observed)
    assert lower==pytest.approx(hard_lower+reserve)
    assert upper==pytest.approx(hard_upper-reserve)

    next_sample = observed.copy()
    next_sample[0] -= np.deg2rad(.008)
    assert not env.outside_feedback_lead(upper,next_sample)
    new_lower, new_upper = env.feedback_lead_bounds(next_sample,upper)
    assert new_upper[0]==upper[0]
    assert new_lower[0]<upper[0]
    next_sample[0] -= .001
    assert env.outside_feedback_lead(upper,next_sample)


def device_model():
    model = Model()
    device = json.loads((ROOT/'reports/session_device_limits.json').read_text())['can0']
    limits = device['joints']
    model.linear_speed = device['flange']['end_max_linear_vel']
    model.joint_speed = np.array([j['max_joint_spd'] for j in limits])
    model.lower = np.maximum(model.lower, [j['min_angle_limit'] for j in limits])
    model.upper = np.minimum(model.upper, [j['max_angle_limit'] for j in limits])
    return model


@pytest.mark.parametrize('link_radius',[None,.025])
def test_device_workspace_saturates_and_allows_reversal_with_the_same_clutch(link_radius):
    model = device_model()
    start = np.array([.41,1.47,1.07,1.20,-.07,-.70,-.208])
    model.joint_acc = np.full(7, 3.)
    envelope = DeviceEnvelope(model,start,workspace_radius_m=.025,link_workspace_radius_m=link_radius,posture_window_deg=25,
                              joint_limit_reserve_deg=5.,step_speed_limits=(np.deg2rad(20.),.05))
    center = envelope.start_pose.translation.copy()
    hand = np.eye(4)
    reference = ClutchReference(hand,envelope.start_pose,np.eye(3),False)
    perturbation = start.copy()
    perturbation[0] += .2
    direction = model.pose(perturbation).translation-center
    direction /= np.linalg.norm(direction)
    workspace_hits = []

    def send(travel):
        hand[:3,3] = travel * direction
        _,target = reference.targets(hand)
        previous = envelope.last.copy()
        goal,limited = envelope.plan(target,previous,.02)
        pose = model.pose(goal)
        assert np.linalg.norm(pose.translation-center)<=.025+1e-9
        assert np.linalg.norm(pose.translation-model.pose(previous).translation)<=.001+1e-9
        assert np.max(np.abs(goal-previous))<=np.deg2rad(20.)*.02+1e-9
        if envelope.link_workspace is not None:
            assert envelope.link_workspace.displacement(goal).max()<=link_radius+1e-9
        workspace_hits.append(envelope.workspace_limited)
        if limited or reference.projected:
            reference.commit(hand,target,pose,bool(limited))
        return np.linalg.norm(pose.translation-center)

    distances = [send(d) for d in np.linspace(0.,.18,150)]
    for _ in range(8):
        stopped = send(.18)
    assert max(distances)>(.023 if link_radius is None else .015)
    assert stopped==pytest.approx(distances[-1],abs=.0005)
    assert any(workspace_hits)
    retreat = [send(d) for d in np.linspace(.18,.155,25)]
    assert retreat[-1]<stopped-.008
    assert np.array_equal(envelope.origin,start)


@pytest.mark.parametrize('radius',[None,.005])
def test_device_workspace_rejects_outward_goals_from_new_feedback_and_allows_inward(radius):
    model = device_model()
    start = np.array([.41,1.47,1.07,1.20,-.07,-.70,-.208])
    near = start.copy()
    near[5] = model.lower[5]+.025
    envelope = DeviceEnvelope(model,near,workspace_radius_m=radius,joint_limit_reserve_deg=5.)
    low,high = envelope.joint_bounds(near)
    assert low[5]==near[5]
    assert high[5]>near[5]
    outward = near.copy()
    outward[5] -= .002
    with pytest.raises(MotionRejected,match='soft joint boundary'):
        envelope._path(near,outward,measured=True)
    inward = near.copy()
    inward[5] += .002
    envelope._path(near,inward,measured=True)

    beyond = near.copy()
    beyond[0] += .035
    assert np.linalg.norm(model.pose(beyond).translation-envelope.start_pose.translation)>.005
    if radius is None:
        envelope._path(near,beyond,measured=True)
    else:
        with pytest.raises(MotionRejected,match='TCP workspace boundary'):
            envelope._path(near,beyond,measured=True)
        assert envelope.fit_latest_feedback(near,beyond,near,.02) is None
    envelope._path(beyond,near,measured=True)


def test_device_workspace_rejects_link_travel_even_with_tcp_inside_radius():
    model = device_model()
    start = np.deg2rad([-11.77,92.29,-80.56,22.78,-1.26,3.83,61.08])
    fault_pose = np.deg2rad([-17.14,94.68,-76.23,9.65,-7.96,10.02,74.94])
    envelope = DeviceEnvelope(model,start,workspace_radius_m=.03,link_workspace_radius_m=.03,
                              posture_window_deg=25,joint_limit_reserve_deg=5.)
    assert np.linalg.norm(model.pose(fault_pose).translation-envelope.start_pose.translation)<.015
    assert envelope.link_workspace.displacement(fault_pose).max()>.040
    previous = fault_pose-.01*(fault_pose-start)
    tcp_only = DeviceEnvelope(model,start,workspace_radius_m=.03,posture_window_deg=25,
                              joint_limit_reserve_deg=5.)
    tcp_only._path(previous,fault_pose,measured=True)
    with pytest.raises(MotionRejected,match='link workspace boundary'):
        envelope._path(previous,fault_pose,measured=True)
    envelope._path(start,start+.1*(fault_pose-start),measured=True)
    envelope._path(fault_pose,previous,measured=True)


@pytest.mark.parametrize('ramp',['task','direction'])
def test_task_ramp_preserves_acceleration_bounds_and_never_coasts_on_reversal(ramp):
    model = device_model()
    model.joint_acc = np.full(7, 5.)
    start = np.array([.41,1.47,1.07,1.20,-.07,-.70,-.208])
    candidate = (TaskRampEnvelope(model, start, damping=.025, separate_errors=True)
                 if ramp=='task' else DirectionRampEnvelope(model, start, blend=.70, guard=True))
    candidate.velocity = np.array([.01,.04,.06,-.30,.02,-.08,.20])
    interval = .02
    travel = np.array([.004,.003,-.001,.005,-.002,-.002,0.])
    requested = travel / interval
    lower, upper = np.minimum(requested,0.), np.maximum(requested,0.)
    acceleration_step = model.joint_acc * interval
    low = np.clip(candidate.velocity - acceleration_step,lower,upper)
    high = np.clip(candidate.velocity + acceleration_step,lower,upper)
    reference = np.clip(requested,low,high)
    velocity = candidate.ramp_velocity(travel,interval)
    assert np.all(velocity >= low-1e-12) and np.all(velocity <= high+1e-12)
    assert velocity[3]==velocity[6]==0.
    assert np.array_equal(candidate.ramp_velocity(np.zeros(7),interval), np.zeros(7))
    pin = model.pin
    jacobian = pin.computeFrameJacobian(model.model,model.data,start,model.frame,pin.ReferenceFrame.LOCAL)
    before = np.linalg.norm((jacobian @ (reference - requested)).reshape(2,3),axis=1)
    after = np.linalg.norm((jacobian @ (velocity - requested)).reshape(2,3),axis=1)
    assert np.all(after<=before+1e-12)


@pytest.mark.parametrize('side',[0,1])
def test_anchor_axes_units_and_rotation(side):
    model=device_model()
    q=json.loads((ROOT/'reports/live_model_preflight.json').read_text())['results'][side]['q_rad']
    tcp=model.pose(q)
    h=np.eye(4)
    h[:3,:3]=Rotation.from_euler('zy',[.7,.2]).as_matrix()
    h[:3,3]=[.1,.3,-.5]
    for axis in np.eye(3):
        hand=h.copy()
        hand[:3,3]+=h[:3,:3]@axis*.1
        hand[:3,:3]=h[:3,:3]@Rotation.from_rotvec(axis*.2).as_matrix()
        goal=map_translation(h,hand,tcp,1,True)
        assert goal.translation-tcp.translation==pytest.approx(tcp.rotation@axis*.1)
        assert tcp.rotation.T@goal.rotation==pytest.approx(Rotation.from_rotvec(axis*.2).as_matrix())
        assert map_translation(h,hand,tcp,1).rotation==pytest.approx(tcp.rotation)
    clutch=FollowClutch()
    assert not clutch.sample(True,False,True)
    assert not clutch.sample(False,False,True)
    assert clutch.sample(True,False,True)
    env=DeviceEnvelope(model,q)
    cmd,reason=env.plan(tcp,np.array(q),.02)
    assert reason is None and cmd==pytest.approx(q)
    far=tcp.copy()
    far.translation+=np.array([10.,0,0])
    partial,reason=env.plan(far,cmd,1.5)
    assert reason and np.all(np.abs(partial-cmd) <= model.joint_speed*.02+1e-12)
    assert not clutch.sample(False,False,True)
    assert clutch.sample(True,False,True)
    new_q=np.array(q)
    new_q[0]+=.03
    measured=model.pose(new_q)
    resumed=map_translation(hand,hand,measured,1,True)
    env.last=env.hold_at(new_q)
    cmd,reason=env.plan(resumed,new_q,.02)
    assert reason is None and cmd==pytest.approx(new_q)


def test_measured_reserve_allows_clutch_and_inward_control_but_hard_limit_faults():
    model=device_model()
    q=np.array([.46,1.24,.97,.77,.21,model.lower[5]+.001,-.06])
    with pytest.raises(MotionRejected,match='command joint limit: J6'):
        model.validate(q)
    env=DeviceEnvelope(model,q)
    assert env.last[5]==pytest.approx(model.lower[5]+JOINT_MARGIN_RAD)
    inward=env.last.copy()
    inward[5]+=.02
    command,reason=env.plan(model.pose(inward),q,.02)
    assert reason is None and command[5]>q[5]
    model.validate(command)
    q[5]=model.lower[5]-.0001
    with pytest.raises(MotionRejected,match='measured hard joint limit: J6'):
        env.hold_at(q)


@pytest.mark.parametrize('joint,sign,other,sense',[
    (0,-1,1,1),(0,1,1,1),(1,-1,2,1),(1,1,2,1),(2,-1,3,1),(2,1,3,1),
    (3,-1,4,1),(3,1,4,1),(4,-1,5,-1),(4,1,6,1),(5,-1,3,-1),(5,1,3,-1),
    (6,-1,0,1),(6,1,0,1)])
def test_outward_component_at_each_stop_leaves_other_joints_free_then_reverses(joint,sign,other,sense):
    model=device_model()
    q=np.array([.41,1.47,1.07,1.20,-.07,-.70,-.208])
    if joint in (1,2) and sign<0:
        q=np.array([-.89958,1.44039,.13060,.77990,-.09076,.54520,.83699])
    q[joint]=(model.upper[joint]-JOINT_MARGIN_RAD if sign>0 else model.lower[joint]+JOINT_MARGIN_RAD)
    env=DeviceEnvelope(model,q)
    wanted=q.copy()
    wanted[joint]+=.018*sign
    wanted[other]+=.016*sense
    command,reason=env.plan(model.pose(wanted),q,.02)
    assert reason==env.PROJECTED
    assert f'J{joint+1} {"max" if sign>0 else "min"}' in env.limited_joints
    assert abs(command[joint]-q[joint])<1e-9
    assert np.max(np.abs(np.delete(command-q,joint)))>.0005
    inward=command.copy()
    inward[joint]-=.018*sign
    recovered,_=env.plan(model.pose(inward),command,.02)
    assert (command[joint]-recovered[joint])*sign>.001
    model.validate(recovered)


def test_stationary_encoder_caps_lead_and_discontinuous_feedback_requires_clutch():
    model=device_model()
    q=np.array([.41,1.47,1.07,1.20,-.07,-.70,-.208])
    env=DeviceEnvelope(model,q)
    target=model.pose(q)
    target.translation+=np.array([.1,-.1,.05])
    target.rotation=model.pin.exp3(np.array([.1,.25,-.2]))@target.rotation
    for dt in (.01,.02,.035,1.5,.02):
        before=env.last.copy()
        cmd,status=env.plan(target,q,dt)
        assert np.all(abs(cmd-before)<=model.joint_speed*min(.02,dt)+1e-12)
        assert np.all(abs(cmd-q)<=model.joint_speed*.04+1e-12)
    shifted=q.copy()
    shifted[0]+=.4
    with pytest.raises(FollowInterruption):
        env.plan(target,shifted,.02)


def test_limit_aware_mixed_motion_keeps_more_translation_within_joint_bounds():
    model = device_model()
    origin = np.array([.41,1.47,1.07,1.20,-.07,-.70,-.208])
    baseline = DeviceEnvelope(model,origin,joint_limit_reserve_deg=5.)
    priority = DeviceEnvelope(model,origin,joint_limit_reserve_deg=5.,
                              limit_rotation_scale=DEVICE_FOLLOW_LIMIT_ROTATION_SCALE,
                              limit_centering_gain=DEVICE_FOLLOW_LIMIT_CENTERING_GAIN)
    low,high = baseline.joint_bounds(origin)
    current = origin.copy()
    current[3] = high[3]-.006
    target = model.pose(current)
    target.translation += np.array([.025,.01,0.])
    target.rotation = model.pin.exp3(np.array([.1,.12,-.1]))@target.rotation
    for envelope in (baseline,priority):
        envelope.last = envelope.hold_at(current)
    ordinary,_ = baseline.plan(target,current,.02)
    optimized,_ = priority.plan(target,current,.02)
    ordinary_error = np.linalg.norm(model.pose(ordinary).translation-target.translation)
    optimized_error = np.linalg.norm(model.pose(optimized).translation-target.translation)
    assert optimized_error < ordinary_error-.005
    assert np.all(optimized>=low-1e-12) and np.all(optimized<=high+1e-12)
    assert np.all(np.abs(optimized-current)<=.02*model.joint_speed+1e-12)
    model.validate(optimized)


@pytest.mark.parametrize('limit_aware',[False,True])
def test_capture_window_is_fixed_across_clutches_and_recovers_without_snapping(limit_aware):
    m=device_model()
    q=np.array([.41,1.47,1.07,1.20,-.07,-.70,-.208])
    options=dict(limit_rotation_scale=.25,limit_centering_gain=12.) if limit_aware else {}
    planner=DeviceEnvelope(m,q,posture_window_deg=3,**options)
    far=q.copy()
    far[6]+=.6
    samples=[]
    for _ in range(25):
        last=planner.last.copy()
        cmd,reason=planner.plan(m.pose(far),last,.02)
        samples.append(cmd.copy())
    assert np.max(np.abs(np.array(samples)-q))<=np.radians(3)+1e-12
    assert reason and planner.limited_joints
    # Simulate a measured reclutch after external displacement past the preference.
    measured=q.copy()
    measured[6]+=.07
    planner.last=planner.hold_at(measured)
    out,_=planner.plan(m.pose(far),measured,.02)
    assert out[6]<=measured[6]+1e-12
    inward=out.copy()
    inward[6]-=.02
    cmd,_=planner.plan(m.pose(inward),out,.02)
    assert cmd[6]<out[6]-.001
    assert planner.origin==pytest.approx(q)


@pytest.mark.parametrize('limit_aware',[False,True])
def test_posture_preference_cannot_move_a_stationary_tcp(limit_aware):
    m=device_model()
    q=np.array([.41,1.47,1.07,1.20,-.07,-.70,-.208])
    options=dict(limit_rotation_scale=.25,limit_centering_gain=12.) if limit_aware else {}
    env=DeviceEnvelope(m,q,**options)
    moved=q+np.array([.25,0.,-.15,0.,.2,0.,-.1])
    env.last=env.hold_at(moved)
    target=m.pose(moved)
    for _ in range(50):
        cmd,_=env.plan(target,env.last.copy(),.02)
        assert cmd==pytest.approx(moved,abs=1e-12)


def test_projected_translation_returns_without_replaying_stale_rotation():
    model=device_model()
    tcp=model.pose(np.array([.41,1.47,1.07,1.20,-.07,-.70,-.208]))
    origin=np.eye(4)
    ref=ClutchReference(origin,tcp,np.eye(3),False)
    hand=origin.copy()
    hand[0,3]=.05
    _,target=ref.targets(hand)
    accepted=target.copy()
    accepted.translation-=np.array([.01,0,0])
    accepted.rotation=model.pin.exp3(np.array([0,.04,0]))@target.rotation
    ref.commit(hand,target,accepted,True)
    still=hand.copy()
    still[:3,:3]=model.pin.exp3(np.array([.5,.2,.3]))
    _,hold=ref.targets(still)
    assert hold.homogeneous==pytest.approx(accepted.homogeneous)
    for x in np.linspace(.049,0.,50):
        hand[0,3]=x
        _,next_target=ref.targets(hand)
        assert 0<hold.translation[0]-next_target.translation[0]<=.0014+1e-10
        ref.commit(hand,next_target,next_target,False)
        hold=next_target
    assert hold.homogeneous==pytest.approx(tcp.homogeneous,abs=1e-10)
    ref.reanchor(hand,accepted)
    assert ref.targets(hand)[1].homogeneous==pytest.approx(accepted.homogeneous)


def test_directional_projection_recovers_on_reversal_without_tangential_or_still_correction():
    model = device_model()
    tcp = model.pose(np.array([.41,1.47,1.07,1.20,-.07,-.70,-.208]))
    hand = np.eye(4)
    reference = ClutchReference(hand,tcp,np.eye(3),True,directional_return=1.)
    hand[0,3] = .05
    _,target = reference.targets(hand)
    accepted = target.copy()
    accepted.translation[0] -= .01
    reference.commit(hand,target,accepted,True)
    assert reference.targets(hand)[1].homogeneous == pytest.approx(accepted.homogeneous)
    tangent = hand.copy()
    tangent[1,3] = .008
    assert reference.targets(tangent)[1].translation-accepted.translation == pytest.approx([0.,.008,0.])
    inward = hand.copy()
    inward[0,3] -= .002
    assert reference.targets(inward)[1].translation-accepted.translation == pytest.approx([-.0012,0.,0.])


def test_split_projection_keeps_the_reference_for_the_unlimited_modality():
    model = device_model()
    tcp = model.pose(np.array([.41,1.47,1.07,1.20,-.07,-.70,-.208]))
    hand = np.eye(4)
    reference = ClutchReference(hand,tcp,np.eye(3),True)
    hand[0,3] = .05
    hand[:3,:3] = model.pin.exp3(np.array([0.,.10,0.]))
    _,target = reference.targets(hand)
    accepted = target.copy()
    accepted.translation[0] -= .01
    accepted.rotation = tcp.rotation
    reference.commit(hand,target,accepted,True,limited_modalities=(True,False))
    _,held = reference.targets(hand)
    assert held.translation == pytest.approx(accepted.translation)
    assert held.rotation == pytest.approx(target.rotation)


def test_research_step_speed_limits_keep_the_device_feedback_lead():
    model = device_model()
    q = np.array([.41,1.47,1.07,1.20,-.07,-.70,-.208])
    planner = DeviceEnvelope(model,q,step_speed_limits=(.1,.025))
    target = model.pose(q).copy()
    target.translation[0] += .03
    max_step = 0.
    for _ in range(10):
        before = planner.last.copy()
        moved,_ = planner.plan(target,q,.02)
        max_step = max(max_step,float(np.max(np.abs(moved-before))))
        assert np.linalg.norm(model.pose(moved).translation-model.pose(before).translation)<=.025*.02+1e-10
    assert 0 < max_step <= .1*.02+1e-10
    assert np.max(np.abs(planner.last-q)) > .1*.04


def test_projection_return_softening_stays_within_inward_motion_cap():
    recover = ClutchReference._return_fraction
    assert recover(.05,.05,.01,.003)==0.
    assert recover(.05,.051,.01,.003)==0.
    assert 0 < recover(.05,.049,.01,.003) < recover(.05,.049,.01)
    assert recover(.05,.04,.01,.003)==recover(.05,.04,.01)


def test_repeated_tcp_loops_return_to_nearby_joint_posture():
    model=device_model()
    q=np.array([-.89954,1.44044,.13062,.77988,-.09074,.54522,.83690])
    planner=DeviceEnvelope(model,q)
    start=model.pose(q)
    hands=[]
    for a in np.linspace(0,2*np.pi,181)[1:]:
        hand=np.eye(4)
        hand[:3,3]=[.032*np.sin(a),.022*(1-np.cos(a)),.021*np.sin(2*a)]
        hand[:3,:3]=model.pin.exp3(np.array([.19*np.sin(a),.12*(1-np.cos(a)),.16*np.sin(2*a)]))
        hands.append(hand)
    ref=ClutchReference(np.eye(4),start,np.eye(3),True)
    for _ in range(8):
        for hand in hands:
            _,target=ref.targets(hand)
            cmd,limited=planner.plan(target,planner.last.copy(),.02)
            ref.commit(hand,target,model.pose(cmd),bool(limited))
        assert np.degrees(np.max(abs(cmd-q)))<1.5
        assert np.linalg.norm(model.pose(cmd).translation-start.translation)<.001
        assert np.linalg.norm(model.pin.log3(model.pose(cmd).rotation.T@start.rotation))<np.radians(.1)


def test_wrist_saturation_drops_residual_and_reverse_uses_the_next_hand_sample():
    model=device_model()
    q=np.array([.41,1.47,1.07,1.20,-.07,-.729,-.208])
    planner=DeviceEnvelope(model,q)
    hand=np.eye(4)
    ref=ClutchReference(hand,model.pose(q),np.eye(3),True)
    hand[:3,3]+=[.15,-.12,.04]
    hand[:3,:3]=model.pin.exp3(np.array([.3,-.3,.2]))
    ideal,target=ref.targets(hand)
    command,status=planner.plan(target,q,.02)
    assert status
    pose=model.pose(command)
    ref.commit(hand,target,pose,True)
    for _ in range(10):
        original,stationary=ref.targets(hand)
        assert original.homogeneous==pytest.approx(ideal.homogeneous)
        command,status=planner.plan(stationary,command,.02)
        assert status is None and model.pose(command).homogeneous==pytest.approx(pose.homogeneous)
    hand[0,3]-=.002
    _, reverse=ref.targets(hand)
    cmd,_=planner.plan(reverse,command,.02)
    assert model.pose(cmd).translation[0]<pose.translation[0]-.001


def test_intersection_predicate_matches_reference_mesh_traversal():
    model=device_model()
    reference=model.pin.GeometryData(model.geom)
    random=np.random.default_rng(19)
    results=set()
    for q in random.uniform(model.lower,model.upper,(240,7)):
        for data in (reference,model.geometry_data):
            model.pin.updateGeometryPlacements(model.model,model.data,model.geom,data,q)
        expected=model.pin.computeCollisions(model.geom,reference,False)
        assert model.pin.computeCollisions(model.geom,model.geometry_data,True)==expected
        results.add(expected)
    # Force two meshes to overlap in the collision fixture as well.
    pair=model.geom.collisionPairs[0]
    for data in (reference,model.geometry_data):
        data.oMg[pair.first]=data.oMg[pair.second].copy()
    expected=model.pin.computeCollisions(model.geom,reference,False)
    assert model.pin.computeCollisions(model.geom,model.geometry_data,True)==expected
    results.add(expected)
    assert results=={True,False}


def test_adjacent_clearance_matches_full_collision_check_and_keeps_other_pairs():
    model=device_model()
    certificates=model.certify_adjacent_clearance()
    assert len(certificates)==1 and certificates[0]['joint']=='joint3'
    assert certificates[0]['distance_lower_bound_m']>0.
    pair_index=certificates[0]['pair_index']
    assert not model.geometry_data.activeCollisionPairs[pair_index]
    assert all(active for index,active in enumerate(model.geometry_data.activeCollisionPairs) if index!=pair_index)
    reference=model.pin.GeometryData(model.geom)
    random=np.random.default_rng(31)
    for q in random.uniform(model.lower,model.upper,(160,7)):
        for data in (reference,model.geometry_data):
            model.pin.updateGeometryPlacements(model.model,model.data,model.geom,data,q)
        assert model.pin.computeCollisions(model.geom,model.geometry_data,True)==model.pin.computeCollisions(
            model.geom,reference,True)

    # For a different model whose adjacent placements intersect at neutral,
    # even that pair must remain enabled.
    altered=device_model()
    pair=altered.geom.collisionPairs[pair_index]
    adjacent,parent=(altered.geom.geometryObjects[index] for index in (pair.first,pair.second))
    q=altered.pin.neutral(altered.model)
    altered.pin.updateGeometryPlacements(altered.model,altered.data,altered.geom,altered.geometry_data,q)
    adjacent.geometry=parent.geometry
    adjacent.placement=altered.data.oMi[adjacent.parentJoint].inverse()*altered.geometry_data.oMg[pair.second]
    assert not altered.certify_adjacent_clearance()
    assert altered.geometry_data.activeCollisionPairs[pair_index]


def test_clearance_reuse_preserves_collision_and_joint_limit_decisions():
    model = device_model()
    exact = model.pin.GeometryData(model.geom)
    reused = CollisionClearanceReuse(model)
    model.clearance_reuse = reused
    anchor = np.array([.41,1.47,1.07,1.20,-.07,-.70,-.208])
    reused.seed_at(anchor)
    model.validate(anchor)
    misses = reused.queries.copy()
    moved = anchor.copy()
    moved[0] -= .01
    model.validate(moved)
    assert np.array_equal(misses,reused.queries)
    assert reused.hits.sum()>=len(reused.active)
    reserve = anchor.copy()
    reserve[0] = model.lower[0] + JOINT_MARGIN_RAD/2
    model.validate(reserve,measured=True)
    with pytest.raises(MotionRejected,match='command joint limit'):
        model.validate(reserve)
    invalid = anchor.copy()
    invalid[0] = model.lower[0] - .001
    with pytest.raises(MotionRejected,match='measured hard joint limit'):
        model.validate(invalid,measured=True)

    random = np.random.default_rng(17)
    path = np.vstack((anchor+random.normal(0.,.001,(36,7)),random.uniform(model.lower,model.upper,(64,7))))
    for q in path:
        model.pin.updateGeometryPlacements(model.model,model.data,model.geom,exact,q)
        expected = model.pin.computeCollisions(model.geom,exact,True)
        assert reused.collides(q)==expected


def test_clearance_reuse_falls_back_when_a_previously_separated_pair_collides():
    from hppfcl import Sphere

    model = device_model()
    pair = model.geom.collisionPairs[0]
    first,second = (model.geom.geometryObjects[i] for i in (pair.first,pair.second))
    child = max(first.parentJoint,second.parentJoint)
    anchor = np.array([.41,1.47,1.07,1.20,-.07,-.70,-.208])
    model.pin.forwardKinematics(model.model,model.data,anchor)
    perpendicular = {'JointModelRX':1,'JointModelRY':2,'JointModelRZ':0}
    offset = np.zeros(3)
    offset[perpendicular[model.model.joints[child].shortname()]] = .25
    center = model.data.oMi[child].act(offset)
    for shape in (first,second):
        shape.geometry = Sphere(.01)
        shape.placement = model.data.oMi[shape.parentJoint].inverse()*model.pin.SE3(np.eye(3),center)
    model.geometry_data = model.pin.GeometryData(model.geom)
    for index in range(1,len(model.geom.collisionPairs)):
        model.geometry_data.deactivateCollisionPair(index)
    reused = CollisionClearanceReuse(model)
    separated = anchor.copy()
    separated[model.model.idx_qs[child]] += .5
    reused.seed_at(separated)
    assert not reused.collides(separated)
    assert reused.budget[0]>0.
    assert reused.collides(anchor)
    assert reused.fallbacks[0]==1


def test_fixed_map_tracks_six_room_directions_for_all_wrist_orientations():
    from nero_safe_teleop import fixed_target,operator_basis
    robot=Model()
    tcp=robot.pose(np.zeros(7))
    expected=Rotation.from_euler('zyx',[1.9,-.6,.3]).as_matrix()
    r=expected
    left=np.eye(4);right=np.eye(4);right[:3,3]=[.4,0,0]
    assert operator_basis({'l':left,'r':right})==pytest.approx(np.eye(3))
    for axis in [*np.eye(3),*-np.eye(3)]:
        anchor=np.eye(4)
        anchor[:3,:3]=Rotation.from_euler('yz',[1.7,-1.]).as_matrix()
        hand=anchor.copy()
        hand[:3,3] += axis*.035
        hand[:3,:3]=Rotation.from_rotvec(axis*.4).as_matrix()@anchor[:3,:3]
        mapped=fixed_target(anchor,hand,tcp,r,1,True)
        assert mapped.translation-tcp.translation==pytest.approx(.035*expected@axis)
        assert mapped.rotation==pytest.approx(Rotation.from_rotvec(expected@axis*.4).as_matrix()@tcp.rotation)

@pytest.mark.parametrize('yaw_deg',[-145.,0.,96.])
def test_strokes_in_rotated_tracking_room_and_mounts(yaw_deg):
    from quest_calibrate import fit_strokes, installed_mounts, STAND_FROM_OPERATOR, STROKES, GestureCapture
    yaw = Rotation.from_euler('y',yaw_deg,degrees=True).as_matrix()
    start = np.array([[-.15,.7,-.4],[.15,.7,-.4]])
    points = np.concatenate(([start],start[None]+np.cumsum(.15*STROKES,axis=0))) @ yaw.T
    capture = GestureCapture()
    for i,pair in enumerate(points):
        for j in range(60):
            capture.sample(i+j/60,pair)
    assert len(capture.points)==4
    solved,lengths,errors = fit_strokes(capture.points)
    assert solved == pytest.approx(yaw)
    assert np.max(errors) < 1.e-4
    np.testing.assert_allclose(lengths,.15)
    for ch,mount in installed_mounts().items():
        robot_from_quest = mount[:3,:3].T @ STAND_FROM_OPERATOR @ solved.T
        for signed_axis in [*np.eye(3),*-np.eye(3)]:
            motion = robot_from_quest @ yaw @ signed_axis
            assert mount[:3,:3] @ motion == pytest.approx(STAND_FROM_OPERATOR @ signed_axis)
        assert (robot_from_quest @ yaw[:,1])[0] > .999
        assert ((robot_from_quest @ yaw[:,0])[2] > 0) == (ch=='can0')
    invalid = points.copy()
    invalid[-1] = 2*invalid[-2]-invalid[-1]
    with pytest.raises(ValueError):
        fit_strokes(invalid)


def test_world_grip_is_column_major_and_independent_of_head_pose():
    from quest_world import decode
    world=np.eye(4)
    world[:3,:3]=Rotation.from_euler('xz',[.23,-.87]).as_matrix()
    world[:3,3]=[.25,1.03,-.73]
    hand=dict(matrix=world.T.ravel().tolist(),primary=True,secondary=False,trigger=.4,grip=0.)
    data=dict(space='local-floor',visible=True,head=np.eye(4).T.ravel().tolist(),hands={'left':hand,'right':hand})
    poses,buttons=decode(data)
    assert buttons['A'] and buttons['X'] and buttons['leftTrig']==(.4,)
    assert poses['l']==pytest.approx(world)
    head=np.eye(4)
    head[:3,:3]=Rotation.from_euler('yx',[.4,.8]).as_matrix()
    head[:3,3]=[.1,1.24,.23]
    data['head']=head.T.ravel().tolist()
    moved,buttons=decode(data)
    assert moved['r']==pytest.approx(poses['r'])
    assert moved['head']==pytest.approx(head)
    data['visible']=False
    assert decode(data)==({},{})
    with pytest.raises(ValueError):
        decode(dict(data,space='viewer'))


def test_release_between_two_control_ticks_invalidates_only_that_hand(monkeypatch):
    from types import SimpleNamespace
    import quest_world
    pose=np.eye(4).T.ravel().tolist()
    def frame(seq, t, left, right):
        hands={side:dict(matrix=pose,primary=b,secondary=False,trigger=0.,grip=0.)
               for side,b in [('left',left),('right',right)] if b is not None}
        return json.dumps([seq,t,dict(space='local-floor',visible=True,head=pose,hands=hands,
                                      generation=1,frame=seq,device_ms=t*1000)]).encode()+b'\n'
    class Response(list):
        status=200
    rows=Response([frame(1,.01,True,True),frame(2,.02,False,True),frame(3,.03,True,True),
                   frame(4,.04,True,None),frame(5,.05,True,True),frame(6,.20,True,True)])
    sock=SimpleNamespace(settimeout=lambda *a:None,setsockopt=lambda *a:None)
    conn=SimpleNamespace(sock=sock,request=lambda *a:None,getresponse=lambda:rows,close=lambda:None)
    monkeypatch.setattr(quest_world.http.client,'HTTPConnection',lambda *a,**kw:conn)
    reader=quest_world.WorldReader('123/test')
    reader.running=True
    epochs=[]
    reader.packet_sink=lambda *args:epochs.append((reader.hand_packet('l')[-1],reader.hand_packet('r')[-1]))
    reader._read()
    assert epochs==[(0,0),(1,0),(1,0),(1,1),(1,1),(2,2)]


@pytest.mark.parametrize(('interruption','reason'),[('release','start_button_released'),('stop','stop_button_pressed'),
                                                    ('tracking','controller_pose_lost')])
def test_reader_wakes_pending_submission_on_invalidating_frame(monkeypatch,interruption,reason):
    import threading
    import time
    from types import SimpleNamespace
    import quest_world

    initial, waiting, done = threading.Event(),threading.Event(),threading.Event()
    pose = np.eye(4).T.ravel().tolist()
    hand = dict(matrix=pose,primary=True,secondary=False,trigger=0.,grip=0.)

    def line(seq, hands):
        return json.dumps([seq,1.+seq*.011,dict(space='local-floor',visible=True,head=pose,hands=hands,
                                                generation=1,frame=seq,device_ms=seq*11)]).encode()+b'\n'

    class Response:
        status = 200

        def __iter__(self):
            yield line(1,{'right':hand})
            assert waiting.wait(1)
            hands = {'right':dict(hand,primary=interruption!='release',secondary=interruption=='stop')}
            yield line(2,hands if interruption!='tracking' else {})
            assert done.wait(1)

    sock=SimpleNamespace(settimeout=lambda *_:None,setsockopt=lambda *_:None)
    conn=SimpleNamespace(sock=sock,request=lambda *_:None,getresponse=lambda:Response(),close=lambda:None)
    monkeypatch.setattr(quest_world.http.client,'HTTPConnection',lambda *args,**kwargs:conn)
    reader=quest_world.WorldReader('123/test')
    reader.running=True
    reader.packet_sink=lambda *_:initial.set()
    wait = reader._hand_changed.wait

    def signal_wait(timeout=None):
        waiting.set()
        return wait(timeout)

    monkeypatch.setattr(reader._hand_changed,'wait',signal_wait)
    worker = threading.Thread(target=reader._read,daemon=True)
    worker.start()
    try:
        assert initial.wait(1)
        first = reader.hand_packet('r',transport=True)
        assert reader.wait_for_hand_change('r',first[5],first[-1],time.monotonic()+.5)
        assert reader.frame_context('r')['last_hand_change']==reason
        assert reader.hand_packet('l')[5]==0
    finally:
        done.set()
        worker.join(timeout=1)


@pytest.mark.parametrize('interruption', ['gap','visibility','websocket','new_session','reset','legacy'])
def test_input_break_resets_clutch_and_only_invalidates_uncertain_heading(monkeypatch,interruption,tmp_path):
    from types import SimpleNamespace
    from quest_world import HeadingContinuity, WorldReader, http
    from quest_heading import RoomHeading

    room_id = 'a'*32
    legacy = interruption=='legacy'
    continuity=HeadingContinuity()
    def sample(seq, stamp, primary, after=False):
        hands = {}
        for side, x in [('left',-.16),('right',.16)]:
            transform = np.eye(4)
            # After recovery the hands no longer satisfy the chest-span calibration posture.
            transform[:3,3] = [x if not after else x/4,1.,-.3]
            hands[side] = dict(matrix=transform.T.ravel().tolist(),primary=primary,secondary=False,trigger=0.,grip=0.)
        frame = dict(space='local-floor',visible=True,head=np.eye(4).ravel().tolist(),hands=hands,
                     connection_epoch=int(after and interruption=='websocket'),
                     generation=int(after and interruption=='visibility'),frame=seq,device_ms=1000*stamp)
        if not legacy:
            frame.update(room_id='b'*32 if after and interruption=='new_session' else room_id,
                         room_revision=int(after and interruption=='reset'))
            frame['heading_epoch']=continuity.update((frame['room_id'],frame['room_revision']),
                                                      np.eye(4),stamp,stamp*1000)
        return json.dumps([seq,stamp,frame]).encode()+b'\n'

    class Response(list):
        status=200
    rows=Response(sample(seq,seq*.02,False) for seq in range(1,30))
    first_epoch=continuity.epoch
    rows.append(sample(30,.60,True))
    resumed=15.43 if interruption in ('gap','legacy') else .62
    rows.extend(sample(seq,resumed+.02*i,pressed,after=True) for i,(seq,pressed) in
                enumerate([(31,True),(32,False),(33,True)]))
    sock=SimpleNamespace(settimeout=lambda *_:None,setsockopt=lambda *_:None)
    conn=SimpleNamespace(sock=sock,request=lambda *_:None,getresponse=lambda:rows,close=lambda:None)
    monkeypatch.setattr(http.client,'HTTPConnection',lambda *args,**kwargs:conn)
    reader=WorldReader('123/test')
    from quest_heading import save_heading
    cache=tmp_path/'heading.json'
    start=np.array([[-.16,1.,-.3],[.16,1.,-.3]])
    end=start.copy()
    end[1,2]-=.15
    if not legacy:save_heading(cache,(room_id,0,first_epoch),(start,end),False,head_rotation=np.eye(3))
    heading=RoomHeading(np.eye(3),cache=cache)
    clutch=FollowClutch()
    history=[]
    def consume(*_):
        poses,buttons,seq,t,generation,epoch,room=reader.control_packet('l')
        if history and (generation,epoch)!=history[-1][:2]:
            clutch.reset()
        heading.select(room)
        if heading.basis is None:
            heading.align(poses,buttons,t)
        aligned=heading.basis is not None
        history.append((generation,epoch,aligned,clutch.sample(buttons['X'],False,aligned)))
    reader.running=True
    reader.packet_sink=consume
    reader._read()
    assert reader.error is None
    assert history[29][2:]==(not legacy,not legacy)
    same_space=interruption in ('visibility','websocket')
    assert [row[2:] for row in history[-3:]]==[(same_space,False),(not legacy,False),(not legacy,not legacy)]
    assert history[30][0]>history[29][0]


@pytest.mark.parametrize(('host_dt','xr_dt','reason'), [
    (.045, .011, None),
    (.004, .011, None),
    (.13, .011, 'input_host_gap'),
    (.011, .13, 'input_source_gap'),
    (.13, .13, 'input_host_and_source_gap'),
])
def test_quest_reader_preserves_xr_timing_through_transport_jitter(monkeypatch,host_dt,xr_dt,reason):
    from types import SimpleNamespace
    import quest_world

    pose=np.eye(4).ravel().tolist()
    hand=dict(matrix=pose,primary=True,secondary=False,trigger=0.,grip=0.)

    def sample(seq,host,xr):
        frame=dict(space='local-floor',visible=True,head=pose,hands={'left':hand,'right':hand},
                   generation=1,frame=seq,device_ms=xr*1000)
        return json.dumps([seq,host,frame]).encode()+b'\n'

    class Response(list):
        status=200

    rows=Response([sample(1,1.,5.),sample(2,1.+host_dt,5.+xr_dt)])
    sock=SimpleNamespace(settimeout=lambda *_:None,setsockopt=lambda *_:None)
    conn=SimpleNamespace(sock=sock,request=lambda *_:None,getresponse=lambda:rows,close=lambda:None)
    monkeypatch.setattr(quest_world.http.client,'HTTPConnection',lambda *args,**kwargs:conn)
    reader=quest_world.WorldReader('123/test')
    reader.running=True
    reader._read()

    _,_,_,received,generation,epoch,_,sample_stamp=reader.control_packet('l',timed=True)
    diagnostic=reader.frame_context('l')
    assert received==pytest.approx(1.+host_dt)
    assert sample_stamp==reader.hand_packet('r',timed=True)[-1]==pytest.approx(5.+xr_dt)
    assert diagnostic['host_frame_interval_s']==pytest.approx(host_dt)
    assert diagnostic['xr_frame_interval_s']==pytest.approx(xr_dt)
    assert diagnostic['last_hand_change']==reason
    assert (generation,epoch)==((2,1) if reason else (1,0))


def test_stationary_or_already_held_button_cannot_commission_heading(tmp_path):
    from quest_heading import RoomHeading
    heading=RoomHeading(np.eye(3),cache=tmp_path/'heading.json')
    heading.select(('a'*32,0))
    poses={'l':np.eye(4),'r':np.eye(4),'head':np.eye(4)}
    poses['r'][0,3]=.32
    for i in range(80):
        heading.align(poses,{'B':True},i*.02)
        if i>5:poses['r'][2,3]=-.15
    for i in range(100):
        heading.align(poses,{},2+i*.02)
    assert heading.basis is None


def test_vertical_acceptance_rejects_shaped_fk_excursion_on_measured_can1():
    from nero_safe_teleop import VerticalCheck
    from quest_calibrate import installed_mounts
    robot=Model()
    q0=np.array([.040142573,1.476443827,-1.367186216,1.048506548,-.044889868,-.198950081,.658146208])
    origin=robot.pose(q0)
    up=installed_mounts()['can1'][:3,:3].T@np.array([0.,0.,1.])
    check=VerticalCheck(origin.translation,up,30)
    request=origin.copy()
    request.translation+=up*.04+[0,.012,.009]
    bounded=check.target(request)
    assert bounded.translation==pytest.approx(origin.translation+up*.029)
    direct=robot.solve(bounded,q0,40)
    assert check.joint_path(robot,q0,direct)
    assert not check.contains(origin.translation-up*.008)
    assert not check.contains(origin.translation+[0,.007,0])
