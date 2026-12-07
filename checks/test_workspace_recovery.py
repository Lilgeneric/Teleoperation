"""Analytical Cartesian trajectories: braking, saturation, and inward recovery."""
from pathlib import Path
import sys
from types import SimpleNamespace

import numpy as np
import pytest

ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT/'scripts'))
from nero_safe_teleop import (ControlSettings,Envelope,MotionRejected,
                             WorkspaceBoundary,plan_live_target,require_site)


class CartesianModel:
    def validate(self,q):
        if not np.isfinite(q).all():raise MotionRejected('invalid pose')
        return np.array(q)
    def pose(self,q):
        return SimpleNamespace(translation=np.array(q[:3]),rotation=np.eye(3))
    def solve(self,target,seed):
        if not np.isfinite(target).all():raise MotionRejected('unreachable target')
        return np.array([*target,0.,0.,0.,0.])


def envelope(workspace):
    return Envelope(CartesianModel(),np.zeros(7),np.radians(30),workspace/1000,
        ControlSettings(workspace_mm=workspace,orientation_range_deg=0,
            tcp_speed_mm_s=50,tcp_accel_mm_s2=100,
            joint_speed_deg_s=10,joint_accel_deg_s2=30))


@pytest.mark.parametrize('workspace',[100,300])
def test_large_hand_goal_arrives_without_overshoot_and_reverses_inside_same_workspace(workspace):
    env=envelope(workspace);q=np.zeros(7);previous_v=np.zeros(7)
    max_radius=0.;last_positive=0.
    for i in range(1600):
        goal=np.array([.5 if i<800 else -.5,0.,0.])
        old=q.copy();q,blocked=plan_live_target(env,goal,q,.02)
        assert blocked is None
        v=(q-old)/.02
        assert np.linalg.norm(v[:3])<=.05+1e-9
        assert np.linalg.norm(v[:3]-previous_v[:3])<=.1*.02+1e-9
        assert np.max(np.abs(v-previous_v))<=np.radians(30)*.02+1e-9
        assert np.linalg.norm(q[:3])<=workspace/1000
        max_radius=max(max_radius,np.linalg.norm(q[:3]));previous_v=v
        if i==799:last_positive=q[0]
    assert last_positive>.8*workspace/1000
    assert q[0]<-.8*workspace/1000


def test_boundary_rejects_only_candidate_and_accepts_inward_target_without_restarting():
    env=envelope(300);env.last[0]=.29999;env.velocity[0]=.05;env.tcp_velocity[0]=.05
    old=env.last.copy()
    command,blocked=plan_live_target(env,np.array([.3,0.,0.]),old,.02)
    assert blocked=='session TCP envelope'
    assert command==pytest.approx(old)
    assert env.velocity==pytest.approx(np.zeros(7))
    command,blocked=plan_live_target(env,np.array([.28,0.,0.]),old,.02)
    assert blocked is None
    assert command[0]<old[0]
    env.check(command)


def test_unreachable_hand_goal_does_not_poison_later_valid_goal():
    env=envelope(300);q=np.zeros(7)
    command,blocked=plan_live_target(env,np.array([float('nan'),0.,0.]),q,.02)
    assert blocked=='unreachable target' and np.array_equal(command,q)
    command,blocked=plan_live_target(env,np.array([.02,0.,0.]),q,.02)
    assert blocked is None and command[0]>0


def test_measured_tracking_error_is_still_a_fault_not_a_goal_rejection():
    env=envelope(300)
    with pytest.raises(MotionRejected,match='tracking error'):
        plan_live_target(env,np.zeros(3),np.ones(7)*.04,.02)


def test_clearance_for_100mm_is_not_implicitly_300mm():
    site=dict(base_fixed=True,independent_power_stop_reachable=True,
              non_hand_support_ready=True,hands_outside_workspace=True,
              allowed_identification_channels=['can1'],
              workspace_100mm_clearance_confirmed_channels=['can1'])
    with pytest.raises(MotionRejected,match='30厘米'):require_site(site,'can1',300)
    site['workspace_clearance_mm']={'can1':300}
    require_site(site,'can1',300)
