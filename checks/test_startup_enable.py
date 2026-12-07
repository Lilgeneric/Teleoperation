"""Recorded disabled drift and mock actuator startup; never real CAN."""
from contextlib import contextmanager
import importlib.util
import math
from pathlib import Path
import sys
from types import SimpleNamespace

import numpy as np
import pytest

ROOT=Path(__file__).resolve().parents[1]
spec=importlib.util.spec_from_file_location('startup_live',ROOT/'scripts/nero_safe_teleop.py')
live=importlib.util.module_from_spec(spec);sys.modules[spec.name]=live;spec.loader.exec_module(live)
from nero_feedback import FollowClutch

START=np.array([.07009242276009227,1.533725533482537,-1.8763162123565038,1.2616287030966211,
                .02727949620867137,-.32119294224451644,.3399377784109356])
DRIFT=np.array([.014137166941154071,1.5382808428302421,-1.8830357299766822,1.1924263982550458,
                .11088076737919975,-.2797239192171312,.5032133299350051])


@pytest.fixture(scope='module')
def model():return live.Model()


def test_recorded_disabled_pose_can_settle_without_a_session_orientation_failure(model):
    env=live.Envelope(model,START,math.radians(30),.1)
    with pytest.raises(live.MotionRejected,match='orientation'):env.check(DRIFT)
    live.validate_observed_pose(model,env,DRIFT,active=False)
    with pytest.raises(live.MotionRejected):live.validate_observed_pose(model,env,DRIFT,active=True)


def test_follow_profile_can_disable_extra_orientation_cap_but_retains_spatial_limits(model):
    settings=live.ControlSettings(workspace_mm=100,orientation_range_deg=0)
    env=live.Envelope(model,START,math.radians(30),.1,settings)
    env.check(DRIFT)
    far=DRIFT.copy();far[6]+=.6
    with pytest.raises(live.MotionRejected):env.check(far)


def test_continuous_mode_follows_valid_pose_without_any_A_bit():
    clutch=FollowClutch();buttons={'A':False,'B':False,'rightTrig':(0.,)}
    assert not live.follow_requested('none',clutch,buttons,'A','B',False)
    assert live.follow_requested('none',clutch,buttons,'A','B',True)
    assert not live.follow_requested('none',clutch,dict(buttons,B=True),'A','B',True)
    assert not live.follow_requested('button',clutch,buttons,'A','B',True)


class Guard:
    @contextmanager
    def scope(self,*a,**kw):yield


class Arm:
    def __init__(self,partial=False):self.enabled=[False]*7;self.q=START.copy();self.calls=[];self.partial=partial
    def get_joints_enable_status_list(self):return self.enabled
    def set_speed_percent(self,v):self.calls.append(('speed',v))
    def set_motion_mode(self,v):self.calls.append(('mode',v))
    def enable(self,timeout):
        self.calls.append(('enable',timeout));self.enabled=[True]+[not self.partial]*6;self.q=DRIFT.copy()
    def set_auto_set_motion_mode_enabled(self,v):self.calls.append(('auto',v))
    def move_j(self,q):self.calls.append(('hold',q))
    def get_arm_status(self):return SimpleNamespace(msg=SimpleNamespace(arm_status=0))


def test_startup_enable_is_once_and_HOLD_uses_fresh_post_enable_pose():
    arm=Arm();marked=[]
    q=live.enable_current_position_hold(arm,Guard(),live.ControlSettings(),lambda:None,
                                       lambda:arm.q.copy(),lambda:marked.append(True))
    assert marked==[True]
    assert sum(c[0]=='enable' for c in arm.calls)==1
    assert q==pytest.approx(DRIFT)
    assert next(c[1] for c in arm.calls if c[0]=='hold')==pytest.approx(DRIFT)


def test_partial_enable_never_claims_ready_or_submits_a_trajectory():
    arm=Arm(partial=True)
    with pytest.raises(live.MotionRejected,match='enable not confirmed'):
        live.enable_current_position_hold(arm,Guard(),live.ControlSettings(),lambda:None,
                                          lambda:arm.q.copy(),lambda:None)
    assert not any(c[0]=='hold' for c in arm.calls)


@pytest.mark.parametrize('value',[-1,float('nan'),181])
def test_invalid_orientation_setting_is_rejected(value):
    with pytest.raises(ValueError):live.ControlSettings(orientation_range_deg=value)
