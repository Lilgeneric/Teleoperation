"""Analogue trigger, bounded planners, real geometry and virtual CAN; no hardware."""
import importlib.util
import json
import math
from pathlib import Path
import sys
from types import SimpleNamespace

import can
import numpy as np
import pytest

ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT/'scripts'))
from nero_gripper import (GripperSettings,GripperPlanner,ToggleGripperPlanner,GripperFaultMonitor,GRIPPER_ID,
                          trigger_value,checked_gripper_width)
from nero_feedback import FeedbackGate,REQUIRED_IDS
spec=importlib.util.spec_from_file_location('gripper_live',ROOT/'scripts/nero_safe_teleop.py')
live=importlib.util.module_from_spec(spec);sys.modules[spec.name]=live;spec.loader.exec_module(live)


@pytest.mark.parametrize('raw',[None,[],[.1,.2],True,float('nan'),float('inf'),-1,2,'0.1'])
def test_bad_trigger_never_becomes_an_open_command(raw):
    with pytest.raises(ValueError):trigger_value({'rightTrig':raw},'right')


def test_actual_parser_tuple_format_and_hand_mapping():
    assert trigger_value({'rightTrig':(.75,)},'right')==.75
    assert trigger_value({'leftTrig':[.25]},'left')==.25
    with pytest.raises(ValueError):trigger_value({'leftTrig':(.5,)},'right')


def test_gripper_full_stroke_reversal_respects_speed_acceleration_and_bounds():
    settings=GripperSettings(enabled=True);plan=GripperPlanner(settings,.035)
    previous_v=0.;observed=plan.last
    for i in range(2200):
        trigger=0. if i<700 else 1. if i<1600 else 0.
        dt=[.01,.02,.03,.04][i%4];old=plan.last
        width=plan.step(trigger,observed,dt);velocity=(width-old)/dt
        assert 0<=width<=.070
        assert abs(velocity)<=.005+1e-10
        assert abs(velocity-previous_v)<=.020*dt+1e-10
        previous_v=velocity;observed=width
    assert width>.069


def test_gripper_initial_clutch_hold_and_obstruction_feedback():
    plan=GripperPlanner(GripperSettings(enabled=True),.025)
    width=plan.step(1.,.025,.02)
    assert .02499<width<.025
    plan.reset(.024);assert plan.velocity==0 and plan.last==.024
    with pytest.raises(ValueError,match='following error'):plan.step(0.,.040,.02)


@pytest.mark.parametrize('speed',[100.,300.,600.,1000.])
def test_toggle_gripper_alternates_on_new_presses_and_holds_after_release(speed):
    plan=ToggleGripperPlanner(GripperSettings(enabled=True,open_mm=100.,max_width_mm=100.,
                                             speed_mm_s=speed,toggle=True),.040)
    # A trigger already held on clutch entry cannot change width.
    assert plan.step(.9,.040,.020)==.040
    plan.step(0.,.040,.020)
    step=speed/1000*.020
    assert plan.step(.8,.040,.020)==pytest.approx(.040+step)
    for trigger,expected in ((.8,.1),(0.,.1),(.8,0.),(0.,0.)):
        for _ in range(60):
            before=plan.last
            assert abs(plan.step(trigger,before,.020)-before)<=step+1e-10
        assert plan.last==pytest.approx(expected)


@pytest.mark.parametrize(('speed','lead'),[(100.,.004),(300.,.006),(600.,.012),(1000.,.020)])
def test_toggle_gripper_holds_on_clutch_reset_and_limits_lead_when_blocked(speed,lead):
    plan=ToggleGripperPlanner(GripperSettings(enabled=True,speed_mm_s=speed,toggle=True),.025)
    plan.step(0.,.025,.02)
    for _ in range(20):
        plan.step(.8,.025,.02)
    assert plan.last==pytest.approx(.025+lead)
    plan.reset(.025)
    assert plan.step(.8,.025,.02)==.025
    assert plan.step(0.,.025,.02)==.025
    assert plan.step(.8,.025,.02)==pytest.approx(.025-speed/1000*.020)


@pytest.mark.parametrize('kwargs',[{'open_mm':71},{'closed_mm':70},{'force_n':2},{'speed_mm_s':0},
                                  {'toggle':True,'speed_mm_s':1001},{'accel_mm_s2':float('nan')}])
def test_gripper_invalid_settings_fail_offline(kwargs):
    with pytest.raises(ValueError):GripperSettings(**kwargs)


def test_raw_gripper_fault_latches_and_home_bit_is_not_a_fault():
    monitor=GripperFaultMonitor()
    def packet(code):return can.Message(arbitration_id=GRIPPER_ID,data=bytes.fromhex('0000753003e8')+bytes([code,0]),is_extended_id=False)
    monitor.observe(packet(0xC0));assert not monitor.faulted
    monitor.observe(packet(0x50));monitor.observe(packet(0xC0))
    assert monitor.faulted and monitor.snapshot()['first_fault']['active_faults']==['sensor_status']
    assert monitor.snapshot()['latest']['width_m']==pytest.approx(.030)


def test_optional_gripper_feedback_participates_in_pause_and_latch():
    clock=[10.]
    gate=FeedbackGate(monotonic=lambda:clock[0],wall_time=lambda:clock[0]+1000,extra_limits={GRIPPER_ID:.2})
    def fill(ids):
        for aid in ids:gate.observe(can.Message(arbitration_id=aid,data=bytes(8),is_extended_id=False,timestamp=clock[0]+1000))
    fill(REQUIRED_IDS+(GRIPPER_ID,));assert gate.poll().allow_targets
    clock[0]+=.21;fill(REQUIRED_IDS)
    assert gate.poll().kind=='paused'
    clock[0]+=.30;fill(REQUIRED_IDS)
    assert gate.poll().kind=='fault'


def test_gripper_scope_accepts_only_exact_sdk_width_force_without_zeroing():
    from pyAgxArm import AgxArmFactory,ArmModel,NeroFW,create_agx_arm_config
    arm=AgxArmFactory.create_arm(create_agx_arm_config(robot=ArmModel.NERO,firmeware_version=NeroFW.V121,
                                 interface='virtual',channel='combined_quest_gripper_guard'))
    eff=arm.init_effector(arm.OPTIONS.EFFECTOR.AGX_GRIPPER);arm.connect(start_read_thread=False)
    sent=[];guard=live.CommandGuard(lambda f,**kw:sent.append(f),lambda *a,**kw:None,
                                   gripper_settings=GripperSettings(enabled=True))
    arm.get_context().get_comm().send=guard
    try:
        with guard.scope('gripper',width=.025):
            eff.move_gripper_m(.025,1.)
            for aid,payload in [(0x159,'000061a803e801ae'),(0x159,'000061a807d00100'),
                                (0x155,'0000000000000000'),(0x471,'0802000000000000')]:
                with pytest.raises(live.MotionRejected):
                    guard(can.Message(arbitration_id=aid,data=bytes.fromhex(payload),is_extended_id=False))
        with pytest.raises(RuntimeError):eff.move_gripper_m(.025,1.)
        assert len(sent)==1 and bytes(sent[0].data).hex()=='000061a803e80100'
    finally:arm.disconnect()


def test_gripper_disabled_by_default_cannot_be_activated_by_a_frame():
    guard=live.CommandGuard(lambda *a,**kw:pytest.fail('must not send'),lambda *a,**kw:None)
    with pytest.raises(live.MotionRejected):
        with guard.scope('gripper',width=.025):pass


def test_stale_angle_mode_and_sensor_error_are_rejected_before_commands():
    flags=SimpleNamespace(sensor_status=False)
    gs=SimpleNamespace(timestamp=10.,msg=SimpleNamespace(mode='width',value=.02,foc_status=flags))
    assert checked_gripper_width(gs,10.1)==.02
    with pytest.raises(ValueError):checked_gripper_width(gs,10.3)
    gs.msg.mode='angle'
    with pytest.raises(ValueError):checked_gripper_width(gs,10.1)
    gs.msg.mode='width';flags.sensor_status=True
    with pytest.raises(ValueError):checked_gripper_width(gs,10.1)


@pytest.fixture(scope='module')
def real_model_origin():
    # Saved measured pose after removing the tabletop contact; offline geometry.
    report=json.loads((ROOT/'reports/post_enable_passive_can1_20261109_074337.json').read_text())
    return live.Model(),np.array(report['samples'][0]['q'])


@pytest.mark.parametrize('tcp_speed,tcp_accel',[(1.,5.),(50.,5.),(50.,100.)])
def test_real_geometry_cartesian_acceleration_and_joint_caps_during_reversal(real_model_origin,tcp_speed,tcp_accel):
    model,origin=real_model_origin
    settings=live.ControlSettings(workspace_mm=100,tcp_speed_mm_s=tcp_speed,tcp_accel_mm_s2=tcp_accel,
        joint_speed_deg_s=10,joint_accel_deg_s2=30,controller_speed_percent=10,translation_gain=1)
    envelope=live.Envelope(model,origin,math.radians(30),.1,settings)
    q=origin.copy();prior_tcp=np.zeros(3);prior_joint=np.zeros(7)
    for i in range(240):
        desired=origin.copy();desired[6]+=.04 if i<120 else -.04
        old=q.copy();old_position=model.pose(old).translation.copy();q=envelope.step(desired,q,.02).copy()
        joint_v=(q-old)/.02;tcp_v=(model.pose(q).translation-old_position)/.02
        assert np.linalg.norm(tcp_v)<=tcp_speed/1000+1e-9
        assert np.linalg.norm(tcp_v-prior_tcp)<=tcp_accel/1000*.02+1e-9
        assert np.max(np.abs(joint_v))<=math.radians(10)+1e-9
        assert np.max(np.abs(joint_v-prior_joint))<=math.radians(30)*.02+1e-9
        prior_tcp=tcp_v;prior_joint=joint_v


def test_ideal_unit_gain_mapping_preserves_hand_speed_and_acceleration(real_model_origin):
    model,q=real_model_origin;reference=np.eye(4);tcp=model.pose(q)
    ref_positions=[];targets=[]
    for t in np.linspace(0,1,101):
        hand=np.eye(4);hand[:3,3]=[.01*t*t,.005*t,0]
        ref_positions.append(hand[:3,3]);targets.append(live.map_translation(reference,hand,tcp,1).translation.copy())
    for order in [1,2]:
        hand=np.diff(ref_positions,n=order,axis=0);robot=np.diff(targets,n=order,axis=0)
        assert np.linalg.norm(hand,axis=1)==pytest.approx(np.linalg.norm(robot,axis=1),abs=1e-12)
