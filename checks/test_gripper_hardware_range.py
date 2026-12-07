"""Regression for measured84.836mm feedback on a configured100mm gripper."""
import importlib.util
from pathlib import Path
import sys
from types import SimpleNamespace

import can
import pytest

ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT/'scripts'))
from nero_gripper import (DEVICE_100MM_OPEN_MARGIN_M,DEVICE_ENDPOINT_MARGIN_M,
                          GripperSettings,GripperPlanner,checked_gripper_width)
spec=importlib.util.spec_from_file_location('range_live',ROOT/'scripts/nero_safe_teleop.py')
live=importlib.util.module_from_spec(spec);sys.modules[spec.name]=live;spec.loader.exec_module(live)


def measured(width=.084836):
    return SimpleNamespace(timestamp=10.,msg=SimpleNamespace(mode='width',value=width,foc_status=SimpleNamespace()))


def test_actual_feedback_is_normal_for100mm_and_does_not_claim_uncalibrated():
    assert checked_gripper_width(measured(),10.1,max_width_mm=100)==.084836
    with pytest.raises(ValueError,match=r'84\.836mm outside .*command range 0\.\.70mm'):
        checked_gripper_width(measured(),10.1,max_width_mm=70)


def test_full_open_encoder_feedback_is_preserved_while_out_of_range_commands_are_denied():
    width = checked_gripper_width(measured(.100032),10.1,max_width_mm=100,measurement_tolerance_m=.0001)
    assert width==.100032
    with pytest.raises(ValueError):
        checked_gripper_width(measured(.1002),10.1,max_width_mm=100,measurement_tolerance_m=.0001)
    guard=live.CommandGuard(None,None,gripper_settings=GripperSettings(enabled=True,max_width_mm=100))
    with pytest.raises(live.MotionRejected):
        with guard.scope('gripper',width=width):
            pytest.fail('measured overtravel must never become a gripper target')


@pytest.mark.parametrize('raw', [.100287, .100500, -.000100])
def test_100mm_device_keeps_endpoint_observation_and_bounds_command(raw):
    settings=GripperSettings(enabled=True,open_mm=100,max_width_mm=100)
    observed=checked_gripper_width(measured(raw),10.1,max_width_mm=100,
                                   measurement_tolerance_m=DEVICE_ENDPOINT_MARGIN_M,
                                   open_tolerance_m=DEVICE_100MM_OPEN_MARGIN_M)
    assert observed==raw
    guard=live.CommandGuard(None,None,gripper_settings=settings)
    with pytest.raises(live.MotionRejected):
        with guard.scope('gripper',width=observed):
            pytest.fail('an endpoint reading outside command travel reached the sender')


@pytest.mark.parametrize('raw', [.100501, -.000101, float('nan'), float('inf')])
def test_100mm_device_rejects_readings_outside_each_measured_endpoint(raw):
    with pytest.raises(ValueError,match='accepted encoder range'):
        checked_gripper_width(measured(raw),10.1,max_width_mm=100,
                              measurement_tolerance_m=DEVICE_ENDPOINT_MARGIN_M,
                              open_tolerance_m=DEVICE_100MM_OPEN_MARGIN_M)


def test_open_endpoint_exception_is_specific_to_100mm_width_and_healthy_feedback():
    msg=measured(.100287)
    options=dict(now=10.1,max_width_mm=100,measurement_tolerance_m=DEVICE_ENDPOINT_MARGIN_M,
                 open_tolerance_m=DEVICE_100MM_OPEN_MARGIN_M)
    msg.msg.foc_status.sensor_status=True
    with pytest.raises(ValueError,match='sensor_status'):checked_gripper_width(msg,**options)
    msg.msg.foc_status.sensor_status=False
    with pytest.raises(ValueError,match='stale'):checked_gripper_width(msg,**dict(options,now=10.3))
    msg.msg.mode='angle'
    with pytest.raises(ValueError,match='width mode'):checked_gripper_width(msg,**options)
    with pytest.raises(ValueError,match='invalid gripper encoder tolerance'):
        checked_gripper_width(measured(.070287),**dict(options,max_width_mm=70))


@pytest.mark.parametrize('maximum',[70.,100.])
def test_both_hardware_ranges_follow_full_stroke_and_reversal(maximum):
    plan=GripperPlanner(GripperSettings(enabled=True,open_mm=maximum,max_width_mm=maximum),
                        .084836 if maximum==100 else .035)
    velocity=0.
    for i in range(3000):
        dt=[.01,.02,.03,.04][i%4];old=plan.last
        trigger=0. if i<700 else 1. if i<1800 else 0.
        width=plan.step(trigger,old,dt);v=(width-old)/dt
        assert 0<=width<=maximum/1000
        assert abs(v)<=.005+1e-10 and abs(v-velocity)<=.02*dt+1e-10
        velocity=v
    assert width==pytest.approx(maximum/1000,abs=1e-6)


@pytest.mark.parametrize('width',[-.001,.100001,float('nan'),float('inf')])
def test100mm_does_not_accept_invalid_feedback(width):
    with pytest.raises(ValueError):checked_gripper_width(measured(width),10.1,max_width_mm=100)


def test_sdk_current_hold_above70mm_is_allowed_only_in100mm_scope():
    from pyAgxArm import AgxArmFactory,ArmModel,NeroFW,create_agx_arm_config
    arm=AgxArmFactory.create_arm(create_agx_arm_config(robot=ArmModel.NERO,firmeware_version=NeroFW.V121,
                                 interface='virtual',channel='actual100mm_gripper_guard'))
    eff=arm.init_effector(arm.OPTIONS.EFFECTOR.AGX_GRIPPER);arm.connect(start_read_thread=False)
    sent=[];guard=live.CommandGuard(lambda f,**kw:sent.append(f),lambda *a,**kw:None,
            gripper_settings=GripperSettings(enabled=True,open_mm=100,max_width_mm=100))
    arm.get_context().get_comm().send=guard
    try:
        with guard.scope('gripper',width=.084836):eff.move_gripper_m(.084836,1.)
        assert len(sent)==1 and bytes(sent[0].data).hex()=='00014b6403e80100'
        with pytest.raises(live.MotionRejected):
            with guard.scope('gripper',width=.100001):pass
        small=live.CommandGuard(lambda *a,**kw:pytest.fail('must not send'),lambda *a,**kw:None,
                               gripper_settings=GripperSettings(enabled=True))
        with pytest.raises(live.MotionRejected):
            with small.scope('gripper',width=.084836):pass
    finally:arm.disconnect()
