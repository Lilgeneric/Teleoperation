"""Virtual CAN only; prove gripper identification cannot send arm commands."""
import importlib.util
from pathlib import Path
import sys

import can
import pytest

ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT/'scripts'))
spec=importlib.util.spec_from_file_location('identify_gripper',ROOT/'scripts/identify_gripper.py')
module=importlib.util.module_from_spec(spec)
spec.loader.exec_module(module)


@pytest.mark.parametrize('aid,payload',[
    (0x155,'0000000000000000'),
    (0x151,'0101030000000000'),
    (0x471,'0802000000000000'),
    (0x471,'0801000000000000'),
    (0x150,'0200000000000000'),
    (0x159,'0000271003e801ae'),
])
def test_arm_commands_and_gripper_zeroing_blocked(aid,payload):
    guard=module.GripperGuard(lambda *a,**k:pytest.fail('must not send'),lambda *a,**k:None)
    with guard.target(.01):
        with pytest.raises(PermissionError):
            guard(can.Message(arbitration_id=aid,data=bytes.fromhex(payload),is_extended_id=False))


def test_exact_sdk_width_encoding_and_scope_revocation():
    from pyAgxArm import AgxArmFactory,ArmModel,NeroFW,create_agx_arm_config
    arm=AgxArmFactory.create_arm(create_agx_arm_config(robot=ArmModel.NERO,
        firmeware_version=NeroFW.V121,interface='virtual',channel='gripper_test_virtual'))
    eff=arm.init_effector(arm.OPTIONS.EFFECTOR.AGX_GRIPPER)
    arm.connect(start_read_thread=False)
    sent=[]
    guard=module.GripperGuard(lambda f,**kw:sent.append(f),lambda *a,**kw:None)
    arm.get_context().get_comm().send=guard
    try:
        with guard.target(.042,1.):
            eff.move_gripper_m(.042,1.)
            with pytest.raises(RuntimeError):eff.move_gripper_m(.043,1.)
        with pytest.raises(RuntimeError):eff.move_gripper_m(.042,1.)
        assert len(sent)==1 and sent[0].arbitration_id==0x159
        assert bytes(sent[0].data).hex()=='0000a41003e80100'
    finally:arm.disconnect()


@pytest.mark.parametrize('width,force',[(float('nan'),1.),(.08,1.),(-.001,1.),(.02,3.)])
def test_invalid_range_and_force_blocked(width,force):
    guard=module.GripperGuard(lambda *a,**kw:pytest.fail('must not send'),lambda *a,**kw:None)
    with pytest.raises(ValueError):
        with guard.target(width,force):pass
