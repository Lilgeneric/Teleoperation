"""Recorded fault packets and injected startup faults; no physical hardware."""
import importlib.util
import json
import os
from pathlib import Path
import shutil
import subprocess
import sys
import time
from types import SimpleNamespace

import can
import pytest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT/'scripts'))
from nero_faults import DriverFaultMonitor, DriveFault, decode_driver_frame, motion_inhibit_reason
from nero_feedback import REQUIRED_IDS


def test_stale_drive_interlock_keeps_per_component_ages(tmp_path,monkeypatch):
    import nero_drive_check as check
    from quest_interlock import latch_interlock

    monkeypatch.setattr(check.time,'time',lambda:100.)
    joints = {joint:dict(kernel_timestamp_s=99.99) for joint in range(1,8)}
    joints[4]['kernel_timestamp_s'] = 99.7
    arm = SimpleNamespace(get_arm_status=lambda:SimpleNamespace(timestamp=99.985))
    drives = SimpleNamespace(snapshot=lambda:dict(latest_drives=joints))
    gripper = SimpleNamespace(snapshot=lambda:dict(latest=dict(kernel_timestamp_s=99.989)))
    with pytest.raises(check.DriveFeedbackError,match='反馈已过期') as error:
        check.snapshot(arm,drives,gripper)
    details = dict(feedback_ages_s=error.value.feedback_ages_s,stage='during_worker')
    fault = latch_interlock(tmp_path,'can1',str(error.value),details=details)
    assert fault['details']['feedback_ages_s']['J4_drive'] == pytest.approx(.3)
    assert fault['details']['feedback_ages_s']['controller'] == pytest.approx(.015)
    assert latch_interlock(tmp_path,'can0','later') == fault


def test_paired_drive_snapshot_uses_exact_frame_age_across_a_wall_clock_step(monkeypatch):
    import nero_drive_check as check
    from nero_feedback import DRIVER_IDS, FeedbackGate, STATUS_ID
    from nero_gripper import GRIPPER_ID

    clock = dict(monotonic=50.,wall=100.)
    monkeypatch.setattr(check.time,'time',lambda:clock['wall'])
    gate = FeedbackGate(monotonic=lambda:clock['monotonic'],wall_time=lambda:clock['wall'],
                        extra_limits={GRIPPER_ID:.2})
    for aid in (STATUS_ID,GRIPPER_ID,*DRIVER_IDS):
        gate.observe(can.Message(arbitration_id=aid,timestamp=99.98,is_extended_id=False))
    joints = {joint:dict(kernel_timestamp_s=99.98,foc_status_code=0x40) for joint in range(1,8)}
    arm = SimpleNamespace(get_arm_status=lambda:SimpleNamespace(timestamp=99.98,msg=SimpleNamespace(arm_status=0,err_code=0)))
    drives = SimpleNamespace(snapshot=lambda:dict(latest_drives=joints,first_fault=None))
    gripper = SimpleNamespace(snapshot=lambda:dict(latest=dict(kernel_timestamp_s=99.98,enabled=True),first_fault=None))
    clock.update(monotonic=50.02,wall=100.645)
    with pytest.raises(check.DriveFeedbackError,match='反馈已过期'):
        check.snapshot(arm,drives,gripper)
    assert check.snapshot(arm,drives,gripper,feedback_gate=gate)['codes']==dict.fromkeys(range(1,8),0x40)
    clock.update(monotonic=50.201,wall=100.)
    with pytest.raises(check.DriveFeedbackError) as error:
        check.snapshot(arm,drives,gripper,feedback_gate=gate)
    assert error.value.feedback_ages_s['J1_drive']==pytest.approx(.221)
    assert error.value.wall_feedback_ages_s['J1_drive']==pytest.approx(.02)


@pytest.mark.parametrize('code,other,gripper,expected',[
    (0x30,0,False,1),(0,0,False,0),(0x70,0,False,None),
    (0x30,0x40,False,None),(0x30,0,True,None),(0x08,0,False,None)])
def test_single_joint_recovery_only_clears_disabled_isolated_collision(tmp_path,monkeypatch,code,other,gripper,expected):
    from contextlib import contextmanager
    import nero_drive_check as check
    import nero_readonly
    (tmp_path/'.state').mkdir()
    monkeypatch.setattr(check,'ROOT',tmp_path)
    sent=[]
    @contextmanager
    def virtual(channel):
        arm,guard=nero_readonly.connect_guarded('recovery-test',nero_readonly.NeroFW.V121,interface='virtual')
        guard.sender=lambda msg,timeout=None:sent.append((msg.arbitration_id,bytes(msg.data)))
        try:yield arm,guard,None,None
        finally:arm.disconnect()
    monkeypatch.setattr(check,'observed_drives',virtual)
    clean=dict(codes=dict.fromkeys(range(1,8),0),first_fault=None,gripper_fault=None,gripper_enabled=False,
               arm_status=6,err_code=0)
    fault=dict(joint=1,foc_status_code=code) if code else None
    pre=dict(clean,codes={**clean['codes'],1:code,2:other},first_fault=fault,gripper_enabled=gripper)
    monkeypatch.setattr(check,'snapshot',lambda *args:pre)
    monkeypatch.setattr(check,'read_drives',lambda *args:clean)
    if expected is None:
        with pytest.raises(RuntimeError):check.clear_collision('can1',1)
        assert not sent
    else:
        assert check.clear_collision('can1',1)==0
        assert sent==([(0x475,bytes.fromhex('01000001f4ae0000'))] if expected else [])



@pytest.mark.parametrize('code,latest,other,gripper,controller,status_error,offered',[
    (0x30,0x30,0,False,7,0,True),
    (0x30,0x30,0,False,6,0,True),
    (0x70,0x70,0,False,7,0,False),
    (0x30,0x30,0x40,False,7,0,False),
    (0x30,0x30,0x30,False,7,0,False),
    (0x30,0x30,0,True,7,0,False),
    (0x30,0x30,0,False,7,1,False),
    (0x30,0x00,0,False,6,0,False),
])
def test_startup_offers_recovery_only_for_a_current_isolated_disabled_collision(
        code,latest,other,gripper,controller,status_error,offered):
    from nero_drive_check import startup_problem

    snapshot=dict(codes={**dict.fromkeys(range(1,8),0),2:latest,5:other},
                  first_fault=dict(joint=2,foc_status_code=code,foc_status_hex=hex(code),
                                   active_faults=['collision_status','driver_error_status']),
                  gripper_fault=None,gripper_enabled=gripper,arm_status=controller,err_code=status_error)
    problem=startup_problem(snapshot)
    assert problem.reason.startswith(f'J2 {code:#x}')
    assert problem.recovery_joint==(2 if offered else None)


def frame(code=0x70, aid=0x267, **kwargs):
    return can.Message(arbitration_id=aid, data=bytes.fromhex('00ec002c30')+bytes([code])+bytes(2),
                       is_extended_id=False, timestamp=time.time(), **kwargs)


def test_observed_joint7_collision_packet_decodes_enable_separately():
    packet=decode_driver_frame(7,bytes.fromhex('00ec002c30700000'),100.,100.01)
    assert packet['active_faults']==['collision_status','driver_error_status']
    assert packet['flags']['driver_enable_status'] is True
    assert packet['foc_status_hex']=='0x70' and packet['voltage_V']==23.6
    assert packet['motor_C']==48 and packet['driver_C']==44


@pytest.mark.parametrize('bit',[0,1,2,3,4,5,7])
def test_each_real_fault_bit_latches(bit):
    monitor=DriverFaultMonitor();monitor.observe(frame(0x40|(1<<bit)))
    with pytest.raises(DriveFault): monitor.raise_if_fault()


def test_enabled_only_is_not_a_fault():
    monitor=DriverFaultMonitor();monitor.observe(frame(0x40))
    monitor.raise_if_fault()
    assert not monitor.faulted


def test_fault_latches_immutable_packet_after_later_normal_feedback():
    monitor=DriverFaultMonitor();fault=frame();monitor.observe(fault)
    fault.data[5]=0x40
    monitor.observe(frame(0x40))
    with pytest.raises(DriveFault,match=r'joint 7.*collision_status.*driver_error_status.*0x70') as error:
        monitor.raise_if_fault()
    snapshot=error.value.snapshot
    assert snapshot['first_fault']['raw']=='00ec002c30700000'
    assert snapshot['latest_drives'][7]['foc_status_code']==0x40
    snapshot['first_fault']['active_faults'].clear()
    assert monitor.snapshot()['first_fault']['active_faults']


def test_non_driver_or_remote_or_short_frames_do_not_fake_collision():
    monitor=DriverFaultMonitor()
    for item in [frame(aid=0x159),frame(is_remote_frame=True),frame(is_fd=True),
                 can.Message(arbitration_id=0x267,data=b'\x70',is_extended_id=False)]:
        monitor.observe(item)
    assert not monitor.faulted


def test_inhibition_is_channel_specific_and_invalid_config_blocks():
    site={'motion_inhibit_channels':{'can1':'confirmed table contact'}}
    assert motion_inhibit_reason(site,'can1')=='confirmed table contact'
    assert not motion_inhibit_reason(site,'can0')
    assert motion_inhibit_reason({'motion_inhibit_channels':[]},'can0')


def load_live():
    spec=importlib.util.spec_from_file_location('fault_test_live',ROOT/'scripts/nero_safe_teleop.py')
    module=importlib.util.module_from_spec(spec);sys.modules[spec.name]=module;spec.loader.exec_module(module)
    return module


@pytest.mark.parametrize(('certify','fault_during_proof'),[(False,False),(True,False),(True,True)])
def test_injected_collision_blocks_execute_before_any_setup_send(monkeypatch,tmp_path,certify,fault_during_proof):
    live=load_live()
    import nero_readonly
    for folder in ['.state','config','data']: (tmp_path/folder).mkdir()
    site={key:True for key in ['base_fixed','independent_power_stop_reachable',
                             'non_hand_support_ready','hands_outside_workspace']}
    site['allowed_identification_channels']=['can1']
    site['workspace_clearance_mm']={'can1':100}
    (tmp_path/'config/live_site.json').write_text(json.dumps(site))
    calls=[]
    observations=[]
    class FakeArm:
        def get_firmware(self,**kw): return {'software_version':'1.22'}
        def disconnect(self): pass
        def get_joint_angles(self): pytest.fail('initial pose must not be taken after a drive fault')
        def get_joints_enable_status_list(self): return [True]*7
        def has_comm_error(self): return False
        def get_arm_status(self): return None
        def __getattr__(self,name):
            pytest.fail(f'unexpected hardware/model call before rejecting collision: {name}')
    def fake_connect(channel,profile,allow_firmware,**kw):
        calls.append(allow_firmware)
        observer=kw.get('receive_observer')
        if observer:
            observations.append(observer)
            for aid in REQUIRED_IDS:
                if 0x261<=aid<=0x267:
                    observer(frame(0x70 if aid==0x267 and not fault_during_proof else 0x40,aid=aid))
                else:
                    observer(can.Message(arbitration_id=aid,data=bytes(8),is_extended_id=False,timestamp=time.time()))
        return FakeArm(),SimpleNamespace(sent=[])
    monkeypatch.setattr(nero_readonly,'connect_guarded',fake_connect)
    monkeypatch.setitem(sys.modules,'oculus_reader',SimpleNamespace(OculusReader=lambda **kw:pytest.fail('Quest must not start')))
    def fake_model():
        if not fault_during_proof:
            pytest.fail('model must not initialize before rejecting the initial drive fault')
        def certificate():
            observations[0](frame(0x70,aid=0x267))
            return [{'pair_index':0}]
        return SimpleNamespace(certify_adjacent_clearance=certificate,clearance_reuse=None)
    monkeypatch.setattr(live,'Model',fake_model)
    monkeypatch.setattr(live,'ROOT',tmp_path)
    monkeypatch.setattr(live.time,'sleep',lambda _:None)
    monkeypatch.setattr(live.signal,'signal',lambda *args:None)
    options = ['--profile','device','--site-clear','--certified-adjacent-clearance'] if certify else []
    monkeypatch.setattr(sys,'argv',['nero_safe_teleop.py','--channel','can1','--execute',*options])
    assert live.main()==1
    report=json.loads(next((tmp_path/'data').glob('*/manifest.json')).read_text())
    assert 'collision_status, driver_error_status (0x70)' in report['error']
    assert report['drive_fault_snapshot']['first_fault']['joint']==7
    assert report['actions_applied_to_robot'] is False
    assert calls==[True,False]  # firmware query + passive feedback, all fake


def test_wrapper_rejects_known_table_contact_before_connecting_quest(tmp_path):
    for folder in ['scripts','config']: (tmp_path/folder).mkdir()
    for name in ('start_safe_teleop.sh', 'nero_safe_teleop.py', 'nero_faults.py',
                 'nero_feedback.py', 'nero_gripper.py', 'quest_stance.py'):
        shutil.copyfile(ROOT/'scripts'/name,tmp_path/'scripts'/name)
    (tmp_path/'activate_quest.sh').write_text(':\n')
    marker=tmp_path/'ADB_WAS_TOUCHED'
    (tmp_path/'scripts/connect_quest_wifi.py').write_text(f'from pathlib import Path\nPath({str(marker)!r}).touch()\n')
    (tmp_path/'config/live_site.json').write_text(json.dumps({'motion_inhibit_channels':{'can1':'confirmed table contact'}}))
    env=dict(os.environ,PATH=str(Path(sys.executable).parent)+os.pathsep+os.environ['PATH'])
    result=subprocess.run(['bash',str(tmp_path/'scripts/start_safe_teleop.sh'),'--channel','can1','--execute'],
                          capture_output=True,text=True,env=env,timeout=15)
    assert result.returncode!=0 and 'confirmed table contact' in result.stderr
    assert not marker.exists() and not (tmp_path/'data').exists()
