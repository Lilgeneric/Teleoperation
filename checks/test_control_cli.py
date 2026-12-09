"""CLI plumbing, unit conversions, and limit behavior; no hardware connections."""
import importlib.util
import json
import math
import os
from pathlib import Path
import shutil
import subprocess
import sys

import can
import numpy as np
import pytest

ROOT=Path(__file__).resolve().parents[1]
spec=importlib.util.spec_from_file_location('cli_live',ROOT/'scripts/nero_safe_teleop.py')
live=importlib.util.module_from_spec(spec);sys.modules[spec.name]=live;spec.loader.exec_module(live)


@pytest.mark.parametrize('kwargs',[
    {'tcp_speed_mm_s':float('nan')},{'tcp_speed_mm_s':0},{'tcp_speed_mm_s':101},
    {'joint_speed_deg_s':float('inf')},{'joint_speed_deg_s':31},
    {'joint_accel_deg_s2':0},{'joint_accel_deg_s2':151},
    {'translation_gain':0},{'translation_gain':1.01},
    {'input_timeout_ms':49},{'input_timeout_ms':301},
    {'controller_speed_percent':0},{'controller_speed_percent':101},
    {'controller_speed_percent':1.5},{'joint_range_deg':31},
    {'joint_range_deg':float('nan')},{'headset_mode':'sleep'},
])
def test_invalid_settings_rejected(kwargs):
    with pytest.raises(ValueError):live.ControlSettings(workspace_mm=100,**kwargs)


def test_units_and_independent_settings():
    a=live.ControlSettings(workspace_mm=50,joint_range_deg=12,tcp_speed_mm_s=25,
        joint_speed_deg_s=5,joint_accel_deg_s2=20,controller_speed_percent=10,
        translation_gain=1,input_timeout_ms=150,headset_mode='desktop')
    assert a.tcp_speed_m_s==pytest.approx(.025)
    assert a.joint_speed_rad_s==pytest.approx(math.radians(5))
    assert a.joint_accel_rad_s2==pytest.approx(math.radians(20))
    assert a.joint_range_rad==pytest.approx(math.radians(12))
    assert a.input_timeout_s==pytest.approx(.15)
    assert live.ControlSettings().tcp_speed_m_s==.003
    assert live.ControlSettings().translation_gain==.15
    assert not live.input_is_fresh(.2,True,a.input_timeout_s)
    assert live.input_is_fresh(.2,True,live.ControlSettings().input_timeout_s)


def test_small_profile_cannot_expand_joint_offset():
    with pytest.raises(ValueError):live.ControlSettings(workspace_mm=5,joint_range_deg=2)


@pytest.mark.parametrize('kwargs',[{'tcp_speed_mm_s':20},{'joint_speed_deg_s':10},
    {'joint_accel_deg_s2':30},{'controller_speed_percent':10},{'translation_gain':1}])
def test_automatic_replay_or_return_cannot_inherit_faster_live_settings(kwargs):
    with pytest.raises(ValueError):live.ControlSettings(workspace_mm=100,**kwargs).require_automatic_baseline()


@pytest.fixture(scope='module')
def model_start():
    r=json.loads((ROOT/'reports/live_model_preflight.json').read_text())
    return live.Model(),np.array(r['results'][0]['q_rad'])


def test_per_executor_speed_and_acceleration_reach_real_envelope(model_start):
    model,origin=model_start
    settings=live.ControlSettings(workspace_mm=100,joint_speed_deg_s=.2,
         joint_accel_deg_s2=1,tcp_speed_mm_s=.5)
    envelope=live.Envelope(model,origin,math.radians(30),.1,settings)
    goal=origin.copy();goal[6]+=.002
    observed=origin.copy();previous_v=np.zeros(7)
    for _ in range(40):
        old=envelope.last.copy();command=envelope.step(goal,observed,.02)
        v=(command-old)/.02
        assert np.max(np.abs(v))<=settings.joint_speed_rad_s+1e-9
        assert np.max(np.abs(v-previous_v))<=settings.joint_accel_rad_s2*.02+1e-9
        assert np.linalg.norm(model.pose(command).translation-model.pose(old).translation)<=settings.tcp_speed_m_s*.02+1e-9
        previous_v=v;observed=command.copy()


def test_one_to_one_translation_preserves_ideal_speed_norm_and_fixed_orientation(model_start):
    model,origin=model_start;tcp=model.pose(origin)
    reference=np.eye(4);reference[:3,:3]=np.array([[0.,-1,0],[1,0,0],[0,0,1]])
    before=reference.copy();after=reference.copy();after[:3,3]=[.001,.002,0]
    p0=live.map_translation(reference,before,tcp,1.)
    p1=live.map_translation(reference,after,tcp,1.)
    slow=live.map_translation(reference,after,tcp,.15)
    assert np.linalg.norm(p1.translation-p0.translation)/.02==pytest.approx(np.linalg.norm(after[:3,3])/.02)
    assert np.linalg.norm(slow.translation-p0.translation)==pytest.approx(.15*np.linalg.norm(after[:3,3]))
    assert np.array_equal(p1.rotation,tcp.rotation)


def test_runtime_controller_percentage_reaches_frame_guard():
    sent=[];guard=live.CommandGuard(lambda f,**kw:sent.append(f),lambda *a,**kw:None,max_speed=10)
    def frame(speed):return can.Message(arbitration_id=0x151,
        data=bytes([1,1,speed,0,0,0,0,0]),is_extended_id=False)
    with guard.scope('setup'):
        guard(frame(10))
        with pytest.raises(live.MotionRejected):guard(frame(11))
    assert len(sent)==1


@pytest.fixture
def isolated_wrappers(tmp_path):
    scripts=tmp_path/'scripts';scripts.mkdir()
    for name in ('start_quest_follow.sh', 'start_quest_control.sh', 'start_safe_teleop.sh',
                 'nero_safe_teleop.py', 'nero_feedback.py', 'nero_faults.py', 'nero_gripper.py', 'quest_stance.py'):
        shutil.copy2(ROOT/'scripts'/name,scripts/name)
    marker=tmp_path/'unexpected_device_access'
    # Protect even a regression in --print-config: the copied program cannot
    # open real CAN or create a real OculusReader.
    (scripts/'nero_readonly.py').write_text(f'def connect_guarded(*a,**kw):\n open({str(marker)!r},"w").write("CAN")\n raise RuntimeError("no physical CAN in this test")\n')
    (scripts/'oculus_reader.py').write_text(f'class OculusReader:\n def __init__(self,*a,**kw):\n  open({str(marker)!r},"w").write("ADB")\n  raise RuntimeError("no device in this test")\n')
    (scripts/'connect_quest_wifi.py').write_text(f'open({str(marker)!r},"w").write("network")\nraise SystemExit(91)\n')
    (tmp_path/'activate_quest.sh').write_text('export PATH='+shlex_quote(str(Path(sys.executable).parent))+':"$PATH"\n')
    (tmp_path/'config').mkdir();proof=tmp_path/'proof';proof.mkdir();(proof/'manifest.json').write_text('{}')
    (tmp_path/'config/held_sessions.json').write_text(json.dumps({'can0':str(proof),'can1':str(proof)}))
    return scripts/'start_quest_control.sh',marker


def shlex_quote(value):
    import shlex
    return shlex.quote(value)


def test_wrapper_passes_all_parameters_and_prints_without_even_execute_touching_devices(isolated_wrappers):
    script,marker=isolated_wrappers
    r=subprocess.run(['bash',str(script),'--channel','can0','--execute','--workspace-mm','50',
        '--joint-range-deg','12','--tcp-speed-mm-s','25','--joint-speed-deg-s','5',
        '--joint-accel-deg-s2','20','--controller-speed-percent','10','--translation-gain','1',
        '--input-timeout-ms','150','--headset-mode','worn','--print-config'],capture_output=True,text=True)
    assert r.returncode==0,r.stderr
    value=json.loads(r.stdout)
    assert value['hand']=='right' and value['mode']=='live' and value['workspace_mm']==50
    assert value['tcp_speed_m_s']==.025 and value['joint_speed_deg_s']==5
    assert value['joint_accel_deg_s2']==20 and value['controller_speed_percent']==10
    assert value['effective_joint_range_deg']==pytest.approx(12)
    assert value['translation_gain']==1 and value['input_timeout_ms']==150 and value['headset_mode']=='worn'
    assert value['hardware_accessed'] is False and not marker.exists()


@pytest.mark.parametrize(('options','radius','posture'),[
    ([],None,None),
    (['--follow-radius-mm','30','--posture-window-deg','25'],30,25),
])
@pytest.mark.parametrize('rotation',[False,True])
def test_ordinary_device_follow_workspace_is_opt_in(isolated_wrappers,options,radius,posture,rotation):
    script,marker=isolated_wrappers
    command=[sys.executable,str(script.with_name('nero_safe_teleop.py')),
             '--channel','can1','--profile','device','--execute','--site-clear','--print-config',*options]
    if rotation:
        command.append('--rotation')
    result=subprocess.run(command,capture_output=True,text=True)
    assert result.returncode==0,result.stderr
    config=json.loads(result.stdout)
    assert config['follow_workspace']==dict(tcp_radius_mm=radius,modeled_link_radius_mm=radius,
                                           joint_excursion_deg=posture,hard_joint_reserve_deg=5.,
                                           tcp_speed_cap_mm_s=None,joint_speed_cap_deg_s=None)
    if rotation:
        assert config['joint_limit_tracking']==dict(margin_deg=10.,translation_ramp_mm_s=[40.,160.],
                                                   minimum_rotation_weight=.25,
                                                   posture_centering_gain=12.)
    else:
        assert 'joint_limit_tracking' not in config
    assert config['translation_gain']==1. and not marker.exists()


@pytest.mark.parametrize(('channel','execute','allowed'),[
    ('can0',False,True), ('can0',True,True), ('can1',True,False),
])
def test_right_submit_phase_worker_configuration(isolated_wrappers,channel,execute,allowed):
    script,marker=isolated_wrappers
    command=[sys.executable,str(script.with_name('nero_safe_teleop.py')),
             '--channel',channel,'--profile','device','--right-submit-phase','--print-config']
    if execute:
        command.extend(('--execute','--site-clear'))
    result=subprocess.run(command,capture_output=True,text=True)
    assert not marker.exists()
    if not allowed:
        assert result.returncode==2 and 'right-arm device follow' in result.stderr
        return
    assert result.returncode==0,result.stderr
    config=json.loads(result.stdout)
    assert config['right_submit_phase_ms']==10.
    assert config['mode']==('live' if execute else 'preview')
    assert ('preview_submit_offset_ms' in config) is not execute
    assert config['translation_gain']==1


@pytest.mark.parametrize(('channel','execute','excluded'), [
    ('can1',False,()), ('can0',True,()), ('can1',False,('--hold-only',)),
    ('can0',False,('--monitor-only',)), ('can1',False,('--commission-up-mm','5')),
    ('can0',False,('--preview-adjacent-clearance',)),
])
def test_certified_adjacent_clearance_is_opt_in_for_ordinary_device_follow(
        isolated_wrappers, channel, execute, excluded):
    script, marker = isolated_wrappers
    command = [sys.executable, str(script.with_name('nero_safe_teleop.py')), '--channel', channel,
               '--profile', 'device', '--print-config']
    if execute:
        command.extend(('--execute','--site-clear'))
    baseline = subprocess.run(command, capture_output=True, text=True, check=True)
    candidate = subprocess.run([*command,'--certified-adjacent-clearance',*excluded],
                               capture_output=True, text=True)
    assert not marker.exists()
    if excluded:
        assert candidate.returncode == 2 and 'requires ordinary device follow' in candidate.stderr
        return
    assert candidate.returncode == 0, candidate.stderr
    assert json.loads(candidate.stdout) == dict(json.loads(baseline.stdout), certified_adjacent_clearance=True)


@pytest.mark.parametrize(('option','key','value'), [
    (('--preview-absolute-cadence',),'preview_absolute_cadence',True),
    (('--preview-audit-mode','buffered'),'preview_audit_mode','buffered'),
    (('--preview-audit-mode','queued'),'preview_audit_mode','queued'),
    (('--preview-adjacent-clearance',),'preview_adjacent_clearance',True),
    (('--preview-task-ramp',),'preview_task_ramp',dict(damping=.025,blend=.25)),
    (('--preview-clearance-reuse',),'preview_clearance_reuse',True),
])
def test_timing_experiments_are_available_for_preview_only(isolated_wrappers,option,key,value):
    script, marker = isolated_wrappers
    command = [sys.executable, str(script.with_name('nero_safe_teleop.py')), '--channel', 'can1',
               '--profile', 'device', *option, '--print-config']
    preview = subprocess.run(command, capture_output=True, text=True)
    assert preview.returncode == 0, preview.stderr
    assert json.loads(preview.stdout)[key]==value
    live = subprocess.run([*command, '--execute', '--site-clear'], capture_output=True, text=True)
    assert live.returncode == 2 and 'live-input device preview' in live.stderr
    assert not marker.exists()


def test_invalid_wrapper_settings_fail_before_network_or_hardware(isolated_wrappers):
    script,marker=isolated_wrappers
    r=subprocess.run(['bash',str(script),'--tcp-speed-mm-s','nan'],capture_output=True,text=True)
    assert r.returncode!=0 and 'must be finite' in r.stderr
    assert not marker.exists()


def test_wrapper_help_and_default_configuration_are_offline(isolated_wrappers):
    script,marker=isolated_wrappers
    r=subprocess.run(['bash',str(script),'--help'],capture_output=True,text=True)
    assert r.returncode==0 and '--translation-gain' in r.stdout and not marker.exists()
    r=subprocess.run(['bash',str(script),'--print-config'],capture_output=True,text=True)
    assert r.returncode==0,r.stderr
    value=json.loads(r.stdout)
    assert value['headset_mode']=='desktop' and value['mode']=='preview'
    assert value['tcp_speed_mm_s']==3 and value['translation_gain']==.15
    assert not marker.exists()


@pytest.mark.parametrize('tcp_speed,joint_speed,joint_accel',[(2,.5,2),(25,5,20),(50,10,30)])
def test_higher_or_lower_cli_limits_remain_bounded_in_offline_ik_trace(model_start,tcp_speed,joint_speed,joint_accel):
    model,origin=model_start
    settings=live.ControlSettings(workspace_mm=100,tcp_speed_mm_s=tcp_speed,
        joint_speed_deg_s=joint_speed,joint_accel_deg_s2=joint_accel,
        translation_gain=1.,controller_speed_percent=10)
    envelope=live.Envelope(model,origin,math.radians(30),.1,settings)
    target=model.pose(origin);target.translation[1]+=.015
    observed=origin.copy();previous_v=np.zeros(7)
    for _ in range(100):
        desired=model.solve(target,envelope.last)
        old=envelope.last.copy();command=envelope.step(desired,observed,.02)
        v=(command-old)/.02
        assert np.max(np.abs(v))<=settings.joint_speed_rad_s+1e-9
        assert np.max(np.abs(v-previous_v))<=settings.joint_accel_rad_s2*.02+1e-9
        assert np.linalg.norm(model.pose(command).translation-model.pose(old).translation)<=settings.tcp_speed_m_s*.02+1e-9
        previous_v=v;observed=command.copy()
    assert np.linalg.norm(model.pose(observed).translation-model.pose(origin).translation)>.001


def test_follow_preset_is_unit_gain_bounded_and_gripper_enabled_offline(isolated_wrappers):
    script,marker=isolated_wrappers
    r=subprocess.run(['bash',str(script.with_name('start_quest_follow.sh')),'--execute','--print-config'],capture_output=True,text=True)
    assert r.returncode==0,r.stderr
    value=json.loads(r.stdout)
    assert value['workspace_mm']==300 and value['translation_gain']==1
    assert value['enable_on_start'] is True and value['orientation_range_deg']==0
    assert value['clutch']=='button'
    assert value['tcp_speed_mm_s']==50 and value['tcp_accel_mm_s2']==100
    assert value['joint_speed_deg_s']==10 and value['joint_accel_deg_s2']==30
    assert value['gripper']['enabled'] is True and value['gripper']['force_n']==1
    assert value['gripper']['max_width_mm']==100 and value['gripper']['open_mm']==100
    assert value['hardware_accessed'] is False and not marker.exists()


def test_invalid_gripper_force_fails_before_any_device_access(isolated_wrappers):
    script,marker=isolated_wrappers
    r=subprocess.run(['bash',str(script),'--gripper','--gripper-force-n','2'],capture_output=True,text=True)
    assert r.returncode!=0 and 'gripper-force-n' in r.stderr
    assert not marker.exists()


@pytest.mark.parametrize(('options','speed'),[([],1000.),(['--gripper-speed-mm-s','65'],65.)])
def test_device_gripper_toggles_with_bounded_command_speed(isolated_wrappers,options,speed):
    script,marker=isolated_wrappers
    result=subprocess.run([sys.executable,str(script.with_name('nero_safe_teleop.py')),
                           '--profile','device','--gripper','--print-config',*options],
                          capture_output=True,text=True)
    assert result.returncode==0,result.stderr
    gripper=json.loads(result.stdout)['gripper']
    assert gripper['toggle'] and gripper['speed_mm_s']==speed
    assert not marker.exists()
