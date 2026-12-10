import json
from pathlib import Path
import subprocess
import sys
from threading import Event
from types import SimpleNamespace

import pytest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT/'scripts'))
import quest_session
import quest_world
from nero_drive_check import DriveProblem
from quest_boundary import BoundaryReadiness, BoundarySettingError, QuestBoundary


@pytest.mark.parametrize('option',['--right-preview-submit-ms','--right-preview-min-submit-ms'])
@pytest.mark.parametrize(('args','allowed'),[
    (['--preview','--arms','can0'], True),
    (['--preview','--arms','both'], True),
    (['--preview','--arms','can1'], False),
    (['--site-clear','--arms','can0'], False),
])
def test_submission_timing_option_requires_right_arm_preview(monkeypatch,option,args,allowed):
    monkeypatch.setattr(sys,'argv',['quest_session.py','teleop',option,'10',*args])
    monkeypatch.setattr(quest_session,'run',lambda parsed:parsed.right_preview_submit_ms or parsed.right_preview_min_submit_ms)
    if allowed:
        assert quest_session.main()==10.
    else:
        with pytest.raises(SystemExit) as exit:
            quest_session.main()
        assert exit.value.code==2


@pytest.mark.parametrize(('args','allowed'),[
    (['--preview','--arms','can0'],True),
    (['--site-clear','--arms','both'],True),
    (['--site-clear','--arms','can1'],False),
    (['--arms','can0'],False),
    (['--preview','--arms','can0','--commission-up-mm','5'],False),
])
def test_right_submit_phase_uses_normal_site_and_arm_checks(monkeypatch,args,allowed):
    monkeypatch.setattr(sys,'argv',['quest_session.py','teleop','--right-submit-phase',*args])
    monkeypatch.setattr(quest_session,'run',lambda parsed:parsed.right_submit_phase)
    if allowed:
        assert quest_session.main() is True
    else:
        with pytest.raises(SystemExit) as exit:
            quest_session.main()
        assert exit.value.code==2


@pytest.mark.parametrize(('args','allowed'), [
    (('teleop','--preview','--arms','both'), True),
    (('record','--site-clear','--arms','can1'), True),
    (('teleop','--arms','both'), False),
    (('teleop','--preview','--profile','baseline'), False),
    (('teleop','--preview','--commission-up-mm','5'), False),
    (('enable','--preview'), False),
])
def test_certified_clearance_session_uses_ordinary_site_checks(monkeypatch,args,allowed):
    monkeypatch.setattr(sys,'argv',['quest_session.py',*args,'--certified-adjacent-clearance'])
    monkeypatch.setattr(quest_session,'run',lambda parsed:parsed.certified_adjacent_clearance)
    if allowed:
        assert quest_session.main() is True
    else:
        with pytest.raises(SystemExit) as exit:
            quest_session.main()
        assert exit.value.code==2


@pytest.fixture
def simulated_session_socket(monkeypatch):
    # These session tests inject commands directly and have no OS socket peer.
    from contextlib import nullcontext
    sock=SimpleNamespace(bind=lambda _:None)
    monkeypatch.setattr(quest_session,'socket',SimpleNamespace(AF_UNIX=1,SOCK_DGRAM=2,
                                                            socket=lambda *_:nullcontext(sock)))
    monkeypatch.setattr(quest_session.select,'select',lambda *_:([],[],[]))


def test_wireless_handover_verifies_before_stopping_receiver(tmp_path,monkeypatch):
    (tmp_path/'config').mkdir()
    endpoint='192.0.2.8:5555'
    (tmp_path/'config/quest_wifi.json').write_text(json.dumps(dict(endpoint=endpoint,ip='192.0.2.8')))
    monkeypatch.setattr(quest_session,'ROOT',tmp_path)
    receiver={'serial':'usb-test'}
    calls=[]
    monkeypatch.setattr(quest_world,'read_registry',lambda:receiver)
    monkeypatch.setattr(quest_world,'stop_input',lambda fd:calls.append(fd))
    def offline(*a,**k):raise subprocess.CalledProcessError(2,'connect_quest_wifi')
    monkeypatch.setattr(subprocess,'run',offline)
    with pytest.raises(subprocess.CalledProcessError):quest_session.wireless_transport(12)
    assert calls==[]
    def verified(command,**_kwargs):
        calls.append('verified')
        return subprocess.CompletedProcess(command,0)
    monkeypatch.setattr(subprocess,'run',verified)
    env=quest_session.wireless_transport(12)
    assert env==dict(QUEST_IP='192.0.2.8',QUEST_USB_SERIAL='')
    receiver['serial']=endpoint
    quest_session.wireless_transport(12)
    assert calls==['verified',12,'verified']


def test_offline_wifi_reconnect_checks_physical_serial_before_forwarding(tmp_path,monkeypatch):
    (tmp_path/'config').mkdir()
    (tmp_path/'config/quest_wifi.json').write_text('{"serial":"registered"}')
    monkeypatch.setattr(quest_world,'ROOT',tmp_path)
    link=quest_world.QuestLink(['adb','-s','192.0.2.8:5555'],41300,'test')
    replies=iter([(1,''),(0,'connected'),(0,'other-headset')])
    calls=[]
    def response(args,**kw):
        calls.append(args)
        code,out=next(replies)
        return subprocess.CompletedProcess(args,code,out)
    monkeypatch.setattr(subprocess,'run',response)
    monkeypatch.setattr(link,'destination',lambda:pytest.fail('device not verified'))
    with pytest.raises(RuntimeError,match='其他设备'):link.repair()
    assert calls[1]==['adb','connect','192.0.2.8:5555']


@pytest.mark.parametrize('scenario, closes', [
    ('background_recurring', True), ('background_single_burst', False),
    ('background_old_scans', False), ('setting_visible', False),
    ('guardian_focused', False), ('settings_focused', False), ('panel_closed', False),
])
def test_wireless_scan_cleanup_is_limited_to_background_settings(monkeypatch, scenario, closes):
    link = quest_world.QuestLink(['adb','-s','192.0.2.8:5555'], 41300, 'test')
    settings = quest_world.QUEST_SETTINGS
    verified = []
    monkeypatch.setattr(link, 'verify_wireless', lambda: verified.append(True))
    scans = {'background_single_burst': ['29.002','29.006'], 'background_old_scans': ['01.002','02.006']}
    stamps = scans.get(scenario, ['19.210', '29.210', '29.215'])
    history = '\n'.join(f'2026-12-06T22:16:{s} - start scan: ClientInfo[uid=1000, package={settings}, listener] package {settings}' for s in stamps)
    focus = {'guardian_focused': 'com.oculus.guardian/.Dialog', 'settings_focused': settings+'/.WifiModalActivity'}
    activity = focus.get(scenario, 'com.oculus.browser/.WebVRActivity')
    tasks = 'Display #0 (activities from top to bottom):\n'
    tasks += f'  mFocusedApp=ActivityRecord{{abcd u0 {activity} t119}}\n'
    tasks += f'  * Task{{ef12 I={settings}/.WifiModalActivity visible={str(scenario=="setting_visible").lower()}}}\n'
    calls = []

    def run(command, **kwargs):
        action = tuple(command[4:])
        calls.append(action)
        if action == ('pidof', settings):
            return subprocess.CompletedProcess(command, int(scenario=='panel_closed'),
                                               '' if scenario=='panel_closed' else '123\n', '')
        if 'dumpsys wifiscanner' in action[0]:
            return subprocess.CompletedProcess(command, 0, '2026-12-06T22:16:40\n'+history)
        if action == ('dumpsys','activity','activities'):
            return subprocess.CompletedProcess(command, 0, tasks)
        assert action == ('am','force-stop', settings)
        return subprocess.CompletedProcess(command, 0, '')

    monkeypatch.setattr(subprocess, 'run', run)
    assert link.stop_background_wifi_scans() is closes
    assert verified == [True]
    assert (('am','force-stop', settings) in calls) is closes


@pytest.mark.parametrize('action',['record','teleop'])
def test_startup_collision_returns_before_launching_any_workers(
        tmp_path,monkeypatch,simulated_session_socket,capsys,action):
    for directory in ('data','.state','config'):(tmp_path/directory).mkdir()
    for name,value in [('cameras',[]),('held_sessions',{}),('live_site',{})]:
        (tmp_path/'config'/(name+'.json')).write_text(json.dumps(value))
    monkeypatch.setattr(quest_session,'ROOT',tmp_path)
    monkeypatch.setattr(quest_session,'STATE',tmp_path/'.state')
    monkeypatch.setattr(quest_session,'CONTROL',tmp_path/'.state/control')
    monkeypatch.setattr(quest_session,'drive_problems',lambda _: {'can1':DriveProblem('J1 0x30',recovery_joint=1)})
    monkeypatch.setattr(quest_session,'input_transport',lambda _,motion_fd: {})
    monkeypatch.setattr(quest_world,'ensure_input',lambda *_:'test')
    monkeypatch.setattr(quest_session.signal,'signal',lambda *_:None)
    monkeypatch.setattr(quest_session.subprocess,'Popen',lambda *_a,**_k:pytest.fail('launched worker after a failed preflight'))
    args=SimpleNamespace(action=action,arms='both',preview=False,keep_quest_boundary=True,transport='auto',
                         headset_mode='desktop',profile='device',duration=.01,commission_horizontal_mm=None,
                         commission_up_mm=None,rotation=True,posture_window_deg=0,certified_adjacent_clearance=True)
    assert quest_session.run(args)==3
    assert not list((tmp_path/'data').iterdir())
    stdout=capsys.readouterr().out
    assert 'clear-collision --arm can1 --joint 1 --supported' in stdout
    assert 'clear-collision --arm can0' not in stdout
    assert '仅需观测时请重新运行并加 --preview' in stdout


def test_site_inhibit_blocks_dual_start_with_healthy_drive_feedback(
        tmp_path,monkeypatch,simulated_session_socket,capsys):
    for name in ('config','.state','data'):
        (tmp_path/name).mkdir()
    (tmp_path/'config/live_site.json').write_text(json.dumps(
        dict(motion_inhibit_channels={'can1':'repeat J1 fault'})))
    monkeypatch.setattr(quest_session,'ROOT',tmp_path)
    monkeypatch.setattr(quest_session,'STATE',tmp_path/'.state')
    monkeypatch.setattr(quest_session,'CONTROL',tmp_path/'.state/control')
    monkeypatch.setattr(quest_session.signal,'signal',lambda *_:None)
    monkeypatch.setattr(quest_session,'drive_problems',lambda *_,**_kw:{})
    monkeypatch.setattr(quest_session.subprocess,'Popen',lambda *_a,**_k:pytest.fail('launched a motion worker'))
    args=SimpleNamespace(action='record',arms='both',preview=False)
    assert quest_session.run(args)==3
    assert not list((tmp_path/'data').iterdir())
    assert 'can1  现场运动已暂停。repeat J1 fault' in capsys.readouterr().out
    monkeypatch.setattr(sys,'argv',['quest_session.py','drives'])
    assert quest_session.main()==3
    assert 'can1  现场运动已暂停' in capsys.readouterr().out
    assert not quest_session.report_site_motion_inhibits(['can0'])


def test_busy_session_reports_saving_instead_of_raw_lock_error(tmp_path,monkeypatch):
    monkeypatch.setattr(quest_session,'STATE',tmp_path)
    monkeypatch.setattr(quest_session,'CONTROL',tmp_path/'control')
    handlers={}
    monkeypatch.setattr(quest_session.signal,'signal',lambda sig,handler:handlers.update({sig:handler}))
    args=SimpleNamespace(action='record',arms='both')
    with (tmp_path/'single_arm_executor.motion.lock').open('a') as lock:
        quest_session.fcntl.flock(lock,quest_session.fcntl.LOCK_EX|quest_session.fcntl.LOCK_NB)
        active=tmp_path/'quest_active.json'
        active.write_text(json.dumps(dict(phase='recording',run_id='test')))
        with pytest.raises(RuntimeError,match='quest_session.sh stop'):
            quest_session.run(args)
        active.write_text(json.dumps(dict(phase='finalizing',run_id='test')))
        with pytest.raises(RuntimeError,match='正在保存'):
            quest_session.run(args)
        assert '结束会话并保存' in quest_session.request_action('stop')
        assert '结束会话并保存' in quest_session.request_action('stop@test',from_dashboard=True)
    assert handlers[quest_session.signal.SIGTSTP] is handlers[quest_session.signal.SIGINT]
    active.unlink()
    assert quest_session.request_action('stop')=='当前没有运行中的 Quest 会话。'


@pytest.mark.parametrize('initially_paused',[False,True])
def test_guardian_session_only_restores_its_own_change(tmp_path,monkeypatch,initially_paused):
    device=QuestBoundary({'QUEST_USB_SERIAL':'test'})
    device.restore_file=tmp_path/'restore'
    headset={'boot':1,'paused':initially_paused}
    calls=[]
    monkeypatch.setattr(device,'state',lambda:(headset['boot'],headset['paused']))
    def set_paused(value):
        calls.append(value)
        headset['paused']=value
    monkeypatch.setattr(device,'set_paused',set_paused)
    with device.session() as ready:
        assert ready.wait(2)
        assert headset['paused']
        assert device.restore_file.exists()==(not initially_paused)
    assert headset['paused']==initially_paused
    assert calls==([] if initially_paused else [True,False])
    assert not device.restore_file.exists()


def test_guardian_reboot_and_interrupted_restore(tmp_path,monkeypatch):
    device=QuestBoundary({'QUEST_USB_SERIAL':'test'})
    device.restore_file=tmp_path/'restore'
    headset={'boot':1,'paused':False}
    monkeypatch.setattr(device,'state',lambda:(headset['boot'],headset['paused']))
    def set_paused(value):headset['paused']=value
    monkeypatch.setattr(device,'set_paused',set_paused)
    device.acquire()
    headset['paused']=False  # On-headset override on the same boot.
    device.acquire()
    assert not headset['paused']
    headset['boot']=2
    device.acquire()
    assert headset['paused']
    def offline():raise OSError('offline')
    with monkeypatch.context() as m:
        m.setattr(device,'state',offline)
        with pytest.raises(OSError):device.restore()
    assert device.restore_file.exists()
    device.restore()
    assert not headset['paused'] and not device.restore_file.exists()


def test_guardian_rejects_wifi_endpoint_with_other_serial(monkeypatch):
    device=QuestBoundary({'QUEST_IP':'192.0.2.1'})
    result=subprocess.CompletedProcess([],0,'other-headset\n1\n0\n0de45d2f-c80f-4be2-86cd-1b2b2d99d632\n')
    monkeypatch.setattr(subprocess,'run',lambda *a,**k:result)
    with pytest.raises(RuntimeError,match='已登记'):device.acquire()


def test_stop_recognizes_unbuffered_service_and_rejects_other_commands():
    import signal
    managed=str(ROOT/'scripts/quest_world.py').encode()
    legacy=str(ROOT/'scripts/quest_session.py').encode()
    assert quest_world.input_stop_signal([b'-u',managed,b'serve',b'serial',b'desktop'])==signal.SIGTERM
    assert quest_world.input_stop_signal([legacy,b'input'])==signal.SIGINT
    for args in ([managed,b'stop'],[legacy,b'teleop'],[b'-c',managed,b'serve'],[b'/tmp/quest_world.py',b'serve']):
        with pytest.raises(RuntimeError):
            quest_world.input_stop_signal(args)


def test_page_status_and_an_open_socket_require_an_actual_pose():
    hub = quest_world.FrameHub()
    hub.page_state = 'tracking'
    hub.connected = True
    assert hub.health()['state'] == 'waiting_frames'
    hub.publish(dict(visible=False, head=None, hands={}))
    assert hub.health()['state'] == 'hidden_or_no_head'
    hub.publish(dict(visible=True, head=[1], hands={'left': {}}))
    assert hub.health()['state'] == 'tracking'
    assert hub.health()['hands'] == ['left']
    hub.connected = False
    assert hub.health()['state'] != 'tracking'


def test_emulated_head_and_hand_gestures_are_distinguished_from_lost_transport():
    hub=quest_world.FrameHub()
    hub.connected=True
    frame=dict(space='local-floor',visible=True,head=None,hands={},
               head_tracking_problem='emulated_position')
    hub.publish(frame)
    assert hub.health()['head_tracking_problem']=='emulated_position'
    hint=quest_world.describe(hub.health())
    assert '3DoF' in hint and '房间' not in hint
    assert quest_world.decode(frame)==({}, {})

    hub.publish(dict(frame,visible=False,transport_ack_valid=False))
    assert hub.health()['head_tracking_problem']=='transport_ack'
    pose=[1.,0.,0.,0.,0.,1.,0.,0.,0.,0.,1.,0.,0.,0.,0.,1.]
    hub.publish(dict(frame,head=pose,hand_tracking=True))
    assert hub.health()['state']=='tracking'
    assert hub.health()['head_tracking_problem'] is None
    assert hub.health()['hands']==[]
    assert '唤醒 Touch 手柄' in quest_world.describe(hub.health())


def test_desktop_wakes_once_per_visible_head_pose_loss():
    wakes=[]
    link=SimpleNamespace(repair=lambda _:False,android_ready=lambda:True,awake=lambda:True,
                         foreground_panel=lambda:None,wake=wakes.append)
    recovery=quest_world.PageRecovery(link,True)
    recovery.need_wake=False
    health=dict(quest_world.FrameHub().health(),connected=True,frame_age_s=.015,
                state='hidden_or_no_head',head_tracking_problem='emulated_position')
    assert recovery.step(health,True,0)=='waking'
    assert recovery.step(health,True,8)=='waiting_frames'
    assert recovery.step(dict(health,state='tracking',head_tracking_problem=None),False,10)=='waiting_page'
    assert recovery.step(health,True,12)=='waking'
    assert wakes==[True,True]


def test_host_reopens_retained_page_once_after_continuous_invalid_positions():
    opened=[]
    link=SimpleNamespace(repair=lambda _:False,android_ready=lambda:True,awake=lambda:True,
                         foreground_panel=lambda:None,show=lambda:opened.append('page'))
    recovery=quest_world.PageRecovery(link,False)
    recovery.need_wake=False
    lost=dict(quest_world.FrameHub().health(),connected=True,frame_age_s=.01,
              state='hidden_or_no_head',head_tracking_problem='emulated_position')
    assert recovery.step(lost,False,0)=='waiting_frames'
    assert recovery.step(lost,False,13)=='waiting_frames'
    assert recovery.step(lost,False,15)=='reopening_tracking'
    assert recovery.step(lost,True,35)=='waiting_frames'
    assert opened==['page']

    live=dict(lost,state='tracking',head_tracking_problem=None)
    assert recovery.step(live,False,36)=='waiting_page'
    assert recovery.step(lost,False,37)=='waiting_frames'
    hidden=dict(lost,head_tracking_problem='hidden')
    assert recovery.step(hidden,False,60)=='waiting_frames'
    assert recovery.step(lost,False,62)=='waiting_frames'
    assert recovery.step(lost,False,77)=='reopening_tracking'
    assert opened==['page','page']


def test_loopback_quest_stream_preserves_clutch_edges_on_both_readers(tmp_path):
    from quest_world_stream_ab import replay

    pose = [1.,0.,0.,0.,0.,1.,0.,0.,0.,0.,1.,0.,0.,0.,0.,1.]
    frames = []
    for index,(left,right,tracked) in enumerate(((False,False,True),(True,True,True),
                                                (False,True,True),(False,False,False))):
        hands = {side:dict(matrix=pose,primary=pressed,secondary=False,trigger=.3,grip=.4)
                 for side,pressed in (('left',left),('right',right))}
        data = dict(space='local-floor',visible=tracked,head=pose if tracked else None,
                    hands=hands if tracked else {},frame=100+index,device_ms=5010.+index*15.,
                    room_id='a'*32,room_revision=0,generation=1)
        frames.append(dict(sequence=60+index,received_ns=(index+1)*15_000_000,frame=data))
    observed = replay(frames,False,tmp_path/'replayed')
    for arm,stats in observed['arms'].items():
        assert stats['frames']==4
        rows = [json.loads(line) for line in (tmp_path/'replayed'/f'{arm}.jsonl').read_text().splitlines()]
        assert [r['source_sequence'] for r in rows]==[60,61,62,63]
        assert rows[2]['hand']['l']['last_hand_change']=='start_button_released'
        assert rows[2]['hand']['r']['last_hand_change'] is None
        assert rows[3]['hand']['r']['last_hand_change']=='head_pose_lost'


def test_world_reader_can_stop_while_http_socket_is_being_opened(monkeypatch):
    reader = quest_world.WorldReader('80/offline_test')
    reader.running = True
    closed = []

    def request(*_):
        reader.stop()

    connection = SimpleNamespace(sock=None,request=request,close=lambda:closed.append(True))
    monkeypatch.setattr(quest_world.http.client,'HTTPConnection',lambda *a,**k:connection)
    reader._read()
    assert not reader.running
    assert reader.error is None
    assert closed


def test_click_prompt_requires_a_recent_visible_page(monkeypatch):
    monkeypatch.setattr(quest_world.time,'monotonic',lambda:24000.)
    hub=quest_world.FrameHub()
    hub.page_state='ended'
    hub.sequence=635341
    hub.last_page=497.
    assert hub.health()['state']=='waiting_page'
    assert '扣一下' not in quest_world.describe(hub.health())
    hub.last_page=23999.
    hub.presentation='boundary'
    assert '确认场地' in quest_world.describe(hub.health())
    hub.presentation='waiting_page'
    assert '扣一下' in quest_world.describe(hub.health())
    hub.page_state='retry_tracking'
    hub.page_detail='持续处于 3DoF，请选择「进入手柄追踪」'
    assert quest_world.describe(hub.health())==hub.page_detail
    hub.page_state='error'
    hub.page_detail='NotAllowedError'
    assert 'NotAllowedError' in quest_world.describe(hub.health())


def test_open_waits_through_slow_boot_failed_wake_and_guardian(monkeypatch):
    link=quest_world.QuestLink(['adb'],41300,'test')
    recovery=quest_world.PageRecovery(link,True)
    events=[]
    # The reverse port is restored during boot, before input is available.
    reverse=iter([True]+[False]*15)
    boots=iter([False,False]+[True]*15)
    awake=iter([False,False]+[True]*15)
    dialogs=iter(['boundary',None,None,None,None])
    monkeypatch.setattr(link,'repair',lambda _:next(reverse))
    monkeypatch.setattr(link,'android_ready',lambda:next(boots))
    monkeypatch.setattr(link,'awake',lambda:next(awake))
    monkeypatch.setattr(link,'foreground_panel',lambda:next(dialogs))
    def wake(desktop):
        assert desktop
        events.append('wake')
        if len(events)==1:raise RuntimeError('input unavailable')
    monkeypatch.setattr(link,'wake',wake)
    monkeypatch.setattr(link,'show',events.append)
    health=quest_world.FrameHub().health()
    assert recovery.step(health,False,0)=='booting'
    assert recovery.step(health,False,40)=='booting'
    with pytest.raises(RuntimeError,match='input unavailable'):
        recovery.step(health,False,42)
    assert recovery.step(health,False,44)=='waking'
    assert recovery.step(health,False,46)=='boundary'
    assert events==['wake','wake']
    for now in (48,50,56):
        assert recovery.step(health,False,now)=='waiting_page'
    assert events==['wake','wake','systemux://browser','apk://com.oculus.browser']
    health.update(page_age_s=.2,state='waiting')
    recovery.step(health,True,80)
    assert not recovery.pending
    health.update(state='tracking',connected=True)
    monkeypatch.setattr(link,'repair',lambda _:pytest.fail('live XR must be reused'))
    recovery.step(health,True,100)
    assert events==['wake','wake','systemux://browser','apk://com.oculus.browser']


def test_guardian_must_be_foreground_on_main_display(monkeypatch):
    link=quest_world.QuestLink(['adb'],41300,'test')
    def display(top,background):
        return ('Display #0 (activities from top to bottom):\n  topResumedActivity='+top+
                '\n  topResumedActivity='+background+'\nDisplay #2 (activities from top to bottom):\n')
    guardian='ActivityRecord{000 u0 com.oculus.guardian/.GuardianDialogActivity t123}'
    browser='ActivityRecord{222 u0 com.oculus.browser/.BrowserActivity t222}'
    outputs=iter([display(guardian,browser),display(browser,guardian)])
    monkeypatch.setattr(subprocess,'run',lambda *a,**k:subprocess.CompletedProcess([],0,stdout=next(outputs)))
    assert link.foreground_panel()=='boundary'
    assert link.foreground_panel() is None


@pytest.mark.parametrize('guardian_visible,expected', [(True, 'boundary'), (False, None)])
def test_visible_guardian_under_clear_overlay(monkeypatch,guardian_visible,expected):
    link=quest_world.QuestLink(['adb'],41300,'test')
    activities=(
        'Display #0 (activities from top to bottom):\n'
        '  topResumedActivity=ActivityRecord{aa u0 com.oculus.os.clearactivity/.ClearActivity t131}\n'
        f'  * Task{{bb #129 U=0 visible={str(guardian_visible).lower()} visibleRequested=true}}\n'
        '  topResumedActivity=ActivityRecord{cc u0 com.oculus.guardian/.GuardianDialogActivity t129}\n'
    )
    monkeypatch.setattr(subprocess,'run',lambda *a,**k:subprocess.CompletedProcess([],0,stdout=activities))
    assert link.foreground_panel()==expected


def test_only_focused_system_modal_can_block_browser(monkeypatch):
    link=quest_world.QuestLink(['adb'],41300,'test')
    wifi='com.oculus.panelapp.settings/.WifiModalActivity'
    account='com.oculus.firsttimenux/.ReloginActivity'
    shell='com.oculus.vrshell/com.oculus.panelapp.bloom.BloomActivity'
    for field,focused,expected in [('mFocusedApp=',wifi,'wifi_settings'),
                                   ('mFocusedApp=',account,'account_confirmation'),
                                   ('mFocusedApp=','com.oculus.vrshell/.FocusPlaceholderActivity','shell_placeholder'),
                                   ('mFocusedApp=',shell,None),
                                   ('ResumedActivity:',account,'account_confirmation')]:
        primary='Display #0 (activities from top to bottom):\n'
        if field=='mFocusedApp=':
            primary+=f'  topResumedActivity=ActivityRecord{{aa u0 {account} t23}}\n'
        primary+=f'  {field} ActivityRecord{{bb u0 {focused} t24}}\n'
        secondary=f'Display #2 (activities from top to bottom):\n  mFocusedApp=ActivityRecord{{cc u0 {wifi} t25}}\n'
        monkeypatch.setattr(subprocess,'run',lambda *a,**k:subprocess.CompletedProcess([],0,stdout=primary+secondary))
        assert link.foreground_panel()==expected


def test_modal_wait_reopens_page_after_dismissal(monkeypatch):
    link=quest_world.QuestLink(['adb'],41300,'test')
    recovery=quest_world.PageRecovery(link,True)
    recovery.need_wake=False
    monkeypatch.setattr(link,'repair',lambda _:False)
    monkeypatch.setattr(link,'android_ready',lambda:True)
    monkeypatch.setattr(link,'awake',lambda:True)
    panels=iter(['wifi_settings','wifi_settings','account_confirmation',None])
    monkeypatch.setattr(link,'foreground_panel',lambda:next(panels))
    opened=[]
    monkeypatch.setattr(link,'show',opened.append)
    hub=quest_world.FrameHub()
    for now,expected in [(0,'wifi_settings'),(2,'wifi_settings'),(4,'account_confirmation')]:
        hub.presentation=recovery.step(hub.health(),False,now)
        assert hub.health()['state']==expected
        assert quest_world.describe(hub.health())==quest_world.PANEL_HINTS[expected]
        assert not opened
    hub.presentation=recovery.step(hub.health(),False,6)
    assert opened==['systemux://browser'] and hub.health()['state']=='waiting_page'


@pytest.mark.parametrize('capabilities,expected',[
    ('INTERNET&PARTIAL_CONNECTIVITY','setup_wifi_partial'),
    ('INTERNET&CAPTIVE_PORTAL','setup_wifi_portal'),
    ('INTERNET&VALIDATED','setup_wifi_connected'),
])
def test_setup_wifi_checks_launcher_and_current_network(monkeypatch,capabilities,expected):
    wifi='com.oculus.panelapp.settings/.WifiModalActivity'
    main=(f'Display #0 (activities from top to bottom):\n  * Hist  #0: ActivityRecord{{ab u0 {wifi} t12}}\n'
          f'    launchedFromUid=10073 launchedFromPackage=com.oculus.firsttimenux userId=0\n'
          f'  mFocusedApp=ActivityRecord{{ab u0 {wifi} t12}}\n')
    networks=('Active default network: 102\n'
              'NetworkAgentInfo{network{99} ni{WIFI CONNECTED extra: } nc{Capabilities: INTERNET&CAPTIVE_PORTAL }\n'
              f'NetworkAgentInfo{{network{{102}} ni{{WIFI CONNECTED extra: }} nc{{Capabilities: {capabilities} }}\n')
    commands=[]
    def run(cmd,**kw):
        commands.append(cmd[-1])
        return subprocess.CompletedProcess(cmd,0,stdout=main if cmd[-1]=='activities' else networks)
    monkeypatch.setattr(subprocess,'run',run)
    link=quest_world.QuestLink(['adb'],41300,'test')
    assert link.foreground_panel()==expected and link.foreground_panel()==expected
    assert commands.count('connectivity')==1
    main=main.replace('ab u0','fe u0',1)
    assert link.foreground_panel()=='wifi_settings'


def test_idle_input_recovers_when_visible_page_heartbeats_stop(monkeypatch):
    link=quest_world.QuestLink(['adb'],41300,'test')
    recovery=quest_world.PageRecovery(link,True)
    recovery.need_wake=False
    monkeypatch.setattr(link,'repair',lambda _:False)
    monkeypatch.setattr(link,'android_ready',lambda:True)
    monkeypatch.setattr(link,'awake',lambda:True)
    monkeypatch.setattr(link,'foreground_panel',lambda:None)
    opened=[]
    monkeypatch.setattr(link,'show',opened.append)
    health=dict(quest_world.FrameHub().health(),page_age_s=.1)
    recovery.step(health,False,0)
    assert not recovery.pending and not opened
    health['page_age_s']=12.
    recovery.step(health,False,12)
    assert recovery.pending and opened==['systemux://browser']


def test_empty_shell_keeps_trying_without_claiming_page_visible(monkeypatch):
    link=quest_world.QuestLink(['adb'],41300,'test')
    recovery=quest_world.PageRecovery(link,True)
    recovery.need_wake=False
    monkeypatch.setattr(link,'repair',lambda _:False)
    monkeypatch.setattr(link,'android_ready',lambda:True)
    monkeypatch.setattr(link,'awake',lambda:True)
    monkeypatch.setattr(link,'foreground_panel',lambda:'shell_placeholder')
    opened=[]
    monkeypatch.setattr(link,'show',opened.append)
    hub=quest_world.FrameHub()
    for now in (0,8):
        hub.presentation=recovery.step(hub.health(),False,now)
        assert hub.health()['state']=='shell_no_page'
        assert '占位窗口' in quest_world.describe(hub.health())
    assert opened==['systemux://browser','apk://com.oculus.browser']
    hub.page_state='waiting'
    hub.last_page=quest_world.time.monotonic()
    assert hub.health()['state']=='waiting'


def test_active_system_boot_block_slow_retries_until_tracking_page_opens(monkeypatch):
    link=quest_world.QuestLink(['adb'],41300,'test')
    recovery=quest_world.PageRecovery(link,True)
    recovery.need_wake=False
    monkeypatch.setattr(link,'repair',lambda _:False)
    monkeypatch.setattr(link,'android_ready',lambda:True)
    monkeypatch.setattr(link,'awake',lambda:True)
    opened=[]
    monkeypatch.setattr(link,'show',opened.append)
    display=('Display #0 (activities from top to bottom):\n'
             '  topResumedActivity=ActivityRecord{aa u0 com.oculus.firsttimenux/.ReloginActivity t23}\n'
             '  mFocusedApp=ActivityRecord{bb u0 com.oculus.vrshell/.FocusPlaceholderActivity t24}\n')
    log=('100\n   99.500  123  456 W [SEO] SystemUXController: Launch is blocked because: '
         'device in blocking boot state. Caching launch for component com.oculus.browser/.Browser\n')
    monkeypatch.setattr(subprocess,'run',lambda cmd,**kw:subprocess.CompletedProcess(
        cmd,0,stdout=display if cmd[-1]=='activities' else log))
    hub=quest_world.FrameHub()
    for now in (0,2,8,28,30):
        hub.presentation=recovery.step(hub.health(),False,now)
        assert hub.health()['state']=='system_boot_blocked'
    assert opened==['systemux://browser','apk://com.oculus.browser']
    hub.last_page=quest_world.time.monotonic()
    hub.page_state='waiting'
    hub.presentation=recovery.step(hub.health(),False,32)
    assert hub.health()['state']=='waiting'
    assert len(opened)==2
    link.next_boot_probe=0.
    log=log.replace('100\n','150\n')
    assert link.foreground_panel()=='shell_placeholder'


def test_browser_launch_fallback_only_targets_quest_browser(monkeypatch):
    link=quest_world.QuestLink(['adb','-s','registered'],41300,'test')
    commands=[]
    def run(command,**kw):
        commands.append(command)
        return subprocess.CompletedProcess(command,0,stdout='',stderr='')
    monkeypatch.setattr(subprocess,'run',run)
    link.show()
    link.show('apk://com.oculus.browser')
    link.show('android')
    assert commands[0][-5:]==['-d','systemux://browser','--es','uri',link.url]
    assert commands[1][-5:]==['-d','apk://com.oculus.browser','--es','uri',link.url]
    assert commands[2][-4:]==['-p','com.oculus.browser','-d',link.url]


def test_cold_usb_can_start_before_device_authorization(monkeypatch):
    serial=json.loads((ROOT/'config/quest_wifi.json').read_text())['serial']
    monkeypatch.setattr(subprocess,'check_output',lambda *a,**k:f'List of devices attached\n{serial}\tunauthorized\n')
    monkeypatch.setattr(subprocess,'run',lambda *a,**k:pytest.fail('wrong transport'))
    assert quest_session.transport('auto',wait_for_usb=True)['QUEST_USB_SERIAL']==serial
    with pytest.raises(RuntimeError,match='unauthorized'):
        quest_session.transport('usb')
    monkeypatch.setattr(subprocess,'check_output',lambda *a,**k:'List of devices attached\n')
    monkeypatch.setattr(subprocess,'run',lambda *a,**k:subprocess.CompletedProcess([],2))
    assert quest_session.transport('auto',wait_for_usb=True)['QUEST_USB_SERIAL']==serial


def test_wait_renews_presentation_until_frames_arrive(monkeypatch):
    events=[]
    times=iter([0.,0.,8.1,16.2])
    def endpoint(_,action='health'):
        events.append(action)
        if events.count('health')==4:
            return dict(state='tracking',hands=['left','right'],sequence=3,frame_age_s=.01)
        return dict(state='waiting_page')
    monkeypatch.setattr(quest_world,'endpoint_request',endpoint)
    monkeypatch.setattr(quest_session.time,'monotonic',lambda:next(times))
    monkeypatch.setattr(quest_session.select,'select',lambda *_:([],[],[]))
    assert quest_session.wait_for_xr('test',None,lambda:False,0)
    assert events.count('present')==2


@pytest.mark.parametrize('codes,wait_for_all,finished',[
    ([0,None],True,False),([0,0],True,True),([1,None],True,True),
    ([None,None],False,False),([0,None],False,True)])
def test_timed_previews_can_finish_independently(codes,wait_for_all,finished):
    assert quest_session.workers_finished(codes,wait_for_all)==finished


def test_fault_survives_peer_exit_and_later_episode(tmp_path):
    from concurrent.futures import ThreadPoolExecutor
    from quest_interlock import latch_interlock,read_interlock
    from quest_episode import finalize
    assert quest_session.worker_interlock(tmp_path,{'can0':0,'can1':None},True) is None
    with ThreadPoolExecutor(2) as pool:
        winners=list(pool.map(lambda c:latch_interlock(tmp_path,c,'drive fault'),['can0','can1']))
    assert winners[0]==winners[1]==read_interlock(tmp_path)
    assert quest_session.worker_interlock(tmp_path,{'can0':-9,'can1':0},False)==winners[0]
    stamp=winners[0]['t_ns']
    for name,start,end,expected in [('before',1,stamp,False),('during',stamp-1,stamp+2,True),('next',stamp+3,stamp+6,True)]:
        episode=tmp_path/name
        episode.mkdir()
        assert ('motion_inhibited' in finalize(episode,start,end,['can0'])) is expected


@pytest.mark.parametrize('code,timed',[(-9,False),(1,True),(0,False)])
def test_unexpected_worker_exit_also_latches_session(tmp_path,code,timed):
    fault=quest_session.worker_interlock(tmp_path,{'can0':code,'can1':None},timed)
    assert fault['channel']=='can0' and fault['reason']==f'worker exited {code}'


def test_episode_offset_skips_prior_writes_and_preserves_new_frames(tmp_path):
    from quest_episode import rows
    path=tmp_path/'events.jsonl'
    prior='{"event":"旧记录"}\n'.encode()
    tail=b'{"event":"new"}\n{"event":"partial"'
    path.write_bytes(prior+tail)
    assert [e['event'] for e in rows(path,len(prior))]==['new']
    assert [e['event'] for e in rows(path,prior.index('旧'.encode())+1)]==['new']


def test_stop_is_serviced_while_waiting_for_user_activation(monkeypatch):
    class WaitingSocket:
        def recvfrom(self, _):
            return b'stop', 'reply'
        def sendto(self, data, addr):
            assert data == b'stopped before arm startup' and addr == 'reply'
    sock = WaitingSocket()
    monkeypatch.setattr(quest_world, 'endpoint_request', lambda _: dict(state='ended'))
    monkeypatch.setattr(quest_session.select, 'select', lambda *_: ([sock], [], []))
    assert not quest_session.wait_for_xr('test',sock,lambda: False,0)


def test_powered_start_waits_for_both_hands_before_starting_workers(monkeypatch):
    states=iter(dict(state='tracking',sequence=10,frame_age_s=.01,hands=hands)
                for hands in ([],['right'],['right','left']))
    monkeypatch.setattr(quest_world,'endpoint_request',lambda _:next(states))
    monkeypatch.setattr(quest_session.select,'select',lambda *_:([],[],[]))
    assert quest_session.wait_for_xr('test',None,lambda:False,0,need_hands=True)
    assert next(states,None) is None


@pytest.mark.parametrize('stop_at',['offline','before_worker_ready','boundary','tracking','resumed'])
def test_record_can_split_during_guardian_and_stop_after_tracking_recovers(tmp_path,monkeypatch,
                                                                          simulated_session_socket,stop_at):
    from io import BytesIO
    from PIL import Image
    import quest_camera_feed

    for name in ('data','.state','config'):
        (tmp_path/name).mkdir()
    state=tmp_path/'.state'
    monkeypatch.setattr(quest_session,'ROOT',tmp_path)
    monkeypatch.setattr(quest_session,'STATE',state)
    monkeypatch.setattr(quest_session,'CONTROL',state/'control')
    monkeypatch.setattr(quest_session.signal,'signal',lambda *_:None)
    monkeypatch.setattr(quest_session,'drive_problems',lambda _: {})
    can_connect=Event()
    attempts=[]

    def transport(_mode,*,motion_fd,stopping):
        attempts.append(motion_fd)
        if len(attempts)==1:raise OSError('simulated Wi-Fi reconnect failure')
        while not can_connect.is_set():
            if stopping.wait(.01):return {}
        return {'QUEST_USB_SERIAL':'test-headset'}

    monkeypatch.setattr(quest_session,'input_transport',transport)
    monkeypatch.setattr(quest_session,'QUEST_RETRY_S',.01)
    monkeypatch.setattr(quest_world,'ensure_input',lambda *_a,**_k:'123/test')

    configs=[dict(name=name,serial=name,width=8,height=8) for name in ('camera_a','camera_b','camera_c')]
    (tmp_path/'config/cameras.json').write_text(json.dumps(configs))
    (tmp_path/'config/held_sessions.json').write_text(json.dumps({'can0':'hold','can1':'hold'}))
    (tmp_path/'config/live_site.json').write_text('{}')
    out=BytesIO()
    Image.new('RGB',(8,8)).save(out,format='JPEG')
    jpeg=out.getvalue()
    monkeypatch.setattr(quest_camera_feed,'recorder_source',lambda *_, **_kw:lambda _:SimpleNamespace(count=2,close=lambda:None))

    def camera_frame(source):
        source.count+=1
        return source.count,quest_session.time.monotonic_ns(),jpeg

    monkeypatch.setattr(quest_camera_feed,'recording_frame',camera_frame)
    monkeypatch.setattr(quest_camera_feed,'capture_failure',lambda _:None)
    boundary=BoundaryReadiness('test')
    boundary.failure='simulated headset setting unavailable'
    boundary_started=[]
    from contextlib import contextmanager

    @contextmanager
    def boundary_session(_self):
        boundary_started.append(True)
        try:
            yield boundary
        finally:
            boundary_started.append(False)

    monkeypatch.setattr(QuestBoundary,'__init__',lambda _self,_env:None)
    monkeypatch.setattr(QuestBoundary,'session',boundary_session)
    stage='offline'

    def health(_endpoint,action='health'):
        return (dict(state='boundary') if stage in ('boundary','interrupted') else
                dict(state='tracking',hands=['left','right'],sequence=105,frame_age_s=.01))

    monkeypatch.setattr(quest_world,'endpoint_request',health)
    workers={}
    endpoints=set()

    def launch(command,*,env,**_kwargs):
        assert env['NERO_RECORD_WAIT_FOR_XR']=='1'
        endpoint=Path(env['NERO_RECORD_QUEST_ENDPOINT_FILE'])
        assert endpoint.is_relative_to(state) and not endpoint.exists()
        endpoints.add(endpoint)
        target=Path(command[command.index('--log-directory')+1])
        assert not (target.parent/'xr_motion_ready').exists()
        target.mkdir()
        worker=SimpleNamespace(returncode=None,last=0)

        def poll():
            stamp=quest_session.time.monotonic_ns()
            row=dict(event='feedback',host_monotonic_ns=stamp,measured_ns=stamp,gripper_width_m=.1)
            with (target/'events.jsonl').open('a') as stream:
                stream.write(json.dumps(row)+'\n')
                if stage in ('tracking','resumed'):
                    row=dict(event='quest_input',host_monotonic_ns=stamp,transforms=dict(head=[],l=[],r=[]))
                    stream.write(json.dumps(row)+'\n')
            worker.last+=1
            return worker.returncode

        worker.poll=poll
        worker.wait=lambda: worker.returncode
        def terminate():
            code=-quest_session.signal.SIGTERM if stop_at=='before_worker_ready' else 0
            worker.returncode=code

        worker.terminate=terminate
        workers[target.name]=worker
        return worker

    monkeypatch.setattr(quest_session.subprocess,'Popen',launch)
    command=b''
    interrupted_at=None
    images_at_interruption=0

    def select(sock,_writes,_errors,timeout):
        nonlocal command,stage,interrupted_at,images_at_interruption
        session=next((tmp_path/'data').iterdir())
        active=json.loads((state/'quest_active.json').read_text())
        assert active['phase']=='recording'
        image_log=session/active['episode']/'images.jsonl'
        image_count=len(image_log.read_text().splitlines())
        have_frames=image_count>=9
        if stage=='offline' and len(attempts)>=2 and have_frames:
            assert len(endpoints)==1 and not next(iter(endpoints)).exists()
            command=b'stop' if stop_at in ('offline','before_worker_ready') else b'next'
            return sock,[],[]
        if stage=='boundary' and boundary_started and have_frames:
            assert json.loads(next(iter(endpoints)).read_text())=={'endpoint':'123/test'}
            assert not (session/'xr_motion_ready').exists()
            assert not active.get('xr_ready_ns')
            command=b'stop' if stop_at=='boundary' else b'redo' if stop_at=='resumed' else b'next'
            return sock,[],[]
        if stage=='tracking' and (session/'xr_motion_ready').exists() and have_frames:
            if stop_at=='resumed':
                stage='interrupted'
                interrupted_at=quest_session.time.monotonic()
                images_at_interruption=image_count
            else:
                command=b'stop'
                return sock,[],[]
        elif stage=='interrupted' and quest_session.time.monotonic()-interrupted_at>=.15:
            assert active['episode']=='episode_0003'
            assert image_count>images_at_interruption
            stage='resumed'
        elif stage=='resumed':
            command=b'stop'
            return sock,[],[]
        quest_session.time.sleep(timeout)
        return [],[],[]

    def read_action(_, **_kw):
        nonlocal stage
        if command in (b'next',b'redo'):
            if stage=='offline':
                stage='boundary'
                can_connect.set()
            else:
                stage='tracking'
                boundary.failure=None
                boundary.set()
        return command,None

    monkeypatch.setattr(quest_session.select,'select',select)
    monkeypatch.setattr(quest_session,'read_action',read_action)
    args=SimpleNamespace(action='record',arms='both',preview=False,keep_quest_boundary=False,transport='auto',
                         headset_mode='desktop',profile='device',duration=3,commission_horizontal_mm=None,
                         commission_up_mm=None,rotation=True,posture_window_deg=0,site_clear=True)
    assert quest_session.run(args)==2  # Coverage incomplete is reported after files are saved.
    session=next((tmp_path/'data').iterdir())
    assert command==b'stop'
    saved=json.loads((session/'session.json').read_text())
    assert saved['stopped_before_ready']==(['can1','can0'] if stop_at=='before_worker_ready' else [])
    assert boundary_started==([] if stop_at in ('offline','before_worker_ready') else [True,False])
    assert not next(iter(endpoints)).exists()
    assert not list(session.rglob('endpoint.json'))
    episode_count={'offline':1,'before_worker_ready':1,'boundary':2,'tracking':3,'resumed':3}[stop_at]
    assert len(list(session.glob('episode_*')))==episode_count
    for number in range(1,episode_count+1):
        episode=session/f'episode_{number:04d}'
        assert not (episode/'commands.jsonl').read_text()
        manifest=json.loads((episode/'manifest.json').read_text())
        if stop_at=='resumed' and number==2:
            assert manifest['disposition']=='discarded'
            assert manifest['end_action']=='redo' and manifest['ended_by']=='terminal'
            assert manifest['replaced_by']=='episode_0003'
            assert (episode/'images.jsonl').stat().st_size>0
        assert all(stream in manifest['streams'] for stream in ('camera_a','camera_b','camera_c','can0/feedback','can1/feedback'))
        poses=manifest['quest_input_coverage']['can1']
        assert all(bool(details['pose_frames'])==(number==3) for details in poses.values())
        if stop_at=='resumed' and number==3:
            for details in poses.values():
                assert any(manifest['start_ns']<a<b<manifest['end_ns'] for a,b in details['gaps_ns'])


def test_recording_reader_waits_for_endpoint_without_blocking_and_can_stop(tmp_path,monkeypatch):
    from quest_episode import document

    endpoint=tmp_path/'endpoint.json'
    reader=quest_world.WorldReader(None,endpoint_file=endpoint)
    connected=Event()

    def read():
        assert (reader.port,reader.path)==(123,'/test/stream')
        connected.set()

    monkeypatch.setattr(reader,'_read',read)
    reader.run()
    try:
        assert reader.packet()[2]==0
        assert not connected.is_set()
        document(endpoint,{'endpoint':'123/test'})
        assert connected.wait(1)
    finally:
        reader.stop()
    assert not reader.thread.is_alive()

    pending=quest_world.WorldReader(None,endpoint_file=tmp_path/'never.json')
    pending.run()
    pending.stop()
    assert not pending.thread.is_alive()


def test_recording_stop_cancels_wifi_connection_probe(monkeypatch):
    from contextlib import nullcontext
    stopping=Event()
    killed=[]

    def kill():
        killed.append(True)

    worker=SimpleNamespace(poll=lambda:None,kill=kill,wait=lambda:-9)
    monkeypatch.setattr(quest_session.subprocess,'Popen',lambda *_a,**_k:nullcontext(worker))
    stopping.set()
    assert quest_session.connect_wifi(['wifi'],check=True,stopping=stopping) is None
    assert killed==[True]


def test_existing_input_is_reused_while_adb_is_reconnecting(monkeypatch):
    monkeypatch.setattr(quest_world,'read_registry',lambda:dict(serial='quest-test'))
    monkeypatch.setattr(quest_world,'service_health',lambda _:dict(source='quest-local-floor-v2'))
    monkeypatch.setattr(quest_session,'transport',lambda _:pytest.fail('must not restart ADB'))
    assert quest_session.input_transport('auto')==dict(QUEST_USB_SERIAL='quest-test',QUEST_IP='')
    with pytest.raises(RuntimeError,match='input-stop'):
        quest_session.input_transport('wifi')


def test_auto_reverifies_cached_wifi_before_guardian_start(monkeypatch):
    monkeypatch.setattr(quest_world,'read_registry',lambda:dict(serial='192.0.2.5:5555'))
    calls=[]
    def repaired(fd,*,allow_usb):
        calls.append((fd,allow_usb))
        return {'QUEST_IP':'192.0.2.4','QUEST_USB_SERIAL':''}
    monkeypatch.setattr(quest_session,'wireless_transport',repaired)
    assert quest_session.input_transport('auto',motion_fd=12)['QUEST_IP']=='192.0.2.4'
    assert quest_session.input_transport('wifi',motion_fd=12)['QUEST_IP']=='192.0.2.4'
    assert calls==[(12,True),(12,False)]


def test_auto_falls_back_only_to_verified_usb(monkeypatch):
    monkeypatch.setattr(subprocess,'run',lambda *a,**k:subprocess.CompletedProcess([],2))
    monkeypatch.setattr(quest_world,'read_registry',lambda:dict(serial='192.0.2.5:5555'))
    stopped=[]
    monkeypatch.setattr(quest_world,'stop_input',stopped.append)
    def missing(_):raise RuntimeError('unauthorized USB')
    monkeypatch.setattr(quest_session,'transport',missing)
    with pytest.raises(RuntimeError,match='无线连接未建立'):
        quest_session.wireless_transport(13,allow_usb=True)
    assert stopped==[]
    usb=dict(QUEST_USB_SERIAL='registered',QUEST_IP='')
    monkeypatch.setattr(quest_session,'transport',lambda mode:usb if mode=='usb' else pytest.fail(mode))
    assert quest_session.wireless_transport(13,allow_usb=True)==usb
    assert stopped==[13]


@pytest.mark.parametrize('applied',[True,False])
def test_cli_timeout_checks_device_before_retry(monkeypatch,applied):
    device=QuestBoundary({'QUEST_USB_SERIAL':'registered'})
    monkeypatch.setattr(device,'paused',lambda:applied)
    def slow(command,**kw):raise subprocess.TimeoutExpired(command,20)
    monkeypatch.setattr(subprocess,'run',slow)
    if applied:device.set_paused(True)
    else:
        with pytest.raises(BoundarySettingError,match='20 秒'):device.set_paused(True)


def test_setup_does_not_configure_boundary_until_both_hands_are_fresh(monkeypatch):
    ready = BoundaryReadiness('192.0.2.4:5555')
    packets = iter([
        dict(state='setup_wifi_partial'),
        dict(state='tracking', hands=['left'], sequence=2, frame_age_s=.01),
        dict(state='tracking', hands=['left', 'right'], sequence=3, frame_age_s=.01),
        dict(state='setup_wifi_connected'),
        dict(state='tracking', hands=['left', 'right'], sequence=5, frame_age_s=.01),
    ])
    seen = []

    def endpoint(_, action='health'):
        assert action == 'health'
        health = next(packets)
        seen.append(health)
        if len(seen) == 4:
            ready.set()
        return health

    def start_boundary():
        assert len(seen) == 3
        return ready

    monkeypatch.setattr(quest_world, 'endpoint_request', endpoint)
    monkeypatch.setattr(quest_session.select, 'select', lambda *_: ([], [], []))
    assert quest_session.wait_for_xr('test', None, lambda: False, 0, need_hands=True,
                                     start_boundary=start_boundary)
    assert len(seen) == 5


def test_guardian_dialog_is_handled_before_waiting_for_hands(monkeypatch):
    ready=BoundaryReadiness('192.0.2.4:5555')
    packets=iter([
        dict(state='boundary'),
        dict(state='tracking',hands=['left'],sequence=2,frame_age_s=.01),
        dict(state='tracking',hands=['left','right'],sequence=3,frame_age_s=.01),
    ])
    seen=[]

    def endpoint(_,action='health'):
        assert action=='health'
        health=next(packets)
        seen.append(health)
        if health.get('sequence')==2:ready.set()
        return health

    def start_boundary():
        assert seen==[dict(state='boundary')]
        return ready

    monkeypatch.setattr(quest_world,'endpoint_request',endpoint)
    monkeypatch.setattr(quest_session.select,'select',lambda *_:([],[],[]))
    assert quest_session.wait_for_xr('test',None,lambda:False,0,need_hands=True,
                                     start_boundary=start_boundary)
    assert len(seen)==3


def test_wireless_maintenance_rechecks_tracking_before_start(monkeypatch):
    samples = iter(['tracking', 'waiting_frames', 'tracking'])
    seen = []

    def health(*_):
        state = next(samples)
        seen.append(state)
        return dict(state=state, hands=['left','right'], sequence=len(seen), frame_age_s=.01)

    monkeypatch.setattr(quest_world, 'endpoint_request', health)
    monkeypatch.setattr(quest_session.select, 'select', lambda *_: ([], [], []))
    assert quest_session.wait_for_xr('test', None, lambda: False, 0, need_hands=True,
                                     prepare_tracking=lambda: seen.append('cleanup'))
    assert seen == ['tracking', 'cleanup', 'waiting_frames', 'tracking']


def test_pending_boundary_displays_link_error_and_continues_page_recovery(monkeypatch,capsys):
    ready=BoundaryReadiness('192.0.2.4:5555')
    refresh=[]
    times=iter([0.,0.,8.2])
    stopped=iter([False,False,True])
    def endpoint(_,action='health'):
        if action=='present':refresh.append(action)
        return dict(state='booting',link_error='无线头显未连接')
    monkeypatch.setattr(quest_world,'endpoint_request',endpoint)
    monkeypatch.setattr(quest_session.time,'monotonic',lambda:next(times))
    monkeypatch.setattr(quest_session.select,'select',lambda *_:([],[],[]))
    assert not quest_session.wait_for_xr('test',None,lambda:next(stopped),0,boundary_ready=ready)
    assert refresh==['present'] and '无线头显未连接' in capsys.readouterr().out


def test_persistent_setting_failure_ends_startup_with_reason(monkeypatch,tmp_path):
    import threading
    import quest_boundary
    device=QuestBoundary({'QUEST_USB_SERIAL':'registered'})
    device.restore_file=tmp_path/'restore'
    calls=[]
    published=threading.Event()
    class ObservedReadiness(BoundaryReadiness):
        def clear(self):
            super().clear()
            if self.failure:published.set()
    def fail():
        calls.append(None)
        raise BoundarySettingError('开关未生效')
    monkeypatch.setattr(device,'acquire',fail)
    monkeypatch.setattr(quest_boundary,'BoundaryReadiness',ObservedReadiness)
    monkeypatch.setattr(quest_boundary,'RETRY_SECONDS',.02)
    monkeypatch.setattr(quest_world,'endpoint_request',lambda _:dict(state='tracking',hands=['left','right']))
    with device.session() as ready:
        assert published.wait(2)
        assert len(calls)>=3
        with pytest.raises(RuntimeError,match='开关未生效'):
            quest_session.wait_for_xr('test',None,lambda:False,0,boundary_ready=ready)


def test_only_repair_or_remove_our_reverse(monkeypatch):
    link = quest_world.QuestLink(['adb','-s','test'],41300,'token')
    sent = []
    monkeypatch.setattr(subprocess,'run',lambda command,**_:sent.append(command))
    monkeypatch.setattr(link,'destination',lambda: None)
    assert link.repair()
    assert sent[-1][-3:] == ['--no-rebind','tcp:38762','tcp:41300']
    monkeypatch.setattr(link,'destination',lambda: 'tcp:41300')
    assert not link.repair()
    monkeypatch.setattr(link,'destination',lambda: 'tcp:41111')
    with pytest.raises(RuntimeError,match='another service'):
        link.repair()
    link.remove_if_owned(41300)
    assert len(sent)==1


def test_browser_reconnect_preserves_xr_and_real_end_requires_a_new_gesture():
    html=(ROOT/'scripts/quest_world.html').read_text()
    js=html.split('<script>')[1].split('</script>')[0]
    harness=r"""
const vm=require('vm'),assert=require('assert').strict;
    const sockets=[], dom={}, online=[], timers=new Map(), reports=[];
    let callbacks={},entered=0,ended=0,gen=0,raf,spaceReset,now=0;
const ui={addEventListener:(_,cb)=>dom.click=cb,focus(){}};
const doc={getElementById:id=>id==='start'?ui:{},addEventListener(){},visibilityState:'visible',
    createElement:()=>({getContext:()=>({makeXRCompatible:async()=>{},bindFramebuffer(){},clearColor(){},clear(){}})})};
const session={requestReferenceSpace:async()=>({addEventListener:(name,cb)=>{if(name==='reset')spaceReset=cb;}}),updateRenderState(){},
    addEventListener:(event,cb)=>(callbacks[event] || (callbacks[event]=[])).push(cb),visibilityState:'visible',inputSources:[],
    requestAnimationFrame:cb=>raf=cb,end:async()=>{ended++;for(const cb of callbacks.end)cb();}};
class WS{constructor(){this.readyState=1;this.bufferedAmount=0;sockets.push(this);}
    close(){this.readyState=3;if(this.onclose)this.onclose();}send(frame){online.push(JSON.parse(frame));}}
WS.OPEN=1;
const ctx={navigator:{xr:{requestSession:async()=>{entered++;callbacks={};return session;}}},document:doc,window:{addEventListener(){}},
    crypto:{getRandomValues:a=>a.fill(entered)},XRWebGLLayer:class{},WebSocket:WS,location:{href:'http://127.0.0.1:38762/test/'},URL,
        performance:{now:()=>++now},fetch:(_,options)=>{reports.push(JSON.parse(options.body));return Promise.resolve();},setInterval(){},
        setTimeout:cb=>{timers.set(++gen,cb);return gen;},clearTimeout:id=>timers.delete(id)};
vm.runInNewContext(SCRIPT,ctx);
(async()=>{
 await dom.click();assert.equal(entered,1);
 sockets[0].onmessage({data:'old'});raf(1,{getViewerPose:()=>null});
     assert.ok(online[0].ack_client_ms<online[0].callback_ms && online[0].callback_ms<online[0].send_ms);
 sockets[0].close();assert.equal(ended,0);assert.equal(timers.size,1);
 const cb=[...timers.values()][0];timers.clear();cb();
 raf(2,{getViewerPose:()=>null});assert.equal(online.length,1);
 sockets[1].onmessage({data:'fresh'});raf(3,{getViewerPose:()=>null});
 assert.equal(entered,1);assert.equal(online[1].ack,'fresh');assert.ok(online[1].generation>online[0].generation);
 assert.match(online[0].room_id,/^[a-f0-9]{32}$/);assert.equal(online[1].room_id,online[0].room_id);
 assert.equal(online[1].room_revision,0);assert.equal(online[1].change_reason,'transport_disconnect');
 callbacks.visibilitychange[0]();raf(4,{getViewerPose:()=>null});assert.equal(online[2].room_revision,0);
 assert.equal(online[2].change_reason,'visibility_change');assert.ok(online[2].generation>online[1].generation);
 spaceReset();raf(5,{getViewerPose:()=>null});assert.equal(online[3].room_revision,1);assert.equal(online[3].change_reason,'space_reset');
 await session.end();assert.equal(ui.disabled,false);assert.equal(timers.size,0);assert.equal(entered,1);
 await dom.click();sockets[2].onmessage({data:'next'});raf(6,{getViewerPose:()=>null});
 assert.notEqual(online[4].room_id,online[0].room_id);assert.equal(online[4].room_revision,0);
 const emulated={getViewerPose:()=>({emulatedPosition:true})};
 now+=11000;raf(7,emulated);
 assert.equal(ended,1);
 assert.equal(online[5].head_tracking_problem,'emulated_position');
 assert.equal(online[5].head,null);assert.equal(Object.keys(online[5].hands).length,0);
 assert.match(reports[reports.length-1].detail,/方向追踪/);
 now+=1500;raf(8,emulated);
 assert.equal(ended,2);assert.equal(ui.disabled,false);
 assert.equal(reports[reports.length-1].state,'retry_tracking');
 assert.match(reports[reports.length-1].detail,/3DoF.*进入手柄追踪/);
 assert.equal(online.length,6);

 await dom.click();sockets[3].onmessage({data:'retry'});
 const actual={getViewerPose:()=>({emulatedPosition:false,transform:{matrix:[1]}})};
 raf(9,actual);
 const room=online[online.length-1].room_id;
 now+=100;raf(10,emulated);now+=1000;raf(11,actual);
 assert.equal(ended,2);assert.equal(online[online.length-1].room_id,room);
 raf(12,emulated);
 session.visibilityState='visible-blurred';callbacks.visibilitychange[0]();
 now+=20000;raf(13,emulated);
 assert.equal(ended,2);
 session.visibilityState='visible';callbacks.visibilitychange[0]();
 raf(14,emulated);now+=11900;raf(15,emulated);
 assert.equal(ended,2);
 now+=200;raf(16,emulated);
 assert.equal(ended,3);assert.equal(reports[reports.length-1].state,'retry_tracking');
})().catch(e=>{console.error(e);process.exitCode=1;});
"""
    subprocess.run(['node','-e','const SCRIPT='+json.dumps(js)+';\n'+harness],check=True)


def test_browser_button_recovers_after_rejection_or_early_session_end():
    js=(ROOT/'scripts/quest_world.html').read_text().split('<script>')[1].split('</script>')[0]
    harness=r"""
const vm=require('vm'), assert=require('assert').strict;
let click,callbacks={},requests=0,resolveSpace,slowHint;
const reports=[], ui={focus(){},addEventListener:(_,fn)=>click=fn}, reload={};
const latest=()=>reports[reports.length-1];
const document={getElementById:id=>id==='start'?ui:id==='reload'?reload:{},
    visibilityState:'visible',addEventListener(){},createElement(){throw Error('continued aborted setup');}};
const session={addEventListener:(k,f)=>callbacks[k]=f,
    requestReferenceSpace:()=>new Promise(resolve=>resolveSpace=resolve)};
const ctx={document,window:{addEventListener(){}},navigator:{xr:{requestSession:()=>{
    if(++requests===1)return Promise.reject(new Error('user denied'));
    return Promise.resolve(session);}}},
    fetch:(_,opts)=>{reports.push(JSON.parse(opts.body));return Promise.resolve();},
    setTimeout:fn=>{slowHint=fn;return 1;},clearTimeout(){},setInterval(){}};
vm.runInNewContext(SCRIPT,ctx);
(async()=>{
    await click();assert.equal(ui.disabled,false);assert.equal(latest().state,'error');
    assert.match(latest().detail,/user denied/);
    const entering=click();await click();assert.equal(requests,2);assert.equal(ui.disabled,true);
    slowHint();assert.equal(reload.hidden,false);assert.equal(latest().state,'starting');
    callbacks.end();resolveSpace({});await entering;
    assert.equal(latest().state,'ended');assert.equal(ui.disabled,false);
})().catch(e=>{console.error(e);process.exitCode=1;});
"""
    subprocess.run(['node','-e','const SCRIPT='+json.dumps(js)+';\n'+harness],check=True)
