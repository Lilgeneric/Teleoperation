"""Quest / NERO session, episode control and offline replay."""
import argparse
from concurrent.futures import ThreadPoolExecutor
from contextlib import ExitStack
from datetime import datetime
import fcntl
import http.client
import json
import os
from pathlib import Path
import select
import secrets
import signal
import socket
import subprocess
import sys
import tempfile
from threading import Event
import time

from nero_faults import motion_inhibit_reason
from quest_episode import CHANNELS, document, finalize
from quest_interlock import latch_interlock,read_interlock

ROOT = Path(__file__).resolve().parents[1]
SCRIPTS = ROOT/'scripts'
STATE = ROOT/'.state'
CONTROL = STATE/'quest_session.sock'
READER = ROOT/'QuestArmTeleop/src/oculus_reader/scripts'
sys.path.insert(0, str(READER))
QUEST_RETRY_S = 5


def connect_wifi(command, *, check, stopping=None):
    if stopping is None:
        return subprocess.run(command,check=check,timeout=75)
    with subprocess.Popen(command,stdin=subprocess.DEVNULL) as worker:
        deadline=time.monotonic()+75
        while worker.poll() is None and time.monotonic()<deadline:
            if stopping.wait(.1):break
        if worker.poll() is None:
            worker.kill()
            if not stopping.is_set():raise subprocess.TimeoutExpired(command,75)
        result=subprocess.CompletedProcess(command,worker.wait())
    if stopping.is_set():return None
    if check:result.check_returncode()
    return result


def transport(mode, *, wait_for_usb=False, stopping=None):
    config = json.loads((ROOT/'config/quest_wifi.json').read_text())
    adb = str(SCRIPTS/'adb.sh')
    serial = config['serial']
    usb = {'QUEST_USB_SERIAL':serial, 'QUEST_IP':''}
    if mode == 'usb' and wait_for_usb:
        return usb  # The persistent receiver can start before Android enumerates.
    if mode != 'wifi':
        devices = subprocess.check_output([adb,'devices'], text=True, timeout=12).splitlines()
        if any(parts[0]==serial and (parts[1]=='device' or wait_for_usb)
               for line in devices if len(parts:=line.split())>=2):
            return usb
        if mode=='usb':
            raise RuntimeError('USB Quest missing or unauthorized')
    if stopping is not None and stopping.is_set():return {}
    wifi=connect_wifi([sys.executable, str(SCRIPTS/'connect_quest_wifi.py')],
                      check=mode=='wifi' or not wait_for_usb,stopping=stopping)
    if wifi is None:return {}
    if wifi.returncode:
        print('无线连接未建立，等待已登记的 Quest 通过 USB 上线。若头显提示 USB 调试，请在头显中确认。',flush=True)
        return usb
    return {'QUEST_IP':json.loads((ROOT/'config/quest_wifi.json').read_text())['ip']}

def input_transport(mode,motion_fd=None,*,stopping=None):
    from quest_world import read_registry,service_health,stop_input
    cancel_args={} if stopping is None else {'stopping':stopping}
    record=read_registry()
    if motion_fd is not None and (mode=='wifi' or (mode=='auto' and record.get('serial','').endswith(':5555'))):
        # The local HTTP receiver survives a headset reboot and DHCP changes.
        # Verify the physical peer before binding Guardian and XR to its address.
        return wireless_transport(motion_fd,allow_usb=mode=='auto',**cancel_args)
    health=service_health(record)
    if health.get('source')=='quest-local-floor-v2':
        serial=record['serial']
        wifi=serial.endswith(':5555')
        if motion_fd is not None and mode=='usb' and wifi:
            usb=transport('usb')
            if stopping is not None and stopping.is_set():return {}
            stop_input(motion_fd)
            return usb
        if motion_fd is not None and mode=='auto' and health.get('link_error'):
            env=transport('auto',wait_for_usb=True,**cancel_args)
            if stopping is not None and stopping.is_set():return {}
            if env.get('QUEST_IP'):stop_input(motion_fd)
            return env
        if mode not in ('auto','wifi' if wifi else 'usb'):
            raise RuntimeError('已有输入服务使用其他传输。切换前请先 input-stop。')
        return {'QUEST_IP':serial[:-5] if wifi else '', 'QUEST_USB_SERIAL':'' if wifi else serial}
    return transport(mode,wait_for_usb=True,**cancel_args)


def wireless_transport(motion_fd,ip=None,*,allow_usb=False,stopping=None):
    """Verify the LAN endpoint before replacing an idle receiver bound to USB or an old IP."""
    from quest_world import read_registry,stop_input
    command=[sys.executable,str(SCRIPTS/'connect_quest_wifi.py')]
    if ip:command+=['--ip',ip]
    result=connect_wifi(command,check=not allow_usb,stopping=stopping)
    if result is None:return {}
    if allow_usb and result.returncode:
        try:env=transport('usb')
        except RuntimeError as error:
            raise RuntimeError('已登记 Quest 的无线连接未建立。请将已联网的头显用 USB 接回，再启动遥操。') from error
        target=env['QUEST_USB_SERIAL']
        print('自动模式已选用通过授权的 Quest USB。当前会话请保留数据线。',flush=True)
    else:
        config=json.loads((ROOT/'config/quest_wifi.json').read_text())
        target=config['endpoint']
        env={'QUEST_IP':config['ip'],'QUEST_USB_SERIAL':''}
    record=read_registry()
    if stopping is not None and stopping.is_set():return {}
    if record and record['serial']!=target:
        stop_input(motion_fd)
    return env


def request_action(action,*,from_dashboard=False):
    name,_,session_token=action.partition('@')
    if name=='stop':
        active=active_session()
        if active.get('phase')=='finalizing' and (not session_token or session_token==active.get('run_id')):
            return '正在结束会话并保存，请等启动终端退出。'
    with tempfile.TemporaryDirectory(dir=STATE) as tmp, socket.socket(socket.AF_UNIX, socket.SOCK_DGRAM) as client:
        client.bind(str(Path(tmp)/('web' if from_dashboard else 'reply')))
        client.settimeout(3)
        try:
            client.sendto(action.encode(), str(CONTROL))
            reply = client.recv(1024).decode()
        except (FileNotFoundError, ConnectionRefusedError, TimeoutError) as error:
            active=active_session()
            if name=='stop' and not session_token:
                if not active:
                    return '当前没有运行中的 Quest 会话。'
                if active.get('phase')=='finalizing':
                    return '正在结束会话并保存，请等启动终端退出。'
            raise RuntimeError('Quest 会话没有回应。请在启动它的终端检查任务状态并结束会话。') from error
        if reply.startswith('error'):
            raise RuntimeError(reply)
        return reply


def active_session():
    try:
        record=json.loads((STATE/'quest_active.json').read_text())
    except (OSError, ValueError):
        return {}
    return record if isinstance(record,dict) else {}


def send(action):
    print(request_action(action))


def read_action(sock,*,run_id=None,episode=None):
    command,addr=sock.recvfrom(128)
    action,separator,token=command.partition(b'@')
    owner,_,episode_token=token.partition(b'@')
    error=None
    if separator and (not run_id or owner!=run_id.encode()):
        error=b'error: session changed'
    elif separator and action in (b'next',b'redo') and (not episode or episode_token!=episode.encode()):
        error=b'error: episode changed'
    if error:
        if addr:
            try:sock.sendto(error,addr)
            except FileNotFoundError:pass
        return b'',None
    return action,addr

def workers_finished(codes,wait_for_all):
    if any(code not in (None,0) for code in codes):
        return True
    if wait_for_all:
        return all(code is not None for code in codes)
    return any(code is not None for code in codes)

def worker_interlock(session,codes,timed):
    fault=read_interlock(session)
    if fault is not None:return fault
    for channel,code in codes.items():
        if code is not None and (code!=0 or not timed):
            return latch_interlock(session,channel,f'worker exited {code}')
    return None


def drive_problems(channels, show=False):
    from nero_drive_check import check_channel
    with ThreadPoolExecutor(max_workers=len(channels)) as pool:
        results=pool.map(check_channel,channels,[show]*len(channels))
        return {c:error for c,error in zip(channels,results) if error}


def report_site_motion_inhibits(channels):
    config=json.loads((ROOT/'config/live_site.json').read_text())
    inhibited=False
    for channel in channels:
        reason=motion_inhibit_reason(config,channel)
        if reason:
            print(f'{channel}  现场运动已暂停。{reason}',flush=True)
            inhibited=True
    return inhibited


def report_drive_recovery(problems):
    targets=[(channel,problem.recovery_joint) for channel,problem in problems.items()
             if problem.recovery_joint is not None]
    if not targets:
        return
    print('若采集或遥操仍在运行，请先执行 ./scripts/quest_session.sh stop。',flush=True)
    print('确认故障臂及夹爪已失能、解除接触、线缆无拉紧、机械臂稳固承托且人员退出后，单次执行：',flush=True)
    for channel,joint in targets:
        print(f'  ./scripts/quest_session.sh clear-collision --arm {channel} --joint {joint} --supported',flush=True)
    print('执行 ./scripts/quest_session.sh drives 回读驱动和现场运动暂停状态。',flush=True)


def wait_for_xr(endpoint,sock,stopping,duration,need_hands=False,boundary_ready=None,
                start_boundary=None,prepare_tracking=None,recording_stop=None,run_id=None):
    from quest_world import INPUT_GAP_S,describe,endpoint_request

    def request(action):
        try:
            return endpoint_request(endpoint,action) if action!='health' else endpoint_request(endpoint)
        except (OSError,ValueError,RuntimeError,http.client.HTTPException):
            if recording_stop is None:
                raise
            return {}

    start=time.monotonic()
    xr_start=start if boundary_ready is None else None
    last_notice=-10.
    next_present=start+8
    last_state=None
    while not stopping():
        health=request('health')
        state=health.get('state')
        pending_boundary=boundary_ready is not None and not boundary_ready.is_set()
        if pending_boundary and boundary_ready.failure and recording_stop is None:
            raise RuntimeError(boundary_ready.failure)
        age=health.get('frame_age_s')
        tracking_ready = (not health.get('link_error') and state == 'tracking' and
                          (not need_hands or set(health.get('hands',())) == {'left', 'right'}) and
                          (recording_stop is None or (age is not None and 0 <= age <= INPUT_GAP_S)))
        # A confirmed Guardian dialog can suspend XR before the first usable frame.
        if start_boundary is not None and not pending_boundary and (
                tracking_ready or (state == 'boundary' and not health.get('link_error'))):
            boundary_ready = start_boundary()
            start_boundary = None
            pending_boundary = True
            xr_start = None
            start = time.monotonic()
        if tracking_ready and not pending_boundary:
            if prepare_tracking is not None:
                prepare_tracking()
                prepare_tracking = None
                continue  # Recheck freshness after maintenance on the headset.
            print(describe(health),flush=True)
            return True
        now=time.monotonic()
        if now>=next_present and state!='tracking':
            request('present')
            next_present=now+8
        boundary_detail=(boundary_ready.failure or boundary_ready.detail) if pending_boundary else None
        status_key=(state,health.get('head_tracking_problem'),health.get('link_error'),boundary_detail)
        if status_key!=last_state or now-last_notice>=8:
            missing_hands=state=='tracking' and need_hands and set(health.get('hands',()))!={'left','right'}
            tip='，请松键并将两个手柄放入头显视野。' if missing_hands and not health.get('link_error') else ''
            detail=describe(health)+tip
            if pending_boundary:
                if state=='boundary' and not health.get('link_error'):
                    detail='头显正在显示系统边界窗口'
                detail+='。'+boundary_detail
            prefix='录像继续，等待手柄追踪。' if recording_stop is not None else '等待头显，机械臂尚未接手。'
            print(prefix+detail,flush=True)
            last_state,last_notice=status_key,now
        if recording_stop is not None:
            recording_stop.wait(.25)
            continue
        if pending_boundary:
            if duration and now-start>=max(30,duration):
                raise RuntimeError('等待 Quest 开发者边界回读超时。'+boundary_ready.detail)
        else:
            if xr_start is None:xr_start=now
            if duration and now-xr_start>=duration:
                raise RuntimeError('等待 Quest 房间位姿超时。'+describe(health))
        if select.select([sock],[],[],.25)[0]:
            cmd,addr=read_action(sock,run_id=run_id)
            if addr:
                try:sock.sendto(b'stopped before arm startup' if cmd==b'stop' else b'error: waiting for Quest',addr)
                except FileNotFoundError:pass
            if cmd==b'stop':return False
    return False


def prepare_wireless_tracking(ip):
    from quest_world import QuestLink

    link = QuestLink([str(SCRIPTS/'adb.sh'),'-s',ip+':5555'],0,'')
    try:
        if link.stop_background_wifi_scans():
            print('已关闭后台反复扫描 Wi-Fi 的 Quest 设置面板。',flush=True)
    except (OSError,RuntimeError,ValueError,subprocess.SubprocessError) as error:
        print(f'Quest 无线扫描检查未完成，继续检查追踪。{error}',flush=True)


def prepare_recording_xr(args,motion_fd,endpoint_file,stopping,boundary_scope,*,motion_available):
    from quest_boundary import QuestBoundary
    from quest_world import ensure_input

    last_error=None
    while not stopping.is_set():
        try:
            env=input_transport(args.transport,motion_fd=motion_fd,stopping=stopping)
            if stopping.is_set():return False
            endpoint=ensure_input(env,args.headset_mode,stopping=stopping)
            break
        except (OSError,ValueError,RuntimeError,subprocess.SubprocessError,http.client.HTTPException) as error:
            message=str(error)
            if message!=last_error:
                print(f'录像继续，Quest 连接将重试。{message}',flush=True)
                last_error=message
            stopping.wait(QUEST_RETRY_S)
    if stopping.is_set() or endpoint is None:return False

    # Publish the verified receiver before waiting for poses or Guardian.
    document(endpoint_file,dict(endpoint=endpoint))
    if not motion_available:return False
    start_boundary=None
    if not args.keep_quest_boundary:
        def start_boundary():
            return boundary_scope.enter_context(QuestBoundary(env).session())
    wifi_ip=env.get('QUEST_IP')
    prepare_tracking=(lambda: prepare_wireless_tracking(wifi_ip)) if wifi_ip else None
    return wait_for_xr(endpoint,None,stopping.is_set,0,need_hands=True,start_boundary=start_boundary,
                       prepare_tracking=prepare_tracking,recording_stop=stopping)


def run(args):
    from quest_camera_feed import capture_failure,recorder_source,recording_frame
    if (STATE/'stop_live').exists():
        raise RuntimeError('operator stop flag is set')
    selected = list(CHANNELS) if args.arms == 'both' else [args.arms]
    record = args.action == 'record'
    capture_baseline = getattr(args, 'capture_baseline', False)
    env = dict(os.environ)
    outputs = []
    coverage_ok = True
    stop = False

    def signal_stop(*unused):
        nonlocal stop
        stop = True

    # Ctrl+Z must finish the same HOLD/save sequence as Ctrl+C. Suspending
    # only this process leaves the independently launched workers and lock alive.
    for sig in (signal.SIGINT, signal.SIGTERM, signal.SIGTSTP):
        signal.signal(sig, signal_stop)
    with ExitStack() as scope:
        lock = scope.enter_context((STATE/'single_arm_executor.motion.lock').open('a'))
        try:
            fcntl.flock(lock, fcntl.LOCK_EX|fcntl.LOCK_NB)
        except BlockingIOError as error:
            active=active_session()
            if active.get('phase')=='finalizing':
                message='上一次 Quest 会话正在保存，请等启动终端退出后再运行。'
            elif active:
                message='已有 Quest 会话。先运行 ./scripts/quest_session.sh stop，等启动终端退出。'
            else:
                message='机械臂控制已由其他程序占用。请先结束该程序后再启动。'
            raise RuntimeError(message) from error
        # Children share this open-file description and each take their own channel lock.
        env['NERO_SESSION_LOCK_FD'] = str(lock.fileno())
        env['NERO_SESSION_PARENT'] = str(os.getpid())
        sock = scope.enter_context(socket.socket(socket.AF_UNIX,socket.SOCK_DGRAM))
        CONTROL.unlink(missing_ok=True)
        sock.bind(str(CONTROL))
        scope.callback(CONTROL.unlink, missing_ok=True)
        active_file=STATE/'quest_active.json'
        run_id=os.environ.get('QUEST_DASHBOARD_RUN_ID') or secrets.token_hex(12)
        active=dict(run_id=run_id,action=args.action,preview=args.preview,
                    selected=selected,phase='waiting_xr',started_ns=time.monotonic_ns())
        def phase(name,**extra):
            active.update(phase=name,**extra)
            document(active_file,active)
        phase('waiting_xr' if args.action=='teleop' else 'starting')
        scope.callback(active_file.unlink, missing_ok=True)
        if not args.preview and report_site_motion_inhibits(selected):
            print('本次未启动运动会话。仅需观测时请重新运行并加 --preview。',flush=True)
            return 3
        problems={} if args.preview else drive_problems(selected)
        def report_problems():
            print('运动启动预检未通过。'+'；'.join(f'{c} {problem.reason}' for c,problem in problems.items())+
                  '。可用 ./scripts/quest_session.sh drives 查看两臂状态。',flush=True)
            report_drive_recovery(problems)
        if problems:
            report_problems()
            print('本次未启动运动会话。仅需观测时请重新运行并加 --preview。',flush=True)
            return 3
        dashboard_port=None
        if getattr(args,'dashboard',False):
            from quest_dashboard import ensure_dashboard
            dashboard_port=ensure_dashboard(open_browser='QUEST_DASHBOARD_PORT' not in env,stopping=lambda:stop)
        if stop:return 0
        xr_setup=None
        if record:
            from quest_record_buttons import EpisodeButtons
            from quest_world import WorldReader

            # The shared receiver URL contains a token. Keep the handoff in
            # a private runtime directory, outside the saved recording.
            runtime=Path(scope.enter_context(tempfile.TemporaryDirectory(prefix='quest-xr-',dir=STATE)))
            endpoint_file=runtime/'endpoint.json'
            env['NERO_RECORD_QUEST_ENDPOINT_FILE']=str(endpoint_file)
            record_reader=WorldReader(None,endpoint_file=endpoint_file)
            shortcuts=EpisodeButtons(record_reader)
            record_reader.packet_sink=shortcuts.sample
            boundary_scope=scope.enter_context(ExitStack())
            xr_stop=Event()
            xr_pool=scope.enter_context(ThreadPoolExecutor(max_workers=1))
            scope.callback(xr_stop.set)
        elif args.action=='teleop':
            from quest_boundary import QuestBoundary
            from quest_world import ensure_input
            env.update(input_transport(args.transport,motion_fd=lock.fileno()))
            endpoint=ensure_input(env,args.headset_mode)
            env['QUEST_WORLD_ENDPOINT']=endpoint
            start_boundary = None
            if not args.keep_quest_boundary:
                def start_boundary():
                    return scope.enter_context(QuestBoundary(env).session())
            wifi_ip = env.get('QUEST_IP')
            prepare_tracking=(lambda: prepare_wireless_tracking(wifi_ip)) if wifi_ip else None
            if not problems and not wait_for_xr(endpoint,sock,lambda:stop,args.duration,need_hands=capture_baseline or not args.preview,
                                                start_boundary=start_boundary,prepare_tracking=prepare_tracking,run_id=run_id):
                return 0
        if stop:
            return 0
        session = Path(tempfile.mkdtemp(prefix=datetime.now().strftime('quest_%Y%m%d_%H%M%S_'), dir=ROOT/'data'))
        print('SESSION',session, flush=True)
        if capture_baseline:
            document(session/'smoothness_capture.json',dict(schema=1, preview=args.preview, selected=selected,
                     quest_frames=str(Path(selected[0])/'quest_frames.jsonl'), created_ns=time.monotonic_ns()))
        phase('starting',session=session.name)
        configs = json.loads((ROOT/'config/cameras.json').read_text())
        sources = {}
        last_seq = {}
        if record:
            make_source=recorder_source(scope,ROOT,dashboard_port=dashboard_port)
            for config in configs:
                for attempt in range(3):
                    source = make_source(config)
                    deadline = time.monotonic()+8
                    while not stop and source.count<2 and capture_failure(source) is None and time.monotonic()<deadline:
                        if select.select([sock],[],[],.02)[0]:
                            cmd,addr=read_action(sock,run_id=run_id)
                            if cmd==b'stop':
                                stop=True
                            if addr:
                                try:
                                    sock.sendto(b'stopping before arm startup' if stop else b'error: cameras starting',addr)
                                except FileNotFoundError:
                                    pass
                    if source.count>=2:
                        break
                    print(f"{config['name']} startup {attempt+1}: frames={source.count}, capture={capture_failure(source)}",flush=True)
                    source.close()
                    time.sleep(.4)
                    if stop:
                        return 1
                else:
                    raise RuntimeError('no camera frames after 3 starts: '+config['device'])
                if attempt:
                    print(f"{config['name']} 相机重试成功，已收到 {source.count} 帧。",flush=True)
                scope.callback(source.close)
                sources[config['name']] = source
                last_seq[config['name']] = source.count
        workers = []
        held_path = ROOT/'config/held_sessions.json'
        held = json.loads(held_path.read_text()) if held_path.exists() else {}
        channels = CHANNELS if record else selected
        managed=args.action in ('teleop','record')
        env['NERO_KEEP_OBSERVING']='1' if managed else '0'
        env['NERO_RECORD_WAIT_FOR_XR']='1' if record else '0'
        interlock=None
        episode = None
        index_log = None
        count = 0
        pool = scope.enter_context(ThreadPoolExecutor(max_workers=1))

        event_offsets={}
        def rotate(action=None,source=None):
            nonlocal episode, index_log, count,event_offsets
            # A serialized event's timestamp precedes its disk write. Snapshot
            # before choosing the boundary; keep using timestamps for inclusion.
            offsets={}
            for channel in channels:
                try:offsets[channel]=(session/channel/'events.jsonl').stat().st_size
                except FileNotFoundError:offsets[channel]=0
            stamp=time.monotonic_ns()
            if episode is not None:
                index_log.close()
                next_name=f'episode_{count+1:04d}'
                recording_end=dict(disposition='discarded' if action=='redo' else 'kept',
                                   ended_by=source, end_action=action)
                if action=='redo':recording_end['replaced_by']=next_name
                outputs.append(pool.submit(finalize,episode,begin[0],stamp,selected,event_offsets,
                                           recording_end=recording_end))
                active['last_episode_action']=dict(action=action,source=source,previous=episode.name,current=next_name)
            event_offsets=offsets
            count += 1
            episode = session/f'episode_{count:04d}'
            episode.mkdir()
            index_log = (episode/'images.jsonl').open('w', buffering=1)
            begin[0] = stamp
            phase('recording',episode=episode.name,number=count,episode_ns=stamp,
                  images={c['name']:0 for c in configs},skipped_frames=0)
            document(episode/'window.json',dict(start_ns=stamp,selected=selected,preview=args.preview))
            print('EPISODE',episode,flush=True)

        begin = [time.monotonic_ns()]
        try:
            if not problems and not args.preview and args.action!='enable':
                # XR and camera startup can take seconds. Check both peers again
                # before either receives an execution-capable worker.
                problems=drive_problems(selected)
                if problems:report_problems()
            if problems:
                for c,problem in problems.items():interlock=latch_interlock(session,c,problem.reason)
                phase(active['phase'],motion_inhibited=interlock)
                print('本场运动输出已锁定，仅继续观测。用 stop 结束，排除报警后重新启动。',flush=True)
            certify_clearance = getattr(args,'certified_adjacent_clearance',False)
            for c in channels:
                command = [sys.executable,'-u',str(SCRIPTS/'nero_safe_teleop.py'),
                           '--channel',c,'--hand','left' if c=='can1' else 'right',
                           '--duration',str(0 if record else args.duration),'--profile',args.profile,
                           '--clutch','button','--translation-gain','1','--headset-mode','worn',
                           '--log-directory',str(session/c)]
                if args.commission_horizontal_mm:
                    if c in selected:
                        command+=['--commission-horizontal-mm',str(args.commission_horizontal_mm)]
                else:
                    command+=['--gripper','--gripper-max-width-mm','100','--gripper-open-mm','100']
                if args.profile=='baseline':
                    command += ['--workspace-mm','300' if c=='can1' else '100','--orientation-range-deg','0',
                                '--tcp-speed-mm-s','50','--tcp-accel-mm-s2','100','--joint-speed-deg-s','10',
                                '--joint-accel-deg-s2','30','--controller-speed-percent','10']
                if args.action=='enable':
                    command.append('--hold-only')
                if args.commission_up_mm and c in selected:
                    command+=['--commission-up-mm',str(args.commission_up_mm)]
                if args.rotation:
                    command.append('--rotation')
                preview_offset = getattr(args,'right_preview_submit_ms',0.) if c=='can0' else 0.
                preview_spacing = getattr(args,'right_preview_min_submit_ms',0.) if c=='can0' else 0.
                right_phase = getattr(args,'right_submit_phase',False) and c=='can0' and c in selected
                if (capture_baseline or preview_offset or preview_spacing) and c in selected:
                    command.append('--timing-audit')
                    if capture_baseline and c == selected[0]:
                        command.append('--capture-quest-frames')
                if preview_offset:
                    command+=['--preview-submit-offset-ms',str(preview_offset)]
                if preview_spacing:
                    command+=['--preview-min-submit-ms',str(preview_spacing)]
                if right_phase:
                    command.append('--right-submit-phase')
                if certify_clearance and c in selected:
                    command.append('--certified-adjacent-clearance')
                if args.posture_window_deg:
                    command+=['--posture-window-deg',str(args.posture_window_deg)]
                if c not in selected:
                    command.append('--monitor-only')
                elif getattr(args,'follow_radius_mm',None) is not None:
                    command+=['--follow-radius-mm',str(args.follow_radius_mm)]
                if c in selected and not args.preview and not problems:
                    latest = STATE/(c+'.hold')
                    proof = latest.read_text().strip() if latest.exists() else held.get(c)
                    if not proof:
                        raise RuntimeError(f'{c} 缺少本机 HOLD 记录，请先完成现场验收并配置保持记录。')
                    command += ['--enable-on-start','--execute','--resume-hold',proof]
                    if args.site_clear:
                        command.append('--site-clear')
                workers.append((c,subprocess.Popen(command,env=env,pass_fds=(lock.fileno(),),start_new_session=True)))
            if record:
                rotate()
                scope.callback(record_reader.stop)
                record_reader.run()
                if interlock:
                    print('已开始故障观测录像，本场无实机示教指令。Quest 连接和追踪在后台准备。',flush=True)
                else:
                    print('已开始录制，Quest 连接和追踪在后台准备。',flush=True)
                xr_setup=xr_pool.submit(prepare_recording_xr,args,lock.fileno(),endpoint_file,xr_stop,
                                        boundary_scope,motion_available=not problems)
            else:
                phase('running')
            next_progress=time.monotonic()+1
            deadline=time.monotonic()+args.duration if args.duration else None
            # Each timed preview closes its logs on its own deadline.
            wait_for_all=args.action=='enable' or (args.preview and args.duration>0)
            while not stop:
                if (STATE/'stop_live').exists():
                    break
                if record and deadline is not None and time.monotonic()>=deadline:
                    break
                codes={c:w.poll() for c,w in workers}
                if managed and interlock is None:
                    interlock=worker_interlock(session,codes,deadline is not None)
                    if interlock is not None:
                        phase(active['phase'],motion_inhibited=interlock)
                        print(f"运动已锁定：{interlock['channel']} {interlock['reason']}。会话继续只读观测；"
                              "用 stop 或 Ctrl+C 结束，采集中可用 next 换条。",flush=True)
                if interlock:
                    if deadline is not None and time.monotonic()>=deadline:break
                elif workers_finished(codes.values(),wait_for_all):
                    break
                if xr_setup is not None and xr_setup.done():
                    try:
                        ready=xr_setup.result()
                    except Exception as error:
                        phase(active['phase'],xr_setup_error=str(error))
                        print(f'录像继续，Quest 准备未完成。{error}',flush=True)
                        ready=False
                    if ready and not stop and not (STATE/'stop_live').exists():
                        if not args.preview and interlock is None:
                            (session/'xr_motion_ready').touch()
                        phase(active['phase'],xr_ready_ns=time.monotonic_ns())
                    xr_setup=None
                for cfg in configs if record else []:
                    name = cfg['name']
                    src = sources[name]
                    frame=recording_frame(src)
                    if frame is None:
                        # Preserve the same motion interlock as an interrupted
                        # recording, but keep the remaining streams and controls.
                        if interlock is None:
                            latch_interlock(session,name,'相机中断或超过 1 秒未收到新帧')
                        continue
                    seq,stamp,jpeg = frame
                    if seq == last_seq[name] or stamp < begin[0]:
                        continue
                    path = Path('images')/name/f'{seq:08}.jpg'
                    (episode/path).parent.mkdir(parents=True,exist_ok=True)
                    (episode/path).write_bytes(jpeg)
                    row = dict(event='image',camera=name,serial=cfg['serial'],t_ns=stamp,image_path=str(path),
                               sequence=seq,skipped=seq-last_seq[name]-1,width=cfg['width'],height=cfg['height'])
                    index_log.write(json.dumps(row)+'\n')
                    last_seq[name]=seq
                    active['images'][name]+=1
                    active['skipped_frames']+=max(0,row['skipped'])
                if record and time.monotonic()>=next_progress:
                    document(active_file,active)
                    next_progress=time.monotonic()+1
                if select.select([sock],[],[],.008)[0]:
                    cmd,addr=read_action(sock,run_id=run_id,episode=episode.name if episode else None)
                    if cmd==b'stop':
                        stop=True
                        reply='stopping; active arms will HOLD'
                    elif cmd in (b'next',b'redo') and record:
                        rotate(cmd.decode(),'dashboard' if addr and str(addr).endswith('/web') else 'terminal')
                        reply=str(episode)
                    else:
                        reply='error: next or redo requires record'
                    if addr:
                        try:
                            sock.sendto(reply.encode(),addr)
                        except FileNotFoundError:
                            pass
                if record and not stop:
                    shortcut=shortcuts.pending(begin[0])
                    if shortcut:
                        print('Quest：'+('保存本条，开始下一条' if shortcut=='next' else '标记本条为已重录，开始新条目'),flush=True)
                        rotate(shortcut,'quest')
                # This executor has one worker. Retire completed jobs without
                # polling every historical episode on each control iteration.
                while outputs and outputs[0].done():
                    result=outputs.pop(0).result()
                    coverage_ok=coverage_ok and (result.get('disposition')=='discarded' or result['streams_overlap'])
        finally:
            end = time.monotonic_ns()
            if record:
                xr_stop.set()
            phase('finalizing')
            (session/'stop').touch()
            terminating=set()
            for c,w in workers:
                if w.poll() is None:
                    terminating.add(c)
                    w.terminate()
            stopped_before_ready=[]
            for c,w in workers:
                w.wait()
                path=session/c/'manifest.json'
                # A stop can arrive while a worker is still importing, before
                # it has installed its SIGTERM handler or begun control.
                if stop and c in terminating and w.returncode==-signal.SIGTERM and not path.exists():
                    stopped_before_ready.append(c)
                if path.exists() and json.loads(path.read_text()).get('final_hold_joints_rad') is not None:
                    dest=STATE/(c+'.hold')
                    tmp=dest.with_suffix('.tmp')
                    tmp.write_text(str(path.parent)+'\n')
                    tmp.replace(dest)
            if episode is not None:
                index_log.close()
                outputs.append(pool.submit(finalize,episode,begin[0],end,selected,event_offsets))
            results=[f.result() for f in outputs]
            document(session/'session.json',dict(selected=selected, profile=args.profile, preview=args.preview,
                      channels={c:w.returncode for c,w in workers}, episodes=count, end_ns=end,
                      stopped_before_ready=stopped_before_ready,
                      certified_adjacent_clearance=getattr(args,'certified_adjacent_clearance',False),
                      motion_inhibited=read_interlock(session)))
        if read_interlock(session):
            print('会话已结束，运动锁定原因已保存至',session/'motion_inhibited.json',flush=True)
            return 3
        failures = []
        for channel,worker in workers:
            if worker.returncode and channel not in stopped_before_ready:
                path = session/channel/'manifest.json'
                record = json.loads(path.read_text()) if path.is_file() else {}
                failures.append(f"{channel} exited {worker.returncode}: {record.get('error') or 'worker interrupted'} ({path})")
        if failures:
            raise RuntimeError('\n'.join(failures))
        return 2 if record and not args.preview and not (coverage_ok and all(
            r.get('disposition')=='discarded' or r['streams_overlap'] for r in results)) else 0


def main():
    p=argparse.ArgumentParser(description=__doc__)
    subs=p.add_subparsers(dest='action',required=True)
    for name in ('teleop','record','enable'):
        sub=subs.add_parser(name)
        sub.add_argument('--arms',choices=[*CHANNELS,'both'],default='can1')
        sub.add_argument('--transport',choices=['auto','usb','wifi'],default='auto')
        sub.add_argument('--headset-mode',choices=['worn','desktop'],default='desktop')
        if name!='enable':
            sub.add_argument('--keep-quest-boundary',action='store_true',help='沿用头显当前边界设置')
            sub.add_argument('--no-dashboard',dest='dashboard',action='store_false',help='不自动启动本机监视工作台')
            sub.add_argument('--capture-baseline',action='store_true',help='保存原始 Quest 帧及双臂控制阶段时间戳')
            sub.add_argument('--certified-adjacent-clearance',action='store_true',
                             help='启动时验证相邻连杆的全范围间隙')
            sub.add_argument('--follow-radius-mm',type=int,choices=range(5,76),metavar='5..75',
                             help='可选，限制 TCP 和模型连杆相对本场起点的偏移')
        else:
            sub.set_defaults(dashboard=False)
        sub.add_argument('--profile',choices=['baseline','device'],default='device')
        sub.add_argument('--site-clear',action='store_true',help='intended paths clear of objects and other arm, empty grippers')
        sub.add_argument('--preview',action='store_true',help='no enable or motion')
        field_test=sub.add_mutually_exclusive_group()
        field_test.add_argument('--commission-up-mm',type=int,choices=[5,30])
        if name=='teleop':
            submit_timing=sub.add_mutually_exclusive_group()
            submit_timing.add_argument('--right-preview-submit-ms',type=float,default=0.,
                                       help='右臂零运动预演的提交相位，毫秒')
            submit_timing.add_argument('--right-preview-min-submit-ms',type=float,default=0.,
                                       help='右臂零运动预演中同次接手的最小候选间隔，毫秒')
            submit_timing.add_argument('--right-submit-phase',action='store_true',
                                       help='显式开启右臂 10 ms 提交相位')
            field_test.add_argument('--commission-horizontal-mm',type=int,choices=[5],
                                    help='水平验向测试，4 mm 目标半径，5 mm 实测边界，关闭夹爪跟随')
        else:
            sub.set_defaults(commission_horizontal_mm=None)
        sub.add_argument('--rotation',action='store_true')
        sub.add_argument('--posture-window-deg',type=int,choices=range(180),metavar='0..179',default=0,
                         help='本场起点的单关节偏移窗口，0 使用设备和模型关节范围')
        sub.add_argument('--duration',type=int,choices=range(601),metavar='0..600',default=0)
    for name in ('next','redo','stop','input-stop','input-status','input-start'):
        subs.add_parser(name)
    boundary=subs.add_parser('boundary',help='查看或恢复已登记 Quest 的开发者边界开关')
    boundary.add_argument('operation',choices=['status','restore'])
    boundary.add_argument('--transport',choices=['auto','usb','wifi'],default='auto')
    wifi=subs.add_parser('wifi',help='连接已登记的无线 Quest 并准备头显输入')
    wifi.add_argument('--ip',help='路由器分配给头显的新 IPv4，可选')
    subs.add_parser('drives',help='被动检查双臂驱动和现场运动暂停状态')
    clear=subs.add_parser('clear-collision',help='已承托且解除接触后，清除一个失能关节的碰撞锁存')
    clear.add_argument('--arm',choices=CHANNELS,required=True)
    clear.add_argument('--joint',type=int,choices=range(1,8),required=True)
    clear.add_argument('--supported',action='store_true',required=True,help='已稳固承托、解除接触、人员离开工作区')
    input_cmd=subs.add_parser('input',help='keep only Quest input active across previews and recordings')
    input_cmd.add_argument('--transport',choices=['auto','usb','wifi'],default='auto')
    calibration=subs.add_parser('calibrate')
    calibration.add_argument('--transport',choices=['auto','usb','wifi'],default='auto')
    heading=subs.add_parser('align',help='仅用 Quest 标定面向立柱的前方，供两臂共用')
    heading.add_argument('--transport',choices=['auto','usb','wifi'],default='auto')
    replay=subs.add_parser('replay')
    replay.add_argument('episode',type=Path)
    replay.add_argument('--output',type=Path)
    dashboard=subs.add_parser('dashboard',help='本机三路相机与采集工作台')
    dashboard.add_argument('--port',type=int,default=8765)
    args=p.parse_args()
    if args.action=='dashboard':
        from quest_dashboard import serve
        return serve(args.port)
    if args.action in ('next','redo','stop'):
        return send(args.action)
    if args.action=='drives':
        problems=drive_problems(list(CHANNELS),show=True)
        report_drive_recovery(problems)
        inhibited=report_site_motion_inhibits(CHANNELS)
        return 3 if problems or inhibited else 0
    if args.action=='clear-collision':
        from nero_drive_check import clear_collision
        return clear_collision(args.arm,args.joint)
    if args.action=='boundary':
        from quest_boundary import QuestBoundary
        device=QuestBoundary(transport(args.transport))
        if args.operation=='status':
            print('Quest 开发者边界：'+('已暂停' if device.paused() else '已开启'))
        else:
            with (STATE/'single_arm_executor.motion.lock').open('a') as lock:
                try:fcntl.flock(lock,fcntl.LOCK_EX|fcntl.LOCK_NB)
                except BlockingIOError:raise RuntimeError('请先停止当前遥操或标定，再恢复边界')
                device.restore(force=True)
        return 0
    if args.action=='input-stop':
        from quest_world import stop_input
        return stop_input()
    if args.action=='input-status':
        from quest_world import describe,read_registry,service_health
        record=read_registry()
        link=record.get('serial','')
        prefix=(('Wi-Fi '+link) if link.endswith(':5555') else 'USB '+link) if link else ''
        print((prefix+'  ' if prefix else '')+describe(service_health(record)))
        return 0
    if args.action=='wifi':
        from quest_world import describe,endpoint_request,ensure_input,read_registry
        with (STATE/'single_arm_executor.motion.lock').open('a') as lock:
            try:fcntl.flock(lock,fcntl.LOCK_EX|fcntl.LOCK_NB)
            except BlockingIOError:raise RuntimeError('请先用 stop 结束遥操或采集，再切换无线连接')
            mode=read_registry().get('headset_mode','desktop')
            env=wireless_transport(lock.fileno(),args.ip)
            endpoint=ensure_input(env,mode)
            print('Wi-Fi '+env['QUEST_IP']+'  '+describe(endpoint_request(endpoint)),flush=True)
        return 0
    if args.action=='input-start':
        from quest_world import describe,endpoint_request,ensure_input
        with (STATE/'single_arm_executor.motion.lock').open('a') as lock:
            try:fcntl.flock(lock,fcntl.LOCK_EX|fcntl.LOCK_NB)
            except BlockingIOError:fd=None
            else:fd=lock.fileno()
            print(describe(endpoint_request(ensure_input(input_transport('auto',motion_fd=fd)))))
        return 0
    if args.action=='input':
        from quest_world import input_only
        return input_only(args.transport)
    if args.action=='calibrate':
        from quest_calibrate import calibrate
        return calibrate(args.transport)
    if args.action=='align':
        from quest_heading import calibrate_heading
        return calibrate_heading(args.transport)
    if args.action=='replay':
        from quest_replay import replay
        return replay(args.episode.resolve(), args.output)
    if args.commission_horizontal_mm and (args.rotation or args.profile!='device'):
        p.error('水平验向使用 device 平移模式')
    preview_offset = getattr(args,'right_preview_submit_ms',0.)
    preview_spacing = getattr(args,'right_preview_min_submit_ms',0.)
    if not (0<=preview_offset<20 and 0<=preview_spacing<20) or ((preview_offset or preview_spacing) and (
            not args.preview or args.profile!='device' or args.arms not in ('can0','both')
            or args.commission_up_mm or args.commission_horizontal_mm)):
        p.error('右臂提交节拍参数需要普通 device --preview，且小于 20 ms')
    if getattr(args,'right_submit_phase',False) and (args.profile!='device' or args.arms not in ('can0','both')
            or args.commission_up_mm or args.commission_horizontal_mm):
        p.error('右臂 10 ms 提交相位需要启用右臂的普通 device 跟随')
    if getattr(args,'certified_adjacent_clearance',False) and (args.profile!='device'
            or args.commission_up_mm or args.commission_horizontal_mm):
        p.error('--certified-adjacent-clearance 需要普通 device 跟随')
    if getattr(args,'capture_baseline',False) and (args.profile!='device' or not args.rotation
                                                   or args.commission_up_mm or args.commission_horizontal_mm):
        p.error('--capture-baseline 需要 device + --rotation，使用普通跟随模式')
    if args.profile=='device' and not args.preview and not args.site_clear:
        p.error('use --site-clear after checking intended movements and empty grippers')
    if args.posture_window_deg and args.profile!='device':p.error('posture window requires device profile')
    if getattr(args,'follow_radius_mm',None) is not None and (
            args.profile!='device' or args.commission_up_mm or args.commission_horizontal_mm):
        p.error('--follow-radius-mm 需要普通 device 跟随')
    return run(args)


if __name__ == '__main__':
    try:
        raise SystemExit(main())
    except KeyboardInterrupt:
        raise SystemExit(0)
    except (OSError, RuntimeError, subprocess.SubprocessError) as error:
        sys.exit(str(error))
