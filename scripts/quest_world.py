"""Receive local-floor grip poses from Quest Browser over a loopback-only ADB reverse."""
from collections import deque
from contextlib import ExitStack, contextmanager
from datetime import datetime
import fcntl
import http.client
import json
import math
import os
from pathlib import Path
import re
import secrets
import signal
import socket
import subprocess
import sys
import threading
import time

ROOT = Path(__file__).resolve().parents[1]
PORT = 38762

PANEL_HINTS = {
    'boundary': 'Quest 正在显示系统边界窗口，请戴上头显按提示确认场地，完成后会自动打开追踪页',
    'wifi_settings': 'Quest 的 Wi-Fi 设置窗口在前台。请按头显提示完成联网，回到主界面后会自动打开追踪页',
    'setup_wifi': 'Quest 系统向导的 Wi-Fi 页在前台。请在头显上连接工作站所在的 Wi-Fi，然后看系统是否显示下一步',
    'setup_wifi_connected': 'Quest 已加入 Wi-Fi。Horizon OS 系统向导仍在前台，追踪页尚未显示',
    'setup_wifi_partial': 'Quest 已加入 Wi-Fi（系统标记为部分连通）。Horizon OS 系统向导仍在前台，追踪页尚未显示',
    'setup_wifi_portal': 'Quest 系统将当前 Wi-Fi 标记为需要网页认证，追踪页在等待系统向导退出',
    'account_confirmation': 'Quest 的设备确认界面在前台。若头显只见 Wi-Fi 列表且无法退出，请通过电脑检查 Meta Quest 官方 USB 系统更新。系统界面退出后会自动打开追踪页',
    'system_boot_blocked': 'Horizon OS 阻止了浏览器启动。若头显只见 Wi-Fi 列表且无法退出，请通过电脑检查 Meta Quest 官方 USB 系统更新。系统界面退出后会自动打开追踪页',
}
ACCOUNT_ACTIVITY = 'com.oculus.firsttimenux/.ReloginActivity'
QUEST_SETTINGS = 'com.oculus.panelapp.settings'
INPUT_GAP_S = .10
MAX_TRANSPORT_RECOVERY_S = .30
PACED_RECOVERY_FRAMES = 2
MAX_RECOVERY_BACKLOG_S = .035


def matrix(values):
    import numpy as np
    m = np.asarray(values,dtype=float)
    if m.shape != (16,) or not np.isfinite(m).all():
        raise ValueError('invalid XR matrix')
    m = m.reshape(4,4).T
    r = m[:3,:3]
    if (not np.allclose(m[3],[0,0,0,1],atol=.001) or not np.allclose(r.T@r,np.eye(3),atol=.002)
            or abs(np.linalg.det(r)-1)>.003):
        raise ValueError('invalid XR rigid transform')
    return m


def room_identity(frame):
    if 'room_id' not in frame and 'room_revision' not in frame:
        return None
    room, revision = frame.get('room_id'), frame.get('room_revision')
    if not isinstance(room,str) or not re.fullmatch(r'[0-9a-f]{32}',room) or type(revision) is not int or revision<0:
        raise ValueError('invalid XR room identity')
    return room,revision


def heading_identity(frame):
    room = room_identity(frame)
    epoch = frame.get('heading_epoch')
    if room and isinstance(epoch,str) and re.fullmatch(r'[0-9a-f]{32}',epoch):
        return (*room,epoch)
    return None


class HeadingContinuity:
    """Identify one continuously observed local-floor space for all arm workers."""
    MAX_HEAD_GAP_S = .50
    MAX_TRANSLATION_M = .16
    MIN_ROTATION_TRACE = 1 + 2*math.cos(math.radians(30))

    def __init__(self):
        self.room = self.epoch = self.head = None
        self.stamp = self.device_ms = None
        self.reason = None

    def update(self,room,head,stamp,device_ms):
        import numpy as np
        reason = None
        if room != self.room:
            reason = 'new_reference_space'
            self.head = None
        elif head is not None and self.head is not None:
            if (stamp-self.stamp > self.MAX_HEAD_GAP_S or
                    not 0 < device_ms-self.device_ms <= self.MAX_HEAD_GAP_S*1000):
                reason = 'head_tracking_gap'
            elif (np.linalg.norm(head[:3,3]-self.head[:3,3]) > self.MAX_TRANSLATION_M or
                    np.sum(head[:3,:3]*self.head[:3,:3]) < self.MIN_ROTATION_TRACE):
                reason = 'head_pose_discontinuity'
        if reason:
            self.epoch = secrets.token_hex(16) if room else None
            self.reason = reason
        self.room = room
        if head is not None:
            self.head = head
            self.stamp,self.device_ms = stamp,device_ms
        return self.epoch


def decode(frame):
    if frame['space']!='local-floor' or type(frame['visible']) is not bool:
        raise ValueError('invalid reference space or visibility')
    poses,buttons = {},{}
    if frame['visible'] and frame['head'] is not None:
        poses['head'] = matrix(frame['head'])
        for side,(key,primary,stop) in {'left':('l','X','Y'),'right':('r','A','B')}.items():
            if side not in frame['hands']:
                continue
            hand = frame['hands'][side]
            if any(type(hand[k]) is not bool for k in ('primary','secondary')):
                raise ValueError('invalid buttons')
            if not all(isinstance(hand[k],(float,int)) and 0<=hand[k]<=1 for k in ('trigger','grip')):
                raise ValueError('invalid analogue input')
            poses[key] = matrix(hand['matrix'])
            buttons.update({primary:hand['primary'],stop:hand['secondary'],side+'Trig':(hand['trigger'],),side+'Grip':(hand['grip'],)})
    return poses,buttons


def head_tracking_problem(frame):
    if frame.get('transport_ack_valid') is False:
        return 'transport_ack'
    if not frame['visible']:
        return 'hidden'
    if frame['head'] is None:
        return 'emulated_position' if frame.get('head_tracking_problem')=='emulated_position' else 'no_pose'
    return None


class FrameHub:
    def __init__(self):
        self.condition=threading.Condition()
        self.history=deque(maxlen=180)
        self.sequence=0
        self.stopped=threading.Event()
        self.last_frame = self.last_page = 0.
        self.page_state = 'opening'
        self.page_detail = ''
        self.presentation = 'waiting_page'
        self.visible = False
        self.hands = []
        self.has_head = False
        self.head_problem = None
        self.hand_tracking = False
        self.room = None
        self.connections = 0
        self.stream_subscribers = 0
        self.connected = False
        self.link_error = ''
        self.continuity = HeadingContinuity()

    def health(self):
        now=time.monotonic()
        with self.condition:
            age=now-self.last_frame if self.last_frame else None
            fresh=self.connected and age is not None and age<.3
            page_age=now-self.last_page if self.last_page else None
            state = ('tracking' if self.visible and self.has_head else 'hidden_or_no_head') if fresh else self.page_state
            if self.presentation in PANEL_HINTS and not (fresh and state=='tracking'):state=self.presentation
            elif not fresh:
                if self.connected:state='waiting_frames'
                elif page_age is None or page_age>8:state=self.presentation
                elif state=='tracking':state='reconnecting'
            return dict(source='quest-local-floor-v2',sequence=self.sequence,state=state,
                        frame_age_s=age,page_age_s=page_age,page_detail=self.page_detail,
                        hands=self.hands if fresh else [],connected=self.connected,
                        connections=self.connections,link_error=self.link_error,
                        room_identified=fresh and self.room is not None,
                        head_tracking_problem=self.head_problem if fresh else None,
                        hand_tracking=fresh and self.hand_tracking,
                        heading_continuity=True,heading_epoch=self.continuity.epoch,
                        heading_epoch_reason=self.continuity.reason)

    def publish(self,data,head_pose=None):
        room=room_identity(data)
        with self.condition:
            self.sequence+=1
            self.last_frame=time.monotonic()
            epoch=self.continuity.update(room,head_pose,self.last_frame,data.get('device_ms'))
            self.visible=data['visible']
            self.has_head=data['head'] is not None
            self.head_problem=head_tracking_problem(data)
            self.hand_tracking=self.head_problem is None and data.get('hand_tracking') is True
            self.room=room
            self.hands=list(data['hands'])
            data=dict(data,connection_epoch=self.connections,heading_epoch=epoch,
                      heading_epoch_reason=self.continuity.reason)
            line=json.dumps([self.sequence,time.monotonic(),data],separators=(',',':')).encode()+b'\n'
            self.history.append((self.sequence,line))
            self.condition.notify_all()


class QuestLink:
    def __init__(self,adb,port,token):
        self.adb, self.port = adb,port
        self.url=f'http://127.0.0.1:{PORT}/{token}/?v=boot-4'
        self.wireless=len(adb)>=3 and adb[2].endswith(':5555')
        self.next_connect=0.
        self.next_network_probe=0.
        self.setup_network_state='setup_wifi'
        self.next_boot_probe=0.
        self.browser_boot_blocked=False

    def verify_wireless(self,reconnect=False):
        if not self.wireless:return
        expected=json.loads((ROOT/'config/quest_wifi.json').read_text())['serial']
        def identity():
            return subprocess.run(self.adb+['shell','getprop','ro.serialno'],capture_output=True,text=True,timeout=4)
        probe=identity()
        if probe.returncode and reconnect and time.monotonic()>=self.next_connect:
            self.next_connect=time.monotonic()+6
            subprocess.run([self.adb[0],'connect',self.adb[2]],capture_output=True,timeout=5)
            probe=identity()
        if probe.returncode:
            raise RuntimeError(f'无线 Quest {self.adb[2]} 未连接，正在等待局域网恢复')
        if probe.stdout.strip()!=expected:
            raise RuntimeError('无线地址已指向其他设备，请用 USB 接回已登记的 Quest 以更新地址')

    def destination(self):
        rows=subprocess.check_output(self.adb+['reverse','--list'],text=True,stderr=subprocess.PIPE,timeout=5)
        return next((r.split()[-1] for r in rows.splitlines() if r.split()[-2:-1]==[f'tcp:{PORT}']),None)

    def repair(self,previous=None):
        self.verify_wireless(reconnect=True)
        current=self.destination()
        if current==f'tcp:{self.port}':return False
        if current is not None:
            if previous is None or current!=f'tcp:{previous}':
                raise RuntimeError(f'Quest tcp:{PORT} mapped to another service ({current})')
            self.remove_if_owned(previous)
        subprocess.run(self.adb+['reverse','--no-rebind',f'tcp:{PORT}',f'tcp:{self.port}'],check=True,timeout=5)
        return True

    def remove_if_owned(self,port):
        self.verify_wireless()
        if self.destination()==f'tcp:{port}':
            subprocess.run(self.adb+['reverse','--remove',f'tcp:{PORT}'],check=True,timeout=5)

    def show(self,route='systemux://browser'):
        if route=='android':
            target=['-p','com.oculus.browser','-d',self.url]
        else:
            target=['-n','com.oculus.vrshell/.MainActivity','-d',route,'--es','uri',self.url]
        result=subprocess.run(self.adb+['shell','am','start','-a','android.intent.action.VIEW',*target],
                              capture_output=True,text=True,timeout=10)
        output=result.stdout+result.stderr
        if result.returncode or 'Error' in output or 'Exception' in output:
            raise RuntimeError('Quest Browser failed to open the tracking page')

    def android_ready(self):
        result=subprocess.run(self.adb+['shell','getprop sys.boot_completed; service check input; service check activity'],
                              capture_output=True,text=True,check=True,timeout=6)
        lines=set(result.stdout.splitlines())
        return {'1','Service input: found','Service activity: found'}<=lines

    def awake(self):
        result=subprocess.run(self.adb+['shell','dumpsys','power'],capture_output=True,text=True,check=True,timeout=6)
        return bool(re.search(r'\bmWakefulness=(Awake|Dreaming)\b',result.stdout))

    def setup_wifi_state(self):
        now=time.monotonic()
        if now<self.next_network_probe:return self.setup_network_state
        self.next_network_probe=now+6.
        self.setup_network_state='setup_wifi'
        try:
            result=subprocess.run(self.adb+['shell','dumpsys','connectivity'],
                                  capture_output=True,text=True,timeout=4,check=True)
        except (OSError,subprocess.SubprocessError):
            return self.setup_network_state
        # Capability history can mention a previous network. Use only the
        # active default network's current Wi-Fi agent.
        active=re.search(r'^\s*Active default network:\s*(\d+)\s*$',result.stdout,re.MULTILINE)
        if active:
            for line in result.stdout.splitlines():
                if 'NetworkAgentInfo{network{'+active[1]+'}' not in line or 'ni{WIFI CONNECTED' not in line:continue
                caps=re.search(r'\bCapabilities:\s*([A-Z0-9_&]+)',line)
                flags=set(caps[1].split('&')) if caps else set()
                if 'CAPTIVE_PORTAL' in flags:self.setup_network_state='setup_wifi_portal'
                elif 'PARTIAL_CONNECTIVITY' in flags:self.setup_network_state='setup_wifi_partial'
                else:self.setup_network_state='setup_wifi_connected'
                break
        return self.setup_network_state

    def recent_browser_boot_block(self):
        now=time.monotonic()
        if now<self.next_boot_probe:return self.browser_boot_blocked
        self.next_boot_probe=now+6.
        self.browser_boot_blocked=False
        # Read only recent launch denials, without returning full headset logs.
        command=("date +%s; logcat -d -v epoch -t 8000 | "
                 "grep -F 'SystemUXController: Launch is blocked because: device in blocking boot state.' | "
                 "grep -E 'com\\.oculus\\.(browser/|vrshell/com\\.oculus\\.vrshell\\.MainActivity)' | tail -n 1")
        try:
            result=subprocess.run(self.adb+['shell',command],capture_output=True,text=True,
                                  errors='replace',timeout=4,check=True)
        except (OSError,subprocess.SubprocessError):
            return False
        elapsed=re.match(r'^(\d+)\s+([0-9]+\.[0-9]+)\s',result.stdout)
        if elapsed:
            age=int(elapsed[1])+1-float(elapsed[2])
            self.browser_boot_blocked=0<=age<=40
        return self.browser_boot_blocked

    def foreground_panel(self):
        # Several Quest panels can all be resumed. Match the foreground activity
        # on the main display, not a Guardian activity elsewhere in task history.
        result=subprocess.run(self.adb+['shell','dumpsys','activity','activities'],
                              capture_output=True,text=True,check=True,timeout=6)
        main=result.stdout.partition('Display #0 (activities from top to bottom):')[2].split('Display #',1)[0]
        for field in ('mFocusedApp=', 'topResumedActivity=', 'ResumedActivity:'):
            match=re.search(r'^\s*'+field+r'\s*ActivityRecord\{([^\n}]+)',main,re.MULTILINE)
            if match:break
        if not match:return None
        activity=match[1].split()
        component=next((word for word in activity if '/' in word),'')
        if component.startswith('com.oculus.guardian/'):return 'boundary'
        if component=='com.oculus.os.clearactivity/.ClearActivity':
            # The clear overlay can own focus while the Guardian panel below it is visible.
            visible_tasks = set(re.findall(
                r'^\s*\* Task\{[^\n]*#(\d+)\b[^\n]*\bvisible=true\b', main, re.MULTILINE))
            guardian_tasks = re.findall(
                r'^\s*topResumedActivity=ActivityRecord\{[^\n]*\bcom\.oculus\.guardian/\S+ t(\d+)\b',
                main, re.MULTILINE)
            if visible_tasks.intersection(guardian_tasks):return 'boundary'
        if component=='com.oculus.panelapp.settings/.WifiModalActivity':
            records=re.split(r'^\s*\* Hist\s+#\d+: ActivityRecord\{',main,flags=re.MULTILINE)
            current=next((r for r in records[1:] if r.startswith(activity[0]+' ')),'')
            launcher=re.search(r'^\s*launchedFromUid=\d+\s+launchedFromPackage=(\S+)',current,re.MULTILINE)
            if launcher and launcher[1]=='com.oculus.firsttimenux':
                return self.setup_wifi_state()
            return 'wifi_settings'
        if component==ACCOUNT_ACTIVITY:return 'account_confirmation'
        if component.startswith('com.oculus.vrshell/'):
            # The platform can focus a shell panel even while the setup flow owns presentation.
            resumed=re.findall(r'^\s*topResumedActivity=ActivityRecord\{([^\n}]+)',main,re.MULTILINE)
            if any(ACCOUNT_ACTIVITY in row.split() for row in resumed) and self.recent_browser_boot_block():
                return 'system_boot_blocked'
        if component=='com.oculus.vrshell/.FocusPlaceholderActivity':return 'shell_placeholder'
        return None

    def stop_background_wifi_scans(self):
        """Close the Settings panel only if it is still scanning in the background."""
        if not self.wireless:
            return False
        self.verify_wireless()

        def shell(*command):
            return subprocess.run(self.adb+['shell',*command], capture_output=True, text=True,
                                  check=True, timeout=3).stdout

        # pidof returns 1 when the panel is already closed. Propagate ADB
        # errors instead of silently treating a lost connection as success.
        pid = subprocess.run(self.adb+['shell','pidof',QUEST_SETTINGS], capture_output=True,
                             text=True, timeout=3)
        if pid.returncode == 1 and not (pid.stdout.strip() or pid.stderr.strip()):
            return False
        pid.check_returncode()
        if not pid.stdout.strip():
            return False
        scan_log = shell("date '+%Y-%m-%dT%H:%M:%S'; dumpsys wifiscanner")
        now, _, history = scan_log.partition('\n')
        try:
            now = datetime.fromisoformat(now.strip())
        except ValueError:
            return False
        recent = []
        for stamp in re.findall(r'^([\dT:.\-]+) - start scan: .*\bpackage '
                                +re.escape(QUEST_SETTINGS)+r'\s*$', history, re.MULTILINE):
            age = (now-datetime.fromisoformat(stamp)).total_seconds()
            if -1 < age <= 30:
                recent.append(age)
        # A pair of requests in one scan burst is normal when the panel opens.
        if len(recent) < 2 or max(recent)-min(recent) < 5:
            return False

        activities = shell('dumpsys','activity','activities')
        main = activities.partition('Display #0 (activities from top to bottom):')[2].split('Display #',1)[0]
        focus = re.search(r'^\s*mFocusedApp=ActivityRecord\{([^\n}]+)', main, re.MULTILINE)
        if not focus or not any(word.startswith('com.oculus.browser/') for word in focus[1].split()):
            return False
        if any(QUEST_SETTINGS in task and re.search(r'\bvisible=true\b', task)
               for task in activities.splitlines() if 'Task{' in task):
            return False
        shell('am','force-stop',QUEST_SETTINGS)
        return True

    def wake(self,desktop):
        commands=[['input','keyevent','KEYCODE_WAKEUP']]
        if desktop:commands.append(['am','broadcast','-a','com.oculus.vrpowermanager.prox_close'])
        for command in commands:
            result=subprocess.run(self.adb+['shell',*command],capture_output=True,text=True,check=True,timeout=6)
            if "Can't find service" in result.stdout+result.stderr or 'Error:' in result.stdout+result.stderr:
                raise RuntimeError('Quest 系统服务正在启动，等待唤醒重试')


class PageRecovery:
    """Keep one request pending through boot, wake, and confirmed page presentation."""
    routes=('systemux://browser','apk://com.oculus.browser','android')
    HEAD_POSE_REOPEN_S=15.  # Give the page's 12 s exit timer the first chance.
    def __init__(self,link,desktop,previous_port=None):
        self.link,self.desktop,self.previous_port=link,desktop,previous_port
        self.pending=True
        self.need_wake=True
        self.next_open=0.
        self.retry_delay=8.
        self.next_probe=0.
        self.route_index=0
        self.woke_for_head_loss=False
        self.head_loss_started=None
        self.reopened_for_head_loss=False

    def step(self,health,requested,now):
        if requested:self.pending=True
        if health['state']=='tracking' and health['connected']:
            self.pending=False
            self.need_wake=False
            self.retry_delay=8.
            self.route_index=0
            self.next_open=now+self.retry_delay
            self.woke_for_head_loss=False
            self.head_loss_started=None
            self.reopened_for_head_loss=False
            return 'waiting_page'
        head_lost=(health['state']=='hidden_or_no_head' and health['connected'] and
                   health.get('head_tracking_problem') in ('emulated_position','no_pose'))
        if not head_lost:
            self.head_loss_started=None
        elif self.head_loss_started is None:
            self.head_loss_started=now
        if now<self.next_probe:return None
        self.next_probe=now+2.
        repaired=self.link.repair(self.previous_port)
        self.previous_port=None
        if repaired:
            self.need_wake=True
            self.pending=True
            self.next_open=now+3.5  # Allow a surviving immersive session to reconnect.
            self.retry_delay=8.
            self.route_index=0
        recent_page=health['page_age_s'] is not None and health['page_age_s']<8
        recent_frames=health['connected'] and health['frame_age_s'] is not None and health['frame_age_s']<2
        if not self.pending and recent_page and not recent_frames:return 'waiting_page'
        self.pending=True
        if not self.link.android_ready():return 'booting'
        awake=self.link.awake()
        if self.need_wake or not awake:
            self.link.wake(self.desktop)
            self.woke_for_head_loss |= head_lost
            self.need_wake=False
            return 'waking'
        panel=self.link.foreground_panel()
        if panel in PANEL_HINTS and panel!='system_boot_blocked':
            self.next_open=now
            self.retry_delay=8.
            self.route_index=0
            return panel
        if self.desktop and head_lost and not self.woke_for_head_loss:
            self.link.wake(True)
            self.woke_for_head_loss=True
            return 'waking'
        if (head_lost and not self.reopened_for_head_loss and
                now-self.head_loss_started >= self.HEAD_POSE_REOPEN_S):
            # A retained page from an older version may never exit its XR session.
            self.link.show()
            self.reopened_for_head_loss=True
            self.next_open=now+self.retry_delay
            return 'reopening_tracking'
        if recent_frames:return 'waiting_frames'
        if recent_page:
            self.pending=False
            self.retry_delay=8.
            self.route_index=0
            return 'waiting_page'
        if now>=self.next_open:
            if panel=='system_boot_blocked':self.retry_delay=30.
            self.next_open=now+self.retry_delay
            self.retry_delay=min(30.,self.retry_delay*2)
            route=self.routes[self.route_index]
            self.route_index=(self.route_index+1)%len(self.routes)
            self.link.show(route)
        if panel=='system_boot_blocked':return panel
        if panel=='shell_placeholder' and self.retry_delay>8.:
            return 'shell_no_page'
        return 'waiting_page'


@contextmanager
def _serve_world_http(hub,token,*,threaded_stream=True):
    """Run the loopback Quest protocol without opening or configuring a headset."""
    import asyncio
    from concurrent.futures import Future
    from tornado.httpserver import HTTPServer
    from tornado.netutil import bind_sockets
    from tornado.web import Application, RequestHandler
    from tornado.websocket import WebSocketHandler

    hub.present=threading.Event()
    peer=None
    frame_available=None
    ready=Future()

    def wake_streams():
        nonlocal frame_available
        waiting=frame_available
        frame_available=asyncio.Event()
        waiting.set()

    class Page(RequestHandler):
        def get(self):
            self.set_header('Content-Type','text/html; charset=utf-8')
            self.set_header('Cache-Control','no-store')
            self.finish((ROOT/'scripts/quest_world.html').read_bytes())

    class Health(RequestHandler):
        def get(self):self.finish(hub.health())

    class Present(RequestHandler):
        def post(self):
            if self.request.headers.get('Origin') or self.request.headers.get('X-Quest-Client')!='host':
                self.set_status(403)
            else:
                hub.present.set()
            self.finish()

    class Status(RequestHandler):
        def post(self):
            data=json.loads(self.request.body)
            state=data.get('state')
            if state in ('waiting','starting','tracking','tracking_lost','retry_tracking','ended','error','reconnecting') and data.get('shown') is True:
                with hub.condition:
                    hub.page_state=state
                    hub.page_detail=str(data.get('detail',''))[:180]
                    hub.last_page=time.monotonic()
            self.set_status(204);self.finish()

    class Frames(WebSocketHandler):
        def check_origin(self,origin):
            return origin==f'http://127.0.0.1:{PORT}'
        def open(self):
            nonlocal peer
            if peer is not None:peer.close()
            peer=self
            with hub.condition:
                hub.connections+=1
                hub.connected=True
                hub.last_frame=0.
                hub.hands=[]
                hub.page_state='waiting_frames'
            self.set_nodelay(True)
            self.challenges=deque(maxlen=48)
            self.issue_ack()
        def issue_ack(self):
            stamp=time.monotonic_ns()
            self.challenges.append(stamp)
            self.write_message(str(stamp))
        def on_message(self,message):
            if peer is not self:return
            try:
                received_ns=time.monotonic_ns()
                data=json.loads(message)
                poses,_=decode(data)
                ack=int(data.get('ack') or 0)
                # Timestamp originates on this host and was echoed by this
                # socket. A delayed frame can never acquire a fresh receipt age.
                ack_valid=ack in self.challenges and 0<=time.monotonic_ns()-ack<250_000_000
                if not ack_valid:
                    data=dict(data,visible=False,hands={},head=None,
                              rejected_pose={key:data[key] for key in ('visible','hands','head')})
                    poses={}
                data.update(websocket_received_ns=received_ns,transport_ack_valid=ack_valid)
                hub.publish(data,poses.get('head'))
                if not threaded_stream:
                    wake_streams()
                self.issue_ack()
            except (ValueError,KeyError,TypeError):
                self.close(1003,'invalid frame')
        def on_close(self):
            nonlocal peer
            if peer is self:
                peer=None
                with hub.condition:
                    hub.connected=False
                    if hub.page_state not in ('ended','error'):
                        hub.page_state='reconnecting'

    class Stream(RequestHandler):
        async def get(self):
            from tornado.iostream import StreamClosedError
            self.request.connection.stream.set_nodelay(True)
            self.set_header('Content-Type','application/x-ndjson')
            self.set_header('Cache-Control','no-store')
            self.set_header('Connection','close')
            await self.flush()
            with hub.condition:
                current=hub.sequence
                hub.stream_subscribers+=1
                hub.condition.notify_all()
            def next_batch():
                with hub.condition:
                    hub.condition.wait_for(lambda:hub.sequence>current or hub.stopped.is_set(),timeout=.4)
                    return [(s,b) for s,b in hub.history if s>current]
            try:
                while not hub.stopped.is_set() and not self.request.connection.stream.closed():
                    if threaded_stream:
                        batch=await asyncio.to_thread(next_batch)
                    else:
                        # Publishing and this snapshot both run in the server
                        # loop. Capture the current signal before reading history
                        # so a frame cannot arrive between the snapshot and wait.
                        available=frame_available
                        with hub.condition:
                            batch=[(s,b) for s,b in hub.history if s>current]
                        if not batch:
                            try:
                                await asyncio.wait_for(available.wait(),timeout=.4)
                            except asyncio.TimeoutError:
                                pass
                            continue
                    if batch:
                        current=batch[-1][0]
                        self.write(b''.join(line for _,line in batch))
                        await self.flush()
            except StreamClosedError:
                pass
            except asyncio.CancelledError:
                if not hub.stopped.is_set():
                    raise
            finally:
                with hub.condition:
                    hub.stream_subscribers-=1
                    hub.condition.notify_all()

    def serve():
        async def run():
            nonlocal frame_available
            frame_available=asyncio.Event()
            app=Application([(f'/{token}/',Page),(f'/{token}/status',Status),(f'/{token}/health',Health),
                             (f'/{token}/frame',Frames),(f'/{token}/stream',Stream),(f'/{token}/present',Present)],
                            websocket_max_message_size=8192,log_function=lambda handler:None)
            server=HTTPServer(app,max_body_size=8192)
            sockets=bind_sockets(0,address='127.0.0.1',family=socket.AF_INET)
            server.add_sockets(sockets)
            done=asyncio.Event()
            ready.set_result((sockets[0].getsockname()[1],asyncio.get_running_loop(),done))
            await done.wait()
            server.stop()
            if peer:peer.close()
            await server.close_all_connections()
        try:asyncio.run(run())
        except Exception as error:
            if not ready.done():ready.set_exception(error)
            else:print('Quest 接收服务:',error,flush=True)

    thread=threading.Thread(target=serve,daemon=True)
    thread.start()
    port,loop,done=ready.result(timeout=5)
    def stop_server():
        def shutdown():
            frame_available.set()
            done.set()

        hub.stopped.set()
        with hub.condition:hub.condition.notify_all()
        loop.call_soon_threadsafe(shutdown)
        thread.join(timeout=3)
    try:
        yield port
    finally:
        stop_server()


@contextmanager
def _serve_world(env,hub=None,persistent_token=None):
    adb=[str(ROOT/'scripts/adb.sh'),'-s',env.get('QUEST_USB_SERIAL') if not env.get('QUEST_IP') else env['QUEST_IP']+':5555']
    token=persistent_token or secrets.token_urlsafe(24)
    hub=hub or FrameHub()
    with _serve_world_http(hub,token) as port, ExitStack() as scope:
        link=QuestLink(adb,port,token)
        previous=read_registry()
        old_port=None
        if persistent_token and previous.get('serial')==adb[2]:
            old_port=previous['endpoint'].split('/')[0]
        def cleanup_link():
            try:link.remove_if_owned(port)
            except (OSError,RuntimeError,subprocess.SubprocessError) as e:
                print('Quest reverse cleanup:',e,flush=True)
        scope.callback(cleanup_link)
        hub.link=link
        hub.previous_port=old_port
        if not persistent_token:
            link.repair()
            link.show()
        yield f'{port}/{token}'


STATE=ROOT/'.state'
INPUT_FILE=STATE/'quest_world_input.json'


def read_registry():
    try:
        r=json.loads(INPUT_FILE.read_text())
        return r if isinstance(r,dict) else {}
    except (OSError,ValueError):
        return {}


def endpoint_request(endpoint,action='health'):
    port,token=endpoint.split('/')
    conn=http.client.HTTPConnection('127.0.0.1',int(port),timeout=1)
    try:
        method='GET' if action=='health' else 'POST'
        conn.request(method,f'/{token}/{action}',headers={'X-Quest-Client':'host'})
        response=conn.getresponse()
        if response.status!=200:raise RuntimeError(f'Quest {action}: HTTP {response.status}')
        body=response.read()
        return json.loads(body) if body else {}
    finally:
        conn.close()


def service_health(record):
    try:
        return endpoint_request(record['endpoint'])
    except (KeyError,OSError,ValueError,RuntimeError,http.client.HTTPException):
        return {}


def shared_input():
    record=read_registry()
    return record.get('endpoint') if service_health(record).get('source') in ('quest-local-floor-v1','quest-local-floor-v2') else None


def describe(health):
    if not health:return 'Quest 输入服务未运行'
    if health.get('link_error'):
        return 'Quest 连接待恢复：'+health['link_error']
    state=health.get('state')
    if state in ('tracking','hidden_or_no_head'):
        identity='已收到房间坐标系标识' if health.get('room_identified') else '旧页面未提供房间标识'
        if state=='hidden_or_no_head':
            problem=health.get('head_tracking_problem')
            if problem=='emulated_position':
                return 'Quest 当前仅有方向追踪（3DoF）。等候头显恢复真实位置，持续失效时追踪页会返回入口'
            if problem=='transport_ack':
                return 'Quest 帧的连接确认已过期，正在等待新鲜位姿'
            return '头显追踪暂停，请保持浏览器在前台并等候位置追踪恢复'
        hands=','.join(health['hands'])
        if not hands:
            hands='已识别手势，请拿起并唤醒 Touch 手柄' if health.get('hand_tracking') else '未看到手柄'
        return f"房间追踪已连接，帧 {health['sequence']}，帧龄 {health['frame_age_s']*1000:.0f} ms，{hands}，{identity}"
    if health.get('source')=='quest-local-floor-v1':return f"旧版输入服务，累计 {health.get('sequence',0)} 帧"
    if state=='booting':return 'Quest 正在开机，等待 Android 输入和活动服务就绪'
    if state=='waking':return '正在唤醒 Quest，等待显示恢复'
    if state=='reopening_tracking':return '正在重新打开 Quest 追踪页'
    if state in PANEL_HINTS:return PANEL_HINTS[state]
    if state=='shell_no_page':
        return 'Quest 系统占位窗口在前台，追踪页尚无可见回报。若只看到虚拟房间，可在原地回正视图；主机继续尝试打开页面'
    if state in ('waiting_page','opening') or (not health.get('connected') and
            (health.get('page_age_s') is None or health['page_age_s']>8)):
        return '尚未收到当前追踪页的可见心跳，主机正在恢复连接并打开页面'
    if state in ('reconnecting','waiting_frames'):return '正在等待新的房间位姿帧，连接会自动重试'
    if state=='starting':return '头显已收到点击，'+(health.get('page_detail') or '正在申请房间追踪')
    if state=='retry_tracking':
        return health.get('page_detail') or '位置持续不可用，已退出失效追踪。请在头显选择「进入手柄追踪」。'
    if state=='error':return 'Quest 浏览器启动追踪失败：'+(health.get('page_detail') or '请查看页面提示后重新进入')
    return 'Quest 追踪页已显示；请用右手柄指向「进入手柄追踪」，扣一下食指扳机'


def serve_input(serial,headset_mode):
    stop=threading.Event()
    for sig in (signal.SIGINT,signal.SIGTERM):
        signal.signal(sig,lambda *_:stop.set())
    with ExitStack() as scope:
        lock=scope.enter_context((STATE/'quest_world_input.lock').open('a'))
        fcntl.flock(lock,fcntl.LOCK_EX|fcntl.LOCK_NB)
        token_file=STATE/'quest_world_page.key'
        if not token_file.exists():
            with open(os.open(token_file,os.O_WRONLY|os.O_CREAT|os.O_EXCL,0o600),'w') as file:
                file.write(secrets.token_urlsafe(24))
        shell=[str(ROOT/'scripts/adb.sh'),'-s',serial,'shell']
        broadcast=shell+['am','broadcast','-a']
        hub=FrameHub()
        env={'QUEST_USB_SERIAL':serial,'QUEST_IP':''}
        endpoint=scope.enter_context(_serve_world(env,hub,token_file.read_text().strip()))
        if headset_mode=='desktop':
            def restore_proximity():
                try:
                    hub.link.verify_wireless()
                    subprocess.run(broadcast+['com.oculus.vrpowermanager.automation_disable'],timeout=5)
                except (OSError,RuntimeError,subprocess.SubprocessError) as error:
                    print('Quest 接近感应恢复待确认',error,flush=True)
            scope.callback(restore_proximity)
        scratch=INPUT_FILE.with_suffix('.tmp')
        with open(os.open(scratch,os.O_WRONLY|os.O_CREAT|os.O_TRUNC,0o600),'w') as file:
            json.dump(dict(endpoint=endpoint,pid=os.getpid(),serial=serial,headset_mode=headset_mode),file)
        scratch.replace(INPUT_FILE)
        scope.callback(INPUT_FILE.unlink,missing_ok=True)
        recovery=PageRecovery(hub.link,headset_mode=='desktop',hub.previous_port)
        while not stop.wait(1):
            requested=hub.present.is_set()
            if requested:hub.present.clear()
            try:
                phase=recovery.step(hub.health(),requested,time.monotonic())
                if phase:
                    hub.presentation=phase
                    hub.link_error=''
            except (OSError,RuntimeError,subprocess.SubprocessError) as error:
                detail=getattr(error,'stderr',None) or str(error)
                if isinstance(detail,bytes):detail=detail.decode(errors='replace')
                hub.link_error=detail.strip().replace(hub.link.url,'Quest 追踪页')[:240]


def ensure_input(env,headset_mode='desktop',*,stopping=None):
    serial=env.get('QUEST_USB_SERIAL') if not env.get('QUEST_IP') else env['QUEST_IP']+':5555'
    with (STATE/'quest_world_start.lock').open('a') as lock:
        if stopping is None:
            fcntl.flock(lock,fcntl.LOCK_EX)
        else:
            while not stopping.is_set():
                try:
                    fcntl.flock(lock,fcntl.LOCK_EX|fcntl.LOCK_NB)
                    break
                except BlockingIOError:
                    stopping.wait(.1)
            if stopping.is_set():return None
        record=read_registry()
        health=service_health(record)
        if health.get('source')=='quest-local-floor-v1':
            raise RuntimeError('旧版 Quest 服务仍在运行。先执行 quest_session.sh input-stop，然后重新启动遥操。')
        if health.get('source')=='quest-local-floor-v2':
            if not health.get('heading_continuity'):
                raise RuntimeError('请先执行 quest_session.sh input-stop，再启动新版方向连续性检测输入服务')
            if record['serial']!=serial or record['headset_mode']!=headset_mode:
                raise RuntimeError('输入服务使用其他传输或佩戴模式。切换前请先 input-stop。')
            endpoint_request(record['endpoint'],'present')
            return record['endpoint']
        logfile=ROOT/'reports/quest_input_service.log'
        with logfile.open('a') as log:
            worker=subprocess.Popen([sys.executable,'-u',str(Path(__file__).resolve()),'serve',serial,headset_mode],
                                    cwd=ROOT,stdin=subprocess.DEVNULL,stdout=log,stderr=subprocess.STDOUT,
                                    start_new_session=True,close_fds=True)
        deadline=time.monotonic()+30
        while time.monotonic()<deadline:
            if worker.poll() is not None:break
            record=read_registry()
            if record.get('pid')==worker.pid and service_health(record).get('source')=='quest-local-floor-v2':
                return record['endpoint']
            if stopping is None:
                time.sleep(.1)
            elif stopping.wait(.1):
                return None
        raise RuntimeError(f'Quest 输入服务启动未就绪，请查看 {logfile}')


@contextmanager
def world_session(env):
    # Standalone legacy tools can still own a temporary input when run directly.
    shared=shared_input()
    if shared:yield shared
    else:
        with _serve_world(env) as endpoint:yield endpoint


def input_stop_signal(args):
    if args[:1]==[b'-u']:
        args=args[1:]
    if args[:2]==[os.fsencode(Path(__file__).resolve()),b'serve']:
        return signal.SIGTERM
    if args[:2]==[os.fsencode(ROOT/'scripts/quest_session.py'),b'input']:
        return signal.SIGINT
    raise RuntimeError('进程身份已改变，未发送停止信号')


def stop_input(motion_fd=None):
    if not hasattr(os,'pidfd_open') or not hasattr(signal,'pidfd_send_signal'):
        # The project Conda build omits pidfd bindings. Use the host Python
        # for the identity-checked stop; never signal a recycled numeric PID.
        if sys.executable=='/usr/bin/python3':
            raise RuntimeError('系统 Python 缺少 Linux pidfd 支持')
        args=[] if motion_fd is None else [str(motion_fd)]
        subprocess.run(['/usr/bin/python3','-I',str(Path(__file__).resolve()),'stop',*args],check=True,
                       pass_fds=() if motion_fd is None else (motion_fd,))
        return
    motion_path=STATE/'single_arm_executor.motion.lock'
    with (motion_path.open('a') if motion_fd is None else os.fdopen(os.dup(motion_fd),'a')) as motion, (STATE/'quest_world_start.lock').open('a') as lock:
        if not os.path.samestat(os.fstat(motion.fileno()),motion_path.stat()):
            raise RuntimeError('输入切换需要遥操会话锁')
        try:fcntl.flock(motion,fcntl.LOCK_EX|fcntl.LOCK_NB)
        except BlockingIOError:raise RuntimeError('遥操或标定正在运行，请先停止当前会话')
        fcntl.flock(lock,fcntl.LOCK_EX)
        record=read_registry()
        if not record:
            print('Quest 输入服务已停止')
            return
        pid=record.get('pid')
        if not isinstance(pid,int) or pid<=1:raise RuntimeError('无效的输入服务进程记录')
        try:fd=os.pidfd_open(pid)
        except ProcessLookupError:
            print('Quest 输入服务已退出')
            return
        try:
            args=Path(f'/proc/{pid}/cmdline').read_bytes().split(b'\0')[1:]
            signal.pidfd_send_signal(fd,input_stop_signal(args))
            import select
            if not select.select([fd],[],[],15)[0]:raise RuntimeError('等待输入服务退出超时')
        finally:os.close(fd)
        print('Quest 输入服务已停止')


def input_only(mode):
    from quest_session import input_transport
    from datetime import datetime
    endpoint=ensure_input(input_transport(mode))
    with ExitStack() as scope:
        out=ROOT/'reports'/f'quest_world_input_{datetime.now():%Y%m%d_%H%M%S}_{os.getpid()}.jsonl'
        stream=scope.enter_context(out.open('x',buffering=1))
        reader=WorldReader(endpoint)
        def record(seq,t,poses,buttons):
            stream.write(json.dumps(dict(t_ns=round(t*1e9),seq=seq,generation=reader.packet()[-1],
                                         poses={k:v.tolist() for k,v in poses.items()},buttons=buttons,
                                         **reader.frame_context()),separators=(',',':'))+'\n')
        reader.packet_sink=record
        scope.callback(reader.stop)
        reader.run()
        print('Quest 输入监视。Ctrl+C 退出监视，input-stop 结束头显输入。记录',out,flush=True)
        while True:
            print(describe(endpoint_request(endpoint)),flush=True)
            time.sleep(2)


class WorldReader:
    def __init__(self,endpoint,*,endpoint_file=None,recover_transport=False):
        self.recover_transport=recover_transport
        self.endpoint_file=endpoint_file
        if endpoint is not None:self._set_endpoint(endpoint)
        elif endpoint_file is None:raise ValueError('Quest receiver endpoint is required')
        self.running=False
        self._stop=threading.Event()
        self._lock=threading.Lock()
        self._hand_changed=threading.Condition(self._lock)
        self._packet=({}, {}, 0, 0., 0)
        self._source_stamp=None
        self._host_gap_s=self._source_gap_s=None
        self._transport_gap_at=0.
        self._pre_gap_offset=0.
        self._paced_frames=PACED_RECOVERY_FRAMES
        self._hand_epoch={'l':0,'r':0}
        self._hand_change={'l':None,'r':None}
        self._room=None
        self._change='waiting_for_frames'
        self.packet_sink=None
        self.raw_packet_sink=None
        self.trace_delivery=False
        self._reader_received_ns=None
        self._head_problem=None
        self.error=None
        self.visible=False
        self.dropped=0
        self.conn=None
        self.stream_socket=None

    def _set_endpoint(self,endpoint):
        port,token=endpoint.split('/')
        self.port,self.path=int(port),f'/{token}/stream'

    def _wait_for_endpoint(self):
        while self.running:
            try:
                self._set_endpoint(json.loads(self.endpoint_file.read_text())['endpoint'])
                return True
            except FileNotFoundError:
                pass
            except (OSError,ValueError,KeyError,AttributeError,TypeError) as error:
                self.error=str(error)
            if self._stop.wait(.1):break
        return False

    def run(self):
        self.running=True
        self.thread=threading.Thread(target=self._read_loop,daemon=True)
        self.thread.start()
    def _read_loop(self):
        if self.endpoint_file is not None and not self._wait_for_endpoint():return
        delay=.2
        while self.running:
            seq=self.packet()[2]
            self._read()
            if not self.running:break
            with self._lock:
                _,_,last,t,generation=self._packet
                self._packet=({}, {}, last,t,generation+1)
                self._room=None
                self._source_stamp=None
                self._host_gap_s=self._source_gap_s=None
                self._reader_received_ns=None
                self._head_problem=None
                self._transport_gap_at=0.
                self._paced_frames=PACED_RECOVERY_FRAMES
                self._change='reader_disconnected'
                for key in self._hand_epoch:
                    self._hand_epoch[key]+=1
                    self._hand_change[key]=self._change
                self._hand_changed.notify_all()
            if last!=seq:delay=.2
            if self._stop.wait(delay):break
            delay=min(2.,delay*2)
            record=read_registry()
            endpoint=record.get('endpoint','')
            port,_,token=endpoint.partition('/')
            if port.isdecimal() and self.path==f'/{token}/stream':
                self.port=int(port)
    def _read(self):
        conn=http.client.HTTPConnection('127.0.0.1',self.port,timeout=5)
        try:
            self.conn=conn
            conn.request('GET',self.path)
            stream_socket=conn.sock
            self.stream_socket=stream_socket
            if not self.running:
                return
            if stream_socket is None:
                raise OSError('Quest stream closed while connecting')
            stream_socket.settimeout(None)
            res=conn.getresponse()
            if res.status!=200:raise RuntimeError('world stream unavailable')
            last_generation=last_frame=last_device=None
            self.error=None
            generation=self.packet()[-1]
            for line in res:
                if not self.running:break
                reader_received_ns=time.monotonic_ns() if self.trace_delivery or self.raw_packet_sink else None
                # Also avoid delayed ACKs when attaching to a hub started by
                # an earlier version. Both endpoints of this stream are local.
                if hasattr(socket,'TCP_QUICKACK'):
                    stream_socket.setsockopt(socket.IPPROTO_TCP,socket.TCP_QUICKACK,1)
                seq,t,frame=json.loads(line)
                room=heading_identity(frame)
                poses,buttons=decode(frame)
                source=(frame.get('connection_epoch',0),frame['generation'])
                device_ms=frame['device_ms']
                if not isinstance(device_ms,(int,float)) or not math.isfinite(device_ms):
                    raise ValueError('invalid XR sample time')
                with self._lock:
                    old_poses,old_buttons,old_seq,old_t,_=self._packet
                    old_transport=self._packet_timing()
                    old_visible=self.visible
                    host_gap=t-old_t if last_generation is not None else None
                    source_gap=(device_ms-last_device)/1000 if source==last_generation else None
                    self.dropped+=max(0,seq-old_seq-1) if old_seq else 0
                    change=None
                    if last_generation is None:
                        change='reader_connected'
                    elif room!=self._room:
                        change=frame.get('heading_epoch_reason') or 'reference_space_changed'
                    elif source!=last_generation:
                        change=frame.get('change_reason') or 'source_restarted'
                    elif frame['frame']<=last_frame or device_ms<=last_device:
                        change='source_clock_or_frame_restarted'
                    elif seq!=old_seq+1 or frame['frame']!=last_frame+1:
                        change='input_sequence_gap'
                    elif host_gap<=0 or host_gap>=MAX_TRANSPORT_RECOVERY_S:
                        change='input_host_and_source_gap' if source_gap>INPUT_GAP_S else 'input_host_gap'
                    elif source_gap>INPUT_GAP_S:
                        change='input_host_and_source_gap' if host_gap>INPUT_GAP_S else 'input_source_gap'
                    elif self._paced_frames<PACED_RECOVERY_FRAMES and t-self._transport_gap_at>=MAX_TRANSPORT_RECOVERY_S:
                        change='input_transport_recovery_expired'
                    elif host_gap>INPUT_GAP_S:
                        if (self.recover_transport and self._paced_frames==PACED_RECOVERY_FRAMES
                                and room is not None and 'head' in old_poses and 'head' in poses):
                            self._change='input_host_gap'
                            self._transport_gap_at=t
                            self._pre_gap_offset=old_t-last_device/1000
                            self._paced_frames=0
                        else:
                            change='input_host_gap'
                    elif self._paced_frames<PACED_RECOVERY_FRAMES:
                        backlog=t-device_ms/1000-self._pre_gap_offset
                        paced=source_gap*.5<=host_gap<=source_gap*2 and backlog<=MAX_RECOVERY_BACKLOG_S
                        self._paced_frames=self._paced_frames+1 if paced else 0
                    if change is not None:
                        generation+=1
                        self._change=change
                        self._transport_gap_at=0.
                        self._paced_frames=PACED_RECOVERY_FRAMES
                    self._room=room
                    self.visible=frame['visible']
                    hand_changed=False
                    for key,primary,stop in (('l','X','Y'),('r','A','B')):
                        hand_change=change if old_seq and last_generation is not None else None
                        if hand_change is None and key in old_poses and key not in poses:
                            hand_change='controller_pose_lost' if 'head' in poses else 'head_pose_lost'
                        if hand_change is None and old_buttons.get(primary) and not buttons.get(primary):
                            hand_change='start_button_released'
                        if hand_change is None and buttons.get(stop) and not old_buttons.get(stop) and old_seq:
                            hand_change='stop_button_pressed'
                        if hand_change is not None:
                            self._hand_epoch[key]+=1
                            self._hand_change[key]=hand_change
                            hand_changed=True
                    self._packet=(poses,buttons,seq,t,generation)
                    self._source_stamp=device_ms/1000
                    self._host_gap_s,self._source_gap_s=host_gap,source_gap
                    self._reader_received_ns=reader_received_ns
                    self._head_problem=head_tracking_problem(frame)
                    if hand_changed or old_visible!=self.visible or old_transport!=self._packet_timing():
                        self._hand_changed.notify_all()
                last_generation=source
                last_frame,last_device=frame['frame'],device_ms
                if self.packet_sink:self.packet_sink(seq,t,poses,buttons)
                if self.raw_packet_sink:self.raw_packet_sink(seq,t,frame,reader_received_ns)
        except (OSError,ValueError,RuntimeError,http.client.HTTPException) as e:
            self.error=str(e)
        finally:
            with self._hand_changed:
                self.visible=False
                self._hand_changed.notify_all()
            conn.close()
    def packet(self):
        with self._lock:return self._packet
    def _packet_timing(self):
        return self._transport_gap_at, self._paced_frames<PACED_RECOVERY_FRAMES

    def wait_for_hand_change(self,key,epoch,transport,deadline):
        """Wake for invalidation or the planned submission time, whichever comes first."""
        with self._hand_changed:
            return self._hand_changed.wait_for(
                lambda: self._hand_epoch[key]!=epoch or not self.visible or self._packet_timing()!=transport,
                timeout=max(0.,deadline-time.monotonic()))

    def hand_packet(self,key,*,timed=False,transport=False):
        with self._lock:
            packet=(*self._packet,self._hand_epoch[key])
            if timed:packet=(*packet,self._source_stamp)
            return (*packet,self._packet_timing()) if transport else packet

    def control_packet(self,key,*,timed=False,transport=False):
        with self._lock:
            # Old Quest pages have no room identity. Invalidate their heading on every stream break.
            room=self._room if self._room is not None else ((None,self._packet[4]) if self._packet[0] else None)
            packet=(*self._packet,self._hand_epoch[key],room)
            if timed:packet=(*packet,self._source_stamp)
            return (*packet,self._packet_timing()) if transport else packet
    def frame_context(self,key=None):
        with self._lock:
            room,revision,epoch=self._room or (None,None,None)
            result=dict(room_id=room,room_revision=revision,heading_epoch=epoch,
                        input_generation=self._packet[4],last_input_change=self._change,
                        quest_sample_s=self._source_stamp,host_frame_interval_s=self._host_gap_s,
                        xr_frame_interval_s=self._source_gap_s,transport_catching_up=self._packet_timing()[1])
            if key is not None:
                result['last_hand_change']=self._hand_change[key]
            if self.trace_delivery:
                result['reader_received_ns']=self._reader_received_ns
            if self._head_problem is not None:
                result['head_tracking_problem']=self._head_problem
            return result
    def get_stream_status(self,key=None):
        p=self.packet()
        return dict(packet_sequence=p[2],raw_packets=p[2],invalid_packets=0,stream_restarts=p[4],stream_error=self.error,
                    **self.frame_context(key))
    def stop(self):
        self.running=False
        self._stop.set()
        if self.stream_socket:
            try:self.stream_socket.shutdown(socket.SHUT_RDWR)
            except OSError:pass
        if self.conn:self.conn.close()
        if hasattr(self,'thread'):self.thread.join(timeout=1)


if __name__=='__main__':
    if sys.argv[1:2]==['stop'] and len(sys.argv) in (2,3):
        stop_input(int(sys.argv[2]) if len(sys.argv)==3 else None)
        sys.exit(0)
    if len(sys.argv)!=4 or sys.argv[1]!='serve' or sys.argv[3] not in ('desktop','worn'):
        sys.exit('use quest_session.sh input')
    serve_input(sys.argv[2],sys.argv[3])
