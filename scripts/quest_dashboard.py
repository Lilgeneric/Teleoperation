"""Local operator workstation. Robot commands are owned by the existing session CLI."""
import http.client
import http.server
import json
import mimetypes
import os
from pathlib import Path
import re
import secrets
import shutil
import signal
import subprocess
import sys
import threading
import time
from contextlib import ExitStack
from urllib.parse import parse_qs,urlsplit

from quest_camera_feed import CameraFeed,camera_owner
from quest_episode import CHANNELS,document
from quest_session import ROOT,STATE,request_action
from quest_world import read_registry,service_health

ASSETS=Path(__file__).with_name('workstation')
DATA=ROOT/'data'
EPISODE=r'quest_[0-9]{8}_[0-9]{6}_[a-zA-Z0-9_]+/episode_[0-9]+'
MEDIA=re.compile(rf'({EPISODE})/(replay\.html|replay_can[01]\.png|images/camera_[abc]/[0-9]+\.jpg)')
DEFAULT_PORT=8765


def read_json(path):
    try:return json.loads(path.read_text())
    except (OSError,ValueError):return {}


def dashboard_port():
    record=read_json(STATE/'quest_dashboard.json')
    port=record.get('port')
    if type(port) is not int or not 1<=port<=65535:return None
    conn=http.client.HTTPConnection('127.0.0.1',port,timeout=.3)
    try:
        conn.request('GET','/api/ready')
        response=conn.getresponse()
        if response.status==200 and json.loads(response.read(256))=={'pid':record.get('pid')}:
            return port
    except (OSError,ValueError,http.client.HTTPException):pass
    finally:conn.close()
    return None


def ensure_dashboard(*,open_browser,stopping):
    port=dashboard_port()
    log=STATE/'quest_dashboard.log'
    if port is None:
        command=[sys.executable,'-u',str(ROOT/'scripts/quest_session.py'),'dashboard']
        with log.open('ab') as out:
            worker=subprocess.Popen(command,cwd=ROOT,stdin=subprocess.DEVNULL,stdout=out,
                                    stderr=subprocess.STDOUT,start_new_session=True)
        deadline=time.monotonic()+5
        while port is None and not stopping() and time.monotonic()<deadline:
            port=dashboard_port()
            if port is None and worker.poll() is not None:break
            if port is None:time.sleep(.05)
        if stopping():return port
        if port is None:
            if worker.poll() is None:
                worker.terminate()
                worker.wait(timeout=3)
            raise RuntimeError(f'监视工作台未就绪。查看 {log}，或在需要时加 --no-dashboard。')
    url=f'http://127.0.0.1:{port}/'
    print(f'采集工作台 {url}',flush=True)
    opener=shutil.which('xdg-open') if open_browser and (os.getenv('DISPLAY') or os.getenv('WAYLAND_DISPLAY')) else None
    if opener:
        with log.open('ab') as out:
            try:subprocess.Popen([opener,url],stdin=subprocess.DEVNULL,stdout=out,stderr=subprocess.STDOUT,start_new_session=True)
            except OSError:pass
    return port


class ArmLog:
    def __init__(self):
        self.offset=0
        self.values={}

    def refresh(self,path):
        if not path.is_file():return {}
        with path.open('rb') as stream:
            end=stream.seek(0,2)
            if end-self.offset>512_000:
                stream.seek(max(0,end-512_000))
                stream.readline()
            else:stream.seek(self.offset)
            while stream.tell()<end:
                line=stream.readline()
                if not line.endswith(b'\n'):break
                self.offset=stream.tell()
                row=json.loads(line)
                kind=row['event']
                if kind=='feedback':
                    self.values.update(feedback_ns=row['host_monotonic_ns'],pressed=row['pressed'],
                        largest_joint_change=row.get('largest_joint_change'),limited_joints=row.get('limited_joints',[]),
                        enabled=all(row['enabled']),tcp=[v[3]*1000 for v in row['tcp'][:3]],
                        quest_timing_paused=row.get('quest_timing_paused',False),
                        width=None if row.get('gripper_width_m') is None else row['gripper_width_m']*1000)
                elif kind in ('arm_command','proposed_target'):
                    self.values.update(target_ns=row['host_monotonic_ns'],target=[v[3]*1000 for v in row['tcp'][:3]],
                                       proposed=kind=='proposed_target')
                    for dest,src in (('planning_ms','planning_s'),('commit_age_ms','input_to_commit_s'),('loop_ms','loop_dt_s'),('can_ms','can_submit_s')):
                        if row.get(src) is not None:self.values[dest]=row[src]*1000
                elif kind in ('gripper_target','proposed_gripper_target','gripper_hold'):
                    self.values['grip_target']=row['width_m']*1000
                elif kind=='quest_input':
                    self.values.update(buttons=row['buttons'],hands=list(row['transforms']))
                elif kind=='fault':
                    self.values['fault']=row['error']
                elif kind in ('input_diagnostic','CAN_feedback_paused','target_blocked','quest_input_paused'):
                    self.values['notice']=row.get('reason') or row.get('error')
                elif kind in ('input_ready','CAN_feedback_recovered','target_reachable','quest_input_resumed','quest_input_pause_cancelled'):
                    self.values.pop('notice',None)
        return dict(self.values)


class Workstation:
    def __init__(self,cameras,port):
        self.cameras,self.port=cameras,port
        self.lock=threading.RLock()
        self.control_lock=threading.Lock()
        self.worker=None
        self.run_status=''
        self.log_session=None
        self.logs={}
        self.replays={}
        self.episode_cache=[]
        self.next_scan=0

    def episodes(self):
        now=time.monotonic()
        if now<self.next_scan:return self.episode_cache
        result=[]
        for path in sorted(DATA.glob('quest_*/episode_*/window.json'),reverse=True)[:60]:
            ep=path.parent
            cfg=read_json(ep/'manifest.json')
            window=read_json(path)
            summary=read_json(ep.parent/'session.json')
            quest_gaps=any(details.get('gaps_ns') for poses in cfg.get('quest_input_coverage',{}).values()
                           for details in poses.values())
            result.append(dict(id=ep.relative_to(DATA).as_posix(),finished=bool(cfg),preview=summary.get('preview',window.get('preview')),
                current=not cfg,overlap=cfg.get('streams_overlap'),common_s=cfg.get('common_s'),inhibited=bool(cfg.get('motion_inhibited')),
                quest_gaps=quest_gaps,disposition=cfg.get('disposition'),replaced_by=cfg.get('replaced_by'),
                duration=(cfg['end_ns']-cfg['start_ns'])/1e9 if cfg else None,
                frames=sum(cfg.get('streams',{}).get(k,{}).get('count',0) for k in self.cameras),
                missing=cfg.get('missing',[]),invalid=len(cfg.get('invalid_images',[]))))
        self.episode_cache=result
        self.next_scan=now+2
        return result

    def state(self):
        active=read_json(STATE/'quest_active.json') if (STATE/'quest_session.sock').exists() else {}
        session=active.get('session')
        xr=service_health(read_registry())
        with self.lock:
            if session!=self.log_session:
                self.logs={c:ArmLog() for c in CHANNELS}
                self.log_session=session
            arms={c:log.refresh(DATA/session/c/'events.jsonl') for c,log in self.logs.items()} if session else {}
            busy=self.worker is not None and self.worker.poll() is None
            return dict(now_ns=time.monotonic_ns(),active=active,controllable=bool(active.get('run_id')),
                busy=busy,last_result=self.run_status,arms=arms,posture_window_available=True,cameras=[c.status() for c in self.cameras.values()],
                quest={k:xr.get(k) for k in ('state','hands','frame_age_s','sequence','link_error')},
                episodes=self.episodes(),replays=dict(self.replays))

    def start(self,body):
        mode=body.get('mode')
        if mode not in ('preview','live') or type(body.get('rotation')) is not bool:
            raise ValueError('请选择采集模式和旋转模式')
        if type(body.get('posture_window',False)) is not bool:raise ValueError('无效的关节偏移选项')
        if mode=='live' and body.get('site_clear') is not True:raise ValueError('请先核实现场净空')
        with self.lock:
            if self.worker and self.worker.poll() is None or (STATE/'quest_session.sock').exists():
                raise ValueError('会话正在运行')
            if not all(camera.status()['live'] for camera in self.cameras.values()):
                raise ValueError('等待三路相机恢复实时帧')
            run_id=secrets.token_hex(12)
            command=[sys.executable,'-u',str(ROOT/'scripts/quest_session.py'),'record','--arms','both',
                     '--preview' if mode=='preview' else '--site-clear']
            if body['rotation']:command.append('--rotation')
            if body.get('posture_window'):command+=['--posture-window-deg','60']
            env=dict(os.environ,QUEST_DASHBOARD_RUN_ID=run_id,QUEST_DASHBOARD_PORT=str(self.port))
            worker=subprocess.Popen(command,cwd=ROOT,env=env,stdout=subprocess.PIPE,stderr=subprocess.STDOUT,
                                    text=True,start_new_session=True)
            self.worker,self.run_status=worker,''
            threading.Thread(target=self.watch,args=(worker,),daemon=True).start()

    def watch(self,worker):
        last=''
        with worker.stdout:
            for line in worker.stdout:
                last=line.strip() or last
                print(last,flush=True)
        code=worker.wait()
        with self.lock:
            if self.worker is worker:
                self.run_status=('已结束采集' if code==0 else '已保存，运动曾被故障锁定' if code==3 else '已保存，部分数据流未达到覆盖要求' if code==2
                                 else f'会话退出（{code}） {last}')
                self.next_scan=0

    def action(self,name,body):
        # Serialize operator actions; stale tabs cannot stop or split a later run.
        with self.control_lock:
            if name=='start':
                self.start(body)
                return {}
            if name=='replay':
                return self.replay(body.get('episode',''))
            active=read_json(STATE/'quest_active.json')
            run_id=active.get('run_id')
            if not run_id or body.get('run_id')!=run_id:
                raise ValueError('会话已改变，请刷新状态')
            if name in ('next','redo') and (active.get('phase')!='recording' or body.get('episode')!=active.get('episode')):
                raise ValueError('本条记录已切换')
            if name not in ('next','redo','stop'):raise ValueError('未知操作')
            token=run_id if name=='stop' else run_id+'@'+active['episode']
            message=request_action(name+'@'+token,from_dashboard=True)
            return dict(message=message)

    def replay(self,episode):
        if not isinstance(episode,str) or not re.fullmatch(EPISODE,episode):raise ValueError('无效记录')
        path=DATA/episode
        if not path.resolve().is_relative_to(DATA.resolve()) or not (path/'manifest.json').is_file():
            raise ValueError('记录尚未整理完成')
        url='/media/'+episode+'/replay.html'
        with self.lock:
            if (path/'replay.html').is_file():return dict(url=url)
            if episode in self.replays and self.replays[episode]=='building':return dict(pending=True)
            if 'building' in self.replays.values():raise ValueError('正在生成其他回看')
            self.replays[episode]='building'
        def build():
            run=subprocess.run([sys.executable,str(ROOT/'scripts/quest_session.py'),'replay',str(path)],
                               capture_output=True,text=True)
            with self.lock:self.replays[episode]=url if run.returncode==0 else '生成失败 '+(run.stderr or run.stdout)[-240:]
        threading.Thread(target=build,daemon=True).start()
        return dict(pending=True)

    def close(self):
        if self.worker and self.worker.poll() is None:
            self.worker.terminate()
            self.worker.wait()


def serve(port):
    if not 1<=port<=65535:raise ValueError('端口须在 1 到 65535 之间')
    with ExitStack() as scope:
        try:scope.enter_context(camera_owner(STATE))
        except BlockingIOError:
            ready=dashboard_port()
            if ready is not None:
                print(f'采集工作台已运行  http://127.0.0.1:{ready}/',flush=True)
                return 0
            existing=read_json(STATE/'quest_dashboard.json').get('port')
            if type(existing) is int and 1<=existing<=65535:
                conn=http.client.HTTPConnection('127.0.0.1',existing,timeout=2)
                old_dashboard=False
                try:
                    conn.request('GET','/api/state')
                    response=conn.getresponse()
                    old_dashboard=response.status==200 and 'cameras' in json.loads(response.read())
                except (OSError,ValueError,http.client.HTTPException):pass
                finally:conn.close()
                if old_dashboard:
                    raise RuntimeError('上一版常驻工作台仍占用相机。请先结束录制，停止旧工作台进程，再重新运行启动命令。')
            raise RuntimeError('相机已由其他进程占用，请先结束独立录制会话再打开工作台')
        configs=json.loads((ROOT/'config/cameras.json').read_text())
        cameras={}
        app=Workstation(cameras,port)
        local_hosts={f'127.0.0.1:{port}',f'localhost:{port}'}
        class Handler(http.server.BaseHTTPRequestHandler):
            protocol_version='HTTP/1.1'
            def log_message(self,*_):pass
            def reply(self,status,data=b'',mime='application/json',headers=()):
                self.send_response(status)
                self.send_header('Content-Type',mime)
                self.send_header('Content-Length',str(len(data)))
                self.send_header('Cache-Control','no-store')
                self.send_header('X-Content-Type-Options','nosniff')
                self.send_header('X-Frame-Options','DENY')
                for k,v in headers:self.send_header(k,str(v))
                self.end_headers()
                if data:
                    try:self.wfile.write(data)
                    except (BrokenPipeError,ConnectionResetError):pass
            def do_GET(self):
                if self.headers.get('Host') not in local_hosts:return self.reply(403)
                u=urlsplit(self.path)
                if u.path=='/api/ready':
                    return self.reply(200,json.dumps(dict(pid=os.getpid())).encode())
                if u.path=='/api/state':
                    return self.reply(200,json.dumps(app.state(),allow_nan=False).encode())
                if u.path in ('/','/app.js','/app.css'):
                    path=ASSETS/(u.path.strip('/') or 'index.html')
                elif u.path.startswith('/media/') and MEDIA.fullmatch(u.path[7:]):
                    path=DATA/u.path[7:]
                    if not path.resolve().is_relative_to(DATA.resolve()):return self.reply(404)
                elif u.path.startswith('/camera/') and u.path.endswith('.jpg'):
                    camera=cameras.get(u.path[8:-4])
                    if not camera:return self.reply(404)
                    after=parse_qs(u.query).get('after',[None])[0]
                    if after is not None and not re.fullmatch('[0-9]{1,16}',after):return self.reply(400)
                    frame=camera.latest(int(after) if after is not None else None)
                    if not frame:return self.reply(204)
                    seq,stamp,jpeg=frame
                    return self.reply(200,jpeg,'image/jpeg',[('X-Frame-Sequence',seq),('X-Monotonic-Ns',stamp)])
                else:return self.reply(404)
                if not path.is_file():return self.reply(404)
                self.reply(200,path.read_bytes(),mimetypes.guess_type(path)[0] or 'application/octet-stream')
            def do_POST(self):
                host=self.headers.get('Host')
                if (host not in local_hosts or self.headers.get('Origin')!='http://'+host
                        or self.headers.get('X-Quest-UI')!='1' or self.headers.get_content_type()!='application/json'):
                    self.close_connection=True
                    return self.reply(403)
                if self.path not in ('/api/start','/api/next','/api/redo','/api/stop','/api/replay'):
                    self.close_connection=True
                    return self.reply(404)
                try:
                    length=int(self.headers.get('Content-Length',0))
                    if not 0<length<=2048:
                        self.close_connection=True
                        raise ValueError('无效请求')
                    body=json.loads(self.rfile.read(length))
                    if not isinstance(body,dict):raise ValueError('无效请求内容')
                    result=app.action(self.path[5:],body)
                except (ValueError,RuntimeError,OSError,http.client.HTTPException) as exc:
                    return self.reply(409,json.dumps(dict(error=str(exc))).encode())
                self.reply(200,json.dumps(result).encode())
        server=scope.enter_context(http.server.ThreadingHTTPServer(('127.0.0.1',port),Handler))
        for config in configs:
            cam=CameraFeed(ROOT,config)
            cameras[config['name']]=cam
            scope.callback(cam.close)
        scope.callback(app.close)
        registry=STATE/'quest_dashboard.json'
        document(registry,dict(port=port,pid=os.getpid()))
        scope.callback(registry.unlink,missing_ok=True)
        def terminate(*_):raise KeyboardInterrupt
        signal.signal(signal.SIGTERM,terminate)
        print(f'OPEN NERO 采集工作台  http://127.0.0.1:{port}/',flush=True)
        server.serve_forever()
