"""One camera owner, shared capture timestamps for the workstation and recorder."""
from collections import deque
from contextlib import contextmanager
import fcntl
import http.client
import json
import threading
import time


@contextmanager
def camera_owner(state):
    with (state/'quest_cameras.lock').open('a') as lock:
        fcntl.flock(lock,fcntl.LOCK_EX|fcntl.LOCK_NB)
        yield


class CameraFeed:
    def __init__(self, root, config):
        self.root, self.config = root, config
        self.condition = threading.Condition()
        self.frame = None
        self.stamps = deque(maxlen=20)
        self.error = ''
        self.stop = threading.Event()
        self.thread = threading.Thread(target=self.capture,daemon=True)
        self.thread.start()

    def capture(self):
        from rgb_cameras import Source
        sequence = 0
        while not self.stop.is_set():
            source = None
            try:
                source = Source(self.root,self.config)
                last = 0
                started = time.monotonic()
                while not self.stop.wait(.012):
                    if source.process.poll() is not None:
                        raise RuntimeError('相机采集进程已退出')
                    if time.monotonic()-(source.last_frame_monotonic or started) > (2 if last else 6):
                        raise RuntimeError('等待相机新帧超时')
                    if not source.timed:continue
                    current,stamp,jpeg = source.timed[-1]
                    if current==last:continue
                    sequence += current-last
                    last = current
                    with self.condition:
                        self.frame = sequence,stamp,jpeg
                        self.stamps.append(stamp)
                        self.error = ''
                        self.condition.notify_all()
            except (OSError,RuntimeError) as exc:
                self.error = str(exc)
            finally:
                if source:source.close()
            self.stop.wait(1)

    def latest(self,after):
        with self.condition:
            if after is not None:
                self.condition.wait_for(lambda:self.frame and self.frame[0]>after,timeout=.45)
            frame=self.frame
            if not frame or (after is not None and frame[0]<=after) or time.monotonic_ns()-frame[1]>1_000_000_000:
                return None
            return frame

    def status(self):
        with self.condition:
            stamps=list(self.stamps)
            frame=self.frame
        age=(time.monotonic_ns()-frame[1])/1e9 if frame else None
        hz=(len(stamps)-1)*1e9/(stamps[-1]-stamps[0]) if len(stamps)>1 else None
        return dict(name=self.config['name'],serial=self.config['serial'],size=[self.config['width'],self.config['height']],
                    seq=frame[0] if frame else 0,age=age,live=age is not None and age<1,hz=hz,error=self.error)

    def close(self):
        self.stop.set()
        self.thread.join(5)


class SharedSource:
    """Read the workstation's original JPEGs, sequence numbers and host capture times."""
    def __init__(self,port,name):
        self.port,self.name=port,name
        self.timed=deque(maxlen=1)
        self.count=0
        self.last_frame_monotonic=0.
        self.error=None
        self.stop=threading.Event()
        self.thread=threading.Thread(target=self.read,daemon=True)
        self.thread.start()

    def read(self):
        conn=http.client.HTTPConnection('127.0.0.1',self.port,timeout=2)
        try:
            while not self.stop.is_set():
                conn.request('GET',f'/camera/{self.name}.jpg?after={self.count}')
                response=conn.getresponse()
                jpeg=response.read()
                if response.status==204:continue
                if response.status!=200:raise RuntimeError('camera preview service unavailable')
                seq=int(response.getheader('X-Frame-Sequence'))
                stamp=int(response.getheader('X-Monotonic-Ns'))
                if seq<=self.count or not 0<=(time.monotonic_ns()-stamp)<1_000_000_000:
                    raise RuntimeError('shared camera frame stale or out of order')
                self.timed.append((seq,stamp,jpeg))
                self.last_frame_monotonic=stamp/1e9
                self.count=seq
        except (OSError,ValueError,TypeError,RuntimeError,http.client.HTTPException) as exc:
            self.error=str(exc)
        finally:
            conn.close()

    def close(self):
        self.stop.set()
        self.thread.join(3)


def recorder_source(scope,root,*,dashboard_port=None):
    from rgb_cameras import Source
    if dashboard_port is not None:
        return lambda config:SharedSource(dashboard_port,config['name'])
    state=root/'.state'
    try:
        scope.enter_context(camera_owner(state))
    except BlockingIOError:
        try:
            port=json.loads((state/'quest_dashboard.json').read_text())['port']
        except (OSError,KeyError,ValueError) as exc:
            raise RuntimeError('三路相机已有采集进程占用') from exc
        return lambda config:SharedSource(port,config['name'])
    return lambda config:Source(root,config)


def capture_failure(source):
    return source.error if isinstance(source,SharedSource) else source.process.poll()


def recording_frame(source,clock=time.monotonic):
    if capture_failure(source) is not None or not source.timed:return None
    frame=source.timed[-1]
    return frame if 0<=clock()-frame[1]*1e-9<=1. else None
