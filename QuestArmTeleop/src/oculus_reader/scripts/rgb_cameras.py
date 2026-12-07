#!/usr/bin/env python3
"""Initialize native capture before ROS/DDS; publish three bounded latest-frame queues."""
import signal
from collections import deque
import json
import os
from pathlib import Path
import subprocess
import threading
import time



class Source:
    def __init__(self, root, config):
        self.name = config['name']
        self.latest = deque(maxlen=1)
        self.timed = deque(maxlen=1)
        self.count = 0
        self.last_frame_monotonic = 0.0
        self.stop = threading.Event()
        self.log = (root/'reports'/f'{self.name}_capture.log').open('a')
        env=dict(os.environ)
        env['LD_LIBRARY_PATH']=str(root/'.tools/usr/lib/x86_64-linux-gnu')+':'+env.get('LD_LIBRARY_PATH','')
        self.process=subprocess.Popen([
            str(root/'.tools/usr/bin/v4l2-ctl'),'-d',config['device'],
            '--set-ctrl=exposure_dynamic_framerate=0',
            f"--set-fmt-video=width={config['width']},height={config['height']},pixelformat=MJPG",
            f"--set-parm={config['fps']}", '--stream-mmap=4','--stream-to=-',
        ],stdout=subprocess.PIPE,stderr=self.log,env=env,start_new_session=True)
        self.thread=threading.Thread(target=self.read,daemon=True)
        self.thread.start()

    def read(self):
        buffer=bytearray()
        while not self.stop.is_set():
            chunk=self.process.stdout.read1(65536)
            if not chunk:return
            buffer.extend(chunk)
            while True:
                start=buffer.find(b'\xff\xd8')
                if start<0:
                    if not self.count and len(buffer)>2 and buffer.isascii():
                        self.log.write(buffer.decode('ascii',errors='replace'))
                        self.log.flush()
                    if len(buffer)>2:del buffer[:-2]
                    break
                end=buffer.find(b'\xff\xd9',start+2)
                if end<0:
                    if start:del buffer[:start]
                    if len(buffer)>8*1024*1024:buffer.clear()
                    break
                jpeg=bytes(buffer[start:end+2]);del buffer[:end+2]
                self.count+=1
                self.last_frame_monotonic=time.monotonic()
                self.timed.append((self.count,round(self.last_frame_monotonic*1e9),jpeg))
                self.latest.append((self.count,time.time_ns(),jpeg))

    def close(self):
        self.stop.set()
        if self.process.poll() is None:
            self.process.terminate()
            try:self.process.wait(timeout=2)
            except subprocess.TimeoutExpired:self.process.kill();self.process.wait()
        self.thread.join(timeout=2)
        self.process.stdout.close()
        self.log.close()


def make_node(sources):
    from rclpy.node import Node
    from sensor_msgs.msg import CompressedImage
    class Cameras(Node):
        def __init__(self,sources):
            super().__init__('rgb_cameras')
            self.sources=sources
            self.started=time.monotonic()
            self.last={s.name:0 for s in sources}
            self.publishers_={s.name:self.create_publisher(CompressedImage,
                f'/teleop/dryrun/cameras/{s.name}/image_raw/compressed',5) for s in sources}
            self.timer=self.create_timer(0.02,self.tick)
            self.get_logger().info('RGB sources: '+', '.join(s.name for s in sources))
    
        def tick(self):
            for source in self.sources:
                if source.process.poll() is not None:
                    raise RuntimeError(f"Camera process exited: {source.name}")
                if time.monotonic()-self.started>3 and time.monotonic()-source.last_frame_monotonic>1:
                    raise RuntimeError(f"Camera stream lost: {source.name}")
                if not source.latest:
                    continue
                sequence,stamp,jpeg=source.latest[-1]
                if sequence==self.last[source.name]:
                    continue
                self.last[source.name]=sequence
                msg=CompressedImage()
                msg.header.stamp.sec=stamp//1000000000
                msg.header.stamp.nanosec=stamp%1000000000
                msg.header.frame_id=source.name+'_optical_frame'
                msg.format='jpeg';msg.data=jpeg
                self.publishers_[source.name].publish(msg)
    
    return Cameras(sources)

def main():
    root=Path(os.environ['TELEOP_ROOT'])
    sources=[];node=None;rclpy_module=None
    try:
        # Fork/initialize the V4L2 capture processes before rclpy.init installs
        # DDS threads and signal handlers. The raw three-camera path is verified.
        for config in json.loads((root/'config/cameras.json').read_text()):
            for attempt in range(3):
                source=Source(root,config)
                sources.append(source)
                deadline=time.monotonic()+3.0
                while source.count < 2 and time.monotonic()<deadline:
                    time.sleep(0.02)
                if source.count>=2:
                    break
                sources.pop().close()
            else:
                raise RuntimeError(f"No live frames from {config['name']}")
        time.sleep(0.8)
        import rclpy as rclpy_module
        from rclpy.signals import SignalHandlerOptions
        rclpy_module.init(signal_handler_options=SignalHandlerOptions.NO)
        node=make_node(sources);rclpy_module.spin(node)
    except KeyboardInterrupt:pass
    finally:
        # The ROS launcher can forward SIGINT after the terminal already delivered it.
        signal.signal(signal.SIGINT, signal.SIG_IGN)
        print('Native frame counts:',{s.name:s.count for s in sources},flush=True)
        if node is not None:
            print('Latest published sequences:',node.last,flush=True)
            node.destroy_node()
        for source in sources:source.close()
        if rclpy_module is not None and rclpy_module.ok():rclpy_module.shutdown()


if __name__=='__main__':main()
