"""Align Quest tracking space to the OPEN NERO stand with three bimanual strokes."""
from collections import deque
from contextlib import ExitStack
from datetime import datetime
import fcntl
import hashlib
import json
import os
import queue
import subprocess
import time
from xml.etree import ElementTree

import numpy as np
from scipy.spatial.transform import Rotation
from pyAgxArm import NeroFW

from nero_readonly import connect_guarded
from nero_safe_teleop import Model
from quest_episode import document
from quest_session import ROOT, SCRIPTS, STATE, CHANNELS, transport
from quest_stance import operator_basis

MOUNT_FILE = ROOT/'config/dual_nero.xacro'
# Facing the front, the viewer's left arm is the manufacturer's right arm.
MOUNTS = {'can1': 'right_arm_joint', 'can0': 'left_arm_joint'}
# Columns are operator right, up, back (toward the chest), in stand coordinates.
STAND_FROM_OPERATOR = np.array([[0.,0.,1.],[1.,0.,0.],[0.,1.,0.]])
# Both hands in order left then right. Coordinates are right, up, back.
STROKES = np.array([[[-1.,0,0],[1.,0,0]], [[0,-1.,0],[0,-1.,0]], [[0,0,-1.],[0,0,-1.]]])
LABELS = ('胸前起点','向两侧展开','向脚方向下移','向胸前推出')


def installed_mounts():
    tree = ElementTree.parse(MOUNT_FILE)
    result = {}
    for ch, name in MOUNTS.items():
        joint = tree.find(f"./joint[@name='{name}'][@type='fixed']")
        if joint is None or joint.find('parent').get('link') != 'base_link':
            raise ValueError(f'missing stand mounting joint {name}')
        origin = joint.find('origin')
        transform = np.eye(4)
        transform[:3,:3] = Rotation.from_euler('xyz', np.fromstring(origin.get('rpy'),sep=' ')).as_matrix()
        transform[:3,3] = np.fromstring(origin.get('xyz'),sep=' ')
        result[ch] = transform
    return result


def unit(x):
    lengths = np.linalg.norm(x,axis=-1,keepdims=True)
    if not np.isfinite(lengths).all() or np.min(lengths) < 1.e-5:
        raise ValueError('方向向量太短')
    return x/lengths


def fit_strokes(points):
    points = np.asarray(points,dtype=float)
    if points.shape != (4,2,3) or not np.isfinite(points).all():
        raise ValueError('需要双手各四个有效端点')
    delta = np.diff(points,axis=0)
    lengths = np.linalg.norm(delta,axis=2)
    if np.any((lengths < .085) | (lengths > .65)):
        raise ValueError('单手位移须在 8.5–65 cm 之间')
    directions = unit(delta).reshape(-1,3)
    expected = STROKES.reshape(-1,3)
    u, _, vt = np.linalg.svd(directions.T @ expected)
    if np.linalg.det(u @ vt) < 0:
        raise ValueError('三段动作构成镜像，请检查左右手及推出方向')
    rotation = u @ vt
    errors = np.degrees(np.arccos(np.clip(np.sum((expected@rotation.T)*directions,axis=1),-1,1))).reshape(3,2)
    if errors.max() > 15:
        raise ValueError(f'三轴动作偏斜过大，各手角残差 deg {errors.round(1).tolist()}')
    # The Quest floor frame and the vertical stand share gravity. Prefer the
    # exact room vertical over any small diagonal component of a human stroke.
    # Refuse a tilted/unexpected tracking frame instead of assuming its axes.
    gravity = np.array([0.,1.,0.])
    if rotation[:,1] @ gravity < np.cos(np.radians(15.)):
        raise ValueError('下移动作与 Quest 房间重力轴不一致')
    lateral = directions[1]-directions[0]
    forward = directions[4]+directions[5]
    right = lateral + np.cross(forward,gravity)
    right = unit(right-gravity*(right@gravity))
    rotation = np.column_stack([right,gravity,np.cross(right,gravity)])
    errors = np.degrees(np.arccos(np.clip(np.sum((expected@rotation.T)*directions,axis=1),-1,1))).reshape(3,2)
    if errors.max() > 15.:
        raise ValueError(f'与立柱竖直约束的角残差 deg {errors.round(1).tolist()}')
    return rotation, lengths, errors


class GestureCapture:
    def __init__(self):
        self.window = deque()
        self.points = []
        self.timestamps = []
        self.reason = ''
        self.count = 0

    def sample(self,t,pair):
        if self.window and t-self.window[-1][0] > .3:
            self.window.clear()
        self.window.append((t,pair))
        while t-self.window[0][0] > .65:
            self.window.popleft()
        if len(self.window)<8 or t-self.window[0][0]<.50:
            return
        samples = np.array([p for _,p in self.window])
        center = np.median(samples,axis=0)
        if np.max(np.linalg.norm(samples-center,axis=2))>.012:
            return
        n = len(self.points)
        if n == 0:
            if not .20 <= np.linalg.norm(center[1]-center[0]) <= .60 or abs(center[1,1]-center[0,1])>.10:
                return
        else:
            delta = center-self.points[-1]
            lengths = np.linalg.norm(delta,axis=1)
            if n==1 and np.max(lengths)>.035 and .20<=np.linalg.norm(center[1]-center[0])<=.55:
                # Repositioning into the chest start, before any outward stroke.
                if np.linalg.norm(center[1]-center[0]) <= np.linalg.norm(self.points[0][1]-self.points[0][0])+.035 and abs(center[1,1]-center[0,1])<.10:
                    self.points[0],self.timestamps[0]=center,t
                    return
            if np.min(lengths)<.085 or np.max(lengths)>.65:
                return
            axes = unit(delta)
            alignment = float(axes[0]@axes[1])
            if n==1:
                span = unit(self.points[0][1]-self.points[0][0])
                if alignment>-.75 or min(axes[1]@span,-axes[0]@span)<.75:
                    return
            elif n==2:
                if alignment<.8 or max(axes[:,1])>-.82:
                    return
            else:
                try:
                    fit_strokes(self.points+[center])
                except ValueError as exc:
                    self.reason = str(exc)
                    return
        self.points.append(center)
        self.timestamps.append(t)
        self.window.clear()
        print(f'{n+1}/4 已记录 {LABELS[n]}',flush=True)


def robot_snapshot(model,mounts,arms):
    out = {}
    for ch,arm in arms.items():
        msg = arm.get_joint_angles()
        if msg is None or not 0<=time.time()-msg.timestamp<.20:
            raise RuntimeError(f'{ch} encoder feedback is stale')
        q = np.asarray(msg.msg)
        base_tcp = model.pose(q).homogeneous
        out[ch] = dict(q_rad=q.tolist(),base_from_tcp=base_tcp.tolist(),
                       stand_from_tcp=(mounts[ch]@base_tcp).tolist(),feedback_unix_s=msg.timestamp)
    return out


def mounted_alignment(mounts,snapshot,rot,heading):
    rotations = {ch:mount[:3,:3].T@STAND_FROM_OPERATOR for ch,mount in mounts.items()}
    return dict(created=datetime.now().astimezone().isoformat(),input_frame='webxr_local_floor',
                operator_axes=['right','up','back'],hand_order=['left','right'],mount_joints=MOUNTS,
                mount_sha256=hashlib.sha256(MOUNT_FILE.read_bytes()).hexdigest(),
                stand_from_base={c:m.tolist() for c,m in mounts.items()},robot_snapshot=snapshot,
                base_from_operator={c:r.tolist() for c,r in rotations.items()},
                quest_from_operator=rot.tolist(),operator_from_span=(rot.T@heading).tolist(),
                base_from_calibration_quest={c:(r@rot.T).tolist() for c,r in rotations.items()})


def measured_span(rows):
    """An explicitly marked level chest pose supplies heading; local-floor supplies gravity."""
    if len(rows)<8 or (rows[-1]['t_ns']-rows[0]['t_ns'])*1.e-9<.5:
        raise ValueError('需要连续半秒以上的双手胸前姿势')
    pairs=[]
    for row in rows:
        poses=row['poses']
        if not {'head','l','r'}<=poses.keys() or not all(row['buttons'].get(k) for k in ('A','X')):
            raise ValueError('该标记窗口需要两手柄同时在胸前按键且具有房间追踪')
        pairs.append(np.array([np.asarray(poses[k])[:3,3] for k in ('l','r')]))
    if len({r['generation'] for r in rows})!=1 or np.max(np.diff([r['t_ns'] for r in rows]))>200_000_000:
        raise ValueError('姿势窗口内发生断流或参考空间变化')
    center=np.median(pairs,axis=0)
    if np.max(np.linalg.norm(pairs-center,axis=2))>.025:
        raise ValueError('请保持胸前姿势静止')
    basis=operator_basis_from_points(center)
    deviation=[np.degrees(np.arccos(np.clip(operator_basis_from_points(p)[:,0]@basis[:,0],-1,1))) for p in pairs]
    if max(deviation)>3.:
        raise ValueError('双手横向基线方向不稳定')
    return basis,dict(samples=len(rows),start_ns=rows[0]['t_ns'],end_ns=rows[-1]['t_ns'],
                      generation=rows[0]['generation'],span_m=(center[1]-center[0]).tolist(),
                      max_heading_deviation_deg=max(deviation))


def calibrate(mode):
    from quest_world import world_session, WorldReader, shared_input
    model = Model()
    mounts = installed_mounts()
    with ExitStack() as scope:
        for name in ('single_arm_executor',*CHANNELS):
            lock = scope.enter_context((STATE/(name+'.motion.lock')).open('a'))
            fcntl.flock(lock,fcntl.LOCK_EX|fcntl.LOCK_NB)
        os.environ.update(transport(mode))
        serial = os.environ['QUEST_USB_SERIAL'] if not os.environ['QUEST_IP'] else os.environ['QUEST_IP']+':5555'
        shell = [str(SCRIPTS/'adb.sh'),'-s',serial,'shell']
        if not shared_input():
            subprocess.run(shell+['input','keyevent','KEYCODE_WAKEUP'],check=True,timeout=6)
            broadcast = shell+['am','broadcast','-a']
            subprocess.run(broadcast+['com.oculus.vrpowermanager.prox_close'],check=True,timeout=6)
            scope.callback(subprocess.run,broadcast+['com.oculus.vrpowermanager.automation_disable'],timeout=6)
        arms = {}
        for ch in CHANNELS:
            arm,_ = connect_guarded(ch,NeroFW.V121,False)
            scope.callback(arm.disconnect)
            arms[ch] = arm
        time.sleep(.35)
        for ch,arm in arms.items():
            flags = arm.get_joints_enable_status_list()
            if flags is None or len(flags)!=7 or any(flags):
                raise RuntimeError(f'{ch} 关节未全部失能 {flags}')
        snapshot = robot_snapshot(model,mounts,arms)
        report = ROOT/'reports'/f'quest_strokes_{datetime.now():%Y%m%d_%H%M%S}'
        report_path = report.with_suffix('.json')
        trace_path = report.with_suffix('.jsonl')
        log = scope.enter_context(trace_path.open('x',buffering=1))
        pending = queue.SimpleQueue()
        reader = WorldReader(scope.enter_context(world_session(os.environ)))
        reader.packet_sink = lambda seq,t,poses,buttons: pending.put((seq,t,poses,buttons,reader.packet()[-1]))
        scope.callback(reader.stop)
        reader.run()
        print('标定就绪，双臂 CAN 只读。胸前静止、左右展开、下移、前推，每段停 2 秒。',trace_path,flush=True)
        capture = GestureCapture()
        generation = None
        deadline = time.monotonic()+900
        document(report_path,dict(stages=0,two_hand_packets=0,trace=str(trace_path)))
        while len(capture.points)<4 and time.monotonic()<deadline:
            try:
                seq,t,poses,buttons,gen = pending.get(timeout=.25)
            except queue.Empty:
                if reader.error:
                    raise RuntimeError('Quest stream failed: '+reader.error)
                continue
            if generation != gen:
                capture = GestureCapture()
                generation = gen
            log.write(json.dumps(dict(seq=seq,t_ns=round(t*1e9),generation=gen,buttons=buttons,
                                       poses={k:v.tolist() for k,v in poses.items()}),separators=(',',':'))+'\n')
            if not {'l','r'}<=poses.keys():
                capture.window.clear()
                continue
            capture.count += 1
            count = len(capture.points)
            capture.sample(t,np.array([poses[k][:3,3] for k in ('l','r')]))
            if len(capture.points)!=count or seq%100==0:
                document(report_path,dict(stages=len(capture.points),two_hand_packets=capture.count,
                                          reason=capture.reason,trace=str(trace_path),generation=gen))
        if len(capture.points)<4:
            raise RuntimeError(f'标定超时，已取 {len(capture.points)}/4 个端点。{capture.reason} 详情 {report_path}')
        if not reader.visible or time.monotonic()-reader.packet()[3]>.3:
            raise RuntimeError('Quest immersive tracking is not visible/fresh')
        rot,lengths,errors = fit_strokes(capture.points)
        heading = operator_basis_from_points(capture.points[0])
        result=mounted_alignment(mounts,snapshot,rot,heading)
        result.update(method='dual_nero_three_strokes_v1',source_points_m=np.asarray(capture.points).tolist(),
                      t_monotonic_s=capture.timestamps,stroke_lengths_m=lengths.tolist(),
                      angle_residuals_deg=errors.tolist(),two_hand_packets=capture.count,trace=str(trace_path))
        document(report_path,result)
        document(ROOT/'config/quest_axes.json',result)
        print('已保存',report_path,'角残差 deg',errors.round(2).tolist(),flush=True)


def operator_basis_from_points(pair):
    left,right = np.eye(4),np.eye(4)
    left[:3,3],right[:3,3] = pair
    return operator_basis({'l':left,'r':right})
