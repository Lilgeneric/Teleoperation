"""Measure operator forward in the current Quest reference space, without moving a robot."""
from collections import deque
import fcntl
import json
import math
from pathlib import Path
import time

import numpy as np

from quest_world import heading_identity, room_identity


CACHE = Path(__file__).resolve().parents[1]/'.state/quest_heading.json'
INSTRUCTION = ('头显保持日常佩戴角度，身体与头显朝前并保持静止。双手胸前同高同深、相距约 35 cm。左手停住，松开 X/A，'
               '按住右 B，右手朝立柱水平直推约 15 cm，停半秒，在终点松 B。')


def stroke_basis(start, end):
    span = start[1] - start[0]
    delta = end[1] - start[1]
    if not np.isfinite([start, end]).all():
        raise ValueError('位姿无效')
    span_horizontal = span.copy()
    span_horizontal[1] = 0
    if np.linalg.norm(span_horizontal) < .18 or abs(span[1]) > .12:
        raise ValueError('起点双手须同高同深并水平分开')
    if np.linalg.norm(end[0] - start[0]) > .04:
        raise ValueError('前推期间请保持左手静止')
    forward = delta.copy()
    forward[1] = 0
    length = np.linalg.norm(forward)
    if not .085 <= length <= .45 or abs(delta[1]) > .30*length:
        raise ValueError('右手须朝立柱水平前推约 15 cm')
    forward /= length
    up = np.array([0., 1., 0.])
    right = np.cross(forward, up)
    agreement = right @ span_horizontal / np.linalg.norm(span_horizontal)
    if agreement < math.cos(math.radians(25)):
        raise ValueError('前推与起点左右手连线不正交或方向相反，请面向立柱重做')
    return np.column_stack((right, up, -forward))


def measured_basis(points, horizontal_strokes=None):
    basis = stroke_basis(*points)
    if horizontal_strokes is None:
        return basis
    # Explicitly labelled bimanual forward and outward strokes. Each hand and
    # direction casts one vote, irrespective of distance or sampling rate.
    delta = np.array([horizontal_strokes[k] for k in ('forward_m','outward_m')],dtype=float)
    if delta.shape != (2,2,3) or not np.isfinite(delta).all():
        raise ValueError('需要两臂各一条前推及向外位移')
    vertical = delta[:,:,1].copy()
    delta[:,:,1] = 0.
    lengths = np.linalg.norm(delta,axis=2)
    if np.any((lengths < .03) | (lengths > .65) | (abs(vertical) > .35*lengths)):
        raise ValueError('双手水平复核行程无效')
    forward, outward = delta / lengths[:,:,None]
    up = basis[:,1]
    votes = np.vstack((forward,np.cross(up,-outward[0]),np.cross(up,outward[1])))
    if np.min(votes @ -basis[:,2]) < math.cos(math.radians(25)):
        raise ValueError('前推、向外和右 B 标定方向不一致')
    mean = votes.mean(axis=0)
    mean /= np.linalg.norm(mean)
    if np.min(votes @ mean) < math.cos(math.radians(10)):
        raise ValueError('双手复核方向分散，请重测')
    return np.column_stack((np.cross(mean,up),up,-mean))


def read_heading(path, room):
    try:
        record = json.loads(path.read_text())
        stored = heading_identity(record) if len(room)==3 else room_identity(record)
        if stored != room or record['method'] != 'right_hand_forward_v1':
            return None
        points = np.asarray(record['points_m'], dtype=float)
        if points.shape != (2,2,3):
            return None
        return measured_basis(points,record.get('horizontal_strokes'))
    except (FileNotFoundError, ValueError, TypeError, KeyError):
        return None


def read_head_mount(path):
    """Operator-from-head rotation measured at neutral, portable across XR spaces."""
    try:
        record=json.loads(path.read_text())
        if record['method']!='right_hand_forward_v1':
            return None
        head=np.asarray(record['calibration_world_from_head'],dtype=float)
        if (head.shape!=(3,3) or not np.isfinite(head).all()
                or not np.allclose(head.T@head,np.eye(3),atol=1e-5)
                or not np.isclose(np.linalg.det(head),1.,atol=1e-5)):
            return None
        points=np.asarray(record['points_m'],dtype=float)
        if points.shape!=(2,2,3):
            return None
        operator=measured_basis(points,record.get('horizontal_strokes'))
        return operator.T @ head
    except (FileNotFoundError, TypeError, KeyError, ValueError):
        return None


def save_heading(path, room, points, replace, horizontal_strokes=None, head_rotation=None):
    from quest_episode import document
    with path.with_suffix('.lock').open('a') as lock:
        fcntl.flock(lock, fcntl.LOCK_EX)
        # Concurrent workers adopt the first accepted measurement for this room.
        existing = read_heading(path, room)
        if existing is not None and not replace and (head_rotation is None or read_head_mount(path) is not None):
            return existing
        basis = measured_basis(points,horizontal_strokes)
        record = dict(method='right_hand_forward_v1', room_id=room[0], room_revision=room[1],
                      points_m=np.asarray(points).tolist(), quest_from_operator=basis.tolist())
        if len(room)==3:
            record['heading_epoch'] = room[2]
        if head_rotation is not None:
            record['calibration_world_from_head'] = head_rotation.tolist()
        if horizontal_strokes is not None:
            record['horizontal_strokes'] = horizontal_strokes
        document(path,record)
        return basis


class ForwardStroke:
    def __init__(self):
        self.reset()

    def reset(self):
        self.start = None
        self.start_head = None
        self.released = False
        self.last_t = None
        self.end_window = deque()

    def sample(self, poses, buttons, t):
        if (not all(k in poses for k in ('l','r')) or buttons.get('A') or buttons.get('X')
                or buttons.get('Y')):
            self.reset()
            return None, '请让头显看到双手并松开 A、X、Y。'+INSTRUCTION
        if self.last_t is not None and (t < self.last_t or t-self.last_t > .10):
            self.reset()
        if t == self.last_t:
            return None, None
        self.last_t = t
        pair = np.stack([poses[k][:3,3] for k in ('l','r')])
        if self.start is None:
            if not buttons.get('B'):
                self.released = True
                return None, INSTRUCTION
            if not self.released:
                return None, '请先松开右 B，再开始。'+INSTRUCTION
            self.start = pair
            self.start_head = poses['head'].copy() if 'head' in poses else None
        if self.start_head is not None:
            head=poses.get('head')
            if (head is None or np.linalg.norm(head[:3,3]-self.start_head[:3,3])>.05 or
                    np.sum(head[:3,:3]*self.start_head[:3,:3])<1+2*math.cos(math.radians(8))):
                self.reset()
                return None,'本次安装标定期间请保持头显和身体静止，松开 B 后重做。'
        self.end_window.append((t,pair))
        while self.end_window[0][0] < t-.25:
            self.end_window.popleft()
        if buttons.get('B'):
            return None, '右手朝立柱水平前推，在终点停半秒再松 B。'
        start = self.start
        window = np.stack([p for _,p in self.end_window])
        span_s = t-self.end_window[0][0]
        self.reset()
        self.released = True
        end = np.median(window,axis=0)
        try:
            if span_s < .12 or np.max(np.linalg.norm(window-end,axis=2)) > .02:
                raise ValueError('请在终点停半秒再松 B')
            stroke_basis(start,end)
        except ValueError as exc:
            return None, str(exc)+'。'+INSTRUCTION
        return (start,end), None


class RoomHeading:
    """Reuse the head mounting rotation, but re-arm the clutch in each tracking epoch."""
    def __init__(self, base_from_operator, signs=(1,1,1), cache=CACHE):
        self.base_from_operator = base_from_operator
        self.signs = signs
        self.cache = cache
        self.translation_basis = None
        self.room = None
        self.basis = None
        self.source = None
        self.next_read = 0.
        self.stroke = ForwardStroke()

    def select(self, room):
        if room is not None and room != self.room:
            self.room = room
            self.basis = None
            self.translation_basis = None
            self.source = None
            self.next_read = 0.
            self.stroke.reset()
            return True
        return False

    def align(self, transforms, buttons, received):
        if not self.room or not self.room[0]:
            self.stroke.reset()
            return '等待 Quest 房间标识，请使用当前版本手柄追踪页面'
        if 'head' not in transforms:
            self.stroke.reset()
            return '等待和手柄同帧的真实头显位姿'
        mount = None
        if received >= self.next_read and not any(buttons.get(k) for k in ('A','B','X','Y')):
            self.next_read = received+.20
            mount = read_head_mount(self.cache)
        if mount is None:
            points, prompt = self.stroke.sample(transforms,buttons,received)
            if points is None:
                return prompt or '等待新的 Quest 位姿帧'
            save_heading(self.cache,self.room,points,replace=False,head_rotation=transforms['head'][:3,:3])
            mount = read_head_mount(self.cache)
            if mount is None:
                return '头显安装方向未确认，请重做右 B 前推'
            self.source = 'forward_stroke'
        else:
            self.source = 'saved_head_mount'
        self.basis = self.base_from_operator @ mount
        self.translation_basis = (self.base_from_operator * self.signs) @ mount
        return None


def calibrate_heading(transport):
    from quest_session import STATE, input_transport
    from quest_world import WorldReader, ensure_input, shared_input
    with (STATE/'single_arm_executor.motion.lock').open('a') as lock:
        try:
            fcntl.flock(lock, fcntl.LOCK_EX|fcntl.LOCK_NB)
        except BlockingIOError:
            raise RuntimeError('请先结束当前遥操会话，再重新标定站位')
        endpoint = shared_input() if transport == 'auto' else None
        reader = WorldReader(endpoint or ensure_input(input_transport(transport)))
        reader.run()
        stroke = ForwardStroke()
        previous = None
        last_notice = None
        print('只采集 Quest 输入。'+INSTRUCTION,flush=True)
        try:
            while True:
                poses,buttons,_,t,generation,_,room = reader.control_packet('r')
                if (room,generation) != previous:
                    stroke.reset()
                    previous = (room,generation)
                if not room or not room[0] or time.monotonic()-t > .10:
                    stroke.reset()
                    points, notice = None, '等待带房间标识的 Quest 实时位姿'
                elif 'head' not in poses:
                    stroke.reset()
                    points,notice=None,'等待真实头显位姿'
                else:
                    points, notice = stroke.sample(poses,buttons,t)
                if points is not None:
                    basis = save_heading(CACHE,room,points,replace=True,head_rotation=poses['head'][:3,:3])
                    print('双臂站位已保存。Quest 房间中的正前方',(-basis[:,2]).round(4).tolist(),flush=True)
                    return 0
                if notice and notice != last_notice:
                    print(notice,flush=True)
                    last_notice = notice
                time.sleep(.012)
        finally:
            reader.stop()
