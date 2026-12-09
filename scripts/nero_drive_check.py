"""Passive startup checks and operator-requested single-joint collision recovery."""
from contextlib import ExitStack, contextmanager
from dataclasses import dataclass
import fcntl
import math
import subprocess
import time
from typing import Optional

import can
from pyAgxArm import NeroFW
from nero_faults import DriverFaultMonitor
from nero_feedback import DRIVER_IDS, STATUS_ID
from nero_gripper import GRIPPER_ID, GripperFaultMonitor
from nero_readonly import ROOT, connect_guarded


@contextmanager
def observed_drives(channel):
    drives, grip = DriverFaultMonitor(), GripperFaultMonitor()
    def observe(frame):
        drives.observe(frame)
        grip.observe(frame)
    arm, guard = connect_guarded(channel, NeroFW.V121, receive_observer=observe)
    try:
        yield arm, guard, drives, grip
    finally:
        arm.disconnect()


class DriveFeedbackError(RuntimeError):
    def __init__(self, reason, *, wall_ages_s, ages_s=None):
        super().__init__(reason)
        self.feedback_ages_s = wall_ages_s if ages_s is None else ages_s
        self.wall_feedback_ages_s = wall_ages_s


def snapshot(arm, drives, grip, *, feedback_gate=None):
    status = arm.get_arm_status()
    states = drives.snapshot()
    latest = states['latest_drives']
    effector = grip.snapshot()
    now = time.time()
    stamps = {'controller':(STATUS_ID,status.timestamp if status is not None else None),
              'gripper':(GRIPPER_ID,(effector['latest'] or {}).get('kernel_timestamp_s'))}
    stamps.update({f'J{joint}_drive':(aid,latest.get(joint,{}).get('kernel_timestamp_s'))
                   for joint,aid in enumerate(DRIVER_IDS,1)})
    wall_ages = {key:now-stamp if stamp is not None and math.isfinite(stamp) else None
                 for key,(_,stamp) in stamps.items()}
    if status is None or set(latest) != set(range(1,8)) or not effector['latest']:
        raise DriveFeedbackError('关节、夹爪或控制器反馈不完整',wall_ages_s=wall_ages)
    ages = (wall_ages if feedback_gate is None else
            {key:feedback_gate.sample_timing(aid,stamp)[1] if wall_ages[key] is not None else None
             for key,(aid,stamp) in stamps.items()})
    if any(age is None or not -.005<=age<.2 for age in ages.values()):
        raise DriveFeedbackError('关节、夹爪或控制器反馈已过期',wall_ages_s=wall_ages,ages_s=ages)
    return dict(codes={j:p['foc_status_code'] for j,p in latest.items()},
                first_fault=states['first_fault'],gripper_fault=effector['first_fault'],
                gripper_enabled=effector['latest']['enabled'],arm_status=int(status.msg.arm_status),
                err_code=int(status.msg.err_code))


def read_drives(channel, duration=.4):
    with observed_drives(channel) as (arm, _, drives, grip):
        time.sleep(duration)
        return snapshot(arm, drives, grip)


@dataclass(frozen=True)
class DriveProblem:
    reason: str
    recovery_joint: Optional[int] = None


def recovery_problem(state, joint):
    codes=state['codes']
    if any(code for j,code in codes.items() if j!=joint) or state['gripper_enabled'] or state['gripper_fault']:
        return '需要本臂及夹爪失能、其余六关节和夹爪无报警'
    if state['err_code'] or state['arm_status'] not in (0,6,7):
        return '存在其他控制器异常，停止清错'
    fault=state['first_fault']
    if codes[joint]==0 and fault is None:
        if state['arm_status']==7:
            return '关节位已清零，但控制器仍报告碰撞，需进一步检查'
    elif (codes[joint]!=0x30 or fault is None or
          fault['foc_status_code']!=0x30 or fault['joint']!=joint):
        return '仅支持指定关节已失能且只报告碰撞及驱动错误的情形'
    return None


def startup_problem(state):
    fault=state['first_fault']
    if fault:
        joint=fault['joint']
        detail=f"J{joint} {fault['foc_status_hex']} {', '.join(fault['active_faults'])}"
        recovery_joint=None
        if fault['foc_status_code']==0x30:
            detail+='（失能后驱动仍报告碰撞，重新摆位不会清除锁存）'
            if recovery_problem(state,joint) is None and state['codes'][joint]==0x30:
                recovery_joint=joint
        return DriveProblem(detail,recovery_joint)
    if state['gripper_fault']:
        return DriveProblem('夹爪驱动报警 '+str(state['gripper_fault']['active_faults']))
    enabled=[bool(code&0x40) for code in state['codes'].values()]
    if any(enabled) and not all(enabled):
        return DriveProblem('仅部分关节使能')
    if state['err_code'] or state['arm_status'] not in ((0,) if any(enabled) else (0,6)):
        return DriveProblem(f"控制器状态 {state['arm_status']}，错误码 {state['err_code']}")
    return None


def check_channel(channel, show=False):
    try:
        state=read_drives(channel)
    except (OSError,RuntimeError,subprocess.SubprocessError,can.CanError) as exc:
        if show:print(channel,str(exc),flush=True)
        return DriveProblem(str(exc))
    problem=startup_problem(state)
    if show:
        enabled=sum(bool(code&0x40) for code in state['codes'].values())
        grip='使能' if state['gripper_enabled'] else '失能'
        detail=problem.reason if problem else '驱动预检正常'
        print(f'{channel}  关节使能 {enabled}/7，夹爪{grip}。{detail}',flush=True)
    return problem


def clear_collision(channel, joint):
    with ExitStack() as scope:
        for name in ('single_arm_executor',channel):
            lock=scope.enter_context((ROOT/'.state'/(name+'.motion.lock')).open('a'))
            try:fcntl.flock(lock,fcntl.LOCK_EX|fcntl.LOCK_NB)
            except BlockingIOError:raise RuntimeError('请先 stop 结束会话，再清除指定关节报警')
        with observed_drives(channel) as (arm,guard,drives,grip):
            time.sleep(.5)
            state=snapshot(arm,drives,grip)
            reason=recovery_problem(state,joint)
            if reason:
                raise RuntimeError(reason)
            if state['codes'][joint]==0:
                print(f'{channel} J{joint} 已失能且无驱动报警，未发送清错帧。')
                return 0
            sent=False
            def send_one(frame, timeout=None):
                nonlocal sent
                # V121 SDK serializes its default 500 in bytes 3:5. Byte 2
                # is zero, so the acceleration-setting operation is inactive.
                expected=bytes([joint,0,0,1,0xF4,0xAE,0,0])
                if (sent or frame.arbitration_id!=0x475 or bytes(frame.data)!=expected or
                        frame.is_extended_id or frame.is_fd or frame.is_error_frame or frame.is_remote_frame):
                    raise PermissionError('拒绝非本次单关节清错帧')
                sent=True
                return guard.sender(frame,timeout=timeout)
            comm=arm.get_context().get_comm()
            comm.send=send_one
            try:arm.clear_joint_error(joint)
            finally:comm.send=guard
            if not sent:raise RuntimeError('厂家接口未发送清错帧')
        time.sleep(.35)
        after=read_drives(channel,1.)
        problem=startup_problem(after)
        if problem or any(after['codes'].values()) or after['gripper_enabled']:
            detail=problem.reason if problem else after['codes']
            raise RuntimeError(f'单次清错后回读异常，停止重试。{detail}')
        print(f'{channel} J{joint} 已发送 1 帧厂家清错指令，复核七关节均为 0x00、夹爪失能。')
        return 0
