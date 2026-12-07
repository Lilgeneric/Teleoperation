"""Disable the seven joints once on a mechanically supported NERO."""
import argparse
from contextlib import ExitStack
from datetime import datetime
import fcntl
import json
from pathlib import Path
import time

import can

from nero_readonly import ROOT, validate_transport


def drive_flags(bus, after):
    states={}
    until=time.monotonic()+2
    while time.monotonic()<until:
        msg=bus.recv(timeout=.05)
        if (msg is not None and not (msg.is_error_frame or msg.is_remote_frame or msg.is_extended_id)
                and len(msg.data)==8 and 0x261<=msg.arbitration_id<=0x267
                and msg.timestamp>after):
            states[msg.arbitration_id-0x260]=msg.data[5]
            if len(states)==7:
                return states
    raise RuntimeError(f'incomplete drive feedback {states}')


def grip_feedback(bus, after):
    until=time.monotonic()+1
    while time.monotonic()<until:
        msg=bus.recv(timeout=.05)
        if (msg and msg.arbitration_id==0x2a8 and len(msg.data)==8 and msg.timestamp>after
                and not (msg.is_extended_id or msg.is_remote_frame or msg.is_error_frame)):
            return msg.data[6],msg.data[7]
    raise RuntimeError('missing fresh gripper feedback')


def disable(channel, gripper=False, gripper_only=False):
    validate_transport(channel)
    with ExitStack() as scope:
        for name in ('single_arm_executor',channel):
            lock=scope.enter_context((ROOT/'.state'/(name+'.motion.lock')).open('a'))
            fcntl.flock(lock,fcntl.LOCK_EX|fcntl.LOCK_NB)
        bus=scope.enter_context(can.Bus(interface='socketcan',channel=channel,
            can_filters=[{'can_id':i,'can_mask':0x7ff,'extended':False} for i in [*range(0x261,0x268),0x2a8]]))
        initial=drive_flags(bus,time.time())
        frame=can.Message(arbitration_id=0x471,is_extended_id=False,data=bytes.fromhex('0801000000000000'))
        sent=any(code&0x40 for code in initial.values())
        if sent and gripper_only:
            raise RuntimeError("joints unexpectedly enabled; verify support before joint shutdown")
        if sent:
            bus.send(frame,timeout=.05)
        grip_sent=False
        if gripper:
            code,mode=grip_feedback(bus,time.time())
            if code&0x40:
                if mode not in (0,1):
                    raise RuntimeError(f'unknown gripper feedback mode {mode}')
                # On this effector the lower disable status bits are zero;
                # width and angle modes use 0x00 and 0x04 respectively.
                payload=bytes(6)+bytes([4 if mode==1 else 0,0])
                bus.send(can.Message(arbitration_id=0x159,is_extended_id=False,data=payload),timeout=.05)
                grip_sent=True
        time.sleep(.25)
        final=drive_flags(bus,time.time())
        deadline=time.monotonic()+2
        while any(code&0x40 for code in final.values()) and time.monotonic()<deadline:
            final=drive_flags(bus,time.time())
        result=dict(channel=channel, initial=initial,final=final,disable_frames=int(sent),
                    confirmed=all(not code&0x40 for code in final.values()))
        if gripper:
            code,mode=grip_feedback(bus,time.time())
            deadline=time.monotonic()+2
            while code&0x40 and time.monotonic()<deadline:
                code,mode=grip_feedback(bus,time.time())
            result.update(gripper_disable_frames=int(grip_sent),gripper_enabled=bool(code&0x40))
            result['confirmed'] = result['confirmed'] and not result['gripper_enabled']
        path=ROOT/'reports'/f'joint_disable_{channel}_{datetime.now():%Y%m%d_%H%M%S}.json'
        path.write_text(json.dumps(result,indent=2)+'\n')
        print(path,result,flush=True)
        return 0 if result['confirmed'] else 2


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('channel',choices=['can0','can1'])
    parser.add_argument('--supported',required=True,action='store_true',help='arm mechanically supported, people clear')
    parser.add_argument('--gripper',action='store_true')
    parser.add_argument('--gripper-only',action='store_true')
    args=parser.parse_args()
    raise SystemExit(disable(args.channel,args.gripper or args.gripper_only,args.gripper_only))
