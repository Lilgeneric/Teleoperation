#!/usr/bin/env python3
"""Passive SocketCAN + read-only SDK timing; optional offline IK, no sends."""
from collections import Counter, defaultdict
from datetime import datetime, timezone
import json
import math
from pathlib import Path
import resource
import select
import socket
import struct
import sys
import threading
import time

ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT/'scripts'))
from nero_readonly import connect_guarded
from pyAgxArm import NeroFW


def summary(values):
    if not values:return None
    v=sorted(values)
    return {'count':len(v),'p50':v[len(v)//2],'p99':v[min(len(v)-1,int(len(v)*.99))],'max':v[-1]}


def main():
    stop=threading.Event();phase=['raw_start'];raw=defaultdict(lambda:defaultdict(list));errors=[]
    ids=[0x2A1,0x2A5,0x2A6,0x2A7,0x2A9]+list(range(0x261,0x268))
    def read_raw(channel):
        sock=None
        try:
            sock=socket.socket(socket.PF_CAN,socket.SOCK_RAW,socket.CAN_RAW)
            sock.setsockopt(socket.SOL_CAN_RAW,socket.CAN_RAW_FILTER,b''.join(struct.pack('=II',i,0xC00007FF) for i in ids))
            sock.setsockopt(socket.SOL_SOCKET,getattr(socket,'SO_TIMESTAMPNS',35),1)
            sock.setsockopt(socket.SOL_SOCKET,getattr(socket,'SO_RXQ_OVFL',40),1)
            sock.setsockopt(socket.SOL_SOCKET,socket.SO_RCVBUF,1<<20)
            sock.bind((channel,));sock.settimeout(.1)
            while not stop.is_set():
                try:data,anc,flags,addr=sock.recvmsg(16,256)
                except socket.timeout:continue
                stamp=None;dropped=None
                for level,kind,value in anc:
                    if level==socket.SOL_SOCKET and kind==getattr(socket,'SO_TIMESTAMPNS',35):
                        sec,nsec=struct.unpack('@ll',value[:struct.calcsize('@ll')]);stamp=sec+nsec/1e9
                    if level==socket.SOL_SOCKET and kind==getattr(socket,'SO_RXQ_OVFL',40):dropped=struct.unpack('=I',value[:4])[0]
                aid=struct.unpack_from('=I',data)[0]&0x7FF
                raw[channel][aid].append((time.monotonic(),time.time(),stamp,dropped,phase[0]))
        except Exception as exc:errors.append(channel+':'+str(exc))
        finally:
            if sock:sock.close()
    threads=[threading.Thread(target=read_raw,args=(ch,),daemon=True) for ch in ['can0','can1']]
    for t in threads:t.start()
    arm=guard=None;observed=[];loops=[];faults=[]
    try:
        arm,guard=connect_guarded('can1',NeroFW.V121,False)
        time.sleep(.5)
        model=envelope=start_pose=None
        for name,duration in [('SDK_only',8.),('model_HOLD',8.),('model_IK',12.)]:
            if name=='model_HOLD':
                phase[0]='model_initialize'
                from nero_safe_teleop import Model,Envelope,ControlSettings
                import numpy as np
                model=Model();q0=np.array(arm.get_joint_angles().msg)
                envelope=Envelope(model,q0,math.radians(30),.1,ControlSettings(workspace_mm=100))
                start_pose=model.pose(q0)
                time.sleep(.2)
            phase[0]=name;print('Passive phase:',name,flush=True)
            begin=time.monotonic();until=begin+duration
            while time.monotonic()<until:
                tick=time.monotonic();now=time.time()
                q=arm.get_joint_angles();s=arm.get_arm_status();drivers=[arm.get_driver_states(i) for i in range(1,8)]
                observed.append({'phase':name,'mono':tick,'wall':now,
                    'q_age':now-q.timestamp if q else None,'status_age':now-s.timestamp if s else None,
                    'driver_max_age':max(now-d.timestamp for d in drivers if d) if any(drivers) else None,
                    'status_stamp':s.timestamp if s else None,'err_code':int(s.msg.err_code) if s else None})
                if model is not None and q is not None:
                    try:
                        envelope.check(q.msg)
                        if name=='model_IK':
                            target=start_pose.copy();target.translation[1]+=.0015*math.sin((tick-begin)*.8)
                            desired=model.solve(target,envelope.last)
                            envelope.step(desired,q.msg,.02)
                    except Exception as exc:faults.append(str(exc))
                loops.append((name,time.monotonic()-tick))
                stop.wait(max(0,.02-(time.monotonic()-tick)))
    finally:
        if arm:arm.disconnect()
        stop.set()
        for t in threads:t.join(timeout=.3)
    report={'created_utc':datetime.now(timezone.utc).isoformat(),'mode':'passive_only_and_offline_model',
            'CAN_frames_sent':list(guard.sent) if guard else [],'raw_reader_errors':errors,'offline_model_errors':dict(Counter(faults)),
            'SDK':{},'raw':{},'loop_duration_s':{name:summary([dt for n,dt in loops if n==name]) for name in ['SDK_only','model_HOLD','model_IK']}}
    for name in ['SDK_only','model_HOLD','model_IK']:
        group=[x for x in observed if x['phase']==name]
        report['SDK'][name]={k:summary([x[k] for x in group if x[k] is not None]) for k in ['q_age','status_age','driver_max_age']}
        report['SDK'][name]['status_age_over_200ms']=sum(x['status_age'] is not None and x['status_age']>.2 for x in group)
    for ch,groups in raw.items():
        report['raw'][ch]={}
        for aid,rows in groups.items():
            kernel=[r[2] for r in rows if r[2] is not None]
            report['raw'][ch][hex(aid)]={'count':len(rows),'kernel_gap_s':summary([b-a for a,b in zip(kernel,kernel[1:])]),
                'kernel_to_receive_s':summary([r[1]-r[2] for r in rows if r[2] is not None]),
                'socket_drops':max([r[3] or 0 for r in rows],default=0)}
    path=ROOT/'reports/can_status_timing_diagnosis.json';path.write_text(json.dumps(report,indent=2)+'\n')
    print(json.dumps({'SDK':report['SDK'],'raw_status':{ch:data.get('0x2a1') for ch,data in report['raw'].items()},'loop_duration_s':report['loop_duration_s'],'report':str(path)},indent=2),flush=True)
    assert not report['CAN_frames_sent']


if __name__=='__main__':main()
