#!/usr/bin/env python3
"""Passive kernel-vs-SDK timing with offline large IK and local receive filters."""
from collections import defaultdict
import json,math,multiprocessing,select,socket,struct,sys,time
from pathlib import Path

ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT/'scripts'))


def stats(v):
    if not v:return None
    x=sorted(v);return {'count':len(x),'p50':x[len(x)//2],'p99':x[min(len(x)-1,int(len(x)*.99))],'max':x[-1]}


def raw_child(stop,path):
    sockets={};rows=defaultdict(list)
    try:
        for ch in ['can0','can1']:
            s=socket.socket(socket.PF_CAN,socket.SOCK_RAW,socket.CAN_RAW)
            s.setsockopt(socket.SOL_CAN_RAW,socket.CAN_RAW_FILTER,struct.pack('=II',0x2A1,0xC00007FF))
            s.setsockopt(socket.SOL_SOCKET,getattr(socket,'SO_TIMESTAMPNS',35),1)
            s.setsockopt(socket.SOL_SOCKET,getattr(socket,'SO_RXQ_OVFL',40),1)
            s.bind((ch,));sockets[s]=ch
        while not stop.is_set():
            ready,_,_=select.select(list(sockets),[],[],.1)
            for s in ready:
                data,anc,flags,addr=s.recvmsg(16,128);stamp=None;drops=0
                for level,kind,value in anc:
                    if level==socket.SOL_SOCKET and kind==getattr(socket,'SO_TIMESTAMPNS',35):
                        sec,ns=struct.unpack('@ll',value[:16]);stamp=sec+ns/1e9
                    if level==socket.SOL_SOCKET and kind==getattr(socket,'SO_RXQ_OVFL',40):drops=struct.unpack('=I',value[:4])[0]
                rows[sockets[s]].append((time.time(),stamp,drops))
    finally:
        for s in sockets:s.close()
        result={}
        for ch,r in rows.items():
            stamps=[x[1] for x in r if x[1] is not None]
            result[ch]={'kernel_gap_s':stats([b-a for a,b in zip(stamps,stamps[1:])]),
                        'receive_lag_s':stats([x[0]-x[1] for x in r if x[1] is not None]),
                        'socket_drops':max([x[2] for x in r],default=0)}
        Path(path).write_text(json.dumps(result,indent=2)+'\n')


def main():
    from nero_readonly import connect_guarded
    from pyAgxArm import NeroFW
    stop=multiprocessing.Event();raw_path=ROOT/'reports/can_independent_raw_timing.json'
    child=multiprocessing.Process(target=raw_child,args=(stop,str(raw_path)),daemon=True);child.start()
    a=g=None;result={}
    try:
        a,g=connect_guarded('can1',NeroFW.V121,False)
        time.sleep(.3)
        from nero_safe_teleop import Model,Envelope,ControlSettings
        import numpy as np
        model=Model();q0=np.array(a.get_joint_angles().msg);base=model.pose(q0)
        for name,filtered,minimum_yield,duration in [('unfiltered_busy',False,0.,6.),('unfiltered_yield',False,.002,10.),('filtered_yield',True,.002,10.)]:
            if filtered:
                ids=[0x2A1,0x2A5,0x2A6,0x2A7,0x2A9]+list(range(0x261,0x268))
                a.get_context().get_comm().recv_bus.set_filters([{'can_id':i,'can_mask':0x7FF,'extended':False} for i in ids])
            catchup_start=time.monotonic()
            while time.monotonic()-catchup_start<3.:
                status=a.get_arm_status()
                if status is not None and 0<=time.time()-status.timestamp<.05:break
                time.sleep(.02)
            catchup_time=time.monotonic()-catchup_start
            envelope=Envelope(model,q0,math.radians(30),.1,ControlSettings(workspace_mm=100))
            values=[];loops=[];errors=[];start=time.monotonic()
            print('Passive large-IK phase:',name,flush=True)
            while time.monotonic()-start<duration:
                tick=time.monotonic();wall=time.time();q=a.get_joint_angles();s=a.get_arm_status()
                if q is not None and s is not None:values.append((wall-q.timestamp,wall-s.timestamp))
                try:
                    target=base.copy();target.translation[1]-=.09
                    desired=model.solve(target,envelope.last)
                    # Virtual perfect follower, not the real observed arm.
                    envelope.step(desired,envelope.last.copy(),.02)
                except Exception as exc:errors.append(str(exc))
                loops.append(time.monotonic()-tick);time.sleep(max(minimum_yield,.02-(time.monotonic()-tick)))
            result[name]={'minimum_yield_s':minimum_yield,'catchup_seconds':catchup_time,'q_age_s':stats([x[0] for x in values]),'status_age_s':stats([x[1] for x in values]),
                          'status_over200ms':sum(x[1]>.2 for x in values),'loop_s':stats(loops),'offline_errors':list(set(errors))}
    finally:
        if a:a.disconnect()
        stop.set();child.join(timeout=3)
    result['independent_raw']=json.loads(raw_path.read_text())
    result['frames_sent']=g.sent if g else []
    result['mode']='read-only CAN and offline virtual targets; receive filters are socket-local'
    (ROOT/'reports/can_receive_yield_comparison.json').write_text(json.dumps(result,indent=2)+'\n')
    print(json.dumps(result,indent=2),flush=True)
    assert not result['frames_sent']


if __name__=='__main__':main()
