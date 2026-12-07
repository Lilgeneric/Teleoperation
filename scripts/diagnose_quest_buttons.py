#!/usr/bin/env python3
"""Quest raw/parsed button diagnosis. No robot library, CAN or motion access."""
import argparse
from collections import Counter
from datetime import datetime, timezone
import json
from pathlib import Path
import queue
import sys
import time

ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT/'QuestArmTeleop/src/oculus_reader/scripts'))
from oculus_reader import OculusReader
from buttons_parser import parse_buttons


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--duration',type=float,default=180)
    args=p.parse_args()
    if not 10<=args.duration<=300:p.error('duration must be10..300s')
    config=json.loads((ROOT/'config/quest_wifi.json').read_text())
    reader=OculusReader(ip_address=config['ip'],run=False)
    packets=queue.SimpleQueue();original=reader.extract_data
    def extract(line):
        data=original(line)
        if '&' in data:
            raw=data.split('&',1)[1]
            try:parsed=parse_buttons(raw)
            except ValueError:parsed={}
            packets.put({'host_monotonic_ns':time.monotonic_ns(),'raw_buttons':raw,'parsed':parsed})
        return data
    reader.extract_data=extract
    destination=ROOT/'reports'/f'quest_buttons_{datetime.now():%Y%m%d_%H%M%S}'
    log=destination.with_suffix('.jsonl').open('w',buffering=1)
    count=Counter();raw_count=Counter();analogue={};total=0;printed=0.;status=[]
    report={'created_utc':datetime.now(timezone.utc).isoformat(),'endpoint':config['endpoint'],
            'robot_libraries_imported':False,'robot_commands_sent':False}
    try:
        reader.run();started=time.monotonic()
        print('RAW BUTTON DIAGNOSIS ACTIVE; no robot/CAN connection. Put on Quest; complete Guardian; press right A and other controls.',flush=True)
        while time.monotonic()-started<args.duration:
            while not packets.empty():
                packet=packets.get();log.write(json.dumps(packet)+'\n');total+=1
                parsed=packet['parsed']
                for key,value in parsed.items():
                    if isinstance(value,bool) and value:count[key]+=1
                    elif isinstance(value,(tuple,list)) and len(value)==1:
                        analogue[key]=max(analogue.get(key,0.),value[0])
                for token in packet['raw_buttons'].split(','):
                    if token.strip() in ('A','B','X','Y','RJ','RG','RTr'):raw_count[token.strip()]+=1
            if time.monotonic()-printed>3:
                printed=time.monotonic()
                text=reader.device.shell("dumpsys power | grep mWakefulness=",timeout=3)
                item={'elapsed_s':round(time.monotonic()-started,1),'packets':total,'raw_A':raw_count['A'],
                      'parsed_A':count['A'],'other_pressed':{k:v for k,v in count.items() if k not in ('LThU','RThU')},
                      'max_analogue':analogue,'power':text.strip(),'input_age_s':round(reader.get_data_age(),3)}
                status.append(item);print(json.dumps(item),flush=True)
            if count['A']>=3 and analogue.get('rightTrig',0)>.5 and count['RJ']>=1:
                report['all_required_controls_seen']=True;break
            time.sleep(.03)
    except Exception as error:report['error']=str(error)
    finally:
        reader.stop();log.close()
        report.update(finished_utc=datetime.now(timezone.utc).isoformat(),packets=total,
                      raw_button_counts=dict(raw_count),parsed_button_counts=dict(count),
                      analogue_max=analogue,status_samples=status)
        destination.with_suffix('.json').write_text(json.dumps(report,indent=2)+'\n')
        print(json.dumps({'report':str(destination.with_suffix('.json')),'packets':total,
                          'raw_A':raw_count['A'],'parsed_A':count['A'],'pressed':dict(count),
                          'analogue_max':analogue,'error':report.get('error')},indent=2),flush=True)
    return 1 if report.get('error') else 0


if __name__=='__main__':raise SystemExit(main())
