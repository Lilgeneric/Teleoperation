#!/usr/bin/env python3
"""Offline reachability survey from saved real feedback; never opens CAN/ADB."""
from datetime import datetime, timezone
import json
import math
from pathlib import Path
import sys

import numpy as np

ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT/'scripts'))
from nero_safe_teleop import Envelope, Model, resume_origin


def main():
    inputs=json.loads((ROOT/'reports/workspace_100mm_feedback.json').read_text())
    proofs=json.loads((ROOT/'config/held_sessions.json').read_text())
    model=Model()
    results=[]
    for arm in inputs['results']:
        channel=arm['channel'];initial=np.array(arm['joint_angles_rad'])
        proof=json.loads((Path(proofs[channel])/'manifest.json').read_text())
        origin=resume_origin(proof,channel,initial,math.radians(30))
        envelope=Envelope(model,origin,math.radians(30),.1)
        envelope.check(initial)
        start=model.pose(initial)
        trials=[]
        for axis in range(3):
            for sign in [1,-1]:
                trial={'direction_in_model_base':'XYZ'[axis]+('+' if sign>0 else '-'),
                       'last_verified_goal_mm':0,'checkpoints':[]}
                q=initial.copy()
                for distance in range(1,91):
                    target=start.copy();target.translation[axis]+=sign*distance/1000
                    try:
                        candidate=model.solve(target,q)
                        envelope.check(candidate)
                        achieved=model.pose(candidate)
                        error=float(np.linalg.norm(achieved.translation-target.translation))
                        angle=float(np.linalg.norm(model.pin.log3(start.rotation.T@achieved.rotation)))
                        if error>.001 or angle>math.radians(1):
                            raise ValueError(f'local IK residual: position={error*1000:.3f}mm, orientation={math.degrees(angle):.3f}deg')
                        trial['last_verified_goal_mm']=distance
                        if distance in [10,20,50,90]:
                            trial['checkpoints'].append({'goal_mm':distance,'q':candidate.tolist(),
                                 'actual_TCP_displacement_mm':float(np.linalg.norm(achieved.translation-start.translation)*1000)})
                        q=candidate
                    except Exception as error:
                        trial['stopped_by']=str(error)
                        break
                trials.append(trial)
                print(channel,trial['direction_in_model_base'],trial['last_verified_goal_mm'],trial.get('stopped_by','reached90mm soft goal'),flush=True)
        results.append({'channel':channel,'initial_joints_rad':initial.tolist(),
                        'envelope_origin_joints_rad':origin.tolist(),'trials':trials})
    result={'time_utc':datetime.now(timezone.utc).isoformat(),'robot_motion_during_check':False,
            'TCP_hard_radius_mm':100,'TCP_soft_goal_radius_mm':90,'joint_offset_cap_deg':30,
            'joint_velocity_cap_deg_s':math.degrees(.01745),'TCP_velocity_cap_mm_s':3,
            'results':results,'limitations':'Offline URDF and configured self-collision pairs only; not a swept environment/inter-arm clearance test or full100mm physical validation.'}
    (ROOT/'reports/workspace_100mm_offline.json').write_text(json.dumps(result,indent=2)+'\n')


if __name__=='__main__':main()
