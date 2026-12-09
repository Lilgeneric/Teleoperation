#!/usr/bin/env python3
"""Passively record the timestamps and payloads of the four NERO joint feedback frames."""

import argparse
import json
import math
from pathlib import Path
import signal
import struct
import time

import can

from nero_feedback import JOINT_IDS, REQUIRED_IDS
from nero_gripper import GRIPPER_ID


def read_joint_groups(capture):
    import numpy as np
    from quest_timing_report import read_rows

    groups = {aid:{} for aid in JOINT_IDS}
    for row in read_rows(capture):
        if row['id'] not in groups:
            continue
        width = 1 if row['id']==JOINT_IDS[-1] else 2
        values = struct.unpack_from('>'+('i'*width),bytes.fromhex(row['payload']))
        groups[row['id']][row['monotonic_ns']] = np.deg2rad(np.asarray(values)*.001)
    if any(len(samples)<2 for samples in groups.values()):
        raise ValueError('capture does not contain all joint groups')
    return groups


def interpolate_joint_groups(groups, times, origin):
    import numpy as np
    from quest_timing_report import percentiles

    joint_groups,intervals = [],{}
    for aid,samples in groups.items():
        indices = np.asarray(sorted(samples))
        relative = (indices-origin)*1e-9
        first,right = np.searchsorted(relative,[times[0],times[-1]])
        lower = max(0,first-1)
        upper = min(len(indices),right+1)
        native = relative[lower:upper]
        if len(native)<2 or native[0]>times[0] or native[-1]<times[-1] or np.diff(native).max()>.06:
            raise ValueError(f'missing continuous capture for CAN group {aid:#x}')
        positions = np.asarray([samples[index] for index in indices[lower:upper]])
        joint_groups.append(np.column_stack([np.interp(times,native,col) for col in positions.T]))
        intervals[hex(aid)] = percentiles(np.diff(native)*1000.)
    return np.column_stack(joint_groups),intervals


def compare_capture(capture, batch, channel, *, start_index=None, qualification=None, interrupted_forward=False):
    """Rebuild the joint vector on the metric clock from its four native receive streams."""
    import hashlib
    import numpy as np
    from scipy.signal import savgol_filter
    from scipy.spatial.transform import Rotation

    from nero_safe_teleop import Model
    from quest_research_metrics import (DT, action_sdk_feedback_lag, align, aligned_jerk_bands, jerk_analysis_filters,
                                        interrupted_during_return, jerk_on_source_phase)
    from quest_timing_report import percentiles, read_rows

    phase = None
    if qualification is not None:
        from quest_swept_motion import qualified_clock
        plan, certificate, phase = qualified_clock(qualification)
        split = certificate['test_start_tick']
        if plan['channel']!=channel or (start_index is not None and start_index!=split):
            raise ValueError('capture and full-path qualification disagree on the arm or action start')
        start_index = split
        timeline = json.loads((qualification/'test_timeline.json').read_text())
        raw_phase = np.asarray(timeline['raw_phase_s'])
        phase_reference = dict(raw_phase=raw_phase.tolist(),raw_tcp=timeline['raw_target_tcp'],
                               phases=phase.tolist(),sequences=plan['quest_sequences'][split:])
        phase_digest = hashlib.sha256(json.dumps(phase_reference,sort_keys=True,allow_nan=False).encode()).hexdigest()
        raw_digest = raw_pose_digest(raw_phase, timeline['raw_target_tcp'])
    start_index = start_index or 0

    groups = read_joint_groups(capture)
    report = dict(channel=channel,capture=str(capture.resolve()),start_index=start_index,
                  interrupted_forward_only=interrupted_forward,method=(
        'Compare SDK snapshots against joint groups independently aligned by native CAN receive time. '
        'Reconstruct both signals on the same 50 Hz grid. Third derivatives use cubic Savitzky–Golay, '
        'with the same valid interior points across windows. The bandwidth comparison optionally uses '
        'a zero-phase fourth-order Butterworth filter before derivatives.'),rounds=[])
    model = Model()
    filters = jerk_analysis_filters()
    result = json.loads((batch/'result.json').read_text())
    if not result['execute'] or (not result['completed'] and not interrupted_forward):
        raise ValueError('capture comparison requires a completed physical batch')
    for round_ in result['rounds']:
        if round_['channel']!=channel:
            continue
        if interrupted_forward:
            if phase is None or not interrupted_during_return(result,round_,len(plan['q_rad'])):
                continue
        elif not round_.get('return_verified'):
            continue
        rows = [r for r in read_rows(batch/round_['folder']/'events.jsonl')
                if r['event']=='research_waypoint' and r['phase']=='test' and r['sent_ns'] is not None
                and r['index']>=start_index]
        if len(rows)<2 or rows[0]['index']!=start_index:
            raise ValueError(f'missing forward comparison start at {round_["folder"]}, index {start_index}')
        if phase is not None and (len(rows)!=len(phase) or any(
                row['index']!=i or row['q_target']!=plan['q_rad'][i] or row['sequence']!=plan['quest_sequences'][i]
                or row.get('deadline_missed')
                for i,row in enumerate(rows,start_index))):
            raise ValueError('physical CAN capture differs from the qualified full-path waypoints')
        snapshots = {r['measured_ns']:(r['q_observed'],r['measured_tcp']) for r in rows}
        commands = {r['sent_ns']:(r['q_target'],r['tcp']) for r in rows}
        origin = min(min(commands),min(snapshots))
        spans = list(align(commands,snapshots))
        if not spans:
            raise ValueError(f'no continuous command and SDK feedback overlap at {round_["folder"]}')
        times,command,cached = max(spans,key=lambda r:len(r[0]))
        cached_xyz,cached_q,cached_rotation = cached
        raw_q,intervals = interpolate_joint_groups(groups,times,origin)
        poses = np.asarray([model.pose(q).homogeneous for q in raw_q])
        xyz = poses[:,:3,3]*1000.
        cached_poses = np.tile(np.eye(4),(len(times),1,1))
        cached_poses[:,:3,:3] = cached_rotation.as_matrix()
        cached_poses[:,:3,3] = cached_xyz/1000.
        stamps = [origin+round(t*1e9) for t in times]
        delay = {label:action_sdk_feedback_lag(commands,dict(zip(stamps,zip(q,pose,strict=True),strict=True)))
                 for label,q,pose in (('sdk_cache',cached_q,cached_poses),('native_can',raw_q,poses))}
        center = np.arange(7,len(times)-7)
        if not len(center):
            raise ValueError('the round is too short for the derivative-window comparison')
        metrics = {}
        for window in (7,11,15):
            traces = dict(command=command[0],sdk_cache=cached_xyz,native_can=xyz)
            metrics[window] = {label:percentiles(np.linalg.norm(
                savgol_filter(trace,window,3,deriv=3,delta=DT,axis=0)[center],axis=1))
                for label,trace in traces.items()}
        bandwidth,projected = {},{}
        if len(times)>=36:
            signals = dict(command=command,sdk_cache=cached,
                           native_can=(xyz,raw_q,Rotation.from_matrix(poses[:,:3,:3])))
            if phase is not None:
                scheduled = (np.asarray([row['stages']['scheduled_tick_ns'] for row in rows])-origin)*1e-9
            for label,trace in signals.items():
                bandwidth[label] = {}
                for band,entries in aligned_jerk_bands(*trace,filters):
                    bandwidth[label][band] = {metric:percentiles(values) for metric,values in entries.items()}
                    if phase is not None:
                        scores = projected.setdefault(band,{})[label] = {}
                        for metric,values in entries.items():
                            points = np.full(len(raw_phase),np.nan)
                            jerk_on_source_phase(values,metric,times,scheduled,phase,raw_phase,points)
                            scores[metric] = [float(value) if np.isfinite(value) else None for value in points]
        report['rounds'].append(dict(folder=round_['folder'],candidate=round_['candidate'],
                                     joint_group_interval_ms=intervals,
                                     forward_points=len(rows),aligned_span_count=len(spans),aligned_samples=len(times),
                                     aligned_start_ns=origin+round(times[0]*1e9),
                                     aligned_end_ns=origin+round(times[-1]*1e9),
                                     submit_to_feedback=delay,
                                     tcp_jerk_mm_s3=metrics,jerk_by_bandwidth=bandwidth,
                                     cache_difference_deg=percentiles(np.max(np.abs(np.rad2deg(raw_q-cached_q)),axis=1)),
                                     cache_tcp_difference_mm=percentiles(np.linalg.norm(xyz-cached_xyz,axis=1))))
        if phase is not None:
            report['rounds'][-1].update(on_raw_phase=projected,raw_phase_s=raw_phase.tolist(),
                                        reference_phase_sha256=phase_digest,raw_pose_reference_sha256=raw_digest)
    if not report['rounds']:
        raise ValueError('no verified rounds for the capture channel')
    return report


def raw_pose_digest(phase, poses):
    import hashlib
    import numpy as np

    source = dict(raw_phase=phase.tolist(),raw_tcp=np.asarray(poses,dtype=float).tolist())
    return hashlib.sha256(json.dumps(source,sort_keys=True,allow_nan=False).encode()).hexdigest()


def compare_paired_capture(capture, batch, arm, *, return_phase=False):
    import hashlib
    import numpy as np
    from scipy.spatial.transform import Rotation

    from auto_research_teleop import configured_model, sha256
    from quest_bimanual_metrics import audit_rounds, full_route_phases
    from quest_bimanual_preview import plan_inputs
    from quest_research_metrics import (action_sdk_feedback_lag, align, aligned_jerk_bands, jerk_analysis_filters,
                                        jerk_on_source_phase)
    from quest_timing_report import percentiles

    trial = json.loads((batch/'result.json').read_text())
    if trial['execute'] is not True or not trial['completed']:
        raise ValueError('paired native analysis requires a complete physical round trip')
    proof = trial['qualification']
    certificate = Path(proof['path'])
    if sha256(certificate)!=proof['sha256']:
        raise ValueError('paired motion qualification changed')
    plan_ref = json.loads(certificate.read_text())['scope']['plan']
    plan_path = Path(plan_ref['path'])
    if sha256(plan_path)!=plan_ref['sha256']:
        raise ValueError('paired motion plan changed')
    plan = json.loads(plan_path.read_text())
    _,_,sources,_,_,forward,routes = plan_inputs(plan,require_current_hold=False,allow_analysis_only=True)
    if return_phase:
        first = forward-1
        targets = routes[arm][first:]
        phase = np.arange(len(targets))
        raw_phase = np.flatnonzero(np.any(targets[1:]!=targets[:-1],axis=1))+1
        waypoint_digests = [hashlib.sha256(q.astype('<f8',copy=False).tobytes()).hexdigest() for q in targets[raw_phase]]
    else:
        first,phase,raw_phase,raw_poses = full_route_phases(plan)[arm]
        raw_digest = raw_pose_digest(raw_phase,raw_poses)
        replay = dict(raw_pose_reference_sha256=raw_digest,phase=phase.tolist(),
                      frames=plan['source_arms'][arm]['source_frames'])
        phase_digest = hashlib.sha256(json.dumps(replay,sort_keys=True,allow_nan=False).encode()).hexdigest()
    model = configured_model(sources[arm])
    groups = read_joint_groups(capture)
    rounds = []
    for round_,(_,rows,end) in zip(trial['rounds'],audit_rounds([batch/'events.jsonl']),strict=True):
        if (end is None or not round_['return_verified'] or round_['completed_pairs']!=len(routes[arm])
                or len(rows)!=len(routes[arm])):
            raise ValueError('paired native audit did not verify complete return')
        active = rows[first:first+len(phase)]
        commands,snapshots = {},{}
        for row in active:
            q = np.asarray(row['target_q_rad'][arm])
            if not np.array_equal(q,routes[arm][row['tick']]):
                raise ValueError('paired native audit differs from qualified targets')
            commands[row['receipts_ns'][arm]] = q,model.pose(q).homogeneous
            for transfer in row['transfers'].values():
                sample = transfer['feedback'][arm]
                q = np.asarray(sample['q_rad'])
                snapshots[sample['measured_ns']] = q,model.pose(q).homogeneous
        origin = min(min(commands),min(snapshots))
        times,command,cached = max(align(commands,snapshots),key=lambda span:len(span[0]))
        raw_q,intervals = interpolate_joint_groups(groups,times,origin)
        encoder_poses = np.asarray([model.pose(q).homogeneous for q in raw_q])
        native = (encoder_poses[:,:3,3]*1000.,raw_q,Rotation.from_matrix(encoder_poses[:,:3,:3]))
        filters = jerk_analysis_filters()
        scheduled = (np.asarray([row['due_ns'] for row in active])-origin)*1e-9
        bands,projected = {},{}
        for label,trace in (('command',command),('sdk_cache',cached),('native_can',native)):
            bands[label] = {}
            for band,signals in aligned_jerk_bands(*trace,filters):
                bands[label][band] = {key:percentiles(values) for key,values in signals.items()}
                scores = projected.setdefault(band,{})[label] = {}
                for key,values in signals.items():
                    points = np.full(len(raw_phase),np.nan)
                    jerk_on_source_phase(values,key,times,scheduled,phase,raw_phase,points)
                    scores[key] = [float(value) if np.isfinite(value) else None for value in points]
        stamps = [origin+round(t*1e9) for t in times]
        lag = action_sdk_feedback_lag(commands,dict(zip(stamps,zip(raw_q,encoder_poses,strict=True),strict=True)))
        measured = dict(phase_ms=round_['phase_ms'],aligned_samples=len(times),active_targets=len(active),
                        joint_group_interval_ms=intervals,jerk_by_bandwidth=bands,
                        sdk_return_to_native_feedback=lag,submit_to_feedback=dict(native_can=lag))
        if return_phase:
            measured.update(on_moving_target=projected,return_target_sha256=waypoint_digests,
                            nominal_return_s=(active[-1]['due_ns']-active[0]['due_ns'])/1e9)
        else:
            measured.update(on_raw_phase=projected,raw_phase_s=raw_phase.tolist(),
                            reference_phase_sha256=phase_digest,raw_pose_reference_sha256=raw_digest)
        rounds.append(measured)
    return dict(channel=arm,paired=True,analysis_hz=50,capture=str(capture.resolve()),
                batch=str(batch.resolve()),reference=('Ordered moving return targets' if return_phase
                                                     else 'Original active phase for this arm'),
                filters='Seven-point cubic Savitzky–Golay, with optional zero-phase fourth-order Butterworth.',
                rounds=rounds)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('channel',choices=('can0','can1'))
    parser.add_argument('--output',type=Path,required=True)
    parser.add_argument('--seconds',type=float,default=90.)
    parser.add_argument('--capture',type=Path,help='an existing joint capture to compare')
    parser.add_argument('--batch',type=Path,help='successful physical batch recorded during the capture')
    parser.add_argument('--start-index',type=int,default=None,help='omit forward points before this waypoint index')
    parser.add_argument('--phase-qualification',type=Path,help='map capture jerk onto the verified original Quest samples')
    parser.add_argument('--paired',action='store_true',help='analyze this arm of a complete long paired replay')
    parser.add_argument('--paired-return',action='store_true',help='score return jerk at the ordered moving targets')
    parser.add_argument('--feedback-status',action='store_true',help='also record drive, gripper and controller feedback')
    parser.add_argument('--interrupted-forward',action='store_true',
                        help='analyze the fully submitted forward section before an interrupted return')
    args = parser.parse_args()
    if (args.capture is None)!=(args.batch is None):
        parser.error('provide --capture and --batch together')
    if args.start_index is not None and (not args.capture or args.start_index<0):
        parser.error('--start-index requires capture analysis and a nonnegative index')
    if args.phase_qualification is not None and args.capture is None:
        parser.error('--phase-qualification requires capture analysis')
    if args.paired and (args.capture is None or args.start_index is not None
                        or args.phase_qualification is not None or args.interrupted_forward):
        parser.error('--paired uses the active phase from a completed physical paired audit')
    if args.paired_return and not args.paired:
        parser.error('--paired-return requires --paired')
    if args.capture and args.feedback_status:
        parser.error('--feedback-status is a raw capture option')
    if args.interrupted_forward and args.phase_qualification is None:
        parser.error('--interrupted-forward requires --phase-qualification')
    if args.capture:
        from quest_episode import document
        data = compare_paired_capture(args.capture,args.batch,args.channel,return_phase=args.paired_return) if args.paired else compare_capture(
            args.capture,args.batch,args.channel,start_index=args.start_index,qualification=args.phase_qualification,
            interrupted_forward=args.interrupted_forward)
        document(args.output,data)
        return 0
    if not math.isfinite(args.seconds) or args.seconds<=0:
        parser.error('capture seconds must be positive and finite')
    done = False

    def stop(*unused):
        nonlocal done
        done = True

    for sig in (signal.SIGINT,signal.SIGTERM):
        signal.signal(sig,stop)
    ids = (*REQUIRED_IDS,GRIPPER_ID) if args.feedback_status else JOINT_IDS
    filters = [dict(can_id=aid,can_mask=0x7ff,extended=False) for aid in ids]
    caught = set()
    counts = dict.fromkeys(ids,0)
    with (
        can.Bus(interface='socketcan',channel=args.channel,can_filters=filters) as bus,
        args.output.open('x') as stream,
    ):
        end = time.monotonic()+args.seconds
        while not done and time.monotonic()<end:
            frame = bus.recv(.05)
            if (frame is None or frame.is_extended_id or frame.is_remote_frame or frame.is_error_frame
                    or frame.arbitration_id not in counts or len(frame.data)!=8):
                continue
            before = time.monotonic_ns()
            wall = time.time_ns()
            after = time.monotonic_ns()
            kernel = round(frame.timestamp*1e9)
            stamp = kernel-wall+(before+after)//2
            aid = frame.arbitration_id
            row = dict(id=aid,payload=frame.data.hex(),kernel_wall_ns=kernel,monotonic_ns=stamp,
                       capture_age_ns=wall-kernel)
            if args.feedback_status:
                row.update(host_wall_ns=wall,host_receive_monotonic_ns=(before+after)//2)
            stream.write(json.dumps(row,separators=(',',':'))+'\n')
            counts[aid] += 1
            if aid not in caught:
                caught.add(aid)
                if len(caught)==len(ids):
                    kind = 'feedback' if args.feedback_status else 'joint'
                    print(f'{args.channel} {kind} capture ready',flush=True)
    print(json.dumps(counts),flush=True)
    return 0 if all(counts.values()) else 2


if __name__=='__main__':
    raise SystemExit(main())
