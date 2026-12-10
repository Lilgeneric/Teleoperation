#!/usr/bin/env python3
"""Compare uniform and adaptive timing of the same fitted joint path offline."""

import argparse
from dataclasses import asdict
import json
import math
from pathlib import Path

import numpy as np
from numpy.polynomial.legendre import leggauss
from scipy.interpolate import BSpline, CubicHermiteSpline, PchipInterpolator
from scipy.optimize import brentq, linprog, lsq_linear
from scipy.signal import savgol_filter
from scipy.sparse import coo_matrix
from scipy.spatial.transform import Rotation

from auto_research_teleop import configured_model
from nero_research_round import Corridor, Limits, ResearchRejected
from nero_safe_teleop import CONTROL_PERIOD_S, MotionRejected
from quest_episode import document
from quest_research_batch import save_batch
from quest_timing_report import percentiles


def phase_clock(time,phase):
    """Monotone phase with zero initial and terminal phase velocity."""
    slopes=PchipInterpolator(time,phase).derivative()(time)
    slopes[0]=slopes[-1]=0.
    return CubicHermiteSpline(time,phase,slopes)


def clamped_knots(samples,degree):
    return np.r_[np.repeat(samples[0],degree+1),samples[1:-1],np.repeat(samples[-1],degree+1)]


def greville_points(knots,degree):
    return np.lib.stride_tricks.sliding_window_view(knots[1:-1],degree).mean(axis=1)


def bounded_joint_curve(phase,q,degree,stride):
    """Approximate the path without exceeding its coordinate-wise joint box."""
    indices = np.unique(np.r_[np.arange(0,len(phase),stride),len(phase)-1])
    knots = clamped_knots(phase[indices],degree)
    controls = PchipInterpolator(phase,q,axis=0)(greville_points(knots,degree))
    return BSpline(knots,controls,degree,extrapolate=False)


def fitted_bounded_cubic(phase,q,lower,upper):
    """Fit full-rate samples with a C2 joint curve confined to the command box."""
    knots = clamped_knots(phase,3)
    basis = BSpline.design_matrix(phase,knots,3).toarray()
    endpoints = np.vstack((q[0],q[0],q[-1],q[-1]))
    rhs = q[1:-1]-basis[1:-1,[0,1,-2,-1]]@endpoints
    matrix = basis[1:-1,2:-2]
    inner = np.linalg.solve(matrix,rhs)
    for joint in np.where(np.any((inner<lower)|(inner>upper),axis=0))[0]:
        bounded = lsq_linear(matrix,rhs[:,joint],bounds=(lower[joint],upper[joint]),method='bvls',tol=1e-11)
        if not bounded.success:
            raise ValueError(f'bounded joint spline fit failed for joint {joint+1}')
        inner[:,joint] = bounded.x
    curve = BSpline(knots,np.vstack((endpoints[:2],inner,endpoints[2:])),3,extrapolate=False)

    def evaluate(s,order=0):
        values = curve(s,order)
        if order:
            return values
        # A convex combination at a joint boundary can round past the last bit.
        if np.any((values<lower-1e-10)|(values>upper+1e-10)):
            raise ValueError('bounded joint spline exceeds its command box')
        return np.clip(values,lower,upper)

    return evaluate


def smoothed_phase_clock(clock,end,spacing):
    """Use monotone control values with zero velocity and acceleration at rest."""
    intervals = max(4,math.ceil(end/spacing))
    knots = clamped_knots(np.linspace(0.,end,intervals+1),3)
    controls = clock(greville_points(knots,3))
    controls[:3] = controls[0]
    controls[-3:] = controls[-1]
    if np.any(np.diff(controls)<0.):
        raise ValueError('smoothed phase control points are not monotone')
    return BSpline(knots,controls,3,extrapolate=False)


def dynamics(shape,clock,time,*,phase_bounds=None):
    phase=clock(time)
    if phase_bounds is not None:
        low,high = phase_bounds
        tolerance = 32*np.finfo(float).eps*max(1.,abs(low),abs(high))
        if np.any((phase<low-tolerance)|(phase>high+tolerance)):
            raise ValueError('retimed phase exceeds the joint curve')
        phase = np.clip(phase,low,high)
    speed=clock(time,1)
    acceleration=clock(time,2)
    if np.any(speed < -1e-10):
        raise ValueError('retimed phase reverses')
    q=shape(phase)
    dq=shape(phase,1)
    velocity=dq*speed[:,None]
    joint_acceleration=shape(phase,2)*speed[:,None]**2+dq*acceleration[:,None]
    if not all(np.isfinite(values).all() for values in (q,velocity,joint_acceleration)):
        raise ValueError('retimed joint path contains invalid dynamics')
    return q,velocity,joint_acceleration


def tcp_speeds(model,q,qd):
    return np.array([np.linalg.norm(model.pin.computeFrameJacobian(model.model,model.data,position,model.frame,
                                               model.pin.ReferenceFrame.LOCAL_WORLD_ALIGNED)[:3]@velocity)
                     for position,velocity in zip(q,qd)])


def constrained_clock(model,shape,phase,limits):
    """Solve for squared phase velocity at consecutive source samples."""
    intervals = np.diff(phase)
    fractions = np.array([0.,.25,.5,.75,1.])
    probes = phase[:-1,None]+intervals[:,None]*fractions
    probes[:,-1] = np.nextafter(phase[1:],phase[:-1])
    probes = probes.ravel()
    joint_limit = np.minimum(model.joint_speed,np.deg2rad(limits.joint_speed_deg_s))
    tcp_limit = min(model.linear_speed,limits.tcp_speed_mm_s/1000.)
    q, dq, ddq = (shape(probes,derivative) for derivative in range(3))
    speed_ratio = np.maximum.reduce((
        np.ones(len(probes)),
        np.max(np.abs(dq)/joint_limit,axis=1),
        tcp_speeds(model,q,dq)/tcp_limit,
    ))

    # x = (ds/dt)^2. Within a segment it interpolates linearly in s, so
    # d²q/dt² = q'' x + q' (x_next - x_previous) / (2 ds).
    blend = np.tile(fractions,len(intervals))
    slope = dq/(2*np.repeat(intervals,len(fractions))[:,None])
    left = (ddq*(1-blend[:,None])-slope)/model.joint_acc
    right = (ddq*blend[:,None]+slope)/model.joint_acc
    coefficients = np.stack((np.c_[1-blend,left,-left],np.c_[blend,right,-right]),axis=-1)
    size = coefficients.shape[1]
    segment = np.repeat(np.arange(len(intervals)),len(fractions)*size)
    rows = np.repeat(np.arange(len(segment)),2)
    columns = np.column_stack((segment,segment+1)).ravel()
    bounds = np.c_[1/speed_ratio**2,np.ones((len(probes),size-1))].ravel()
    matrix = coo_matrix((coefficients.ravel(),(rows,columns)),shape=(len(segment),len(phase))).tocsr()
    # Penalize slow phase uniformly in source time. The dense replay check
    # below remains necessary between these discretized constraints.
    weights = .5*(np.r_[0.,intervals]+np.r_[intervals,0.])
    solved = linprog(-weights,A_ub=matrix,b_ub=bounds,
                     bounds=[(0.,0.)]+[(0.,1.)]*(len(phase)-2)+[(0.,0.)],method='highs')
    if not solved.success:
        raise ValueError(f'phase velocity optimization failed: {solved.message}')
    speed = np.sqrt(np.maximum(solved.x,0.))
    combined = speed[:-1]+speed[1:]
    if np.any(combined <= 0.):
        raise ValueError('phase velocity optimization stalled')
    return np.r_[0.,np.cumsum(2*intervals/combined)],speed


def integrate_phase_speed(speed_squared,phase):
    """Integrate reciprocal phase speed, including the two rest endpoints."""
    nodes,weights = leggauss(16)
    angle = .25*np.pi*(nodes+1)
    fraction = np.sin(angle)**2
    jacobian = .5*np.pi*np.sin(angle)*np.cos(angle)
    intervals = np.diff(phase)
    samples = phase[:-1,None]+intervals[:,None]*fraction
    squared = speed_squared(samples)
    if not np.isfinite(squared).all() or np.any(squared<=0.):
        raise ValueError('smooth phase speed stops inside the path')
    durations = intervals*((jacobian/np.sqrt(squared))@weights)
    slopes = np.sqrt(np.maximum(0.,speed_squared(phase)))
    slopes[0] = slopes[-1] = 0.
    secants = intervals/durations
    # Keep the Hermite inverse inside the monotone box for each segment.
    slopes[1:-1] = np.minimum(slopes[1:-1],3.*np.minimum(secants[:-1],secants[1:]))
    return np.r_[0.,np.cumsum(durations)],slopes


def blend_terminal_speed(speed_squared,terminal_reference,end):
    """Join the fitted speed to the baseline before the final 50 ms of source time."""
    phase,rate = terminal_reference
    unique,indices = np.unique(phase,return_index=True)
    reference_sq = rate[indices]**2
    reference_sq[[0,-1]] = 0.
    reference = PchipInterpolator(unique,reference_sq,extrapolate=False)

    def evaluate(samples):
        u = np.clip((samples-(end-.25))/.20,0.,1.)
        w = u**3*(10.+u*(-15.+6.*u))
        return (1.-w)*speed_squared(samples)+w*reference(np.clip(samples,unique[0],unique[-1]))

    return evaluate


def smooth_velocity_clock(model,shape,phase,limits,stride,*,joint_jerk_deg_s3=None,terminal_reference=None,
                          terminal_strategy='floor'):
    """Fit the squared phase speed with cubic splines under sampled bounds."""
    intervals = np.diff(phase)
    knots = clamped_knots(np.r_[phase[:-1:stride],phase[-1]],3)
    count = len(knots)-4
    basis = BSpline(knots,np.eye(count),3,extrapolate=False)
    probes = phase[:-1,None]+intervals[:,None]*np.linspace(0.,1.,5)
    probes[:,-1] = np.nextafter(phase[1:],phase[:-1])
    probes = probes.ravel()
    q,dq,ddq = (shape(probes,order) for order in range(3))
    speed = np.minimum(model.joint_speed,np.deg2rad(limits.joint_speed_deg_s))
    tcp = min(model.linear_speed,limits.tcp_speed_mm_s/1000.)
    ratio = np.maximum.reduce((np.ones(len(probes)),np.max(np.abs(dq)/speed,axis=1),
                               tcp_speeds(model,q,dq)/tcp))
    weights = basis(probes)
    slope = basis(probes,1)
    acceleration = (ddq[:,:,None]*weights[:,None,:]+.5*dq[:,:,None]*slope[:,None,:])/model.joint_acc[None,:,None]
    matrices = [weights,acceleration.reshape(-1,count),-acceleration.reshape(-1,count)]
    bounds = [1./ratio**2,np.ones(ddq.size),np.ones(ddq.size)]
    if terminal_reference is not None and terminal_strategy=='floor':
        reference_phase,reference_rate = terminal_reference
        terminal = probes>=phase[-1]-min(.12,.10*(phase[-1]-phase[0]))
        floor = .98*np.interp(probes[terminal],reference_phase,reference_rate)
        matrices.append(-weights[terminal])
        bounds.append(-floor**2)
    if joint_jerk_deg_s3 is not None:
        # j = sqrt(x) * (q''' x + 1.5 q'' x' + .5 q' x'').
        # Use the local speed cap in place of sqrt(x) in this linear guide.
        jerk = (shape(probes,3)[:,:,None]*weights[:,None,:]+1.5*ddq[:,:,None]*slope[:,None,:]
                +.5*dq[:,:,None]*basis(probes,2)[:,None,:]).reshape(-1,count)
        limit = np.repeat(np.deg2rad(joint_jerk_deg_s3)*ratio,q.shape[1])
        matrices.extend((jerk,-jerk))
        bounds.extend((limit,limit))
    integrated = (knots[4:]-knots[:-4])/4.
    solved = linprog(-integrated,A_ub=coo_matrix(np.vstack(matrices)).tocsr(),b_ub=np.concatenate(bounds),
                     bounds=[(0.,0.)]+[(1e-8,1.)]*(count-2)+[(0.,0.)],method='highs')
    if not solved.success:
        raise ValueError(f'smooth phase velocity optimization failed: {solved.message}')
    speed_squared = BSpline(knots,solved.x,3,extrapolate=False)
    if terminal_reference is not None and terminal_strategy=='blend':
        speed_squared = blend_terminal_speed(speed_squared,terminal_reference,phase[-1])
    inverse_samples = np.sort(np.r_[phase,phase[:-1]+.5*intervals])
    time,slopes = integrate_phase_speed(speed_squared,inverse_samples)
    return inverse_samples,time,slopes


def angular_jerk_stats(rotations):
    """Measure angular jerk from fixed-frame increments at the command rate."""
    if len(rotations)<8:
        return None
    advance = rotations[1:]@rotations[:-1].transpose(0,2,1)
    velocity = np.rad2deg(Rotation.from_matrix(advance).as_rotvec())/CONTROL_PERIOD_S
    jerk = savgol_filter(velocity,7,3,deriv=2,delta=CONTROL_PERIOD_S,axis=0)[3:-3]
    return percentiles(np.linalg.norm(jerk,axis=1))


def terminal_replay_duration(phase,period,source_window_s=.05):
    """Time assigned to the last part of the source recording, before endpoint hold."""
    times = np.arange(len(phase))*period
    last = max(phase[0],phase[-1]-source_window_s)
    return float(times[-1]-np.interp(last,phase,times))


def timed_schedule(model,shape,phase,knots,corridor,slopes=None,*,clock_smoothing_s=None):
    end=knots[-1]
    provisional=phase_clock(knots,phase) if slopes is None else CubicHermiteSpline(knots,phase,slopes)
    # Check both sides of Hermite and shape knots, where acceleration can
    # change discontinuously. The entire sampled path is checked again below.
    checks=knots
    if clock_smoothing_s is not None:
        provisional=smoothed_phase_clock(provisional,end,clock_smoothing_s)
        shape_times = [brentq(lambda tick:float(provisional(tick))-sample,0.,end) for sample in phase[1:-1]]
        checks=np.unique(np.r_[checks,provisional.t,shape_times])
    dense=np.unique(np.r_[np.arange(0.,end,CONTROL_PERIOD_S/5),checks,np.nextafter(checks[1:],0.)])
    phase_bounds = (phase[0],phase[-1])
    q,velocity,acceleration=dynamics(shape,provisional,dense,phase_bounds=phase_bounds)
    joint_limit=np.minimum(model.joint_speed,np.deg2rad(corridor.limits.joint_speed_deg_s))
    tcp_limit=min(model.linear_speed,corridor.limits.tcp_speed_mm_s/1000.)
    joint_speed_ratio = float(np.max(np.abs(velocity)/joint_limit))
    acceleration_ratio = float(np.max(np.abs(acceleration)/model.joint_acc))
    tcp_speed_ratio = float(np.max(tcp_speeds(model,q,velocity))/tcp_limit)
    stretch=max(1.,joint_speed_ratio,math.sqrt(acceleration_ratio),tcp_speed_ratio)*1.03
    ticks=math.ceil(end*stretch/CONTROL_PERIOD_S)
    time=np.arange(ticks+1)*CONTROL_PERIOD_S
    duration_scale=time[-1]/end
    if clock_smoothing_s is None:
        clock=phase_clock(knots*duration_scale,phase) if slopes is None else CubicHermiteSpline(
            knots*duration_scale,phase,slopes/duration_scale)
    else:
        def clock(t,order=0):
            return provisional(np.clip(t/duration_scale,0.,end),order)/duration_scale**order
    q,velocity,acceleration=dynamics(shape,clock,time,phase_bounds=phase_bounds)
    # Preserve exact endpoint bytes for checked research starts.
    q[0],q[-1]=shape(phase[0]),shape(phase[-1])
    failure=None
    for i,(a,b) in enumerate(zip(q,q[1:]),1):
        try:
            corridor.step(a,b,CONTROL_PERIOD_S)
            corridor.path(b,a)
        except (ResearchRejected,MotionRejected) as exc:
            failure=dict(tick=i,phase_s=float(clock(time[i])),reason=str(exc))
            break
    poses = [model.pose(row) for row in q]
    xyz = np.asarray([pose.translation for pose in poses])
    rotations = np.asarray([pose.rotation for pose in poses])
    jerk=(savgol_filter(xyz*1000.,7,3,deriv=3,delta=CONTROL_PERIOD_S,axis=0)[3:-3]
          if len(q)>=7 else np.empty((0,3)))
    joint_jerk=(savgol_filter(np.rad2deg(q),7,3,deriv=3,delta=CONTROL_PERIOD_S,axis=0)[3:-3]
                if len(q)>=7 else np.empty((0,q.shape[1])))
    summary=dict(duration_s=float(time[-1]),raw_schedule_duration_s=float(end),ticks=len(time),
                 first_rejection=failure,maximum_tcp_speed_mm_s=float(max(tcp_speeds(model,q,velocity))*1000.),
                 maximum_joint_speed_deg_s=float(np.rad2deg(np.max(np.abs(velocity)))),
                 maximum_joint_acceleration_deg_s2=float(np.rad2deg(np.max(np.abs(acceleration)))),
                 maximum_tcp_radius_mm=float(np.linalg.norm(xyz-xyz[0],axis=1).max()*1000.),
                 base_xyz_min_mm=(1000*np.min(xyz-xyz[0],axis=0)).tolist(),
                 base_xyz_max_mm=(1000*np.max(xyz-xyz[0],axis=0)).tolist(),
                 tcp_jerk_mm_s3=percentiles(np.linalg.norm(jerk,axis=1)),
                 joint_jerk_deg_s3=percentiles(np.max(np.abs(joint_jerk),axis=1)),
                 tcp_angular_jerk_deg_s3=angular_jerk_stats(rotations),
                 provisional_ratios=dict(joint_speed=joint_speed_ratio,joint_acceleration=acceleration_ratio,
                                         tcp_speed=tcp_speed_ratio))
    trace=dict(time_s=time.tolist(),phase_s=np.clip(clock(time),*phase_bounds).tolist(),
               joint_rad=q.tolist(),tcp_xyz_m=xyz.tolist())
    return summary,trace


def match_jerk(model,shape,phase,knots,slopes,corridor,reference,*,clock_smoothing_s=None,
               statistics=('p95',),initial=None,include_angular=False):
    """Stretch only the clock and measure the resulting 50 Hz targets again."""
    metrics = ('tcp_jerk_mm_s3','joint_jerk_deg_s3')
    if include_angular:
        metrics += ('tcp_angular_jerk_deg_s3',)
    options = dict(clock_smoothing_s=clock_smoothing_s)
    matched = initial or timed_schedule(model,shape,phase,knots,corridor,slopes,**options)
    stretch = matched[0]['duration_s']/knots[-1]

    def ratio(summary):
        return max((summary[quantity][stat]/max(1e-10,reference[quantity][stat])
                    for quantity in metrics if summary.get(quantity) and reference.get(quantity)
                    for stat in statistics),default=float('inf'))

    # The continuous third derivative scales with the cube of inverse time.
    # Recheck the estimate against actual sample intervals and the jerk filter.
    for _ in range(4):
        worst_ratio = ratio(matched[0])
        if worst_ratio<=1. or not np.isfinite(worst_ratio):
            break
        stretch *= np.cbrt(worst_ratio)*1.02
        spacing = clock_smoothing_s*stretch if clock_smoothing_s is not None else None
        matched = timed_schedule(model,shape,phase,knots*stretch,corridor,slopes/stretch,
                                 clock_smoothing_s=spacing)
    summary,path = matched
    return dict(summary,jerk_matches_reference=ratio(summary)<=1.),path


def analyze(model,trace,limits,*,corridor_start=None):
    phase=np.asarray(trace['phase_s'])
    q=np.asarray(trace['joints_rad'])
    if len(phase)<3 or not np.isfinite(phase).all() or not np.all(np.diff(phase)>0):
        raise ValueError('joint curve requires at least three ordered phase samples')
    corridor=Corridor(model,q[0] if corridor_start is None else corridor_start,limits)
    poses=[model.pose(row) for row in q]
    floor=np.array([corridor.minimum_step_time(a,b,pa,pb) for a,b,pa,pb in zip(q,q[1:],poses,poses[1:])])
    increments=np.diff(phase)
    uniform=(phase-phase[0])*max(1.,np.max(floor/increments))
    adaptive=np.r_[0.,np.cumsum(np.maximum(floor,increments))]
    # All options use the same joint positions at a given source phase.
    shape=PchipInterpolator(phase,q,axis=0)
    optimized,slopes=constrained_clock(model,shape,phase,limits)
    schedules = dict(uniform=timed_schedule(model,shape,phase,uniform,corridor),
                     adaptive=timed_schedule(model,shape,phase,adaptive,corridor),
                     constrained=timed_schedule(model,shape,phase,optimized,corridor,slopes))
    matched = match_jerk(model,shape,phase,optimized,slopes,corridor,schedules['uniform'][0],
                         initial=schedules['constrained'])
    matched[0]['jerk_matches_uniform'] = matched[0]['jerk_matches_reference']
    schedules['matched-jerk'] = matched
    return schedules


def save_preview_batch(output,source,fitted,schedules,variant):
    plans = []
    limits = schedules['clips'][0]['limits']
    clips = {clip['id']:clip for clip in fitted['clips']}
    for result in schedules['clips']:
        if result['limits'] != limits:
            raise ValueError('preview batch requires a common set of corridor limits')
        entry = result['variants'][variant]
        if entry['first_rejection'] is not None:
            raise ValueError(f'{result["clip"]} failed the scheduled corridor checks')
        if variant=='matched-jerk' and not entry['jerk_matches_uniform']:
            raise ValueError(f'{result["clip"]} exceeds the uniform jerk reference')
        path = json.loads((output/entry['trace']).read_text())
        curve = json.loads((Path(schedules['source'])/result['source_trace']).read_text())
        clip = clips[result['clip']]
        start = path['joint_rad'][0]
        if start != clip['initial_joints_rad']:
            raise ValueError('preview requires the original, unmoved starting posture')
        index = np.searchsorted(curve['phase_s'],path['phase_s'],side='right')-1
        sequences = np.asarray(curve['sequence'])[np.clip(index,0,len(curve['sequence'])-1)]
        plans.append(dict(schema=1,channel=clip['channel'],start_q_rad=start,q_rad=path['joint_rad'],
                          quest_sequences=sequences.tolist(),limits=limits,certified_adjacent_clearance=True,
                          zero_motion_only=True,source_experiment=source,source_clip_id=clip['id'],
                          candidate=f'{clip["id"]}-{variant}',retained_ticks=len(sequences),source_ticks=clip['raw_samples'],
                          trim_reason=None))
    save_batch(output/'preview_batch',plans,limits,'listed',source_schedule_variant=variant)


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('fit_directory',type=Path)
    parser.add_argument('--output',type=Path,required=True)
    parser.add_argument('--tcp-speed-mm-s',type=float,default=100.)
    parser.add_argument('--joint-speed-deg-s',type=float,default=30.)
    parser.add_argument('--preview-variant',choices=('uniform','adaptive','constrained','matched-jerk'),
                        help='produce a read-only batch from the original starting posture')
    args=parser.parse_args()
    fitted=json.loads((args.fit_directory/'results.json').read_text())
    source=json.loads((Path(fitted['source'])/'experiment.json').read_text())
    args.output.mkdir(parents=True,exist_ok=False)
    models={}
    report=dict(source=str(args.fit_directory.resolve()),
                method=('All clocks use the same joint curve with monotone piecewise cubic interpolation. '
                        'Enforce zero phase speed at each endpoint, check joint acceleration from the device, '
                        'and measure commanded velocity. Stretch the complete schedule when needed. Independently '
                        'check all 20 ms targets and interpolated joint segments in each direction. '
                        'Jerk uses a seven-point cubic Savitzky–Golay filter at 50 Hz. No physical motion.'),clips=[])
    for clip in fitted['clips']:
        arm=clip['channel']
        if arm not in models:
            models[arm]=configured_model(source['device_manifest'][arm])
            models[arm].certify_adjacent_clearance()
        for fit_result in clip['results']:
            trace=json.loads((args.fit_directory/fit_result['trace']).read_text())
            limits=Limits(clip['radius_mm'],180.,fit_result['joint_bound_deg'],args.tcp_speed_mm_s,args.joint_speed_deg_s,10)
            schedules=analyze(models[arm],trace,limits)
            entry=dict(clip=clip['id'],channel=arm,source_trace=fit_result['trace'],limits=asdict(limits),
                       original_duration_s=trace['phase_s'][-1]-trace['phase_s'][0],variants={})
            for name,(summary,path) in schedules.items():
                filename=f'{Path(fit_result["trace"]).stem}_{name}.json'
                document(args.output/filename,path)
                entry['variants'][name]=dict(summary,trace=filename)
            report['clips'].append(entry)
            print(clip['id'],fit_result['trace'],[(name,round(summary['duration_s'],3),summary['first_rejection'])
                                                for name,(summary,_) in schedules.items()],flush=True)
    document(args.output/'results.json',report)
    if args.preview_variant:
        save_preview_batch(args.output,fitted['source'],fitted,report,args.preview_variant)


if __name__=='__main__':
    main()
