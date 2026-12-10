#!/usr/bin/env python3
"""Compare the original Quest reference with plans and aligned encoder feedback."""

import argparse
from collections import Counter, defaultdict
import hashlib
import json
from pathlib import Path

import matplotlib.pyplot as plt
from matplotlib.lines import Line2D
import numpy as np


COLORS = ('#1864ab','#bf4b24','#2a7f62')


def plot_clip(directory,axes,measured,label=None):
    trace = json.loads((directory/'test_timeline.json').read_text())
    certificate = (directory/'qualification.json').read_bytes()
    report = json.loads(certificate)
    phase = np.asarray(trace['raw_phase_s'])
    raw = np.asarray(trace['raw_target_tcp'])
    planned = np.asarray(trace['planned_tcp_at_raw_phase'])
    scheduled = np.asarray(trace['scheduled_tcp'])
    origin = raw[0,:3,3]
    position = 1000*np.linalg.norm(planned[:,:3,3]-raw[:,:3,3],axis=1)
    relative = np.swapaxes(raw[:,:3,:3],1,2)@planned[:,:3,:3]
    cosine = (np.trace(relative,axis1=1,axis2=2)-1)/2
    angle = np.rad2deg(np.arccos(np.clip(cosine,-1,1)))
    feedback = measured['encoder_on_quest_phase'] if measured else []
    if measured and (not feedback or (measured['channel'],measured['clip'])!=(report['channel'],report['clip'])):
        raise ValueError(f'{report["clip"]}: encoder trace does not match the test timeline')
    tracks,errors,cadence = axes

    heading = f'{report["clip"]}  ·  {report["channel"]}  |  {phase[-1]:.2f} s recorded → {report["test"]["duration_s"]:.2f} s paced'
    if label:
        heading = f'{label}\n{heading}'
    tracks.set_title(heading,loc='left',fontsize=12,weight='bold')
    for axis,color in enumerate(COLORS):
        tracks.plot(phase,1000*(raw[:,axis,3]-origin[axis]),color=color,lw=1.3,ls='--',alpha=.68)
        tracks.plot(phase,1000*(planned[:,axis,3]-origin[axis]),color=color,lw=1.75,ls=':' if feedback else '-')
        for segment in feedback:
            tracks.plot(segment['quest_phase_s'],np.asarray(segment['encoder_position_mm'])[:,axis]-1000*origin[axis],
                        color=color,lw=1.35)
    handles = [Line2D([0],[0],color=color,label=axis) for axis,color in zip('XYZ',COLORS)]
    handles.extend((Line2D([0],[0],color='#46566b',ls='--',label='Quest 1:1'),
                    Line2D([0],[0],color='#46566b',ls=':' if feedback else '-',label='Planned')))
    if feedback:
        handles.append(Line2D([0],[0],color='#46566b',label='Encoder'))
    tracks.legend(handles=handles,loc='best',ncols=3,fontsize=8)
    tracks.set_ylabel('Base-frame TCP shift (mm)')
    tracks.tick_params(labelbottom=False)

    degrees = errors.twinx()
    errors.plot(phase,position,color=COLORS[0],lw=1.65,ls=':' if feedback else '-')
    degrees.plot(phase,angle,color=COLORS[1],lw=1.35,ls=':' if feedback else '-.')
    for segment in feedback:
        errors.plot(segment['quest_phase_s'],segment['position_error_mm'],color=COLORS[0],lw=1.35)
        degrees.plot(segment['quest_phase_s'],segment['rotation_error_deg'],color=COLORS[1],lw=1.35,ls='-.')
    if feedback:
        position = np.concatenate([s['position_error_mm'] for s in feedback])
        angle = np.concatenate([s['rotation_error_deg'] for s in feedback])
    for axis,values,color,name in ((errors,position,COLORS[0],'Position error (mm)'),
                                  (degrees,angle,COLORS[1],'Orientation error (°)')):
        axis.set_ylabel(name,color=color)
        axis.tick_params(axis='y',colors=color)
        axis.set_ylim(0,max(float(values.max())*1.14,.001))
    errors.set(xlabel='Time within original Quest recording (s)',xlim=tracks.get_xlim())
    degrees.spines['top'].set_visible(False)
    rms_mm,rms_deg = (np.sqrt(np.mean(values**2)) for values in (position,angle))
    score_label = 'Encoder RMSE (replay grid)' if feedback else 'Planned RMSE (Quest grid)'
    errors.text(.985,.95,f'{score_label}  {rms_mm:.2f} mm  /  {rms_deg:.2f}°',
                fontsize=9,va='top',ha='right',transform=errors.transAxes,
                bbox=dict(facecolor='white',edgecolor='#dbe4ee',pad=4))

    dt = trace['scheduled_period_s']
    t = dt*np.arange(len(scheduled))
    speed = 1000*np.linalg.norm(np.diff(scheduled[:,:3,3],axis=0),axis=1)/dt
    batch_dir = 'diagnostic_virtual_batch' if 'diagnostic_tcp_radius_mm' in report else 'preview_batch'
    batch = json.loads((directory/batch_dir/'batch.json').read_text())
    limit = batch['limits']['tcp_speed_mm_s']
    cadence.plot(t[1:]-dt/2,speed,color='#295086',lw=1.55,label=f'{dt*1000:g} ms waypoint speed')
    cadence.axhline(limit,color=COLORS[1],ls='--',lw=1.15,label=f'{limit:g} mm/s limit')
    cadence.set(ylim=(0,1.12*max(limit,speed.max())),xlim=(0,t[-1]),
                xlabel='Time within paced replay (s)',ylabel='TCP speed (mm/s)')
    cadence.legend(loc='lower right',fontsize=8)
    for axis in axes:
        axis.spines[['top','right']].set_visible(False)
        axis.grid(axis='y',alpha=.22)
        axis.set_axisbelow(True)
    return (report['channel'],report['clip']),(tracks,errors,degrees,cadence)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('qualification',type=Path,nargs='+')
    parser.add_argument('--output',type=Path,required=True)
    parser.add_argument('--physical-metrics',type=Path,nargs='+',help='overlay measured feedback from full-path metrics')
    parser.add_argument('--label',action='append',help='variant label, once per qualification in plot order')
    args = parser.parse_args()
    if args.label and len(args.label)!=len(args.qualification):
        parser.error('--label must be supplied once per qualification')
    digests = [hashlib.sha256((directory/'qualification.json').read_bytes()).hexdigest()
               for directory in args.qualification]
    occurrences = Counter(digests)
    measurements = defaultdict(list)
    for file in args.physical_metrics or []:
        for entry in json.loads(file.read_text())['full_path_input_tracking']['rounds']:
            measurements[entry['qualification_sha256']].append(entry)
    for digest,entries in measurements.items():
        if len(entries)>1 and occurrences[digest]!=len(entries):
            raise ValueError(f'multiple encoder traces for {entries[0]["clip"]} qualification {digest}; '
                             'supply the matching number of columns in physical-metrics order')
    cols = len(args.qualification)
    figure,axes = plt.subplots(3,cols,figsize=(6.7*cols,8.9),layout='constrained',squeeze=False)
    figure.set_facecolor('#f8fafc')
    figure.suptitle('Original Quest input and NERO replay' if measurements else 'Original Quest input and offline NERO replay plan',
                    fontsize=19,weight='bold',x=.025,ha='left')
    comparable = defaultdict(list)
    used = Counter()
    for directory,digest,column,label in zip(args.qualification,digests,axes.T,args.label or [None]*cols):
        entries = measurements.get(digest,[])
        measured = entries[used[digest] if len(entries)>1 else 0] if entries else None
        used[digest] += 1
        identity,plot_axes = plot_clip(directory,column,measured,label)
        comparable[identity].append(plot_axes)
    for columns in comparable.values():
        if len(columns)>1:
            for same_metric in zip(*columns):
                bounds = [axis.get_ylim() for axis in same_metric]
                for axis in same_metric:
                    axis.set_ylim(min(low for low,_ in bounds),max(high for _,high in bounds))
    args.output.parent.mkdir(parents=True,exist_ok=True)
    figure.savefig(args.output,dpi=160,bbox_inches='tight',pad_inches=.16)


if __name__=='__main__':
    main()
