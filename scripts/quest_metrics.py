"""Calculate within-clutch tracking errors in metres and seconds."""
import os
from pathlib import Path
import subprocess
import sys
import tempfile
import json

import numpy as np
from scipy.signal import savgol_filter

from quest_episode import document

NAMES = ('hand','command','measured')
PAIRS = ((0,1),(1,2),(0,2))


def metrics(segments, destination, *, render_plot=True):
    """Each segment holds three independent (monotonic_ns, XYZ_m) series."""
    accumulated = [[] for _ in PAIRS]
    delay_stats = np.zeros((3,31,3))
    plots = []
    dt = .02
    period = {k:[] for k in NAMES}
    for series in segments:
        axes=[]
        for name in NAMES:
            samples=sorted(dict(series[name]).items())
            t=np.array([v[0]*1e-9 for v in samples])
            xyz=np.array([v[1] for v in samples])
            period[name].extend(np.diff(t).tolist())
            axes.append((t,xyz))
        if min(len(t) for t,_ in axes)<2:
            continue
        grid=np.arange(max(t[0] for t,_ in axes),min(t[-1] for t,_ in axes),dt)
        if not len(grid):
            continue
        valid=np.ones(len(grid),dtype=bool)
        values=[]
        for t,xyz in axes:
            ix=np.clip(np.searchsorted(t,grid),1,len(t)-1)
            valid &= (t[ix]-t[ix-1]) <= .12
            values.append(np.stack([np.interp(grid,t,xyz[:,k]) for k in range(3)],axis=1))
        for idx in np.split(np.flatnonzero(valid),np.flatnonzero(np.diff(np.flatnonzero(valid))>1)+1):
            if len(idx)<11:
                continue
            t=grid[idx]
            p=np.array([v[idx] for v in values])*1000
            v=savgol_filter(p,9,2,deriv=1,delta=dt,axis=1)[:,4:-4]
            a=savgol_filter(p,9,2,deriv=2,delta=dt,axis=1)[:,4:-4]
            plots.append([t.tolist(),p.tolist()])
            for pair,(i,j) in enumerate(PAIRS):
                err=np.stack([np.linalg.norm(d,axis=1) for d in
                        (p[j,4:-4]-p[i,4:-4],v[j]-v[i],a[j]-a[i])],axis=1)
                accumulated[pair].append(err)
                # Use identical source support at every lag, with per-segment DC removed.
                n=v.shape[1]-30
                if n<20:
                    continue
                u=v[i,:n]-v[i,:n].mean(axis=0)
                for lag in range(31):
                    w=v[j,lag:lag+n]-v[j,lag:lag+n].mean(axis=0)
                    delay_stats[pair,lag]+=[(u*w).sum(),(u*u).sum(),(w*w).sum()]
    result=dict(method='Per-axis linear time interpolation at 50 Hz within a clutch; gaps >120 ms excluded. XYZ vector RMSE. Velocity/acceleration: centered 9-point quadratic Savitzky-Golay derivative (160 ms span), 4 edges discarded. Delay: peak normalized 3-axis velocity correlation over 0..600 ms at 20 ms steps.',pairs={})
    result['median_sample_hz']={k:float(1/np.median(v)) if v else None for k,v in period.items()}
    for pair,(i,j) in enumerate(PAIRS):
        if not accumulated[pair]:
            continue
        errors=np.concatenate(accumulated[pair])
        stats=delay_stats[pair]
        norm=(stats[:,1]*stats[:,2])**.5
        corr=np.divide(stats[:,0],norm,out=np.zeros_like(norm),where=norm>1e-8)
        lag=int(np.argmax(corr))
        result['pairs'][NAMES[i]+'_'+NAMES[j]]=dict(
            rms_mm=float(np.mean(errors[:,0]**2)**.5),rms_mm_s=float(np.mean(errors[:,1]**2)**.5),
            rms_mm_s2=float(np.mean(errors[:,2]**2)**.5),analyzed_s=len(errors)*dt,
            correlation=float(corr[lag]),lag_ms=lag*20 if corr[lag]>.35 and lag<30 else None,
            lag_peak_at_search_limit=lag==30)
    document(destination.with_suffix('.json'),result)
    if plots and render_plot:
        # This machine already has matplotlib in base Python; keep ROS/IK dependencies isolated.
        with tempfile.NamedTemporaryFile(mode='w',suffix='.json') as fp:
            json.dump(plots,fp);fp.flush()
            env={k:v for k,v in os.environ.items() if k not in ('PYTHONPATH','PYTHONNOUSERSITE','PYTHONHOME','LD_LIBRARY_PATH')}
            env.update(MPLBACKEND='Agg',MPLCONFIGDIR='/tmp/nero-mpl-'+str(os.getuid()))
            base=Path.home()/'miniconda3/bin/python'
            subprocess.run([str(base),str(Path(__file__).with_name('quest_plot.py')),fp.name,str(destination.with_suffix('.png'))],check=True,env=env)
    return result
