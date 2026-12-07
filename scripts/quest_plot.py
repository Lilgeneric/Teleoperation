"""Render the three independent trajectories on one host-monotonic time axis."""
import json
import sys
import matplotlib.pyplot as plt
import numpy as np

segments=json.load(open(sys.argv[1]))
fig, axes=plt.subplots(3,1,sharex=True,figsize=(12,6),layout='constrained')
origin=segments[0][0][0]
for seg,(times,positions) in enumerate(segments):
    for axis,(ax,label) in enumerate(zip(axes,'XYZ')):
        for i,(name,color) in enumerate(zip(('Mapped Quest','Sent target (FK)','Measured joints (FK)'),('#4b55ac','#df8130','#107259'))):
            ax.plot(np.array(times)-origin,np.array(positions[i])[:,axis],color=color,lw=1.1,label=name if seg==0 else None)
        ax.set_ylabel(label+' (mm)')
        ax.grid(alpha=.18)
axes[0].legend(loc='upper right',ncol=3)
axes[-1].set_xlabel('Host monotonic time from first compared sample (s)')
fig.savefig(sys.argv[2],dpi=155)
