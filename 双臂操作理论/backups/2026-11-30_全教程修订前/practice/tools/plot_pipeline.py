"""Plot the saved same-model trajectory; matplotlib is optional for figure rebuild."""
from pathlib import Path
import sys
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from closed_chain_planning import distances,MARGIN

practice=Path(__file__).resolve().parents[1]
data=np.load(practice/'results/03_closed_chain_pipeline.npz')
t,q,qd,qdd=(data[k] for k in ['t','q','qd','qdd'])
fig,axes=plt.subplots(3,1,figsize=(10,7),sharex=True,constrained_layout=True)
for j in range(4):axes[0].plot(t,q[:,j],label=f'q{j+1}')
axes[0].set_ylabel('Joint angle [rad]');axes[0].legend(ncol=4,loc='best')
distance=np.array([min(distances(v)) for v in q])
axes[1].plot(t,distance*1000,label='Minimum sampled clearance')
axes[1].axhline(MARGIN*1000,color='#b45309',linestyle='--',label='Required 15 mm')
axes[1].set_ylabel('Clearance [mm]');axes[1].legend(loc='best')
axes[2].plot(t,np.max(np.abs(qd)/data['vmax'],axis=1),label='Velocity utilization')
axes[2].plot(t,np.max(np.abs(qdd)/data['amax'],axis=1),label='Acceleration utilization')
axes[2].axhline(1,color='#b45309',linestyle='--',label='Limit = 1')
axes[2].set_ylabel('Utilization');axes[2].set_xlabel('Common time [s]');axes[2].legend(loc='best')
for ax in axes:
 ax.grid(alpha=.2)
 for index in range(1000,len(t)-1,1000):ax.axvline(t[index],color='#94a3b8',linestyle=':',linewidth=.8)
fig.suptitle('One closed-chain path: common time, sampled clearance and motion limits')
output=practice.parent/'assets/figures/03_closed_chain_planning/pipeline_validation.svg'
fig.savefig(output,metadata={'Date':None});plt.close(fig)
print(output)
