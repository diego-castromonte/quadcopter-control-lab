import pandas as pd,numpy as np,matplotlib.pyplot as plt
from pathlib import Path
import os
os.chdir(Path(__file__).parent)
r=pd.read_csv('results.csv')
o=pd.read_csv('original.csv')
for plant in ['Full','Hover']:
 a=r[(r.cap_N>10)&(r.plant==plant.lower())].copy()
 a['Controller']=a.controller.map({'PID_step':'PID','SF_ramp':'Enhanced SF'})
 a['Scale']=a.scale_pct/100
 m=o.merge(a.rename(columns={'axis':'Axis'}),on=['Controller','Scale','Axis'])
 assert len(m)==36
 print(plant,abs(m.target_MAE_pct-m[plant+'MAE_pct']).max(),abs(m.peak_body_rad_s-m[plant+'Rate']).max())
a,b=[pd.read_csv('SF_'+s+'_nominal.csv') for s in ['ramp','truth']]
print(a.filter(regex='requested').min().min(),a.filter(regex='requested').max().max(),np.rad2deg(a.true_pitch_rad).max())
fig,axs=plt.subplots(3,1,figsize=(10,6.5),sharex=True,layout='constrained')
fig.suptitle('175% maneuver   /   Same gains, same ramp, different feedback',fontsize=16,weight='bold')
for ax,v in zip(axs,['roll','pitch','yaw']):
 for df,key,c,label in [(a,'true','#bd471e','Observer feedback'),(b,'true','#126694','Exact state feedback'),(a,'demand','#343947','Ramped command')]:
  ax.plot(a.time_s,np.rad2deg(df[key+'_'+v+'_rad']),color=c,label=label,lw=1.8,ls='--' if key=='demand' else '-')
 ax.set_ylabel(v.title()+' (°)');ax.grid(alpha=.2);ax.spines[['top','right']].set_visible(False);ax.set_xlim(0,8)
axs[0].legend(loc='lower right',fontsize=9,ncol=3);axs[-1].set_xlabel('Time (s)     •     Full nonlinear simulation, 11.50 N per motor, no disturbance')
fig.savefig('Observer-test.png',dpi=160)
