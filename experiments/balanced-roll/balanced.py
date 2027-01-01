import numpy as np, ctypes as C
from pathlib import Path
import os
os.chdir(Path(__file__).resolve().parent)
run=C.CDLL('./roll.so').run
arr=np.ctypeslib.ndpointer(dtype='float64',flags='C_CONTIGUOUS')
run.argtypes=[arr,C.c_double,C.c_double,C.c_double,arr,arr];run.restype=None
base=np.array([3.7406,4,.1,4,.02,.21577,.28863,1.7645])
def sim(g,ref=.5,cap=11.497,tau=0,seed=0):
 n=np.zeros((801,2))
 if seed==-1:n[:,1]=np.pi/180
 if seed>0:n=np.deg2rad(np.random.default_rng(seed).normal(size=n.shape)*[.1,.5])
 y=np.empty((8001,4));run(np.ascontiguousarray(g),ref,cap,tau,n,y)
 return y.T
def stats(a,ref):
 y=a/ref
 last=np.flatnonzero(abs(y-1)>.02)
 return np.array([(np.argmax(y>=.9)-np.argmax(y>=.1))*.001,(last[-1]+1)*.001 if last.size else 0,max(0,y.max()-1)*100,np.trapezoid(abs(a-ref),dx=.001)])
if __name__=='__main__':
 for kd in [0,.1,.25,.5,1,2]:
  g=base.copy();g[2]=kd
  a,p,c,s=sim(g);print(kd,stats(a,.5),abs(p).max(),np.rad2deg(abs(a-sim(g,tau=-.01)[0]).max()))
def evaluate(g,hold=0):
 ref,cap,tau,seeds=[(.5,5.85,-.01,[27,28]),(-.35,5.82,.013,[71,72]),(.22,5.85,.01,[33,34]),(-.42,5.84,-.012,[101,102,103,104,105]),(.29,6,.008,[111,112,113,114,115])][hold]
 a,p,c,_=sim(g,ref);d=sim(g,ref,tau=tau)[0];b=sim(g,0,seed=-1)[0]
 h,_,_,sat=sim(g,ref,cap,tau)
 rise,settle,os_,iae=stats(a,ref)
 rms=lambda x: np.sqrt(np.mean(x*x))
 noise=[];ripple=[]
 for seed in seeds:
  v,w,u,_=sim(g,0,seed=seed)
  noise.append(np.rad2deg(rms(v)));ripple.append(u.std())
 dev=abs(a-d);post=np.trapezoid(dev[2000:],dx=.001)
 vals=np.array([rise,settle,os_,iae,np.rad2deg(dev.max()),post,np.rad2deg(abs(b[4000:]).max()),np.mean(noise),np.mean(ripple),rms(c),np.trapezoid(abs(h-ref),dx=.001),np.trapezoid(sat,dx=.001),abs(p).max()])
 return vals
if __name__=='__main__':print(evaluate(base),evaluate(base,True))
def score(v):
 x=v/np.array([1,2,2,.33,.5,.01,.01,.025,.005,.02,.35,.2,.6])
 return .25*x[:4].mean()+.25*x[4:7].mean()+.2*x[7]+.15*x[8:10].mean()+.15*x[10:12].mean()+max(x[-1]-1,0)*3
if __name__=='__main__':
 from sklearn.gaussian_process import GaussianProcessRegressor
 from sklearn.gaussian_process.kernels import Matern
 from scipy.special import ndtr
 from scipy.stats import qmc
 lo=np.array([2.8,2,0,1.5,.01,.16,.18,.9]);hi=np.array([5,6,.35,6,.06,.32,.45,3])
 X=list(qmc.LatinHypercube(8,seed=57).random(12));X.insert(0,(base-lo)/(hi-lo))
 Y=[];rng=np.random.default_rng(72)
 for i in range(120):
  if i>=13:
   gp=GaussianProcessRegressor(kernel=Matern(length_scale=0.65,nu=2.5),optimizer=None,alpha=1e-5,normalize_y=True).fit(X,Y)
   pool=np.vstack([rng.random((3000,8)),np.clip(X[np.argmin(Y)]+rng.normal(size=(3000,8))*(.06 if i%2 else .2),0,1)])
   m,s=gp.predict(pool,return_std=True);s=np.maximum(s,1e-12);z=(min(Y)-m-.001)/s
   X.append(pool[np.argmax(s*(z*ndtr(z)+np.exp(-z*z/2)/np.sqrt(2*np.pi)))])
  Y.append(np.mean([score(evaluate(lo+X[i]*(hi-lo),j)) for j in range(3)]))
 g=lo+X[np.argmin(Y)]*(hi-lo)
 np.savetxt('trials2.csv',np.c_[lo+np.array(X)*(hi-lo),Y],delimiter=',',header='Kp_roll_angle,Ki_roll_angle,Kd_roll_angle,Kaw_roll_angle,Tf_roll_angle,Kp_roll_rate,Ki_roll_rate,Kaw_roll,Score',comments='')
 print(g)
 rows=[]
 for hold in range(5):
  for v in (base,g):
   m=evaluate(v,hold);print(hold,score(m),m);rows.append([int(hold),int(v is g),*m,score(m)])
 np.savetxt('checks2.csv',rows,delimiter=',',header='Scenario,Candidate,Rise_s,Settling_s,OS_pct,IAE_rad_s,DistPeak_deg,DistGap_rad_s,BiasTail_deg,NoiseRMS_deg,Ripple_N,Effort_N,StressIAE_rad_s,Sat_motor_s,PeakRate_rad_s,Score',comments='')
