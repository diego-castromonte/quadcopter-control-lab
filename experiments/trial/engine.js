// All torques in N m. Four motor states are deviations from level hover.
const hover=2.344*9.81/4, arm=.25/Math.sqrt(2), k=.02;
const signs=[[1,-1,-1,1],[1,1,-1,-1],[1,-1,1,-1]];
const coeff=[arm,arm,k],J=[.02,.02,.03],axis=[0,1,2],motors=[0,1,2,3];
const dot=(a,b)=>a.reduce((s,v,i)=>s+v*b[i],0);
const torque=f=>axis.map(i=>coeff[i]*dot(signs[i],f));
const clamp=(v,l,h)=>Math.min(h,Math.max(l,v));
function simulate(sf,full,target,limit=2*hover,step=0,seconds=8,sub=1,opts={}){
 const shaped=sf?(opts.shape?.sf??true):(opts.shape?.pid??false);
 if(opts.log&&!Array.isArray(opts.log))throw Error("Expected log array");
 const P=gains.PID_opt,S=gains.SF_opt;
 const vector=field=>['roll','pitch','yaw'].map(n=>P[field.replace('@',n)]);
 const angle=vector('Kp_@_angle'),kp=vector('Kp_@_rate'),ki=vector('Ki_@_rate'),aw=vector('Kaw_@');
 let x=Array(sf?23:13).fill(0),cmd,clipped,desired,dist,points=[],sat=0;
 function rhs(y){
  const [phi,theta,psi,p,q,r]=y,sp=Math.sin(phi),cp=Math.cos(phi),st=Math.sin(theta),ct=Math.cos(theta);
  const yaw=(q*sp+r*cp)/ct;
  const da=(full===true||full==="kin")?[p+yaw*st,q*cp-r*sp,yaw]:[p,q,r];
  const tau=torque(y.slice(6,10));
  const cross=(full===true||full==="rot")?[-.01*q*r,.01*p*r,0]:[0,0,0];
  const dw=axis.map(i=>(tau[i]+cross[i]+dist-.015*y[3+i])/J[i]);
  let e,u;
  if(sf){
   const hat=opts.truth?y.slice(0,10):y.slice(13),integral=y.slice(10,13);
   cmd=motors.map(i=>dot(S.N[i],desired)-dot(S.Kx_int[i],hat)-dot(S.Ki_int[i],integral));
  }else{
   const [a,b,c]=axis.map(i=>angle[i]*(desired[i]-y[i]));
   e=[a-c*st,b*cp+c*sp*ct,-b*sp+c*cp*ct].map((v,i)=>clamp(v,-.5,.5)-y[3+i]);
   u=e.map((v,i)=>kp[i]*v+y[10+i]);
   cmd=motors.map(m=>axis.reduce((s,i)=>s+signs[i][m]*u[i]/(4*coeff[i]),0));
  }
  clipped=cmd.map(v=>clamp(v,-hover,limit-hover));
  const df=motors.map(i=>20*(clipped[i]-y[6+i]));
  if(!sf){
   const ts=torque(clipped);
   return [...da,...dw,...df,...axis.map(i=>ki[i]*e[i]+aw[i]*(ts[i]-u[i]))];
  }
  const diff=clipped.map((v,i)=>v-cmd[i]);
  const di=axis.map(i=>desired[i]-y[i]+dot(S.Kaw_sf[i],diff));
  const h=y.slice(13),th=torque(h.slice(6)),res=y.slice(0,6).map((v,i)=>v-h[i]);
  const dh=[...h.slice(3,6),...axis.map(i=>(th[i]-.015*h[3+i])/J[i]),...motors.map(i=>20*(clipped[i]-h[6+i]))];
  return [...da,...dw,...df,...di,...dh.map((v,i)=>v+dot(gains.L[i],res))];
 }
 const dt=.001/sub;
 for(let n=0;n<=seconds*1000*sub;n++){
  const ms=Math.floor(n/sub);
  desired=!shaped?target:target.map(v=>Math.sign(v)*Math.min(Math.abs(v),(ms+1)*.001*S.ref_rate_limit));
  dist=ms>=2000?step:0;
  if(!x.every(Number.isFinite))throw Error("Nonfinite state");
  const a=rhs(x);
  if(opts.log&&n%sub===0){
   const state=x.slice(0,10),estimate=sf?x.slice(13):[];
   opts.log.push([n*dt,...target,...desired,...state,...estimate,...estimate.map((v,i)=>state[i]-v),...x.slice(10,13),...[cmd,clipped,x.slice(6,10)].flatMap(arr=>arr.map(v=>v+hover))]);
  }
  if(n%sub===0)points.push([n*dt,...x.slice(0,6),...cmd.map(v=>v+hover),...x.slice(6,10).map(v=>v+hover)]);
  if(n===seconds*1000*sub)break;
  sat+=dt*cmd.filter((v,i)=>Math.abs(v-clipped[i])>1e-8).length;
  const next=(v,h)=>x.map((z,i)=>z+v[i]*h);
  const b=rhs(next(a,dt/2)),c=rhs(next(b,dt/2)),d=rhs(next(c,dt));
  x=x.map((v,i)=>v+dt*(a[i]+2*b[i]+2*c[i]+d[i])/6);
  if(Math.abs(x[1])>1.4||!Number.isFinite(x[0]))throw Error('Outside pitch range');
 }
 return {points,sat};
}
