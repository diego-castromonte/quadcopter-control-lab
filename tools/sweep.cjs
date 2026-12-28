// node tools/sweep.cjs from repository root
const fs=require('fs'),vm=require('vm');
const simulate=vm.runInNewContext(['gains','engine'].map(f=>fs.readFileSync('docs/'+f+'.js','utf8')).join('\n')+'\nsimulate');
const lines=['Controller,Scale,Axis,Target_deg,GapRMS_pct,PeakGap_deg,HoverMAE_pct,FullMAE_pct,Penalty_pp,HoverRate,FullRate,HoverSat_s,FullSat_s'];
for (const sf of [false,true]) for(const s of [.02,.175,.5,1,1.4,1.75]){
 const ref=[.5*s,.3*s,.2*s];
 const h=simulate(sf,false,ref),f=simulate(sf,true,ref);
 ref.forEach((r,i)=>{
  let err=0,gap=0,eh=0,ef=0,ph=0,pf=0;
  h.points.forEach((a,j)=>{
   const b=f.points[j],d=a[i+1]-b[i+1],w=(j===0||j===8000?.5:1)/8000;
   err+=w*d*d;gap=Math.max(gap,Math.abs(d));
   eh+=w*Math.abs(a[i+1]-r)*100/r;ef+=w*Math.abs(b[i+1]-r)*100/r;
   ph=Math.max(ph,Math.abs(a[i+4]));pf=Math.max(pf,Math.abs(b[i+4]));
  });
  lines.push([sf?'Enhanced SF':'PID',s,['roll','pitch','yaw'][i],r*180/Math.PI,100*Math.sqrt(err)/r,gap*180/Math.PI,eh,ef,ef-eh,ph,pf,h.sat,f.sat].join(','));
 });
}
fs.writeFileSync('docs/sweep.csv',lines.join('\n')+'\n');
