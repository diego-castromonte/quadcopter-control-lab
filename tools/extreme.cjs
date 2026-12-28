const fs=require('fs'),vm=require('vm');
const simulate=vm.runInNewContext(['gains','engine'].map(f=>fs.readFileSync('docs/'+f+'.js','utf8')).join('\n')+'\nsimulate');
let rows=['Plant,Substeps,MAE_pct,PeakRate_rad_s,LastSecond_rms_deg,MotorSeconds'];
for(let sub of [1,2])for(let full of [false,'rot','kin',true]){
 const ref=[.875,.525,.35],run=simulate(true,full,ref,undefined,0,8,sub);
 let loss=0,rate=0,tail=0;
 run.points.forEach((p,j)=>ref.forEach((r,i)=>{
  let e=p[i+1]-r;
  loss+=Math.abs(e)/r*100/24000*(j===0||j===8000?.5:1);
  if(j>7000)tail+=e*e/3000;
  rate=Math.max(rate,Math.abs(p[i+4]));
 }));
 rows.push([String(full),sub,loss,rate,Math.sqrt(tail)*180/Math.PI,run.sat].join(','));
}
fs.writeFileSync('validation/extreme.csv',rows.join('\n')+'\n');
