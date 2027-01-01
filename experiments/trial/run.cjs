const fs=require('fs');
process.chdir(__dirname);
const simulate=Function(['gains','engine'].map(f=>fs.readFileSync(f+'.js','utf8')).join('\n')+'\nreturn simulate')();
const rows=['controller,scale_pct,plant,cap_N,axis,target_MAE_pct,demand_MAE_pct,peak_body_rad_s,saturated_motor_s'];
const axes=['roll','pitch','yaw'],state=[...axes.map(v=>v+'_rad'),'p_rad_s','q_rad_s','r_rad_s',...[1,2,3,4].map(i=>'deltaF'+i+'_N')];
const header=['time_s',...['target','demand'].flatMap(k=>axes.map(v=>k+'_'+v+'_rad')),...['true','estimated','error'].flatMap(k=>state.map(v=>k+'_'+v)),...axes.map(v=>'integral_'+v+'_rad_s'),...['requested','limited','actual'].flatMap(k=>[1,2,3,4].map(i=>k+i+'_N'))];
for(const scale of [1.75,1,.02,.175,.5,1.4])for(const cap of [2*2.344*9.81/4,6])for(const full of [true,false])for(const mode of ['PID_step','PID_ramp','SF_ramp','SF_truth']){
 if(mode==='SF_truth'&&(scale!==1.75||!full))continue;
 const sf=mode.startsWith('SF'),target=[.5,.3,.2].map(v=>v*scale),log=[];
 const {sat}=simulate(sf,full,target,cap,0,8,1,{log,shape:{pid:mode==='PID_ramp'},truth:mode==='SF_truth'});
 if(full&&scale===1.75&&sf)fs.writeFileSync(mode+'_'+(cap===6?'6N':'nominal')+'.csv',[header,...log].map(a=>a.join(',')).join('\n'));
 let avg=0,dem=0;
 target.forEach((v,j)=>{
 let a=0,b=0,p=0;
 log.forEach((x,i)=>{const w=(i===0||i===8000?.5:1)/80/v;a+=w*Math.abs(x[7+j]-v);b+=w*Math.abs(x[7+j]-x[4+j]);p=Math.max(p,Math.abs(x[10+j]))});
 rows.push([mode,scale*100,full?'full':'hover',cap,axes[j],a,b,p,sat].join(','));avg+=a/3;dem+=b/3;
 });
 if(full&&scale>=1&&scale!==1.4)console.log(scale,cap,mode,avg.toFixed(3),dem.toFixed(3),sat.toFixed(3))
}
fs.writeFileSync('results.csv',rows.join('\n'))
