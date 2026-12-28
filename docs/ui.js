const el=id=>document.getElementById(id),deg=180/Math.PI;
const labels=['Roll','Pitch','Yaw'],colors=['#006aa2','#bd4716'];
function targets(){
 const s=el('size').value/100,r=[.5*s,.3*s,.2*s];
 el('amount').value=Math.round(100*s)+'%';
 el('targets').textContent=r.map((v,i)=>labels[i]+' '+(v*deg).toFixed(1)+'°').join(' · ');
 return r;
}
function plot(runs,ref,i,tf,test){
 const rows=runs.map(run=>run.points.filter((_,j)=>j%10===0));
 const all=rows.flat().map(p=>p[i+1]*deg),goal=ref[i]*deg;
 const hi=Math.max(goal,...all)*1.08,lo=Math.min(0,...all)*1.1;
 const x=t=>58+620*t/tf,y=v=>129-99*(v-lo)/(hi-lo);
 let svg='<svg viewBox="0 0 700 160" role="img" aria-label="'+labels[i]+' in degrees"><g font-size="15" fill="#486474"><text x="58" y="19" font-weight="bold">'+labels[i]+' (°)</text>';
 for(let n=0;n<=tf;n++){
  svg+='<path d="M'+x(n)+' 30V129" stroke="#e5edef"/><text text-anchor="middle" x="'+x(n)+'" y="149">'+n+'s</text>';
 }
 for(let n=0;n<3;n++){
  let v=lo+n*(hi-lo)/2;
  svg+='<text x="51" y="'+(y(v)+5)+'" text-anchor="end">'+v.toFixed(goal<2?2:1)+'</text><path d="M58 '+y(v)+'H678" stroke="#e5edef"/>';
 }
 if(test)svg+='<path d="M'+x(2)+' 30V129" stroke="#617c89" stroke-dasharray="3 3"/>';
 svg+='<path d="M58 '+y(goal)+'H678" stroke="#536b79" stroke-dasharray="6 4"/>';
 rows.forEach((row,j)=>svg+='<polyline stroke="'+colors[j]+'" stroke-width="2.6" fill="none" points="'+row.map(p=>x(p[0]).toFixed(2)+','+y(p[i+1]*deg).toFixed(2)).join(' ')+'"/>');
 return svg+'</g></svg>';
}
function run(){
 const ref=targets(),tf=+el('length').value,test=el('test').selectedIndex;
 const full=({full:true,hover:false,kin:'kin',rot:'rot'})[el('plant').value];
 el('go').disabled=true;el('state').textContent='Calculating…';
 setTimeout(()=>{
  try{
   const runs=[false,true].map(sf=>simulate(sf,full,ref,test===2?6:2*hover,test?-.01:0,tf));
   el('title').textContent='Euler angles · '+el('amount').value+' · '+el('plant').selectedOptions[0].text;
   el('plot').innerHTML=axis.map(i=>plot(runs,ref,i,tf,test)).join('');
   el('numbers').innerHTML=runs.map((r,k)=>{
    const err=axis.map(i=>r.points.reduce((s,p,j)=>s+Math.abs(p[i+1]-ref[i])*(j===0||j===tf*1000?.5:1),0)/(tf*10*ref[i]));
    return '<tr><td style="color:'+colors[k]+'">'+(k?'Enhanced SF':'PID')+'</td>'+err.map(v=>'<td>'+v.toFixed(2)+'%</td>').join('')+'<td>'+r.sat.toFixed(3)+'</td></tr>';
   }).join('');
   el('state').textContent='Complete · '+tf+' seconds';
  }catch(e){el('state').textContent=e.message;el('plot').replaceChildren();el('numbers').replaceChildren()}
  finally{el('go').disabled=false}
 },20)
}
for(const item of document.querySelectorAll('select,input'))item.oninput=()=>{targets();el('state').textContent='Run to update the plots.'};
el('go').onclick=run;run();
