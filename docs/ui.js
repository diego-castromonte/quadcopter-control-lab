'use strict';
const $=id=>document.getElementById(id),deg=180/Math.PI,axes=['Roll','Pitch','Yaw'],colors=['#185bea','#e16714'],names=['Cascaded PID','Enhanced state feedback'],baseline=structuredClone(gains);
let data=[],ref=[],tabs=[0,0],selected=[0,0],motor=[0,0],page=0,running=false,now=650,last=0,timer,groups=[],valid=false,advanced=false;
const fmt=(x,n=2)=>x==null?'—':x.toFixed(n);
function options(labels,pick){return labels.map((v,i)=>`<option ${pick===i?'selected':''}>${v}</option>`).join('')}
axes.forEach((a,i)=>$('custom').insertAdjacentHTML('beforeend',`<label>${a} <input type="number" min="-${[55,35,30][i]}" max="${[55,35,30][i]}" step="any" value="${[28.65,17.19,11.46][i]}" id="axis${i}"></label>`))
names.forEach((n,i)=>{
 $('cards').insertAdjacentHTML('beforeend',`<article style="--ink:${colors[i]}"><div class="pad"><h2><span class="dot"></span>${n}</h2><nav id="tabs${i}"><button>Response</button><button>Motor thrust</button><button>Notes</button></nav></div><canvas class="scene" id="view${i}" aria-label="${n} attitude"></canvas><div class="panel" id="panel${i}"></div></article>`)
 Array.from($('tabs'+i).children).forEach((b,j)=>b.onclick=()=>{tabs[i]=j;panel(i);draw()})
})
function metrics(p,j){
 const goal=ref[j],e=p.map(v=>Math.abs(v[j+1]-goal)),n=p.length-1
 let iae=(e.reduce((a,b)=>a+b)-.5*(e[0]+e[n]))/1000;
 let t=e.findLastIndex(v=>v>.02*Math.abs(goal))
 return {iae:iae*deg,mae:goal?100*iae/Math.abs(goal)/(n/1000):null,final:e[n]*deg,os:goal?100*Math.max(0,...p.map(v=>v[j+1]/goal-1)):null,settle:goal&&t<n?(t+1)/1000:null,peak:Math.max(...p.map(v=>Math.abs(v[4+j])))*deg}
}
function panel(i){
 let root=$('panel'+i),d=data[i],m=d.metrics,j=selected[i]%3,b=tabs[i],n=m[j];
 Array.from($('tabs'+i).children).forEach((el,k)=>el.className=k===b?'on':'')
 if(b===2){
 root.innerHTML=`<h3>Tracking</h3><p>${axes.map((a,k)=>a+' final error '+fmt(m[k].final,3)+'°').join(' · ')}. ${d.mean==null?'Percentage errors are omitted for zero targets.':'Mean normalized error across axes was '+fmt(d.mean)+'%.'}</p>
 <h3>Motor limits</h3><p>${d.sat>0?fmt(d.sat,3)+' motor-seconds of clipping. Compare requested and actual thrust in Motor thrust.':'All requests stayed within the motor limits. The motor response still lags behind commands.'}</p>
 <h3>What to look for</h3><p>${i?'The angle reference ramps at '+fmt(gains.SF_opt.ref_rate_limit*deg,1)+'°/s. The dashed target shows the original request.':'The rate loop limits each requested body rate to ±28.65°/s. Actual rates can exceed this.'}</p>
 ${advanced?'<h3>Body rate peaks</h3><p>'+m.map((v,k)=>['p','q','r'][k]+' = '+fmt(v.peak)+'°/s').join(' · ')+'</p>':''}
 <h3>Try next</h3><p>${$('test').selectedIndex?'Repeat with clean tracking to separate the disturbance from the initial maneuver.':'Try the torque step and inspect the response after 2 seconds.'}</p>`
 return}
 let idx=b?motor[i]:selected[i],p=d.points,series=v=>({v,col:colors[i]}),dash=v=>({v,col:'#687992',dash:true})
 groups[i]=b?[dash(p.map(x=>x[7+idx])),series(p.map(x=>x[11+idx])),{...dash(p.map(()=>d.limit)),col:'#b73350'}]:idx<3?[dash(p.map(()=>ref[j]*deg)),series(p.map(x=>x[j+1]*deg))]:[series(p.map(x=>idx<6?x[j+4]*deg:(ref[j]-x[j+1])*deg))]
 root.innerHTML=`<div class="row space"><select aria-label="${names[i]} signal" id="sel${i}">${options(b?[1,2,3,4].map(v=>'Motor '+v+' (N)'):[...axes.map(v=>v+' (°)'),...['p','q','r'].map(v=>v+' (°/s)'),...axes.map(v=>v+' error (°)')],idx)}</select><small>${b?'Actual · – – Request · Red limit':idx<3?'– – Target':'At cursor'} &nbsp; <b id="cursor${i}"></b></small></div><canvas class="graph" id="graph${i}" aria-label="Signal over time"></canvas><div class="note">${b?'Peak request '+fmt(Math.max(...p.map(v=>v[7+idx])))+' N · Peak actual '+fmt(Math.max(...p.map(v=>v[11+idx])))+' N':idx<3?(n.settle!=null?'Within 2% from '+fmt(n.settle)+' s':ref[j]?'Outside 2% at the end':'Zero target')+' · '+(n.os==null?'Final error '+fmt(n.final)+'°':fmt(n.os)+'% overshoot'):idx<6?'Peak speed '+fmt(n.peak)+'°/s':'Final absolute error '+fmt(n.final,3)+'°'}</div>`
 $('sel'+i).onchange=e=>{(b?motor:selected)[i]=e.target.selectedIndex;panel(i);draw()}
 $('graph'+i).onclick=e=>seek(Math.round(clamp((e.offsetX-44)/(e.target.clientWidth-58),0,1)*(p.length-1)))
}
function summary(){
 const a=data[0],b=data[1],mean=d=>d.mean==null?'—':fmt(d.mean)+'%'
 $('summary').innerHTML=`<div class="scroll"><table><thead><tr><th>Controller</th>${axes.map(x=>'<th>'+x+' settling (s)</th>').join('')}<th>Mean error</th><th>Motor-s</th></tr></thead><tbody>${data.map((d,i)=>`<tr style="--ink:${colors[i]}"><td><span class="dot"></span>${names[i]}</td>${d.metrics.map(v=>'<td>'+fmt(v.settle)+'</td>').join('')}<td>${mean(d)}</td><td>${fmt(d.sat,3)}</td></tr>`).join('')}</tbody></table></div>
 <p>${a.mean==null?'Use absolute errors for zero targets.':Math.abs(a.mean-b.mean)<.005?'The mean errors are nearly equal.':names[a.mean<b.mean?0:1]+' had '+fmt(Math.abs(a.mean-b.mean))+' percentage points less average tracking error in this run.'} ${!a.sat&&!b.sat?'Neither controller hit a motor limit.':''}</p>
 <small>Settling uses the last entry into ±2% of the target over this entire run. A dash indicates a zero target or no settling. Mean error averages normalized absolute error across three axes. Motor-s sums clipping time across motors.</small>
 <div class="scroll extra"><table><tr><th>Signal</th><th>IAE (°·s)</th><th>Final error (°)</th><th>Peak rate (°/s)</th><th>Overshoot (%)</th></tr>${data.map((d,i)=>d.metrics.map((m,j)=>`<tr><td>${i?'SF':'PID'} · ${axes[j]}</td><td>${fmt(m.iae)}</td><td>${fmt(m.final,4)}</td><td>${fmt(m.peak)}</td><td>${fmt(m.os)}</td></tr>`).join('')).join('')}</table></div>`
}
function draw(){
 if(!valid)return
 $('time').value=now;$('clock').textContent=fmt(now/1000,3)+' s'
 data.forEach((d,i)=>{
 drone($('view'+i),d.points[now],colors[i],deg)
 if(tabs[i]!==2){chart($('graph'+i),groups[i],now,d.step!==0);$('cursor'+i).textContent=fmt(groups[i].find(v=>!v.dash).v[now])}
 })
}
function stop(){running=false;$('play').textContent='▶ Play'}
function seek(t){stop();now=t;draw()}
function run(){
 stop();valid=false;$('results').hidden=true;$('error').textContent=''
 let manual=$('manual').checked;
 $('scale').disabled=manual;$('pct').textContent=manual?'Custom':$('scale').value+'%'
 ref=[.5,.3,.2].map((v,j)=>{let el=$('axis'+j);el.disabled=!manual;return manual?el.valueAsNumber/deg:v*$('scale').value/100})
 $('ref').innerHTML=axes.map((a,j)=>`<span>${a}<b>${fmt(ref[j]*deg)}°</b></span>`).join('')
 let test=$('test').selectedIndex,seconds=+$('duration').value,limit=test===2?$('cap').valueAsNumber:2*hover,step=test?$('step').valueAsNumber:0
 $('step').disabled=!test;$('cap').disabled=test!==2;
 $('status').textContent=$('plant').selectedOptions[0].text+' · '+seconds+' s · '+fmt(limit)+' N per motor'+(test?' · '+step+' N·m at 2 s':'')+(JSON.stringify(gains)!==JSON.stringify(baseline)?' · Custom tuning':'')
 try{
 if([...document.querySelectorAll('main input[type=number]:enabled')].some(el=>!el.value||!el.validity.valid))throw Error('Enter values inside the permitted ranges.')
 data=[false,true].map(sf=>{
 let d=simulate(sf,[true,false,'kin','rot'][$('plant').selectedIndex],ref,limit,step,seconds)
 d.metrics=axes.map((_,j)=>metrics(d.points,j));d.mean=ref.every(Boolean)?d.metrics.reduce((a,b)=>a+b.mae/3,0):null
 return {...d,step,limit}})
 $('time').max=seconds*1000;now=Math.min(now,seconds*1000)
 $('results').hidden=false;valid=true;panel(0);panel(1);summary();draw()
 }catch(e){$('error').textContent=e.message+' Reduce the command or reset.'}
}
$('time').oninput=e=>seek(+e.target.value)
function tick(t){if(!running)return;now=Math.min(+$('time').max,now+Math.round((t-last)*$('speed').value));last=t;draw();if(now>=$('time').max)stop();else requestAnimationFrame(tick)}
$('play').onclick=()=>{if(!valid||running)return stop();if(now>=+$('time').max)now=0;running=true;last=performance.now();$('play').textContent='Ⅱ Pause';requestAnimationFrame(tick)}
window.onresize=draw
let beta=1,aw=1
function show(j){
 page=j;Array.from($('nav').children).forEach((b,k)=>b.className=k===j?'on':'')
 const box=$('drawer');box.hidden=!j
 let inputs=[]
 function field(label,val,min,max,fn){
 const id=inputs.push(fn)-1;return `<label>${label}<input type="number" required step="any" title="${min} to ${max}" min="${min}" max="${max}" id="f${id}" value="${val}"></label>`}
 const P=gains.PID_opt,S=gains.SF_opt
 if(j===1){
 box.innerHTML='<h2>Controller tuning</h2><p>Change one setting and watch both plots. Reset restores the saved gains and the standard maneuver. Switch to Eigen for anti-windup settings.</p>'+
 axes.map(a=>'<div class="row"><b style="width:48px">'+a+'</b>'+['Kp_@_angle','Kp_@_rate','Ki_@_rate','Kaw_@'].slice(0,advanced?4:3).map((key,k)=>{
 let name=key.replace('@',a.toLowerCase());return field(['Angle P','Rate P','Rate I','Anti-windup'][k],+P[name].toFixed(5),0,[10,1,2,6][k],v=>P[name]=v)
 }).join('')+'</div>').join('<br>')+
 '<h3>Enhanced state feedback</h3><div class="row">'+field('Feedforward ×',beta,0,3,v=>{beta=v;S.N=baseline.SF_opt.N.map(r=>r.map(x=>v*x))})+
 field('Slew (rad/s)',+S.ref_rate_limit.toFixed(6),.1,1.5,v=>S.ref_rate_limit=v)+
 (advanced?field('Anti-windup ×',aw,0,3,v=>{aw=v;S.Kaw_sf=baseline.SF_opt.Kaw_sf.map(r=>r.map(x=>v*x))}):'')+'</div><small>Feedback poles and observer gains are fixed. Values shown are rounded. Edits last until reset or reload.</small>'
 inputs.forEach((fn,k)=>$('f'+k).onchange=e=>{if(e.target.reportValidity())fn(+e.target.value);run()})
 }
 if(j===2){
 box.innerHTML='<h2>Guided experiments</h2><p>Choose a test to restore the saved gains and load its conditions. Replay both controllers together.</p>'+[
 ['Large turns','Watch yaw at 175%. Compare the full plant with the hover approximation using the next test.'],
 ['Hover approximation','Same large targets. Does the orange yaw trace settle sooner when rotation axes are decoupled?'],
 ['Disturbance','At 2 seconds each axis receives −0.01 N·m. Compare the final errors with the largest deviations.'],
 ['Thrust limits','Each motor has only 0.25 N above hover. Inspect the Motor thrust tab for clipping.']
 ].map(([t,d],i)=>`<p><button id="exp${i}">${t}</button> ${d}</p>`).join('')
 for(let k=0;k<4;k++)$('exp'+k).onclick=()=>{reset(k<2?175:100,k===1?1:0,k<2?0:k-1);show(0);if(valid)$('play').click()}
 }
 if(j===3)box.innerHTML=`<h2>Reading the simulation</h2>
 <h3>Attitude and rates</h3><p>Roll tilts the frame sideways, pitch tips the nose, and yaw turns the heading. The display rotates the drone in place. Near level, body rates p, q and r approximate the three angle derivatives. At large tilts, pitching can also change heading.</p>
 <h3>Cascaded PID</h3><p>The outer P loop asks for a rotation rate. The inner PI loop uses rate error and accumulated error to request torque. The derivative gains are zero. Rate feedback can still brake the drone when it reaches the target.</p>
 <h3>Enhanced state feedback</h3><p>The observer estimates three angles, three rates and four thrust deviations. Feedforward acts on the ramped target, feedback corrects the estimated state, and integrated angle error helps reject persistent torque.</p>
 <div class="extra"><h3>Equations near hover</h3><p>pᵣ = Kₐ(φᵣ − φ) &nbsp; · &nbsp; τ = Kₚ(pᵣ − p) + I &nbsp; · &nbsp; dI/dt = Kᵢ(pᵣ − p) + Kₐw(τlimited − τ)</p><p>Δu = N rᵣ − Kₓ x̂ − Kᵢ z &nbsp; · &nbsp; dz/dt = rᵣ − angles + Kₐw(Δu limited − Δu)</p><p>Full Euler yaw rate = (q sin φ + r cos φ) / cos θ. Motor time constant = 50 ms. The observer uses the hover approximation in every test.</p></div>
 <a href="https://github.com/diego-castromonte/quadcopter-control-lab#study-guide">Open the illustrated equations and study guide ↗</a>`
}
function reset(scale=100,plant=0,test=0){
 Object.assign(gains,structuredClone(baseline));beta=aw=1;now=650;tabs=[0,0];selected=[0,0];motor=[0,0]
 $('scale').value=scale;$('manual').checked=false;$('plant').selectedIndex=plant;$('test').selectedIndex=test
 for(let id of ['axis0','axis1','axis2','cap','step'])$(id).value=$(id).defaultValue
 $('duration').value=8;$('speed').value=1;show(page);run()
}
$('reset').onclick=()=>reset()
Array.from($('nav').children).forEach((b,j)=>b.onclick=()=>{show(j);if(!valid)run()})
$('mode').onclick=()=>{
 advanced=!advanced;document.body.classList.toggle('adv',advanced);$('mode').setAttribute('aria-pressed',advanced)
 $('name').innerHTML=advanced?'Eigen<small>Advanced ⇄</small>':'Loop<small>Standard ⇄</small>'
 show(page);if(valid){summary();panel(0);panel(1);draw()}else run()
}
for(let id of ['step','cap','test','manual','axis0','axis1','axis2','duration','plant'])$(id).onchange=run
$('scale').oninput=()=>{clearTimeout(timer);$('pct').textContent=$('scale').value+'%';timer=setTimeout(run,90)}
$('csv').onclick=()=>{
 let lines=['controller,time_s,roll_rad,pitch_rad,yaw_rad,p_rad_s,q_rad_s,r_rad_s,cmd1_N,cmd2_N,cmd3_N,cmd4_N,actual1_N,actual2_N,actual3_N,actual4_N,roll_target_rad,pitch_target_rad,yaw_target_rad']
 data.forEach((d,i)=>d.points.forEach(p=>lines.push([i?'EnhancedSF':'PID',...p,...ref].join(','))))
 let link=document.createElement('a');link.href=URL.createObjectURL(new Blob([lines.join('\n')],{type:'text/csv'}));link.download='attitude-traces.csv';link.click();setTimeout(()=>URL.revokeObjectURL(link.href),2000)
}
run()
