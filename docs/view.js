function surface(el){
 const w=el.clientWidth,h=el.clientHeight,d=Math.min(devicePixelRatio,2);
 if(el.width!==Math.round(w*d)||el.height!==Math.round(h*d)){el.width=w*d;el.height=h*d}
 const c=el.getContext('2d');c.setTransform(d,0,0,d,0,0);c.clearRect(0,0,w,h);
 return [c,w,h]
}
function drone(el,s,color,deg){
 const [c,w,h]=surface(el),{sin,cos,PI}=Math;
 const zoom=Math.min(w/420,h/220),cx=w/2,cy=h*.52;
 function line(a,b,col,l){
 c.beginPath();c.moveTo(...a);c.lineTo(...b);c.strokeStyle=col;c.lineWidth=l;c.stroke()}
 for(let i=-20;i<=20;i++){
 line([cx+i*14,46],[cx+i*70,h],'#d9e3f090',1);
 let y=46+i*i*2;if(i>=0)line([0,y],[w,y],'#d9e3f090',1)}
 c.font='600 12px system-ui';c.fillStyle='#485e7b';
 c.fillText(['Roll','Pitch','Yaw'].map((v,i)=>v+' '+(s[i+1]*deg).toFixed(1)+'°').join('     '),18,23)
 c.translate(cx,cy);c.scale(zoom,zoom);
 c.fillStyle='#243c5916';c.beginPath();c.ellipse(0,56,108,13,0,0,2*PI);c.fill()
 const [t,phi,theta,psi]=s;
 function rotate(x,y,a){return [x*cos(a)-y*sin(a),x*sin(a)+y*cos(a)]}
 function project(x,y,z){
 [y,z]=rotate(y,z,phi);[z,x]=rotate(z,x,theta);[x,y]=rotate(x,y,psi+.34);
 return [x,.44*y-.898*z,.898*y+.44*z]}
 let faces=[];
 function poly(coords,col,edge){
 const p=coords.map(v=>project(...v));faces.push([p.reduce((a,b)=>a+b[2],0)/p.length,()=>{c.beginPath();p.forEach(([x,y])=>c.lineTo(x,y));c.closePath();c.fillStyle=col;c.fill();c.strokeStyle=edge||col;c.lineWidth=.7;c.stroke()}])}
 function box(x,y,z,a,b,d,angle,top,side){
 const ring=h=>[[-a,-b],[a,-b],[a,b],[-a,b]].map(([u,v])=>{const [i,j]=rotate(u,v,angle);return [x+i,y+j,z+h]})
 const lo=ring(-d),hi=ring(d);poly(lo,'#142031');poly(hi,top);
 for(let i=0;i<4;i++){let j=(i+1)%4;poly([lo[i],lo[j],hi[j],hi[i]],i%2?side:'#172232')}}
 function disc(x,y,z,r,col){poly(Array.from({length:24},(_,i)=>[x+r*cos(i*PI/12),y+r*sin(i*PI/12),z]),col)}
 for(let m=0;m<4;m++){
 let a=PI*(.25+m/2),x=92*cos(a),y=92*sin(a)
 for(let j=1;j<=5;j++)box(x*j/5.5,y*j/5.5,0,9,7,4,a,j===4?color:'#3f4f60',j===4?color:'#263446')
 for(let i=-4;i<=11;i+=3)disc(x,y,i,13,i===5?color:i===11?'#536174':'#162235')
 disc(x,y,13,43,'#52729515')
 box(x,y,14,42,3,1,a+(m%2?-1:1)*t*17,'#26354cbb','#2c384a99')
 disc(x,y,16,6,'#172637');disc(x,y,17,3,'#bccee1')
 }
 box(0,0,0,30,23,8,0,'#4a5e78','#273447')
 box(0,0,11,24,18,4,0,'#233146','#101b29')
 box(0,0,16,6,18,1,0,color,color)
 poly([[23,0,17],[11,6,17],[11,-6,17]],'#fff')
 for(let i of [-1,1])for(let j of [-1,1])disc(20*i,14*j,17,1.7,'#aabdd0')
 faces.sort((a,b)=>a[0]-b[0]).forEach(f=>f[1]())
}
function chart(el,sets,cursor,mark){
 const [c,w,h]=surface(el),len=sets[0].v.length-1;
 let min=0,max=0;
 for(let a of sets)for(let v of a.v){min=Math.min(v,min);max=Math.max(max,v)}
 let pad=(max-min||1)*.09;min-=pad;max+=pad;
 const X=i=>44+(w-58)*i/len,Y=v=>10+(h-37)*(max-v)/(max-min)
 c.font='11px system-ui';c.fillStyle='#526983'
 for(let i=0;i<=4;i++){
 let x=X(i*len/4),y=10+(h-37)*i/4;
 c.fillStyle='#dfe7f1';c.fillRect(44,y,w-58,1);c.fillRect(x,10,1,h-37)
 c.fillStyle='#526983';c.textAlign='right';c.fillText((max-(max-min)*i/4).toFixed(max-min<3?2:1),39,y+4)
 c.textAlign='center';c.fillText(i*len/4000+'s',x,h-7)}
 if(mark){c.fillStyle='#b75036';c.fillRect(X(2000),9,1,h-36);c.fillText('step',X(2000)+15,12)}
 for(const {v,col,dash} of sets){
 c.beginPath();c.strokeStyle=col;c.lineWidth=dash?1.4:2.2;c.setLineDash(dash?[5,4]:[])
 for(let i=0;i<=len;i+=2)c.lineTo(X(i),Y(v[i]));c.stroke()}
 c.setLineDash([]);c.fillStyle='#24355277';c.fillRect(X(cursor),10,1,h-37)
 for(const {v,col,dash} of sets)if(!dash){c.beginPath();c.arc(X(cursor),Y(v[cursor]),4,0,7);c.fillStyle=col;c.fill()}
}
