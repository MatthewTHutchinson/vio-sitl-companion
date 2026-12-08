/* A dependency-free replay UI. Every view shares the same selected frame.
   The 3D canvas uses an orthographic orbit projection in physical meters. */
'use strict';
const $=id=>document.getElementById(id);
const colors={vio:'#087f8c',truth:'#c45b21',sigma:'#9251a2',grid:'#dae4eb',ink:'#193349',muted:'#536b7d'};
let data=null,caseId='',index=0,playing=false,lastTick=0,playTime=0,renderedIndex=-1,requestSerial=0;
let yaw=-.65,pitch=.7,zoom=1,drag=null,chartGeometry={};
let cache=new Map();
const fmt=(x,n=2)=>Number.isFinite(x)?x.toFixed(n):'—';
function nearest(t){let lo=0,hi=data.frames.length-1;while(lo<hi){let m=Math.floor((lo+hi)/2);if(data.frames[m].t<t)lo=m+1;else hi=m;}return lo;}
function canvasSize(id){const c=$(id),r=c.getBoundingClientRect(),dpr=window.devicePixelRatio||1;const w=Math.round(r.width),h=Math.round(r.height);if(c.width!==w*dpr||c.height!==h*dpr){c.width=w*dpr;c.height=h*dpr;}const ctx=c.getContext('2d');ctx.setTransform(dpr,0,0,dpr,0,0);ctx.clearRect(0,0,w,h);return {c,ctx,w,h};}
function pause(){playing=false;$('play').textContent='Play';$('play').setAttribute('aria-label','Play replay');}
function setFrame(i){if(!data)return;index=Math.max(0,Math.min(data.frames.length-1,i));const f=data.frames[index];$('timeline').value=index;$('time').textContent=`${fmt(f.t)} s`;$('frame-number').textContent=`Frame ${index+1} / ${data.frames.length}`;
 $('gps').textContent=f.gps===null?'Unknown':f.gps>=3?'3D fix':f.gps===1?'No fix':`Fix status ${f.gps}`;
 $('source').textContent=f.source===null?'Unknown':f.source===2?'2 · ExternalNav':f.source===1?'1 · GPS':String(f.source);
 $('health').textContent={waiting:'Initializing',tracking:'Tracking',degraded:'Degraded',lost:'Lost · latched'}[f.health]||f.health;
 $('health').style.color=f.health==='lost'?'#b44620':colors.ink;
 $('error').textContent=f.error===null?'Not available':`${fmt(f.error,3)} m`;
 $('health-reason').textContent=f.reason;
 drawImage();drawScene();drawCharts();
}
function getImage(url){if(cache.has(url))return cache.get(url);const image=new Image();const promise=new Promise((resolve,reject)=>{image.onload=()=>resolve(image);image.onerror=()=>reject(new Error('Image could not be loaded'));});image.src=url;cache.set(url,promise);if(cache.size>16)cache.delete(cache.keys().next().value);return promise;}
async function drawImage(){const serial=++requestSerial,f=data.frames[index],target=index,kind=$('trails').checked?'tracks':'raw';$('image-status').textContent='Loading selected frame…';try{const image=await getImage(`/image/${encodeURIComponent(caseId)}/${kind}/${encodeURIComponent(kind==='tracks'?f.image:f.raw)}`);if(serial!==requestSerial)return;const c=$('camera');c.width=image.naturalWidth;c.height=image.naturalHeight;c.getContext('2d').drawImage(image,0,0);renderedIndex=target;$('image-clock').textContent=`Camera ${fmt(f.t,3)} s`;$('image-status').textContent='';$('feature-detail').textContent=f.active_features_current?`${f.features.length} triangulated points · Hover to inspect a feature`:'No current triangulated points · Track overlay may still show 2D features';}catch(e){if(serial===requestSerial){$('image-status').textContent=e.message;renderedIndex=-1;}}}
function drawScene(){const {ctx,w,h}=canvasSize('scene'),f=data.frames[index];const bounds=data.scene_bounds,center=bounds.min.map((v,i)=>(v+bounds.max[i])/2);const span=Math.max(3,...bounds.max.map((v,i)=>v-bounds.min[i]));const scale=Math.min(w,h)*.65/span*zoom;
 function project(p){const x=p[0]-center[0],y=p[1]-center[1],z=p[2]-center[2];const a=Math.cos(yaw)*x-Math.sin(yaw)*y,b=Math.sin(yaw)*x+Math.cos(yaw)*y;return [w*.5+a*scale,h*.49+(Math.sin(pitch)*b-Math.cos(pitch)*z)*scale];}
 function line(a,b,color,width=1,dash=[]){const p=project(a),q=project(b);ctx.beginPath();ctx.setLineDash(dash);ctx.strokeStyle=color;ctx.lineWidth=width;ctx.moveTo(...p);ctx.lineTo(...q);ctx.stroke();ctx.setLineDash([]);}
 const low=Math.floor(Math.min(bounds.min[0],bounds.min[1]))-1,high=Math.ceil(Math.max(bounds.max[0],bounds.max[1]))+1;
 for(let n=low;n<=high;n++){line([n,low,0],[n,high,0],colors.grid);line([low,n,0],[high,n,0],colors.grid);}
 [[1,0,0,'X','#087f8c'],[0,1,0,'Y','#c45b21'],[0,0,1,'Z','#9251a2']].forEach(a=>{line([0,0,0],a.slice(0,3),a[4],2);const p=project(a);ctx.fillStyle=a[4];ctx.font='12px "Avenir Next", sans-serif';ctx.fillText(a[3],p[0]+5,p[1]-5);});
 function path(key,color,end,width,dash){ctx.beginPath();ctx.strokeStyle=color;ctx.lineWidth=width;ctx.setLineDash(dash);let active=false,last=null;for(let i=0;i<=end;i++){let item=data.frames[i],point=item[key];if(!point){active=false;continue;}const p=project(point);if(!active||last!==null&&item.t-last>.15)ctx.moveTo(...p);else ctx.lineTo(...p);active=true;last=item.t;}ctx.stroke();ctx.setLineDash([]);}
 path('truth','#c45b2166',data.frames.length-1,1,[4,4]);path('truth',colors.truth,index,2,[]);path('p',colors.vio,index,2.5,[]);
 if($('points').checked){ctx.fillStyle='#7192aa88';for(const point of f.features){const p=project(point.slice(4,7));ctx.fillRect(p[0]-1.5,p[1]-1.5,3,3);}}
 if(f.p&&f.truth)line(f.p,f.truth,'#ad405b',1,[3,3]);
 [['truth',colors.truth],['p',colors.vio]].forEach(([key,color])=>{if(!f[key])return;const p=project(f[key]);ctx.beginPath();ctx.arc(...p,5,0,2*Math.PI);ctx.fillStyle=color;ctx.fill();ctx.strokeStyle='white';ctx.lineWidth=1.5;ctx.stroke();});
 ctx.font='12px "Avenir Next", sans-serif';ctx.fillStyle=colors.muted;ctx.fillText('World frame · meters · Z up',14,21);ctx.fillText('Teal marker: replayed IMU position',14,h-12);
 // A scale bar follows zoom rather than silently stretching the physical world.
 const length=scale;ctx.strokeStyle=colors.ink;ctx.lineWidth=2;ctx.beginPath();ctx.moveTo(w-length-20,h-26);ctx.lineTo(w-20,h-26);ctx.stroke();ctx.fillText('1 m',w-length-20,h-33);
}
function chart(id,series){const {ctx,w,h}=canvasSize(id);const left=48,right=15,top=12,bottom=30;const t0=data.frames[0].t,t1=data.frames.at(-1).t;
 let values=[];for(const f of data.frames)for(const s of series){const v=s.value(f);if(Number.isFinite(v))values.push(v);}
 let lo=Math.min(0,...values),hi=Math.max(.05,...values);let pad=(hi-lo)*.12;hi+=pad;if(lo<0)lo-=pad;const X=t=>left+(t-t0)/(t1-t0)*(w-left-right),Y=v=>top+(hi-v)/(hi-lo)*(h-top-bottom);
 chartGeometry[id]={left,right,w,t0,t1};ctx.font='11px "Avenir Next",sans-serif';ctx.fillStyle=colors.muted;
 for(let j=0;j<=3;j++){let v=lo+(hi-lo)*j/3,y=Y(v);ctx.strokeStyle=colors.grid;ctx.beginPath();ctx.moveTo(left,y);ctx.lineTo(w-right,y);ctx.stroke();ctx.textAlign='right';ctx.fillText(fmt(v,hi>30?0:2),left-7,y+4);}
 ctx.textAlign='center';for(let j=0;j<=4;j++){let t=t0+(t1-t0)*j/4;ctx.fillText(`${fmt(t,0)} s`,X(t),h-9);}
 for(const event of data.events){if(!event.label.includes('degradation')&&!event.label.includes('images return'))continue;ctx.fillStyle='#c45b2122';if(event.label.includes('degradation'))ctx.fillRect(X(event.t),top,X(event.t+5)-X(event.t),h-top-bottom);}
 for(const s of series){ctx.strokeStyle=s.color;ctx.lineWidth=1.6;ctx.beginPath();let active=false,last=null;for(const f of data.frames){const value=s.value(f);if(!Number.isFinite(value)){active=false;continue;}if(!active||last!==null&&f.t-last>.15)ctx.moveTo(X(f.t),Y(value));else ctx.lineTo(X(f.t),Y(value));active=true;last=f.t;}ctx.stroke();}
 let x=X(data.frames[index].t);ctx.strokeStyle=colors.ink;ctx.lineWidth=1;ctx.beginPath();ctx.moveTo(x,top);ctx.lineTo(x,h-bottom);ctx.stroke();for(const s of series){const value=s.value(data.frames[index]);if(Number.isFinite(value)){ctx.fillStyle=s.color;ctx.beginPath();ctx.arc(x,Y(value),3,0,2*Math.PI);ctx.fill();}}
}
function drawCharts(){chart('error-chart',[{color:colors.vio,value:f=>f.error},{color:colors.sigma,value:f=>f.uncertainty?.[0]}]);chart('velocity-chart',[0,1,2].map((i)=>({color:[colors.vio,colors.truth,colors.sigma][i],value:f=>f.velocity?.[i]})));chart('support-chart',[{color:colors.vio,value:f=>f.msckf},{color:colors.sigma,value:f=>f.slam}]);}
async function loadCase(id){const oldTime=data?.frames[index]?.t;pause();document.body.classList.add('loading');$('replay').disabled=true;$('notice').textContent='Loading recorded estimates and feature data…';try{const response=await fetch(`/data/${encodeURIComponent(id)}`);if(!response.ok)throw new Error('Replay data unavailable');const next=await response.json();if(!next.frames?.length)throw new Error('No frames in this export');data=next;const positions=data.frames.flatMap(f=>[f.p,f.truth].filter(Boolean));data.scene_bounds={min:[0,1,2].map(i=>Math.min(...positions.map(p=>p[i]))),max:[0,1,2].map(i=>Math.max(...positions.map(p=>p[i])))};caseId=id;cache.clear();$('timeline').max=data.frames.length-1;$('notice').textContent=id==='baseline'?'Small-scale simulation: 1.5 m square, about 2 m altitude. Replay errors are in meters.':'Offline degraded-image replay. GPS and EKF telemetry below belong to the original baseline flight.';
 $('events').replaceChildren();for(const e of data.events){const button=document.createElement('button');button.textContent=`${e.label} ${fmt(e.t,1)} s`;button.addEventListener('click',()=>{pause();setFrame(nearest(e.t));});$('events').append(button);}
 $('scale-note').textContent=`The commanded route was a 1.5 × 1.5 m square at approximately 2 m altitude. Recorded IMU truth spans ${data.truth_bounds.max.map((v,i)=>fmt(v-data.truth_bounds.min[i])).join(' × ')} m in X, Y, Z. Static feature patches surround the vehicle, roughly 5.5–9.5 m away.`;
 $('alignment-note').textContent=`Alignment: ${data.alignment.method}; fit window ${data.alignment.fit_interval.map(t=>fmt(t,2)).join('–')} s. Scale stays fixed at 1. No later trajectory points are used to refit the coordinate transform.`;
 $('provenance').textContent=`Source run: ${data.run}. ${data.telemetry_scope}. Feature overlays exported from the pinned OpenVINS runner.`;
 yaw=-.65;pitch=.7;zoom=1;setFrame(nearest(oldTime??72));
 }catch(e){$('notice').textContent=`Could not open replay: ${e.message}. Check the export and restart the local server.`;}finally{document.body.classList.remove('loading');$('replay').disabled=false;}}
$('timeline').addEventListener('input',e=>{pause();setFrame(Number(e.target.value));});
$('prev').onclick=()=>{pause();setFrame(index-1);};$('next').onclick=()=>{pause();setFrame(index+1);};
$('play').onclick=()=>{if(!data)return;if(playing){pause();return;}if(index===data.frames.length-1)setFrame(0);playing=true;playTime=data.frames[index].t;lastTick=performance.now();$('play').textContent='Pause';$('play').setAttribute('aria-label','Pause replay');requestAnimationFrame(tick);};
function tick(now){if(!playing)return;playTime+=(now-lastTick)/1000*Number($('speed').value);lastTick=now;const i=nearest(playTime);if(i!==index)setFrame(i);if(playTime>=data.frames.at(-1).t){pause();return;}requestAnimationFrame(tick);}
$('trails').onchange=()=>{if(data)drawImage();};$('points').onchange=()=>{if(data)drawScene();};$('reset-view').onclick=()=>{yaw=-.65;pitch=.7;zoom=1;if(data)drawScene();};
$('scene').addEventListener('pointerdown',e=>{drag=[e.clientX,e.clientY];$('scene').setPointerCapture(e.pointerId);});$('scene').addEventListener('pointermove',e=>{if(!drag||!data)return;yaw+=(e.clientX-drag[0])*.008;pitch=Math.max(-1.4,Math.min(1.4,pitch+(e.clientY-drag[1])*.008));drag=[e.clientX,e.clientY];drawScene();});$('scene').addEventListener('pointerup',()=>drag=null);$('scene').addEventListener('pointercancel',()=>drag=null);$('scene').addEventListener('wheel',e=>{e.preventDefault();zoom=Math.max(.2,Math.min(5,zoom*Math.exp(-e.deltaY*.001)));if(data)drawScene();},{passive:false});
for(const id of ['error-chart','velocity-chart','support-chart'])$(id).addEventListener('click',e=>{const g=chartGeometry[id];if(!g)return;const x=e.clientX-$(id).getBoundingClientRect().left;pause();setFrame(nearest(g.t0+Math.max(0,Math.min(1,(x-g.left)/(g.w-g.left-g.right)))*(g.t1-g.t0)));});
$('camera').addEventListener('pointermove',e=>{if(!data||renderedIndex<0)return;const f=data.frames[renderedIndex],c=$('camera'),rect=c.getBoundingClientRect(),x=(e.clientX-rect.left)/rect.width*c.width,y=(e.clientY-rect.top)/rect.height*c.height;let best=null,distance=18;for(const p of f.features){const d=Math.hypot(p[1]-x,p[2]-y);if(d<distance){best=p;distance=d;}}if(best)$('feature-detail').textContent=`Feature ${best[0]} · Camera depth ${fmt(best[3])} m · World (${best.slice(4).map(v=>fmt(v)).join(', ')}) m`;});
document.addEventListener('keydown',e=>{if(['INPUT','SELECT','BUTTON','SUMMARY'].includes(e.target.tagName))return;if(e.code==='Space'){e.preventDefault();$('play').click();}if(e.code==='ArrowRight'){e.preventDefault();pause();setFrame(index+1);}if(e.code==='ArrowLeft'){e.preventDefault();pause();setFrame(index-1);}});
window.addEventListener('resize',()=>{if(data){drawScene();drawCharts();}});
$('replay').onchange=e=>loadCase(e.target.value);
(async()=>{try{const response=await fetch('/api/replays');if(!response.ok)throw new Error('Replay list unavailable');const list=await response.json();$('replay').replaceChildren(...list.map(r=>{const o=document.createElement('option');o.value=r.id;o.textContent=r.title;return o;}));const initial=list.find(r=>r.id==='baseline')||list[0];if(!initial)throw new Error('No exported replays');$('replay').value=initial.id;await loadCase(initial.id);}catch(e){$('notice').textContent=e.message;}})();
