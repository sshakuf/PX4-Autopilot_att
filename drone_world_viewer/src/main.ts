import * as T from 'three';
import {OrbitControls} from 'three/addons/controls/OrbitControls.js';
import {Timeline,validate,ned,sceneQuaternion,finite,type Replay} from './replay';
import './style.css';
import {LiveTelemetry,socketUrl} from './live';
const app=document.querySelector<HTMLDivElement>('#app')!;
app.innerHTML=`<header><div class="brand"><span class="logo">◈</span><div>DRONE WORLD<span>FLIGHT REPLAY / LIVE</span></div></div><div class="imports"><button id="example">Open local example</button><label class="primary">Open flight<input id="file" type="file" accept=".ulg,.json"></label><button id="save" disabled>Export replay</button></div></header><section class="live-bar"><label for="server">Python server</label><input id="server" type="url" value="http://localhost:8000" aria-label="Python server URL"><button id="connect">Connect live</button><span id="live-status">Replay mode</span></section><main><section class="world"><div class="scene-head"><div><span class="eyebrow">ESTIMATED WORLD</span><h1 id="name">Explore a flight</h1></div><span id="badge" class="badge">NO LOG LOADED</span></div><div id="scene"></div><nav class="views"><button data-view="orbit" class="selected">Orbit</button><button data-view="top">Top</button><button data-view="side">Side</button><button data-view="follow">Follow</button><button id="fit">Fit flight</button></nav><div class="legend"><span class="cyan">● Drone / path</span><span class="amber">● Target estimate</span><span class="green">→ Velocity</span><span class="purple">→ Command</span><span class="yellow">➜ Thrust command</span></div><div id="pose-warning" hidden role="status"></div><div id="empty">Your flight, from every angle.<small>Open a PX4 ULog or an exported replay JSON.<br>All processing stays on this computer.</small></div><div class="scale">NED world · meters<br>Grid spacing 0.25 m · height-derived plane</div></section><aside><span class="eyebrow">AT THE PLAYHEAD</span><h2>Flight state</h2><div id="metrics" class="metrics"></div><h3>Display</h3><label class="toggle"><input id="trail" type="checkbox" checked> Movement trail</label><label class="toggle"><input id="target" type="checkbox" checked> Target estimate & sight line</label><label class="toggle"><input id="arrows" type="checkbox" checked> Velocity & command</label><label class="toggle"><input id="thrust" type="checkbox" checked> Yellow thrust vector</label><label class="thrust-scale" for="thrust-scale">Thrust display scale <output id="thrust-scale-value">3 m / unit</output></label><input id="thrust-scale" aria-label="Thrust display scale" type="range" min="1" max="10" step="0.5" value="3"><h3>Log events</h3><div id="events" class="events">Load a flight to inspect resets.</div><details><summary>Data & limitations</summary><p id="notes">This viewer shows recorded estimates. It does not simulate aircraft physics.</p></details><div id="message" role="status"></div></aside></main><footer><div class="transport"><button id="play" disabled>▶ Play</button><button id="back" disabled title="Back 0.1 seconds">−0.1s</button><button id="forward" disabled title="Forward 0.1 seconds">+0.1s</button><strong id="clock">00:00.00 <span>/ 00:00.00</span></strong><select id="speed" aria-label="Playback speed"><option value="0.25">0.25×</option><option value="0.5">0.5×</option><option selected value="1">1×</option><option value="2">2×</option><option value="4">4×</option></select><span class="hint">SPACE play / pause · ← → step</span></div><input id="time" aria-label="Flight timeline" type="range" min="0" max="1" step="0.001" value="0" disabled><div class="chart-head"><span>HORIZONTAL SPEED <small>m/s · cyan measured / purple commanded</small></span><span>Click chart to seek</span></div><canvas id="chart" aria-label="Horizontal speed chart"></canvas></footer>`;
document.getElementById('example')!.hidden=!import.meta.env.DEV;
(document.getElementById('server') as HTMLInputElement).value=import.meta.env.DEV?'http://localhost:8000':window.location.origin;
function el<E extends HTMLElement=HTMLElement>(id:string){return document.getElementById(id) as E;}
const message=(s:string,error=false)=>{el('message').textContent=s;el('message').classList.toggle('error',error);};
const scene=new T.Scene();scene.background=new T.Color('#0b1420');scene.fog=new T.Fog('#0b1420',15,45);
const renderer=new T.WebGLRenderer({antialias:true});renderer.setPixelRatio(Math.min(devicePixelRatio,2));renderer.outputColorSpace=T.SRGBColorSpace;
el('scene').append(renderer.domElement);
const camera=new T.PerspectiveCamera(48,1,.01,200);camera.position.set(2,2.5,3);
const controls=new OrbitControls(camera,renderer.domElement);controls.enableDamping=true;controls.target.set(0,.3,0);
scene.add(new T.HemisphereLight(0xc5eaff,0x203244,3));const light=new T.DirectionalLight(0xffffff,3);light.position.set(3,6,4);scene.add(light);
const grid=new T.GridHelper(20,80,0x355066,0x1a2e41);scene.add(grid);
const drone=new T.Group();scene.add(drone);
// Model axes are body FRD: +X nose, +Y right, +Z down.
const body=new T.Mesh(new T.BoxGeometry(.22,.17,.065),new T.MeshStandardMaterial({color:0xcedce8,metalness:.45,roughness:.4}));drone.add(body);
for(const x of [-.16,.16])for(const y of [-.16,.16]){const arm=new T.Mesh(new T.BoxGeometry(.04,.3,.025),new T.MeshStandardMaterial({color:0x596b7d}));arm.position.set(x,0,0);drone.add(arm);const ring=new T.Mesh(new T.TorusGeometry(.085,.008,8,32),new T.MeshStandardMaterial({color:x>0?0x4ee1ed:0x6b8398}));ring.position.set(x,y,0);drone.add(ring);}
const nose=new T.Mesh(new T.ConeGeometry(.035,.09,3),new T.MeshBasicMaterial({color:0x4ee1ed}));nose.rotation.z=-Math.PI/2;nose.position.x=.16;drone.add(nose);
const beacon=new T.Mesh(new T.TorusGeometry(.075,.009,8,40),new T.MeshBasicMaterial({color:0xffbb62}));beacon.rotation.x=Math.PI/2;scene.add(beacon);
const targetDot=new T.Mesh(new T.SphereGeometry(.022),new T.MeshBasicMaterial({color:0xffbb62}));scene.add(targetDot);
const sight=new T.Line(new T.BufferGeometry(),new T.LineDashedMaterial({color:0xffbb62,dashSize:.04,gapSize:.025}));scene.add(sight);
const velocity=new T.ArrowHelper(new T.Vector3(1,0,0),new T.Vector3(),.3,0x64dda8,.05,.03);scene.add(velocity);
const command=new T.ArrowHelper(new T.Vector3(1,0,0),new T.Vector3(),.3,0xb69aff,.05,.03);scene.add(command);
// Thick mesh arrow: begins exactly at the drone origin, with depth testing
// disabled so the airframe cannot hide its root. Health thrust is already NED.
const thrust=new T.Group();scene.add(thrust);
const thrustMaterial=new T.MeshBasicMaterial({color:0xffe600,depthTest:false,depthWrite:false,toneMapped:false});
const thrustShaft=new T.Mesh(new T.CylinderGeometry(.012,.012,1,12),thrustMaterial);
const thrustHead=new T.Mesh(new T.ConeGeometry(.055,1,20),thrustMaterial);
const thrustRoot=new T.Mesh(new T.SphereGeometry(.022,12,8),thrustMaterial);
for(const mesh of [thrustShaft,thrustHead,thrustRoot]){mesh.renderOrder=20;thrust.add(mesh);}
const trail=new T.LineSegments(new T.BufferGeometry(),new T.LineBasicMaterial({color:0x42c9db,transparent:true,opacity:.65}));scene.add(trail);
let timeline:Timeline|null=null, replay:Replay|null=null,time=0,playing=false,view='orbit',last=performance.now(),busy=false;
let live:LiveTelemetry|null=null, socket:WebSocket|null=null,liveStarted=0,liveTargetFramed=false;
let groundY=0,trailTimes:number[]=[],viewRadius=2;
const slider=el<HTMLInputElement>('time');
function fmt(v:unknown,unit='',digits=2){return finite(v)?`${v.toFixed(digits)}${unit}`:'—';}
function clock(t:number){return `${String(Math.floor(t/60)).padStart(2,'0')}:${(t%60).toFixed(2).padStart(5,'0')}`;}
function setPlaying(v:boolean){playing=v;el('play').textContent=v?'Ⅱ Pause':'▶ Play';}
function seek(t:number){if(live||!replay)return;time=Math.max(0,Math.min(replay.duration,t));slider.value=String(time);draw();}
function fit(){
 if(live){
   const sample=live.sample(performance.now()/1000),p=sample.pos,h=sample.hold;
   const center=p?ned(p.x,p.y,p.z):new T.Vector3();viewRadius=1.2;
   if(h?.target_valid&&finite(h.offset_n)&&finite(h.offset_e)&&finite(h.height)){
     const delta=ned(h.offset_n,h.offset_e,h.height);center.addScaledVector(delta,.5);viewRadius=Math.max(1.2,delta.length());
   }
   controls.target.copy(center);camera.position.copy(center).add(new T.Vector3(1.2,1.1,1.5).multiplyScalar(viewRadius));controls.update();return;
 }

 if(!timeline?.positions.length){viewRadius=1.2;controls.target.set(0,0,0);camera.position.set(1.8,1.5,2);controls.update();return;}
 const box=new T.Box3().setFromPoints(timeline.positions.map(p=>ned(p.x,p.y,p.z)));const center=box.getCenter(new T.Vector3());viewRadius=Math.max(1.2,box.getSize(new T.Vector3()).length());controls.target.copy(center);camera.position.copy(center).add(new T.Vector3(1.2,1.1,1.5).multiplyScalar(viewRadius));controls.update();
}
function load(data:unknown){
 disconnectLive();
 const next=validate(data),tl=new Timeline(next);
 replay=next;timeline=tl;setPlaying(false);time=Math.max(0,replay.streams.vehicle_attitude[0].t);slider.max=String(replay.duration);slider.value=String(time);
 for(const id of ['play','back','forward','save','time']) (el(id) as HTMLButtonElement).disabled=false;
 el('name').textContent=replay.name;el('empty').hidden=true;
 // Fallback plane for times without a usable height; active samples use current height.
 groundY=-.5;let referenceFound=false;
 for(const h of replay.streams.target_hold_status??[]){if(h.target_valid&&finite(h.height)&&h.height>0){const p=tl.sample(h.t).pos;if(p){groundY=-p.z-h.height;referenceFound=true;break;}}}
 grid.position.y=groundY;
 const vertices:number[]=[];trailTimes=[];
 for(let i=1;i<tl.positions.length;i++){const a=tl.positions[i-1],b=tl.positions[i];if(a.segment!==b.segment||b.t-a.t>.3)continue;vertices.push(...ned(a.x,a.y,a.z).toArray(),...ned(b.x,b.y,b.z).toArray());trailTimes.push(b.t);}
 trail.geometry.dispose();trail.geometry=new T.BufferGeometry();trail.geometry.setAttribute('position',new T.Float32BufferAttribute(vertices,3));
 el('events').replaceChildren();for(const event of tl.events){const b=document.createElement('button');b.textContent=`${clock(event.t)} · ${event.label}`;b.onclick=()=>{setPlaying(false);seek(event.t);};el('events').append(b);}if(!tl.events.length)el('events').textContent='No position resets recorded.';
 el('notes').textContent=[...replay.warnings,`${replay.dropoutCount} logger dropout records.`,`${replay.parameterChanges.length} recorded parameter changes retained in export.`,referenceFound?'Grid: local plane inferred from current controller height; it can shift as estimates change.':'Grid: illustrative plane; no target height available.', 'When position is invalid or missing, attitude-only mode anchors the model at an illustrative origin and hides spatial overlays. Yellow arrow: combined horizontal thrust command from pos_control_health.thrust_total_n/e, after arbitration. Normalized command, not measured force or Newtons; no vertical thrust is inferred. Display scale is meters per normalized unit. Zero thrust has no directional arrow. Missing/stale thrust hides the arrow. Drone shape is illustrative, not measured airframe geometry. Position is relative to the first valid sample; known EKF reset deltas are removed. Missing reset deltas split the trail. Samples older than 0.3 s disappear. Attitude resets are not blended. Target markers use recorded offsets; no offline prediction is invented.'].join(' ');
 fit();draw();message('Flight loaded. Drag to orbit, scroll to zoom.');
}
function arrow(obj:T.ArrowHelper,n:unknown,e:unknown,origin:T.Vector3,enabled:boolean){const ok=enabled&&finite(n)&&finite(e);obj.visible=ok;if(ok){const vector=ned(n,e,0);const length=vector.length();obj.visible=length>.005;if(obj.visible){obj.position.copy(origin);obj.setDirection(vector.normalize());obj.setLength(length,.05,.025);}}}
function draw(){
 if(!live&&(!timeline||!replay)){drone.visible=beacon.visible=targetDot.visible=sight.visible=velocity.visible=command.visible=thrust.visible=false;return;}
 const {pos,q,hold,ir,health,mode}=live?live.sample(performance.now()/1000):timeline!.sample(time);const valid=!!q;
 el('pose-warning').hidden=mode!=='attitude-only';el('pose-warning').textContent=live&&hold?.target_valid?'Relative target view · drone anchored at display origin. Beacon projected from live bearing, tilt and height; world position unavailable.':'Attitude-only view · position unavailable. Drone anchored at display origin; target needs a fresh beacon bearing and height.';
 drone.visible=valid;const origin=pos?ned(pos.x,pos.y,pos.z):new T.Vector3();
 if(valid){drone.position.copy(origin);drone.quaternion.copy(sceneQuaternion(q!));if(view==='follow'){const delta=origin.clone().sub(controls.target);camera.position.add(delta);controls.target.copy(origin);}}
 const targetValid=(!!pos||!!live)&&!!q&&!!hold&&!!hold.target_valid&&finite(hold.height)&&hold.height>0&&finite(hold.offset_n)&&finite(hold.offset_e);
 grid.position.y=(pos||live)&&hold&&finite(hold.height)&&hold.height>0 ? origin.y-hold.height : groundY;
 const showTarget=targetValid&&el<HTMLInputElement>('target').checked;
 beacon.visible=targetDot.visible=sight.visible=showTarget;
 if(showTarget){const pt=origin.clone().add(ned(hold!.offset_n as number,hold!.offset_e as number,hold!.height as number));beacon.position.copy(pt);targetDot.position.copy(pt);sight.geometry.dispose();sight.geometry=new T.BufferGeometry().setFromPoints([origin,pt]);sight.computeLineDistances();}
 const arrows=el<HTMLInputElement>('arrows').checked&&!!pos;
 arrow(velocity,pos?.vx,pos?.vy,origin,arrows&&!!pos?.v_xy_valid);
 arrow(command,hold?.vel_cmd_n,hold?.vel_cmd_e,origin.clone().add(new T.Vector3(0,.045,0)),arrows&&!!hold?.active);
 const thrustKnown=!!health&&finite(health.thrust_total_n)&&finite(health.thrust_total_e);
 const thrustMagnitude=thrustKnown?Math.hypot(health!.thrust_total_n as number,health!.thrust_total_e as number):null;
 thrust.visible=valid&&el<HTMLInputElement>('thrust').checked&&thrustMagnitude!==null&&thrustMagnitude>1e-6;
 if(thrust.visible){
   const length=thrustMagnitude!*Number(el<HTMLInputElement>('thrust-scale').value);
   const headLength=Math.min(.16,length*.35),shaftLength=length-headLength;
   thrust.position.copy(origin);
   thrust.quaternion.setFromUnitVectors(new T.Vector3(0,1,0),ned(health!.thrust_total_n as number,health!.thrust_total_e as number,0).normalize());
   thrustShaft.scale.y=shaftLength;thrustShaft.position.y=shaftLength/2;
   thrustHead.scale.set(Math.min(1,length/.25),headLength,Math.min(1,length/.25));thrustHead.position.y=shaftLength+headLength/2;
 }
 trail.visible=!live&&!!pos&&el<HTMLInputElement>('trail').checked;let count=0;while(count<trailTimes.length&&trailTimes[count]<=time)count++;trail.geometry.setDrawRange(0,count*2);
 const euler=q?new T.Euler().setFromQuaternion(q,'ZYX'):null;
 const speed=pos?.v_xy_valid&&finite(pos.vx)&&finite(pos.vy)?Math.hypot(pos.vx,pos.vy):null;
 const error=targetValid?Math.hypot(hold!.offset_n as number,hold!.offset_e as number):null;
 const rows=[['North / east',pos?`${fmt(pos.x)} / ${fmt(pos.y)} m`:'—'],['Relative down',fmt(pos?.z,' m')],['Roll / pitch',euler?`${fmt(T.MathUtils.radToDeg(euler.x),'°',1)} / ${fmt(T.MathUtils.radToDeg(euler.y),'°',1)}`:'—'],['Heading',euler?fmt((T.MathUtils.radToDeg(euler.z)+360)%360,'°',1):'—'],['Ground speed',fmt(speed,' m/s')],['Thrust command XY',fmt(thrustMagnitude,' normalized',3)],['Target distance XY',fmt(error,' m')],['Height used',fmt(hold?.height,' m')+(hold?.height_estimated?' · extrapolated':'')],['IR score',fmt(ir?.spot_score,'',0)],['Controller',hold&&hold.active!==null?(hold.active?'Commanding':hold.shadow?'Shadow':'Inactive'):'Unavailable']];
 el('metrics').replaceChildren(...rows.map(([key,value])=>{const row=document.createElement('div');const k=document.createElement('span'),v=document.createElement('strong');k.textContent=key;v.textContent=value;row.append(k,v);return row;}));
 el('badge').textContent=!valid?'ATTITUDE GAP':!pos?(targetValid?'RELATIVE TARGET':'ATTITUDE ONLY'):targetValid?'TARGET ESTIMATED':'NO VALID TARGET';el('badge').classList.toggle('warn',!pos||!targetValid);
 el('clock').innerHTML=live?`LIVE <span>${clock(performance.now()/1000-liveStarted)}</span>`:`${clock(time)} <span>/ ${clock(replay!.duration)}</span>`;
 if(live&&mode==='unavailable')el('live-status').textContent=socket?.readyState===WebSocket.OPEN?'Connected to server · waiting for fresh drone data':'Live stream unavailable';
 else if(live)el('live-status').textContent='LIVE · receiving drone telemetry';
 drawChart();
}
function drawChart(){
 const canvas=el<HTMLCanvasElement>('chart'),ctx=canvas.getContext('2d')!;const w=canvas.clientWidth,h=canvas.clientHeight,dpr=devicePixelRatio;canvas.width=w*dpr;canvas.height=h*dpr;ctx.scale(dpr,dpr);
 if(live||!replay)return;let peak=.5;
 const series=[{rows:replay.streams.vehicle_local_position??[],x:'vx',y:'vy',valid:'v_xy_valid',color:'#4ee1ed'},{rows:replay.streams.target_hold_status??[],x:'vel_cmd_n',y:'vel_cmd_e',valid:'active',color:'#b69aff'}];
 for(const s of series)for(const r of s.rows)if(r[s.valid]&&finite(r[s.x])&&finite(r[s.y]))peak=Math.max(peak,Math.hypot(r[s.x] as number,r[s.y] as number));
 ctx.strokeStyle='#263748';ctx.beginPath();ctx.moveTo(0,h-8);ctx.lineTo(w,h-8);ctx.stroke();
 for(const s of series){ctx.strokeStyle=s.color;ctx.lineWidth=1.4;ctx.beginPath();let previous=-Infinity;for(const r of s.rows){if(!r[s.valid]||!finite(r[s.x])||!finite(r[s.y])){previous=-Infinity;continue;}const x=r.t/replay.duration*w,y=h-8-Math.hypot(r[s.x] as number,r[s.y] as number)/peak*(h-20);if(r.t-previous>.3)ctx.moveTo(x,y);else ctx.lineTo(x,y);previous=r.t;}ctx.stroke();}
 ctx.fillStyle='#8ba1b5';ctx.font='10px monospace';ctx.fillText(`${peak.toFixed(2)} m/s`,5,11);ctx.strokeStyle='#ffffff';ctx.beginPath();ctx.moveTo(time/replay.duration*w,0);ctx.lineTo(time/replay.duration*w,h);ctx.stroke();
}
async function importFile(file:File){if(busy)return;busy=true;setPlaying(false);message(`Loading ${file.name}…`);try{let data:unknown;if(file.name.toLowerCase().endsWith('.ulg')){const response=await fetch(import.meta.env.DEV?'/api/import':'/api/world-viewer/import',{method:'POST',body:file,headers:{'Content-Type':'application/octet-stream'}});const result=await response.json();if(!response.ok)throw Error(result.error||'Import failed');result.name=file.name;data=result;}else data=JSON.parse(await file.text());load(data);}catch(e){message(e instanceof Error?e.message:String(e),true);}finally{busy=false;el<HTMLInputElement>('file').value='';}}
el<HTMLInputElement>('file').onchange=e=>{const file=(e.target as HTMLInputElement).files?.[0];if(file)void importFile(file);};
el('example').onclick=async()=>{try{const response=await fetch(import.meta.env.BASE_URL+'example.json');if(!response.ok)throw Error('No example imported yet. See documentation/README.md.');load(await response.json());}catch(e){message(String(e),true);}};
el('save').onclick=()=>{if(!replay)return;const url=URL.createObjectURL(new Blob([JSON.stringify(replay)],{type:'application/json'}));const a=document.createElement('a');a.href=url;a.download=replay.name.replace(/\.(ulg|json)$/i,'')+'.replay.json';a.click();setTimeout(()=>URL.revokeObjectURL(url),1000);};
el('play').onclick=()=>{if(replay&&!live){if(time>=replay.duration)seek(0);setPlaying(!playing);}};
el('back').onclick=()=>{setPlaying(false);seek(time-.1);};el('forward').onclick=()=>{setPlaying(false);seek(time+.1);};slider.oninput=()=>{setPlaying(false);seek(Number(slider.value));};
for(const id of ['trail','target','arrows','thrust'])el(id).onchange=draw;
el<HTMLInputElement>('thrust-scale').oninput=()=>{el('thrust-scale-value').textContent=`${el<HTMLInputElement>('thrust-scale').value} m / unit`;draw();};
el('fit').onclick=fit;
for(const button of document.querySelectorAll<HTMLButtonElement>('[data-view]'))button.onclick=()=>{view=button.dataset.view!;document.querySelectorAll('[data-view]').forEach(b=>b.classList.toggle('selected',b===button));const c=controls.target;camera.position.copy(c).add(view==='top'?new T.Vector3(0,viewRadius*2,.001):view==='side'?new T.Vector3(viewRadius*2,.1,0):new T.Vector3(1.2,1.1,1.5).multiplyScalar(viewRadius));controls.update();draw();};
el('chart').onclick=e=>{if(replay){const box=el('chart').getBoundingClientRect();setPlaying(false);seek((e.clientX-box.left)/box.width*replay.duration);}};
window.addEventListener('keydown',e=>{if((e.target as HTMLElement).matches('input,select,button'))return;if(e.code==='Space'){e.preventDefault();el('play').click();}else if(e.code==='ArrowRight'||e.code==='ArrowLeft'){e.preventDefault();setPlaying(false);seek(time+(e.code==='ArrowRight'?.1:-.1));}});
new ResizeObserver(()=>{const box=el('scene');renderer.setSize(box.clientWidth,box.clientHeight);camera.aspect=box.clientWidth/Math.max(box.clientHeight,1);camera.updateProjectionMatrix();drawChart();}).observe(el('scene'));
function disconnectLive(){
 const old=socket;socket=null;if(old){old.onclose=null;old.onerror=null;old.onmessage=null;old.onopen=null;old.close();}
 live=null;el('connect').textContent='Connect live';el('live-status').textContent='Replay mode';
 for(const id of ['play','back','forward','time','speed','save']) (el(id) as HTMLButtonElement).disabled=!replay;
 el('pose-warning').hidden=true;
}
el('connect').onclick=()=>{
 if(live){const saved=replay;disconnectLive();if(saved)load(saved);else{el('name').textContent='Explore a flight';el('empty').hidden=false;el('metrics').replaceChildren();el('badge').textContent='NO LOG LOADED';draw();}return;}
 try{
  const url=socketUrl(el<HTMLInputElement>('server').value);
  setPlaying(false);live=new LiveTelemetry();liveTargetFramed=false;liveStarted=performance.now()/1000;
  socket=new WebSocket(url);const connection=socket;
  el('connect').textContent='Disconnect live';el('live-status').textContent='Connecting…';
  el('empty').hidden=true;el('name').textContent='Live drone';
  el('notes').textContent='Read-only stream through the Python server’s existing MAVLink connection. No vehicle commands are sent. Live target is a viewer-derived projection of fresh IRCAM bearing and height, assuming a horizontal target plane and camera at the drone center. It is not the filtered controller target estimate; camera lever-arm correction and prediction through beacon loss are not available. Live thrust is unavailable. Local position uses MAVSDK health; reset deltas are unavailable. Position is relative to the first valid live sample. No live movement trail is drawn. Stale data disappears after one second. Disconnect and reopen a log to return to replay.';
  for(const id of ['play','back','forward','time','speed','save']) (el(id) as HTMLButtonElement).disabled=true;
  el('events').textContent='Live EKF reset events unavailable.';
  groundY=-.5;controls.target.set(0,0,0);camera.position.set(1.8,1.5,2);controls.update();
  connection.onopen=()=>{if(socket===connection)el('live-status').textContent='Connected to server · waiting for fresh drone data';};
  connection.onmessage=e=>{if(socket!==connection)return;try{live!.accept(JSON.parse(e.data),performance.now()/1000);if(!liveTargetFramed&&live!.sample(performance.now()/1000).hold?.target_valid){liveTargetFramed=true;fit();}}catch(error){message(String(error),true);}};
  connection.onerror=()=>{if(socket===connection)message('Cannot reach the telemetry stream. Start the updated Python server and check its URL.',true);};
  connection.onclose=()=>{if(socket===connection){live=new LiveTelemetry();el('live-status').textContent='Disconnected · click Disconnect live, then reconnect';}};
  message('Live mode: attitude, local position when valid, and relative target from fresh beacon bearing and height. Thrust is unavailable.');
 }catch(error){disconnectLive();message(String(error),true);}
};
function animate(now:number){requestAnimationFrame(animate);const dt=Math.min((now-last)/1000,.1);last=now;if(live)draw();else if(playing&&replay){seek(time+dt*Number(el<HTMLSelectElement>('speed').value));if(time>=replay.duration)setPlaying(false);}controls.update();renderer.render(scene,camera);}
draw();requestAnimationFrame(animate);
