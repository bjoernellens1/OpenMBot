
// Controls and panels: keys, joystick, gamepad, STOP, the 50 ms /cmd loop (deadman), status, chart, drawer,
// backend switch, PWA install and wake lock. The 3D scene (scene.js) only reads TELE.
import { TELE, TOKEN, CLIENT_ID, $, postJson, q } from './lib/tele.js';
import { powerPill } from './lib/power.js';

$('studio').onclick = () => location.assign('/static/studio/index.html' + q);

const keys=new Set(), K={ArrowUp:[1,0],w:[1,0],ArrowDown:[-1,0],s:[-1,0],ArrowLeft:[0,1],a:[0,1],ArrowRight:[0,-1],d:[0,-1]};
let joy=null,gp=null,stopHeld=false;
// robot_generation echoed on every /cmd (old servers default a missing value to 0);
// genHold ignores held/new drive input until local axes are neutral once after an address change
let gen=0,genHold=false,controlActive=null,lastControlPoll=-Infinity;
const clamp=v=>Math.max(-1,Math.min(1,v));
function chips(){document.querySelectorAll('kbd[data-k]').forEach(k=>k.classList.toggle('on',keys.has(k.dataset.k.toLowerCase())||keys.has(k.dataset.k)))}
function keyOf(e){return e.key.length==1?e.key.toLowerCase():e.key}
const editing=t=>t?.matches?.('input, textarea, select') || t?.isContentEditable;
addEventListener('keydown',e=>{
  if(e.key==='Escape'||(e.key===' '&&!editing(e.target))){TELE.sendStop();flashStop();e.preventDefault();return}
  if(editing(e.target)||genHold)return;
  const k=keyOf(e);if(K[k]&&(!e.repeat||keys.has(k))){keys.add(k);chips();e.preventDefault()}});
addEventListener('keyup',e=>{keys.delete(keyOf(e));chips()});
const clear=()=>{keys.clear();joy=null;joyId=null;stopHeld=false;resetKnob();chips()};
addEventListener('blur',clear);document.addEventListener('visibilitychange',()=>{if(document.hidden)clear()});
// STOP: always zero while pressed; also drops every other input source
const stopBtn=$('stop');
function flashStop(){stopBtn.classList.add('flash');setTimeout(()=>stopBtn.classList.remove('flash'),180)}
stopBtn.addEventListener('pointerdown',e=>{TELE.sendStop();stopHeld=true;keys.clear();joy=null;resetKnob();chips();stopBtn.setPointerCapture(e.pointerId)});
['pointerup','pointercancel','lostpointercapture'].forEach(t=>stopBtn.addEventListener(t,()=>{stopHeld=false}));
// joystick: pointer events (mouse + touch), knob springs back to zero on release
const joybase=$('joybase'),knob=$('knob'),vline=$('vline');
let joyId=null;
function setKnob(dx,dy){knob.style.transform=`translate(calc(-50% + ${dx}px),calc(-50% + ${dy}px))`;
  const r=joybase.getBoundingClientRect().width/2||1;vline.setAttribute('x2',50+dx/r*50);vline.setAttribute('y2',50+dy/r*50)}
function resetKnob(){knob.classList.add('back');setKnob(0,0);joybase.dataset.s='idle'}
function joyMove(e){const r=joybase.getBoundingClientRect(),JR=(r.width-knob.getBoundingClientRect().width)/2;
  let dx=e.clientX-(r.left+r.width/2),dy=e.clientY-(r.top+r.height/2);
  const m=Math.hypot(dx,dy);if(m>JR){dx*=JR/m;dy*=JR/m}
  knob.classList.remove('back');setKnob(dx,dy);joybase.dataset.s='driving';
  joy={f:clamp(-dy/JR),t:clamp(-dx/JR)}}
joybase.addEventListener('pointerdown',e=>{joyId=e.pointerId;joybase.setPointerCapture(joyId);joyMove(e);e.preventDefault()});
joybase.addEventListener('pointermove',e=>{if(e.pointerId===joyId){joyMove(e);e.preventDefault()}});
['pointerup','pointercancel','lostpointercapture'].forEach(t=>joybase.addEventListener(t,e=>{
  if(e.pointerId!==joyId)return;joyId=null;joy=null;resetKnob()}));
// gamepad: poll at the 50 ms command tick; deadzone 0.12 with rescaling
const DZ=0.12;
const dz=v=>Math.abs(v)<=DZ?0:(Math.abs(v)-DZ)/(1-DZ)*Math.sign(v);
function pollGamepad(){gp=null;
  if(!navigator.getGamepads)return;
  for(const p of navigator.getGamepads()){if(!p)continue;
    const ax=p.axes||[],bt=p.buttons||[];
    const f=dz(-(ax[1]||0)),t=dz(-((ax.length>2?ax[2]:ax[0])||0));
    gp={f:f,t:t,boost:!!(bt[7]&&((bt[7].value||0)>0.05||bt[7].pressed)),stop:!!(bt[1]&&bt[1].pressed),
        id:p.id,active:Math.abs(f)>0.001||Math.abs(t)>0.001};
    break}}
const sp=$('speed'),tr=$('turn');
const dbgEl=$('dbg'),cdot=$('cdot'),ctext=$('ctext'),dbgt=$('dbgt');
let sends=0,sendWin=performance.now(),sendHz=0,lastRtt=null,lastGood=performance.now(),prevRef=null;
const num=(v,u='')=>v==null?'--':v+u;
const DOT={connected:'#2fbf71',reconnecting:'#f59e0b',connecting:'#f59e0b',disconnected:'#ef4444',sim:'#2fbf71'};
const WR=+document.body.dataset.wr,TRK=+document.body.dataset.wt;   // wheel radius and track (m): Calibration defaults
function cmd(){let f=0,t=0,speed=+sp.value;
  const xr=TELE.xr;
  const neutral={forward:0,turn:0,speed,turnrate:+tr.value,robot_generation:gen};
  // after an address change: stay at zero while joystick/gamepad/XR axes are held, allow new input once neutral
  if(genHold){
    if(joy||gp?.active||xr?.active)return neutral;
    genHold=false}
  if(stopHeld||xr?.stop||addrPending||(addrIn&&document.activeElement===addrIn))return neutral;
  if(joy){f=joy.f;t=joy.t}
  else if(xr&&xr.active){f=xr.f;t=xr.t;speed=+sp.value*(xr.boost?1:0.6)}
  else if(gp&&gp.active){f=gp.f;t=gp.t;if(gp.stop){f=0;t=0}speed=+sp.value*(gp.boost?1:0.6)}
  else{for(const k of keys){f+=K[k][0];t+=K[k][1]}}
  return{forward:clamp(f),turn:clamp(t),speed:speed,turnrate:+tr.value,robot_generation:gen}}
// presets
document.querySelectorAll('.pre button').forEach(b=>b.addEventListener('click',()=>{
  const [a,c]=b.dataset.p.split(',').map(Number);
  sp.value=Math.max(+sp.min,a*+sp.max);tr.value=Math.max(+tr.min,c*+tr.max);presets()}));
function presets(){document.querySelectorAll('.pre button').forEach(b=>{const [a,c]=b.dataset.p.split(',').map(Number);
  b.setAttribute('aria-pressed',Math.abs(+sp.value-Math.max(+sp.min,a*+sp.max))<0.006&&Math.abs(+tr.value-Math.max(+tr.min,c*+tr.max))<0.03)})}
sp.addEventListener('input',presets);tr.addEventListener('input',presets);presets();
$('drawerbtn').addEventListener('click',()=>{const o=document.body.classList.toggle('drawer');$('drawerbtn').setAttribute('aria-expanded',o);$('drawerbtn').textContent=o?'\u2715':'\u2699'});
// PWA: service worker only in a secure context (https or localhost); plain LAN http keeps working
const standalone=matchMedia('(display-mode: standalone)').matches||navigator.standalone===true;
if('serviceWorker' in navigator&&window.isSecureContext){navigator.serviceWorker.register('/sw.js',{scope:'/'}).catch(()=>{})}
let installEv=null;
addEventListener('beforeinstallprompt',e=>{e.preventDefault();installEv=e;$('installb').hidden=false});
$('installb').addEventListener('click',async()=>{if(!installEv)return;installEv.prompt();try{await installEv.userChoice}catch(e){}installEv=null;$('installb').hidden=true});
addEventListener('appinstalled',()=>{$('installb').hidden=true});
if(/iphone|ipad|ipod/i.test(navigator.userAgent)&&!standalone)$('ioshint').hidden=false;
if(!(document.fullscreenEnabled||document.webkitFullscreenEnabled))$('fsb').hidden=true;
$('fsb').addEventListener('click',async()=>{try{if(document.fullscreenElement){await document.exitFullscreen()}else{await document.documentElement.requestFullscreen();
  if(screen.orientation&&screen.orientation.lock)try{await screen.orientation.lock('landscape')}catch(e){}}}catch(e){}});
// Screen Wake Lock: keep the screen on while driving (standalone app), release when idle or hidden
let wl=null,idleSince=performance.now();
async function wakeUpdate(key){
  if(key==='driving')idleSince=performance.now();
  const want=standalone&&!document.hidden&&performance.now()-idleSince<5000&&'wakeLock' in navigator;
  if(want&&!wl){try{wl=await navigator.wakeLock.request('screen');wl.addEventListener('release',()=>{wl=null})}catch(e){wl=null}}
  else if(!want&&wl){try{await wl.release()}catch(e){}wl=null}}
document.addEventListener('visibilitychange',()=>{if(document.hidden)wakeUpdate('x')});
// measured velocity from encoder deltas over a >=200 ms window
const enc=[];let measLin=null,measAng=null;
function encUpdate(l,r){const now=performance.now();
  if(l==null||r==null){measLin=measAng=null;enc.length=0;return}
  const last=enc[enc.length-1];if(!last||last.l!==l||last.r!==r)enc.push({t:now,l:l,r:r});
  while(enc.length>2&&now-enc[1].t>400)enc.shift();
  const a=enc[0],b=enc[enc.length-1];
  if(enc.length>1&&b.t-a.t>=100&&now-b.t<400){const dt=(b.t-a.t)/1000,rad=Math.PI/180;
    const vl=(b.l-a.l)*rad*WR/dt,vr=(b.r-a.r)*rad*WR/dt;measLin=(vl+vr)/2;measAng=(vr-vl)/TRK}
  else if(now-b.t>=400){measLin=0;measAng=0}}
function bar(fill,mk,cv,mv,max){const c=Math.max(-1,Math.min(1,cv/max))*50;
  fill.style.left=(50+Math.min(0,c))+'%';fill.style.width=Math.abs(c)+'%';
  if(mv==null){mk.style.display='none'}else{mk.style.display='';mk.style.left=(50+Math.max(-1,Math.min(1,mv/max))*50)+'%'}}
// chart: last 10 s of commanded vs measured speed
const cv=$('chart'),cx=cv.getContext('2d'),hist=[];
function chart(now,c,m){hist.push({t:now,c:c,m:m});while(hist.length&&now-hist[0].t>10000)hist.shift();
  const dpr=window.devicePixelRatio||1,w=cv.clientWidth,h=cv.clientHeight;
  if(cv.width!==Math.round(w*dpr)||cv.height!==Math.round(h*dpr)){cv.width=Math.round(w*dpr);cv.height=Math.round(h*dpr)}
  cx.setTransform(dpr,0,0,dpr,0,0);cx.clearRect(0,0,w,h);
  const mx=Math.max(0.05,+sp.value*1.2),Y=v=>h/2-v/mx*(h/2-8);
  cx.strokeStyle='#26323f';cx.lineWidth=1;cx.fillStyle='#7d8da0';cx.font='11px system-ui';
  for(const v of[-mx*0.8,0,mx*0.8]){cx.beginPath();cx.moveTo(0,Y(v));cx.lineTo(w,Y(v));cx.stroke();cx.fillText(v.toFixed(2),4,Y(v)-3)}
  const line=(key,col,wd)=>{cx.beginPath();let st=false;cx.strokeStyle=col;cx.lineWidth=wd;
    for(const p of hist){if(p[key]==null){st=false;continue}const x=w-(now-p.t)/10000*w,y=Y(p[key]);if(st)cx.lineTo(x,y);else{cx.moveTo(x,y);st=true}}cx.stroke()};
  line('c','#4cc9f0',2);line('m','#ffb703',2)}
function setState(key,text){const st=$('state');st.dataset.s=key;st.textContent=text;document.body.dataset.s=key;TELE.key=key;TELE.text=text}
let lastErr=null,wakeError='';
function applyGeneration(s){
  const generation=s.robot_generation;
  if(Number.isInteger(generation)&&generation!==gen){gen=generation;clear();genHold=true}
}
function render(s,d){
  setModeUi(s.mode);
  applyGeneration(s);
  const wakeText={waiting:'Waiting for the robot to check in…',awake:'Robot acknowledged wake.',timeout:'No reply in 90 seconds.'};
  $('robot-wake').disabled=s.mode!=='real'||s.robot_wake==='waiting';
  $('robot-wake-status').textContent=s.power_notice?'Robot: '+s.power_notice:wakeText[s.robot_wake]||wakeError;
  if(addrIn&&typeof s.robot_address==='string'&&!addrDirty&&!addrPending&&addrIn.value!==s.robot_address)addrIn.value=s.robot_address;
  if(addrWaiting&&addrWaiting===s.robot_address&&s.mode==='real'){
    const status=d?.state==='connected'?'Connected to '+addrWaiting
      :d?.state==='reconnecting'?'Waiting for '+addrWaiting+' to respond'
      :'Connecting to '+addrWaiting+'…';
    if(addrStat.textContent!==status)addrStat.textContent=status;
  }
  const err=s.error||(d&&d.last_error)||'';
  const maint=/maintenance/i.test(err+' '+s.status);
  const nolink=(d&&(d.state==='disconnected'||d.state==='reconnecting'))||/LINK ERROR/.test(s.status);
  let key='stopped',txt='STOPPED';
  if(maint){key='maint';txt='MAINTENANCE'}
  else if(nolink){key='nolink';txt='NO LINK'}
  else if(s.status.startsWith('REF')||(s.error&&!s.status.startsWith('DRIV'))){key='refused';txt='REFUSED'}
  else if(s.status.startsWith('DRIV')){key='driving';txt='DRIVING'}
  setState(key,controlActive===false&&key!=='nolink'?'VIEW ONLY':txt);$('state').title=controlActive===false?'Another dashboard has control. '+s.status:s.status;
  $('vlin').textContent=s.linear.toFixed(2)+' m/s';$('vang').textContent=s.angular.toFixed(2)+' rad/s';
  encUpdate(s.left_deg,s.right_deg);
  const ml=Math.max(+sp.value,0.05),ma=Math.max(+tr.value,0.1);
  bar($('cl'),$('ml'),s.linear,measLin,ml);bar($('ca'),$('ma'),s.angular,measAng,ma);
  $('enc').textContent=s.left_deg==null?'encoders --':`L ${s.left_deg.toFixed(0)}° R ${s.right_deg.toFixed(0)}°`;
  $('err').textContent=s.error||'';
  chart(performance.now(),s.linear,measLin);
  TELE.s=s;TELE.d=d;TELE.measLin=measLin;TELE.measAng=measAng;wakeUpdate(key);
  renderSlam(s);
  renderConn(d)}
let busy=false;
setInterval(async()=>{pollGamepad();
  $('sv').textContent=(+sp.value).toFixed(2);$('tv').textContent=(+tr.value).toFixed(2);
  $('gpad').textContent=gp?('Gamepad: '+gp.id):'Gamepad: none (left stick drive, right stick turn, RT full speed, B stop)';
  const nowMs=performance.now();
  if(nowMs-sendWin>=1000){sendHz=sends*1000/(nowMs-sendWin);sends=0;sendWin=nowMs}
  if(busy||document.hidden||(controlActive===false&&nowMs-lastControlPoll<250))return;
  busy=true;lastControlPoll=nowMs;
  const body=cmd();
  if(controlActive!==true)body.forward=body.turn=0;
  body.client_id=CLIENT_ID;TELE.cmd=body;if(TOKEN)body.token=TOKEN;
  const t0=performance.now();
  try{const r=await fetch('/cmd',{method:'POST',body:JSON.stringify(body)});const s=await r.json();
    const active=s.control_active!==false;
    if(active!==controlActive){clear();genHold=active;}
    controlActive=active;
    lastRtt=performance.now()-t0;lastGood=performance.now();sends++;TELE.reachable=true;
    render(s,s.diagnostics);
  }catch(e){
    if(performance.now()-lastGood>500){TELE.reachable=false;setState('nolink','NO LINK');ctext.textContent='no server';cdot.style.background=DOT.disconnected}}
  busy=false},50);
function sourceText(){
  if(stopHeld)return'stop button';
  if(joy)return'joystick';
  if(gp&&gp.active)return'gamepad: '+gp.id;
  if(keys.size)return'keys';
  return'none'}
function streamText(st){if(!st)return'--';
  const age=st.age_s==null?'--':st.age_s.toFixed(2)+' s',c=st.counts?Object.entries(st.counts).map(([k,v])=>k+':'+v).join(' '):'';
  return `robot ${st.robot||'--'} from ${st.local||'--'}; stream age ${age}; ${st.datagrams_per_s==null?'--':st.datagrams_per_s} pkt/s; reasserts ${st.reasserts==null?'--':st.reasserts}; clock offset ${st.clock_offset_ms==null?'--':st.clock_offset_ms+' ms'}<br>${c}`}
function renderPower(power){
  const v=powerPill(power),pw=$('pw');pw.hidden=!v.show;if(!v.show)return;
  $('pwbolt').hidden=!v.bolt;const u=$('pwusb');u.hidden=!v.usbText;u.textContent=v.usbText;u.dataset.u=v.usb;u.title=v.usbTitle;
  const w=$('pwwarn');w.hidden=!v.warn;w.textContent=v.warn;w.dataset.l=v.level;pw.title=v.title}
function renderConn(d){
  if(!d)return;
  ctext.textContent=d.state==='sim'?'sim/fake':d.state;
  cdot.style.background=DOT[d.state]||'#888';
  $('rtt').textContent=d.rtt_ms==null?'':d.rtt_ms.toFixed(0)+' ms';
  const p=d.battery_percent;$('batpct').textContent=p==null?'--':p+'%';
  const f=$('batfill');f.style.width=(p==null?0:Math.max(0,Math.min(100,p)))+'%';f.style.background=p==null?'#5b6877':p<20?'#ef4444':p<40?'#f59e0b':'#2fbf71';
  renderPower(TELE.tel&&TELE.tel.power);
  const poseAge=TELE.tel?.stream?.pose_age_ms;
  $('age').textContent=poseAge!=null?'pose '+poseAge.toFixed(0)+' ms':d.sample_age_ms==null?'':'sample '+d.sample_age_ms.toFixed(0)+' ms';
  if(!dbgEl.open)return;
  const reach=performance.now()-lastGood>500?'<b style="color:#ef4444">NO SERVER</b>':'ok';
  const P=TELE.perf||{},M=TELE.mapStats||{};
  const rows=[...Object.entries(d).map(([k,v])=>[k,v==null?'--':typeof v==='object'?JSON.stringify(v):v]),
    ['fps / frame ms / cpu ms',(P.fps||'--')+' / '+(P.ms||'--')+' / '+(P.cpu||'--')],['draw calls / tris',(P.calls||'--')+' / '+(P.tris||'--')],['map blocks / cells / Hz',(M.blocks||0)+' / '+(M.cells||0)+' / '+(M.hz||0)],['pose source',TELE.tel?TELE.tel.pose_source:'--'],['pose quality',TELE.tel&&TELE.tel.pose_quality||'--'],['on stand',TELE.tel&&TELE.tel.on_stand?'YES':'no'],['stream source',streamText(TELE.tel&&TELE.tel.stream)],['control source',sourceText()],['cmd rate Hz',sendHz.toFixed(1)],
    ['last /cmd RTT ms',lastRtt==null?'--':lastRtt.toFixed(1)],['server',reach]];
  const PWR=TELE.tel&&TELE.tel.power;if(PWR)rows.push(['power diagnostics',powerPill(PWR).debug]);
  const slam=TELE.tel?.slam;
  if(slam)rows.push(['SLAM preview',slam.error||`${slam.samples} echoes / ${slam.scans} scans / ${slam.dropped} dropped`],
    ['SLAM last echo',slam.age_ms==null?'--':`${(slam.age_ms/1000).toFixed(2)} s ago`],
    ['SLAM vs odometry',slam.pose?`${slam.offset_m} m / ${slam.offset_deg}° (scan ${slam.scan_ms} ms)`:'Waiting for sonar and pose']);
  const floor=TELE.tel;if(floor?.colors_raw)rows.push(['floor codes',floor.colors_raw.join(', ')]);
  if(floor?.colors)rows.push([floor.color_source==='calibrated'?'floor RGB estimate':'floor RGB',
    floor.colors.map(c=>`${c.r}/${c.g}/${c.b}`).join(', ')],
    ['floor lightness',floor.colors.map(c=>c.grey).join(', ')]);
  dbgt.innerHTML=rows.map(([k,v])=>`<tr><td>${k}</td><td>${v}</td></tr>`).join('')}

// ---- mode (Robot | Simulator), sim reset, stop-now for XR/session end
function setModeUi(m){if(!m||document.body.dataset.mode===m)return;document.body.dataset.mode=m;TELE.mode=m;
  document.querySelectorAll('[data-mode]').forEach(b=>b.setAttribute('aria-pressed',b.dataset.mode===m))}
async function switchMode(m){if(document.body.dataset.mode===m)return;
  try{const r=await postJson('/mode',{mode:m});if(r.ok){const j=await r.json();setModeUi(j.mode)}}catch(e){}}
const dlg=$('confirm');
document.querySelectorAll('[data-mode]').forEach(b=>b.addEventListener('click',()=>{
  if(b.dataset.mode==='real'&&document.body.dataset.mode!=='real'){dlg.hidden=false;$('cyes').focus()}else switchMode(b.dataset.mode)}));
$('cyes').addEventListener('click',()=>{dlg.hidden=true;switchMode('real')});
$('cno').addEventListener('click',()=>{dlg.hidden=true});
document.querySelectorAll('[data-simreset]').forEach(b=>b.addEventListener('click',()=>postJson('/sim/reset',{}).catch(()=>{})));
$('robot-wake').addEventListener('click',async()=>{
  wakeError='';$('robot-wake').disabled=true;
  try{const r=await postJson('/robot/wake',{});if(!r.ok)wakeError=(await r.json()).error}
  catch{wakeError='Dashboard connection lost.'}
});
const slamEnable=$('slam-enable'),slamSweep=$('slam-sweep'),slamReset=$('slam-reset');
let slamPending=null;
function renderSlam(s){
  const slam=TELE.tel?.device_slam, sameRobot=s.robot_generation===TELE.tel?.robot_generation;
  const available=s.mode==='real'&&sameRobot&&!!slam;
  $('device-slam').hidden=!available;
  if(!available){slamPending=null;$('slam-request').textContent='';return}
  if(slamPending?.applied&&(slamPending.applied(slam)||performance.now()>slamPending.until)){
    $('slam-request').textContent=slamPending.applied(slam)?'Applied by robot':'Robot has not reported the change.';
    slamPending=null;
  }
  slamEnable.textContent=slam.enabled?'Disable':'Enable';
  slamSweep.textContent=slam.sweep_active?'End sweep':'Record sweep';
  slamEnable.disabled=!controlActive||!!slamPending;
  slamSweep.disabled=slamReset.disabled=slamEnable.disabled||!slam.enabled;
  const hint=slam.sweep_active?' · recording · complete one turn before the sample limit, then End sweep':
    slam.sweep_auto_ended?' · sweep reached sample limit':
    slam.sweep_wanted?' · sweep suggested · steer manually':
    slam.enabled?' · steer manually during a sweep':'';
  $('slam-status').textContent=`${slam.walls} walls · ${slam.sweeps} sweeps${hint}`;
}
async function requestSlam(action,applied){
  const slam=TELE.tel?.device_slam;
  if(!slam||!controlActive||slamPending)return;
  const pending=slamPending={};
  $('slam-request').textContent='Sending to robot…';
  renderSlam(TELE.s);
  try{
    const command={action,map_generation:slam.map_generation,robot_generation:TELE.tel.robot_generation};
    const latched=action===4&&slam.sweep_auto_ended;
    let ack=latched?await (await postJson('/api/slam',{...command,action:5})).json():null;
    if(slamPending!==pending)return;
    if(!ack||ack.accepted)ack=await (await postJson('/api/slam',command)).json();
    if(slamPending!==pending)return;
    if(!ack.accepted){$('slam-request').textContent=ack.error||`Robot declined the request (${ack.reason}).`;slamPending=null;return}
    Object.assign(pending,{applied,until:performance.now()+3000});
    $('slam-request').textContent='Accepted by robot. Waiting for state…';
  }catch{if(slamPending===pending){$('slam-request').textContent='Dashboard connection lost.';slamPending=null}}
}
slamEnable.addEventListener('click',()=>{
  const enabled=!!TELE.tel?.device_slam?.enabled;
  requestSlam(enabled?2:1,state=>state.enabled!==enabled);
});
slamSweep.addEventListener('click',()=>{
  const active=!!TELE.tel?.device_slam?.sweep_active;
  requestSlam(active?5:4,state=>state.sweep_active!==active);
});
slamReset.addEventListener('click',()=>{
  const generation=TELE.tel?.device_slam?.map_generation;
  requestSlam(3,state=>state.map_generation!==generation);
});
// ---- robot address form
const addrIn=$('addr'),addrBtn=$('addrbtn'),addrStat=$('addrstat');
let addrDirty=false,addrPending=false,addrWaiting=null;
addrIn?.addEventListener('input',()=>{addrDirty=true;addrWaiting=null;addrStat.textContent=''});
addrIn?.addEventListener('focus',clear);
$('addrform')?.addEventListener('submit',async e=>{
  e.preventDefault();
  if(addrPending)return;
  const address=addrIn.value.trim();
  if(!address){addrStat.textContent='Enter the robot’s IPv4 address.';return}
  clear();
  addrPending=true;addrBtn.disabled=true;
  addrWaiting=null;addrStat.textContent='Connecting to '+address+'…';
  try{
    const r=await postJson('/robot/address',{address});
    const j=await r.json().catch(()=>null)||{};
    if(!r.ok||!j.robot_address)addrStat.textContent=j.error||'Unable to set the robot address.';
    else{addrDirty=false;addrWaiting=addrIn.value=j.robot_address;applyGeneration(j);setModeUi(j.mode);addrIn.blur()}
  }catch{addrStat.textContent='Dashboard connection lost.'}
  addrPending=false;addrBtn.disabled=false});
TELE.sendStop=()=>{clear();genHold=true;postJson('/stop',{}).catch(()=>{})};


// manifest keeps the token so the installed app opens authorised
if(TOKEN)$('mf').href='/manifest.webmanifest?token='+encodeURIComponent(TOKEN);
// perf overlay (?perf=1 or key P): fps, frame ms, JS ms per frame, draw calls, triangles, quality level
const perfEl=$('perf');
function perfShow(on){perfEl.hidden=!on}
perfShow(new URLSearchParams(location.search).has('perf'));
addEventListener('keydown',e=>{if(e.key==='p'&&!e.target.matches('input'))perfShow(perfEl.hidden)});
setInterval(()=>{if(perfEl.hidden)return;const P=TELE.perf;perfEl.textContent=`${P.fps} fps  ${P.ms} ms  js ${P.cpu} ms  ${P.calls} calls  ${(P.tris/1000).toFixed(0)}k tris  q${P.level}`},250);
