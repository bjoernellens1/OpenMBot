#!/usr/bin/env python3
"""Browser teleop for a native OpenMBot robot over Wi-Fi.

    python scripts/teleop_web.py            # then open http://127.0.0.1:8080
    python scripts/teleop_web.py --fake     # UI only, no robot
    python scripts/teleop_web.py --listen 0.0.0.0:8080   # phones on the same Wi-Fi

Hold arrow keys / WASD or the on-screen pad (mouse or touch) to drive; release to stop. A browser
gamepad (left stick drive, right stick turn, RT full speed, B stop) and a touch joystick on narrow
screens work too. Commands are analog floats in [-1, 1]; the browser resends them every 50 ms, and
if it stops (tab hidden, page closed, network gap) the robot stops within 0.3 s. The robot's own
300 ms lease stops it if this server dies. Listening outside loopback requires an access token
(`?token=...` in the page URL, X-Teleop-Token header or token field on /cmd).
"""
import argparse
import json
import math
import os
import secrets
import socket
import string
import sys
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from urllib.parse import parse_qs, urlparse

ROOT = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(ROOT / "scripts"), str(ROOT)]
import teleop as T  # noqa: E402
from openmbot.diagnostics import LinkDiagnostics  # noqa: E402
from openmbot.mapping import Calibration  # noqa: E402

_CAL = Calibration()

DEADMAN_S = 0.3
TOKEN_CHARS = string.ascii_letters + string.digits
LOOPBACK = ("127.0.0.1", "localhost", "::1")

PAGE = r"""<!doctype html><html lang="en"><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1,maximum-scale=1,user-scalable=no,viewport-fit=cover">
<meta name="theme-color" content="#0b0f14">
<title>OpenMBot teleop</title><style>
:root{--bg:#0b0f14;--panel:#141b24;--panel2:#1b2430;--line:#2b3746;--fg:#eef3f8;--mut:#9fb0c3;--cmd:#4cc9f0;--meas:#ffb703;
 --ok:#2fbf71;--warn:#f59e0b;--bad:#ef4444;--idle:#5b6877;--maint:#a78bfa;--js:min(60vh,90vw,560px)}
*{box-sizing:border-box}
html,body{height:100%}
body{margin:0;background:radial-gradient(1200px 700px at 30% 0,#142030 0,var(--bg) 60%);color:var(--fg);
 font:16px/1.35 system-ui,-apple-system,"Segoe UI",Roboto,sans-serif;user-select:none;-webkit-user-select:none;
 touch-action:none;overflow:hidden;font-variant-numeric:tabular-nums}
button,input{font:inherit;color:inherit}
:focus-visible{outline:3px solid #fff;outline-offset:2px}
header{display:flex;align-items:center;gap:14px;padding:10px 18px;border-bottom:1px solid var(--line);background:#0e141bcc;flex-wrap:wrap}
.brand{font-weight:700;font-size:20px;letter-spacing:.2px}.brand small{color:var(--mut);font-weight:500;margin-left:6px}
#state{margin:0 auto 0 8px;padding:6px 22px;border-radius:999px;font-weight:800;font-size:26px;letter-spacing:1px;background:var(--idle);color:#fff;
 display:flex;align-items:center;gap:10px;min-width:200px;justify-content:center;transition:background .15s}
#state::before{content:"";width:12px;height:12px;border-radius:50%;background:#fff;opacity:.9}
#state[data-s=driving]{background:var(--ok);color:#04210f}#state[data-s=driving]::before{background:#04210f}
#state[data-s=refused]{background:var(--warn);color:#2a1800}#state[data-s=refused]::before{background:#2a1800}
#state[data-s=nolink]{background:var(--bad)}#state[data-s=maint]{background:var(--maint);color:#150a33}#state[data-s=maint]::before{background:#150a33}
.meta{display:flex;align-items:center;gap:18px;flex-wrap:wrap;color:var(--mut);font-size:15px}
.meta b{color:var(--fg);font-weight:600}
#cdot{display:inline-block;width:12px;height:12px;border-radius:50%;background:var(--idle);margin-right:7px;vertical-align:-1px}
.bat{display:inline-flex;align-items:center;gap:6px}
.batic{width:30px;height:15px;border:2px solid var(--mut);border-radius:3px;position:relative;padding:1px}
.batic::after{content:"";position:absolute;right:-5px;top:3px;width:3px;height:5px;background:var(--mut);border-radius:0 2px 2px 0}
#batfill{height:100%;width:0;background:var(--ok);border-radius:1px}
main{display:grid;grid-template-columns:1fr 440px;height:calc(100% - 64px);min-height:0}
#stage{display:flex;flex-direction:column;align-items:center;justify-content:center;gap:16px;padding:14px;min-height:0}
#joybase{width:var(--js);height:var(--js);border-radius:50%;position:relative;touch-action:none;cursor:grab;
 background:radial-gradient(circle,#1a2431 0,#111821 62%,#0d131a 100%);border:3px solid var(--line);
 box-shadow:inset 0 0 40px #0008,0 0 0 0 #0000;transition:border-color .15s,box-shadow .15s}
#joybase::before,#joybase::after{content:"";position:absolute;left:50%;top:50%;border-radius:50%;transform:translate(-50%,-50%);border:1px dashed #2f3d4e}
#joybase::before{width:66%;height:66%}#joybase::after{width:33%;height:33%}
#joybase[data-s=driving]{border-color:var(--ok);box-shadow:inset 0 0 40px #0008,0 0 28px #2fbf7155}
.ax{position:absolute;color:#6f8196;font-size:calc(var(--js)*.07);font-weight:700;pointer-events:none}
.ax.n{left:50%;top:4%;transform:translateX(-50%)}.ax.s{left:50%;bottom:4%;transform:translateX(-50%)}
.ax.w{left:5%;top:50%;transform:translateY(-50%)}.ax.e{right:5%;top:50%;transform:translateY(-50%)}
#vec{position:absolute;inset:0;width:100%;height:100%;pointer-events:none}
#knob{width:26%;height:26%;border-radius:50%;position:absolute;left:50%;top:50%;transform:translate(-50%,-50%);pointer-events:none;
 background:radial-gradient(circle at 35% 30%,#7be3a6,#2fbf71 55%,#1b7a47);box-shadow:0 6px 18px #000a,0 0 0 4px #ffffff18}
#knob.back{transition:transform .15s ease-out}
#joybase[data-s=idle] #knob{background:radial-gradient(circle at 35% 30%,#a8b6c6,#66758a 55%,#46515f)}
#stop{width:var(--js);max-width:100%;height:clamp(64px,11vh,96px);border:0;border-radius:18px;background:#c62828;color:#fff;
 font-size:clamp(26px,4.5vh,40px);font-weight:800;letter-spacing:3px;box-shadow:0 6px 0 #7f1717;cursor:pointer}
#stop:active,#stop.flash{transform:translateY(4px);box-shadow:0 2px 0 #7f1717;background:#e53935}
.chips{display:flex;gap:8px;flex-wrap:wrap;justify-content:center;color:var(--mut);font-size:14px}
kbd{display:inline-block;min-width:28px;text-align:center;padding:2px 8px;border:1px solid var(--line);border-bottom-width:3px;border-radius:7px;
 background:var(--panel);color:var(--fg);font:600 13px system-ui;transition:background .1s}
kbd.on{background:var(--ok);color:#04210f;border-color:var(--ok)}
#panel{background:#0e141b;border-left:1px solid var(--line);padding:14px;overflow:auto;display:flex;flex-direction:column;gap:12px;touch-action:pan-y}
.card{background:var(--panel);border:1px solid var(--line);border-radius:14px;padding:12px 14px}
.card h2{margin:0 0 8px;font-size:13px;font-weight:700;letter-spacing:1.2px;text-transform:uppercase;color:var(--mut)}
.g{margin:6px 0 10px}.g .top{display:flex;justify-content:space-between;align-items:baseline;font-size:15px}
.g .top b{font-size:22px}.g .top span{color:var(--mut)}
.bar{position:relative;height:16px;border-radius:8px;background:#0b1118;border:1px solid var(--line);overflow:hidden}
.bar .mid{position:absolute;left:50%;top:0;bottom:0;width:2px;background:#46566a}
.bar .cf{position:absolute;top:2px;bottom:2px;background:var(--cmd);border-radius:4px;opacity:.85}
.bar .mk{position:absolute;top:0;bottom:0;width:4px;margin-left:-2px;background:var(--meas);box-shadow:0 0 6px var(--meas);left:50%}
.lg{display:flex;flex-wrap:wrap;gap:4px 14px;font-size:13px;color:var(--mut)}.lg i{display:inline-block;width:12px;height:12px;border-radius:3px;margin-right:5px;vertical-align:-2px}
#chart{width:100%;height:150px;display:block;border-radius:8px;background:#0b1118;border:1px solid var(--line)}
.sl{display:block;margin:8px 0}.sl .t{display:flex;justify-content:space-between;font-size:15px}
input[type=range]{width:100%;height:34px;accent-color:var(--cmd);touch-action:pan-y}
.pre{display:flex;gap:8px;margin:4px 0 10px}
.pre button{flex:1;padding:9px 0;border-radius:10px;border:1px solid var(--line);background:var(--panel2);cursor:pointer;font-weight:600}
.pre button[aria-pressed=true]{background:var(--cmd);color:#021a24;border-color:var(--cmd)}
#gpad{color:#8fd3ff;font-size:14px}#err{color:#ff8a8a;font-size:14px;margin-top:4px;word-break:break-word}
#dbg{font-size:13px;color:#c5d0dc}#dbg summary{cursor:pointer;font-size:14px;font-weight:700;letter-spacing:1.2px;text-transform:uppercase;color:var(--mut)}
#dbg table{border-collapse:collapse;margin-top:8px;width:100%}#dbg td{padding:1px 10px 1px 0;vertical-align:top;word-break:break-all}
#drawerbtn{display:none}
@media (max-width:900px), (pointer:coarse){
 header{padding:8px 12px;gap:8px}.brand small{display:none}.brand{font-size:16px}
 #state{font-size:22px;min-width:0;padding:5px 16px;order:3;margin:0 auto}.meta{gap:10px;font-size:13px}
 main{display:block;height:calc(100% - 96px)}
 #stage{height:100%;padding:8px 12px}.chips{display:none}
 #panel{position:fixed;left:0;right:0;bottom:0;max-height:78%;border-radius:18px 18px 0 0;border:1px solid var(--line);z-index:5;
  transform:translateY(105%);transition:transform .2s;padding-bottom:calc(60px + env(safe-area-inset-bottom))}
 body.drawer #panel{transform:none}
 #drawerbtn{display:block;position:fixed;right:12px;bottom:12px;z-index:6;padding:9px 14px;border-radius:999px;border:1px solid var(--line);background:var(--panel2);cursor:pointer;font-weight:600}
}
@media (max-height:520px) and (orientation:landscape){
 header{padding:4px 12px}.brand{display:none}#state{font-size:18px;padding:3px 14px;order:0;margin:0}.meta{font-size:12px;gap:8px}
 main{height:calc(100% - 44px)}
 #stage{flex-direction:row;gap:28px}
 #joybase{--js:min(78vh,50vw)}
 #stop{width:min(34vw,300px);height:min(60vh,220px);font-size:34px}
 #drawerbtn{bottom:8px;right:8px;padding:6px 12px}
 #panel{left:auto;width:min(60vw,520px);top:44px;bottom:0;max-height:none;border-radius:14px 0 0 0;transform:translateX(105%)}
 body.drawer #panel{transform:none}
}
</style></head><body>
<header>
<div class="brand">OpenMBot<small>teleop</small></div>
<div id="state" data-s="stopped" role="status" aria-live="polite" aria-label="Robot state">CONNECTING</div>
<div class="meta">
 <span title="Link state" id="conn"><span id="cdot"></span><b id="ctext">connecting</b> <span id="rtt"></span></span>
 <span class="bat" id="bat" title="Battery"><span class="batic" aria-hidden="true"><div id="batfill"></div></span><b id="batpct">--</b></span>
 <span id="age" title="Sensor sample age"></span>
</div>
</header>
<main>
<section id="stage" aria-label="Drive controls">
 <div id="joybase" role="application" aria-label="Drive joystick: drag up to go forward, left or right to turn" data-s="idle">
  <span class="ax n">FWD</span><span class="ax s">REV</span><span class="ax w">L</span><span class="ax e">R</span>
  <svg id="vec" viewBox="0 0 100 100" aria-hidden="true"><line id="vline" x1="50" y1="50" x2="50" y2="50" stroke="#4cc9f0" stroke-width="1.2" stroke-linecap="round" opacity=".8"/></svg>
  <div id="knob"></div>
 </div>
 <button id="stop" aria-label="Stop the robot">STOP</button>
 <div class="chips" aria-label="Keyboard shortcuts"><span><kbd data-k="w">W</kbd><kbd data-k="a">A</kbd><kbd data-k="s">S</kbd><kbd data-k="d">D</kbd></span>
  <span><kbd data-k="ArrowLeft">&#8592;</kbd><kbd data-k="ArrowUp">&#8593;</kbd><kbd data-k="ArrowDown">&#8595;</kbd><kbd data-k="ArrowRight">&#8594;</kbd> drive</span>
  <span><kbd data-k=" ">Space</kbd><kbd data-k="Escape">Esc</kbd> stop</span></div>
</section>
<aside id="panel" aria-label="Telemetry and settings">
 <div class="card"><h2>Velocity</h2>
  <div class="g"><div class="top"><span>Linear</span><b id="vlin">0.00 m/s</b></div>
   <div class="bar" role="img" aria-label="Linear velocity commanded and measured"><div class="mid"></div><div class="cf" id="cl"></div><div class="mk" id="ml"></div></div></div>
  <div class="g"><div class="top"><span>Turn</span><b id="vang">0.00 rad/s</b></div>
   <div class="bar" role="img" aria-label="Turn rate commanded and measured"><div class="mid"></div><div class="cf" id="ca"></div><div class="mk" id="ma"></div></div></div>
  <div class="lg"><span><i style="background:var(--cmd)"></i>commanded</span><span><i style="background:var(--meas)"></i>measured</span><span id="enc"></span></div>
 </div>
 <div class="card"><h2>Speed, last 10 s</h2><canvas id="chart" width="400" height="150" aria-label="Commanded versus measured speed over the last 10 seconds"></canvas></div>
 <div class="card"><h2>Limits</h2>
  <div class="pre" role="group" aria-label="Presets"><button data-p="0.25,0.35" aria-pressed="false">Slow</button><button data-p="0.5,0.55" aria-pressed="false">Normal</button><button data-p="1,1" aria-pressed="false">Fast</button></div>
  <label class="sl"><span class="t"><span>Max speed</span><b><span id="sv"></span> m/s</b></span><input id="speed" type="range" min="0.02" max="MAXS" step="0.01" value="0.12" aria-label="Maximum speed in metres per second"></label>
  <label class="sl"><span class="t"><span>Turn rate</span><b><span id="tv"></span> rad/s</b></span><input id="turn" type="range" min="0.1" max="MAXT" step="0.05" value="0.8" aria-label="Maximum turn rate in radians per second"></label>
 </div>
 <div class="card"><h2>Input</h2><div id="gpad">Gamepad: none (left stick drive, right stick turn, RT full speed, B stop)</div><div id="err" role="alert"></div></div>
 <details id="dbg" class="card"><summary>Debug</summary><table id="dbgt"></table></details>
</aside>
</main>
<button id="drawerbtn" aria-expanded="false" aria-controls="panel">Settings</button>
<script>
const keys=new Set(), K={ArrowUp:[1,0],w:[1,0],ArrowDown:[-1,0],s:[-1,0],ArrowLeft:[0,1],a:[0,1],ArrowRight:[0,-1],d:[0,-1]};
let joy=null,gp=null,stopHeld=false;
const $=id=>document.getElementById(id);
const clamp=v=>Math.max(-1,Math.min(1,v));
function chips(){document.querySelectorAll('kbd[data-k]').forEach(k=>k.classList.toggle('on',keys.has(k.dataset.k.toLowerCase())||keys.has(k.dataset.k)))}
function keyOf(e){return e.key.length==1?e.key.toLowerCase():e.key}
addEventListener('keydown',e=>{if(e.key===' '||e.key==='Escape'){keys.clear();joy=null;resetKnob();chips();flashStop();e.preventDefault();return}
  if(e.target&&e.target.tagName==='INPUT'&&e.key.startsWith('Arrow'))return;
  const k=keyOf(e);if(K[k]){keys.add(k);chips();e.preventDefault()}});
addEventListener('keyup',e=>{keys.delete(keyOf(e));chips()});
const clear=()=>{keys.clear();joy=null;stopHeld=false;resetKnob();chips()};
addEventListener('blur',clear);document.addEventListener('visibilitychange',()=>{if(document.hidden)clear()});
// STOP: always zero while pressed; also drops every other input source
const stopBtn=$('stop');
function flashStop(){stopBtn.classList.add('flash');setTimeout(()=>stopBtn.classList.remove('flash'),180)}
stopBtn.addEventListener('pointerdown',e=>{stopHeld=true;keys.clear();joy=null;resetKnob();chips();stopBtn.setPointerCapture(e.pointerId)});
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
const TOKEN=new URLSearchParams(location.search).get('token');
const dbgEl=$('dbg'),cdot=$('cdot'),ctext=$('ctext'),dbgt=$('dbgt');
let sends=0,sendWin=performance.now(),sendHz=0,lastRtt=null,lastGood=performance.now(),prevRef=null;
const num=(v,u='')=>v==null?'--':v+u;
const DOT={connected:'#2fbf71',reconnecting:'#f59e0b',connecting:'#f59e0b',disconnected:'#ef4444',sim:'#2fbf71'};
const WR=WHEELR,TRK=WHEELT;   // wheel radius and track (m): Calibration defaults
function cmd(){let f=0,t=0,speed=+sp.value;
  if(stopHeld)return{forward:0,turn:0,speed:speed,turnrate:+tr.value};
  if(joy){f=joy.f;t=joy.t}
  else if(gp&&gp.active){f=gp.f;t=gp.t;if(gp.stop){f=0;t=0}speed=+sp.value*(gp.boost?1:0.6)}
  else{for(const k of keys){f+=K[k][0];t+=K[k][1]}}
  return{forward:clamp(f),turn:clamp(t),speed:speed,turnrate:+tr.value}}
// presets
document.querySelectorAll('.pre button').forEach(b=>b.addEventListener('click',()=>{
  const [a,c]=b.dataset.p.split(',').map(Number);
  sp.value=Math.max(+sp.min,a*+sp.max);tr.value=Math.max(+tr.min,c*+tr.max);presets()}));
function presets(){document.querySelectorAll('.pre button').forEach(b=>{const [a,c]=b.dataset.p.split(',').map(Number);
  b.setAttribute('aria-pressed',Math.abs(+sp.value-Math.max(+sp.min,a*+sp.max))<0.006&&Math.abs(+tr.value-Math.max(+tr.min,c*+tr.max))<0.03)})}
sp.addEventListener('input',presets);tr.addEventListener('input',presets);presets();
$('drawerbtn').addEventListener('click',()=>{const o=document.body.classList.toggle('drawer');$('drawerbtn').setAttribute('aria-expanded',o);$('drawerbtn').textContent=o?'Close':'Settings'});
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
function setState(key,text){const st=$('state');st.dataset.s=key;st.textContent=text}
let lastErr=null;
function render(s,d){
  const err=s.error||(d&&d.last_error)||'';
  const maint=/maintenance/i.test(err+' '+s.status);
  const nolink=(d&&(d.state==='disconnected'||d.state==='reconnecting'))||/LINK ERROR/.test(s.status);
  let key='stopped',txt='STOPPED';
  if(maint){key='maint';txt='MAINTENANCE'}
  else if(nolink){key='nolink';txt='NO LINK'}
  else if(s.status.startsWith('REF')||(s.error&&!s.status.startsWith('DRIV'))){key='refused';txt='REFUSED'}
  else if(s.status.startsWith('DRIV')){key='driving';txt='DRIVING'}
  setState(key,txt);$('state').title=s.status;
  $('vlin').textContent=s.linear.toFixed(2)+' m/s';$('vang').textContent=s.angular.toFixed(2)+' rad/s';
  encUpdate(s.left_deg,s.right_deg);
  const ml=Math.max(+sp.value,0.05),ma=Math.max(+tr.value,0.1);
  bar($('cl'),$('ml'),s.linear,measLin,ml);bar($('ca'),$('ma'),s.angular,measAng,ma);
  $('enc').textContent=s.left_deg==null?'encoders --':`L ${s.left_deg.toFixed(0)}° R ${s.right_deg.toFixed(0)}°`;
  $('err').textContent=s.error||'';
  chart(performance.now(),s.linear,measLin);
  renderConn(d)}
let busy=false;
setInterval(async()=>{pollGamepad();
  $('sv').textContent=(+sp.value).toFixed(2);$('tv').textContent=(+tr.value).toFixed(2);
  $('gpad').textContent=gp?('Gamepad: '+gp.id):'Gamepad: none (left stick drive, right stick turn, RT full speed, B stop)';
  const nowMs=performance.now();
  if(nowMs-sendWin>=1000){sendHz=sends*1000/(nowMs-sendWin);sends=0;sendWin=nowMs}
  if(busy)return;busy=true;
  const body=cmd();if(TOKEN)body.token=TOKEN;
  const t0=performance.now();
  try{const r=await fetch('/cmd',{method:'POST',body:JSON.stringify(body)});const s=await r.json();
    lastRtt=performance.now()-t0;lastGood=performance.now();sends++;
    render(s,s.diagnostics);
  }catch(e){
    if(performance.now()-lastGood>500){setState('nolink','NO SERVER');ctext.textContent='no server';cdot.style.background=DOT.disconnected}}
  busy=false},50);
function sourceText(){
  if(stopHeld)return'stop button';
  if(joy)return'joystick';
  if(gp&&gp.active)return'gamepad: '+gp.id;
  if(keys.size)return'keys';
  return'none'}
function renderConn(d){
  if(!d)return;
  ctext.textContent=d.state==='sim'?'sim/fake':d.state;
  cdot.style.background=DOT[d.state]||'#888';
  $('rtt').textContent=d.rtt_ms==null?'':d.rtt_ms.toFixed(0)+' ms';
  const p=d.battery_percent;$('batpct').textContent=p==null?'--':p+'%';
  const f=$('batfill');f.style.width=(p==null?0:Math.max(0,Math.min(100,p)))+'%';f.style.background=p==null?'#5b6877':p<20?'#ef4444':p<40?'#f59e0b':'#2fbf71';
  $('age').textContent=d.sample_age_ms==null?'':'sample '+d.sample_age_ms.toFixed(0)+' ms';
  if(!dbgEl.open)return;
  const reach=performance.now()-lastGood>500?'<b style="color:#ef4444">NO SERVER</b>':'ok';
  const rows=[...Object.entries(d).map(([k,v])=>[k,v==null?'--':typeof v==='object'?JSON.stringify(v):v]),
    ['control source',sourceText()],['cmd rate Hz',sendHz.toFixed(1)],
    ['last /cmd RTT ms',lastRtt==null?'--':lastRtt.toFixed(1)],['server',reach]];
  dbgt.innerHTML=rows.map(([k,v])=>`<tr><td>${k}</td><td>${v}</td></tr>`).join('')}
</script></body></html>"""


class AnalogTeleop(T.Teleop):
    """Teleop with an analog override from the browser: analog = (forward, turn, deadline).

    target() returns the proportionally scaled analog values while now < deadline, otherwise the
    held-key logic of Teleop (so keyboard behaviour and the 300 ms deadman are unchanged).
    """

    def __init__(self, robot, diagnostics=None):
        super().__init__(robot)
        self.diagnostics = diagnostics if diagnostics is not None else LinkDiagnostics(
            None if isinstance(robot, FakeRobot) else robot)
        self.analog = None  # (forward, turn, deadline) with forward/turn in [-1, 1]

    def target(self, now):
        with self.lock:
            analog = self.analog
            if analog is not None and analog[2] > now:
                forward, turn, _ = analog
                return forward * self.speed, turn * self.turn
        return super().target(now)

    def halt(self):
        with self.lock:
            self.analog = None
        super().halt()


class FakeRobot:
    def arm(self): pass
    def stop(self): pass
    def command_velocity(self, linear, angular, duration): pass
    def read_sensors(self): return None
    def close(self): pass


class ReconnectingRobot:
    """Reconnects after the robot drops the session (another client took over, reboot, Wi-Fi gap).

    A reconnect never re-arms by itself: Teleop re-arms only while a key is held.
    """

    def __init__(self, connect, diagnostics=None):
        self._connect = connect
        self._robot = None
        self._retry_at = 0.0
        self.diagnostics = diagnostics  # optional LinkDiagnostics; may be set after construction

    def _get(self):
        if self._robot is None:
            if time.monotonic() < self._retry_at:
                raise ConnectionError("reconnecting to robot")
            self._retry_at = time.monotonic() + 1.0
            self._robot = self._connect()
            if self.diagnostics is not None:
                self.diagnostics.note_connected()
        return self._robot

    def _call(self, name, *args):
        try:
            return getattr(self._get(), name)(*args)
        except (ConnectionError, OSError, TimeoutError) as error:
            if self.diagnostics is not None:
                self.diagnostics.note_error(f"{type(error).__name__}: {error}")
            self.close()
            raise

    def arm(self): return self._call("arm")
    def stop(self): return self._call("stop")
    def command_velocity(self, *args): return self._call("command_velocity", *args)
    def read_sensors(self):
        start = time.monotonic()
        sample = self._call("read_sensors")
        if self.diagnostics is not None:
            self.diagnostics.note_request(start, time.monotonic(), sample)
        return sample

    # Link status for diagnostics: delegate to the session's LinkClient when up.
    def status(self):
        client = getattr(self._robot, "_client", None) if self._robot is not None else None
        return client.status() if client is not None else None

    def battery_state(self):
        client = getattr(self._robot, "_client", None) if self._robot is not None else None
        return client.battery_state() if client is not None else None

    def close(self):
        robot, self._robot = self._robot, None
        if robot is not None:
            try:
                robot.close()
            except Exception:
                pass


def clamp_axis(value):
    """Command axis to a finite float in [-1, 1]; anything unusable becomes 0."""
    try:
        value = float(value)
    except (TypeError, ValueError):
        return 0.0
    if not math.isfinite(value):
        return 0.0
    return max(-1.0, min(1.0, value))


def make_handler(teleop, token=None):
    page = (PAGE.replace("MAXS", str(T.MAX_SPEED)).replace("MAXT", str(T.MAX_TURN))
            .replace("WHEELR", str(_CAL.wheel_radius_m)).replace("WHEELT", str(_CAL.wheel_track_m)).encode())

    class Handler(BaseHTTPRequestHandler):
        def log_message(self, *args):
            pass

        def _auth(self, candidate):
            return token is None or bool(candidate) and secrets.compare_digest(str(candidate), token)

        def reply(self, code, body, kind):
            self.send_response(code)
            self.send_header("Content-Type", kind)
            self.send_header("Content-Length", str(len(body)))
            self.send_header("Cache-Control", "no-store")
            self.end_headers()
            self.wfile.write(body)

        def do_GET(self):
            url = urlparse(self.path)
            if url.path == "/":
                if not self._auth((parse_qs(url.query).get("token") or [None])[0]):
                    return self.reply(403, b"forbidden", "text/plain")
                self.reply(200, page, "text/html; charset=utf-8")
            else:
                self.reply(404, b"not found", "text/plain")

        def do_POST(self):
            if urlparse(self.path).path != "/cmd":
                return self.reply(404, b"not found", "text/plain")
            try:
                body = json.loads(self.rfile.read(int(self.headers.get("Content-Length", 0))) or b"{}")
                if not isinstance(body, dict):
                    return self.reply(400, b"bad request", "text/plain")
                candidate = self.headers.get("X-Teleop-Token") or body.get("token")
                if not self._auth(candidate):
                    return self.reply(403, b"forbidden", "text/plain")
                forward = clamp_axis(body.get("forward"))
                turn = clamp_axis(body.get("turn"))
                speed, turnrate = body.get("speed"), body.get("turnrate")
            except (ValueError, TypeError):
                return self.reply(400, b"bad request", "text/plain")
            deadline = time.monotonic() + DEADMAN_S
            with teleop.lock:
                if isinstance(speed, (int, float)) and math.isfinite(speed):
                    teleop.speed = min(max(float(speed), 0.02), T.MAX_SPEED)
                if isinstance(turnrate, (int, float)) and math.isfinite(turnrate):
                    teleop.turn = min(max(float(turnrate), 0.1), T.MAX_TURN)
                teleop.analog = (forward, turn, deadline)
                held = {(0, 0): math.inf}
                if forward:
                    held[(forward, 0)] = deadline
                if turn:
                    held[(0, turn)] = deadline
                teleop.held = held
            s = teleop.sample
            ok = s is not None and s.left_encoder_rad is not None and s.right_encoder_rad is not None
            state = {
                "status": teleop.status, "linear": teleop.linear, "angular": teleop.angular,
                "speed": teleop.speed, "turn": teleop.turn, "refusals": teleop.refusals,
                "error": teleop.error,
                "left_deg": math.degrees(s.left_encoder_rad) if ok else None,
                "right_deg": math.degrees(s.right_encoder_rad) if ok else None,
                "diagnostics": teleop.diagnostics.snapshot(),
            }
            self.reply(200, json.dumps(state).encode(), "application/json")

    return Handler


def serve(robot, listen, token=None, diagnostics=None):
    host, port = listen.rsplit(":", 1)
    teleop = AnalogTeleop(robot, diagnostics)
    teleop.key((0, 0), True)
    worker = threading.Thread(target=teleop.loop, daemon=True)
    worker.start()
    server = ThreadingHTTPServer((host, int(port)), make_handler(teleop, token))
    return teleop, worker, server


def new_token(length=8):
    return "".join(secrets.choice(TOKEN_CHARS) for _ in range(length))


def host_ip(host):
    """Best-effort local IP for the URL we print; falls back to loopback."""
    if host not in ("", "0.0.0.0", "::"):
        return host
    probe = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    try:
        probe.connect(("10.42.0.1", 9))  # no packets sent, just picks the outgoing interface
        return probe.getsockname()[0]
    except OSError:
        return "127.0.0.1"
    finally:
        probe.close()


def shutdown(robot, teleop, worker, server):
    server.shutdown()
    server.server_close()
    teleop.halt()
    time.sleep(0.2)
    teleop.running = False
    worker.join(timeout=1.0)
    try:
        robot.stop()
    except Exception:
        pass


def selftest():
    import urllib.request
    robot = FakeRobot()
    teleop, worker, server = serve(robot, "127.0.0.1:0")
    threading.Thread(target=server.serve_forever, daemon=True).start()
    base = f"http://127.0.0.1:{server.server_address[1]}"
    try:
        assert b"<html" in urllib.request.urlopen(base + "/").read()
        request = urllib.request.Request(base + "/cmd", json.dumps({"forward": 1, "speed": 0.1}).encode())
        urllib.request.urlopen(request).read()
        time.sleep(0.2)
        state = json.loads(urllib.request.urlopen(request).read())
        assert state["status"] == "DRIVING" and state["linear"] > 0, state
        time.sleep(DEADMAN_S + 0.2)  # no resend: deadman stops it
        state = json.loads(urllib.request.urlopen(urllib.request.Request(base + "/cmd", b"{}")).read())
        time.sleep(0.15)
        assert teleop.linear == 0.0, state
    finally:
        shutdown(robot, teleop, worker, server)
    print("selftest ok")


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--host", default="10.42.0.230")
    ap.add_argument("--port", type=int, default=7447)
    ap.add_argument("--key", default="~/.config/openmbot/link.key")
    ap.add_argument("--listen", default="127.0.0.1:8080",
                    help="127.0.0.1:8080 (localhost, no token) or 0.0.0.0:8080 for phones (token required)")
    ap.add_argument("--token", help="access token for non-loopback --listen (default: random 8 chars)")
    ap.add_argument("--fake", action="store_true", help="no robot, UI only")
    ap.add_argument("--selftest", action="store_true")
    args = ap.parse_args(argv)
    if args.selftest:
        return selftest()
    if args.fake:
        robot = FakeRobot()
        diagnostics = LinkDiagnostics(None)  # state "sim"
    else:
        from openmbot.native_robot import NativeRobot
        robot = ReconnectingRobot(lambda: NativeRobot.connect_tcp(
            args.host, args.port, key=os.path.expanduser(args.key), timeout_s=3.0, allow_motion=True))
        diagnostics = LinkDiagnostics(robot, host=args.host)
        robot.diagnostics = diagnostics
    host, _, port = args.listen.rpartition(":")
    token = args.token or (None if host in LOOPBACK else new_token())
    teleop, worker, server = serve(robot, args.listen, token, diagnostics)
    if token:
        print(f"OpenMBot teleop: open http://{host_ip(host)}:{port}/?token={token}  (Ctrl-C to quit)")
    else:
        print(f"OpenMBot teleop: open http://{args.listen}/  (Ctrl-C to quit)")
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        shutdown(robot, teleop, worker, server)
        robot.close()
    print("teleop ended; robot stopped")


if __name__ == "__main__":
    main()
