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

DEADMAN_S = 0.3
TOKEN_CHARS = string.ascii_letters + string.digits
LOOPBACK = ("127.0.0.1", "localhost", "::1")

PAGE = """<!doctype html><html><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1,user-scalable=no">
<title>OpenMBot teleop</title><style>
body{font-family:system-ui,sans-serif;background:#111;color:#eee;margin:0;padding:16px;user-select:none;touch-action:none}
#state{font-size:44px;font-weight:700;padding:10px 16px;border-radius:10px;background:#444;display:inline-block}
#connbar{display:flex;align-items:center;flex-wrap:wrap;gap:10px;margin:10px 0;font-size:16px;font-variant-numeric:tabular-nums}
#cdot{width:14px;height:14px;border-radius:50%;background:#888;flex:0 0 auto}
#dbg{margin-top:16px;font-size:14px;color:#ccc;max-width:760px}
#dbg summary{cursor:pointer;font-size:16px}
#dbg table{border-collapse:collapse;margin-top:8px}
#dbg td{padding:1px 14px 1px 0;vertical-align:top;font-variant-numeric:tabular-nums}
.row{font-size:22px;margin:6px 0;font-variant-numeric:tabular-nums}
#pad{display:grid;grid-template-columns:repeat(3,110px);gap:10px;margin:18px 0}
#pad button{height:110px;font-size:40px;border:0;border-radius:14px;background:#2a2a2a;color:#eee}
#pad button.on{background:#2e7d32}#pad #stop{background:#8b1e1e;font-size:22px}
label{display:block;font-size:20px;margin-top:10px}input[type=range]{width:340px;max-width:90vw}
.hint{color:#999;font-size:15px;margin-top:14px}
#joy{display:flex;justify-content:center;margin:26px 0}
#joybase{width:220px;height:220px;border-radius:50%;background:#1c1c1c;border:3px solid #555;position:relative;touch-action:none}
#knob{width:88px;height:88px;border-radius:50%;background:#2e7d32;position:absolute;left:66px;top:66px;touch-action:none;pointer-events:none}
#knob.back{transition:transform .15s ease-out}
@media (max-width:700px), (pointer:coarse){#pad{display:none}#state{font-size:34px}}
</style></head><body>
<div id="state">CONNECTING</div>
<div id="connbar"><span id="cdot"></span><span id="ctext"></span><span id="cinfo"></span></div>
<div class="row" id="vel"></div><div class="row" id="enc"></div><div class="row" id="gpad" style="color:#8cf"></div><div class="row" id="err" style="color:#f88"></div>
<div id="pad">
<button data-d="1,1">&#8598;</button><button data-d="1,0">&#8593;</button><button data-d="1,-1">&#8599;</button>
<button data-d="0,1">&#8592;</button><button id="stop">STOP</button><button data-d="0,-1">&#8594;</button>
<button data-d="-1,-1">&#8601;</button><button data-d="-1,0">&#8595;</button><button data-d="-1,1">&#8600;</button>
</div>
<div id="joy"><div id="joybase"><div id="knob"></div></div></div>
<label>max speed <b id="sv"></b> m/s<br><input id="speed" type="range" min="0.02" max="MAXS" step="0.01" value="0.12"></label>
<label>turn rate <b id="tv"></b> rad/s<br><input id="turn" type="range" min="0.1" max="MAXT" step="0.05" value="0.8"></label>
<div class="hint">Hold arrows / WASD (combine to blend) or the pad. Gamepad: left stick drive, right stick turn, RT full speed, B stop. Phone: drag the joystick. Release = stop. Space = stop.</div>
<details id="dbg"><summary>Debug</summary><table id="dbgt"></table></details>
<script>
const keys=new Set(), K={ArrowUp:[1,0],w:[1,0],ArrowDown:[-1,0],s:[-1,0],ArrowLeft:[0,1],a:[0,1],ArrowRight:[0,-1],d:[0,-1]};
let pad=null,joy=null,gp=null;
const clamp=v=>Math.max(-1,Math.min(1,v));
addEventListener('keydown',e=>{if(e.key===' '){keys.clear();pad=null;joy=null;resetKnob();e.preventDefault();return}
  const k=e.key.length==1?e.key.toLowerCase():e.key; if(K[k]){keys.add(k);e.preventDefault()}});
addEventListener('keyup',e=>{const k=e.key.length==1?e.key.toLowerCase():e.key;keys.delete(k)});
const clear=()=>{keys.clear();pad=null;joy=null;resetKnob();mark()};
addEventListener('blur',clear);document.addEventListener('visibilitychange',()=>{if(document.hidden)clear()});
function mark(){document.querySelectorAll('#pad button[data-d]').forEach(b=>b.classList.toggle('on',pad===b.dataset.d))}
document.querySelectorAll('#pad button').forEach(b=>{
  b.addEventListener('pointerdown',e=>{b.setPointerCapture(e.pointerId);pad=b.dataset.d||null;mark()});
  ['pointerup','pointercancel','lostpointercapture'].forEach(t=>b.addEventListener(t,()=>{pad=null;mark()}));});
// touch joystick (narrow screens): pointer events, knob springs back to zero on release
const joybase=document.getElementById('joybase'),knob=document.getElementById('knob'),JR=66;
let joyId=null;
function resetKnob(){knob.classList.add('back');knob.style.transform='translate(0px,0px)'}
function joyMove(e){const r=joybase.getBoundingClientRect();
  let dx=e.clientX-(r.left+r.width/2),dy=e.clientY-(r.top+r.height/2);
  const m=Math.hypot(dx,dy);if(m>JR){dx*=JR/m;dy*=JR/m}
  knob.classList.remove('back');knob.style.transform=`translate(${dx}px,${dy}px)`;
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
const sp=document.getElementById('speed'),tr=document.getElementById('turn');
const TOKEN=new URLSearchParams(location.search).get('token');
const dbgEl=document.getElementById('dbg'),cdot=document.getElementById('cdot'),
      ctext=document.getElementById('ctext'),cinfo=document.getElementById('cinfo'),
      dbgt=document.getElementById('dbgt');
let sends=0,sendWin=performance.now(),sendHz=0,lastRtt=null,lastGood=performance.now();
const num=(v,u='')=>v==null?'--':v+u;
const DOT={connected:'#2e7d32',reconnecting:'#b8860b',connecting:'#b8860b',disconnected:'#c62828',sim:'#3949ab'};
function cmd(){let f=0,t=0,speed=+sp.value;
  if(joy){f=joy.f;t=joy.t}
  else if(gp&&gp.active){f=gp.f;t=gp.t;if(gp.stop){f=0;t=0}speed=+sp.value*(gp.boost?1:0.6)}
  else{for(const k of keys){f+=K[k][0];t+=K[k][1]}
    if(pad){const p=pad.split(',').map(Number);f+=p[0];t+=p[1]}}
  return{forward:clamp(f),turn:clamp(t),speed:speed,turnrate:+tr.value}}
let busy=false;
setInterval(async()=>{pollGamepad();
  document.getElementById('sv').textContent=(+sp.value).toFixed(2);
  document.getElementById('tv').textContent=(+tr.value).toFixed(2);
  document.getElementById('gpad').textContent=gp?('Gamepad: '+gp.id):'';
  const nowMs=performance.now();
  if(nowMs-sendWin>=1000){sendHz=sends*1000/(nowMs-sendWin);sends=0;sendWin=nowMs}
  if(busy)return;busy=true;
  const body=cmd();if(TOKEN)body.token=TOKEN;
  const t0=performance.now();
  try{const r=await fetch('/cmd',{method:'POST',body:JSON.stringify(body)});const s=await r.json();
    lastRtt=performance.now()-t0;lastGood=performance.now();sends++;
    const st=document.getElementById('state');st.textContent=s.status;
    st.style.background=s.status.startsWith('DRIV')?'#2e7d32':s.status.startsWith('REF')||s.error?'#b26a00':'#444';
    document.getElementById('vel').textContent=`linear ${s.linear.toFixed(2)} m/s   turn ${s.angular.toFixed(2)} rad/s   refusals ${s.refusals}`;
    document.getElementById('enc').textContent=s.left_deg==null?'encoders --':`encoders  L ${s.left_deg.toFixed(0)}°   R ${s.right_deg.toFixed(0)}°`;
    document.getElementById('err').textContent=s.error||'';
    renderConn(s.diagnostics);
  }catch(e){
    if(performance.now()-lastGood>500)document.getElementById('state').textContent='NO SERVER';
    renderConn(null)}busy=false},50);
function sourceText(){
  if(joy)return'joystick';
  if(gp&&gp.active)return'gamepad: '+gp.id;
  if(keys.size)return'keys';
  if(pad)return'pad';
  return'none'}
function renderConn(d){
  if(!d)return;
  ctext.textContent=d.state;
  ctext.style.color=DOT[d.state]||'#888';cdot.style.background=DOT[d.state]||'#888';
  cinfo.textContent=`rtt ${d.rtt_ms==null?'--':d.rtt_ms.toFixed(0)+' ms'}  sample ${d.sample_age_ms==null?'--':d.sample_age_ms.toFixed(0)+' ms'}  bat ${num(d.battery_percent,'%')}  up ${d.uptime_s==null?'--':d.uptime_s.toFixed(0)+' s'}  rec ${d.reconnects}  ref ${d.refusals}`;
  if(!dbgEl.open)return;
  const reach=performance.now()-lastGood>500?'<b style="color:#c62828">NO SERVER</b>':'ok';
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
        self.diagnostics = diagnostics if diagnostics is not None else LinkDiagnostics(robot)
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
    page = PAGE.replace("MAXS", str(T.MAX_SPEED)).replace("MAXT", str(T.MAX_TURN)).encode()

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
        diagnostics = None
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
