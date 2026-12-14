#!/usr/bin/env python3
"""Browser teleop for a native OpenMBot robot over Wi-Fi.

    python scripts/teleop_web.py            # then open http://127.0.0.1:8080
    python scripts/teleop_web.py --fake     # UI only, no robot

Hold arrow keys / WASD or the on-screen pad (mouse or touch) to drive; release to stop. The browser
resends the held state every 50 ms; if it stops (tab hidden, page closed, network gap) the robot
stops within 0.3 s, and the robot's own 300 ms lease stops it if this server dies.
"""
import argparse
import json
import math
import os
import sys
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(ROOT / "scripts"), str(ROOT)]
import teleop as T  # noqa: E402

DEADMAN_S = 0.3

PAGE = """<!doctype html><html><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1,user-scalable=no">
<title>OpenMBot teleop</title><style>
body{font-family:system-ui,sans-serif;background:#111;color:#eee;margin:0;padding:16px;user-select:none;touch-action:none}
#state{font-size:44px;font-weight:700;padding:10px 16px;border-radius:10px;background:#444;display:inline-block}
.row{font-size:22px;margin:6px 0;font-variant-numeric:tabular-nums}
#pad{display:grid;grid-template-columns:repeat(3,110px);gap:10px;margin:18px 0}
#pad button{height:110px;font-size:40px;border:0;border-radius:14px;background:#2a2a2a;color:#eee}
#pad button.on{background:#2e7d32}#pad #stop{background:#8b1e1e;font-size:22px}
label{display:block;font-size:20px;margin-top:10px}input[type=range]{width:340px}
.hint{color:#999;font-size:15px;margin-top:14px}
</style></head><body>
<div id="state">CONNECTING</div>
<div class="row" id="vel"></div><div class="row" id="enc"></div><div class="row" id="err" style="color:#f88"></div>
<div id="pad">
<button data-d="1,1">&#8598;</button><button data-d="1,0">&#8593;</button><button data-d="1,-1">&#8599;</button>
<button data-d="0,1">&#8592;</button><button id="stop">STOP</button><button data-d="0,-1">&#8594;</button>
<button data-d="-1,-1">&#8601;</button><button data-d="-1,0">&#8595;</button><button data-d="-1,1">&#8600;</button>
</div>
<label>max speed <b id="sv"></b> m/s<br><input id="speed" type="range" min="0.02" max="MAXS" step="0.01" value="0.12"></label>
<label>turn rate <b id="tv"></b> rad/s<br><input id="turn" type="range" min="0.1" max="MAXT" step="0.05" value="0.8"></label>
<div class="hint">Hold arrows / WASD (combine to blend) or the pad. Release = stop. Space = stop.</div>
<script>
const keys=new Set(), K={ArrowUp:[1,0],w:[1,0],ArrowDown:[-1,0],s:[-1,0],ArrowLeft:[0,1],a:[0,1],ArrowRight:[0,-1],d:[0,-1]};
let pad=null;
addEventListener('keydown',e=>{if(e.key===' '){keys.clear();pad=null;e.preventDefault();return}
  const k=e.key.length==1?e.key.toLowerCase():e.key; if(K[k]){keys.add(k);e.preventDefault()}});
addEventListener('keyup',e=>{const k=e.key.length==1?e.key.toLowerCase():e.key;keys.delete(k)});
const clear=()=>{keys.clear();pad=null;mark()};
addEventListener('blur',clear);document.addEventListener('visibilitychange',()=>{if(document.hidden)clear()});
function mark(){document.querySelectorAll('#pad button[data-d]').forEach(b=>b.classList.toggle('on',pad===b.dataset.d))}
document.querySelectorAll('#pad button').forEach(b=>{
  b.addEventListener('pointerdown',e=>{b.setPointerCapture(e.pointerId);pad=b.dataset.d||null;mark()});
  ['pointerup','pointercancel','lostpointercapture'].forEach(t=>b.addEventListener(t,()=>{pad=null;mark()}));});
const sp=document.getElementById('speed'),tr=document.getElementById('turn');
function cmd(){let f=0,t=0;for(const k of keys){f+=K[k][0];t+=K[k][1]}
  if(pad){const p=pad.split(',').map(Number);f+=p[0];t+=p[1]}
  return {forward:Math.sign(f),turn:Math.sign(t),speed:+sp.value,turnrate:+tr.value}}
let busy=false;
setInterval(async()=>{document.getElementById('sv').textContent=(+sp.value).toFixed(2);
  document.getElementById('tv').textContent=(+tr.value).toFixed(2);
  if(busy)return;busy=true;
  try{const r=await fetch('/cmd',{method:'POST',body:JSON.stringify(cmd())});const s=await r.json();
    const st=document.getElementById('state');st.textContent=s.status;
    st.style.background=s.status.startsWith('DRIV')?'#2e7d32':s.status.startsWith('REF')||s.error?'#b26a00':'#444';
    document.getElementById('vel').textContent=`linear ${s.linear.toFixed(2)} m/s   turn ${s.angular.toFixed(2)} rad/s   refusals ${s.refusals}`;
    document.getElementById('enc').textContent=s.left_deg==null?'encoders --':`encoders  L ${s.left_deg.toFixed(0)}°   R ${s.right_deg.toFixed(0)}°`;
    document.getElementById('err').textContent=s.error||'';
  }catch(e){document.getElementById('state').textContent='NO SERVER'}busy=false},50);
</script></body></html>"""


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

    def __init__(self, connect):
        self._connect = connect
        self._robot = None
        self._retry_at = 0.0

    def _get(self):
        if self._robot is None:
            if time.monotonic() < self._retry_at:
                raise ConnectionError("reconnecting to robot")
            self._retry_at = time.monotonic() + 1.0
            self._robot = self._connect()
        return self._robot

    def _call(self, name, *args):
        try:
            return getattr(self._get(), name)(*args)
        except (ConnectionError, OSError, TimeoutError):
            self.close()
            raise

    def arm(self): return self._call("arm")
    def stop(self): return self._call("stop")
    def command_velocity(self, *args): return self._call("command_velocity", *args)
    def read_sensors(self): return self._call("read_sensors")

    def close(self):
        robot, self._robot = self._robot, None
        if robot is not None:
            try:
                robot.close()
            except Exception:
                pass


def make_handler(teleop):
    page = PAGE.replace("MAXS", str(T.MAX_SPEED)).replace("MAXT", str(T.MAX_TURN)).encode()

    class Handler(BaseHTTPRequestHandler):
        def log_message(self, *args):
            pass

        def reply(self, code, body, kind):
            self.send_response(code)
            self.send_header("Content-Type", kind)
            self.send_header("Content-Length", str(len(body)))
            self.send_header("Cache-Control", "no-store")
            self.end_headers()
            self.wfile.write(body)

        def do_GET(self):
            if self.path == "/":
                self.reply(200, page, "text/html; charset=utf-8")
            else:
                self.reply(404, b"not found", "text/plain")

        def do_POST(self):
            if self.path != "/cmd":
                return self.reply(404, b"not found", "text/plain")
            try:
                body = json.loads(self.rfile.read(int(self.headers.get("Content-Length", 0))) or b"{}")
                forward = max(-1, min(1, int(body.get("forward") or 0)))
                turn = max(-1, min(1, int(body.get("turn") or 0)))
                speed, turnrate = body.get("speed"), body.get("turnrate")
            except (ValueError, TypeError):
                return self.reply(400, b"bad request", "text/plain")
            deadline = time.monotonic() + DEADMAN_S
            with teleop.lock:
                if isinstance(speed, (int, float)) and math.isfinite(speed):
                    teleop.speed = min(max(float(speed), 0.02), T.MAX_SPEED)
                if isinstance(turnrate, (int, float)) and math.isfinite(turnrate):
                    teleop.turn = min(max(float(turnrate), 0.1), T.MAX_TURN)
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
            }
            self.reply(200, json.dumps(state).encode(), "application/json")

    return Handler


def serve(robot, listen):
    host, port = listen.rsplit(":", 1)
    teleop = T.Teleop(robot)
    teleop.key((0, 0), True)
    worker = threading.Thread(target=teleop.loop, daemon=True)
    worker.start()
    server = ThreadingHTTPServer((host, int(port)), make_handler(teleop))
    return teleop, worker, server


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
    ap.add_argument("--listen", default="127.0.0.1:8080", help="keep on localhost unless the LAN is trusted")
    ap.add_argument("--fake", action="store_true", help="no robot, UI only")
    ap.add_argument("--selftest", action="store_true")
    args = ap.parse_args(argv)
    if args.selftest:
        return selftest()
    if args.fake:
        robot = FakeRobot()
    else:
        from openmbot.native_robot import NativeRobot
        robot = ReconnectingRobot(lambda: NativeRobot.connect_tcp(
            args.host, args.port, key=os.path.expanduser(args.key), timeout_s=3.0, allow_motion=True))
    teleop, worker, server = serve(robot, args.listen)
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
