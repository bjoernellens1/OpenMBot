"""Headless WebXR test of the teleop page with the IWER emulator (MIT, tests/web/iwer, test-only).

A Quest 3 is emulated; in immersive-vr holding the right grip and pushing the stick must send drive
commands, releasing the grip must send zero at once, and ending the session must send a stop.
"""
import json
import shutil
import sys
import threading
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(ROOT / "scripts"), str(ROOT)]
import teleop_web  # noqa: E402

IWER = ROOT / "tests/web/iwer/iwer.min.js"
CHROME = shutil.which("google-chrome") or "/usr/sbin/google-chrome"
playwright = pytest.importorskip("playwright.sync_api")
pytestmark = pytest.mark.skipif(not Path(CHROME).exists(), reason="google-chrome not installed")
SHOT = ROOT / "tests/web/xr-view.png"


def _cmds(log, since):
    return [c for c in log[since:]]


def test_quest3_grip_stick_drives_release_stops_end_session_stops(tmp_path):
    robot = teleop_web.FakeRobot()
    teleop, worker, server = teleop_web.serve(robot, "127.0.0.1:0")
    threading.Thread(target=server.serve_forever, daemon=True).start()
    url = f"http://127.0.0.1:{server.server_address[1]}/"
    log = []
    try:
        with playwright.sync_playwright() as p:
            browser = p.chromium.launch(executable_path=CHROME, args=["--use-angle=swiftshader", "--enable-unsafe-swiftshader", "--ignore-gpu-blocklist"])
            page = browser.new_page(viewport={"width": 1000, "height": 700})
            page.add_init_script(path=str(IWER))
            page.add_init_script("const d = new IWER.XRDevice(IWER.metaQuest3); d.installRuntime({ forceInstall: true }); window.__iwer = d;")
            page.on("request", lambda r: log.append(json.loads(r.post_data)) if r.url.endswith("/cmd") and r.post_data else None)
            errors = []
            page.on("pageerror", lambda e: errors.append(str(e)))
            page.goto(url)
            page.wait_for_function("window.TELE && window.TELE.sceneReady", timeout=20000)
            page.wait_for_function("!document.getElementById('xrvr').hidden", timeout=10000)
            page.evaluate("document.getElementById('xrvr').click()")
            page.wait_for_function("window.__scene.xr.active", timeout=15000)
            right = "window.__iwer.controllers.right"
            page.evaluate(f"{right}.updateButtonValue('squeeze', 1); {right}.updateAxes('thumbstick', 0, -0.9)")
            t0 = len(log)
            page.wait_for_function("window.TELE.xr && window.TELE.xr.active", timeout=10000)
            page.wait_for_timeout(600)
            driving = [c for c in _cmds(log, t0) if c["forward"] > 0.5]
            assert driving, ("no drive command", log[-3:])
            page.evaluate("window.__iwer.position.y = 1.2")   # head above the table
            page.wait_for_timeout(400)
            page.screenshot(path=str(SHOT))
            page.evaluate(f"{right}.updateButtonValue('squeeze', 0)")
            t1 = len(log)
            page.wait_for_timeout(500)
            after = _cmds(log, t1)
            assert after and after[-1]["forward"] == 0 and after[-1]["turn"] == 0, after[-3:]
            first_zero = next(i for i, c in enumerate(after) if c["forward"] == 0)
            assert first_zero <= 4, "grip release must zero the command within a few frames"
            assert all(c["forward"] == 0 for c in after[first_zero:]), "no drive after release"
            page.evaluate(f"{right}.updateButtonValue('squeeze', 1)")
            page.wait_for_timeout(400)
            t2 = len(log)
            page.evaluate("window.__scene.session().end()")
            page.wait_for_function("!window.__scene.xr.active", timeout=10000)
            page.wait_for_timeout(300)
            end = _cmds(log, t2)
            assert end and end[-1]["forward"] == 0 and end[-1]["turn"] == 0, end[-3:]
            assert page.evaluate("window.TELE.xr") is None
            assert not errors, errors
            browser.close()
    finally:
        teleop_web.shutdown(robot, teleop, worker, server)


def test_dashboard_applies_quaternion_and_visual_pickup_travel():
    robot = teleop_web.FakeRobot()
    teleop, worker, server = teleop_web.serve(robot, "127.0.0.1:0")
    threading.Thread(target=server.serve_forever, daemon=True).start()
    url = f"http://127.0.0.1:{server.server_address[1]}/"
    # Deliberately keep the legacy angles level so they cannot make this test pass.
    packet = {
        "mode": "real",
        "pose_t_us": 20_000_000,
        "pose": {"x": 0.1, "y": -0.2, "z": 1.0, "yaw": 0, "pitch": 0, "roll": 0,
                 "q": [0.0, 0.0, 1.0, 0.0], "lift_m": 0.15, "lift_x": 0.12, "lift_y": 0.05},
    }
    try:
        with playwright.sync_playwright() as p:
            browser = p.chromium.launch(executable_path=CHROME, args=["--use-angle=swiftshader", "--enable-unsafe-swiftshader"])
            page = browser.new_page(viewport={"width": 1000, "height": 700})
            page.route("**/telemetry", lambda route: route.fulfill(
                content_type="text/event-stream", body="data: " + json.dumps(packet) + "\n\n"))
            page.goto(url)
            page.wait_for_function(
                "window.__scene?.disp.hasQ === 1 && window.__scene.N.base_footprint.position.z > 0.1",
                timeout=20000,
            )
            state = page.evaluate("""() => {
              const {N, THREE} = window.__scene;
              const pose = N.base_footprint.position;
              const q = N.base_footprint.quaternion.clone().multiply(N.base_link.quaternion);
              return [pose.x, pose.y, pose.z, new THREE.Vector3(0, 0, 1).applyQuaternion(q).z];
            }""")
            assert state[:2] == pytest.approx((0.22, -0.15))
            assert 0.15 <= state[2] <= 0.25  # The flat preview excludes accumulated odometry height.
            assert state[3] == pytest.approx(-1)
            browser.close()
    finally:
        teleop_web.shutdown(robot, teleop, worker, server)
