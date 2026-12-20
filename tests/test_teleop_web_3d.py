"""Tests for the 3D teleop page: static assets, PWA, TLS, backends/modes, telemetry, sparse map, JS modules."""
import json
import math
import os
import re
import shutil
import subprocess
import sys
import threading
import time
import urllib.error
import urllib.request
from types import SimpleNamespace
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(ROOT / "scripts"), str(ROOT)]
import teleop_web  # noqa: E402
from openmbot import sparse_map, telemetry  # noqa: E402
from openmbot.frames import frames_from_urdf  # noqa: E402
from openmbot.slam_view import SlamView  # noqa: E402
from openmbot.model.mbot2_spec import FRAME  # noqa: E402
from openmbot.sim_arena import ArenaRobot, Box  # noqa: E402

SONAR_X = FRAME["sonar_link"].xyz[0]   # midpoint between the transducer faces

NODE = shutil.which("node")


def _serve(robot=None, token=None):
    robot = robot or teleop_web.FakeRobot()
    teleop, worker, server = teleop_web.serve(robot, "127.0.0.1:0", token=token)
    threading.Thread(target=server.serve_forever, daemon=True).start()
    return robot, teleop, worker, server, f"http://127.0.0.1:{server.server_address[1]}"


def _get(url):
    with urllib.request.urlopen(url) as r:
        return r.status, r.headers.get("Content-Type"), r.read()


def _post(base, path, obj):
    return json.loads(urllib.request.urlopen(urllib.request.Request(base + path, json.dumps(obj).encode())).read())


def test_park_sound_is_an_authenticated_separate_control():
    fake = teleop_web.FakeRobot()
    requests = []
    def set_sound(enabled):
        requests.append(enabled)
        return True

    fake.set_park_sound = set_sound
    robot, teleop, worker, server, base = _serve(fake, token="test-token")
    try:
        with pytest.raises(urllib.error.HTTPError) as error:
            _post(base, "/park", {"enabled": True})
        assert error.value.code == 403
        with pytest.raises(urllib.error.HTTPError) as error:
            _post(base, "/park", {"enabled": 1, "token": "test-token"})
        assert error.value.code == 400
        for enabled in (True, False):
            assert _post(base, "/park", {"enabled": enabled, "token": "test-token"}) == {"onboard": True}
        assert requests == [True, False]
        assert teleop.linear == teleop.angular == 0
    finally:
        teleop_web.shutdown(robot, teleop, worker, server)


# ---- static assets, PWA ------------------------------------------------------------------------
def test_static_assets_content_types_and_meshes_index():
    robot, teleop, worker, server, base = _serve()
    try:
        status, kind, body = _get(base + "/static/three/three.module.min.js")
        assert status == 200 and kind.startswith("text/javascript") and b"three" in body[:400].lower()
        assert _get(base + "/static/three/addons/loaders/GLTFLoader.js")[1].startswith("text/javascript")
        assert _get(base + "/static/scene.js")[1].startswith("text/javascript")
        for path in ("/static/scene.js", "/static/sensors.js", "/frames.json"):
            with urllib.request.urlopen(base + path) as response:
                assert response.headers["Cache-Control"] == "no-cache"
        assert _get(base + "/static/icons/icon-192.png")[1] == "image/png"
        assert _get(base + "/static/icons/icon-maskable-512.png")[2][:8] == b"\x89PNG\r\n\x1a\n"
        assert _get(base + "/static/icons/apple-touch-icon.png")[1] == "image/png"
        status, kind, body = _get(base + "/meshes/index.json")
        assert kind == "application/json" and isinstance(json.loads(body)["files"], list)
        for name in json.loads(body)["files"]:
            assert _get(base + "/meshes/" + name)[1] == "model/gltf-binary"
        frames = json.loads(_get(base + "/frames.json")[2])
        assert frames["root"] == "base_footprint" and any(j["child"] == "sonar_link" for j in frames["joints"])
        for bad in ("/static/../teleop_web.py", "/static/%2e%2e/teleop_web.py", "/meshes/../../README.md"):
            with pytest.raises(urllib.error.HTTPError):
                _get(base + bad)
    finally:
        teleop_web.shutdown(robot, teleop, worker, server)


def test_manifest_icons_and_service_worker():
    robot, teleop, worker, server, base = _serve()
    try:
        status, kind, body = _get(base + "/manifest.webmanifest")
        m = json.loads(body)
        assert kind == "application/manifest+json"
        assert m["name"] == "OpenMBot Drive" and m["short_name"] == "OpenMBot" and m["display"] == "standalone"
        assert m["start_url"] == "/" and m["scope"] == "/" and m["orientation"] == "any"
        assert {"any", "maskable"} <= {i["purpose"] for i in m["icons"]}
        assert {i["sizes"] for i in m["icons"]} >= {"192x192", "512x512"}
        for icon in m["icons"]:
            assert _get(base + icon["src"])[1] == "image/png"
        status, kind, sw = _get(base + "/sw.js")
        assert kind.startswith("text/javascript") and b"__VERSION__" not in sw and b"openmbot-drive-" in sw
        html = _get(base + "/")[2].decode()
        for needle in ("apple-mobile-web-app-capable", "viewport-fit=cover", 'rel="manifest"', "apple-touch-icon", "importmap"):
            assert needle in html
        assert "http://" not in html.replace("http://www.w3.org", "") and "https://" not in html
    finally:
        teleop_web.shutdown(robot, teleop, worker, server)


@pytest.mark.skipif(NODE is None, reason="node not installed")
def test_service_worker_syntax_and_excludes_live_paths(tmp_path):
    sw = (ROOT / "scripts/web_static/sw.js").read_text()
    path = tmp_path / "sw.js"
    path.write_text(sw)
    assert subprocess.run([NODE, "--check", str(path)], capture_output=True, text=True).returncode == 0
    live = re.search(r"const LIVE = \[(.*?)\]", sw).group(1)
    for endpoint in ("/cmd", "/state", "/telemetry", "/map", "/mode", "/sim", "/ws", "/api"):
        assert f"'{endpoint}'" in live
    # the fetch handler returns (no respondWith) for those paths before any cache lookup
    handler = sw[sw.index("addEventListener('fetch'"):]
    assert handler.index("LIVE.some") < handler.index("respondWith")


WEB = ROOT / "scripts/web_static"
PAGE_JS = sorted([*WEB.glob("*.js"), *(WEB / "lib").glob("*.js")])


@pytest.mark.skipif(NODE is None, reason="node not installed")
def test_page_modules_pass_node_check(tmp_path):
    for f in PAGE_JS:
        copy = tmp_path / (f.stem + ".mjs")
        copy.write_text(f.read_text())
        result = subprocess.run([NODE, "--check", str(copy)], capture_output=True, text=True)
        assert result.returncode == 0, (f, result.stderr)


def _function_body(file, name):
    src = (WEB / file).read_text()
    start = src.index(f"function {name}(")
    depth, i = 0, src.index("{", src.index(")", start))
    for j in range(i, len(src)):
        depth += {"{": 1, "}": -1}.get(src[j], 0)
        if depth == 0:
            return src[i:j + 1]
    raise AssertionError(name)


HOT_PATH = (("scene.js", "frame"), ("scene.js", "updateCamera"), ("scene.js", "adapt"), ("sensors.js", "updateSonar"),
            ("sensors.js", "updateColor"), ("sensors.js", "updatePath"), ("sensors.js", "pushTrail"), ("sensors.js", "addHit"),
            ("world.js", "wallsTick"), ("world.js", "floorTick"), ("fx.js", "planarTick"), ("xr.js", "poll"))


@pytest.mark.parametrize("file,name", HOT_PATH)
def test_hot_path_has_no_allocation_or_gpu_sync(file, name):
    """Static guard: the per-frame functions never allocate objects and never read back from the GPU."""
    body = _function_body(file, name)
    assert not re.search(r"\bnew \w+", body), f"allocation in {name}"
    assert not re.search(r"[=(,]\s*\{[^}]*:", body.replace("{ ", "{")) or name in ("poll",), f"object literal in {name}"
    for banned in ("readPixels", "getError", ".finish(", "getBufferSubData", "readRenderTargetPixels", "await "):
        assert banned not in body, f"{banned} in {name}"


def test_first_load_stays_under_budget():
    """Everything the page can load on first visit, excluding the GLBs, stays under 1.5 MB."""
    # Studio is a separate, explicitly navigated page; its optional build is not loaded by Drive.
    assert "/static/studio/assets/" not in (WEB / "index.html").read_text()
    total = sum(f.stat().st_size for f in WEB.rglob("*")
                if f.is_file() and "icons" not in f.parts and "studio" not in f.relative_to(WEB).parts)
    total += (WEB / "icons/icon-192.png").stat().st_size
    assert total <= 1_500_000, total


def test_page_js_line_budget():
    lines = sum(len(f.read_text().splitlines()) for f in PAGE_JS)
    assert lines <= 1770, lines   # includes the floor-pattern layer and onboard SLAM preview


def test_make_certificate_in_tmp_dir(tmp_path):
    if shutil.which("openssl") is None:
        pytest.importorskip("cryptography")
    cert, key = teleop_web.make_certificate(tmp_path / "tls", ["localhost", "robotpc"], ["127.0.0.1", "192.168.1.20"])
    assert cert.read_text().startswith("-----BEGIN CERTIFICATE-----")
    if os.name == "posix":
        assert key.stat().st_mode & 0o077 == 0
    if shutil.which("openssl"):
        text = subprocess.run(["openssl", "x509", "-in", str(cert), "-noout", "-text"], capture_output=True, text=True).stdout
        assert "192.168.1.20" in text and "robotpc" in text
    again = teleop_web.make_certificate(tmp_path / "tls", ["localhost", "robotpc"], ["127.0.0.1", "192.168.1.20"])
    assert again == (cert, key)
    context = __import__("ssl").SSLContext(__import__("ssl").PROTOCOL_TLS_SERVER)
    context.load_cert_chain(cert, key)


# ---- backends and modes ------------------------------------------------------------------------
class _Stub:
    def __init__(self, fail_connect=False):
        self.calls, self.fail_connect, self.closed = [], fail_connect, False

    def arm(self): self.calls.append("arm")

    def stop(self): self.calls.append("stop")

    def command_velocity(self, *a):
        if self.fail_connect:
            raise ConnectionError("no robot")
        self.calls.append(("cmd", a))

    def read_sensors(self):
        if self.fail_connect:
            raise ConnectionError("no robot")
        return None

    def close(self): self.closed = True

    def telemetry(self): return {}


def test_mode_switch_stops_old_backend_and_routes_only_to_active():
    sim, real = _Stub(), _Stub()
    robot = teleop_web.ModeRobot(sim, real, "sim")
    robot.command_velocity(0.1, 0.0, 0.3)
    robot.set_mode("real")
    assert sim.calls[-1] == "stop" and real.calls == []
    robot.command_velocity(0.2, 0.0, 0.3)
    assert real.calls == [("cmd", (0.2, 0.0, 0.3))] and sim.calls.count("stop") == 1
    robot.set_mode("sim")
    assert real.calls[-1] == "stop" and real.closed  # leaving real stops it and frees the Link slot
    with pytest.raises(ValueError):
        robot.set_mode("bogus")


def test_real_mode_never_falls_back_to_sim():
    sim, real = _Stub(), _Stub(fail_connect=True)
    robot = teleop_web.ModeRobot(sim, real, "real")
    with pytest.raises(ConnectionError):
        robot.command_velocity(0.1, 0, 0.3)
    with pytest.raises(ConnectionError):
        robot.read_sensors()
    assert sim.calls == []


def test_robot_address_switch_releases_old_session_and_rejects_stale_input(monkeypatch):
    monkeypatch.setattr(teleop_web, "MODE_HOLD_S", 0)
    old = _Stub()
    old.address = "192.0.2.10"
    new = _Stub()
    destinations = []

    def factory(address):
        destinations.append(address)
        new.address = address
        return new

    robot = teleop_web.ModeRobot(_Stub(), old, "real", real_factory=factory)
    robot, teleop, worker, server, base = _serve(robot, token="test-token")
    try:
        def control(path, **body):
            return _post(base, path, dict(body, token="test-token"))

        assert control("/cmd", forward=0)["robot_address"] == "192.0.2.10"
        with pytest.raises(urllib.error.HTTPError) as error:
            _post(base, "/robot/address", {"address": "192.0.2.11"})
        assert error.value.code == 403
        for invalid in ("http://192.0.2.11", "127.0.0.1", "224.0.0.1", "0.0.0.0"):
            with pytest.raises(urllib.error.HTTPError) as error:
                control("/robot/address", address=invalid)
            assert error.value.code == 400
        assert not destinations and not old.closed
        response = control("/robot/address", address=" 192.0.2.11 ")
        assert response["mode"] == "real" and response["robot_address"] == "192.0.2.11"
        assert old.closed and "stop" in old.calls and destinations == ["192.0.2.11"]
        generation = response["robot_generation"]
        for stale in (0, True, str(generation)):
            control("/cmd", forward=1, robot_generation=stale)
            assert teleop.target(time.monotonic()) == (0, 0)
        control("/cmd", forward=1, robot_generation=generation)
        assert teleop.target(time.monotonic()) == (0, 0)  # current address still requires a neutral input
        control("/cmd", forward=0, robot_generation=generation)
        control("/cmd", forward=1, robot_generation=generation)
        assert teleop.target(time.monotonic())[0] > 0
    finally:
        teleop_web.shutdown(robot, teleop, worker, server)


def test_http_mode_switch_resets_deadman_and_holds_commands():
    sim = teleop_web.SimBackend()
    real = _Stub()
    robot = teleop_web.ModeRobot(sim, real, "sim")
    diag = teleop_web.ModeDiagnostics(robot, teleop_web.SimDiagnostics(sim), teleop_web.LinkDiagnostics(None))
    teleop, worker, server = teleop_web.serve(robot, "127.0.0.1:0", diagnostics=diag)
    threading.Thread(target=server.serve_forever, daemon=True).start()
    base = f"http://127.0.0.1:{server.server_address[1]}"
    try:
        assert _post(base, "/cmd", {"forward": 1, "speed": 0.2})["mode"] == "sim"
        assert _post(base, "/mode", {"mode": "real"}) == {"mode": "real"}
        assert teleop.analog is None
        state = _post(base, "/cmd", {"forward": 1, "speed": 0.2})   # a held stick right after the switch
        assert state["mode"] == "real" and teleop.analog[0] == 0.0 and teleop.analog[1] == 0.0
        assert ("cmd", (0.2, 0.0, 0.3)) not in real.calls
        with pytest.raises(urllib.error.HTTPError):
            _post(base, "/mode", {"mode": "nope"})
        assert _post(base, "/mode", {"mode": "sim"}) == {"mode": "sim"}
        assert _post(base, "/sim/reset", {}) == {"mode": "sim"}
    finally:
        teleop_web.shutdown(robot, teleop, worker, server)


def test_sim_needs_no_network_and_sonar_raycast_hits_wall():
    arena = ArenaRobot(boxes=(), sonar_noise=False)
    assert arena.sonar_range() == pytest.approx(2.0 - SONAR_X, abs=1e-9)  # +x wall at 2.0, sonar_link ahead
    boxed = ArenaRobot(boxes=(Box(1.0, 0.0, 0.1, 0.5),), sonar_noise=False)
    assert boxed.sonar_range() == pytest.approx(0.9 - SONAR_X, abs=1e-9)
    boxed.command_velocity(0.5, 0.0, 5.0)
    boxed.advance(5.0)
    assert boxed.pose[0] < 0.9 - 0.08 + 1e-6  # stopped by the box, never inside it
    assert Box(0, 0, 0.1, 0.1).ray_distance(-1, 0, 1, 0) == pytest.approx(0.9)
    assert Box(0, 0, 0.1, 0.1).ray_distance(-1, 0, -1, 0) == math.inf


def test_telemetry_key_parity_between_backends():
    payloads = {}
    for mode, real_stub in (("sim", None), ("real", _FakeSampleBackend())):
        sim = teleop_web.SimBackend()
        robot = teleop_web.ModeRobot(sim, real_stub or _Stub(), mode)
        diag = teleop_web.ModeDiagnostics(robot, teleop_web.SimDiagnostics(sim), teleop_web.LinkDiagnostics(None))
        teleop = teleop_web.AnalogTeleop(robot, diag)
        hub = teleop_web.TelemetryHub(teleop)
        teleop.sample = robot.read_sensors()
        assert hub.step()
        payloads[mode] = json.loads(hub.payload)
    assert set(payloads["sim"]) == set(payloads["real"]) >= set(telemetry.TELEMETRY_KEYS) - {"map"}
    assert payloads["real"]["roll"] is None and payloads["real"]["colors"] is None   # not on the Link
    assert payloads["real"]["pose_source"] == "wheel-odometry" and payloads["sim"]["pose_source"] == "simulator"
    assert set(payloads["sim"]["wheel"]) == set(payloads["real"]["wheel"])


class _FakeSampleBackend(_Stub):
    def read_sensors(self):
        from openmbot.sensors import SensorSample
        return SensorSample(1.0, 1.0, 300.0, 12.0, "host_receipt", device_time_us=5_000_000, range_device_time_us=5_000_000)


def _slam_state(**fields):
    return {"map_generation": 1, "time_us": 10_020_000, "pose_time_us": 10_020_000, "frame_id": 1,
            "x": 1.0, "y": 0.0, "yaw": 0.0, "pose_valid": True, "walls": 1, "enabled": True,
            "sweep_active": False, "sweep_wanted": False, "sweep_auto_ended": False,
            "sweeps": 1, "ring_drops": 0, "bracket_rejects": 0, **fields}


def test_slam_view_requires_device_time_bracket_and_clears_old_generation():
    view = SlamView()
    wall = SimpleNamespace(x0=1.0, y0=0.0, x1=2.0, y1=0.0)
    complete = SimpleNamespace(map_generation=1, cycle=1, time_us=10_000_000, rows=(wall,))
    state = _slam_state()
    view.add_pose(10_000_000, 1.9, 3.0, math.pi / 2)
    view.update(state, complete, 1.0)
    assert view.overlay is None  # nearest sample alone cannot establish the transform
    view.add_pose(10_040_000, 2.1, 3.0, math.pi / 2)
    view.add_pose(10_500_000, 2.5, 3.0, math.pi / 2)  # late telemetry can still use the earlier bracket
    view.update(state, complete, 1.5)
    assert view.overlay["transform"] == pytest.approx((2, 2, math.pi / 2))
    assert view.overlay["rows"] == [(1, 0, 2, 0)]
    displayed = view.overlay
    complete.cycle += 1
    view.update(state, complete, 1.5)
    assert view.overlay is displayed  # repeated wall transmission does not rebuild the overlay
    view.update(_slam_state(y=0.5), complete, 1.5)  # correction at an already matched pose stamp
    assert view.overlay["transform"] == pytest.approx((2.5, 2, math.pi / 2))
    view.update(state, complete, 4.01)
    assert view.overlay is None
    view.update(_slam_state(map_generation=2, time_us=11_000_000), complete, 4.02)
    assert view.overlay is None
    view.add_pose(900_000, 0, 0, 0)  # device reboot, with the old wall cycle still cached
    view.update(state, complete, 4.03)
    assert view.overlay is None


def test_slam_http_control_checks_token_lease_and_generation():
    class Peer(_Stub):
        def slam_peer(self):
            return self

        def slam_snapshot(self):
            return _slam_state(), None

        def slam_control(self, action, generation):
            self.calls.append((action, generation))
            return {"accepted": True, "duplicate": False, "result": 0, "reason": 0}

    peer = Peer()
    fake = teleop_web.ModeRobot(teleop_web.SimBackend(), peer, "real")
    robot, teleop, worker, server, base = _serve(fake, token="test-token")
    active = "1" * 32
    body = {"action": 4, "map_generation": 1, "robot_generation": 0, "token": "test-token", "client_id": active}
    try:
        for fields, expected in (({"token": ""}, 403), ({}, 409), ({"action": True}, 400)):
            with pytest.raises(urllib.error.HTTPError) as error:
                _post(base, "/api/slam", body | fields)
            assert error.value.code == expected
        assert _post(base, "/cmd", {"client_id": active, "token": "test-token"})["control_active"]
        for fields in ({"client_id": "2" * 32}, {"robot_generation": 1}, {"map_generation": 2}):
            with pytest.raises(urllib.error.HTTPError) as error:
                _post(base, "/api/slam", body | fields)
            assert error.value.code == 409
        assert _post(base, "/api/slam", body)["accepted"]
        assert (4, 1) in peer.calls
        assert teleop.linear == teleop.angular == 0
    finally:
        teleop_web.shutdown(robot, teleop, worker, server)


def test_slam_browser_replays_walls_for_late_join_and_clears_on_reset():
    playwright = pytest.importorskip("playwright.sync_api")
    chrome = shutil.which("google-chrome")
    if chrome is None:
        pytest.skip("google-chrome is needed for the WebGL regression")

    complete = SimpleNamespace(map_generation=1, cycle=1, time_us=5_000_000,
                               rows=(SimpleNamespace(x0=1, y0=0, x1=2, y1=0),))

    class Peer(_FakeSampleBackend):
        walls = complete
        sweep_active = False
        start = time.monotonic()

        def slam_peer(self):
            return self

        def slam_snapshot(self):
            generation = self.walls.map_generation
            stamp = 5_000_000 + int((time.monotonic() - self.start) * 1e6)
            return _slam_state(map_generation=generation, time_us=stamp, pose_time_us=5_000_000,
                               walls=len(self.walls.rows), sweep_active=self.sweep_active,
                               sweep_auto_ended=not self.sweep_active), self.walls

        def telemetry(self):
            return {"pose_source": "device-estimate", "pose_t_us": 5_000_000,
                    "pose": {"x": 1, "y": 0, "yaw": 0, "z": 0, "pitch": 0, "roll": 0, "q": (1, 0, 0, 0)}}

        def slam_control(self, action, generation):
            assert action in (3, 4, 5) and generation == self.walls.map_generation
            self.calls.append(action)
            if action == 3:
                self.walls = SimpleNamespace(map_generation=generation + 1, cycle=1, time_us=5_100_000, rows=())
            return {"accepted": True, "duplicate": False, "result": 0, "reason": 0}

    peer = Peer()
    fake = teleop_web.ModeRobot(teleop_web.SimBackend(), peer, "real")
    robot, teleop, worker, server, base = _serve(fake)
    try:
        deadline = time.monotonic() + 2
        while server.hub.device_slam.overlay is None and time.monotonic() < deadline:
            time.sleep(0.01)
        assert server.hub.device_slam.overlay is not None  # dashboard opens after this wall cycle
        with playwright.sync_playwright() as runtime:
            browser = runtime.chromium.launch(executable_path=chrome, args=[
                "--use-angle=swiftshader", "--enable-unsafe-swiftshader",
            ])
            page = browser.new_page(viewport={"width": 1000, "height": 700})
            page.goto(base)
            page.wait_for_function("""() => {
                const w = window.__scene?.scene.getObjectByName('onboard-slam-walls');
                return w?.visible && w.geometry.attributes.position.count === 2;
            }""")
            if page.locator("#drawerbtn").is_visible():
                page.locator("#drawerbtn").click()
            page.locator("#slam-sweep").click(timeout=5000)
            playwright.expect(page.locator("#slam-request")).to_have_text("Accepted by robot. Waiting for state…")
            assert [action for action in peer.calls if action in (4, 5)] == [5, 4]
            peer.sweep_active = True
            playwright.expect(page.locator("#slam-sweep")).to_have_text("End sweep")
            page.locator("#slam-reset").click(timeout=5000)
            playwright.expect(page.locator("#slam-request")).to_have_text("Applied by robot")
            page.wait_for_function("""() =>
                !window.__scene.scene.getObjectByName('onboard-slam-walls').visible
            """)
            assert teleop.linear == teleop.angular == 0
            browser.close()
    finally:
        teleop_web.shutdown(robot, teleop, worker, server)


def test_real_echo_uses_bracketed_device_time_and_ignores_saturated_sonar():
    from types import SimpleNamespace

    hub = teleop_web.TelemetryHub(SimpleNamespace(diagnostics=None))
    samples = []
    map_samples = []
    hub.slam = SimpleNamespace(submit=lambda *sample: samples.append(sample))
    hub._map_sample = lambda *sample: map_samples.append(sample)
    hub.track.add(2.0, 0.0, 1.0, 0.0)
    hub.track.add(2.2, 0.4, 1.0, 0.2)
    hub._real_echo(2_100_000, 0.8, 0.79, "host-odometry+imu")
    hub._real_echo(2_100_000, 0.8, 0.79, "host-odometry+imu")
    hub._real_echo(2_200_000, 3.0, 2.95, "device-estimate")
    hub._real_echo(2_201_000, 0.8, 0.79, "device-estimate")
    hub._real_echo(2_180_000, 0.8, 0.79, "wheel-odometry")
    hub.track.add(3.0, 1.0, 1.0, 0.3)
    hub._real_echo(2_990_000, 0.8, 0.79, "device-estimate")
    assert len(samples) == 1 and len(map_samples) == 2
    stamp, pose, echo = samples[0]
    assert stamp == 2_100_000 and echo == 0.79
    assert pose == pytest.approx((0.2, 1.0, 0.1))
    assert map_samples[0] == pytest.approx((2.1, *pose, echo))


def test_6d_sonar_uses_interpolated_pose_and_rejects_floor_echo_for_map_and_slam():
    from types import SimpleNamespace

    hub = teleop_web.TelemetryHub(SimpleNamespace(diagnostics=None), sonar_offset=(0.10, 0.0))
    samples, map_samples = [], []
    hub.slam = SimpleNamespace(submit=lambda *sample: samples.append(sample))
    hub._map_sample = lambda *sample: map_samples.append(sample)
    hub.track.add(2.0, 0.0, 0.0, 0.0, 0.05, 0.0, -0.3)
    hub.track.add(2.2, 0.4, 0.0, 0.0, 0.05, 0.0, -0.1)
    hub._real_echo(2_100_000, 0.8, 0.8, "device-estimate")
    hub.track.add(2.4, 0.4, 0.0, 0.0, 0.0, 0.0, 0.3)
    hub._real_echo(2_400_000, 0.8, 0.8, "device-estimate")
    assert len(samples) == len(map_samples) == 1
    stamp, pose, distance, offset = samples[0]
    assert stamp == 2_100_000 and pose == pytest.approx((0.2, 0.0, 0.0))
    assert distance == pytest.approx(0.8 * math.cos(0.2))
    assert offset[0] == pytest.approx(0.10 * math.cos(0.2) - teleop_web.SONAR_LINK_Z * math.sin(0.2))
    assert map_samples[0] == (2.1, *pose, distance, offset)


def test_real_floor_records_the_baseline_and_bracketed_changes():
    hub = teleop_web.TelemetryHub(SimpleNamespace(diagnostics=None))
    for stamp, x in ((2.0, 0.0), (2.1, 0.1)):
        hub.track.add(stamp, x, 1.0, math.pi / 2)
    hub._real_floor(1990, 4, [0, 0, 0, 0], None)  # too early to locate
    hub._real_floor(2000, 4, [0, 0, 0, 0], None)  # initial baseline
    hub._real_floor(2050, 4, [6, 0, 0, 0], None)
    hub._real_floor(2080, 4, [6, 0, 0, 0], None)  # reissued with new packet timestamp
    hub._real_floor(2090, 5, [3, 3, 3, 3], None)  # illumination changed
    hub._real_floor(2095, 5, None, None)  # unavailable, including off the ground
    hub._real_floor(2100, 5, [0, 0, 0, 0], None)  # new baseline
    hub._real_floor(2200, 5, [0, 0, 6, 6], None)  # needs a future pose
    rows = hub.floor.snapshot()["samples"]
    assert [row["t_us"] for row in rows] == [2_000_000, 2_050_000, 2_100_000]
    assert rows[0]["codes"] == (0, 0, 0, 0)
    change = rows[1]
    assert change["codes"] == (6, 0, 0, 0) and change["rgb"] is None
    assert change["light"] == 4
    assert [x for x, _ in change["xy"]] == pytest.approx((0.0725, 0.0575, 0.0425, 0.0275))
    expected_spot_y = [round(1.0 + FRAME[f"quad_spot_{i}"].xyz[0], 4) for i in range(4)]
    assert [y for _, y in change["xy"]] == pytest.approx(expected_spot_y)
    hub.track.add(2.22, 0.22, 1.0, math.pi / 2)
    hub._real_floor(2210, 5, [0, 0, 6, 6], None)
    assert [row["t_us"] for row in hub.floor.snapshot()["samples"]] == [2_000_000, 2_050_000, 2_100_000, 2_200_000]


def test_floor_pattern_snapshot_records_sim_array_and_clears():
    clock = [0.0]
    arena = ArenaRobot(boxes=(), clock=lambda: clock[0])
    arena._x, arena._y, arena._yaw = 0.0, -1.13, math.pi / 2
    sim = teleop_web.SimBackend()
    sim.arena = arena
    hub = teleop_web.TelemetryHub(SimpleNamespace(diagnostics=None))
    for _ in range(10):
        sim.command_velocity(0.20, 0, 0.12)
        clock[0] += 0.101
        hub._map_events(sim)
    snapshot = hub.floor.snapshot()
    rows = snapshot["samples"]
    assert len(rows) > 4
    assert any((230, 57, 70) in row["rgb"] for row in rows)  # red stripe on the simulator floor
    assert all(len(row["xy"]) == len(row["rgb"]) == 4 and row["codes"] is None for row in rows)
    assert hub.floor.snapshot(snapshot["rev"], snapshot["epoch"])["samples"] == []
    hub.clear_map()
    after_clear = hub.floor.snapshot(snapshot["rev"], snapshot["epoch"])
    assert after_clear["epoch"] != snapshot["epoch"] and after_clear["samples"] == []


# ---- telemetry maths ---------------------------------------------------------------------------
def test_tilt_and_range_mapping_and_odometry():
    assert telemetry.tilt_from_accel(0, 0, 1) == (0.0, 0.0)
    roll, pitch = telemetry.tilt_from_accel(0.0, math.sin(0.3), math.cos(0.3))
    assert roll == pytest.approx(0.3) and pitch == pytest.approx(0.0)
    roll, pitch = telemetry.tilt_from_accel(-math.sin(0.2), 0.0, math.cos(0.2))
    assert pitch == pytest.approx(0.2)                       # pitch = atan2(-ax, hypot(ay, az))
    flt = telemetry.TiltFilter(alpha=0.5)
    assert flt.update(0.2, 0.0) == (0.2, 0.0) and flt.update(0.0, 0.0)[0] == pytest.approx(0.1)
    assert telemetry.range_to_m(300.0) is None and telemetry.range_to_m(None) is None
    assert telemetry.range_to_m(0.5) == 0.5 and telemetry.range_to_m(float("nan")) is None
    odom = telemetry.WheelOdometry(0.05, 0.1)
    odom.update(0.0, 0.0, 0.0)
    x, y, yaw = odom.update(2.0, 2.0, 1.0)                    # both wheels 2 rad * 0.05 m
    assert (x, y, yaw) == pytest.approx((0.1, 0.0, 0.0))


# ---- sparse map --------------------------------------------------------------------------------
def test_tsdf_converges_to_wall_zero_crossing_and_noecho_never_occupies():
    m = sparse_map.SparseMap()
    for _ in range(15):
        m.integrate(0.0, 0.0, 0.0, 0.5)                       # wall at x = 0.5
    cells = [(x / 100.0, m.sample(x / 100.0, 0.0)) for x in range(40, 61)]
    cross = [x for (x, (occ, sdf, w)), (_, (_, nsdf, _)) in zip(cells, cells[1:]) if sdf is not None and nsdf is not None and sdf >= 0 > nsdf]
    assert cross and abs(cross[0] - 0.5) <= 0.04 + 1e-9
    free = sparse_map.SparseMap()
    for _ in range(30):
        free.integrate(0.0, 0.0, 0.3, None)
    assert all(b[0][i] <= 0 for b in free.blocks.values() for i in range(256))
    assert sum(1 for b in free.blocks.values() for w in b[2] if w) > 0


def test_sparse_blocks_allocated_on_demand_and_diff_roundtrip():
    m = sparse_map.SparseMap()
    m.integrate(25.0, -40.0, 1.0, 0.3)                         # far from any "initial extent"
    assert m.blocks and all(abs(k[0]) > 10 and abs(k[1]) > 10 for k in m.blocks)
    diff = m.take_diff()
    assert diff and not m.take_diff()                          # change-only: second call is empty
    key, sdf, w, occ = sparse_map.decode_block(diff[0])
    block = m.blocks[key]
    assert sdf == list(block[1]) and w == list(block[2]) and occ == list(block[0])
    with pytest.raises(ValueError):
        sparse_map.decode_block({"b": [0, 0], "d": "AAAA"})


# ---- JS module tests ---------------------------------------------------------------------------
@pytest.mark.skipif(NODE is None, reason="node not installed")
def test_spec_frames_match_urdf_and_sonar_link_is_transducer_midpoint():
    import dashboard
    from openmbot.frames import frames_from_spec
    spec_f, urdf_f = frames_from_spec(), frames_from_urdf(dashboard.load_robot_description())
    by = {j["child"]: j for j in urdf_f["joints"]}
    assert {j["child"] for j in spec_f["joints"]} == set(by) and spec_f["root"] == urdf_f["root"]
    for j in spec_f["joints"]:
        assert j["xyz"] == pytest.approx(by[j["child"]]["xyz"], abs=1e-6) and j["parent"] == by[j["child"]]["parent"]
    for name in ("quad_color_link", "quad_spot_0", "cyberpi_screen", "cyberpi_led_4", "sonar_eye_7", "cyberpi_speaker"):
        assert name in by
    left, right, link = (FRAME[n].xyz for n in ("sonar_left", "sonar_right", "sonar_link"))
    assert link == pytest.approx([(a + b) / 2 for a, b in zip(left, right)], abs=1e-9)


@pytest.mark.skipif(NODE is None, reason="node not installed")
def test_js_modules_match_python(tmp_path):
    import dashboard
    frames = frames_from_urdf(dashboard.load_robot_description())
    tree = {j["child"]: j for j in frames["joints"]}

    def compose(link, x, y, yaw):  # independent Python composition for level poses (rpy = 0 in the URDF)
        pos, chain, name = [0.0, 0.0, 0.0], [], link
        while name in tree:
            chain.append(tree[name]); name = tree[name]["parent"]
        assert all(j["rpy"] == [0.0, 0.0, 0.0] for j in chain[1:])   # a frame's own rpy (spots look down) does not move its origin
        for j in chain:
            pos = [a + b for a, b in zip(pos, j["xyz"])]
        c, s = math.cos(yaw), math.sin(yaw)
        return [x + c * pos[0] - s * pos[1], y + s * pos[0] + c * pos[1], pos[2]]

    cases = []
    for link in ("sonar_link", "left_wheel", "right_wheel", "quad_spot_0", "caster_link"):
        for pose in ({"x": 0.0, "y": 0.0, "yaw": 0.0}, {"x": 1.0, "y": -2.0, "yaw": 0.7}):
            cases.append({"link": link, "name": "pose", "pose": pose, "roll": 0, "pitch": 0, "wheel": None,
                          "expect": compose(link, pose["x"], pose["y"], pose["yaw"])})
    m = sparse_map.SparseMap()
    for _ in range(6):
        m.integrate(0.0, 0.0, 0.0, 0.4)
    enc = m.encode_block(sorted(m.blocks)[0])
    key, sdf, w, occ = sparse_map.decode_block(enc)
    fixture = tmp_path / "fx.json"
    sonar = compose("sonar_link", 1.0, 0.0, math.pi / 2)
    sonar[1] += 0.5
    fixture.write_text(json.dumps({"frames": frames, "cases": cases, "sonar_hit": sonar,
                                   "block": {**enc, "sdf": sdf, "w": w, "occ": occ}}))
    result = subprocess.run([NODE, str(ROOT / "tests/js/lib.test.mjs"), str(fixture)], capture_output=True, text=True, cwd=ROOT)
    assert result.returncode == 0, result.stdout + result.stderr
    assert "js ok" in result.stdout


def test_real_sonar_renders_an_open_forward_beam_and_finite_eyes():
    playwright = pytest.importorskip("playwright.sync_api")
    chrome = shutil.which("google-chrome")
    if chrome is None:
        pytest.skip("google-chrome is needed for the WebGL regression")
    robot, teleop, worker, server, base = _serve()
    try:
        with playwright.sync_playwright() as runtime:
            browser = runtime.chromium.launch(executable_path=chrome, args=[
                "--use-angle=swiftshader", "--enable-unsafe-swiftshader",
            ])
            page = browser.new_page(viewport={"width": 1000, "height": 700})
            page.add_init_script("""
                window.EventSource = class TestStream {
                    constructor() {
                        window.testSample = (data) => this.onmessage({data: JSON.stringify(data)});
                    }
                };
            """)
            errors = []
            page.on("pageerror", lambda exc: errors.append(str(exc)))
            page.goto(base)
            try:
                page.wait_for_function("() => !!window.__scene && !!window.testSample", timeout=8000)
            except playwright.TimeoutError:
                pytest.fail(f"WebGL scene did not start: {errors}")
            page.evaluate("""
                () => {
                    window.__scene.setLevel(5);
                    window.testSample({
                        mode: 'real', range_m: 0.6, t_dev_us: 10000,
                        pose: {x: 0, y: 0, yaw: 0},
                        eyes: [0, 20, 40, 60, 80, 90, 100, 0],
                    });
                }
            """)
            page.wait_for_function("""
                () => {
                    const rim = window.__scene.N.sonar_link.children.flatMap(n => n.children).find(n => n.isLineLoop);
                    return rim.visible && Math.abs(rim.scale.x - 0.6) < 0.01;
                }
            """, timeout=12000)
            data = page.evaluate("""
                () => {
                    const { N } = window.__scene;
                    const cone = N.sonar_link.children.flatMap(n => n.children)
                        .find(n => n.geometry?.type === 'ConeGeometry');
                    const geometry = cone.geometry, points = geometry.attributes.position;
                    let near = 0, far = 0, min = Infinity, max = -Infinity;
                    for (let i = 0; i < points.count; i++) {
                        const x = points.getX(i), r = Math.hypot(points.getY(i), points.getZ(i));
                        min = Math.min(min, x); max = Math.max(max, x);
                        if (Math.abs(x) < 1e-6) near = Math.max(near, r);
                        if (Math.abs(x - 1) < 1e-6) far = Math.max(far, r);
                    }
                    const eyes = Array.from({length: 8}, (_, i) =>
                        N['sonar_eye_' + i].children[0].material.color.toArray());
                    return { min, max, near, far, open: geometry.parameters.openEnded, eyes };
                }
            """)
            assert data["min"] == pytest.approx(0)
            assert data["max"] == pytest.approx(1)
            assert data["near"] == pytest.approx(0)
            assert data["far"] == pytest.approx(math.tan(math.radians(15)))
            assert data["open"]
            assert all(math.isfinite(channel) for eye in data["eyes"] for channel in eye)
            assert data["eyes"][0] == data["eyes"][-1]
            assert data["eyes"][6][2] > data["eyes"][1][2] > data["eyes"][0][2]
            browser.close()
    finally:
        teleop_web.shutdown(robot, teleop, worker, server)


# ---- robot LED / display mirror ----------------------------------------------------------------
def test_mirror_led_frame_png_and_change_only():
    from openmbot.robot_mirror import Mirror, png_bytes
    mirror = Mirror()
    st = {"ip": "sim", "tcp_open": True, "battery": 80}
    led, version = mirror.step(st, 10.0)
    assert led == list(mirror.module.led_frame(st, None, 10_000)) and version == 1   # LED 3 cyan
    canvas = mirror.module.Canvas()
    mirror.module.render(canvas, st)
    assert mirror.png == png_bytes(canvas.buffer)                                    # byte-identical to render()
    assert mirror.step(st, 10.1) == (None, 1)                                        # unchanged: nothing sent
    led, version = mirror.step({**st, "driving": True, "owner": 3}, 10.4)
    assert led is not None and version == 2


def test_hub_publishes_led_and_screen_without_new_samples():
    sim = teleop_web.SimBackend()
    robot = teleop_web.ModeRobot(sim, _Stub(), "sim")
    diag = teleop_web.ModeDiagnostics(robot, teleop_web.SimDiagnostics(sim), teleop_web.LinkDiagnostics(None))
    hub = teleop_web.TelemetryHub(teleop_web.AnalogTeleop(robot, diag))
    assert hub.step() and json.loads(hub.payload)["led"] is not None
    seq = hub.seq
    assert hub.step() is False or hub.seq >= seq     # idle: only breathing-LED changes publish
