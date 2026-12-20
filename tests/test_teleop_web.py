"""Tests for scripts/teleop_web.py: ReconnectingRobot backoff and the /cmd HTTP endpoint."""
import json
import sys
import threading
import time
import urllib.error
import urllib.request
from pathlib import Path

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "scripts"))
import teleop_web  # noqa: E402


class _BadRobot:
    """A robot whose read_sensors() always fails with a dropped session."""

    def arm(self):
        pass

    def stop(self):
        pass

    def command_velocity(self, linear, angular, duration):
        pass

    def read_sensors(self):
        raise ConnectionError("session dropped")

    def close(self):
        pass


class _GoodRobot:
    def arm(self):
        pass

    def stop(self):
        pass

    def command_velocity(self, linear, angular, duration):
        pass

    def read_sensors(self):
        return "ok"

    def close(self):
        pass


def test_reconnecting_robot_reports_into_diagnostics(monkeypatch):
    made = iter([_BadRobot(), _GoodRobot()])
    diag = teleop_web.LinkDiagnostics(None, clock=time.monotonic)
    rr = teleop_web.ReconnectingRobot(lambda: next(made), diagnostics=diag)

    # Failed session: the error lands in the diagnostics as "reconnecting".
    with pytest.raises(ConnectionError):
        rr.read_sensors()
    snap = diag.snapshot()
    assert snap["state"] == "reconnecting" and "session dropped" in snap["last_error"]

    # After the backoff a fresh robot connects: state connected, one reconnect.
    real_monotonic = time.monotonic
    monkeypatch.setattr(teleop_web.time, "monotonic", lambda: real_monotonic() + 2.0)
    assert rr.read_sensors() is not None
    snap = diag.snapshot()
    assert snap["state"] == "connected" and snap["reconnects"] == 1


def test_reconnecting_robot_backs_off_and_reconnects(monkeypatch):
    made = []
    robots = iter([_BadRobot(), _GoodRobot()])

    def connect():
        robot = next(robots)
        made.append(robot)
        return robot

    rr = teleop_web.ReconnectingRobot(connect)

    # First call connects and surfaces the robot's ConnectionError.
    with pytest.raises(ConnectionError, match="session dropped"):
        rr.read_sensors()
    assert len(made) == 1

    # Within 1.0 s of the failure, calls fail fast with "reconnecting..." and never re-connect.
    with pytest.raises(ConnectionError, match="reconnecting"):
        rr.read_sensors()
    assert len(made) == 1

    # After > 1.0 s the next call connects a fresh robot and succeeds.
    real_monotonic = time.monotonic
    monkeypatch.setattr(teleop_web.time, "monotonic", lambda: real_monotonic() + 2.0)
    assert rr.read_sensors() == "ok"
    assert len(made) == 2
    assert made[1] is not made[0]


def _serve(token=None):
    robot = teleop_web.FakeRobot()
    teleop, worker, server = teleop_web.serve(robot, "127.0.0.1:0", token=token)
    threading.Thread(target=server.serve_forever, daemon=True).start()
    return robot, teleop, worker, server, f"http://127.0.0.1:{server.server_address[1]}"


def _post(base, obj, headers=None):
    request = urllib.request.Request(base + "/cmd", json.dumps(obj).encode(), headers or {})
    return json.loads(urllib.request.urlopen(request).read())


def test_cmd_analog_clamped_and_stored():
    robot, teleop, worker, server, base = _serve()
    try:
        _post(base, {"forward": 0.5, "turn": -0.25})
        forward, turn, deadline = teleop.analog
        assert forward == pytest.approx(0.5) and turn == pytest.approx(-0.25)
        assert deadline > time.monotonic()

        # Values outside [-1, 1] are clamped.
        _post(base, {"forward": 7, "turn": -9})
        assert teleop.analog[0] == pytest.approx(1.0)
        assert teleop.analog[1] == pytest.approx(-1.0)

        # Non-finite values become 0 (the JSON parser accepts NaN/Infinity literals).
        _post(base, {"forward": float("nan"), "turn": float("inf")})
        assert teleop.analog[0] == 0.0 and teleop.analog[1] == 0.0

        # Keyboard-style ints still work and land in the held set as before.
        _post(base, {"forward": 1, "turn": -1})
        assert teleop.analog[0] == 1.0 and teleop.analog[1] == -1.0
        assert (1, 0) in teleop.held and (0, -1) in teleop.held
    finally:
        teleop_web.shutdown(robot, teleop, worker, server)


def test_analog_target_scaling_and_fallback():
    robot = teleop_web.FakeRobot()
    teleop = teleop_web.AnalogTeleop(robot)
    teleop.key((0, 0), True)
    now = time.monotonic()
    assert teleop.target(now) == (0.0, 0.0)  # no analog, nothing held -> stop

    teleop.analog = (0.5, -1.0, now + 5.0)
    linear, angular = teleop.target(now)
    assert linear == pytest.approx(0.5 * teleop.speed)
    assert angular == pytest.approx(-1.0 * teleop.turn)

    # After the deadline the analog override is ignored (held-key fallback -> nothing -> stop).
    teleop.analog = (0.5, -1.0, now - 1.0)
    assert teleop.target(now + 5.0) == (0.0, 0.0)

    teleop.halt()
    assert teleop.analog is None


def test_analog_scales_velocity_through_server():
    robot, teleop, worker, server, base = _serve()
    try:
        deadline = time.monotonic() + 0.6
        state = None
        while time.monotonic() < deadline:  # resend every 50 ms like the page does
            state = _post(base, {"forward": 0.5, "speed": 0.1})
            time.sleep(0.05)
        assert state["status"] == "DRIVING", state
        assert 0.0 < state["linear"] <= 0.5 * 0.1 + 0.01, state
    finally:
        teleop_web.shutdown(robot, teleop, worker, server)


def test_analog_deadman_expiry():
    robot, teleop, worker, server, base = _serve()
    try:
        for _ in range(4):  # drive a little so linear ramps up
            _post(base, {"forward": 1.0, "speed": 0.1})
            time.sleep(0.05)
        time.sleep(teleop_web.DEADMAN_S + 0.2)  # no resend: analog + held leases expire
        _post(base, {})
        time.sleep(0.15)
        assert teleop.linear == 0.0
        state = _post(base, {})
        assert state["status"] == "STOPPED" and state["linear"] == 0.0, state
    finally:
        teleop_web.shutdown(robot, teleop, worker, server)


def test_token_required_when_configured():
    robot, teleop, worker, server, base = _serve(token="abcd1234")
    try:
        # Page needs the right ?token=...
        with pytest.raises(urllib.error.HTTPError) as excinfo:
            urllib.request.urlopen(base + "/")
        assert excinfo.value.code == 403
        with pytest.raises(urllib.error.HTTPError) as excinfo:
            urllib.request.urlopen(base + "/?token=wrong")
        assert excinfo.value.code == 403
        assert b"<html" in urllib.request.urlopen(base + "/?token=abcd1234").read()

        # /cmd without any token -> 403.
        with pytest.raises(urllib.error.HTTPError) as excinfo:
            urllib.request.urlopen(urllib.request.Request(base + "/cmd", b"{}"))
        assert excinfo.value.code == 403

        # Right token via X-Teleop-Token header -> 200.
        state = _post(base, {"forward": 1}, {"X-Teleop-Token": "abcd1234"})
        assert "status" in state

        # Right token in the JSON body -> 200; wrong header token -> 403.
        assert "status" in _post(base, {"forward": 1, "token": "abcd1234"})
        with pytest.raises(urllib.error.HTTPError) as excinfo:
            urllib.request.urlopen(urllib.request.Request(
                base + "/cmd", b"{}", {"X-Teleop-Token": "nope"}))
        assert excinfo.value.code == 403
    finally:
        teleop_web.shutdown(robot, teleop, worker, server)


def test_new_token_and_host_ip():
    token = teleop_web.new_token()
    assert len(token) == 8 and all(c in teleop_web.TOKEN_CHARS for c in token)
    assert teleop_web.new_token() != teleop_web.new_token()
    assert teleop_web.host_ip("10.1.2.3") == "10.1.2.3"


def test_cmd_endpoint():
    robot = teleop_web.FakeRobot()
    teleop, worker, server = teleop_web.serve(robot, "127.0.0.1:0")
    threading.Thread(target=server.serve_forever, daemon=True).start()
    base = f"http://127.0.0.1:{server.server_address[1]}"
    try:
        req = urllib.request.Request(base + "/cmd", json.dumps({"forward": 1, "speed": 0.1}).encode())
        reply = json.loads(urllib.request.urlopen(req).read())
        assert {"status", "linear", "angular", "refusals"} <= set(reply)
        assert (1, 0) in teleop.held

        # The reply carries a JSON-serialisable diagnostics snapshot.
        diag = reply["diagnostics"]
        assert {"state", "host", "reconnects", "last_error", "rtt_ms", "rtt_max_ms",
                "sample_age_ms", "refusals", "battery_percent", "uptime_s"} <= set(diag)
        assert diag["state"] == "sim"  # FakeRobot is a simulated session
        json.dumps(diag)

        # forward is clamped to [-1, 1] before being stored in the held set.
        req = urllib.request.Request(base + "/cmd", json.dumps({"forward": 5}).encode())
        urllib.request.urlopen(req).read()
        assert (1, 0) in teleop.held
        assert all(abs(direction[0]) <= 1 and abs(direction[1]) <= 1 for direction in teleop.held)

        # Invalid JSON body is rejected with HTTP 400.
        req = urllib.request.Request(base + "/cmd", b"{")
        with pytest.raises(urllib.error.HTTPError) as excinfo:
            urllib.request.urlopen(req)
        assert excinfo.value.code == 400
    finally:
        teleop_web.shutdown(robot, teleop, worker, server)

def test_page_javascript_parses():
    """The page script must be valid JavaScript (a missing ')' once broke the whole app)."""
    import re
    import shutil
    import subprocess
    import tempfile

    import pytest

    node = shutil.which("node")
    if node is None:
        pytest.skip("node not installed")
    import teleop_web
    script = "\n".join(re.findall(r"<script>(.*?)</script>", teleop_web.PAGE, re.S))
    with tempfile.NamedTemporaryFile("w", suffix=".js", delete=False) as handle:
        handle.write(script)
    result = subprocess.run([node, "--check", handle.name], capture_output=True, text=True)
    assert result.returncode == 0, result.stderr


def test_page_has_key_elements_and_substitutions():
    robot, teleop, worker, server, base = _serve()
    try:
        html = urllib.request.urlopen(base + "/").read().decode()
    finally:
        teleop_web.shutdown(robot, teleop, worker, server)
    for element_id in ("state", "joybase", "stop", "speed", "turn", "chart", "cdot", "batpct", "dbg", "studio"):
        assert f'id="{element_id}"' in html, element_id
    assert "aria-label" in html and "MAXS" not in html and "WHEELR" not in html
    assert "http://" not in html.replace("http://www.w3.org", "") and "https://" not in html  # no CDNs


def test_fake_session_reports_sim_state():
    robot, teleop, worker, server, base = _serve()
    try:
        assert _post(base, {})["diagnostics"]["state"] == "sim"
    finally:
        teleop_web.shutdown(robot, teleop, worker, server)


def test_dashboard_control_is_shared_across_listeners():
    robot = teleop_web.FakeRobot()
    teleop, worker, primary = teleop_web.serve(robot, "127.0.0.1:0")
    phone = teleop_web.ThreadingHTTPServer(("127.0.0.1", 0), teleop_web.make_handler(teleop))
    for server in (primary, phone):
        threading.Thread(target=server.serve_forever, daemon=True).start()

    def post(server, client, forward, path="/cmd", **kwargs):
        url = f"http://127.0.0.1:{server.server_address[1]}{path}"
        body = {"client_id": client * 32, "forward": forward, "speed": 0.12, **kwargs}
        with urllib.request.urlopen(urllib.request.Request(url, json.dumps(body).encode())) as response:
            return json.load(response)

    try:
        assert post(primary, "a", 0)["control_active"]
        assert post(primary, "a", 1)["control_active"]
        assert not post(phone, "b", 0)["control_active"]
        assert teleop.analog[0] == 1
        with pytest.raises(urllib.error.HTTPError) as error:
            post(phone, "b", 0, path="/mode", mode="sim")
        assert error.value.code == 409
        post(phone, "b", 0, path="/stop")
        assert teleop.analog is None
        with teleop.lock:
            teleop.controller_until = teleop.hold_until = 0
        assert post(phone, "b", 1)["control_active"]
        assert teleop.analog[0] == 0  # must release input before moving
        assert post(phone, "b", 0)["control_active"]
        assert post(phone, "b", 1)["control_active"]
        assert not post(primary, "a", 0)["control_active"]
        assert teleop.analog[0] == 1
    finally:
        phone.shutdown()
        phone.server_close()
        teleop_web.shutdown(robot, teleop, worker, primary)

def test_studio_shell_uses_existing_static_server():
    robot, teleop, worker, server, base = _serve(token="studio-test")
    try:
        with urllib.request.urlopen(base + "/static/studio/index.html?token=studio-test") as response:
            html = response.read()
            assert b"OpenMBot Studio" in html
            assert b'id="run-blocks"' in html and b'id="run"' in html
            assert b'id="output" role="log"' in html
        with urllib.request.urlopen(base + "/static/studio/worker.js") as response:
            assert response.headers["Content-Type"].startswith("text/javascript")
        assert teleop_web.MIME[".wasm"] == "application/wasm"
        with pytest.raises(urllib.error.HTTPError) as error:
            urllib.request.urlopen(base + "/telemetry")
        assert error.value.code == 403
    finally:
        teleop_web.shutdown(robot, teleop, worker, server)


def test_studio_sim_motion_requires_isolated_backend():
    # A mode-switchable server must reject Studio motion even in simulator mode.
    robot = teleop_web.ModeRobot(teleop_web.SimBackend(), _GoodRobot(), "sim")
    teleop, worker, server = teleop_web.serve(robot, "127.0.0.1:0")
    threading.Thread(target=server.serve_forever, daemon=True).start()
    base = f"http://127.0.0.1:{server.server_address[1]}"
    try:
        for path in ("/cmd", "/stop"):
            request = urllib.request.Request(base + path, b'{"studio_sim":true,"forward":1}')
            with pytest.raises(urllib.error.HTTPError) as error:
                urllib.request.urlopen(request)
            assert error.value.code == 409
        assert teleop.analog is None
        assert not json.loads(urllib.request.urlopen(base + "/state").read())["studio_sim"]
    finally:
        teleop_web.shutdown(robot, teleop, worker, server)


def test_studio_isolated_sim_and_read_only_viewer():
    robot = teleop_web.SimBackend()
    teleop, worker, server = teleop_web.serve(robot, "127.0.0.1:0", token="studio-test")
    threading.Thread(target=server.serve_forever, daemon=True).start()
    base = f"http://127.0.0.1:{server.server_address[1]}"
    try:
        with pytest.raises(urllib.error.HTTPError) as error:
            urllib.request.urlopen(base + "/viewer")
        assert error.value.code == 403
        html = urllib.request.urlopen(base + "/viewer?token=studio-test").read()
        assert b'/static/scene.js' in html and b'/static/ui.js' not in html
        state = json.loads(urllib.request.urlopen(base + "/state?token=studio-test").read())
        assert state["studio_sim"] and state["mode"] == "sim"
        for path, body in (("/mode", {"mode": "real"}), ("/robot/address", {"address": "192.0.2.1"})):
            body["token"] = "studio-test"
            with pytest.raises(urllib.error.HTTPError) as error:
                urllib.request.urlopen(urllib.request.Request(base + path, json.dumps(body).encode()))
            assert error.value.code in (400, 409)
        assert _post(base, {"studio_sim": True, "token": "studio-test", "forward": .5})["control_active"]
        state = json.loads(urllib.request.urlopen(urllib.request.Request(
            base + "/stop", b'{"studio_sim":true,"token":"studio-test"}')).read())
        assert state["linear"] == 0 and teleop.analog is None
    finally:
        teleop_web.shutdown(robot, teleop, worker, server)


def test_studio_run_sources_and_visible_console():
    """Optional browser regression; the normal host CI does not build Studio."""
    import shutil

    if not (teleop_web.STATIC / "studio/assets/studio.js").is_file():
        pytest.skip("build Studio first")
    playwright = pytest.importorskip("playwright.sync_api")
    chrome = shutil.which("google-chrome")
    if chrome is None:
        pytest.skip("google-chrome is needed for the Studio browser regression")
    robot, teleop, worker, server, base = _serve(token="studio-test")
    try:
        with playwright.sync_playwright() as runtime:
            browser = runtime.chromium.launch(executable_path=chrome, args=[
                "--use-angle=swiftshader", "--enable-unsafe-swiftshader",
            ])
            page = browser.new_page(viewport={"width": 1280, "height": 720})
            page.add_init_script("""
                if (location.pathname.endsWith('/studio/index.html')) {
                    localStorage.setItem('openmbot-studio-v1', JSON.stringify({
                        blocks: {blocks: {languageVersion: 0, blocks: [{
                            type: 'text_print', x: 30, y: 30,
                            inputs: {TEXT: {block: {type: 'text', fields: {TEXT: '2'}}}}
                        }]}}, code: 'print("PYTHON_DRAFT")', manual: true
                    }));
                }
            """)
            page.goto(base + "/static/studio/index.html?token=studio-test")
            playwright.expect(page.locator("#run-blocks")).to_be_enabled(timeout=10000)
            output = page.locator("#output")
            assert output.bounding_box()["y"] + output.bounding_box()["height"] <= 721
            page.get_by_role("button", name="Collapse Output").click()
            page.locator("#run-blocks").click()
            playwright.expect(page.locator("#run-blocks")).to_be_enabled(timeout=15000)
            assert output.is_visible() and output.inner_text().splitlines()[0] == "2"
            assert "PYTHON_DRAFT" in page.locator(".cm-content").inner_text()
            page.locator("#run").click()
            playwright.expect(page.locator("#run")).to_be_enabled(timeout=15000)
            assert output.inner_text().splitlines()[0] == "PYTHON_DRAFT"
            browser.close()
    finally:
        teleop_web.shutdown(robot, teleop, worker, server)
