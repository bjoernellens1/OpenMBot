"""Teleop web real backend over pure MAVLink against the firmware-logic fake peer (tests/test_mavlink_robot.py)."""
import json
import sys
import threading
import time
import urllib.error
import urllib.request
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(ROOT / "scripts"), str(ROOT)]
import teleop_web  # noqa: E402
from openmbot import robot_factory  # noqa: E402
from openmbot.mavlink_robot import MavlinkRobot  # noqa: E402
from test_mavlink_robot import PSK, peer, wait_for, lib  # noqa: F401,E402


def _stack(peer, token=None):
    real = teleop_web.make_real_robot("127.0.0.1", "mavlink", key=PSK, port=peer.port)
    sim = teleop_web.SimBackend()
    robot = teleop_web.ModeRobot(sim, real, "real")
    diag = teleop_web.ModeDiagnostics(robot, teleop_web.SimDiagnostics(sim), teleop_web.LinkDiagnostics(real, host="127.0.0.1"))
    teleop, worker, server = teleop_web.serve(robot, "127.0.0.1:0", diagnostics=diag, token=token)
    threading.Thread(target=server.serve_forever, daemon=True).start()
    return real, robot, (teleop, worker, server), f"http://127.0.0.1:{server.server_address[1]}"


def _cmd(base, f, t=0.0):
    body = json.dumps({"forward": f, "turn": t, "speed": 0.2, "turnrate": 0.5}).encode()
    return json.loads(urllib.request.urlopen(urllib.request.Request(base + "/cmd", body)).read())


def test_drive_deadman_release_and_mode_switch_stop_over_mavlink(peer):
    real, robot, parts, base = _stack(peer)
    try:
        end = time.monotonic() + 1.5
        while time.monotonic() < end and not peer.motion()["driving"]:
            _cmd(base, 1.0)
            time.sleep(0.05)
        assert peer.motion()["driving"] and peer.motion()["linear"] > 0, peer.motion()
        assert isinstance(real._robot, MavlinkRobot) and real._robot.on_datagram is not None
        assert real.mavlink._thread is None, "telemetry must not open a second socket"
        assert wait_for(lambda: real.telemetry().get("mavlink"), 2.0), "telemetry shares the MAVLink receiver"
        # deadman: the page stops sending, the robot's lease and the host timeout stop the motion
        assert wait_for(lambda: not peer.motion()["driving"], 2.0)
        # drive again, then switch to the simulator: the real robot must be stopped at once
        for _ in range(10):
            _cmd(base, 1.0)
            time.sleep(0.05)
        assert peer.motion()["driving"]
        robot.set_mode("sim")
        assert wait_for(lambda: not peer.motion()["driving"], 1.0) and peer.motion()["owner"] == 0
    finally:
        teleop_web.shutdown(robot, *parts)
        robot.close()


def test_factory_protocol_choice_is_passed_through():
    seen = []
    real = teleop_web.make_real_robot("h", "link", key="k", port=None, connect=lambda *a, **k: seen.append((a, k)) or object())
    real._get()
    assert seen[0][0] == ("h", "link") and real.protocol == "link"
    real.close()


def test_real_browser_requests_a_short_wake_hold_without_arming_or_waiting_for_ack(peer, monkeypatch):
    monkeypatch.setattr(MavlinkRobot, "VIEWER_ACTIVE_S", 0.3)
    monkeypatch.setattr(MavlinkRobot, "VIEWER_WAKE_PERIOD_S", 0.12)
    real, robot, parts, base = _stack(peer)
    try:
        assert wait_for(lambda: real._robot is not None, 2.0)
        assert peer.stay_awake_commands == []
        def browser_present():
            _cmd(base, 0)
            return len(peer.stay_awake_commands) >= 2

        assert wait_for(browser_present, 3.0)
        assert set(peer.stay_awake_commands) == {(45.0, True)}
        assert peer.motion()["owner"] == 0 and not peer.setpoint_times
        time.sleep(0.55)
        count = len(peer.stay_awake_commands)
        time.sleep(0.2)
        assert len(peer.stay_awake_commands) == count
        robot.set_mode("sim")
        for _ in range(5):
            _cmd(base, 0)
            time.sleep(0.05)
        assert len(peer.stay_awake_commands) == count
    finally:
        teleop_web.shutdown(robot, *parts)


def test_wake_request_waits_for_checkin_on_the_dashboard_session(peer):
    peer.sleeping = True
    real, robot, parts, base = _stack(peer, token="test-token")
    try:
        with pytest.raises(urllib.error.HTTPError) as forbidden:
            urllib.request.urlopen(urllib.request.Request(base + "/robot/wake", b"{}"), timeout=1)
        assert forbidden.value.code == 403
        headers = {"X-Teleop-Token": "test-token"}
        request = urllib.request.Request(base + "/robot/wake", b"{}", headers)
        with urllib.request.urlopen(request, timeout=1) as response:
            assert response.status == 202
        assert real.wake_status() == "waiting" and not peer.stay_awake_commands
        peer.checkin_text = b"checkin 7 4050"
        peer.sleeping = False
        assert wait_for(lambda: real.wake_status() == "awake", 5.0)
        state = urllib.request.Request(base + "/state", headers=headers)
        with urllib.request.urlopen(state, timeout=1) as response:
            assert json.load(response)["robot_wake"] == "awake"
        assert real.source_info()["checkin"] == "checkin 7 4050"
        assert real._robot._sock.getsockname() == peer.peer
        assert peer.stay_awake_commands == [(45.0, True)]
        assert peer.motion()["arms"] == 0 and not peer.setpoint_times
        with peer.lock:
            peer.send(peer.encoder.statustext_encode(6, b"goodbye deep-sleep 60 s"))
            peer.sleeping = True
        assert wait_for(lambda: real.power_notice() == "deep-sleep 60 s")
        real.close()
        assert real.power_notice() == "deep-sleep 60 s"
        robot.set_mode("sim")
        with pytest.raises(urllib.error.HTTPError) as unavailable:
            urllib.request.urlopen(request, timeout=1)
        assert unavailable.value.code == 409
    finally:
        teleop_web.shutdown(robot, *parts)
