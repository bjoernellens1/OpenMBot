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