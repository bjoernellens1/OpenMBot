"""Tests for openmbot/diagnostics.py: the LinkDiagnostics state machine with a fake robot.

No hardware and no network: a fake clock drives the state machine, the RTT/sample-age
math and the 1 Hz status-poll cadence.
"""
import json
import threading

import pytest

from openmbot.diagnostics import LinkDiagnostics
from openmbot.sensors import SensorSample


class FakeClock:
    def __init__(self, t=1000.0):
        self.t = t

    def __call__(self):
        return self.t

    def advance(self, dt):
        self.t += dt


class FakeRobot:
    """Minimal robot handle: samples, a link status and a battery state."""

    def __init__(self, clock):
        self._clock = clock
        self.status_calls = 0
        self.battery_calls = 0
        self.battery_percent = 87
        self.ticks_ms = 61_000
        self.fail_reads = False

    def read_sensors(self):
        if self.fail_reads:
            raise ConnectionError("session dropped")
        return SensorSample(0.1, 0.2, 1.5, self._clock(), "host_receipt")

    def status(self):
        self.status_calls += 1
        return {"ticks_ms": self.ticks_ms, "gc_free_bytes": 4096}

    def battery_state(self):
        self.battery_calls += 1
        return {"ticks_ms": self.ticks_ms, "battery_percent": self.battery_percent}


def _diag(clock, robot=None, **kwargs):
    return LinkDiagnostics(robot if robot is not None else FakeRobot(clock),
                           host="10.42.0.230", clock=clock, **kwargs)


def test_initial_state_and_sim_mode():
    clock = FakeClock()
    assert _diag(clock).snapshot()["state"] == "connecting"
    assert LinkDiagnostics(None, clock=clock).snapshot()["state"] == "sim"


def test_state_machine_connect_fail_recover():
    clock = FakeClock()
    robot = FakeRobot(clock)
    diag = _diag(clock, robot)
    snap = diag.snapshot()
    assert snap["state"] == "connecting" and snap["host"] == "10.42.0.230"

    diag.note_connected()
    snap = diag.snapshot()
    assert snap["state"] == "connected"
    assert snap["reconnects"] == 0
    assert snap["connected_since"] is not None and snap["connected_for_s"] is not None

    # A failed request moves into reconnecting and records the error text.
    robot.fail_reads = True
    with pytest.raises(ConnectionError):
        robot.read_sensors()
    diag.note_error("ConnectionError: session dropped")
    snap = diag.snapshot()
    assert snap["state"] == "reconnecting"
    assert "session dropped" in snap["last_error"]
    assert snap["last_error_age_s"] == 0.0

    # Recovery counts as exactly one reconnect.
    robot.fail_reads = False
    diag.note_connected()
    snap = diag.snapshot()
    assert snap["state"] == "connected" and snap["reconnects"] == 1

    diag.note_disconnected()
    assert diag.snapshot()["state"] == "disconnected"
    diag.note_connected()
    assert diag.snapshot()["reconnects"] == 2


def test_first_connect_is_not_a_reconnect():
    clock = FakeClock()
    diag = _diag(clock)
    diag.note_connected()
    assert diag.snapshot()["reconnects"] == 0


def test_rtt_ewma_and_max_window():
    clock = FakeClock()
    robot = FakeRobot(clock)
    diag = _diag(clock, robot)
    sample = robot.read_sensors()

    # First request: 20 ms.
    diag.note_request(clock.t, clock.t + 0.020, sample)
    snap = diag.snapshot()
    assert snap["rtt_ms"] == pytest.approx(20.0)
    assert snap["rtt_max_ms"] == pytest.approx(20.0)

    # EWMA of 20 then 60 ms with alpha 0.2: 0.2*60 + 0.8*20 = 28.
    clock.advance(0.05)
    diag.note_request(clock.t, clock.t + 0.060, sample)
    assert diag.snapshot()["rtt_ms"] == pytest.approx(28.0)
    assert diag.snapshot()["rtt_max_ms"] == pytest.approx(60.0)

    # The max only covers the last 10 s: after the window passes, it is gone.
    clock.advance(11.0)
    diag.note_request(clock.t, clock.t + 0.005, sample)
    snap = diag.snapshot()
    assert snap["rtt_max_ms"] == pytest.approx(5.0)


def test_sample_age():
    clock = FakeClock()
    robot = FakeRobot(clock)
    diag = _diag(clock, robot)
    sample = robot.read_sensors()
    assert diag.snapshot()["sample_age_ms"] is None

    clock.advance(0.25)
    diag.note_request(clock.t - 0.02, clock.t, sample)
    # Sample is 0.25 s old, request took 0.02 s -> age 250 ms.
    assert diag.snapshot()["sample_age_ms"] == pytest.approx(250.0)


def test_status_poll_runs_at_most_once_per_second():
    clock = FakeClock()
    robot = FakeRobot(clock)
    diag = _diag(clock, robot, poll_interval_s=1.0)

    for _ in range(10):  # 20 Hz ticks for half a second: no poll yet
        clock.advance(0.05)
        diag.tick()
    assert robot.status_calls == 0

    clock.advance(1.0)  # first due tick polls immediately
    diag.tick()
    assert robot.status_calls == 1 and robot.battery_calls == 1

    for _ in range(15):  # well within the next second: still one poll
        clock.advance(0.05)
        diag.tick()
    assert robot.status_calls == 1

    clock.advance(1.0)
    diag.tick()
    assert robot.status_calls == 2

    snap = diag.snapshot()
    assert snap["uptime_s"] == pytest.approx(61.0)
    assert snap["gc_free_bytes"] == 4096
    assert snap["battery_percent"] == 87


def test_status_poll_uses_private_client_under_robot_lock():
    clock = FakeClock()

    class InnerClient:
        def __init__(self):
            self.calls = 0

        def status(self):
            self.calls += 1
            return {"ticks_ms": 2_000, "gc_free_bytes": 512}

        def battery_state(self):
            return {"ticks_ms": 2_000, "battery_percent": 42}

    class BareRobot:  # NativeRobot-shaped: _client + _lock, no public status()
        def __init__(self):
            self._client = InnerClient()
            self._lock = threading.Lock()

    robot = BareRobot()
    diag = LinkDiagnostics(robot, host="h", clock=clock)
    clock.advance(1.0)
    diag.tick()
    assert robot._client.calls == 1
    snap = diag.snapshot()
    assert snap["uptime_s"] == pytest.approx(2.0) and snap["battery_percent"] == 42


def test_failed_status_poll_records_error_without_changing_state():
    clock = FakeClock()
    diag = _diag(clock)
    diag.note_connected()

    def broken_status():
        raise ConnectionError("poll failed")

    diag._robot.status = broken_status
    clock.advance(1.0)
    diag.tick()
    snap = diag.snapshot()
    assert snap["state"] == "connected"
    assert "poll failed" in snap["last_error"]


def test_refusals_and_json_serialisable_snapshot():
    clock = FakeClock()
    diag = _diag(clock)
    diag.note_refusal()
    diag.note_refusal()
    snap = diag.snapshot()
    assert snap["refusals"] == 2
    round_tripped = json.loads(json.dumps(snap))
    assert round_tripped == snap
