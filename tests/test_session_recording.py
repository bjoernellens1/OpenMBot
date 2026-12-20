"""Session file round trip with real MAVLink framing, plus recorder logic against a fake robot."""
import threading

import numpy as np
import pytest

from openmbot import sensor_events as E
from openmbot.sensor_synth import BASE_US, make_session, to_mavlink_datagrams
from openmbot.session_recording import SessionWriter, load_session, read_records
from scripts import record_session as R

HOST0 = 100.0


def write_session(path, data, host_stamped_audio=False):
    with SessionWriter(path, {"label": "synthetic"}, clock=lambda: HOST0) as w:
        w.add_event("clock", HOST0, offset_s=BASE_US / 1e6 - HOST0, ref_s=HOST0, drift=0.0)
        for t, dg in to_mavlink_datagrams(data):
            w.add_mavlink(dg, (t - BASE_US) / 1e6 + HOST0)
        pcm = data.audio.tobytes()
        for i in range(0, len(data.audio), 8000):
            dev = None if host_stamped_audio else BASE_US + i / 16000 * 1e6
            w.add_audio(pcm[2 * i:2 * (i + 8000)], device_us=dev, host_s=HOST0 + (i + 8000) / 16000)
        w.add_event("label", HOST0 + 5, text="bump")
        w.add_event("command", HOST0 + 4, v=0.2, w=0.0)
        w.add_event("segment", HOST0 + 4, name="drive_slow", phase="start")


def test_round_trip_streams_and_labels(tmp_path):
    data = make_session(seed=0)
    path = tmp_path / "s.omsession"
    write_session(path, data)
    back = load_session(path)
    assert len(back.imu_t_us) == len(data.imu_t_us)
    assert np.allclose(back.imu_acc, data.imu_acc, atol=1e-3) and np.allclose(back.imu_gyro, data.imu_gyro, atol=1e-3)
    assert np.allclose(back.wheel_left_m, data.wheel_left_m, atol=1e-5)
    assert np.allclose(back.sonar_m, data.sonar_m, atol=0.006)
    assert back.colour.shape == data.colour.shape and np.array_equal(back.colour, data.colour)
    assert np.array_equal(back.audio, data.audio)
    assert back.audio_rate == pytest.approx(16000, rel=1e-6) and back.audio_t0_us == pytest.approx(BASE_US, abs=1)
    assert back.labels == [(BASE_US + 5e6, "bump")] or back.labels[0][1] == "bump"
    assert back.cmd_v.tolist() == [0.2] and back.meta["end"]["mavlink"] > 1000
    assert back.meta["audio_gap_samples"] == 0


def test_events_survive_the_file_round_trip(tmp_path):
    data = make_session(seed=0)
    path = tmp_path / "s.omsession"
    write_session(path, data)
    direct = E.analyze(data)
    back = load_session(path)
    # commands are replaced by the single recorded one: judge the sensor-only events
    again = E.analyze(back)
    got = sorted(round((e.t_us - BASE_US) / 1e6, 1) for e in again.of(E.IMPACT) if e.confidence >= 0.7)
    want = sorted(round((e.t_us - BASE_US) / 1e6, 1) for e in direct.of(E.IMPACT) if e.confidence >= 0.7)
    assert got == want and len(got) == 7


def test_truncated_file_loads(tmp_path):
    data = make_session(seed=0)
    path = tmp_path / "s.omsession"
    write_session(path, data)
    raw = path.read_bytes()
    path.write_bytes(raw[: len(raw) // 8 + 3])    # a crash mid-record
    back = load_session(path)
    assert 0 < len(back.imu_t_us) < len(data.imu_t_us) and back.meta["end"] is None


def test_host_stamped_audio_is_flagged(tmp_path):
    data = make_session(seed=0)
    path = tmp_path / "s.omsession"
    write_session(path, data, host_stamped_audio=True)
    back = load_session(path)
    assert back.meta["audio_stamped_by_host"] and abs(back.audio_t0_us - BASE_US) < 1e3


def test_bad_magic_and_odd_pcm(tmp_path):
    (tmp_path / "x").write_bytes(b"nope")
    with pytest.raises(ValueError):
        list(read_records(tmp_path / "x"))
    with SessionWriter(tmp_path / "y") as w, pytest.raises(ValueError):
        w.add_audio(b"abc")


class FakeRobot:
    def __init__(self):
        self.calls, self.on_datagram, self.clock_sync = [], None, None

    def arm(self): self.calls.append("arm")
    def command_velocity(self, v, w, d): self.calls.append(("v", v, w))
    def stop(self): self.calls.append("stop")
    def sync_clock(self): pass
    def close(self): self.calls.append("close")


def fake_clock():
    t = [0.0]
    def now(): return t[0]
    def sleep(s): t[0] += s
    return now, sleep


def test_protocol_without_drive_sends_no_motion(tmp_path):
    now, sleep = fake_clock()
    robot = FakeRobot()
    with SessionWriter(tmp_path / "p.omsession", clock=now) as w:
        R.Recorder(robot, w, clock=now, sleep=sleep).run_protocol("stand")
    assert robot.calls == []
    segs = [e for e in _events(tmp_path / "p.omsession") if e["kind"] == "segment"]
    assert len(segs) == 2 * len(R.PROTOCOLS["stand"])


def test_protocol_with_drive_arms_commands_and_stops(tmp_path):
    now, sleep = fake_clock()
    robot = FakeRobot()
    with SessionWriter(tmp_path / "p.omsession", clock=now) as w:
        R.Recorder(robot, w, clock=now, sleep=sleep).run_protocol("floor", drive=True)
    assert robot.calls[0] == "arm" and robot.calls[-1] == "stop"
    speeds = {c[1] for c in robot.calls if isinstance(c, tuple)}
    assert max(abs(v) for v in speeds) <= R.MOTION_LIMITS["v"]


def test_stop_precedes_the_next_prompt_and_bounds_the_last_setpoint(tmp_path, monkeypatch):
    now, sleep = fake_clock()
    robot = FakeRobot()
    monkeypatch.setitem(R.PROTOCOLS, "test", [
        ("speed", 0.2, 0, 0.25, ""),
        ("pause", 0, 0, 0.5, "check wheels"),
    ])

    def velocity(v, w, duration):
        assert now() + duration <= 0.25 + 1e-12
        robot.calls.append(("v", v, w))

    def prompt(_):
        assert robot.calls[-1] == "stop"

    robot.command_velocity = velocity
    path = tmp_path / "p.omsession"
    with SessionWriter(path, clock=now) as writer:
        R.Recorder(robot, writer, clock=now, sleep=sleep).run_protocol("test", drive=True, prompt=prompt)
    commands = [(event["t"], event["v"]) for event in _events(path) if event["kind"] == "command"]
    assert commands == [(0.0, 0.2), (0.2, 0.2), (0.25, 0.0)]


def test_passive_cli_closes_without_a_stop_command(tmp_path, monkeypatch):
    from openmbot.mavlink_robot import MavlinkRobot

    robot = FakeRobot()
    monkeypatch.setattr(MavlinkRobot, "connect", lambda *args: robot)
    path = tmp_path / "p.omsession"
    assert R.main(["--host", "fake", "--out", str(path), "--seconds", "0.001", "--no-stdin"]) == 0
    assert robot.calls == ["close"]


def test_drive_stops_on_error_and_keeps_recording(tmp_path):
    now, sleep = fake_clock()
    robot = FakeRobot()
    def boom(v, w, d): raise RuntimeError("robot is not armed")
    robot.command_velocity = boom
    with SessionWriter(tmp_path / "p.omsession", clock=now) as w:
        R.Recorder(robot, w, clock=now, sleep=sleep).run_protocol("stand", drive=True)
    assert any(e["kind"] == "note" for e in _events(tmp_path / "p.omsession"))


def test_protocol_limits_and_confirmation():
    assert all(abs(s[1]) <= R.MOTION_LIMITS["v"] and abs(s[2]) <= R.MOTION_LIMITS["w"] for p in R.PROTOCOLS.values() for s in p)
    assert not R.confirm_drive("stand", input_fn=lambda _: "yes", out=lambda *_: None)
    assert R.confirm_drive("stand", input_fn=lambda _: "DRIVE", out=lambda *_: None)


def test_usb_audio_parsing_and_mic_record(tmp_path):
    out = "OMAUDIO 4 0 12\nC 1000 0 0100ff7f\nC 2000 2 0200\nnoise\n"
    with SessionWriter(tmp_path / "u.omsession") as w:
        assert R.parse_usb_audio(out, w) == 3
    assert R.parse_mic_record(b"\x01" + bytes(7) + (5).to_bytes(4, "little") + b"\x01\x00")[1:] == (5, b"\x01\x00")
    with pytest.raises(ValueError):
        R.parse_mic_record(b"short")
    assert "mic_read" in R.usb_audio_snippet(30)


def _events(path):
    import json
    return [json.loads(p) for t, p in read_records(path) if t == 3]
