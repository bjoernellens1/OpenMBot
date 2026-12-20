"""Tests for scripts/mavlink_monitor.py."""

from __future__ import annotations

import io
import re
import socket
import struct
import sys
import threading
import time
from pathlib import Path

import pytest

# Skip only when pymavlink itself is missing; any defect in importing the
# monitor module must surface as an error, not a skip.
pytest.importorskip("pymavlink")

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "scripts"))

from pymavlink import mavutil
from pymavlink.dialects.v20 import common as mavlink2

import mavlink_monitor as mm


def _mav():
    return mavlink2.MAVLink(None, srcSystem=1, srcComponent=1)


# ---------------------------------------------------------------------------
# summarize()
# ---------------------------------------------------------------------------

def test_summarize_heartbeat():
    mav = _mav()
    heartbeat = mav.heartbeat_encode(
        mavlink2.MAV_TYPE_QUADROTOR, mavlink2.MAV_AUTOPILOT_PX4, 0, 0, mavlink2.MAV_STATE_ACTIVE
    )
    msg = mav.decode(bytearray(heartbeat.pack(mav)))
    s = mm.summarize(msg)
    assert f"type={mavlink2.MAV_TYPE_QUADROTOR}" in s
    assert "autopilot=MAV_AUTOPILOT_PX4" in s
    assert f"system_status={mavlink2.MAV_STATE_ACTIVE}" in s
    assert "sysid=1/compid=1" in s


def test_summarize_sys_status():
    mav = _mav()
    msg = mav.sys_status_encode(0, 0, 0, 0, 11500, 0, 42, 0, 0, 0, 0, 0, 0)
    s = mm.summarize(msg)
    assert "voltage_battery=11500mV" in s
    assert "battery_remaining=42" in s


def test_summarize_wheel_distance():
    mav = _mav()
    msg = mav.wheel_distance_encode(0, 2, [10.0, 20.0] + [0.0] * 14)
    s = mm.summarize(msg)
    assert "count=2" in s
    assert "distance[0]=10.0" in s
    assert "distance[1]=20.0" in s


def test_summarize_distance_sensor():
    mav = _mav()
    msg = mav.distance_sensor_encode(0, 20, 400, 125, 0, 0, 0, 0)
    s = mm.summarize(msg)
    assert "current_distance=125cm" in s


def test_summarize_unknown_type_returns_empty():
    mav = _mav()
    msg = mav.ping_encode(0, 0, 0, 0)
    assert mm.summarize(msg) == ""


# ---------------------------------------------------------------------------
# RateTracker
# ---------------------------------------------------------------------------

def test_rate_tracker_five_adds_is_about_five_hz():
    rt = mm.RateTracker(window_s=1.0)
    for i in range(5):
        rt.add("HEARTBEAT", i * 0.1)
    rates = rt.rates(0.5)
    assert rates.get("HEARTBEAT") == pytest.approx(5.0, abs=0.6)


def test_rate_tracker_drops_entries_older_than_window():
    rt = mm.RateTracker(window_s=1.0)
    rt.add("OLD", 0.0)
    rt.add("NEW", 1.5)
    rates = rt.rates(2.0)
    assert "OLD" not in rates
    assert rates.get("NEW") == pytest.approx(1.0, abs=0.2)


# ---------------------------------------------------------------------------
# Loopback through the real receive loop
# ---------------------------------------------------------------------------

def _free_udp_port() -> int:
    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    try:
        s.bind(("127.0.0.1", 0))
        return s.getsockname()[1]
    finally:
        s.close()


# ---------------------------------------------------------------------------
# TlogWriter
# ---------------------------------------------------------------------------

def _read_tlog(path):
    conn = mavutil.mavlink_connection(str(path))
    msgs = []
    while True:
        msg = conn.recv_match(blocking=False)
        if msg is None:
            break
        msgs.append(msg)
    return msgs


def test_tlog_writer_roundtrip_reads_back_same_messages(tmp_path):
    path = tmp_path / "out.tlog"
    mav = _mav()
    heartbeat = mav.heartbeat_encode(
        mavlink2.MAV_TYPE_QUADROTOR, mavlink2.MAV_AUTOPILOT_PX4, 0, 0,
        mavlink2.MAV_STATE_ACTIVE,
    )
    bufs = [heartbeat.pack(mav) for _ in range(3)]
    t0 = 1_700_000_000_000_000  # microseconds

    writer = mm.TlogWriter(path)
    for i, buf in enumerate(bufs):
        writer.write(buf, t0 + i * 1_000_000)
    writer.close()

    assert writer.packets == 3
    assert writer.nbytes == sum(len(b) for b in bufs)

    # Raw on-disk format: 8-byte big-endian microsecond timestamp + packet.
    raw = path.read_bytes()
    for i, buf in enumerate(bufs):
        rec = raw[i * (8 + len(buf)):(i + 1) * (8 + len(buf))]
        (t_us,) = struct.unpack(">Q", rec[:8])
        assert t_us == t0 + i * 1_000_000
        assert rec[8:] == buf

    msgs = _read_tlog(path)
    assert len(msgs) == 3
    assert all(m.get_type() == "HEARTBEAT" for m in msgs)
    for msg, buf in zip(msgs, bufs):
        assert msg.get_msgbuf() == buf


def test_tlog_writer_buffers_until_flush(tmp_path):
    path = tmp_path / "buf.tlog"
    mav = _mav()
    heartbeat = mav.heartbeat_encode(
        mavlink2.MAV_TYPE_QUADROTOR, mavlink2.MAV_AUTOPILOT_PX4, 0, 0,
        mavlink2.MAV_STATE_ACTIVE,
    )
    buf = heartbeat.pack(mav)

    writer = mm.TlogWriter(path, flush_interval=60.0)
    writer.write(buf, 1_700_000_000_000_000)
    assert path.read_bytes() == b""  # buffered, no flush within interval
    writer.flush()
    assert len(path.read_bytes()) == 8 + len(buf)
    writer.close()


def test_resolve_log_path_default_none_and_log_dir(tmp_path):
    args = mm.build_parser().parse_args([])
    assert mm._resolve_log_path(args) is None

    args = mm.build_parser().parse_args(["--log", "/tmp/x.tlog"])
    assert mm._resolve_log_path(args) == "/tmp/x.tlog"

    d = tmp_path / "logs"
    args = mm.build_parser().parse_args(["--log-dir", str(d)])
    got = mm._resolve_log_path(args)
    assert re.fullmatch(r"openmbot-\d{8}-\d{6}\.tlog", Path(got).name)
    assert Path(got).parent == d


# ---------------------------------------------------------------------------
# --replay
# ---------------------------------------------------------------------------

def test_replay_reports_expected_message_types(tmp_path):
    path = tmp_path / "in.tlog"
    mav = _mav()
    heartbeat = mav.heartbeat_encode(
        mavlink2.MAV_TYPE_QUADROTOR, mavlink2.MAV_AUTOPILOT_PX4, 0, 0,
        mavlink2.MAV_STATE_ACTIVE,
    ).pack(mav)
    sys_status = mav.sys_status_encode(
        0, 0, 0, 0, 11500, 0, 42, 0, 0, 0, 0, 0, 0
    ).pack(mav)

    writer = mm.TlogWriter(path)
    t0 = 1_700_000_000_000_000
    # All within the same integer-second bucket.
    writer.write(heartbeat, t0 + 0)
    writer.write(sys_status, t0 + 100_000)
    writer.write(heartbeat, t0 + 300_000)
    writer.write(heartbeat, t0 + 600_000)
    writer.close()

    out = io.StringIO()
    records = mm.replay(["--replay", str(path)], out=out)
    assert records, "replay returned no records"
    types = records[0]["types"]
    assert types["HEARTBEAT"]["rate_hz"] == pytest.approx(3.0)
    assert types["SYS_STATUS"]["rate_hz"] == pytest.approx(1.0)
    text = out.getvalue()
    assert "HEARTBEAT" in text and "SYS_STATUS" in text


# ---------------------------------------------------------------------------
# Loopback through the real receive loop
# ---------------------------------------------------------------------------

def test_loopback_reports_heartbeat():
    port = _free_udp_port()
    results: list = []

    def run():
        results.append(
            mm.main(["--listen", f"udpin:127.0.0.1:{port}",
                     "--seconds", "2", "--json"])
        )

    t = threading.Thread(target=run, daemon=True)
    t.start()
    time.sleep(0.5)  # give the listener time to bind

    mav = _mav()
    heartbeat = mav.heartbeat_encode(
        mavlink2.MAV_TYPE_GCS, mavlink2.MAV_AUTOPILOT_INVALID, 0, 0,
        mavlink2.MAV_STATE_STANDBY,
    )
    packet = heartbeat.pack(mav)
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sender:
        for _ in range(3):
            sender.sendto(packet, ("127.0.0.1", port))
            time.sleep(0.2)

    t.join(timeout=3)
    assert not t.is_alive(), "monitor loop did not stop within deadline"
    assert results, "main() returned no records"
    records = results[0]
    assert isinstance(records, list) and records
    assert any(row["types"].get("HEARTBEAT", {}).get("rate_hz", 0) > 0 for row in records)


def test_loopback_writes_tlog(tmp_path):
    port = _free_udp_port()
    log_path = tmp_path / "live.tlog"

    mav = _mav()
    heartbeat = mav.heartbeat_encode(
        mavlink2.MAV_TYPE_GCS, mavlink2.MAV_AUTOPILOT_INVALID, 0, 0,
        mavlink2.MAV_STATE_STANDBY,
    )
    packet = heartbeat.pack(mav)

    def run():
        mm.main(["--listen", f"udpin:127.0.0.1:{port}",
                 "--seconds", "2", "--json", "--log", str(log_path)])

    t = threading.Thread(target=run, daemon=True)
    t.start()
    time.sleep(0.5)
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sender:
        for _ in range(3):
            sender.sendto(packet, ("127.0.0.1", port))
            time.sleep(0.2)
    t.join(timeout=3)
    assert not t.is_alive(), "monitor loop did not stop within deadline"
    assert log_path.exists()

    msgs = _read_tlog(log_path)
    assert any(m.get_type() == "HEARTBEAT" for m in msgs)
