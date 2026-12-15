"""MAVLink telemetry monitor (OpenMBot MAVLink stage M1).

Watches MAVLink telemetry on a UDP endpoint and prints one line per
message type seen in the last second: type name, rate in Hz, and a
short summary of key fields for a handful of known types.
"""

from __future__ import annotations

import argparse
import json
import os
import struct
import sys
import time
from collections import deque

from pymavlink import mavutil
from pymavlink.dialects.v20 import common as mavlink2

GCS_SYS_ID = 255
GCS_COMP_ID = 190


class RateTracker:
    """Track per-type message arrival times and compute rates."""

    def __init__(self, window_s: float = 1.0):
        self.window_s = window_s
        self._events: dict[str, deque] = {}

    def add(self, msg_type: str, t: float) -> None:
        dq = self._events.setdefault(msg_type, deque())
        dq.append(t)
        self._prune(msg_type, t)

    def _prune(self, msg_type: str, now: float) -> None:
        dq = self._events.get(msg_type)
        if not dq:
            return
        cutoff = now - self.window_s
        while dq and dq[0] <= cutoff:
            dq.popleft()

    def rates(self, now: float) -> dict:
        """Return {msg_type: rate_hz} for types seen within the window."""
        out = {}
        for msg_type, dq in list(self._events.items()):
            self._prune(msg_type, now)
            if dq:
                out[msg_type] = len(dq) / self.window_s
        return out


class TimesyncTracker:
    """MAVLink TIMESYNC round trips: offset (robot minus host clock) and RTT, min-RTT filtered.

    The robot answers a request (tc1 == 0, ts1 = host ns) with tc1 = its esp_timer ns and the same ts1.
    offset = tc1 - (ts1 + now) / 2, correct to +-RTT/2; the sample with the smallest RTT in the
    window is the best one (docs/TIMING.md).
    """

    def __init__(self, window=32):
        self._window = window
        self._samples = []  # (rtt_ns, offset_ns)
        self._sent = {}

    def request(self, now_ns):
        if len(self._sent) > 8:
            self._sent.clear()
        self._sent[now_ns] = now_ns
        return now_ns

    def reply(self, tc1, ts1, now_ns):
        if ts1 not in self._sent or tc1 == 0:
            return False
        del self._sent[ts1]
        rtt = now_ns - ts1
        self._samples.append((rtt, tc1 - (ts1 + now_ns) // 2))
        del self._samples[:-self._window]
        return True

    def summary(self):
        if not self._samples:
            return None
        rtt, offset = min(self._samples)
        return {"offset_us": round(offset / 1000, 1), "rtt_us": round(rtt / 1000, 1), "samples": len(self._samples)}


def _fmt_autopilot(value) -> str:
    entry = mavlink2.enums["MAV_AUTOPILOT"].get(value)
    return entry.name if entry is not None else str(value)


def summarize(msg) -> str:
    """Return a short human-readable summary of key fields for known types."""
    name = msg.get_type()
    if name == "HEARTBEAT":
        return (
            f"type={msg.type} autopilot={_fmt_autopilot(msg.autopilot)} "
            f"system_status={msg.system_status} "
            f"sysid={msg.get_srcSystem()}/compid={msg.get_srcComponent()}"
        )
    if name == "SYS_STATUS":
        return (
            f"voltage_battery={msg.voltage_battery}mV "
            f"battery_remaining={msg.battery_remaining}"
        )
    if name == "BATTERY_STATUS":
        return f"voltages[0]={msg.voltages[0]}"
    if name == "WHEEL_DISTANCE":
        return (
            f"count={msg.count} "
            f"distance[0]={msg.distance[0]} distance[1]={msg.distance[1]}"
        )
    if name == "DISTANCE_SENSOR":
        return f"current_distance={msg.current_distance}cm"
    if name == "ODOMETRY":
        return f"x={msg.x} y={msg.y} vx={msg.vx}"
    if name == "TIMESYNC":
        return f"tc1={msg.tc1}"
    return ""


class TlogWriter:
    """Append MAVLink packets to a QGroundControl/pymavlink .tlog file.

    Each record is an 8-byte big-endian microsecond UNIX timestamp
    followed by the raw packet bytes, matching pymavlink's own log
    format (see mavutil.py: struct.pack('>Q', usec) + msg.get_msgbuf()).
    Writes are buffered and flushed at most once per ``flush_interval``
    seconds (or on :meth:`flush`/:meth:`close`).
    """

    def __init__(self, path, flush_interval: float = 1.0):
        self.path = str(path)
        self.flush_interval = flush_interval
        self.packets = 0
        self.nbytes = 0
        self._buf = bytearray()
        self._f = open(self.path, "ab")
        self._last_flush = time.monotonic()

    def write(self, msg_bytes, t_us: int) -> None:
        """Append one packet (raw bytes) stamped with microsecond UNIX time."""
        data = bytes(msg_bytes)
        self._buf += struct.pack(">Q", int(t_us)) + data
        self.packets += 1
        self.nbytes += len(data)
        now = time.monotonic()
        if now - self._last_flush >= self.flush_interval:
            self._flush_buf()

    def flush(self) -> None:
        self._flush_buf()

    def _flush_buf(self) -> None:
        if self._buf:
            self._f.write(bytes(self._buf))
            self._buf.clear()
        self._f.flush()
        self._last_flush = time.monotonic()

    def close(self) -> None:
        self._flush_buf()
        self._f.close()


def _resolve_log_path(args) -> str | None:
    """Return the .tlog path for --log / --log-dir, or None if not logging."""
    if args.log:
        return args.log
    if args.log_dir:
        os.makedirs(args.log_dir, exist_ok=True)
        name = "openmbot-" + time.strftime("%Y%m%d-%H%M%S") + ".tlog"
        return os.path.join(args.log_dir, name)
    return None


def build_parser() -> argparse.ArgumentParser:
    p = argparse.ArgumentParser(description="MAVLink telemetry monitor")
    p.add_argument("--listen", default="udpin:0.0.0.0:14550",
                   help="mavutil listen endpoint (default: udpin:0.0.0.0:14550)")
    p.add_argument("--seconds", type=float, default=None,
                   help="stop after N seconds (default: run forever)")
    p.add_argument("--json", action="store_true", dest="as_json",
                   help="print one JSON object per second instead of text")
    p.add_argument("--log", default=None, metavar="PATH.tlog",
                   help="append all received packets to a .tlog file")
    p.add_argument("--log-dir", default=None, metavar="DIR",
                   help="write openmbot-YYYYmmdd-HHMMSS.tlog in DIR")
    p.add_argument("--no-timesync", action="store_true",
                   help="do not send TIMESYNC requests (default: one per second, reports offset and RTT)")
    p.add_argument("--replay", default=None, metavar="PATH.tlog",
                   help="inspect a .tlog file offline instead of listening")
    return p


def _snapshot(elapsed: float, tracker: RateTracker, last_msgs: dict, timesync=None) -> dict:
    """Build one per-second record: rates plus summaries of last messages."""
    rates = tracker.rates(time.monotonic())
    types = {}
    for msg_type, rate in rates.items():
        entry = {"rate_hz": rate}
        if msg_type in last_msgs:
            entry["summary"] = summarize(last_msgs[msg_type])
        types[msg_type] = entry
    record = {"elapsed_s": round(elapsed, 3), "types": types}
    if timesync is not None and timesync.summary() is not None:
        record["timesync"] = timesync.summary()
    return record


def _emit_text(rates: dict, last_msgs: dict, out, timesync=None) -> None:
    """Print one line per message type: name, rate in Hz, summary."""
    if timesync is not None and timesync.summary() is not None:
        info = timesync.summary()
        print(f"{'TIMESYNC':16s} offset={info['offset_us']}us rtt={info['rtt_us']}us n={info['samples']}",
              file=out, flush=True)
    for msg_type, rate in rates.items():
        summary = summarize(last_msgs[msg_type]) if msg_type in last_msgs else ""
        print(f"{msg_type:16s} {rate:6.1f} Hz  {summary}", file=out, flush=True)


def monitor(argv=None, out=None):
    """Run the monitor loop.

    Returns the JSON records for a bounded run so tests can inspect them.
    Unbounded runs stream output without retaining the records.
    """
    args = build_parser().parse_args(argv)
    out = out if out is not None else sys.stdout

    log_path = _resolve_log_path(args)
    writer = None
    if log_path is not None:
        writer = TlogWriter(log_path)
        print(f"logging MAVLink packets to {log_path}", file=out, flush=True)

    mav = mavutil.mavlink_connection(
        args.listen, source_system=GCS_SYS_ID, source_component=GCS_COMP_ID
    )

    tracker = RateTracker(window_s=1.0)
    timesync = None if args.no_timesync else TimesyncTracker()
    last_sync_request = 0.0
    last_msgs: dict = {}
    records: list = []
    start = time.monotonic()
    deadline = None if args.seconds is None else start + args.seconds
    last_emit = start
    try:
        while True:
            now = time.monotonic()
            if deadline is not None and now >= deadline:
                break
            # Never block past the deadline: cap the receive timeout.
            timeout = 0.2
            if deadline is not None:
                timeout = min(timeout, deadline - now)
            try:
                msg = mav.recv_match(blocking=True, timeout=timeout)
            except (mavlink2.MAVError, ConnectionResetError):
                # Windows can report an unreachable UDP telemetry peer on a subsequent receive.
                msg = None
            if timesync is not None and now - last_sync_request >= 1.0:
                last_sync_request = now
                try:
                    mav.mav.timesync_send(0, timesync.request(time.monotonic_ns()))
                except OSError:
                    pass
            if msg is not None:
                name = msg.get_type()
                if name == "TIMESYNC" and timesync is not None:
                    timesync.reply(msg.tc1, msg.ts1, time.monotonic_ns())
                tracker.add(name, time.monotonic())
                last_msgs[name] = msg
                if writer is not None:
                    writer.write(msg.get_msgbuf(), int(time.time() * 1e6))
            now = time.monotonic()
            if now - last_emit >= 1.0:
                if args.as_json:
                    record = _snapshot(now - start, tracker, last_msgs, timesync)
                    if deadline is not None:
                        records.append(record)
                    print(json.dumps(record), file=out, flush=True)
                else:
                    _emit_text(tracker.rates(now), last_msgs, out, timesync)
                last_emit = now
        now = time.monotonic()
        if now - last_emit > 0.0:
            if args.as_json:
                record = _snapshot(now - start, tracker, last_msgs, timesync)
                records.append(record)
                print(json.dumps(record), file=out, flush=True)
            else:
                _emit_text(tracker.rates(now), last_msgs, out, timesync)
    except KeyboardInterrupt:
        pass
    finally:
        mav.close()
        if writer is not None:
            writer.close()
            print(
                f"logged {writer.packets} packets, {writer.nbytes} bytes",
                file=out, flush=True,
            )

    return records


def replay(argv=None, out=None):
    """Inspect a .tlog file offline and print per-second rate summaries.

    Uses the recorded timestamps (no real-time waiting). Returns a list
    of per-second records: {"elapsed_s": float, "types": {name: {"rate_hz":
    float, "summary": str}}}.
    """
    args = build_parser().parse_args(argv)
    out = out if out is not None else sys.stdout
    mav = mavutil.mavlink_connection(args.replay)

    counts: dict = {}
    last_msgs: dict = {}
    first_t = None
    total = 0
    while True:
        try:
            msg = mav.recv_match(blocking=False)
        except mavlink2.MAVError:
            break
        if msg is None:
            break
        name = msg.get_type()
        if name == "BAD_DATA":
            continue
        t = getattr(msg, "_timestamp", None)
        if t is None:
            continue
        if first_t is None:
            first_t = t
        key = (int(t), name)
        counts[key] = counts.get(key, 0) + 1
        last_msgs[name] = msg
        total += 1
    mav.close()

    records = []
    if counts:
        first_bucket = min(b for (b, _) in counts)
        last_bucket = max(b for (b, _) in counts)
        for bucket in range(first_bucket, last_bucket + 1):
            types = {}
            for (b, name), n in sorted(counts.items()):
                if b != bucket:
                    continue
                entry = {"rate_hz": float(n)}  # 1-second bucket
                if name in last_msgs:
                    entry["summary"] = summarize(last_msgs[name])
                types[name] = entry
            record = {"elapsed_s": float(bucket - first_bucket + 1),
                      "types": types}
            records.append(record)
            _emit_text({n: e["rate_hz"] for n, e in types.items()}, last_msgs, out)
        print(f"replayed {total} packets", file=out, flush=True)
    return records


def main(argv=None):
    """Run the CLI: --replay inspects a .tlog offline, else monitor live."""
    args = build_parser().parse_args(argv)
    if args.replay:
        return replay(argv)
    return monitor(argv)


if __name__ == "__main__":
    main()
    sys.exit(0)
