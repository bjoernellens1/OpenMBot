#!/usr/bin/env python3
"""Profile pose and transport timing from a dashboard --debug-log JSONL recording."""

import argparse
import json
import math
from collections import Counter
from pathlib import Path
from statistics import median

MAX_TAIL_BYTES = 16 * 1024 * 1024
PERCENTILES = (50, 95, 99, 100)


def percentiles(values):
    ordered = sorted(values)
    if not ordered:
        return None
    return {f"p{p}": round(ordered[max(0, math.ceil(len(ordered) * p / 100) - 1)], 2) for p in PERCENTILES}


def trace_window(path, seconds, start=None):
    """Read a bounded tail or scan to an explicit earlier window."""
    first = last = None
    records = []
    end = None if start is None else start + seconds
    with path.open("rb") as stream:
        if start is None:
            size = stream.seek(0, 2)
            stream.seek(max(0, size - MAX_TAIL_BYTES))
            if size > MAX_TAIL_BYTES:
                stream.readline()
        for line in stream:
            try:
                row = json.loads(line)
            except ValueError:
                continue  # the writer may still be completing the last record
            if not isinstance(row, dict) or not isinstance(row.get("t"), (int, float)):
                continue
            t = row["t"]
            first = t if first is None else min(first, t)
            last = t if last is None else max(last, t)
            if start is None or start <= t <= end:
                records.append(row)
            elif t > end + 0.1:
                break  # this also allows for adjacent records from different threads
    if first is None:
        raise ValueError("the trace contains no timestamped records")
    if start is None:
        end = last
        start = end - seconds
        records = [row for row in records if start <= row["t"] <= end]
    return records, max(0.0, min(last, end) - max(first, start))


def profile(records, seconds):
    pose_times, arrivals, sync_rtts, setpoints, pose_ages = [], [], [], [], []
    counts = Counter()
    previous = None
    previous_tx = None
    reboots, duplicates, reordered = 0, 0, 0
    for row in records:
        kind, msg = row.get("kind"), row.get("msg")
        if kind == "rx" and msg == "ODOMETRY" and isinstance(row.get("time_usec"), int):
            stamp = row["time_usec"]
            counts[msg] += 1
            if previous is not None:
                arrival, last_stamp = previous
                delta_us = stamp - last_stamp
                if delta_us < -1_000_000:
                    reboots += 1
                elif delta_us <= 0:
                    duplicates += delta_us == 0
                    reordered += delta_us < 0
                    continue
                else:
                    pose_times.append(delta_us / 1000)
                    arrivals.append((row["t"] - arrival) * 1000)
            previous = (row["t"], stamp)
        elif kind == "rx" and msg == "TIMESYNC" and row.get("tc1", 0) > 0:
            rtt = (row["wall"] - row["ts1"] / 1e9) * 1000
            if 0 < rtt < 2000:
                sync_rtts.append(rtt)
        elif kind == "telemetry":
            age = (row.get("stream") or {}).get("pose_age_ms")
            if age is not None:
                pose_ages.append(age)
        elif kind == "tx_setpoint":
            if row.get("vx", 0) or row.get("yaw_rate", 0):
                if previous_tx is not None:
                    setpoints.append((row["t"] - previous_tx) * 1000)
                previous_tx = row["t"]
            else:
                previous_tx = None
    return {
        "observed_seconds": round(seconds, 3),
        "pose_packets": counts["ODOMETRY"],
        "pose_packets_per_second": round(counts["ODOMETRY"] / seconds, 2) if seconds else None,
        "clock_regressions_over_1s": reboots,
        "duplicate_pose_packets": duplicates,
        "reordered_pose_packets": reordered,
        "device_pose_interval_ms": percentiles(pose_times),
        "host_receive_interval_ms": percentiles(arrivals),
        "timesync_round_trip_ms": percentiles(sync_rtts),
        "sampled_pose_age_ms": percentiles(pose_ages),
        "moving_setpoint_send_interval_ms": percentiles(setpoints),
        "device_nominal_interval_ms": round(median(pose_times), 2) if pose_times else None,
    }


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("trace", type=Path)
    parser.add_argument("--seconds", type=float, default=25.0)
    parser.add_argument("--start", type=float, help="host monotonic seconds in the trace; otherwise take the tail")
    args = parser.parse_args()
    if not math.isfinite(args.seconds) or args.seconds <= 0 or (args.start is not None and not math.isfinite(args.start)):
        parser.error("window start must be finite and duration must be positive")
    try:
        records, seconds = trace_window(args.trace, args.seconds, args.start)
    except (OSError, ValueError) as exc:
        parser.error(str(exc))
    if not records:
        parser.error("no records in the requested window")
    print(json.dumps(profile(records, seconds), indent=2))


if __name__ == "__main__":
    main()
