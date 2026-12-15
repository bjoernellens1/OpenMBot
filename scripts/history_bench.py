"""Synthetic stream, compression ratio and encode cost of the history v2 codec (docs/HISTORY.md).

Compiles firmware/core/history_codec.h with the host C compiler through tests/history_host.c.
"""

import argparse
import ctypes
import os
import math
import pathlib
import random
import shutil
import subprocess
import tempfile

ROOT = pathlib.Path(__file__).resolve().parents[1]
ROW = 24
# Raw size of the same information in a naive fixed-width layout: what a plain struct per tick would
# cost (enc 2x4, imu 6x2, sonar 4, batt 4, pose 10x4, cmd 2x4, state 1) at the natural channel rates.
R, B, DEG = 0.0325, 0.056, math.pi / 180


def compile_host(directory=None):
    cc = shutil.which("cc") or shutil.which("gcc")
    if cc is None:
        raise RuntimeError("no host C compiler")
    directory = pathlib.Path(directory or tempfile.mkdtemp())
    library = directory / ("history_host.dll" if os.name == "nt" else "history_host.so")
    library_flags = ["-static-libgcc"] if os.name == "nt" else ["-fPIC"]
    subprocess.run([cc, "-O2", "-std=gnu99", "-Wall", "-Wextra", "-shared", *library_flags,
                    "-I", str(ROOT / "firmware/core"), "-o", str(library), str(ROOT / "tests/history_host.c")], check=True)
    lib = ctypes.CDLL(str(library))
    lib.ht_reset.argtypes = [ctypes.c_uint32, ctypes.c_uint32]
    lib.ht_run.argtypes = [ctypes.c_void_p, ctypes.c_void_p, ctypes.c_size_t, ctypes.c_uint64]
    lib.ht_run.restype = ctypes.c_int64
    lib.ht_blocks.restype = ctypes.c_uint32
    lib.ht_data.restype = ctypes.c_void_p
    return lib


def synthetic(seconds=(60, 60, 30), seed=1, battery_mv=7900):
    """Robot standing still, driving (straight then arcs) and spinning, sampled on the 50 Hz grid.

    Returns (slots, rows, counts): rows are ROW-int32 lists, counts[channel] = samples that
    carry a fresh value. Channel rates: encoders 25 Hz, IMU 50 Hz, sonar 10 Hz, battery 1 Hz,
    pose 25 Hz, commands and state on change.
    """
    rng = random.Random(seed)
    still, drive, spin = seconds
    plan = [("still", still), ("drive", drive), ("spin", spin)]
    enc = [0, 0]
    pose = [0.0, 0.0, 0.0]  # x, y, yaw (wheel odometry)
    cmd = (0, 0)
    state = 0
    held = [0] * 23
    rows, slots, counts = [], [], {"enc": 0, "imu": 0, "sonar": 0, "batt": 0, "pose": 0, "cmd": 0, "state": 0}
    tick = 0
    for phase, length in plan:
        for step in range(length * 50):
            t = step / 50.0
            if phase == "still":
                vl = vr = 0.0
                shake = 1.0
                new_cmd, new_state = (0, 0), 0
            elif phase == "drive":
                v = 0.25 * min(1.0, t / 2.0)
                turn = 0.0 if t < 20 else 0.35 * math.sin((t - 20) / 4.0)
                vl, vr = v - turn * B, v + turn * B
                shake = 6.0
                new_cmd = (int(vl / (R * 2 * math.pi) * 600) // 5 * 5, int(vr / (R * 2 * math.pi) * 600) // 5 * 5)
                new_state = 1 | (1 << 2)
            else:
                spin_rate = 2.0
                vl, vr = -spin_rate * B, spin_rate * B
                shake = 4.0
                new_cmd, new_state = (-300, 300), 1 | (1 << 2)
            row = [0] * ROW
            present = 0
            if tick % 2 == 0:  # encoders and pose at 25 Hz
                enc[0] += round(vl * 0.04 / R / DEG + rng.gauss(0, 0.15))
                enc[1] += round(vr * 0.04 / R / DEG + rng.gauss(0, 0.15))
                held[0], held[1] = enc
                present |= 1
                counts["enc"] += 1
                ds = 0.5 * (vl + vr) * 0.04
                dyaw = (vr - vl) / (2 * B) * 0.04
                pose[0] += ds * math.cos(pose[2] + dyaw / 2)
                pose[1] += ds * math.sin(pose[2] + dyaw / 2)
                pose[2] += dyaw
                held[10:20] = [round(pose[0] * 1000), round(pose[1] * 1000), round(pose[2] * 1e4),
                               round((vl + vr) / 2 * 1000), round((vr - vl) / (2 * B) * 1000),
                               round(pose[0] * 1000) + rng.randint(-1, 1), round(pose[1] * 1000),
                               round(pose[2] * 1e4), round((vr - vl) / (2 * B) * 1000), 0b10001 if phase == "still" else 0b00011]
                present |= 16
                counts["pose"] += 1
            w_dps = (vr - vl) / (2 * B) / DEG
            held[2:8] = [round(rng.gauss(0, 3 * shake / 2)), round(rng.gauss(0, 3 * shake / 2)),
                         round(w_dps * 65.5 + rng.gauss(0, 3 * shake / 2)),
                         round(rng.gauss(0, 12 * shake)), round(rng.gauss(0, 12 * shake)),
                         8192 + round(rng.gauss(0, 12 * shake))]
            present |= 2
            counts["imu"] += 1
            if tick % 5 == 0:
                held[8] = max(30, 300 + round(rng.gauss(0, 2)) if phase != "spin" else 1000 + round(rng.gauss(0, 3)))
                present |= 4
                counts["sonar"] += 1
            if tick % 50 == 0:
                held[9] = battery_mv - tick // 50 + rng.randint(-8, 8)
                present |= 8
                counts["batt"] += 1
            if new_cmd != cmd and (step % 10 == 0 or phase != "drive"):
                cmd = new_cmd
                held[20:22] = list(cmd)
                present |= 32
                counts["cmd"] += 1
            if new_state != state:
                state = new_state
                held[22] = state
                present |= 64
                counts["state"] += 1
            row[0] = present
            row[1:] = held
            rows.append(row)
            slots.append(tick)
            tick += 1
    return slots, rows, counts


def run(lib, slots, rows, repeat=1, base_us=1_000_000):
    """Encode `repeat` copies of the stream; returns (blocks bytes, ns per tick)."""
    n = len(slots)
    sa = (ctypes.c_int64 * n)(*slots)
    ra = (ctypes.c_int32 * (n * ROW))(*[v for row in rows for v in row])
    lib.ht_reset(0, 1 << 15)
    elapsed = 0
    for i in range(repeat):
        shifted = (ctypes.c_int64 * n)(*[s + i * (slots[-1] + 1) for s in slots]) if repeat > 1 else sa
        elapsed += lib.ht_run(ctypes.cast(shifted, ctypes.c_void_p), ctypes.cast(ra, ctypes.c_void_p), n, base_us)
    lib.ht_flush()
    data = ctypes.string_at(lib.ht_data(), lib.ht_blocks() * 2048)
    return data, elapsed / (n * repeat)


def report(seconds=(60, 60, 30)):
    from openmbot import history

    lib = compile_host()
    out = {}
    for name, plan in (("still", (90, 0, 0)), ("drive", (0, 90, 0)), ("spin", (0, 0, 90)), ("mixed", seconds)):
        slots, rows, counts = synthetic(plan if name != "mixed" else seconds)
        data, ns = run(lib, slots, rows, repeat=20)
        data, _ = run(lib, slots, rows)
        decoded = history.decode(data)
        raw = 8 * counts["enc"] + 12 * counts["imu"] + 4 * counts["sonar"] + 4 * counts["batt"] \
            + 40 * counts["pose"] + 8 * counts["cmd"] + 1 * counts["state"]
        duration = len(slots) / 50.0
        # Used payload bytes only (the unused block tails are zeroed and not stored in the ring).
        payload = sum(history.parse_header(data[i:i + 2048])["payload"] + 32 for i in range(0, len(data), 2048))
        out[name] = dict(seconds=duration, raw_bytes=raw, stored_bytes=payload, ring_bytes=len(data),
                         ratio=raw / payload, bytes_per_s=payload / duration, blocks=len(data) // 2048,
                         ns_per_tick=ns, samples=sum(len(c) for c in decoded.channels.values()),
                         minutes_per_mib=(1 << 20) / (len(data) / duration) / 60)
    return out


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.parse_args()
    for name, row in report().items():
        print("%-6s %5.0f s raw %7d B stored %6d B (ring %6d B) ratio %.1f  %.0f B/s stored, %.0f B/s ring  1 MiB = %.1f min  encode %.0f ns/tick"
              % (name, row["seconds"], row["raw_bytes"], row["stored_bytes"], row["ring_bytes"], row["ratio"],
                 row["bytes_per_s"], row["ring_bytes"] / row["seconds"], row["minutes_per_mib"], row["ns_per_tick"]))


if __name__ == "__main__":
    main()
