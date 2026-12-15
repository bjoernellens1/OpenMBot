"""Read the result of the on-device SLAM bench (OPENMBOT_SLAM_BENCH image, docs/SLAM.md "On-device bench") and print it as JSON.

Read-only: one authenticated OTA-channel session (port 7448, same PSK handshake as scripts/ota_wifi.py), op 0x12 (and STATE). It never
uploads, confirms, reboots or arms anything. Rollback is a separate step: scripts/robot_recover.py --host H (the Link TCP REBOOT).

    python3 scripts/slam_bench_read.py --host 10.42.0.230 --key ~/.config/openmbot/link.key [--state]
"""

import argparse
import json
import struct
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from scripts import ota_wifi  # noqa: E402

OP_SLAM_BENCH = 0x12
STATES = {0: "waiting", 1: "running", 2: "done", 3: "skipped (boot is not pending verification)"}
MAGIC = 0x31424C53          # "SLB1"
# PH_FIT phase timing = time spent in the fit phase of slam_step (not slam_fit_run alone)
PHASES = ("idle", "asm", "starts", "fit", "select", "frame", "head", "integ", "merge")   # integ = EKF update
HEAD = ("magic version done reps cpu_hz core atomic overhead_cycles records step_calls steps_recorded timing_dropped add_max_cycles "
        "sweep0_cycles sweep1_cycles sweep2_cycles drive_cycles total_cycles ring_overflow ring_dropped ring_full "
        "sweeps closures rejected merged lines fwd_updates walls digest").split()
FLOATS = ("x", "y", "yaw")
TAIL = "heap_largest_before heap_largest_after stack_total stack_hwm_before stack_hwm_after".split()
STAT = ("count", "median", "p95", "max", "mean")
N_WALLS = 12
SIZE = 4 * (len(HEAD) + 3 + len(TAIL) + 5 * (1 + len(PHASES)) + 6 * N_WALLS)    # sizeof(slam_bench_result_t)


def decode(blob):
    """Result struct (slam_bench.h) -> dict. Raises ValueError on a wrong size or magic."""
    if len(blob) != SIZE:
        raise ValueError("bench result is %d bytes, expected %d" % (len(blob), SIZE))
    words = struct.unpack("<%dI" % (len(HEAD)), blob[:4 * len(HEAD)])
    out = dict(zip(HEAD, words))
    if out["magic"] != MAGIC or out["version"] != 1:
        raise ValueError("not a SLAM bench result (magic %#x, version %d)" % (out["magic"], out["version"]))
    pos = 4 * len(HEAD)
    out.update(zip(FLOATS, struct.unpack_from("<3f", blob, pos)))
    pos += 12
    out.update(zip(TAIL, struct.unpack_from("<%dI" % len(TAIL), blob, pos)))
    pos += 4 * len(TAIL)
    stats = [dict(zip(STAT, struct.unpack_from("<5I", blob, pos + 20 * i))) for i in range(1 + len(PHASES))]
    pos += 20 * len(stats)
    out["step_cycles"] = stats[0]
    out["phase_step_cycles"] = {name: stats[1 + i] for i, name in enumerate(PHASES)}
    walls = []
    for i in range(min(out["walls"], N_WALLS)):
        x0, y0, x1, y1, k, obs = struct.unpack_from("<4f2i", blob, pos + 24 * i)
        walls.append({"x0": x0, "y0": y0, "x1": x1, "y1": y1, "k": k, "obs": obs})
    out["wall_list"] = walls
    out["cpu_mhz"] = out["cpu_hz"] / 1e6
    out["digest"] = "%08x" % out["digest"]
    out["us_per_cycle"] = 1e6 / out["cpu_hz"] if out["cpu_hz"] else None
    return out


def read(host, key, port=ota_wifi.PORT, state_only=False):
    """(bench state byte or None, running partition label, pending verify, result dict or None) from the robot.
    state_only: just the OTA STATE (works on any image, e.g. the confirmed slot after the rollback)."""
    session = ota_wifi.Session.connect(host, key, port)
    try:
        extra = None if state_only else session.call(bytes((OP_SLAM_BENCH,)))
        label, pending = session.state()
    finally:
        session.close()
    if extra is None:
        return None, label, pending, None
    return extra[0], label, pending, (decode(bytes(extra[1:])) if extra[0] == 2 else None)


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--host", default="10.42.0.230")
    ap.add_argument("--key", default="~/.config/openmbot/link.key")
    ap.add_argument("--state", action="store_true", help="only the running partition and pending-verify flag (any image)")
    args = ap.parse_args(argv)
    key = ota_wifi.load_key(args.key)
    try:
        state, label, pending, result = read(args.host, key, state_only=args.state)
    except (ota_wifi.OtaError, OSError, ConnectionError, ValueError) as error:
        raise SystemExit("read failed: %s" % error)
    print(json.dumps({"running_partition": label, "pending_verify": pending, "bench_state": STATES.get(state, state) if state is not None else None, "result": result},
                     indent=2))


if __name__ == "__main__":
    main()
