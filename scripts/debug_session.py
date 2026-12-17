#!/usr/bin/env python3
"""Observe each low-level activity of the robot in isolation (docs/DEBUG.md).

    python scripts/debug_session.py                       # every subsystem, 5 s each
    python scripts/debug_session.py --only ultrasonic -n 10
    python scripts/debug_session.py --combine encoders,battery

Enters debug mode on the robot (all gates closed), then for each subsystem opens only that gate for N
seconds and records the mBuild bus (tx/rx bps, misses, latency) and the driver rows. The whole run is
one USB snippet (scripts/robot_repl.py); the robot resets afterwards, which also leaves debug mode.
Do not use it while someone is driving.
"""
import argparse
import json
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

# Gate names (firmware/core/debug_gates.c) in observation order, and the driver rows each one feeds.
GATES = {
    "encoders": ("encoders",),
    "battery": ("battery",),
    "ultrasonic": ("ultrasonic",),
    "quad_color": ("quad_color",),
    "module_lights": (),
    "mbuild_enum": (),
    "motor_frames": ("shield_motor",),
    "imu": ("imu",),
    "estimation": (),
    "recorder": (),
    "mavlink": (),
    "display": ("lcd_pins", "leds"),
    "eyes": (),
}
BUS_KEYS = ("tx_bps", "rx_bps", "misses", "late", "malformed", "sonar_max_latency_us", "encoder_max_latency_us")

SNIPPET = """
import json, time, native_core as n
GATES = %(gates)s
RUNS = %(runs)s
SECONDS = %(seconds)s
n.debug_mode(True)
for name in n.debug_gates():
    n.debug_gate(name, False)
def sample(label, names):
    for name in names:
        n.debug_gate(name, True)
    d0 = n.drivers()
    time.sleep(SECONDS)
    d1 = n.drivers()
    for name in names:
        n.debug_gate(name, False)
    bus = d1["bus"]
    row = {"label": label, "bus": {k: bus.get(k) for k in %(bus_keys)s}}
    row["bus"]["misses"] = bus["misses"] - d0["bus"]["misses"]
    rows = {}
    for gate in names:
        for drv in GATES[gate]:
            r = d1.get(drv)
            if r is not None:
                rows[drv] = {"rate_hz": r.get("rate_hz"), "errors": r.get("errors", 0) - d0[drv].get("errors", 0)}
    row["rows"] = rows
    print("RESULT " + json.dumps(row))
sample("(none)", [])
for label, names in RUNS:
    sample(label, names)
n.debug_mode(False)
print("DONE")
"""


def plan(only=None, combine=None):
    """List of (label, [gate, ...]) to observe, after the all-closed baseline."""
    if combine:
        names = [name.strip().lower() for name in combine.split(",") if name.strip()]
        unknown = [name for name in names if name not in GATES]
        if unknown:
            raise ValueError("unknown gate: " + ", ".join(unknown))
        return [("+".join(names), names)]
    if only:
        name = only.strip().lower()
        if name not in GATES:
            raise ValueError("unknown gate: " + name)
        return [(name, [name])]
    return [(name, [name]) for name in GATES]


def build_snippet(runs, seconds):
    return SNIPPET % {
        "gates": json.dumps({k: list(v) for k, v in GATES.items()}),
        "runs": json.dumps(runs),
        "seconds": json.dumps(seconds),
        "bus_keys": json.dumps(BUS_KEYS),
    }


def parse(output):
    return [json.loads(line[7:]) for line in output.splitlines() if line.startswith("RESULT ")]


def format_table(results):
    head = ("gate", "tx_bps", "rx_bps", "misses", "late", "sonar_us", "enc_us", "driver rows (rate_hz, errors)")
    lines = [head]
    for result in results:
        bus = result["bus"]
        rows = ", ".join("%s %.1f/%d" % (name, row["rate_hz"] or 0.0, row["errors"]) for name, row in result["rows"].items())
        lines.append((result["label"], bus["tx_bps"], bus["rx_bps"], bus["misses"], bus["late"],
                      bus["sonar_max_latency_us"], bus["encoder_max_latency_us"], rows or "-"))
    widths = [max(len(str(line[i])) for line in lines) for i in range(len(head) - 1)]
    return "\n".join(
        "  ".join(str(cell).ljust(widths[i]) if i < len(widths) else str(cell) for i, cell in enumerate(line))
        for line in lines)


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--device", default="/dev/ttyUSB0")
    ap.add_argument("-n", "--seconds", type=float, default=5.0, help="observation time per subsystem")
    ap.add_argument("--only", help="observe just this gate: " + ", ".join(GATES))
    ap.add_argument("--combine", help="observe these gates together, comma separated")
    args = ap.parse_args(argv)
    try:
        runs = plan(args.only, args.combine)
    except ValueError as error:
        ap.error(str(error))
    from scripts.robot_repl import run

    timeout = args.seconds * (len(runs) + 1) + 30
    out, err = run(args.device, build_snippet(runs, args.seconds), timeout)
    results = parse(out)
    if results:
        print(format_table(results))
    if err or "DONE" not in out:
        sys.stderr.write(err or out)
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(main())
