#!/usr/bin/env python3
"""Host cost attribution of the C SLAM pipeline (docs/SLAM.md, "Host cost attribution").

    python3 scripts/slam_attr.py report [--reps 200] [--cpu 4]       # exclusive host time + operation / libm counts per sub-path
    python3 scripts/slam_attr.py parity SRC_DIR [SRC_DIR2]           # full-state (x and all of P) parity of a modified slam_core.c /
                                                                      # slam_pipeline.c against this tree (or against SRC_DIR2)

The instrumentation is firmware/core/slam/slam_attr.h (compiled only with -DSLAM_ATTR, empty macros otherwise: the default objects are
byte-identical to an uninstrumented tree, checked by tests/test_slam_attr.py). Host time does not transfer to the ESP32 (160 MHz, soft libm,
PSRAM state); the operation and libm-call counts do. The replayed input is the frozen bench fixture firmware/core/slam/slam_bench_data.h.
"""

import argparse
import json
import platform
import re
import shutil
import struct
import subprocess
import sys
import tempfile
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT / "scripts"))
import slam_c_qualify as Q  # noqa: E402

SRC = Q.SRC
FIXTURE = SRC / "slam_bench_data.h"
FLAGS = [f for f in Q.STRICT]
DEVICE_BENCH_GEOMETRY = Q.sonar_geom_flags(Q.HISTORICAL_SONAR_GEOMETRY_M)
HOST_SUPPORTED = sys.platform == "linux" and platform.machine().lower() in {"x86_64", "amd64"}


def _compile(out, name, src_file, extra, srcdirs):
    obj = Path(out) / (name + ".o")
    subprocess.run(["gcc", *FLAGS, "-DSLAM_ATTR", *extra, *sum((["-I", str(d)] for d in srcdirs), []), "-c", str(src_file), "-o", str(obj)], check=True)
    return str(obj)


def build_attr(out, src=SRC, harness=False):
    """Instrumented binary. src: directory with slam_core.c / slam_pipeline.c (headers always come from firmware/core/slam).
    harness=False: the replay driver tests/slam_attr_host.c; True: tests/slam_pipeline_harness.c (prints the full-state hash)."""
    if not HOST_SUPPORTED:
        raise RuntimeError("SLAM attribution uses the Linux x86-64 timestamp counter")
    out = Path(out)
    out.mkdir(parents=True, exist_ok=True)
    inc = [src, SRC] if Path(src) != SRC else [SRC]
    objs = [
        _compile(out, "slam_core", Path(src) / "slam_core.c", (), inc),
        _compile(out, "slam_pipeline", Path(src) / "slam_pipeline.c", () if harness else DEVICE_BENCH_GEOMETRY, inc),
    ]
    objs.append(_compile(out, "slam_attr_globals", ROOT / "tests" / "slam_attr_globals.c", [], inc))
    drv = ROOT / "tests" / ("slam_pipeline_harness.c" if harness else "slam_attr_host.c")
    obj = out / "driver.o"
    subprocess.run(["gcc", "-std=c11", "-O2", "-Wall", "-Wextra", "-Werror", "-DSLAM_ATTR", "-I", str(SRC), "-c", str(drv), "-o", str(obj)], check=True)
    exe = out / ("harness_attr" if harness else "attr")
    subprocess.run(["gcc", "-o", str(exe), str(obj), *objs, "-lm"], check=True)
    return exe


def run_attr(exe, reps, timed, cpu=None):
    cmd = ([] if cpu is None or not shutil.which("taskset") else ["taskset", "-c", str(cpu)]) + [str(exe), str(reps), str(int(timed))]
    return json.loads(subprocess.run(cmd, capture_output=True, text=True, check=True, timeout=900).stdout)


# -- report -------------------------------------------------------------------------------------------------------------------------
def fmt_lib(d):
    return " ".join(f"{k}:{v:g}" for k, v in sorted(d.items())) or "-"


def report(reps, cpu):
    with tempfile.TemporaryDirectory() as tmp:
        exe = build_attr(tmp)
        on = run_attr(exe, reps, True, cpu)
        off = run_attr(exe, reps, False, cpu)
    lines = [f"fixture records {on['records']}, reps {reps}, tsc/ns {on['tsc_per_ns']}, mark overhead {on['mark_overhead_tsc']} tsc, "
             f"pose {on['pose']}, sweeps {on['sweeps']}, fwd_updates {on['fwd_updates']}", "", "## step categories (mean per step over all replays; inclusive median from the unmarked run)", "",
             "| category | steps | incl median ns | exclusive ns per step by section | libm calls per step | counters per step |", "|---|---|---|---|---|---|"]
    for k, v in on["categories"].items():
        sec = ", ".join(f"{s} {x['ns']:g}" for s, x in v["sections_mean_ns"].items() if x["ns"] >= 1)
        lib = {}
        for x in v["sections_mean_ns"].values():
            for f, n in x["lib"].items():
                lib[f] = lib.get(f, 0) + n
        cnt = " ".join(f"{a}:{b:g}" for a, b in v["counters_mean"].items())
        lines.append(f"| {k} | {v['steps']} | {off['categories'][k]['incl_median_ns']:g} | {sec or '-'} | {fmt_lib({a: round(b, 2) for a, b in lib.items()})} | {cnt or '-'} |")
    lines += ["", "## per sweep bucket (totals of one replay)", ""]
    for b in on["buckets"]:
        lib = {}
        for name, x in b["sections"].items():
            if name == "outside":                                   # the replay driver's own quaternion maths
                continue
            for f, n in x["lib"].items():
                lib[f] = lib.get(f, 0) + n
        lines.append(f"### {b['name']}")
        lines.append("| section | calls | exclusive ns | libm |\n|---|---|---|---|")
        for s, x in b["sections"].items():
            lines.append(f"| {s} | {x['calls']} | {x['ns']:g} | {fmt_lib(x['lib'])} |")
        lines.append(f"\nlibm total: {fmt_lib(lib)}\n\ncounters: {b['counters']}\n")
    print("\n".join(lines))
    return on, off


# -- parity -------------------------------------------------------------------------------------------------------------------------
def fixture_events():
    recs = [tuple(map(int, m)) for m in re.findall(r"\{(-?\d+), (-?\d+), (-?\d+), (\d+)\}", FIXTURE.read_text())]
    t0, dt = (int(re.search(rf"{n} (\d+)u", FIXTURE.read_text()).group(1)) for n in ("SLAM_BENCH_T0_US", "SLAM_BENCH_DT_US"))
    ev, t = [], t0
    for x, y, yaw, r in recs:
        if r == 65535:
            ev.append(("B",) if x == 1 else ("E",))
        else:
            ev.append(Q.odo_sample(t, x * 0.001, y * 0.001, yaw * 1e-4, r * 0.001 if r else None))
            t += dt
    return ev


def state_run(exe, events):
    """-> (N, x[N], P[N, N]) after the replay, from the instrumented harness (SLAM_STATE_DUMP)."""
    with tempfile.TemporaryDirectory() as tmp:
        dump = Path(tmp) / "state.bin"
        env = {"SLAM_STATE_DUMP": str(dump), "PATH": "/usr/bin:/bin"}
        p = subprocess.run([str(exe)], input=Q.stream_text(events), capture_output=True, text=True, env=env, timeout=900)
        if p.returncode != 0 or p.stderr.strip():
            raise RuntimeError(p.stderr[-1000:])
        b = dump.read_bytes()
    n = struct.unpack_from("<i", b)[0]
    x = np.frombuffer(b, "<f4", n, 4)
    P = np.frombuffer(b, "<f4", n * n, 4 + 4 * n).reshape(n, n)
    return n, x.copy(), P.copy(), p.stdout


def parity(src_new, src_ref=SRC, cases=("fixture", "laps", "lroom")):
    res = {}
    with tempfile.TemporaryDirectory() as tmp:
        ref = build_attr(Path(tmp) / "ref", src_ref, harness=True)
        new = build_attr(Path(tmp) / "new", src_new, harness=True)
        for case in cases:
            ev = fixture_events() if case == "fixture" else Q.record_drive(case, 0)[0]
            nr, xr, Pr, outr = state_run(ref, ev)
            nn, xn, Pn, outn = state_run(new, ev)
            same = (nr == nn and xr.tobytes() == xn.tobytes() and Pr.tobytes() == Pn.tobytes())
            res[case] = dict(N=nr, bit_exact=same, stdout_equal=outr == outn, max_dx=float(np.abs(xr - xn).max()) if nr == nn else None,
                             max_dP=float(np.abs(Pr - Pn).max()) if nr == nn else None, P_symmetric_new=bool(np.array_equal(Pn, Pn.T)), events=len(ev))
    return res


def main():
    ap = argparse.ArgumentParser()
    sub = ap.add_subparsers(dest="cmd", required=True)
    r = sub.add_parser("report")
    r.add_argument("--reps", type=int, default=200)
    r.add_argument("--cpu", type=int, default=None)
    p = sub.add_parser("parity")
    p.add_argument("src_new")
    p.add_argument("src_ref", nargs="?", default=str(SRC))
    a = ap.parse_args()
    if not HOST_SUPPORTED:
        ap.error("SLAM attribution requires a Linux x86-64 host")
    if a.cmd == "report":
        report(a.reps, a.cpu)
    else:
        print(json.dumps(parity(Path(a.src_new), Path(a.src_ref)), indent=1))


if __name__ == "__main__":
    main()
