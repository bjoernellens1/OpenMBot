"""Bounded Zero-Shot MuJoCo -> Gazebo Harmonic/DART Sim2Sim Cross-Check for Tier 1 FP32 Policies.

Evaluates frozen MuJoCo-distilled FP32 kernels (ZERO retraining, ZERO Gazebo-specific tuning)
inside the existing `localhost/openmbot-gazebo:motor` (Gazebo Sim 8 / DART + C++ motor.cc) container:
  1. Traction FP32 (`traction_fp32.py`, 320 B) on Gazebo DART `office` & `sand` surfaces
     across `full_throttle`, `split_traction`, and `hard_corners` vs `direct` & `adaptive-grip`.
  2. Stuck/Slip FP32 (`stuck_logic.c + stuck_fp32.h`, 1,192 B C99) replaying recorded Gazebo DART
     `full_throttle` (free cruise), `wall_approach` (wall stall), and `left_wheel_chock` (snag).
  3. Tracking FP32 (`track_fp32`, 424 B residual) on Gazebo DART `A-detour` vs `A-detour-fp32`
     with full `GroundESKF` + `NavStack` + sonar obstacle avoidance.

Runs containers in parallel with isolated `GZ_PARTITION` & `ROS_DOMAIN_ID`.
Simulation-only cross-validation; zero physical actuation.
"""
from __future__ import annotations

import argparse
from concurrent.futures import ThreadPoolExecutor
import ctypes
import json
import math
import os
from pathlib import Path
import shutil
import subprocess
import tempfile
import time

import numpy as np

from openmbot.model.mbot2_spec import WHEEL_RADIUS_M, WHEEL_TRACK_M
from sim.gazebo.replay import read_segments

ROOT = Path(__file__).resolve().parents[2]
IMAGE = "localhost/openmbot-gazebo:motor"


def _run_grip_surface(surface: str, controllers: list[str], manoeuvres: list[str],
                      out_dir: Path, seed: int = 42) -> dict:
    """Launch one isolated Gazebo DART container for `surface` and run all (manoeuvre, controller) pairs."""
    cname = f"openmbot-s2s-{surface}-s{seed}-{os.getpid()}-{int(time.time() * 10) % 10000}"
    sdir = out_dir / f"grip_{surface}"
    sdir.mkdir(parents=True, exist_ok=True)
    dev_args = ["--device", "/dev/dri/renderD128"] if Path("/dev/dri/renderD128").exists() else []
    cmd = [
        "podman", "run", "--name", cname, "-d", "--security-opt", "label=disable", *dev_args,
        "-e", f"GZ_PARTITION={cname}",
        "-e", f"ROS_DOMAIN_ID={40 + (abs(hash(cname)) % 50)}",
        "-v", f"{ROOT}:/work:ro",
        "-v", f"{sdir}:/data",
        "-w", "/work",
        IMAGE,
        "bash", "-c",
        f"source /opt/ros/jazzy/setup.bash && "
        f"PYTHONPATH=/work python3 -m sim.gazebo.generate /data/world.sdf --limit-fixtures --surface {surface} && "
        f"exec gz sim -s -r -v 2 --seed {seed} --headless-rendering /data/world.sdf",
    ]
    subprocess.run(cmd, check=True, stdout=subprocess.DEVNULL)
    results = {}
    try:
        # Wait for Gazebo pose topic
        ready = False
        for _ in range(45):
            r = subprocess.run(
                ["podman", "exec", cname, "bash", "-c",
                 "source /opt/ros/jazzy/setup.bash; gz topic -l 2>/dev/null | grep -q /world/bench/pose/info"],
                capture_output=True,
            )
            if r.returncode == 0:
                ready = True
                break
            time.sleep(1.0)
        if not ready:
            raise RuntimeError(f"Gazebo server failed to start for surface={surface}")

        for man in manoeuvres:
            results[man] = {}
            for ctrl in controllers:
                base = f"{surface}_{man}_{ctrl}"
                parsed = None
                for attempt in range(2):
                    (sdir / f"{base}.jsonl").unlink(missing_ok=True)
                    r = subprocess.run(
                        ["podman", "exec", "-e", "PYTHONPATH=/work", cname, "bash", "-c",
                         f"source /opt/ros/jazzy/setup.bash && "
                         f"python3 -m sim.gazebo.bench --limits --manoeuvre {man} --surface-label {surface} "
                         f"--warmup 2.0 --control-profile {ctrl} --out /data/{base}.jsonl"],
                        capture_output=True, text=True, timeout=160,
                    )
                    txt = r.stdout
                    if "{" in txt and "}" in txt and (r.returncode == 0 or r.returncode == 139):
                        try:
                            parsed = json.loads(txt[txt.index("{"):txt.rindex("}") + 1])[man]
                            break
                        except Exception:
                            pass
                    if attempt == 1:
                        raise RuntimeError(
                            f"Gazebo bench failed for {base} (rc={r.returncode}): {r.stderr[-300:]}"
                        )
                    time.sleep(0.5)
                assert parsed is not None
                parsed["trace"] = str(sdir / f"{base}.jsonl")
                results[man][ctrl] = parsed
                print(
                    f"  [Gazebo {surface:6s} | {man:16s} | {ctrl:20s}] "
                    f"slip95={parsed['wheel_slip_p95_m_s']:.3f}m/s "
                    f"yaw={abs(parsed['yaw_net_deg']):4.1f}deg "
                    f"travel={parsed['chassis_travel_m']:5.3f}m "
                    f"nose={parsed['peak_nose_up_deg']:4.1f}deg"
                )
    finally:
        subprocess.run(["podman", "rm", "-f", cname], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    return results


def _run_nav_trial(trial: str, out_dir: Path, seed: int = 42) -> dict:
    """Launch one isolated Gazebo DART container and run one `sim/gazebo/nav.py` trial."""
    cname = f"openmbot-s2s-nav-{trial}-{os.getpid()}"
    tdir = out_dir / f"nav_{trial}"
    tdir.mkdir(parents=True, exist_ok=True)
    dev_args = ["--device", "/dev/dri/renderD128"] if Path("/dev/dri/renderD128").exists() else []
    cmd = [
        "podman", "run", "--name", cname, "-d", "--security-opt", "label=disable", *dev_args,
        "-e", f"GZ_PARTITION={cname}",
        "-e", f"ROS_DOMAIN_ID={110 + (abs(hash(cname)) % 60)}",
        "-v", f"{ROOT}:/work:ro",
        "-v", f"{tdir}:/data",
        "-w", "/work",
        IMAGE,
        "bash", "-c",
        f"source /opt/ros/jazzy/setup.bash && "
        f"PYTHONPATH=/work python3 -m sim.gazebo.nav world detour /data/world.sdf && "
        f"exec gz sim -s -r -v 2 --seed {seed} --headless-rendering /data/world.sdf",
    ]
    subprocess.run(cmd, check=True, stdout=subprocess.DEVNULL)
    try:
        ready = False
        for _ in range(45):
            r = subprocess.run(
                ["podman", "exec", cname, "bash", "-c",
                 "source /opt/ros/jazzy/setup.bash; gz topic -l 2>/dev/null | grep -q /world/bench/pose/info"],
                capture_output=True,
            )
            if r.returncode == 0:
                ready = True
                break
            time.sleep(1.0)
        if not ready:
            raise RuntimeError(f"Gazebo nav server failed to start for {trial}")
        r_nav = subprocess.run(
            ["podman", "exec", "-e", "PYTHONPATH=/work", cname, "bash", "-c",
             f"source /opt/ros/jazzy/setup.bash && python3 -m sim.gazebo.nav run {trial} /data --seed {seed}"],
            capture_output=True, text=True, timeout=220,
        )
        res_path = tdir / "result.json"
        if not res_path.exists() or (r_nav.returncode not in (0, 139)):
            raise RuntimeError(f"Gazebo nav failed for {trial} (rc={r_nav.returncode}): {r_nav.stderr[-300:]}")
        summary = json.loads(res_path.read_text())
        print(
            f"  [Gazebo Nav | {trial:16s}] end={summary['end_reason']!r} "
            f"goals={summary['goals_reached']}/{summary['goals_total']} "
            f"err={summary['goal_error_m']:.3f}m path={summary['path_length_m']:.2f}m "
            f"contacts={summary['contact_samples']} min_clr={summary['min_clearance_m']:.3f}m "
            f"sim_s={summary['sim_s']:.1f}s"
        )
        return summary
    finally:
        subprocess.run(["podman", "rm", "-f", cname], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)


def evaluate_stuck_c_on_gazebo_traces(trace_map: dict[str, tuple[str, str]]) -> dict:
    """Replay recorded Gazebo DART traces zero-shot through compiled C99 `stuck_logic.c + stuck_fp32.h`."""
    if shutil.which("gcc") is None:
        return {"skipped": "gcc not available"}
    with tempfile.TemporaryDirectory(prefix="stuck_s2s_") as td:
        so = Path(td) / "libstuck_s2s.so"
        wrap = Path(td) / "wrap.c"
        wrap.write_text(
            f'#include "{ROOT}/firmware/core/stuck_logic.h"\n'
            'static stuck_t S;\n'
            'void s2s_reset(void) { stuck_reset(&S); }\n'
            'int s2s_step(float dt, float dl_m, float dr_m, float gyro_rps,\n'
            '             float ax_g, float ay_g, float az_g,\n'
            '             int sonar_new, float sonar_m, float *p_out) {\n'
            '    stuck_in_t in = {0};\n'
            '    in.dt_s = dt; in.dl_m = dl_m; in.dr_m = dr_m;\n'
            '    in.gyro_ok = true; in.gyro_rps = gyro_rps;\n'
            '    in.accel_ok = true; in.ax_g = ax_g; in.ay_g = ay_g; in.az_g = az_g;\n'
            '    in.sonar_new = sonar_new != 0; in.sonar_m = sonar_m;\n'
            '    stuck_state_t st = stuck_step(&S, &in);\n'
            '    for (int i = 0; i < 4; ++i) p_out[i] = S.fp32_probs[i];\n'
            '    return (int)st;\n'
            '}\n',
            encoding="utf-8",
        )
        subprocess.run(
            ["gcc", "-O2", "-shared", "-fPIC", "-Wall", "-Wextra", "-Werror",
             f"-I{ROOT}/firmware/core",
             str(ROOT / "firmware/core/stuck_logic.c"), str(wrap), "-o", str(so), "-lm"],
            check=True,
        )
        lib = ctypes.CDLL(str(so))
        lib.s2s_reset.argtypes = []
        lib.s2s_step.argtypes = [
            ctypes.c_float, ctypes.c_float, ctypes.c_float, ctypes.c_float,
            ctypes.c_float, ctypes.c_float, ctypes.c_float,
            ctypes.c_int, ctypes.c_float, ctypes.POINTER(ctypes.c_float),
        ]
        lib.s2s_step.restype = ctypes.c_int

        out = {}
        for label, (path_str, seg_name) in trace_map.items():
            segs = dict(read_segments(Path(path_str)))
            if seg_name not in segs:
                continue
            seg = segs[seg_name]
            cmds = [(t, v) for t, v in sorted(seg["command"]) if v is not None]
            wheels = sorted(seg["wheels"], key=lambda r: r[0])
            imu = sorted(seg["imu"], key=lambda r: r[0])
            sonar = sorted(seg.get("sonar", []), key=lambda r: r[0])
            if len(wheels) < 5 or len(imu) < 5 or not cmds:
                continue

            wt = np.array([r[0] for r in wheels])
            wl_pos = np.array([r[1][0][0] * WHEEL_RADIUS_M for r in wheels])
            wr_pos = np.array([r[1][1][0] * WHEEL_RADIUS_M for r in wheels])
            it = np.array([r[0] for r in imu])
            iax = np.array([r[1][0][0] for r in imu])
            iay = np.array([r[1][0][1] for r in imu])
            iaz = np.array([r[1][0][2] for r in imu])
            igz = np.array([r[1][1][2] for r in imu])
            ct = np.array([r[0] for r in cmds])
            cv = np.array([r[1][0] for r in cmds])
            cw = np.array([r[1][1] for r in cmds])
            st_arr = np.array([r[0] for r in sonar]) if sonar else np.array([])

            lib.s2s_reset()
            probs = (ctypes.c_float * 4)()
            states = []
            max_p_stuck = 0.0
            max_p_slip = 0.0
            s_idx = 0
            for k in range(1, len(wt)):
                t0, t1 = float(wt[k - 1]), float(wt[k])
                dt = max(0.005, min(0.05, t1 - t0))
                dl = float(wl_pos[k] - wl_pos[k - 1])
                dr = float(wr_pos[k] - wr_pos[k - 1])
                # Window mean IMU over (t0, t1]
                lo = int(np.searchsorted(it, t0, side="right"))
                hi = int(np.searchsorted(it, t1, side="right"))
                if hi <= lo:
                    ii = int(np.clip(lo, 0, len(it) - 1))
                    ax, ay, az, gz = float(iax[ii]), float(iay[ii]), float(iaz[ii]), float(igz[ii])
                else:
                    ax = float(np.mean(iax[lo:hi]))
                    ay = float(np.mean(iay[lo:hi]))
                    az = float(np.mean(iaz[lo:hi]))
                    gz = float(np.mean(igz[lo:hi]))
                # Latest sonar sample arriving in (t0, t1]
                s_new, s_m = 0, 0.0
                while s_idx < len(st_arr) and st_arr[s_idx] <= t1:
                    val = sonar[s_idx][1]
                    if val is not None and val > 0.0:
                        s_new, s_m = 1, float(val)
                    s_idx += 1

                # Gazebo FLU (+x fwd, +y left, +z up +9.81g, +gz CCW):
                # stuck_logic expects +x fwd, gyro_rps CCW, g in chip axes (norm ~1g)
                s_val = lib.s2s_step(
                    dt, dl, dr, gz,
                    ax / 9.81, ay / 9.81, az / 9.81,
                    s_new, s_m, probs,
                )
                ci = int(np.searchsorted(ct, t1, side="right")) - 1
                v_c = float(cv[ci]) if ci >= 0 else 0.0
                w_c = float(cw[ci]) if ci >= 0 else 0.0
                if abs(v_c) >= 0.02 or abs(w_c) >= 0.05:
                    states.append(int(s_val))
                    max_p_stuck = max(max_p_stuck, float(probs[2]))
                    max_p_slip = max(max_p_slip, float(probs[1]))

            n_tot = max(1, len(states))
            frac_fault = sum(1 for s in states if s != 0) / n_tot
            frac_stuck = sum(1 for s in states if s == 2) / n_tot
            frac_slip = sum(1 for s in states if s == 1) / n_tot
            out[label] = {
                "ticks": len(states),
                "fault_frac": round(frac_fault, 4),
                "slip_frac": round(frac_slip, 4),
                "stuck_frac": round(frac_stuck, 4),
                "max_p_stuck": round(max_p_stuck, 4),
                "max_p_slip": round(max_p_slip, 4),
            }
            print(
                f"  [Gazebo -> C99 stuck_fp32 | {label:22s}] ticks={len(states):3d} "
                f"fault={frac_fault:.3f} slip={frac_slip:.3f} stuck={frac_stuck:.3f} "
                f"max_p_stuck={max_p_stuck:.3f} max_p_slip={max_p_slip:.3f}"
            )
        return out


def main():
    ap = argparse.ArgumentParser(description="Zero-shot MuJoCo -> Gazebo Harmonic/DART sim2sim validation pass")
    ap.add_argument("--out-dir", type=Path, default=Path("/tmp/openmbot_gazebo_s2s"))
    ap.add_argument("--json", type=Path, default=Path("/tmp/openmbot_gazebo_s2s/results.json"))
    ap.add_argument("--seed", type=int, default=42)
    args = ap.parse_args()
    args.out_dir.mkdir(parents=True, exist_ok=True)

    print("Running Zero-Shot MuJoCo -> Gazebo Harmonic/DART Sim2Sim Validation Pass (4 parallel containers)...")
    t0 = time.monotonic()
    with ThreadPoolExecutor(max_workers=4) as ex:
        f_office = ex.submit(
            _run_grip_surface, "office",
            ["direct", "traction-fp32-direct", "traction-fp32", "adaptive-grip"],
            ["full_throttle", "split_traction", "hard_corners", "wall_approach", "left_wheel_chock"],
            args.out_dir, args.seed,
        )
        f_sand = ex.submit(
            _run_grip_surface, "sand",
            ["direct", "traction-fp32-direct", "traction-fp32", "adaptive-grip"],
            ["full_throttle", "split_traction", "hard_corners"],
            args.out_dir, args.seed,
        )
        f_nav_base = ex.submit(_run_nav_trial, "A-detour", args.out_dir, args.seed)
        f_nav_fp32 = ex.submit(_run_nav_trial, "A-detour-fp32", args.out_dir, args.seed)

        grip_office = f_office.result()
        grip_sand = f_sand.result()
        nav_base = f_nav_base.result()
        nav_fp32 = f_nav_fp32.result()

    print("\nReplaying Gazebo DART traces zero-shot through C99 stuck_logic.c + stuck_fp32.h:")
    stuck_res = evaluate_stuck_c_on_gazebo_traces({
        "office_free_cruise": (grip_office["full_throttle"]["direct"]["trace"], "full_throttle"),
        "sand_low_mu_drive": (grip_sand["full_throttle"]["direct"]["trace"], "full_throttle"),
        "office_wall_stall": (grip_office["wall_approach"]["direct"]["trace"], "wall_approach"),
        "office_wheel_chock": (grip_office["left_wheel_chock"]["direct"]["trace"], "left_wheel_chock"),
    })

    summary = {
        "elapsed_s": round(time.monotonic() - t0, 1),
        "seed": args.seed,
        "grip_office": grip_office,
        "grip_sand": grip_sand,
        "nav_detour_classical": nav_base,
        "nav_detour_fp32": nav_fp32,
        "stuck_c99_zero_shot": stuck_res,
    }
    args.json.parent.mkdir(parents=True, exist_ok=True)
    args.json.write_text(json.dumps(summary, indent=2), encoding="utf-8")
    print(f"\nSaved Gazebo sim2sim results to {args.json} ({summary['elapsed_s']} s)")


if __name__ == "__main__":
    main()
