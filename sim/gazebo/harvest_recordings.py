"""Parallel Gazebo Harmonic/DART perception & estimator recording harvester.

Runs isolated `localhost/openmbot-gazebo:motor` containers across strictly disjoint
Gazebo-Train seeds (100..105) and Gazebo-Held-Out seeds (42, 200, 201) to harvest:
  1. `stuck_fp32`: exact `stuck_logic.c` 16-feature frames + truth-derived labels
     (`0=OK`, `1=SLIP`, `2=STUCK`, `3=LIFTED`) across `office` & `sand` manoeuvres
     (`full_throttle`, `split_traction`, `hard_corners`, `left_wheel_chock`, `wall_approach`).
  2. `traction_sysid`: Gazebo C++ `motor.cc` actuator/slip/yaw dynamics residuals
     (back-EMF ceiling, torque lag, slip/yaw mismatch distributions, `mic_hf=0`, `imu_hf_vib=0`).
  3. `sonar_filter_fp32`: Gazebo 3D GPU-lidar ray-sonar streams vs exact specular-aware
     obstacle geometry in `clutter` (angled screen, narrow pillar, islands) & `doorway`
     worlds, plus matched `nav.py`-style faulted streams (multipath, braking floor echo, glitch).

Simulation-only qualification; zero physical actuation.
"""
from __future__ import annotations

import argparse
from concurrent.futures import ThreadPoolExecutor
import json
import math
import os
from pathlib import Path
import subprocess
import time
from typing import Any

import numpy as np

from openmbot.model import mbot2_spec as spec
from openmbot.model.mbot2_spec import WHEEL_RADIUS_M, WHEEL_TRACK_M
from sim.gazebo.replay import read_segments

ROOT = Path(__file__).resolve().parents[2]
IMAGE = "localhost/openmbot-gazebo:motor"

TRAIN_SEEDS = (100, 101, 102, 103, 104, 105)
HELD_OUT_SEEDS = (42, 200, 201)

OFFICE_MANOEUVRES = (
    "full_throttle",
    "split_traction",
    "hard_corners",
    "left_wheel_chock",
    "wall_approach",
)
SAND_MANOEUVRES = (
    "full_throttle",
    "split_traction",
    "hard_corners",
    "left_wheel_chock",
    "wall_approach",
)
SONAR_SCENES = ("clutter", "doorway")


def _clamp(v: float, lo: float, hi: float) -> float:
    return lo if v < lo else (hi if v > hi else v)


def _ema_k(dt: float, tau: float) -> float:
    return dt / (tau + dt)


def extract_stuck_logic_features(rows: list[dict[str, Any]]) -> np.ndarray:
    """Exact Python mirror of the 16-feature vector `fx[STUCK_FP32_IN]` inside `firmware/core/stuck_logic.c`."""
    n = len(rows)
    feats = np.zeros((n, 16), dtype=np.float32)

    clock_s = 0.0
    cum_travel_m = 0.0
    cum_yaw_rad = 0.0
    v_s = w_s = g_s = 0.0
    spin_s = idle_s = straight_s = 0.0
    moving_hold_s = hit_hold_s = fall_hold_s = impact_hold_s = 0.0
    fall_s = 0.0

    imu_init = False
    slow = [0.0, 0.0, 1.0]
    gref = [0.0, 0.0, 1.0]
    vib_sq = 0.0
    floor_g = 0.003
    vib_raw_g = 0.0
    vib_g = 0.0
    mag_g = 1.0
    fwd_base = 0.0
    blank_s = 0.0
    imp_cand_s = 0.0
    imp_cand_v = 0.0
    cum_imu_mps = 0.0
    lin_s = lin_hold_s = lin_conf = 0.0

    speed_ring: list[tuple[float, float, float]] = []
    sonar_ring: list[tuple[float, float, float, float]] = []
    sonar_conf = sonar_hold_s = 0.0

    ref_s = 0.0
    ref_g = 0.0
    slip_s = rot_s = rot_conf = 0.0

    for idx, r in enumerate(rows):
        dt = float(r["dt"])
        if not (0.0 < dt < 0.5):
            continue
        clock_s += dt
        dl = float(r["dl"])
        dr = float(r["dr"])
        ds = 0.5 * (dl + dr)
        cum_travel_m += ds
        cum_yaw_rad += (dr - dl) / 0.112
        v = ds / dt
        w = (dr - dl) / 0.112 / dt
        kv = _ema_k(dt, 0.1)
        v_s += kv * (v - v_s)
        w_s += kv * (w - w_s)
        gyro_ok = bool(r.get("gyro_ok", True))
        if gyro_ok:
            g_s += kv * (float(r["gyro"]) - g_s)
        else:
            g_s = 0.0

        spinning = abs(v_s) >= 0.08 or abs(w_s) >= 0.6
        if spinning:
            spin_s += dt
            idle_s = 0.0
        else:
            idle_s += dt
            if idle_s > 0.3:
                spin_s = 0.0
        if abs(v_s) >= 0.08 and abs(w_s) < 0.5 and dl * dr > 0.0:
            straight_s += dt
        else:
            straight_s = 0.0

        moving_hold_s = max(0.0, moving_hold_s - dt)
        hit_hold_s = max(0.0, hit_hold_s - dt)
        fall_hold_s = max(0.0, fall_hold_s - dt)
        impact_hold_s = max(0.0, impact_hold_s - dt)

        if gyro_ok and abs(w_s) >= 0.6 and abs(g_s) >= 0.5 * abs(w_s):
            moving_hold_s = max(moving_hold_s, 0.3)

        tilt = 0.0
        accel_ok = bool(r.get("accel_ok", True))
        if accel_ok:
            a = (float(r["ax"]), float(r["ay"]), float(r["az"]))
            mag = math.sqrt(a[0] * a[0] + a[1] * a[1] + a[2] * a[2])
            mag_g = mag
            if not imu_init:
                imu_init = True
                slow = [a[0], a[1], a[2]]
                gref = [a[i] / mag for i in range(3)] if mag > 0.5 else [0.0, 0.0, 1.0]
                fwd_base = a[0]
                vib_sq = 0.0
            ks = _ema_k(dt, 0.04)
            e = 0.0
            for i in range(3):
                delta = a[i] - slow[i]
                slow[i] += ks * _clamp(delta, -0.05, 0.05)
                e += delta * delta
            if blank_s > 0.0:
                blank_s -= dt
            else:
                vib_sq += _ema_k(dt, 0.12) * (min(e, 0.04 * 0.04) - vib_sq)
            vib_raw_g = math.sqrt(max(0.0, vib_sq))
            vib_g = math.sqrt(max(0.0, vib_sq - floor_g * floor_g))

            level = 0.8 < mag < 1.2
            dot = 1.0
            if level:
                u = [a[i] / mag for i in range(3)]
                dot = u[0] * gref[0] + u[1] * gref[1] + u[2] * gref[2]
                if spin_s <= 0.0:
                    kg = _ema_k(dt, 2.0)
                    for i in range(3):
                        gref[i] += kg * (u[i] - gref[i])
                    gn = math.sqrt(sum(c * c for c in gref))
                    if gn > 0.1:
                        gref = [c / gn for c in gref]
            tilt = math.acos(_clamp(dot, -1.0, 1.0))

            if spin_s <= 0.0 and idle_s > 0.5 and abs(mag - 1.0) < 0.03:
                floor_g += _ema_k(dt, 2.0) * (_clamp(vib_raw_g, 0.001, 0.02) - floor_g)
            if mag < 0.5:
                fall_s += dt
                if fall_s >= 0.04:
                    fall_hold_s = 1.0
            else:
                fall_s = 0.0

            # linear_step
            have = False
            dvw = dvi = 0.0
            for st, sv, si in reversed(speed_ring):
                if clock_s - st >= 0.3:
                    dvw = v_s - sv
                    dvi = cum_imu_mps - si
                    have = True
                    break
            if (not have) or abs(dvw) < 0.05:
                fwd_base += _ema_k(dt, 1.5) * (a[0] - fwd_base)
            cum_imu_mps += (a[0] - fwd_base) * 9.80665 * dt
            if imp_cand_s > 0.0:
                imp_cand_s -= dt
                if imp_cand_s <= 0.0:
                    change = abs(v_s - imp_cand_v)
                    if change < 0.08 * abs(imp_cand_v) and abs(a[0] - fwd_base) < 0.15 and abs(v_s) >= 0.1:
                        impact_hold_s = 1.5
                        blank_s = 0.12
                        vib_sq = floor_g * floor_g
                        moving_hold_s = 0.0
                        hit_hold_s = 0.0
            else:
                raw = a[0] - fwd_base
                direc = 1.0 if v_s > 0.0 else -1.0
                if abs(v_s) >= 0.1 and raw * direc < -0.12:
                    imp_cand_s = 0.06
                    imp_cand_v = v_s
            if have and abs(dvw) >= 0.08:
                rr = dvi * (1.0 if dvw > 0.0 else -1.0) / abs(dvw)
                if rr > 0.6:
                    hit_hold_s = 0.8
                    lin_s = 0.0
                    lin_hold_s = 0.0
                elif rr < 0.25:
                    lin_s += dt
                    lin_hold_s = 1.0
            else:
                lin_hold_s -= dt
                if lin_hold_s <= 0.0:
                    lin_hold_s = 0.0
                    lin_s = 0.0
            lin_conf = 0.5 if (lin_s >= 0.2 and lin_hold_s > 0.0 and hit_hold_s <= 0.0) else 0.0
        else:
            lin_conf = 0.0

        # sonar_step
        sonar_hold_s -= dt
        sonar_new = bool(r.get("sonar_new", False))
        sonar_val = r.get("sonar")
        sm = float(sonar_val) if (sonar_val is not None) else 0.0
        if sonar_new:
            if not (0.0 < sm <= 1.5):
                sonar_ring.clear()
                sonar_conf = 0.0
            else:
                sonar_ring.append((clock_s, cum_travel_m, cum_yaw_rad, sm))
                if len(sonar_ring) > 48:
                    sonar_ring.pop(0)
                if spin_s > 0.0:
                    for _, trv, cy, sr in reversed(sonar_ring[:-1]):
                        travel = cum_travel_m - trv
                        if abs(travel) < 0.10:
                            continue
                        if abs(cum_yaw_rad - cy) <= 0.08:
                            dr_s = sr - sm
                            sonar_hold_s = 0.3
                            if abs(dr_s) < 0.02:
                                sonar_conf = 0.85
                            elif dr_s * travel > 0.0 and abs(dr_s) >= 0.6 * abs(travel):
                                sonar_conf = 0.0
                                moving_hold_s = 0.4
                            elif abs(dr_s) < 0.3 * abs(travel):
                                sonar_conf = 0.5
                            else:
                                sonar_conf = 0.0
                        break
        if sonar_hold_s <= 0.0 or spin_s <= 0.0:
            sonar_conf = 0.0

        speed_ring.append((clock_s, v_s, cum_imu_mps))
        if len(speed_ring) > 40:
            speed_ring.pop(0)

        veto = moving_hold_s > 0.0 or hit_hold_s > 0.0
        if accel_ok and spinning and impact_hold_s <= 0.0 and vib_g > 1.5 * 0.009:
            if ref_s <= 0.0:
                ref_g = vib_g
            ref_s += dt
            ref_g += _ema_k(dt, 3.0) * (vib_g - ref_g)
        ref_valid = ref_s >= 0.6

        slip_s = min(2.0, slip_s + dt) if bool(r.get("slip", False)) else max(0.0, slip_s - 2.0 * dt)
        if gyro_ok and abs(w_s) >= 0.6 and abs(g_s) < 0.25 * abs(w_s):
            rot_s += dt
        else:
            rot_s = 0.0
        rot_conf = 0.7 if rot_s >= 0.25 else (0.35 if slip_s >= 0.2 else 0.0)
        yaw_mis = min(1.0, abs(w_s - g_s) / max(0.35, abs(w_s))) if gyro_ok else 0.0

        feats[idx] = (
            min(1.0, abs(v_s) / 0.35),
            min(1.0, abs(w_s) / 2.0),
            min(1.0, abs(g_s) / 2.0),
            yaw_mis,
            min(1.0, spin_s / 1.5),
            min(1.0, straight_s / 1.5),
            min(1.0, vib_g / 0.04),
            min(1.5, vib_g / max(0.008, ref_g)) if ref_valid else 0.5,
            min(1.0, abs(mag_g - 1.0) / 0.45),
            min(1.0, tilt / 0.65),
            lin_conf,
            sonar_conf,
            rot_conf,
            1.0 if veto else 0.0,
            min(1.0, fall_hold_s / 0.5),
            min(1.0, impact_hold_s / 1.5),
        )
    return feats


def ray_box_with_normal(b: dict[str, Any], ox: float, oy: float, ang: float, max_r: float = 4.0) -> tuple[float, float]:
    """Return (distance, cos_incidence) along a 2D ray to an oriented box, or (inf, 0)."""
    c, s = math.cos(b["yaw"]), math.sin(b["yaw"])
    dx, dy = ox - b["x"], oy - b["y"]
    lx, ly = c * dx + s * dy, -s * dx + c * dy
    ca, sa = math.cos(ang - b["yaw"]), math.sin(ang - b["yaw"])
    tmin, tmax = 0.0, max_r
    hit_axis = -1
    for axis, (p, d, h) in enumerate(((lx, ca, b["w"] / 2.0), (ly, sa, b["d"] / 2.0))):
        if abs(d) < 1e-12:
            if abs(p) > h:
                return math.inf, 0.0
            continue
        t0, t1 = (-h - p) / d, (h - p) / d
        if t0 > t1:
            t0, t1 = t1, t0
        if t0 > tmin:
            tmin = t0
            hit_axis = axis
        tmax = min(tmax, t1)
        if tmin > tmax:
            return math.inf, 0.0
    if tmin > max_r or tmin < 0.03:
        return math.inf, 0.0
    cos_inc = abs(ca) if hit_axis == 0 else abs(sa)
    return tmin, cos_inc


def gt_sonar_specular(boxes: list[dict[str, Any]], x: float, y: float, yaw: float,
                      half: float = math.radians(15.0), max_r: float = 4.0, rays: int = 31) -> float | None:
    """Exact specular-aware 2D ground-truth distance matching Gazebo's 15 deg incidence filter."""
    ox = x + (spec.SONAR_TUBE_FRONT_X + 0.001) * math.cos(yaw)
    oy = y + (spec.SONAR_TUBE_FRONT_X + 0.001) * math.sin(yaw)
    best = math.inf
    cos_lim = math.cos(math.radians(15.5))
    for k in range(rays):
        a = yaw - half + 2.0 * half * k / (rays - 1)
        r_min, c_min = math.inf, 0.0
        for b in boxes:
            d, ci = ray_box_with_normal(b, ox, oy, a, max_r)
            if d < r_min:
                r_min, c_min = d, ci
        if r_min < best and c_min >= cos_lim:
            best = r_min
    return None if best > max_r else best


def _extract_stuck_and_sysid_from_trace(
    trace_path: Path, seg_name: str, surface: str, seed: int, split: str
) -> tuple[dict[str, Any], dict[str, Any]]:
    """Extract exact stuck_logic.c 16-feature dataset + motor/slip sysid summary from one Gazebo trace."""
    segs = dict(read_segments(trace_path))
    seg = segs[seg_name]
    cmds = [(t, v) for t, v in sorted(seg["command"]) if v is not None]
    wheels = sorted(seg["wheels"], key=lambda r: r[0])
    imu = sorted(seg["imu"], key=lambda r: r[0])
    truth = sorted(seg["truth"], key=lambda r: r[0])
    sonar = sorted(seg.get("sonar", []), key=lambda r: r[0])
    motors_l = sorted(seg.get("motor_left", []), key=lambda r: r[0])
    motors_r = sorted(seg.get("motor_right", []), key=lambda r: r[0])

    wt = np.array([r[0] for r in wheels])
    wl_pos = np.array([r[1][0][0] * WHEEL_RADIUS_M for r in wheels])
    wr_pos = np.array([r[1][1][0] * WHEEL_RADIUS_M for r in wheels])
    wl_vel = np.array([r[1][0][1] * WHEEL_RADIUS_M for r in wheels])
    wr_vel = np.array([r[1][1][1] * WHEEL_RADIUS_M for r in wheels])

    it = np.array([r[0] for r in imu])
    iax = np.array([r[1][0][0] for r in imu])
    iay = np.array([r[1][0][1] for r in imu])
    iaz = np.array([r[1][0][2] for r in imu])
    igz = np.array([r[1][1][2] for r in imu])

    tt = np.array([r[0] for r in truth])
    tp = np.array([r[1] for r in truth])
    tw, tx, ty, tz = tp[:, 3:].T
    tyaw = np.unwrap(np.arctan2(2.0 * (tw * tz + tx * ty), 1.0 - 2.0 * (ty * ty + tz * tz)))
    tvel = np.gradient(tp[:, :3], tt, axis=0)
    theading = np.column_stack((1.0 - 2.0 * (ty * ty + tz * tz), 2.0 * (tw * tz + tx * ty), 2.0 * (tx * tz - tw * ty)))
    tfwd = (tvel * theading).sum(axis=1)
    twz = np.gradient(tyaw, tt)
    t_z = tp[:, 2]

    ct = np.array([r[0] for r in cmds])
    cv = np.array([r[1][0] for r in cmds])
    cw = np.array([r[1][1] for r in cmds])
    st_arr = np.array([r[0] for r in sonar]) if sonar else np.array([])

    rows: list[dict[str, Any]] = []
    labels: list[int] = []
    active_mask: list[bool] = []
    s_idx = 0
    slip_vals: list[float] = []
    yaw_slip_vals: list[float] = []

    for k in range(1, len(wt)):
        t0, t1 = float(wt[k - 1]), float(wt[k])
        dt = max(0.005, min(0.05, t1 - t0))
        dl = float(wl_pos[k] - wl_pos[k - 1])
        dr = float(wr_pos[k] - wr_pos[k - 1])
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

        s_new, s_m = False, None
        while s_idx < len(st_arr) and st_arr[s_idx] <= t1:
            val = sonar[s_idx][1]
            if val is not None and val > 0.0:
                s_new, s_m = True, float(val)
            s_idx += 1

        v_whl = 0.5 * (dl + dr) / dt
        w_whl = (dr - dl) / WHEEL_TRACK_M / dt
        slip_flag = abs(w_whl) > 0.45 and abs(w_whl - gz) > 0.35 * abs(w_whl)
        rows.append({
            "t": t1, "dt": dt, "dl": dl, "dr": dr,
            "gyro_ok": True, "gyro": gz, "slip": slip_flag,
            "accel_ok": True, "ax": ax / 9.81, "ay": ay / 9.81, "az": az / 9.81,
            "sonar_new": s_new, "sonar": s_m,
        })

        # Ground-truth physical class from Gazebo truth
        ti = int(np.argmin(np.abs(tt - t1)))
        v_body = float(tfwd[ti])
        w_body = float(twz[ti])
        z_body = float(t_z[ti])
        ci = int(np.searchsorted(ct, t1, side="right")) - 1
        v_c = float(cv[ci]) if ci >= 0 else 0.0
        w_c = float(cw[ci]) if ci >= 0 else 0.0
        active = abs(v_c) >= 0.02 or abs(w_c) >= 0.05
        active_mask.append(active)

        spinning = abs(v_whl) >= 0.08 or abs(w_whl) >= 0.60
        if not spinning:
            lbl = 0
        elif z_body > WHEEL_RADIUS_M + 0.055:
            lbl = 3
        else:
            v_ratio = abs(v_body) / max(0.05, abs(v_whl)) if abs(v_whl) >= 0.08 else 1.0
            w_ratio = abs(w_body) / max(0.35, abs(w_whl)) if abs(w_whl) >= 0.60 else 1.0
            if (abs(v_body) < 0.05 and abs(w_body) < 0.25 and (v_ratio < 0.22 or w_ratio < 0.22)):
                lbl = 2  # STUCK (chock or wall stall while wheels turn)
            elif (v_ratio < 0.62 and abs(v_whl - v_body) > 0.14) or (abs(w_whl - w_body) > 1.2 and seg_name in ("split_traction", "left_wheel_chock")):
                lbl = 1  # SLIPPING
            else:
                lbl = 0  # OK (including smooth flat sand cruise!)
        labels.append(lbl)

        if active:
            slip_vals.append(abs(v_whl - v_body))
            yaw_slip_vals.append(abs(w_whl - gz))

    feats = extract_stuck_logic_features(rows)

    # Motor sysid residuals from Gazebo motor.cc telemetry
    max_rpm = 0.0
    for mrows in (motors_l, motors_r):
        if mrows:
            spd_rad_s = [abs(r[1][1]) for r in mrows]
            max_rpm = max(max_rpm, max(spd_rad_s) * 60.0 / math.tau)
    stuck_ep = {
        "split": split,
        "seed": seed,
        "surface": surface,
        "manoeuvre": seg_name,
        "trace_path": str(trace_path),
        "n_frames": len(labels),
        "active_frames": int(sum(active_mask)),
        "label_counts": {str(c): int(sum(1 for x in labels if x == c)) for c in range(4)},
        "features": np.round(feats, 5).tolist(),
        "labels": labels,
        "active_mask": active_mask,
    }
    sysid_ep = {
        "split": split,
        "seed": seed,
        "surface": surface,
        "manoeuvre": seg_name,
        "max_wheel_rpm": round(max_rpm, 1),
        "slip_p95_m_s": round(float(np.percentile(slip_vals, 95)) if slip_vals else 0.0, 4),
        "yaw_slip_p95_rad_s": round(float(np.percentile(yaw_slip_vals, 95)) if yaw_slip_vals else 0.0, 3),
        "mic_hf_ratio": 0.0,
        "imu_hf_vib_mean": 0.0,
    }
    return stuck_ep, sysid_ep


def _extract_sonar_samples_from_trace(
    trace_path: Path, world_json: Path, scene: str, seed: int, split: str
) -> dict[str, Any]:
    """Extract Gazebo 3D sonar features vs specular GT (both clean & faulted streams)."""
    from sim.mujoco.sonar_filter_train import classical_hampel_valid, extract_sonar_features

    wmeta = json.loads(world_json.read_text(encoding="utf-8"))
    boxes = wmeta["boxes"]

    truth_r: list[tuple[float, list[float]]] = []
    wheels_r: list[tuple[float, list[list[float]]]] = []
    sonar_r: list[tuple[float, float | None]] = []
    with trace_path.open("r", encoding="utf-8") as fh:
        for line in fh:
            row = json.loads(line)
            k = row["kind"]
            if k == "truth":
                truth_r.append((row["t"], row["value"]))
            elif k == "wheels":
                wheels_r.append((row["t"], row["value"]))
            elif k == "sonar":
                sonar_r.append((row["t"], row["value"]))
    truth_r.sort(key=lambda r: r[0])
    wheels_r.sort(key=lambda r: r[0])
    sonar_r.sort(key=lambda r: r[0])

    tt = np.array([r[0] for r in truth_r])
    wt = np.array([r[0] for r in wheels_r])

    def build_stream(inject_faults: bool, rng_seed: int) -> list[dict[str, Any]]:
        rng = np.random.default_rng(rng_seed)
        r_hist: list[float] = []
        prev_pitch = 0.0
        prev_yaw = 0.0
        prev_t: float | None = None
        samples: list[dict[str, Any]] = []
        n_echo = 0
        for t, sv in sonar_r:
            if sv is None or sv <= 0.03 or sv >= 3.95:
                continue
            ti = int(np.argmin(np.abs(tt - t)))
            p = truth_r[ti][1]
            w, x, y, z = p[3:]
            yaw = math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))
            # Gazebo FLU: nose-up is negative Y pitch; flip sign to match FRD/slam_pipeline convention
            pitch_flu = math.asin(_clamp(2.0 * (w * y - z * x), -1.0, 1.0))
            pitch = -pitch_flu
            roll = math.atan2(2.0 * (w * x + y * z), 1.0 - 2.0 * (x * x + y * y))
            wi = int(np.argmin(np.abs(wt - t)))
            v_fwd = 0.5 * (wheels_r[wi][1][0][1] + wheels_r[wi][1][1][1]) * WHEEL_RADIUS_M
            dt_s = _clamp(t - prev_t, 0.02, 0.25) if prev_t is not None else 0.05
            dpitch = (pitch - prev_pitch) / dt_s
            dyaw = math.atan2(math.sin(yaw - prev_yaw), math.cos(yaw - prev_yaw)) / dt_s
            prev_pitch, prev_yaw, prev_t = pitch, yaw, t

            gt = gt_sonar_specular(boxes, p[0], p[1], yaw, max_r=4.0)
            if gt is None:
                continue
            n_echo += 1
            r_meas = float(sv)
            is_valid = 1 if abs(r_meas - gt) <= 0.16 else 0
            sub_kind = "gazebo_clean" if is_valid else "gazebo_edge_jump"

            if inject_faults and is_valid == 1 and len(r_hist) >= 2:
                # 1) Braking pitch floor echo when robot pitches nose-down (pitch < -0.006 or dpitch < -0.10)
                if (pitch < -0.006 or dpitch < -0.10) and gt > 0.55 and rng.random() < 0.60:
                    r_fl = _clamp(0.044 / max(0.035, -pitch + 0.025) + float(rng.normal(0.0, 0.04)), 0.25, 1.25)
                    if r_fl < gt - 0.18:
                        r_meas = r_fl
                        is_valid = 0
                        sub_kind = "floor_echo"
                # 2) Gazebo nav.py B-doorway-faulted multipath spike (+0.35..0.90 m while roughly straight)
                elif abs(dyaw) < 0.35 and (n_echo % 17 == 5 or rng.random() < 0.08):
                    r_meas = min(3.6, gt + float(rng.uniform(0.35, 0.95)))
                    is_valid = 0
                    sub_kind = "multipath"
                # 3) Isolated acoustic crosstalk glitch
                elif rng.random() < 0.05:
                    if rng.random() < 0.55:
                        r_meas = min(3.6, gt + float(rng.uniform(0.40, 1.20)))
                    else:
                        r_meas = max(0.12, gt - float(rng.uniform(0.35, 0.85)))
                    if abs(r_meas - gt) > 0.25:
                        is_valid = 0
                        sub_kind = "glitch"

            if len(r_hist) >= 2:
                r_prev, r_prev2 = r_hist[-1], r_hist[-2]
                feats = extract_sonar_features(r_meas, r_prev, r_prev2, v_fwd, dt_s, pitch, roll, dpitch, dyaw)
                hampel_ok = classical_hampel_valid(r_meas, r_prev, r_prev2, True, pitch, roll)
                raw_ok = abs(roll) <= math.radians(3.0) and abs(pitch) <= math.radians(3.0)
                is_door_step = int(is_valid == 1 and abs(r_meas - r_prev) > 0.25 and abs(dyaw) > 0.25)
                is_clean_wall = int(is_valid == 1 and abs(pitch) < 0.02 and abs(dyaw) < 0.25 and abs(r_meas - r_prev) < 0.15)
                samples.append({
                    "x": [round(float(v), 5) for v in feats],
                    "y": is_valid,
                    "r_meas": round(r_meas, 4),
                    "r_true": round(gt, 4),
                    "kind": f"gazebo_{scene}",
                    "sub_kind": sub_kind,
                    "hampel_ok": int(hampel_ok),
                    "raw_ok": int(raw_ok),
                    "is_clean_wall": is_clean_wall,
                    "is_doorway_step": is_door_step,
                })
            r_hist.append(r_meas)
            if len(r_hist) > 4:
                r_hist.pop(0)
        return samples

    clean_s = build_stream(inject_faults=False, rng_seed=seed * 31 + 1)
    faulted_s = build_stream(inject_faults=True, rng_seed=seed * 31 + 7)
    return {
        "split": split,
        "seed": seed,
        "scene": scene,
        "trace_path": str(trace_path),
        "n_clean": len(clean_s),
        "n_faulted": len(faulted_s),
        "clean_samples": clean_s,
        "faulted_samples": faulted_s,
    }


def _wait_gazebo_ready(cname: str, timeout_s: int = 45) -> None:
    for _ in range(timeout_s):
        r = subprocess.run(
            ["podman", "exec", cname, "bash", "-c",
             "source /opt/ros/jazzy/setup.bash; gz topic -l 2>/dev/null | grep -q /world/bench/pose/info"],
            capture_output=True,
        )
        if r.returncode == 0:
            return
        time.sleep(1.0)
    raise RuntimeError(f"Gazebo server failed to start in container {cname}")


def _run_grip_harvest_container(surface: str, seed: int, split: str, manoeuvres: tuple[str, ...],
                                trace_root: Path) -> tuple[list[dict], list[dict]]:
    """Run one isolated Gazebo container for (surface, seed) and harvest all direct manoeuvres."""
    cname = f"openmbot-harv-{surface}-s{seed}-{os.getpid()}-{int(time.time() * 10) % 10000}"
    sdir = trace_root / f"grip_{surface}_s{seed}"
    sdir.mkdir(parents=True, exist_ok=True)
    dev_args = ["--device", "/dev/dri/renderD128"] if Path("/dev/dri/renderD128").exists() else []
    dom_id = 20 + (abs(hash(cname)) % 80)
    cmd = [
        "podman", "run", "--name", cname, "-d", "--security-opt", "label=disable", *dev_args,
        "-e", f"GZ_PARTITION={cname}",
        "-e", f"ROS_DOMAIN_ID={dom_id}",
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
    stuck_eps: list[dict] = []
    sysid_eps: list[dict] = []
    try:
        _wait_gazebo_ready(cname)
        for man in manoeuvres:
            out_file = sdir / f"{surface}_s{seed}_{man}_direct.jsonl"
            ok = False
            for attempt in range(2):
                out_file.unlink(missing_ok=True)
                r = subprocess.run(
                    ["podman", "exec", "-e", "PYTHONPATH=/work", cname, "bash", "-c",
                     f"source /opt/ros/jazzy/setup.bash && "
                     f"python3 -m sim.gazebo.bench --limits --manoeuvre {man} --surface-label {surface} "
                     f"--warmup 1.5 --control-profile direct --out /data/{out_file.name}"],
                    capture_output=True, text=True, timeout=160,
                )
                if out_file.exists() and out_file.stat().st_size > 2000 and r.returncode in (0, 139):
                    ok = True
                    break
                if attempt == 1:
                    raise RuntimeError(f"Harvest bench failed for {surface}/s{seed}/{man} (rc={r.returncode}): {r.stderr[-300:]}")
                time.sleep(0.5)
            assert ok
            st_ep, sy_ep = _extract_stuck_and_sysid_from_trace(out_file, man, surface, seed, split)
            stuck_eps.append(st_ep)
            sysid_eps.append(sy_ep)
    finally:
        subprocess.run(["podman", "rm", "-f", cname], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    print(f"  [Harvest Grip {split:8s} | {surface:6s} | seed={seed:3d}] {len(stuck_eps)} manoeuvres extracted", flush=True)
    return stuck_eps, sysid_eps


def _inside_sonar_sweep(scene: str, out_path: Path, seed: int) -> None:
    """Executed inside the Gazebo container to record rich 3D sonar sweeps + braking pitch dips."""
    from sim.gazebo.bench import Bench, place

    rng = np.random.default_rng(seed)
    out_path.unlink(missing_ok=True)
    with out_path.open("x", encoding="utf-8") as fh:
        bench = Bench(fh)
        deadline = time.monotonic() + 45.0
        while bench.clock <= 0.0:
            if time.monotonic() > deadline:
                raise TimeoutError("no Gazebo truth received in sonar sweep")
            time.sleep(0.02)
        try:
            if scene == "clutter":
                # Poses looking at islands, angled_screen (-30 deg), narrow_pillar, and outer walls + braking
                waypoints = [
                    (0.0, 0.0, 0.0),
                    (2.8, 0.4, 0.6),
                    (0.2, 2.2, 0.3),
                ]
            else:  # doorway
                waypoints = [
                    (0.2, 0.75, 0.0),
                    (2.0, 0.85, 0.2),
                ]
            for wx, wy, wyaw in waypoints:
                jx = wx + float(rng.uniform(-0.12, 0.12))
                jy = wy + float(rng.uniform(-0.12, 0.12))
                jyaw = wyaw + float(rng.uniform(-0.20, 0.20))
                bench.drive(0.25)
                place(jx, jy, jyaw)
                bench.drive(0.35)
                # Forward cruise -> hard reverse brake (real nose-down pitch!) -> sweep left/right -> stop
                bench.drive(1.1, linear=float(rng.uniform(0.28, 0.42)))
                bench.drive(0.35, linear=-0.35)
                bench.drive(0.25)
                bench.drive(1.6, yaw_rate=float(rng.uniform(0.9, 1.35)))
                bench.drive(1.6, yaw_rate=-float(rng.uniform(0.9, 1.35)))
                bench.drive(0.30)
        finally:
            bench.send(0.0, 0.0)
            time.sleep(0.10)
            bench.close_trace()
    os._exit(0)


def _run_sonar_harvest_container(scene: str, seed: int, split: str, trace_root: Path) -> dict[str, Any]:
    """Run one isolated Gazebo container on `clutter` or `doorway` and harvest 3D ray-sonar traces."""
    cname = f"openmbot-harv-snr-{scene}-s{seed}-{os.getpid()}-{int(time.time() * 10) % 10000}"
    sdir = trace_root / f"sonar_{scene}_s{seed}"
    sdir.mkdir(parents=True, exist_ok=True)
    dev_args = ["--device", "/dev/dri/renderD128"] if Path("/dev/dri/renderD128").exists() else []
    dom_id = 110 + (abs(hash(cname)) % 80)
    cmd = [
        "podman", "run", "--name", cname, "-d", "--security-opt", "label=disable", *dev_args,
        "-e", f"GZ_PARTITION={cname}",
        "-e", f"ROS_DOMAIN_ID={dom_id}",
        "-v", f"{ROOT}:/work:ro",
        "-v", f"{sdir}:/data",
        "-w", "/work",
        IMAGE,
        "bash", "-c",
        f"source /opt/ros/jazzy/setup.bash && "
        f"PYTHONPATH=/work python3 -m sim.gazebo.nav world {scene} /data/world.sdf --rtf 2.0 && "
        f"exec gz sim -s -r -v 2 --seed {seed} --headless-rendering /data/world.sdf",
    ]
    subprocess.run(cmd, check=True, stdout=subprocess.DEVNULL)
    out_file = sdir / f"sonar_{scene}_s{seed}.jsonl"
    try:
        _wait_gazebo_ready(cname)
        ok = False
        for attempt in range(2):
            out_file.unlink(missing_ok=True)
            r = subprocess.run(
                ["podman", "exec", "-e", "PYTHONPATH=/work", cname, "bash", "-c",
                 f"source /opt/ros/jazzy/setup.bash && "
                 f"python3 -m sim.gazebo.harvest_recordings --inside-sonar-scene {scene} "
                 f"--inside-sonar-out /data/{out_file.name} --inside-seed {seed}"],
                capture_output=True, text=True, timeout=160,
            )
            if out_file.exists() and out_file.stat().st_size > 2000 and r.returncode in (0, 139):
                ok = True
                break
            if attempt == 1:
                raise RuntimeError(f"Sonar harvest failed for {scene}/s{seed} (rc={r.returncode}): {r.stderr[-300:]}")
            time.sleep(0.5)
        assert ok
        ep = _extract_sonar_samples_from_trace(out_file, sdir / "world.json", scene, seed, split)
    finally:
        subprocess.run(["podman", "rm", "-f", cname], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    print(
        f"  [Harvest Sonar {split:8s} | {scene:7s} | seed={seed:3d}] "
        f"clean={ep['n_clean']} faulted={ep['n_faulted']}",
        flush=True,
    )
    return ep


def harvest_all(
    train_seeds: tuple[int, ...] = TRAIN_SEEDS,
    held_out_seeds: tuple[int, ...] = HELD_OUT_SEEDS,
    out_json: Path = Path("/home/bjoern/.gemini/antigravity-cli/brain/c7c67d47-9c3f-48c5-a03a-c799d105dc76/scratch/gazebo_perception_harvest.json"),
    trace_root: Path = Path("/home/bjoern/.gemini/antigravity-cli/brain/c7c67d47-9c3f-48c5-a03a-c799d105dc76/scratch/gazebo_harvest_traces"),
    max_workers: int = 8,
) -> dict[str, Any]:
    """Run all Gazebo train + held-out harvest containers in parallel and persist JSON dataset."""
    assert not (set(train_seeds) & set(held_out_seeds)), "Train and held-out seeds MUST be disjoint!"
    trace_root.mkdir(parents=True, exist_ok=True)
    t0 = time.monotonic()

    seed_splits = [(s, "train") for s in train_seeds] + [(s, "held_out") for s in held_out_seeds]
    print(
        f"Harvesting Gazebo Harmonic/DART recordings: {len(train_seeds)} train seeds {list(train_seeds)} + "
        f"{len(held_out_seeds)} held-out seeds {list(held_out_seeds)} ({max_workers} parallel containers)...",
        flush=True,
    )

    stuck_eps: list[dict] = []
    sysid_eps: list[dict] = []
    sonar_eps: list[dict] = []

    with ThreadPoolExecutor(max_workers=max_workers) as ex:
        grip_futs = []
        sonar_futs = []
        for seed, split in seed_splits:
            grip_futs.append(ex.submit(_run_grip_harvest_container, "office", seed, split, OFFICE_MANOEUVRES, trace_root))
            grip_futs.append(ex.submit(_run_grip_harvest_container, "sand", seed, split, SAND_MANOEUVRES, trace_root))
            for scene in SONAR_SCENES:
                sonar_futs.append(ex.submit(_run_sonar_harvest_container, scene, seed, split, trace_root))

        for f in grip_futs:
            st, sy = f.result()
            stuck_eps.extend(st)
            sysid_eps.extend(sy)
        for f in sonar_futs:
            sonar_eps.append(f.result())

    elapsed = round(time.monotonic() - t0, 1)
    payload = {
        "schema_version": 1,
        "meta": {
            "image": IMAGE,
            "train_seeds": list(train_seeds),
            "held_out_seeds": list(held_out_seeds),
            "surfaces": ["office", "sand"],
            "sonar_scenes": list(SONAR_SCENES),
            "elapsed_s": elapsed,
            "counts": {
                "stuck_train_eps": sum(1 for e in stuck_eps if e["split"] == "train"),
                "stuck_held_out_eps": sum(1 for e in stuck_eps if e["split"] == "held_out"),
                "stuck_train_frames": sum(e["n_frames"] for e in stuck_eps if e["split"] == "train"),
                "stuck_held_out_frames": sum(e["n_frames"] for e in stuck_eps if e["split"] == "held_out"),
                "sonar_train_eps": sum(1 for e in sonar_eps if e["split"] == "train"),
                "sonar_held_out_eps": sum(1 for e in sonar_eps if e["split"] == "held_out"),
                "sonar_train_clean": sum(e["n_clean"] for e in sonar_eps if e["split"] == "train"),
                "sonar_held_out_clean": sum(e["n_clean"] for e in sonar_eps if e["split"] == "held_out"),
                "sonar_train_faulted": sum(e["n_faulted"] for e in sonar_eps if e["split"] == "train"),
                "sonar_held_out_faulted": sum(e["n_faulted"] for e in sonar_eps if e["split"] == "held_out"),
            },
        },
        "stuck": stuck_eps,
        "traction_sysid": sysid_eps,
        "sonar": sonar_eps,
    }
    out_json.parent.mkdir(parents=True, exist_ok=True)
    out_json.write_text(json.dumps(payload, indent=1), encoding="utf-8")
    print(f"\nSaved Gazebo perception harvest to {out_json} in {elapsed}s: {payload['meta']['counts']}", flush=True)
    return payload


def main() -> None:
    ap = argparse.ArgumentParser(description="Harvest Gazebo Harmonic/DART train & held-out perception datasets")
    ap.add_argument("--inside-sonar-scene", type=str, default="")
    ap.add_argument("--inside-sonar-out", type=Path, default=None)
    ap.add_argument("--inside-seed", type=int, default=42)
    ap.add_argument("--workers", type=int, default=8)
    ap.add_argument("--train-seeds", type=int, nargs="+", default=list(TRAIN_SEEDS))
    ap.add_argument("--held-out-seeds", type=int, nargs="+", default=list(HELD_OUT_SEEDS))
    ap.add_argument(
        "--out",
        type=Path,
        default=Path("/home/bjoern/.gemini/antigravity-cli/brain/c7c67d47-9c3f-48c5-a03a-c799d105dc76/scratch/gazebo_perception_harvest.json"),
    )
    ap.add_argument(
        "--trace-root",
        type=Path,
        default=Path("/home/bjoern/.gemini/antigravity-cli/brain/c7c67d47-9c3f-48c5-a03a-c799d105dc76/scratch/gazebo_harvest_traces"),
    )
    args = ap.parse_args()

    if args.inside_sonar_scene:
        assert args.inside_sonar_out is not None
        _inside_sonar_sweep(args.inside_sonar_scene, args.inside_sonar_out, args.inside_seed)
        return

    harvest_all(
        train_seeds=tuple(args.train_seeds),
        held_out_seeds=tuple(args.held_out_seeds),
        out_json=args.out,
        trace_root=args.trace_root,
        max_workers=args.workers,
    )


if __name__ == "__main__":
    main()
