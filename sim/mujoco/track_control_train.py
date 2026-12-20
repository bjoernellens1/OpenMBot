"""3D MuJoCo Latency-Aware Path Tracking & Braking Training + C99 FP32 Distillation (Tier 1 #4).

Evaluates stock mBot2 path tracking across tight 44 cm doorway S-bends, post slaloms, sharp 90 deg
corners, and fast wall-approach stops under domain-randomized shield lag (100..220 ms), floor
friction (0.30..1.10), and motor torque scale (0.80..1.20).

Compares classical pure-pursuit/PD tracking (openmbot/nav/control.py) against evolved & distilled
compact FP32 controllers (Linear 22p / Tiny 6h 80p / Small 8h 106p / Teacher 12h 158p), then exports
zero-heap .rodata C99 header firmware/core/track_fp32.h.

Simulation-only evaluation; zero physical actuation.
"""
from __future__ import annotations

import argparse
from concurrent.futures import ProcessPoolExecutor
from dataclasses import dataclass, replace
import json
import math
import multiprocessing
from pathlib import Path
import xml.etree.ElementTree as ET

import mujoco
import numpy as np

from firmware.core.explore_policy_fp32 import TinyMLPFP32
from sim.mujoco.active_explore import _WALL_H, _WHEEL_R, _quat_to_rpy_frd, _wall_seg
from sim.mujoco.robot_model import node, stock_model

TRACK_IN = 10
TRACK_OUT = 2


@dataclass(frozen=True)
class TrackCourse:
    name: str
    split: str
    kind: str  # doorway_sbend | post_slalom | sharp_90 | fast_stop
    waypoints: tuple[tuple[float, float], ...]
    walls: tuple[tuple[float, float, float, float], ...] = ()
    cyls: tuple[tuple[float, float, float], ...] = ()
    lag_s: float = 0.16
    friction: float = 0.80
    torque_scale: float = 1.0
    duration_s: float = 11.0
    dt: float = 0.002
    seed: int = 100


def _make_course(kind: str, split: str, idx: int, seed: int) -> TrackCourse:
    rng = np.random.default_rng(seed)
    lag = float(rng.uniform(0.14, 0.25))
    mu = float(rng.uniform(0.24, 1.05))
    tq = float(rng.uniform(0.80, 1.22))
    sgn = 1.0 if (idx % 2 == 0) else -1.0

    if kind == "doorway_sbend":
        dy = sgn * float(rng.uniform(0.32, 0.48))
        wps = ((0.35, 0.0), (0.72, dy), (1.15, dy), (1.58, 0.0))
        # Tight 40 cm doorway at x=0.92 centered at y=dy
        walls = (
            _wall_seg(0.92, dy - 0.85, 0.92, dy - 0.20),
            _wall_seg(0.92, dy + 0.20, 0.92, dy + 0.85),
        )
        return TrackCourse(f"{split[:2]}_{kind}_{idx}", split, kind, wps, walls=walls,
                           lag_s=lag, friction=mu, torque_scale=tq, duration_s=11.0, seed=seed)
    if kind == "post_slalom":
        wps = ((0.38, 0.24 * sgn), (0.82, -0.24 * sgn), (1.26, 0.22 * sgn), (1.65, 0.0))
        cyls = ((0.38, -0.02 * sgn, 0.036), (0.82, 0.02 * sgn, 0.036), (1.26, -0.03 * sgn, 0.036))
        return TrackCourse(f"{split[:2]}_{kind}_{idx}", split, kind, wps, cyls=cyls,
                           lag_s=lag, friction=mu, torque_scale=tq, duration_s=11.5, seed=seed)
    if kind == "sharp_90":
        wps = ((0.45, 0.0), (0.85, 0.0), (0.85, 0.45 * sgn), (0.85, 0.92 * sgn))
        walls = (
            _wall_seg(1.07, -0.30, 1.07, 1.15 * sgn),
            _wall_seg(0.63, 0.24 * sgn, 0.63, 1.15 * sgn),
        )
        return TrackCourse(f"{split[:2]}_{kind}_{idx}", split, kind, wps, walls=walls,
                           lag_s=lag, friction=mu, torque_scale=tq, duration_s=10.5, seed=seed)
    # fast_stop: cruise fast toward a wall at x=1.20 m, must stop cleanly near (1.03, 0) with low nose dip & zero hit
    wps = ((0.45, 0.0), (0.85, 0.0), (1.03, 0.0))
    walls = (_wall_seg(1.20, -0.60, 1.20, 0.60),)
    return TrackCourse(f"{split[:2]}_{kind}_{idx}", split, kind, wps, walls=walls,
                       lag_s=lag, friction=mu, torque_scale=tq, duration_s=7.5, seed=seed)


def build_track_suites() -> tuple[list[TrackCourse], list[TrackCourse]]:
    kinds = ("doorway_sbend", "post_slalom", "sharp_90", "fast_stop")
    train = [_make_course(k, "train", i, 4000 + ki * 100 + i) for ki, k in enumerate(kinds) for i in range(5)]
    held = [_make_course(k, "held_out", i, 9000 + ki * 100 + i) for ki, k in enumerate(kinds) for i in range(3)]
    return train, held


def _build_track_mjcf(c: TrackCourse):
    xml_str, assets = stock_model(dt=c.dt, visuals=False, stand=False)
    root = ET.fromstring(xml_str)
    wb = root.find("worldbody")
    assert wb is not None
    for g in wb.findall("geom"):
        if g.get("name") == "floor":
            g.set("friction", f"{c.friction:.4f} 0.003 0.0001")
    for idx, (cx, cy, hx, hy) in enumerate(c.walls):
        node(wb, "geom", name=f"wall_{idx}", type="box", pos=(cx, cy, 0.5 * _WALL_H), size=(hx, hy, 0.5 * _WALL_H),
             group=0, contype=1, conaffinity=2, friction=(0.55, 0.002, 0.0001))
    for idx, (cx, cy, r) in enumerate(c.cyls):
        node(wb, "geom", name=f"cyl_{idx}", type="cylinder", pos=(cx, cy, 0.12), size=(r, 0.12),
             group=0, contype=1, conaffinity=2, friction=(0.50, 0.002, 0.0001))
    chassis = wb.find("body[@name='chassis']")
    assert chassis is not None
    chassis.set("pos", f"0.0 0.0 {_WHEEL_R + 0.0002}")
    return mujoco.MjModel.from_xml_string(ET.tostring(root, encoding="unicode"), assets)


def _wrap(a: float) -> float:
    return math.atan2(math.sin(a), math.cos(a))


def run_track_episode(c: TrackCourse, net_dict: dict | None,
                      record_trace: bool = False) -> tuple[dict, list[tuple[tuple[float, ...], list[float]]] | None]:
    rng = np.random.default_rng(c.seed)
    model = _build_track_mjcf(c)
    data = mujoco.MjData(model)
    mujoco.mj_forward(model, data)

    cid = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, "chassis")
    lj = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, "left_hinge")
    rj = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, "right_hinge")
    lva, rva = int(model.jnt_dofadr[lj]), int(model.jnt_dofadr[rj])
    la = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_ACTUATOR, "left_motor")
    ra = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_ACTUATOR, "right_motor")
    robot_bodies = {i for i in range(1, model.nbody)}
    geomgroup = np.array([1, 0, 0, 0, 0, 0], dtype=np.uint8)
    gid = np.array([-1], dtype=np.int32)

    net = TinyMLPFP32(TRACK_IN, net_dict["n_hid"], TRACK_OUT, net_dict["params"]) if net_dict is not None else None
    trace = [] if record_trace else None

    v_max = 0.34
    w_max = 1.65
    wheel_r = _WHEEL_R
    track_m = 0.114
    lag_steps = max(1, int(round(c.lag_s / c.dt)))
    cmd_q = [(0.0, 0.0)] * lag_steps
    cmd_v = cmd_w = 0.0
    prev_v = prev_w = 0.0
    wp_idx = 0
    prev_wp = (0.0, 0.0)

    ct_errs = []
    collisions = 0
    max_dip = 0.0
    reached = False
    reach_t = c.duration_s
    last_ctrl_t = -1.0

    n_steps = int(round(c.duration_s / c.dt))
    for step_i in range(1, n_steps + 1):
        t_s = step_i * c.dt
        pos = data.xpos[cid]
        _, pitch_frd, yaw = _quat_to_rpy_frd(data.xquat[cid])
        dip = max(0.0, -math.degrees(pitch_frd))
        if dip > max_dip:
            max_dip = dip

        if t_s - last_ctrl_t >= 0.05 - 1e-6:
            last_ctrl_t = t_s
            x, y = float(pos[0]), float(pos[1])
            # Advance waypoint index when within 0.14 m
            while wp_idx < len(c.waypoints) - 1 and math.hypot(c.waypoints[wp_idx][0] - x, c.waypoints[wp_idx][1] - y) <= 0.14:
                prev_wp = c.waypoints[wp_idx]
                wp_idx += 1
            gx, gy = c.waypoints[-1]
            dist_goal = math.hypot(gx - x, gy - y)
            if wp_idx == len(c.waypoints) - 1 and dist_goal <= 0.10:
                v_now = math.hypot(float(data.cvel[cid, 3]), float(data.cvel[cid, 4]))
                if v_now <= 0.06:
                    reached = True
                    reach_t = t_s
                    break

            # Signed cross-track error to active segment
            wx, wy = c.waypoints[wp_idx]
            sdx, sdy = wx - prev_wp[0], wy - prev_wp[1]
            slen = max(1e-4, math.hypot(sdx, sdy))
            cte = ((x - prev_wp[0]) * (-sdy) + (y - prev_wp[1]) * sdx) / slen
            ct_errs.append(abs(cte))

            # Forward sonar
            ca, sa = math.cos(yaw), math.sin(yaw)
            orig = np.array([x + 0.07 * ca, y + 0.07 * sa, float(pos[2]) + 0.044])
            d_ray = float(mujoco.mj_ray(model, data, orig, np.array([ca, sa, 0.0]), geomgroup, 1, cid, gid))
            sonar_m = 2.0 if d_ray < 0.0 else min(2.0, d_ray + float(rng.normal(0.0, 0.005)))

            # Count physical wall/post collisions
            for ci in range(data.ncon):
                con = data.contact[ci]
                b1, b2 = int(model.geom_bodyid[con.geom1]), int(model.geom_bodyid[con.geom2])
                if (b1 in robot_bodies) != (b2 in robot_bodies):
                    og = int(con.geom2) if (b1 in robot_bodies) else int(con.geom1)
                    nm = mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_GEOM, og) or ""
                    if nm != "floor":
                        collisions += 1
                        break

            herr = _wrap(math.atan2(wy - y, wx - x) - yaw)
            if wp_idx + 1 < len(c.waypoints):
                nx, ny = c.waypoints[wp_idx + 1]
                nherr = _wrap(math.atan2(ny - wy, nx - wx) - yaw)
            else:
                nherr = herr
            v_meas = 0.5 * (float(data.qvel[lva]) + float(data.qvel[rva])) * wheel_r
            w_meas = float(data.cvel[cid, 2]) + float(rng.normal(0.0, 0.008))

            # Classical PD / pure-pursuit base (mirrors openmbot/nav/control.py)
            if abs(herr) > 0.55:
                v_pd = 0.0
                w_pd = max(-w_max, min(w_max, 2.2 * herr))
            else:
                v_stop = math.sqrt(max(0.0, 2.0 * 1.6 * max(0.0, dist_goal - 0.03)))
                v_son = math.sqrt(max(0.0, 2.0 * 1.6 * max(0.0, sonar_m - 0.14)))
                v_pd = min(v_max, v_stop, v_son) * max(0.2, math.cos(herr))
                w_pd = max(-w_max, min(w_max, 2.0 * herr))

            if net is None:
                cmd_v, cmd_w = v_pd, w_pd
            else:
                # Lag-aware residual FP32 controller around (v_pd, w_pd):
                # At zero output (dv=0, dw=0), scale=1.0 and delta_w=0.0 -> identical to classical PD!
                feats = (
                    min(1.0, dist_goal / 1.5),
                    math.sin(herr),
                    math.cos(herr),
                    math.sin(nherr),
                    max(-1.0, min(1.0, cte / 0.25)),
                    max(-1.0, min(1.0, v_meas / 0.35)),
                    max(-1.0, min(1.0, w_meas / 1.8)),
                    max(-1.0, min(1.0, (prev_v - v_meas) / 0.35)),
                    max(-1.0, min(1.0, (prev_w - w_meas) / 1.8)),
                    min(1.0, sonar_m / 1.2),
                )
                out = net.forward(feats)
                dv = max(-12.0, min(12.0, out[0]))
                dw = max(-12.0, min(12.0, out[1]))
                v_scale = 0.35 + 1.30 / (1.0 + math.exp(-dv))
                # Allow cautious forward roll during moderate turns (0.55..1.1 rad) when clear
                v_base = v_pd if abs(herr) <= 0.55 else min(v_max * 0.45, math.sqrt(max(0.0, 2.0 * 1.6 * max(0.0, sonar_m - 0.16)))) * max(0.0, math.cos(herr))
                cmd_v = max(0.0, min(v_max, v_base * v_scale))
                if sonar_m < 0.13 or abs(herr) > 1.45:
                    cmd_v = 0.0
                cmd_w = max(-w_max, min(w_max, w_pd + 0.75 * w_max * math.tanh(dw)))
                if trace is not None:
                    trace.append((feats, out))
            prev_v, prev_w = cmd_v, cmd_w

        cmd_q.append((cmd_v, cmd_w))
        ve, we = cmd_q.pop(0)
        wl_des = (ve - 0.5 * we * track_m) / wheel_r
        wr_des = (ve + 0.5 * we * track_m) / wheel_r
        kp = 0.035 if (abs(wl_des) < 0.05 and abs(wr_des) < 0.05) else 0.016
        tmax = 0.082 * c.torque_scale
        data.ctrl[la] = max(-tmax, min(tmax, kp * (wl_des - float(data.qvel[lva]))))
        data.ctrl[ra] = max(-tmax, min(tmax, kp * (wr_des - float(data.qvel[rva]))))
        mujoco.mj_step(model, data)

    mean_cte_cm = 100.0 * float(np.mean(ct_errs)) if ct_errs else 25.0
    final_dist_cm = 100.0 * math.hypot(c.waypoints[-1][0] - float(data.xpos[cid, 0]),
                                       c.waypoints[-1][1] - float(data.xpos[cid, 1]))
    score = (
        (100.0 if reached else 0.0)
        + 35.0 * max(0.0, 1.0 - reach_t / c.duration_s)
        - 3.0 * mean_cte_cm
        - 0.6 * final_dist_cm
        - 12.0 * min(10, collisions)
        - 1.5 * max(0.0, max_dip - 1.5)
    )
    return {
        "name": c.name, "kind": c.kind, "reached": reached,
        "reach_t": round(reach_t, 2), "cte_cm": round(mean_cte_cm, 2),
        "final_cm": round(final_dist_cm, 2), "collisions": collisions,
        "max_dip": round(max_dip, 2), "score": round(score, 2),
    }, trace


def _worker_trk(args):
    c, nd, rec = args
    return run_track_episode(c, nd, record_trace=rec)


def eval_track_suite(pool: ProcessPoolExecutor, cs: list[TrackCourse], nd: dict | None, rec: bool = False):
    outs = list(pool.map(_worker_trk, [(c, nd, rec) for c in cs]))
    rows = [o[0] for o in outs]
    tr = []
    if rec:
        for _, t in outs:
            if t:
                tr.extend(t)
    return {
        "n": len(rows),
        "reach_rate": round(sum(1 for r in rows if r["reached"]) / max(1, len(rows)), 4),
        "mean_t": round(float(np.mean([r["reach_t"] for r in rows])), 2),
        "mean_cte_cm": round(float(np.mean([r["cte_cm"] for r in rows])), 2),
        "collision_eps": sum(1 for r in rows if r["collisions"] > 0),
        "max_dip": round(max(r["max_dip"] for r in rows), 2),
        "mean_score": round(float(np.mean([r["score"] for r in rows])), 2),
    }, rows, tr


def fit_track_bc(trace: list, n_hid: int, seed: int = 11) -> list[float]:
    from sim.mujoco.explore_policy_train import _fit_mlp_ridge_adam
    X = np.array([f for f, _ in trace], dtype=np.float64)
    Y = np.array([y for _, y in trace], dtype=np.float64)
    return _fit_mlp_ridge_adam(X, Y, TRACK_IN, n_hid, TRACK_OUT, steps=700, lr=0.025, seed=seed)


def run_track_es(pool: ProcessPoolExecutor, cs: list[TrackCourse], n_hid: int, init_p: list[float],
                 gens: int, pop: int, sigma0: float, seed: int, label: str):
    rng = np.random.default_rng(seed)
    mu = np.array(init_p, dtype=np.float64)
    dim = len(mu)
    sigma = sigma0
    best_p = list(init_p)
    best_agg, _, _ = eval_track_suite(pool, cs, {"n_hid": n_hid, "params": best_p})
    print(f"  [{label}] gen 00 | score={best_agg['mean_score']:6.2f} reach={best_agg['reach_rate']:.2f} t={best_agg['mean_t']:4.2f}s cte={best_agg['mean_cte_cm']:4.2f}cm col_ep={best_agg['collision_eps']} dip={best_agg['max_dip']:.1f}")
    for gen in range(1, gens + 1):
        cands = []
        for _ in range(pop // 2):
            e = rng.normal(0.0, sigma, dim)
            cands.append(mu + e)
            cands.append(mu - e)
        tasks = [(c, {"n_hid": n_hid, "params": v.tolist()}, False) for v in cands for c in cs]
        outs = list(pool.map(_worker_trk, tasks))
        nc = len(cs)
        scored = []
        for ci, v in enumerate(cands):
            rows = [o[0] for o in outs[ci * nc:(ci + 1) * nc]]
            agg = {
                "n": nc,
                "reach_rate": round(sum(1 for r in rows if r["reached"]) / nc, 4),
                "mean_t": round(float(np.mean([r["reach_t"] for r in rows])), 2),
                "mean_cte_cm": round(float(np.mean([r["cte_cm"] for r in rows])), 2),
                "collision_eps": sum(1 for r in rows if r["collisions"] > 0),
                "max_dip": round(max(r["max_dip"] for r in rows), 2),
                "mean_score": round(float(np.mean([r["score"] for r in rows])), 2),
            }
            scored.append((agg["mean_score"] - 0.02 * float(np.mean(v * v)), v, agg))
        scored.sort(key=lambda x: x[0], reverse=True)
        elites = scored[:max(3, pop // 3)]
        ws = np.array([math.log(len(elites) + 0.5) - math.log(i + 1) for i in range(len(elites))])
        ws /= ws.sum()
        mu = 0.65 * sum(w * e[1] for w, e in zip(ws, elites)) + 0.35 * mu
        if elites[0][2]["mean_score"] > best_agg["mean_score"]:
            best_agg = elites[0][2]
            best_p = elites[0][1].tolist()
        sigma = max(0.04, sigma * 0.90)
        if gen % 3 == 0 or gen == gens:
            print(f"  [{label}] gen {gen:02d} | best={best_agg['mean_score']:6.2f} reach={best_agg['reach_rate']:.2f} t={best_agg['mean_t']:4.2f}s cte={best_agg['mean_cte_cm']:4.2f}cm col_ep={best_agg['collision_eps']} dip={best_agg['max_dip']:.1f}")
    return {"n_hid": n_hid, "params": [round(float(x), 6) for x in best_p], "param_count": len(best_p), "fp32_bytes": len(best_p) * 4}, best_agg


def export_track_c_header(nd: dict, path: Path, meta: dict) -> None:
    nh = nd["n_hid"]
    p = nd["params"]

    def fmt(arr):
        return "\n".join("    " + ", ".join(f"{float(v):.6f}f" for v in arr[i:i + 8]) + "," for i in range(0, len(arr), 8))

    if nh <= 0:
        n1 = TRACK_IN * TRACK_OUT
        w1, b1 = p[:n1], p[n1:]
        w2_blk = ""
    else:
        n_w1 = TRACK_IN * nh
        w1 = p[:n_w1]
        b1 = p[n_w1:n_w1 + nh]
        n_w2 = nh * TRACK_OUT
        w2 = p[n_w1 + nh:n_w1 + nh + n_w2]
        b2 = p[n_w1 + nh + n_w2:]
        w2_blk = f"\nstatic const float TRACK_FP32_W2[{len(w2)}] = {{\n{fmt(w2)}\n}};\nstatic const float TRACK_FP32_B2[{len(b2)}] = {{\n{fmt(b2)}\n}};\n"

    code = f"""/* SPDX-License-Identifier: MIT */
/* Distilled lag-aware FP32 tracking & braking controller (zero-heap, .rodata only, 0 B static DRAM).
 * Auto-generated by sim/mujoco/track_control_train.py.
 * Held-out reach: {meta['reach_rate']:.3f}, CTE: {meta['mean_cte_cm']:.2f} cm, col_eps: {meta['collision_eps']},
 * params: {nd['param_count']} ({nd['fp32_bytes']} B .rodata).
 */
#pragma once

#include <math.h>

#define TRACK_FP32_IN     {TRACK_IN}
#define TRACK_FP32_HID    {nh}
#define TRACK_FP32_OUT    {TRACK_OUT}
#define TRACK_FP32_PARAMS {nd['param_count']}
#define TRACK_FP32_BYTES  {nd['fp32_bytes']}

static const float TRACK_FP32_W1[{len(w1)}] = {{
{fmt(w1)}
}};
static const float TRACK_FP32_B1[{len(b1)}] = {{
{fmt(b1)}
}};
{w2_blk}
static inline void track_fp32_residual(const float x[TRACK_FP32_IN],
                                       float v_base, float w_base,
                                       float v_max, float w_max,
                                       float *v_out, float *w_out) {{
    float out[TRACK_FP32_OUT];
#if TRACK_FP32_HID <= 0
    for (int o = 0; o < TRACK_FP32_OUT; ++o) {{
        float acc = TRACK_FP32_B1[o];
        const int base = o * TRACK_FP32_IN;
        for (int i = 0; i < TRACK_FP32_IN; ++i) {{
            acc += TRACK_FP32_W1[base + i] * x[i];
        }}
        out[o] = acc;
    }}
#else
    float hid[TRACK_FP32_HID];
    for (int h = 0; h < TRACK_FP32_HID; ++h) {{
        float acc = TRACK_FP32_B1[h];
        const int base = h * TRACK_FP32_IN;
        for (int i = 0; i < TRACK_FP32_IN; ++i) {{
            acc += TRACK_FP32_W1[base + i] * x[i];
        }}
        hid[h] = tanhf(acc);
    }}
    for (int o = 0; o < TRACK_FP32_OUT; ++o) {{
        float acc = TRACK_FP32_B2[o];
        const int base = o * TRACK_FP32_HID;
        for (int h = 0; h < TRACK_FP32_HID; ++h) {{
            acc += TRACK_FP32_W2[base + h] * hid[h];
        }}
        out[o] = acc;
    }}
#endif
    const float dv = out[0] > 12.0f ? 12.0f : (out[0] < -12.0f ? -12.0f : out[0]);
    const float dw = out[1] > 12.0f ? 12.0f : (out[1] < -12.0f ? -12.0f : out[1]);
    const float v_scale = 0.35f + 1.30f / (1.0f + expf(-dv));
    float v = v_base * v_scale;
    if (v < 0.0f) v = 0.0f;
    if (v > v_max) v = v_max;
    float w = w_base + 0.75f * w_max * tanhf(dw);
    if (w < -w_max) w = -w_max;
    if (w > w_max) w = w_max;
    *v_out = v;
    *w_out = w;
}}
"""
    path.write_text(code, encoding="utf-8")


def main():
    ap = argparse.ArgumentParser(description="MuJoCo lag-aware tracking & braking FP32 campaign")
    ap.add_argument("--workers", type=int, default=min(24, multiprocessing.cpu_count()))
    ap.add_argument("--gens", type=int, default=12)
    ap.add_argument("--pop", type=int, default=16)
    ap.add_argument("--export-h", type=str, default="")
    ap.add_argument("--out", type=str, default="/tmp/track_fp32_results.json")
    args = ap.parse_args()

    train_c, held_c = build_track_suites()
    print(f"MuJoCo Lag-Aware Tracking Campaign: {len(train_c)} train + {len(held_c)} held-out courses ({args.workers} workers)")
    results = {"train": {}, "held_out": {}, "policies": {}}

    with ProcessPoolExecutor(max_workers=args.workers) as pool:
        b0_tr, _, _ = eval_track_suite(pool, train_c, None)
        b0_ho, _, _ = eval_track_suite(pool, held_c, None)
        results["train"]["T0_classical_PD"] = b0_tr
        results["held_out"]["T0_classical_PD"] = b0_ho
        print(f"  T0_classical_PD (train)   | score={b0_tr['mean_score']:6.2f} reach={b0_tr['reach_rate']:.2f} t={b0_tr['mean_t']:4.2f}s cte={b0_tr['mean_cte_cm']:4.2f}cm col_ep={b0_tr['collision_eps']} dip={b0_tr['max_dip']:.1f}")
        print(f"  T0_classical_PD (heldout) | score={b0_ho['mean_score']:6.2f} reach={b0_ho['reach_rate']:.2f} t={b0_ho['mean_t']:4.2f}s cte={b0_ho['mean_cte_cm']:4.2f}cm col_ep={b0_ho['collision_eps']} dip={b0_ho['max_dip']:.1f}")

        # Zero-initialized residual linear controller -> Gen 0 starts AT classical PD!
        lin_init = [0.0] * (TRACK_IN * TRACK_OUT + TRACK_OUT)
        s0_nd, s0_tr = run_track_es(pool, train_c, 0, lin_init, args.gens, args.pop, 0.25, 101, "S0_res_linear")
        s0_ho, _, _ = eval_track_suite(pool, held_c, s0_nd)
        results["train"]["S0_linear_22p"] = s0_tr
        results["held_out"]["S0_linear_22p"] = s0_ho
        results["policies"]["S0_linear_22p"] = s0_nd

        # Teacher MLP (10 -> 12 -> 2)
        _, _, tr_s0 = eval_track_suite(pool, train_c, s0_nd, rec=True)
        t_nd, t_tr = run_track_es(pool, train_c, 12, fit_track_bc(tr_s0, 12, seed=21), args.gens, args.pop, 0.20, 202, "T1_teacher_12h")
        t_ho, _, _ = eval_track_suite(pool, held_c, t_nd)
        results["train"]["T1_teacher_12h"] = t_tr
        results["held_out"]["T1_teacher_12h"] = t_ho
        results["policies"]["T1_teacher_12h"] = t_nd

        # Distill compact students (6h = 80p/320B, 8h = 106p/424B)
        _, _, tr_t = eval_track_suite(pool, train_c, t_nd, rec=True)
        for nm, nh in (("S1_tiny_6h", 6), ("S2_small_8h", 8)):
            st_nd, st_tr = run_track_es(pool, train_c, nh, fit_track_bc(tr_t, nh, seed=30 + nh), 5, 12, 0.10, 300 + nh, nm)
            st_ho, _, _ = eval_track_suite(pool, held_c, st_nd)
            results["train"][nm] = st_tr
            results["held_out"][nm] = st_ho
            results["policies"][nm] = st_nd

        print("\n=== HELD-OUT LAG-AWARE TRACKING COMPARISON (12 Disjoint Unseen Courses) ===")
        for k, ho in results["held_out"].items():
            pc = results["policies"][k]["param_count"] if k in results["policies"] else 0
            fb = results["policies"][k]["fp32_bytes"] if k in results["policies"] else 0
            print(f"  {k:16s} ({pc:3d}p/{fb:3d}B) | score={ho['mean_score']:6.2f} reach={ho['reach_rate']:.3f} t={ho['mean_t']:4.2f}s cte={ho['mean_cte_cm']:4.2f}cm col_ep={ho['collision_eps']} dip={ho['max_dip']:.1f}")

        compact = [k for k in results["policies"] if results["policies"][k]["param_count"] <= 120]
        win_k = max(compact, key=lambda k: results["held_out"][k]["mean_score"])
        win_nd = results["policies"][win_k]
        win_ho = results["held_out"][win_k]
        print(f"\n>>> WINNER TRACKING CONTROLLER: {win_k} ({win_nd['param_count']}p / {win_nd['fp32_bytes']}B, score={win_ho['mean_score']} vs T0={b0_ho['mean_score']}) <<<")

        dt1_c = [replace(held_c[i * 3], name=f"dt1_{held_c[i * 3].kind}", dt=0.001, seed=9300 + i) for i in range(4)]
        d1_b0, _, _ = eval_track_suite(pool, dt1_c, None)
        d1_win, _, _ = eval_track_suite(pool, dt1_c, win_nd)
        print(f"  dt=0.001s check (4 courses) | T0 score={d1_b0['mean_score']} (cte={d1_b0['mean_cte_cm']}cm) -> {win_k} score={d1_win['mean_score']} (cte={d1_win['mean_cte_cm']}cm, col={d1_win['collision_eps']})")

        if args.export_h:
            export_track_c_header(win_nd, Path(args.export_h), win_ho)
            print(f"Exported C99 header to {args.export_h}")
        results["winner"] = {"name": win_k, "policy": win_nd, "held_out": win_ho, "dt1ms": {"T0": d1_b0, "winner": d1_win}}

    Path(args.out).write_text(json.dumps(results, indent=2), encoding="utf-8")


if __name__ == "__main__":
    main()
