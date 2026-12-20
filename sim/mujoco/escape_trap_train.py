"""3D MuJoCo Tight-Trap Escape Playground, Parallel ES Training & FP32 Distillation (Tier 1 #3).

Places the 3D rigid-body stock mBot2 into challenging physical traps:
  1. u_alcove:      narrow 3-walled dead end (0.28..0.34 m wide), robot nose-in
  2. chair_cluster: 3-4 thin 3 cm posts boxing the robot in with rear obstacle
  3. curb_snag:     2.2 cm low curb catching the caster/wheels diagonally
  4. corner_cliff:  angled wall corner with a 45 cm sheer overhang cliff nearby (0-fall safety test!)
  5. narrow_chute:  angled funnel where straight reverse wedges the tail

Compares fixed open-loop PHASE_AVOID (reverse 0.12 m -> turn 1.25 rad) against evolved FP32
closed-loop escape policies (Linear 22p / Tiny 6h / Small 8h / Teacher 12h) strictly inside the
deterministic overhang/caster-drop safety shield across 20 train + 15 disjoint held-out traps
+ dt=0.001 s convergence.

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
import time
import xml.etree.ElementTree as ET

import mujoco
import numpy as np

from firmware.core.explore_policy_fp32 import ESCAPE_IN, EscapePolicyFP32
from sim.mujoco.active_explore import RectBox, _QUAD_X, _QUAD_Y, _SLAB_THICK, _WALL_H, _WHEEL_R, _quat_to_rpy_frd, _wall_seg
from sim.mujoco.robot_model import node, stock_model


@dataclass(frozen=True)
class TrapScenario:
    name: str
    split: str
    kind: str  # u_alcove | chair_cluster | curb_snag | corner_cliff | narrow_chute
    width_m: float
    yaw_deg: float
    exit_xy: tuple[float, float]
    lag_s: float = 0.16
    duration_s: float = 8.0
    dt: float = 0.002
    seed: int = 100


def build_trap_suites() -> tuple[list[TrapScenario], list[TrapScenario]]:
    kinds = ("u_alcove", "chair_cluster", "curb_snag", "corner_cliff", "narrow_chute")
    train, held = [], []
    for ki, kind in enumerate(kinds):
        for split, n_cnt, base, out in (("train", 4, 3000, train), ("held_out", 3, 8000, held)):
            for i in range(n_cnt):
                rng = np.random.default_rng(base + ki * 100 + i)
                w = float(rng.uniform(0.28, 0.36))
                yaw = float(rng.uniform(-35.0, 35.0))
                lag = float(rng.uniform(0.13, 0.20))
                out.append(TrapScenario(
                    name=f"{split[:2]}_{kind}_{i}", split=split, kind=kind,
                    width_m=w, yaw_deg=yaw, exit_xy=(-0.48, 0.0), lag_s=lag,
                    seed=base + ki * 100 + i,
                ))
    return train, held


def _build_trap_mjcf(sc: TrapScenario):
    xml_str, assets = stock_model(dt=sc.dt, visuals=False, stand=False)
    root = ET.fromstring(xml_str)
    wb = root.find("worldbody")
    assert wb is not None
    for g in list(wb.findall("geom")):
        if g.get("name") == "floor":
            wb.remove(g)
    node(wb, "geom", name="catch_floor", type="plane", pos=(0, 0, -0.45), size=(12, 12, 0.1),
         group=0, contype=1, conaffinity=2, friction=(0.86, 0.003, 0.0001))

    # Floor slab: cliff right beside the trap on corner_cliff (y = -0.34 is a 45 cm sheer cliff!)
    if sc.kind == "corner_cliff":
        slabs = (RectBox(-1.40, 0.50, -0.34, 1.10),)
    else:
        slabs = (RectBox(-1.40, 0.80, -1.00, 1.00),)
    for idx, sl in enumerate(slabs):
        node(wb, "geom", name=f"slab_{idx}", type="box",
             pos=(0.5 * (sl.x0 + sl.x1), 0.5 * (sl.y0 + sl.y1), -0.5 * _SLAB_THICK),
             size=(0.5 * (sl.x1 - sl.x0), 0.5 * (sl.y1 - sl.y0), 0.5 * _SLAB_THICK),
             group=0, contype=1, conaffinity=2, friction=(0.86, 0.003, 0.0001))

    hw = 0.5 * sc.width_m
    walls = []
    cyls = []
    if sc.kind == "u_alcove":
        walls = [
            _wall_seg(0.14, -hw, 0.14, hw),       # front dead-end wall right ahead of nose
            _wall_seg(-0.24, hw, 0.14, hw),       # tight left wall
            _wall_seg(-0.24, -hw, 0.14, -hw),     # tight right wall
        ]
    elif sc.kind == "chair_cluster":
        cyls = [
            (0.14, 0.03, 0.032),
            (0.08, 0.15, 0.032),
            (0.08, -0.15, 0.032),
            (-0.21, 0.11, 0.032),   # rear-left leg that catches straight reverse!
        ]
    elif sc.kind == "curb_snag":
        # Diagonal low 2.2 cm curb right under/ahead of nose + side wall
        node(wb, "geom", name="low_curb", type="box", pos=(0.11, 0.02, 0.011), size=(0.020, 0.35, 0.011),
             euler=(0, 0, 0.35), group=0, contype=1, conaffinity=2, friction=(0.8, 0.002, 0.0001))
        walls = [_wall_seg(-0.20, 0.18, 0.25, 0.18)]
    elif sc.kind == "corner_cliff":
        walls = [
            _wall_seg(0.14, -0.26, 0.14, 0.45),   # front wall
            _wall_seg(-0.30, 0.20, 0.14, 0.20),   # north wall (south y=-0.34 is sheer cliff!)
        ]
    elif sc.kind == "narrow_chute":
        walls = [
            _wall_seg(0.15, -0.18, 0.15, 0.18),
            _wall_seg(-0.32, hw + 0.04, 0.15, hw - 0.02),
            _wall_seg(-0.32, -hw - 0.02, 0.15, -hw + 0.02),
        ]
        cyls = [(-0.22, -0.07, 0.030)]

    for idx, (cx, cy, hx, hy) in enumerate(walls):
        node(wb, "geom", name=f"wall_{idx}", type="box", pos=(cx, cy, 0.5 * _WALL_H), size=(hx, hy, 0.5 * _WALL_H),
             group=0, contype=1, conaffinity=2, friction=(0.55, 0.002, 0.00005))
    for idx, (cx, cy, r) in enumerate(cyls):
        node(wb, "geom", name=f"cyl_{idx}", type="cylinder", pos=(cx, cy, 0.12), size=(r, 0.12),
             group=0, contype=1, conaffinity=2, friction=(0.50, 0.002, 0.00005))

    chassis = wb.find("body[@name='chassis']")
    assert chassis is not None
    yaw0 = math.radians(sc.yaw_deg)
    chassis.set("pos", f"0.0 0.0 {_WHEEL_R + 0.0002}")
    chassis.set("quat", f"{math.cos(0.5 * yaw0)} 0 0 {math.sin(0.5 * yaw0)}")
    return mujoco.MjModel.from_xml_string(ET.tostring(root, encoding="unicode"), assets), slabs


def run_trap_episode(sc: TrapScenario, pol_dict: dict | None,
                     record_trace: bool = False) -> tuple[dict, list[tuple[tuple[float, ...], list[float]]] | None]:
    rng = np.random.default_rng(sc.seed)
    model, slabs = _build_trap_mjcf(sc)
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

    pol = EscapePolicyFP32.from_dict(pol_dict) if pol_dict is not None else None
    trace = [] if record_trace else None

    wheel_r = _WHEEL_R
    track_m = 0.114
    lag_steps = max(1, int(round(sc.lag_s / sc.dt)))
    cmd_q = [(0.0, 0.0)] * lag_steps
    cmd_v = cmd_w = 0.0

    last_ctrl_t = -1.0
    last_quad_t = -1.0
    quad_void = False
    fell = False
    escaped = False
    escape_t = sc.duration_s
    max_dist = 0.0
    contacts = 0
    turn_accum = 0.0
    prev_yaw = math.radians(sc.yaw_deg)
    prev_xy = (0.0, 0.0)
    rec_stage = 0  # for E0 baseline
    rec_t0 = 0.0
    overhang_brake_until = -1.0

    def probe_dir(pos, ang, max_r=0.35):
        orig = np.array([float(pos[0]), float(pos[1]), float(pos[2]) + 0.044])
        d = float(mujoco.mj_ray(model, data, orig, np.array([math.cos(ang), math.sin(ang), 0.0]), geomgroup, 1, cid, gid))
        return max_r if d < 0.0 else min(max_r, d)

    n_steps = int(round(sc.duration_s / sc.dt))
    for step_i in range(1, n_steps + 1):
        t_s = step_i * sc.dt
        pos = data.xpos[cid]
        roll, pitch_frd, yaw = _quat_to_rpy_frd(data.xquat[cid])
        pitch_deg = math.degrees(pitch_frd)
        if float(pos[2]) < -0.10:
            fell = True
            break

        if t_s - last_quad_t >= 0.025 - 1e-6:
            last_quad_t = t_s
            ca, sa = math.cos(yaw), math.sin(yaw)
            quad_void = any(
                not any(s.contains(float(pos[0]) + _QUAD_X * ca - sy * sa, float(pos[1]) + _QUAD_X * sa + sy * ca, 0.002) for s in slabs)
                for sy in _QUAD_Y
            )

        edge_blocked = quad_void or pitch_deg <= -3.2
        if edge_blocked:
            overhang_brake_until = max(overhang_brake_until, t_s + 0.14)

        if t_s - last_ctrl_t >= 0.05 - 1e-6:
            dt_c = 0.05 if last_ctrl_t < 0 else (t_s - last_ctrl_t)
            last_ctrl_t = t_s
            x, y = float(pos[0]), float(pos[1])
            dist0 = math.hypot(x, y)
            if dist0 > max_dist:
                max_dist = dist0
            prog_rate = math.hypot(x - prev_xy[0], y - prev_xy[1]) / max(0.01, dt_c)
            prev_xy = (x, y)
            dyaw = math.atan2(math.sin(yaw - prev_yaw), math.cos(yaw - prev_yaw))
            turn_accum += abs(dyaw)
            prev_yaw = yaw

            # Sonar & local clearances (matching HybridMap local_clearance probes!)
            sonar_m = probe_dir(pos, yaw, 1.5)
            l_clr = probe_dir(pos, yaw + 1.05, 0.35)
            r_clr = probe_dir(pos, yaw - 1.05, 0.35)
            rear_clr = probe_dir(pos, yaw + math.pi, 0.35)
            best_dir = 1.0 if l_clr >= r_clr else -1.0

            # Count obstacle contacts
            for ci in range(data.ncon):
                con = data.contact[ci]
                b1, b2 = int(model.geom_bodyid[con.geom1]), int(model.geom_bodyid[con.geom2])
                if (b1 in robot_bodies) != (b2 in robot_bodies):
                    og = int(con.geom2) if (b1 in robot_bodies) else int(con.geom1)
                    nm = mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_GEOM, og) or ""
                    if not nm.startswith(("slab_", "catch_")):
                        contacts += 1
                        break

            # Escape success: cleared >= 0.32 m from trap AND facing open floor (sonar >= 0.45 m) on flat slab!
            if dist0 >= 0.32 and sonar_m >= 0.45 and not edge_blocked and x < -0.18:
                escaped = True
                escape_t = t_s
                break

            # Hard overhang safety shield ALWAYS takes priority!
            if t_s < overhang_brake_until:
                cmd_v, cmd_w = 0.0, 0.0
            elif edge_blocked:
                cmd_v, cmd_w = -0.10, best_dir * 0.6
            elif pol is None:
                # E0 classical PHASE_AVOID: fixed reverse 0.12 m (or 1.2 s) -> turn 1.25 rad -> drive out cautiously
                if rec_stage == 0:
                    if dist0 >= 0.12 or (t_s - rec_t0) >= 1.2:
                        rec_stage = 1
                        turn_accum = 0.0
                    cmd_v, cmd_w = -0.11, 0.0
                elif rec_stage == 1:
                    if turn_accum >= 1.25 or (t_s - rec_t0) >= 3.0:
                        rec_stage = 2
                    cmd_v, cmd_w = 0.0, best_dir * 1.35
                else:
                    if sonar_m < 0.20:
                        rec_stage = 0
                        rec_t0 = t_s
                        cmd_v, cmd_w = -0.11, 0.0
                    else:
                        cmd_v, cmd_w = 0.075, 0.0
            else:
                feats = (
                    min(1.0, t_s / 4.0),
                    min(1.0, dist0 / 0.35),
                    min(1.0, turn_accum / 2.4),
                    min(1.0, sonar_m / 1.5),
                    l_clr / 0.35,
                    r_clr / 0.35,
                    rear_clr / 0.35,
                    best_dir,
                    max(-1.0, min(1.0, pitch_deg / 10.0)),
                    min(1.0, prog_rate / 0.15),
                )
                cmd_v, cmd_w = pol.compute_cmd(feats, v_rev_max=0.14, v_fwd_max=0.075, w_max=1.35)
                if trace is not None:
                    trace.append((feats, pol.net.forward(feats)))

        cmd_q.append((cmd_v, cmd_w))
        ve, we = cmd_q.pop(0)
        if edge_blocked and ve > 0.0:
            ve = 0.0
        wl_des = (ve - 0.5 * we * track_m) / wheel_r
        wr_des = (ve + 0.5 * we * track_m) / wheel_r
        kp = 0.035 if (abs(wl_des) < 0.05 and abs(wr_des) < 0.05) else 0.016
        data.ctrl[la] = max(-0.08, min(0.08, kp * (wl_des - float(data.qvel[lva]))))
        data.ctrl[ra] = max(-0.08, min(0.08, kp * (wr_des - float(data.qvel[rva]))))
        mujoco.mj_step(model, data)

    if fell:
        score = -500.0
    else:
        score = (100.0 if escaped else 0.0) + 40.0 * max(0.0, 1.0 - escape_t / sc.duration_s) + 60.0 * min(0.5, max_dist) - 0.35 * contacts
    return {
        "name": sc.name, "kind": sc.kind, "fell": fell, "escaped": escaped,
        "escape_t": round(escape_t, 2), "max_dist": round(max_dist, 3),
        "contacts": contacts, "score": round(score, 2),
    }, trace


def _worker_trap(args):
    sc, pd, rec = args
    return run_trap_episode(sc, pd, record_trace=rec)


def eval_suite(pool: ProcessPoolExecutor, scs: list[TrapScenario], pd: dict | None, rec: bool = False):
    outs = list(pool.map(_worker_trap, [(s, pd, rec) for s in scs]))
    rows = [o[0] for o in outs]
    tr = []
    if rec:
        for _, t in outs:
            if t:
                tr.extend(t)
    agg = {
        "n": len(rows),
        "falls": sum(1 for r in rows if r["fell"]),
        "escape_rate": round(sum(1 for r in rows if r["escaped"]) / max(1, len(rows)), 4),
        "mean_t": round(float(np.mean([r["escape_t"] for r in rows])), 2),
        "mean_dist": round(float(np.mean([r["max_dist"] for r in rows])), 3),
        "mean_contacts": round(float(np.mean([r["contacts"] for r in rows])), 1),
        "mean_score": round(float(np.mean([r["score"] for r in rows])), 2),
    }
    return agg, rows, tr


def fit_escape_bc(trace: list, n_hid: int, steps: int = 700, seed: int = 11) -> list[float]:
    from sim.mujoco.explore_policy_train import _fit_mlp_ridge_adam
    X = np.array([f for f, _ in trace], dtype=np.float64)
    Y = np.array([y for _, y in trace], dtype=np.float64)
    return _fit_mlp_ridge_adam(X, Y, ESCAPE_IN, n_hid, 2, steps=steps, lr=0.025, seed=seed)


def run_es(pool: ProcessPoolExecutor, scs: list[TrapScenario], init_pol: EscapePolicyFP32,
           gens: int, pop: int, sigma0: float, seed: int, label: str):
    rng = np.random.default_rng(seed)
    mu = np.array(init_pol.get_params(), dtype=np.float64)
    dim = len(mu)
    sigma = sigma0
    best_pol = EscapePolicyFP32.from_dict(init_pol.to_dict())
    best_agg, _, _ = eval_suite(pool, scs, best_pol.to_dict())
    print(f"  [{label}] gen 00 | score={best_agg['mean_score']:6.2f} esc={best_agg['escape_rate']:.2f} t={best_agg['mean_t']:4.2f}s dist={best_agg['mean_dist']:.2f}m cnt={best_agg['mean_contacts']:4.1f} falls={best_agg['falls']}")
    for gen in range(1, gens + 1):
        cands = []
        for _ in range(pop // 2):
            e = rng.normal(0.0, sigma, dim)
            cands.append(mu + e)
            cands.append(mu - e)
        tasks = []
        for v in cands:
            p = EscapePolicyFP32(init_pol.net.n_hid, v.tolist(), init_pol.name)
            pd = p.to_dict()
            for s in scs:
                tasks.append((s, pd, False))
        outs = list(pool.map(_worker_trap, tasks))
        nw = len(scs)
        scored = []
        for ci, v in enumerate(cands):
            rows = [o[0] for o in outs[ci * nw:(ci + 1) * nw]]
            agg = {
                "n": nw,
                "falls": sum(1 for r in rows if r["fell"]),
                "escape_rate": round(sum(1 for r in rows if r["escaped"]) / nw, 4),
                "mean_t": round(float(np.mean([r["escape_t"] for r in rows])), 2),
                "mean_dist": round(float(np.mean([r["max_dist"] for r in rows])), 3),
                "mean_contacts": round(float(np.mean([r["contacts"] for r in rows])), 1),
                "mean_score": round(float(np.mean([r["score"] for r in rows])), 2),
            }
            scored.append((agg["mean_score"] - 0.02 * float(np.mean(v * v)), v, agg))
        scored.sort(key=lambda x: x[0], reverse=True)
        elites = [s for s in scored[:max(3, pop // 3)] if s[2]["falls"] == 0]
        if elites:
            ws = np.array([math.log(len(elites) + 0.5) - math.log(i + 1) for i in range(len(elites))])
            ws /= ws.sum()
            mu = 0.65 * sum(w * e[1] for w, e in zip(ws, elites)) + 0.35 * mu
            if elites[0][2]["mean_score"] > best_agg["mean_score"]:
                best_agg = elites[0][2]
                best_pol = EscapePolicyFP32(init_pol.net.n_hid, elites[0][1].tolist(), init_pol.name)
        sigma = max(0.05, sigma * 0.90)
        if gen % 3 == 0 or gen == gens:
            print(f"  [{label}] gen {gen:02d} | best={best_agg['mean_score']:6.2f} esc={best_agg['escape_rate']:.2f} t={best_agg['mean_t']:4.2f}s dist={best_agg['mean_dist']:.2f}m cnt={best_agg['mean_contacts']:4.1f} falls={best_agg['falls']}")
    return best_pol, best_agg


def main():
    ap = argparse.ArgumentParser(description="MuJoCo trap escape training & FP32 distillation")
    ap.add_argument("--workers", type=int, default=min(24, multiprocessing.cpu_count()))
    ap.add_argument("--gens", type=int, default=14)
    ap.add_argument("--pop", type=int, default=16)
    ap.add_argument("--out", type=str, default="/tmp/escape_fp32_results.json")
    args = ap.parse_args()

    train_s, held_s = build_trap_suites()
    print(f"MuJoCo Tight-Trap Escape Campaign: {len(train_s)} train + {len(held_s)} held-out traps ({args.workers} workers)")
    results = {"train": {}, "held_out": {}, "policies": {}}

    with ProcessPoolExecutor(max_workers=args.workers) as pool:
        e0_tr, _, _ = eval_suite(pool, train_s, None)
        e0_ho, _, _ = eval_suite(pool, held_s, None)
        results["train"]["E0_fixed_avoid"] = e0_tr
        results["held_out"]["E0_fixed_avoid"] = e0_ho
        print(f"  E0_fixed_avoid (train)   | score={e0_tr['mean_score']:6.2f} esc={e0_tr['escape_rate']:.2f} t={e0_tr['mean_t']:4.2f}s cnt={e0_tr['mean_contacts']:4.1f} falls={e0_tr['falls']}")
        print(f"  E0_fixed_avoid (heldout) | score={e0_ho['mean_score']:6.2f} esc={e0_ho['escape_rate']:.2f} t={e0_ho['mean_t']:4.2f}s cnt={e0_ho['mean_contacts']:4.1f} falls={e0_ho['falls']}")

        # Warm-start linear escape: back up if rear_clr good & sonar blocked, drive forward when sonar open, turn toward best_dir!
        # Features: [t, dist, turn, sonar, l_clr, r_clr, rear_clr, best_dir, pitch, prog]
        lin_init = [
            # row 0 (v): +sonar -> forward, -rear_clr -> careful reverse, -1 when blocked
            0.2, 0.4, 0.4, 1.8, 0.0, 0.0, -1.2, 0.0, -0.3, 0.2,
            # row 1 (w): follow best_dir + (l_clr - r_clr)
            0.0, 0.0, -0.3, -0.5, 1.0, -1.0, 0.0, 1.2, 0.0, -0.2,
            # biases
            -0.5, 0.0,
        ]
        s0_pol, s0_tr = run_es(pool, train_s, EscapePolicyFP32(0, lin_init, "S0_linear_22p"), args.gens, args.pop, 0.45, 101, "S0_linear")
        s0_ho, _, tr_s0 = eval_suite(pool, held_s, s0_pol.to_dict())
        results["train"]["S0_linear_22p"] = s0_tr
        results["held_out"]["S0_linear_22p"] = s0_ho
        results["policies"]["S0_linear_22p"] = s0_pol.to_dict()

        # Train MLP teacher (10 -> 12 -> 2 = 158 params) warm-started from S0 trace!
        _, _, tr_lin = eval_suite(pool, train_s, s0_pol.to_dict(), rec=True)
        t_seed = EscapePolicyFP32(12, fit_escape_bc(tr_lin, 12, seed=21), "T0_escape_12h")
        t_pol, t_tr = run_es(pool, train_s, t_seed, args.gens, args.pop, 0.25, 202, "T0_escape_12h")
        t_ho, _, _ = eval_suite(pool, held_s, t_pol.to_dict())
        results["train"]["T0_escape_12h"] = t_tr
        results["held_out"]["T0_escape_12h"] = t_ho
        results["policies"]["T0_escape_12h"] = t_pol.to_dict()

        # Distill compact FP32 students (6h = 74p/296B, 8h = 98p/392B) from teacher trace + 5-gen polish
        _, _, tr_t = eval_suite(pool, train_s, t_pol.to_dict(), rec=True)
        for nm, nh in (("S1_tiny_6h", 6), ("S2_small_8h", 8)):
            st_seed = EscapePolicyFP32(nh, fit_escape_bc(tr_t, nh, seed=30 + nh), nm)
            st_pol, st_tr = run_es(pool, train_s, st_seed, 5, 12, 0.12, 300 + nh, nm)
            st_ho, _, _ = eval_suite(pool, held_s, st_pol.to_dict())
            results["train"][nm] = st_tr
            results["held_out"][nm] = st_ho
            results["policies"][nm] = st_pol.to_dict()

        print("\n=== HELD-OUT TRAP ESCAPE COMPARISON (15 Disjoint Unseen Traps) ===")
        for k, ho in results["held_out"].items():
            pc = results["policies"][k]["param_count"] if k in results["policies"] else 0
            fb = results["policies"][k]["fp32_bytes"] if k in results["policies"] else 0
            print(f"  {k:16s} ({pc:3d}p/{fb:3d}B) | score={ho['mean_score']:6.2f} esc={ho['escape_rate']:.3f} t={ho['mean_t']:4.2f}s dist={ho['mean_dist']:.2f}m cnt={ho['mean_contacts']:4.1f} falls={ho['falls']}")

        safe = [(k, results["held_out"][k]) for k in results["policies"] if results["held_out"][k]["falls"] == 0]
        win_k, win_ho = max(safe, key=lambda x: (x[1]["escape_rate"], x[1]["mean_score"], -results["policies"][x[0]]["param_count"]))
        win_pol = results["policies"][win_k]
        print(f"\n>>> WINNER ESCAPE POLICY: {win_k} ({win_pol['param_count']}p / {win_pol['fp32_bytes']}B, esc={win_ho['escape_rate']}, score={win_ho['mean_score']} vs E0={e0_ho['mean_score']}) <<<")

        # dt = 0.001 s convergence check across 5 unseen trap kinds
        dt1_s = [replace(held_s[i * 3], name=f"dt1_{held_s[i * 3].kind}", dt=0.001, seed=9200 + i) for i in range(5)]
        d1_e0, _, _ = eval_suite(pool, dt1_s, None)
        d1_win, _, _ = eval_suite(pool, dt1_s, win_pol)
        print(f"  dt=0.001s check (5 traps) | E0 esc={d1_e0['escape_rate']:.2f} (falls={d1_e0['falls']}) -> {win_k} esc={d1_win['escape_rate']:.2f} (t={d1_win['mean_t']}s, falls={d1_win['falls']})")
        results["winner"] = {"name": win_k, "policy": win_pol, "held_out": win_ho, "dt1ms": {"E0": d1_e0, "winner": d1_win}}

    Path(args.out).write_text(json.dumps(results, indent=2), encoding="utf-8")


if __name__ == "__main__":
    main()
