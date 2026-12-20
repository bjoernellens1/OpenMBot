"""Procedural wide-open MuJoCo worlds with many random small objects (Refs #127).

Primary large-scale simulation suite for evaluating wide-cone (+-15 deg) ultrasonic mapping,
near-vs-far object separation, kinematic cone-edge inference (vanishing side echoes during
forward motion & turn-edge entry/exit), map-conditioned echo localization, and farthest
verified clear-path horizon in wide-open cluttered arenas (8 m x 8 m, 16..38 random small
cylinders & randomly oriented small boxes per world).

Cross-validated on matched seeds against Gazebo Harmonic (`sim/gazebo/procedural_clutter.py`).
Pure simulation — zero physical robot actuation.
"""
from __future__ import annotations

import argparse
from dataclasses import asdict
import json
import math
import multiprocessing as mp
from pathlib import Path
import time
import xml.etree.ElementTree as ET

import mujoco
import numpy as np

from openmbot.ground_eskf import GroundESKF, WheelFusionTuning
from openmbot.model import mbot2_spec as spec
from openmbot.nav.control import clamp, wrap
from openmbot.probabilistic_map import (
    EvidentialSonarMap,
    ForwardModelEMMap,
    extract_clear_path_view,
)
from openmbot.slam_lines import SENSOR_FORWARD_M
from openmbot.sparse_map import BEAM_HALF_RAD, MAX_RANGE_M, SparseMap
from sim.gazebo.procedural_clutter import (
    DEFAULT_BOUNDS,
    SmallObject,
    generate_small_objects,
    gt_polar_clear_reach_objects,
    object_surface_distance,
)
from sim.mujoco.robot_model import node, stock_model


_SONAR_XYZ = tuple(float(v) for v in spec.FRAME["sonar_link"].xyz)


def _quat_to_yaw(q: np.ndarray) -> float:
    w, x, y, z = float(q[0]), float(q[1]), float(q[2]), float(q[3])
    return math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))


def build_open_space_mjcf(
    objects: tuple[SmallObject, ...],
    *,
    bounds: tuple[float, float, float, float] = DEFAULT_BOUNDS,
    dt: float = 0.002,
) -> tuple[str, dict[str, bytes]]:
    """Build a MuJoCo MJCF model of stock mBot2 in an 8 m x 8 m wide-open small-object field."""
    xml_text, assets = stock_model(dt=dt, visuals=False, stand=False, mass_profile="stock")
    root = ET.fromstring(xml_text)
    worldbody = root.find("worldbody")
    assert worldbody is not None

    x0, x1, y0, y1 = bounds
    # Expand floor geom to cover full wide-open arena + generous margin
    for geom in worldbody.findall("geom"):
        if geom.get("name") == "floor":
            geom.set("size", f"{0.5 * (x1 - x0) + 4.0:.3f} {0.5 * (y1 - y0) + 4.0:.3f} 0.05")
            geom.set("pos", f"{0.5 * (x0 + x1):.3f} {0.5 * (y0 + y1):.3f} 0")

    solref = (0.006, 0.90)
    fric = (0.65, 0.002, 0.0001)
    for obj in objects:
        if obj.kind == "cylinder":
            node(
                worldbody,
                "geom",
                name=obj.name,
                type="cylinder",
                pos=(obj.x, obj.y, 0.5 * obj.height_m),
                size=(obj.radius_m, 0.5 * obj.height_m),
                contype=1,
                conaffinity=2,
                friction=fric,
                solref=solref,
                rgba=(0.82, 0.45, 0.22, 1.0),
            )
        else:
            hy = math.sin(0.5 * obj.yaw)
            hw = math.cos(0.5 * obj.yaw)
            node(
                worldbody,
                "geom",
                name=obj.name,
                type="box",
                pos=(obj.x, obj.y, 0.5 * obj.height_m),
                quat=(hw, 0.0, 0.0, hy),
                size=(0.5 * obj.w_m, 0.5 * obj.d_m, 0.5 * obj.height_m),
                contype=1,
                conaffinity=2,
                friction=fric,
                solref=solref,
                rgba=(0.30, 0.56, 0.68, 1.0),
            )

    return ET.tostring(root, encoding="unicode"), assets


def _box_face_normal_xy(hit_x: float, hit_y: float, obj: SmallObject) -> tuple[float, float]:
    """Approximate outward 2D unit normal of the hit face on an oriented box."""
    dx, dy = hit_x - obj.x, hit_y - obj.y
    c, s = math.cos(-obj.yaw), math.sin(-obj.yaw)
    lx = c * dx - s * dy
    ly = s * dx + c * dy
    ex = abs(abs(lx) - 0.5 * obj.w_m)
    ey = abs(abs(ly) - 0.5 * obj.d_m)
    if ex <= ey:
        nx_l, ny_l = (1.0 if lx >= 0 else -1.0), 0.0
    else:
        nx_l, ny_l = 0.0, (1.0 if ly >= 0 else -1.0)
    cw, sw = math.cos(obj.yaw), math.sin(obj.yaw)
    return cw * nx_l - sw * ny_l, sw * nx_l + cw * ny_l


def _mujoco_specular_sonar_cone(
    model: mujoco.MjModel,
    data: mujoco.MjData,
    chassis_bid: int,
    geom_to_obj: dict[int, SmallObject],
    rng: np.random.Generator,
    *,
    noise_m: float = 0.015,
    outlier_prob: float = 0.05,
    specular_box_deg: float = 24.0,
) -> float | None:
    """Cast an 11-ray +-15 deg ultrasonic cone via `mj_ray` with box specular incidence & realistic outliers."""
    pos_b = data.xpos[chassis_bid]
    rot_wb = data.xmat[chassis_bid].reshape(3, 3)
    origin = pos_b + rot_wb @ np.asarray(_SONAR_XYZ, dtype=np.float64)
    fwd = rot_wb[:, 0].copy()
    fwd[2] = 0.0
    nrm = float(np.linalg.norm(fwd))
    if nrm < 1e-9:
        return None
    yaw = math.atan2(float(fwd[1]), float(fwd[0]))
    geomid = np.array([-1], dtype=np.int32)
    cos_spec = math.cos(math.radians(specular_box_deg))

    best: float | None = None
    for off in np.linspace(-BEAM_HALF_RAD, BEAM_HALF_RAD, 11):
        ang = yaw + float(off)
        ray_dir = np.array([math.cos(ang), math.sin(ang), 0.0], dtype=np.float64)
        dist = float(mujoco.mj_ray(model, data, origin, ray_dir, None, 1, chassis_bid, geomid))
        if not (0.03 <= dist <= MAX_RANGE_M):
            continue
        gid = int(geomid[0])
        obj = geom_to_obj.get(gid)
        if obj is not None and obj.kind == "box":
            hx = float(origin[0] + dist * ray_dir[0])
            hy = float(origin[1] + dist * ray_dir[1])
            nx, ny = _box_face_normal_xy(hx, hy, obj)
            inc = abs(nx * float(ray_dir[0]) + ny * float(ray_dir[1]))
            # Smooth angled flat faces drop out specularly when incidence exceeds threshold
            if inc < cos_spec and rng.random() < 0.72:
                continue
        if best is None or dist < best:
            best = dist

    r: float | None = None
    if best is not None:
        noisy = best + float(rng.normal(0.0, noise_m))
        if 0.03 <= noisy <= MAX_RANGE_M:
            r = float(noisy)

    if outlier_prob > 0.0 and rng.random() < outlier_prob:
        u = rng.random()
        if u < 0.45 and r is not None:
            r = min(MAX_RANGE_M, r * float(rng.uniform(1.5, 2.3)))  # multipath
        elif u < 0.78:
            r = float(rng.uniform(0.14, 0.44))                      # short crosstalk / ringing spike
        else:
            r = None                                                # dropout
    return r


def run_mujoco_open_space_world(
    *,
    seed: int = 101,
    n_objects: int = 22,
    duration_s: float = 34.0,
    bounds: tuple[float, float, float, float] = DEFAULT_BOUNDS,
    outlier_prob: float = 0.05,
    dt: float = 0.002,
    res: float = 0.04,
) -> dict[str, object]:
    """Run one full MuJoCo wide-open small-object exploration episode & evaluate M0..M3_kinematic_nf."""
    objs = generate_small_objects(seed=seed, n_objects=n_objects, bounds=bounds)
    obj_dicts = [asdict(o) for o in objs]
    xml_str, assets = build_open_space_mjcf(objs, bounds=bounds, dt=dt)
    model = mujoco.MjModel.from_xml_string(xml_str, assets)
    data = mujoco.MjData(model)
    mujoco.mj_forward(model, data)

    chassis_bid = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, "chassis")
    l_jid = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, "left_hinge")
    r_jid = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, "right_hinge")
    l_dof = int(model.jnt_dofadr[l_jid])
    r_dof = int(model.jnt_dofadr[r_jid])
    l_qpos = int(model.jnt_qposadr[l_jid])
    r_qpos = int(model.jnt_qposadr[r_jid])
    geom_to_obj = {
        int(mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_GEOM, o.name)): o
        for o in objs
    }
    obj_gids = frozenset(geom_to_obj.keys())

    rng = np.random.default_rng(seed + 9001)
    eskf = GroundESKF(adaptive=True, wheel_tuning=WheelFusionTuning())
    em_live = ForwardModelEMMap(bounds, res=res, max_beams=1200, near_far_stratified=True, kinematic_cone_edge=True)

    n_steps = int(round(duration_s / dt))
    imu_stride = max(1, int(round(0.005 / dt)))     # 200 Hz IMU
    ctrl_stride = max(1, int(round(0.020 / dt)))    # 50 Hz control
    sonar_stride = max(1, int(round(0.03125 / dt))) # 32 Hz sonar

    prev_v_world = np.zeros(3, dtype=np.float64)
    prev_ql_q = 0.0
    prev_qr_q = 0.0
    up_world = np.array([0.0, 0.0, 1.0], dtype=np.float64)
    cmd_v = 0.0
    cmd_w = 0.0
    latest_sonar: float | None = None

    phase = "sweep"
    phase_end = 6.2
    target_yaw = 0.0
    last_em_t = -1.0
    eval_poses: list[tuple[float, float, float]] = []
    stream: list[tuple[float, float, float, float, float | None, tuple[float, float], tuple[float, float, float]]] = []
    observed_objs: set[str] = set()
    observed_near: set[str] = set()
    observed_far: set[str] = set()

    path_m = 0.0
    last_xy = (float(data.xpos[chassis_bid][0]), float(data.xpos[chassis_bid][1]))
    min_clearance = math.inf
    contact_steps = 0

    for k in range(n_steps):
        t_cur = k * dt
        # Actuate left/right wheel torque tracking (matching stock_model / slam_nav_impact.py)
        wl = float(data.qvel[l_dof])
        wr = float(data.qvel[r_dof])
        vl_ref = (cmd_v - cmd_w * spec.HALF_TRACK_M) / spec.WHEEL_RADIUS_M
        vr_ref = (cmd_v + cmd_w * spec.HALF_TRACK_M) / spec.WHEEL_RADIUS_M
        data.ctrl[0] = float(clamp(0.015 * (vl_ref - wl), -0.145, 0.145))
        data.ctrl[1] = float(clamp(0.015 * (vr_ref - wr), -0.145, 0.145))
        mujoco.mj_step(model, data)

        # Contact check with small objects
        for ci in range(int(data.ncon)):
            con = data.contact[ci]
            if int(con.geom1) in obj_gids or int(con.geom2) in obj_gids:
                contact_steps += 1
                break

        # 200 Hz IMU + GroundESKF prediction
        if (k + 1) % imu_stride == 0:
            rot_wb = data.xmat[chassis_bid].reshape(3, 3)
            v_world = data.cvel[chassis_bid, 3:6].copy()
            a_world = (v_world - prev_v_world) / (imu_stride * dt)
            prev_v_world = v_world
            accel_body = rot_wb.T @ (a_world + 9.81 * up_world) + rng.normal(0.0, 0.02, size=3)
            omega_body = rot_wb.T @ data.cvel[chassis_bid, 0:3] + rng.normal(0.0, 0.001, size=3)

            ql_q = round(float(data.qpos[l_qpos]) / math.radians(1.0)) * math.radians(1.0)
            qr_q = round(float(data.qpos[r_qpos]) / math.radians(1.0)) * math.radians(1.0)
            dl = (ql_q - prev_ql_q) * spec.NOMINAL_WHEEL_RADIUS_M
            dr = (qr_q - prev_qr_q) * spec.NOMINAL_WHEEL_RADIUS_M
            prev_ql_q, prev_qr_q = ql_q, qr_q
            ds = 0.5 * (dl + dr)
            w_wheel = (dr - dl) / (spec.NOMINAL_WHEEL_TRACK_M * imu_stride * dt)
            eskf.predict(imu_stride * dt, omega_body, ds, wheel_yaw_rate=w_wheel, specific_force=accel_body)

        # 32 Hz wide-cone specular ultrasonic sensor
        if (k + 1) % sonar_stride == 0:
            r = _mujoco_specular_sonar_cone(
                model, data, chassis_bid, geom_to_obj, rng, outlier_prob=outlier_prob
            )
            latest_sonar = r
            ox = float(eskf.p[0])
            oy = float(eskf.p[1])
            oyaw = _quat_to_yaw(eskf.q)
            sx = ox + SENSOR_FORWARD_M * math.cos(oyaw)
            sy = oy + SENSOR_FORWARD_M * math.sin(oyaw)
            tx = float(data.xpos[chassis_bid][0])
            ty = float(data.xpos[chassis_bid][1])
            tyaw = _quat_to_yaw(data.xquat[chassis_bid])
            em_live.add_sample(t_cur, sx, sy, oyaw, r, pivot=(ox, oy))
            stream.append((t_cur, sx, sy, oyaw, r, (ox, oy), (tx, ty, tyaw)))

            if r is not None:
                tsx = tx + SENSOR_FORWARD_M * math.cos(tyaw)
                tsy = ty + SENSOR_FORWARD_M * math.sin(tyaw)
                for o in objs:
                    d_c = math.hypot(o.x - tsx, o.y - tsy) - o.radius_m
                    ang = abs(wrap(math.atan2(o.y - tsy, o.x - tsx) - tyaw))
                    if ang <= math.radians(17.0) and abs(d_c - r) <= 0.14:
                        observed_objs.add(o.name)
                        if r <= 1.00:
                            observed_near.add(o.name)
                        elif r >= 1.75:
                            observed_far.add(o.name)

        # 50 Hz clear-path exploratory controller
        if (k + 1) % ctrl_stride == 0:
            tx = float(data.xpos[chassis_bid][0])
            ty = float(data.xpos[chassis_bid][1])
            path_m += math.hypot(tx - last_xy[0], ty - last_xy[1])
            last_xy = (tx, ty)
            clr = object_surface_distance(tx, ty, obj_dicts) - 0.115
            min_clearance = min(min_clearance, clr)

            ox = float(eskf.p[0])
            oy = float(eskf.p[1])
            oyaw = _quat_to_yaw(eskf.q)

            if phase == "sweep":
                cmd_v, cmd_w = 0.0, 1.05
                if t_cur >= phase_end:
                    em_live.solve_em(n_iters=4)
                    view = extract_clear_path_view(em_live, (ox, oy, oyaw), bounds=bounds, res=res, n_bins=72)
                    target_yaw = view.best_clear_heading_rad
                    eval_poses.append((tx, ty, _quat_to_yaw(data.xquat[chassis_bid])))
                    phase = "align"
                    phase_end = t_cur + 2.6
            elif phase == "align":
                err = wrap(target_yaw - oyaw)
                if abs(err) <= math.radians(8.0) or t_cur >= phase_end:
                    phase = "drive"
                    phase_end = t_cur + 4.8
                    cmd_v, cmd_w = 0.0, 0.0
                else:
                    cmd_v, cmd_w = 0.0, float(clamp(1.8 * err, -1.05, 1.05))
            elif phase == "drive":
                if t_cur - last_em_t >= 0.45:
                    last_em_t = t_cur
                    em_live.solve_em(n_iters=3)
                    view = extract_clear_path_view(
                        em_live, (ox, oy, oyaw), bounds=bounds, res=res, n_bins=36, fov_rad=math.radians(120.0)
                    )
                    target_yaw = view.best_clear_heading_rad
                near_edge = ox < bounds[0] + 0.9 or ox > bounds[1] - 0.9 or oy < bounds[2] + 0.9 or oy > bounds[3] - 0.9
                if (latest_sonar is not None and latest_sonar <= 0.42) or near_edge or t_cur >= phase_end:
                    phase = "backoff" if (latest_sonar is not None and latest_sonar <= 0.42) else "sweep"
                    phase_end = t_cur + (0.75 if phase == "backoff" else 5.8)
                    cmd_v, cmd_w = 0.0, 0.0
                else:
                    err = wrap(target_yaw - oyaw)
                    cmd_w = float(clamp(1.5 * err, -0.85, 0.85))
                    cmd_v = 0.24 * max(0.30, math.cos(err))
            elif phase == "backoff":
                cmd_v, cmd_w = -0.15, 0.0
                if t_cur >= phase_end:
                    phase = "sweep"
                    phase_end = t_cur + 5.8

    if not eval_poses:
        eval_poses.append((0.0, 0.0, 0.0))

    # Replay the EXACT MuJoCo sensor stream identically across M0..M3_kinematic_nf
    x0, x1, y0, y1 = bounds
    nx = int(math.ceil((x1 - x0) / res))
    ny = int(math.ceil((y1 - y0) / res))
    methods = ("M0_sparse_default", "M1_sparse_tuned", "M2_evidential_ds", "M3_forward_em_v1", "M3_forward_em_kinematic_nf")
    method_results: dict[str, dict[str, object]] = {}

    for mid in methods:
        t0 = time.perf_counter()
        if mid == "M0_sparse_default":
            mp_obj = SparseMap(resolution_m=res)
        elif mid == "M1_sparse_tuned":
            mp_obj = SparseMap.tuned(resolution_m=res)
        elif mid == "M2_evidential_ds":
            mp_obj = EvidentialSonarMap(bounds, res=res)
        elif mid == "M3_forward_em_v1":
            mp_obj = ForwardModelEMMap(bounds, res=res, max_beams=1200, near_far_stratified=False, kinematic_cone_edge=False)
        else:
            mp_obj = ForwardModelEMMap(bounds, res=res, max_beams=1200, near_far_stratified=True, kinematic_cone_edge=True)

        for ts, sx, sy, syaw, r, pv, _ in stream:
            mp_obj.add_sample(ts, sx, sy, syaw, r, pivot=pv)

        if isinstance(mp_obj, ForwardModelEMMap):
            mp_obj.solve_em(n_iters=5)
            occ = mp_obj.occupied_mask()
        elif isinstance(mp_obj, EvidentialSonarMap):
            occ = mp_obj.occupied_mask()
        else:
            occ = np.zeros((ny, nx), dtype=bool)
            ox_i = int(math.floor(x0 / res))
            oy_i = int(math.floor(y0 / res))
            for (bx, by), blk in mp_obj.blocks.items():
                lg = blk[4].reshape(16, 16)
                hits = blk[5].reshape(16, 16)
                m = (lg >= 1.2) & (hits >= 2)
                if not m.any():
                    continue
                jy, jx = np.nonzero(m)
                ix_g = bx * 16 + jx - ox_i
                iy_g = by * 16 + jy - oy_i
                ok = (ix_g >= 0) & (ix_g < nx) & (iy_g >= 0) & (iy_g < ny)
                occ[iy_g[ok], ix_g[ok]] = True
        dt_ms = (time.perf_counter() - t0) * 1e3

        iy, ix = np.nonzero(occ)
        tp = fp = 0
        errs_cm = []
        pred_xy = []
        for r_i, c_i in zip(iy.tolist(), ix.tolist()):
            wx = x0 + (c_i + 0.5) * res
            wy = y0 + (r_i + 0.5) * res
            pred_xy.append((wx, wy))
            d = object_surface_distance(wx, wy, obj_dicts)
            errs_cm.append(d * 100.0)
            if d <= 0.11:
                tp += 1
            else:
                fp += 1
        prec = tp / max(tp + fp, 1)

        detected_objs = set()
        if pred_xy:
            px_a = np.asarray([p[0] for p in pred_xy])
            py_a = np.asarray([p[1] for p in pred_xy])
            for o in objs:
                if o.name not in observed_objs:
                    continue
                d_min = float(np.min(np.hypot(px_a - o.x, py_a - o.y))) - o.radius_m
                if d_min <= 0.14:
                    detected_objs.add(o.name)
        obj_rec = len(detected_objs) / max(len(observed_objs), 1)
        near_rec = len(detected_objs & observed_near) / max(len(observed_near), 1) if observed_near else 1.0
        far_rec = len(detected_objs & observed_far) / max(len(observed_far), 1) if observed_far else 1.0
        f1 = (2.0 * prec * obj_rec / max(prec + obj_rec, 1e-9)) if (prec + obj_rec) > 0 else 0.0

        vclear_ratios = []
        max_vclears = []
        vclear_maes = []
        unsafe_bins = 0
        total_gaps = 0
        for pose in eval_poses:
            view = extract_clear_path_view(mp_obj, pose, bounds=bounds, res=res, n_bins=72)
            gt_r = gt_polar_clear_reach_objects(obj_dicts, pose, view.bearings_rad)
            vc = np.asarray(view.verified_clear_m, dtype=np.float64)
            vclear_ratios.append(min(1.0, view.max_verified_clear_m / max(float(gt_r.max()), 1e-6)))
            max_vclears.append(view.max_verified_clear_m)
            vclear_maes.append(float(np.mean(np.abs(vc - gt_r))) * 100.0)
            unsafe_bins += int(np.sum((vc - gt_r) > 0.16))
            total_gaps += len(view.passable_gaps)

        map_loc_errs = []
        naive_loc_errs = []
        if isinstance(mp_obj, ForwardModelEMMap):
            for _, sx, sy, syaw, r, _, _ in stream[::4]:
                if r is None or r > 2.6:
                    continue
                loc = mp_obj.localize_echo_on_map(sx, sy, syaw, r)
                if loc is not None and loc.outlier_prob < 0.50:
                    map_loc_errs.append(object_surface_distance(loc.map_x_m, loc.map_y_m, obj_dicts) * 100.0)
                    nx_p = sx + r * math.cos(syaw)
                    ny_p = sy + r * math.sin(syaw)
                    naive_loc_errs.append(object_surface_distance(nx_p, ny_p, obj_dicts) * 100.0)

        row: dict[str, object] = {
            "cell_precision": round(prec, 4),
            "object_recall": round(obj_rec, 4),
            "near_object_recall": round(near_rec, 4),
            "far_object_recall": round(far_rec, 4),
            "f1": round(f1, 4),
            "tp_cells": tp,
            "fp_cells": fp,
            "med_err_cm": round(float(np.median(errs_cm)), 2) if errs_cm else 99.0,
            "p90_err_cm": round(float(np.percentile(errs_cm, 90)), 2) if errs_cm else 99.0,
            "mean_max_verified_clear_m": round(float(np.mean(max_vclears)), 3),
            "clear_horizon_ratio": round(float(np.mean(vclear_ratios)), 4),
            "polar_vclear_mae_cm": round(float(np.mean(vclear_maes)), 2),
            "unsafe_overshoot_bins": unsafe_bins,
            "passable_gaps": total_gaps,
            "runtime_ms": round(dt_ms, 2),
        }
        if map_loc_errs:
            row["map_echo_loc_med_err_cm"] = round(float(np.median(map_loc_errs)), 2)
            row["naive_center_med_err_cm"] = round(float(np.median(naive_loc_errs)), 2)
            row["map_echo_loc_p90_err_cm"] = round(float(np.percentile(map_loc_errs, 90)), 2)
            row["naive_center_p90_err_cm"] = round(float(np.percentile(naive_loc_errs, 90)), 2)
        if isinstance(mp_obj, ForwardModelEMMap):
            row["kinematic_events"] = dict(mp_obj.kinematic_events)
            row["noecho_open_count"] = mp_obj.noecho_open_count
            row["noecho_specular_count"] = mp_obj.noecho_specular_count
        method_results[mid] = row

    return {
        "world_seed": int(seed),
        "n_objects_total": len(objs),
        "n_objects_observed": len(observed_objs),
        "n_near_observed": len(observed_near),
        "n_far_observed": len(observed_far),
        "sonar_samples": len(stream),
        "none_echo_fraction": round(sum(1 for s in stream if s[4] is None) / max(len(stream), 1), 4),
        "path_length_m": round(path_m, 3),
        "min_clearance_m": round(min_clearance, 4) if math.isfinite(min_clearance) else None,
        "contact_steps": contact_steps,
        "methods": method_results,
    }


def _worker(args: tuple[int, int, float, float]) -> dict[str, object]:
    seed, n_obj, dur, op = args
    return run_mujoco_open_space_world(seed=seed, n_objects=n_obj, duration_s=dur, outlier_prob=op)


def run_mujoco_open_space_suite(
    *,
    specs: tuple[tuple[int, int], ...] = (
        (101, 16), (102, 18), (103, 20), (104, 22),
        (105, 24), (106, 26), (107, 28), (108, 30),
        (109, 32), (110, 34), (111, 36), (112, 38),
    ),
    duration_s: float = 34.0,
    outlier_prob: float = 0.05,
    workers: int | None = None,
) -> dict[str, object]:
    """Run a 12-world MuJoCo procedural wide-open small-object benchmark in parallel."""
    jobs = [(seed, n_obj, duration_s, outlier_prob) for seed, n_obj in specs]
    n_proc = workers or min(len(jobs), mp.cpu_count() or 4)
    if n_proc > 1 and len(jobs) > 1:
        with mp.Pool(processes=n_proc) as pool:
            per_world = pool.map(_worker, jobs)
    else:
        per_world = [_worker(j) for j in jobs]

    methods = tuple(per_world[0]["methods"].keys())
    agg: dict[str, dict[str, object]] = {}
    for mid in methods:
        rows = [w["methods"][mid] for w in per_world]
        entry: dict[str, object] = {
            "mean_cell_precision": round(float(np.mean([x["cell_precision"] for x in rows])), 4),
            "mean_object_recall": round(float(np.mean([x["object_recall"] for x in rows])), 4),
            "mean_near_object_recall": round(float(np.mean([x["near_object_recall"] for x in rows])), 4),
            "mean_far_object_recall": round(float(np.mean([x["far_object_recall"] for x in rows])), 4),
            "mean_f1": round(float(np.mean([x["f1"] for x in rows])), 4),
            "total_fp_cells": int(sum(x["fp_cells"] for x in rows)),
            "mean_med_err_cm": round(float(np.mean([x["med_err_cm"] for x in rows])), 2),
            "mean_p90_err_cm": round(float(np.mean([x["p90_err_cm"] for x in rows])), 2),
            "mean_max_verified_clear_m": round(float(np.mean([x["mean_max_verified_clear_m"] for x in rows])), 3),
            "mean_clear_horizon_ratio": round(float(np.mean([x["clear_horizon_ratio"] for x in rows])), 4),
            "mean_polar_vclear_mae_cm": round(float(np.mean([x["polar_vclear_mae_cm"] for x in rows])), 2),
            "total_unsafe_overshoot_bins": int(sum(x["unsafe_overshoot_bins"] for x in rows)),
            "total_passable_gaps": int(sum(x["passable_gaps"] for x in rows)),
            "mean_runtime_ms": round(float(np.mean([x["runtime_ms"] for x in rows])), 2),
        }
        if all("map_echo_loc_med_err_cm" in x for x in rows):
            entry["mean_map_echo_loc_med_err_cm"] = round(float(np.mean([x["map_echo_loc_med_err_cm"] for x in rows])), 2)
            entry["mean_naive_center_med_err_cm"] = round(float(np.mean([x["naive_center_med_err_cm"] for x in rows])), 2)
            entry["mean_map_echo_loc_p90_err_cm"] = round(float(np.mean([x["map_echo_loc_p90_err_cm"] for x in rows])), 2)
            entry["mean_naive_center_p90_err_cm"] = round(float(np.mean([x["naive_center_p90_err_cm"] for x in rows])), 2)
        if all("kinematic_events" in x for x in rows):
            keys = rows[0]["kinematic_events"].keys()
            entry["total_kinematic_events"] = {k: int(sum(x["kinematic_events"][k] for x in rows)) for k in keys}
            entry["total_noecho_open"] = int(sum(x["noecho_open_count"] for x in rows))
            entry["total_noecho_specular"] = int(sum(x["noecho_specular_count"] for x in rows))
        agg[mid] = entry

    return {
        "schema_version": "openmbot.mujoco_open_space_clutter.benchmark.v1",
        "simulation_only": True,
        "simulator": "MuJoCo (stock mBot2 rigid-body + 11-ray +-15 deg specular ultrasonic cone + GroundESKF)",
        "esp32_lx6_runtime_cycles_measured": False,
        "n_worlds": len(per_world),
        "outlier_prob": outlier_prob,
        "aggregate_by_method": agg,
        "per_world": per_world,
    }


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--out", type=Path, default=Path("docs/evidence/2026-12-19-m4-freeze/mujoco_open_space_clutter_benchmark.json"))
    ap.add_argument("--duration", type=float, default=34.0)
    ap.add_argument("--outlier-prob", type=float, default=0.05)
    ap.add_argument("--workers", type=int, default=0)
    args = ap.parse_args(argv)
    report = run_mujoco_open_space_suite(
        duration_s=args.duration,
        outlier_prob=args.outlier_prob,
        workers=args.workers or None,
    )
    args.out.parent.mkdir(parents=True, exist_ok=True)
    args.out.write_text(json.dumps(report, indent=2) + "\n", encoding="utf-8")
    print(json.dumps(report["aggregate_by_method"], indent=2))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
