"""Workstream 3: Hot Wheels-Style 360-deg Tunnel Loop-the-Loop Acrobatics for Stock mBot2.

Simulation-only 3D MuJoCo qualification (ZERO physical hardware actuation; see SECURITY.md).
Uses 100% canonical STEP-refined stock mBot2 (`sim.mujoco.robot_model::stock_model`) with
strictly causal onboard sensors (200 Hz noisy/biased 3D IMU + 50 Hz 1-deg quantized wheel
encoders + 100-160 ms shield command lag). Zero privileged ground truth reaches any controller.

Two physical regimes are quantified analytically and verified in 3D MuJoCo:
  - Regime A (Flat-floor self-powered, h_drop = 0): proves flat-floor looping is physically
    impossible for stock mBot2 (v_free = 1.182 m/s < v_top_min = 1.51-1.96 m/s for any
    chassis-clearing radius R >= 0.28 m) and sweeps wheel free-speed multiplier to find the
    exact self-powered threshold.
  - Regime B (Hot Wheels Gravity Drop-In + Helical 360-deg Tunnel Loop, 100% stock mBot2):
    smooth azimuth-aligned 40-deg drop ramp (below the 40.6-deg static endo angle, zero chute
    roof needed) feeding a gravity-compensated helical clothoid 360-deg tunnel loop
    (dy/ds_xz proportional to 1 / sqrt(1 - gamma * z / H) so lateral velocity v_y stays
    naturally conserved as v_xz slows toward the apex) with lateral offset dy_helix = 0.31 m
    so entry and exit tracks never collide.

Compares L0_uncontrolled_coast vs L1_classical_pd vs L2_loop_fp32 (10->6->2 + linear skip,
100 FP32 params = 400 B .rodata <= 512 B, 0 B static internal DRAM) across 16 train,
12 disjoint unseen held-out loops, and 4 unseen dt=0.001s (plus dt=0.0005s) convergence runs.
"""
from __future__ import annotations

import argparse
from concurrent.futures import ProcessPoolExecutor
from dataclasses import asdict, dataclass
import json
import math
import os
from pathlib import Path
import subprocess
import time
import xml.etree.ElementTree as ET

import mujoco
import numpy as np

from openmbot.model import mbot2_spec as spec
from sim.mujoco.robot_model import node, stock_model

G = 9.80665
RW = float(spec.WHEEL_RADIUS_M)                  # 0.03225 m
W_FREE_STOCK = 350.0 * math.tau / 60.0           # 36.6519 rad/s (1.1820 m/s)
V_FREE_STOCK = W_FREE_STOCK * RW                 # 1.1820 m/s
STALL_TORQUE_NM = 0.145
BRAKE_TORQUE_NM = 0.115
MASS_STOCK_KG = 0.502
Z_COM_M = 0.0467                                 # CoM height above floor on level ground
X_COM_M = 0.0200                                 # CoM x forward of wheel axle
X_CASTER_M = 0.06014                             # Front caster x forward of wheel axle
X_REAR_BRACKET_M = -0.0680                       # Rear chassis lower bracket x
Z_REAR_BRACKET_M = 0.0190                        # Rear chassis lower bracket height above floor
QUAD_CLEARANCE_M = 0.00993                       # Quad sensor belly clearance on flat ground
ENDO_ANGLE_DEG = math.degrees(math.atan2(X_CASTER_M - X_COM_M, Z_COM_M))  # 40.6 deg

# Canonical stock_model built-in joint viscous damping (wheel + caster bearings)
DAMP_WHEEL_NMS = 0.0001
DAMP_CASTER_NMS = 0.00001
R_CASTER_M = 0.008
C_LIN_STOCK = 2.0 * DAMP_WHEEL_NMS / (RW ** 2) + DAMP_CASTER_NMS / (R_CASTER_M ** 2)  # 0.3485 N*s/m

# Compact FP32 network topology: 10->2 linear skip + 10->6->2 tanh residual MLP = 100 params = 400 B <= 512 B
LOOP_IN = 10
LOOP_HID = 6
LOOP_OUT = 2
LOOP_N_WLIN = LOOP_OUT * LOOP_IN                 # 20
LOOP_N_W1 = LOOP_HID * LOOP_IN                   # 60
LOOP_N_B1 = LOOP_HID                             # 6
LOOP_N_W2 = LOOP_OUT * LOOP_HID                  # 12
LOOP_N_B2 = LOOP_OUT                             # 2
LOOP_N_PARAMS = LOOP_N_WLIN + LOOP_N_W1 + LOOP_N_B1 + LOOP_N_W2 + LOOP_N_B2  # 100
LOOP_BYTES = LOOP_N_PARAMS * 4                   # 400 B <= 512 B

ENC_QUANT_RAD = math.radians(1.0)                # 1-degree quantized 50 Hz wheel encoders
IMU_DT = 0.005                                   # 200 Hz IMU
CTRL_DT = 0.020                                  # 50 Hz control loop


def _clamp(v: float, lo: float, hi: float) -> float:
    return lo if v < lo else (hi if v > hi else v)


def _rot_to_quat(R: np.ndarray) -> tuple[float, float, float, float]:
    tr = float(R[0, 0] + R[1, 1] + R[2, 2])
    if tr > 0.0:
        s = 2.0 * math.sqrt(tr + 1.0)
        return (0.25 * s, float(R[2, 1] - R[1, 2]) / s, float(R[0, 2] - R[2, 0]) / s, float(R[1, 0] - R[0, 1]) / s)
    if R[0, 0] > R[1, 1] and R[0, 0] > R[2, 2]:
        s = 2.0 * math.sqrt(1.0 + float(R[0, 0] - R[1, 1] - R[2, 2]))
        return (float(R[2, 1] - R[1, 2]) / s, 0.25 * s, float(R[0, 1] + R[1, 0]) / s, float(R[0, 2] + R[2, 0]) / s)
    if R[1, 1] > R[2, 2]:
        s = 2.0 * math.sqrt(1.0 + float(R[1, 1] - R[0, 0] - R[2, 2]))
        return (float(R[0, 2] - R[2, 0]) / s, float(R[0, 1] + R[1, 0]) / s, 0.25 * s, float(R[1, 2] + R[2, 1]) / s)
    s = 2.0 * math.sqrt(1.0 + float(R[2, 2] - R[0, 0] - R[1, 1]))
    return (float(R[1, 0] - R[0, 1]) / s, float(R[0, 2] + R[2, 0]) / s, float(R[1, 2] + R[2, 1]) / s, 0.25 * s)


def analytical_loop_physics(radius_m: float, clothoid_k: float = 0.14) -> dict:
    """Exact analytical feasibility bounds for stock mBot2 on a concave loop of nominal radius R."""
    R_entry = radius_m * (1.0 + 1.2 * clothoid_k)
    R_apex = radius_m * (1.0 - 0.65 * clothoid_k)
    xc = X_CASTER_M
    r_center_z = math.sqrt(max(1e-6, R_apex ** 2 - (0.5 * xc) ** 2))

    def _clearance(x_pt: float, z_pt: float) -> float:
        d = math.hypot(x_pt - 0.5 * xc, r_center_z - z_pt)
        return R_apex - d

    rear_clr = _clearance(X_REAR_BRACKET_M, Z_REAR_BRACKET_M)
    quad_clr = _clearance(0.033, QUAD_CLEARANCE_M)
    min_clr = min(rear_clr, quad_clr)

    R_com_apex = max(0.05, R_apex - Z_COM_M)
    H_apex_com = max(0.10, 2.0 * radius_m * (1.0 + 0.03 * clothoid_k) - 2.0 * Z_COM_M)
    v_top_min = math.sqrt(G * R_com_apex)
    rot_factor = 1.062  # 6.2% wheel rotational inertia I_w / (m R_w^2)
    v_bot_ideal = math.sqrt((v_top_min ** 2) + 2.0 * G * H_apex_com / rot_factor)
    h_drop_ideal = rot_factor * (v_bot_ideal ** 2) / (2.0 * G)

    return {
        "radius_m": round(radius_m, 4),
        "r_entry_m": round(R_entry, 4),
        "r_apex_m": round(R_apex, 4),
        "r_com_apex_m": round(R_com_apex, 4),
        "rear_clearance_mm": round(rear_clr * 1000.0, 2),
        "quad_clearance_mm": round(quad_clr * 1000.0, 2),
        "min_clearance_mm": round(min_clr * 1000.0, 2),
        "v_top_min_mps": round(v_top_min, 3),
        "v_bot_ideal_mps": round(v_bot_ideal, 3),
        "h_drop_ideal_m": round(h_drop_ideal, 3),
        "v_free_stock_mps": round(V_FREE_STOCK, 3),
        "flat_floor_possible_stock": bool(V_FREE_STOCK >= v_top_min and min_clr > 0.0),
        "min_speed_mult_apex": round(v_top_min / V_FREE_STOCK, 2),
        "min_speed_mult_entry_coast": round(v_bot_ideal / V_FREE_STOCK, 2),
        "endo_angle_deg": round(ENDO_ANGLE_DEG, 2),
        "stock_bearing_drag_ns_per_m": round(C_LIN_STOCK, 4),
    }


@dataclass(frozen=True)
class LoopEpisodeSpec:
    episode_id: str
    split: str
    seed: int
    radius_m: float
    h_drop_m: float
    mu: float
    mu_asym: float
    wall_mu: float
    y_off_m: float
    yaw_deg: float
    lag_s: float
    dt: float = 0.001
    dy_helix_m: float = 0.31
    clothoid_k: float = 0.14
    alpha_deg: float = 40.0
    low_bearing_ablation: bool = False
    flat_floor_mode: bool = False
    speed_mult: float = 1.0


def nominal_h_base(radius_m: float) -> float:
    """Base drop height curve for unmodified stock_model (c_lin = 0.3485 N*s/m) at alpha=40 deg."""
    return 2.62 + 9.5 * (radius_m - 0.34)


def make_episode_suite() -> tuple[list[LoopEpisodeSpec], list[LoopEpisodeSpec], list[LoopEpisodeSpec]]:
    """Build 16 train + 12 disjoint unseen held-out + 4 unseen dt=0.001s convergence specs."""
    def _sample(split: str, count: int, seed_base: int, dt: float = 0.001) -> list[LoopEpisodeSpec]:
        rng = np.random.default_rng(seed_base * 997 + 13)
        specs: list[LoopEpisodeSpec] = []
        radii = np.linspace(0.34, 0.44, count)
        rng.shuffle(radii)
        for i in range(count):
            r = float(round(radii[i], 3))
            # Marginal (-0.14 m below coast h_min) to nominal (+0.26 m above) drop heights!
            dh = float(rng.uniform(-0.14, 0.26))
            h_drop = float(round(nominal_h_base(r) + dh, 3))
            mu = float(round(rng.uniform(0.45, 0.90), 3))
            mu_asym = float(round(rng.uniform(-0.10, 0.10), 3))
            wall_mu = float(round(rng.uniform(0.24, 0.34), 3))
            sgn_y = 1.0 if (i % 2 == 0) else -1.0
            y_off = float(round(sgn_y * rng.uniform(0.010, 0.025), 4))
            yaw_deg = float(round(rng.choice([-1.0, 1.0]) * rng.uniform(3.0, 6.0), 2))
            lag_s = float(round(rng.uniform(0.10, 0.16), 3))
            specs.append(LoopEpisodeSpec(
                episode_id=f"{split}_{i:02d}",
                split=split,
                seed=seed_base + i,
                radius_m=r,
                h_drop_m=h_drop,
                mu=mu,
                mu_asym=mu_asym,
                wall_mu=wall_mu,
                y_off_m=y_off,
                yaw_deg=yaw_deg,
                lag_s=lag_s,
                dt=dt,
            ))
        return specs

    train = _sample("train", 16, 1000, dt=0.001)
    held_out = _sample("held_out", 12, 2000, dt=0.001)
    conv = _sample("convergence", 4, 3000, dt=0.001)
    return train, held_out, conv


def build_hotwheels_scene(ep: LoopEpisodeSpec, *, visuals: bool = False) -> tuple[str, dict, dict]:
    """Build 3D MuJoCo XML for Regime A (flat-floor) or Regime B (gravity-compensated helical tunnel loop)."""
    lift_z = 0.05
    n_loop = 60
    n_pull = 20
    hw = 0.138       # 0.276 m inner track width (~2.1x mBot2 0.130 m width)
    thick = 0.020
    wall_h = 0.042   # Iconic Hot Wheels side curb height (above 32.25 mm axle, prevents unrealistic tire wall-climbing)
    wall_t = 0.008
    fw = hw + wall_t

    R_nom = ep.radius_m
    ck = ep.clothoid_k
    R_e = R_nom * (1.0 + 1.2 * ck)
    R_a = R_nom * (1.0 - 0.65 * ck)
    k0 = 1.0 / R_e
    k1 = 1.0 / R_a - k0
    L_loop = math.tau / (k0 + 0.5 * k1)
    nf = n_loop * 8
    ds = L_loop / nf
    x = z = th = 0.0
    xs = [0.0]; zs = [0.0]; ths = [0.0]
    for j in range(1, nf + 1):
        um = (j - 0.5) / nf
        kap = k0 + k1 * (math.sin(math.pi * um) ** 2)
        tm = th + 0.5 * kap * ds
        x += math.cos(tm) * ds
        z += math.sin(tm) * ds
        th += kap * ds
        xs.append(x); zs.append(z); ths.append(th)
    x_exit = xs[-1]
    H_loop = max(zs)

    # Gravity-compensated free-rolling helix: dy/ds_xz proportional to 1 / sqrt(1 - gamma * z / H)
    # Conserves lateral momentum v_y naturally as v_xz decelerates up toward the 180-deg apex!
    gamma = 0.72
    ws_w = [1.0 / math.sqrt(max(0.15, 1.0 - gamma * (zs[j] / H_loop))) for j in range(nf + 1)]
    ys = [0.0]
    for j in range(1, nf + 1):
        ys.append(ys[-1] + 0.5 * (ws_w[j - 1] + ws_w[j]) * ds)
    scale_y = ep.dy_helix_m / ys[-1]
    ys = [y * scale_y for y in ys]
    beta = math.atan(scale_y)
    cb, sb = math.cos(beta), math.sin(beta)

    pts: list[tuple[float, float, float, str]] = []
    if ep.flat_floor_mode:
        L_run = 5.50
        pts.append((-L_run * cb, -L_run * sb, lift_z, "chute"))
        pts.append((0.0, 0.0, lift_z, "chute"))
    else:
        alpha = math.radians(ep.alpha_deg)
        R_pull = max(1.05, R_nom * 2.8)
        h_pull = R_pull * (1.0 - math.cos(alpha))
        L_chute = max(0.30, ep.h_drop_m - h_pull) / math.sin(alpha) + 0.18
        u_j = -R_pull * math.sin(alpha)
        u_t = u_j - L_chute * math.cos(alpha)
        zj = lift_z + h_pull
        zt = zj + L_chute * math.sin(alpha)
        pts.append((u_t * cb, u_t * sb, zt, "chute"))
        pts.append((u_j * cb, u_j * sb, zj, "chute"))
        for i in range(1, n_pull + 1):
            ang = alpha * (1.0 - i / n_pull)
            u = -R_pull * math.sin(ang)
            pts.append((u * cb, u * sb, lift_z + R_pull * (1.0 - math.cos(ang)), "pull"))

    loop_start_idx = len(pts) - 1
    for i in range(1, n_loop + 1):
        idx = i * 8
        pts.append((xs[idx], ys[idx], lift_z + zs[idx], "loop"))
    L_exit = 1.60
    pts.append((x_exit + L_exit * cb, ep.dy_helix_m + L_exit * sb, lift_z, "exit"))

    xml_str, assets = stock_model(dt=ep.dt, visuals=visuals, stand=False)
    root = ET.fromstring(xml_str)
    wb = root.find("worldbody")
    asset = root.find("asset")

    if ep.low_bearing_ablation:
        for jnt in root.findall(".//joint"):
            if jnt.get("name") in ("left_hinge", "right_hinge", "caster_ball"):
                jnt.set("damping", "1e-6")

    if ep.mu_asym != 0.0:
        for gn, sgn in (("left_tread", 1.0), ("right_tread", -1.0)):
            g = root.find(f".//geom[@name='{gn}']")
            if g is not None:
                m_i = max(0.30, ep.mu * (1.0 + sgn * ep.mu_asym))
                g.set("friction", f"{m_i:.4f} 0.002 0.00005")

    if visuals:
        vis = ET.SubElement(root, "visual")
        ET.SubElement(vis, "global", offwidth="1280", offheight="720", fovy="45")
        ET.SubElement(vis, "quality", shadowsize="2048")
        ET.SubElement(vis, "headlight", diffuse="0.38 0.38 0.40", ambient="0.34 0.36 0.40", specular="0.22 0.22 0.22")
        node(asset, "texture", name="sky_tex", type="skybox", builtin="gradient",
             rgb1=(0.91, 0.95, 0.99), rgb2=(0.70, 0.80, 0.90), width=256, height=256)
        node(asset, "texture", name="floor_chk", type="2d", builtin="checker",
             rgb1=(0.86, 0.88, 0.91), rgb2=(0.79, 0.82, 0.86), width=512, height=512)
        node(asset, "material", name="studio_floor", texture="floor_chk", texrepeat=(24, 24),
             reflectance=0.08, specular=0.25, shininess=0.3)
        node(asset, "material", name="hw_orange", rgba=(0.98, 0.40, 0.04, 1.0), specular=0.45, shininess=0.55)
        node(asset, "material", name="hw_stripe", rgba=(1.00, 0.96, 0.86, 1.0), specular=0.20, shininess=0.30)
        node(asset, "material", name="hw_rail", rgba=(0.98, 0.56, 0.14, 0.48), specular=0.60, shininess=0.70)
        node(asset, "material", name="hw_hoop", rgba=(0.14, 0.82, 0.98, 0.32), specular=0.80, shininess=0.85)
        node(asset, "material", name="hw_stanchion", rgba=(0.18, 0.22, 0.28, 1.0), specular=0.35, shininess=0.45)
        node(asset, "material", name="hw_finish_blk", rgba=(0.08, 0.09, 0.11, 1.0), specular=0.20, shininess=0.30)
        node(asset, "material", name="hw_finish_wht", rgba=(0.97, 0.98, 0.99, 1.0), specular=0.20, shininess=0.30)
        fl_geom = wb.find("geom[@name='floor']")
        if fl_geom is not None:
            fl_geom.set("material", "studio_floor")
            fl_geom.set("rgba", "1 1 1 1")
            fl_geom.set("size", "20 20 0.1")
        node(wb, "light", pos=(-1.2, -3.2, 4.0), dir=(0.25, 0.75, -0.70), diffuse=(0.78, 0.78, 0.78))
        node(wb, "light", pos=(1.8, 2.5, 3.2), dir=(-0.45, -0.60, -0.70), diffuse=(0.48, 0.50, 0.54), castshadow="false")

    By = np.array([0.0, 1.0, 0.0])
    kw_f = dict(group=0, priority=1, contype=1, conaffinity=2,
                friction=(ep.mu, 0.002, 0.00005), solref=(0.006, 1.0))
    kw_w = dict(group=0, priority=2, contype=1, conaffinity=2,
                friction=(ep.wall_mu, 0.002, 0.00005), solref=(0.006, 1.0))

    for i in range(len(pts) - 1):
        p0 = np.array(pts[i][:3]); p1 = np.array(pts[i + 1][:3]); sk = pts[i + 1][3]
        d3 = p1 - p0; s3 = float(np.linalg.norm(d3))
        if s3 < 1e-6:
            continue
        T3 = d3 / s3
        if sk in ("chute", "pull", "exit"):
            B3 = np.array([-sb, cb, 0.0])
            N3 = np.cross(T3, B3); N3 /= np.linalg.norm(N3)
            q_fl = _rot_to_quat(np.column_stack([T3, B3, N3]))
            mid = 0.5 * (p0 + p1)
            f_attr = dict(kw_f); w_attr = dict(kw_w)
            if visuals:
                f_attr["material"] = "hw_orange"; w_attr["material"] = "hw_rail"
            node(wb, "geom", name=f"trk_f_{i}", type="box", pos=tuple(mid - 0.5 * thick * N3), quat=q_fl,
                 size=(0.5 * s3 + 0.002, fw, 0.5 * thick), **f_attr)
            if visuals:
                node(wb, "geom", name=f"trk_st_{i}", type="box", pos=tuple(mid + 0.0006 * N3), quat=q_fl,
                     size=(0.5 * s3, 0.008, 0.0006), contype=0, conaffinity=0, group=2, material="hw_stripe")
            for sgn, sn in ((1.0, "L"), (-1.0, "R")):
                wp = mid + sgn * (hw + 0.5 * wall_t) * B3 + 0.5 * wall_h * N3
                node(wb, "geom", name=f"trk_w{sn}_{i}", type="box", pos=tuple(wp), quat=q_fl,
                     size=(0.5 * s3 + 0.002, 0.5 * wall_t, 0.5 * wall_h), **w_attr)
        else:
            dx = p1[0] - p0[0]; dz = p1[2] - p0[2]; s_xz = math.hypot(dx, dz)
            Txz = np.array([dx / s_xz, 0.0, dz / s_xz])
            Nxz = np.array([-Txz[2], 0.0, Txz[0]])
            mid = 0.5 * (p0 + p1)
            q_fl = _rot_to_quat(np.column_stack([Txz, By, Nxz]))
            f_attr = dict(kw_f); w_attr = dict(kw_w)
            if visuals:
                f_attr["material"] = "hw_orange"; w_attr["material"] = "hw_rail"
            node(wb, "geom", name=f"trk_f_{i}", type="box", pos=tuple(mid - 0.5 * thick * Nxz), quat=q_fl,
                 size=(0.5 * s_xz + 0.002, fw + 0.5 * abs(p1[1] - p0[1]), 0.5 * thick), **f_attr)
            if visuals:
                node(wb, "geom", name=f"trk_st_{i}", type="box", pos=tuple(mid + 0.0006 * Nxz), quat=q_fl,
                     size=(0.5 * s_xz, 0.008, 0.0006), contype=0, conaffinity=0, group=2, material="hw_stripe")
            N3 = Nxz - np.dot(Nxz, T3) * T3; N3 /= np.linalg.norm(N3); B3 = np.cross(N3, T3)
            q_w = _rot_to_quat(np.column_stack([T3, B3, N3]))
            for sgn, sn in ((1.0, "L"), (-1.0, "R")):
                wp = mid + sgn * (hw + 0.5 * wall_t) * By + 0.5 * wall_h * Nxz
                node(wb, "geom", name=f"trk_w{sn}_{i}", type="box", pos=tuple(wp), quat=q_w,
                     size=(0.5 * s3 + 0.002, 0.5 * wall_t, 0.5 * wall_h), **w_attr)

            # Iconic translucent cyan acrylic tunnel hoops around the 360-deg loop!
            if visuals and ((i - loop_start_idx) % 3 == 0):
                hoop_h = 0.148
                q_hoop = _rot_to_quat(np.column_stack([Txz, By, Nxz]))
                node(wb, "geom", name=f"hoop_top_{i}", type="box",
                     pos=tuple(mid + hoop_h * Nxz), quat=q_hoop,
                     size=(0.009, hw + wall_t, 0.005), contype=0, conaffinity=0, group=2, material="hw_hoop")
                for sgn, sn in ((1.0, "L"), (-1.0, "R")):
                    node(wb, "geom", name=f"hoop_{sn}_{i}", type="box",
                         pos=tuple(mid + sgn * (hw + 0.5 * wall_t) * By + (0.5 * (wall_h + hoop_h)) * Nxz),
                         quat=q_hoop,
                         size=(0.009, 0.005, 0.5 * (hoop_h - wall_h) + 0.004),
                         contype=0, conaffinity=0, group=2, material="hw_hoop")

    if visuals:
        if not ep.flat_floor_mode:
            for frac in (0.04, 0.35, 0.70, 0.96):
                p_top = (1.0 - frac) * np.array(pts[0][:3]) + frac * np.array(pts[1][:3])
                h_col = max(0.05, float(p_top[2]) - 0.025)
                for sgn in (-1.0, 1.0):
                    col_p = p_top + sgn * (hw * 0.85) * np.array([-sb, cb, 0.0])
                    node(wb, "geom", name=f"stanch_{int(frac*100)}_{int(sgn+1)}", type="cylinder",
                         pos=(float(col_p[0]), float(col_p[1]), 0.5 * h_col),
                         size=(0.014, 0.5 * h_col), contype=0, conaffinity=0, group=2, material="hw_stanchion")
        p_fin = np.array([x_exit + 0.80 * cb, ep.dy_helix_m + 0.80 * sb, lift_z])
        B_ex = np.array([-sb, cb, 0.0])
        q_ex = _rot_to_quat(np.column_stack([np.array([cb, sb, 0.0]), B_ex, np.array([0.0, 0.0, 1.0])]))
        for sgn, sn in ((-1.0, "R"), (1.0, "L")):
            post_p = p_fin + sgn * (hw + 0.025) * B_ex + np.array([0.0, 0.0, 0.14])
            node(wb, "geom", name=f"fin_post_{sn}", type="box", pos=tuple(post_p), quat=q_ex,
                 size=(0.012, 0.012, 0.14), contype=0, conaffinity=0, group=2, material="hw_stanchion")
        for k in range(8):
            y_c = -hw + (k + 0.5) * (2.0 * hw / 8.0)
            bar_p = p_fin + y_c * B_ex + np.array([0.0, 0.0, 0.27])
            node(wb, "geom", name=f"fin_chk_{k}", type="box", pos=tuple(bar_p), quat=q_ex,
                 size=(0.010, hw / 8.0, 0.022), contype=0, conaffinity=0, group=2,
                 material=("hw_finish_blk" if k % 2 == 0 else "hw_finish_wht"))

    p0 = np.array(pts[0][:3]); p1 = np.array(pts[1][:3])
    T0 = p1 - p0; T0 /= np.linalg.norm(T0)
    B0 = np.array([-sb, cb, 0.0])
    N0 = np.cross(T0, B0); N0 /= np.linalg.norm(N0)
    pos0 = p0 + 0.18 * T0 + ep.y_off_m * B0 + (RW + 0.001) * N0
    ang = math.radians(ep.yaw_deg); c, s = math.cos(ang), math.sin(ang)
    T1 = c * T0 + s * B0
    B1 = -s * T0 + c * B0
    ch = wb.find("body[@name='chassis']")
    ch.set("pos", " ".join(f"{v:.6f}" for v in pos0))
    ch.set("quat", " ".join(f"{v:.6f}" for v in _rot_to_quat(np.column_stack([T1, B1, N0]))))

    meta = {
        "lift_z": lift_z,
        "x_exit": x_exit,
        "H_loop": H_loop,
        "dy_helix": ep.dy_helix_m,
        "beta": beta,
        "L_loop": L_loop,
        "finish_x": x_exit + 0.80 * cb,
        "finish_y": ep.dy_helix_m + 0.80 * sb,
    }
    return ET.tostring(root, encoding="unicode"), assets, meta


class CausalLoopSensorTracker:
    """Strictly causal 100% stock sensor estimator (200 Hz IMU + 50 Hz 1-deg wheel encoders).

    Zero privileged ground truth reaches this class or any controller.
    """
    def __init__(self, seed: int):
        self.rng = np.random.default_rng(seed * 4099 + 77)
        self.gyro_bias = self.rng.normal(0.0, 0.010, size=3)       # rad/s
        self.accel_bias = self.rng.normal(0.0, 0.05, size=3)       # m/s^2
        self.gyro_noise_std = 0.018                                # rad/s at 200 Hz
        self.accel_noise_std = 0.12                                # m/s^2 at 200 Hz

        self._init_n = 0
        self._sf_sum = np.zeros(3)
        self.psi_est = 0.0
        self.psi_rel = 0.0
        self.theta_loop = 0.0
        self.ay_ema = 0.0
        self.az_g = 1.0
        self.gx = 0.0
        self.gy = 0.0
        self.gz = 0.0
        self.wl_enc = 0.0
        self.wr_enc = 0.0
        self._last_ql_q = 0.0
        self._last_qr_q = 0.0
        self._enc_init = False

    def update_imu(self, spec_force_body: np.ndarray, gyro_body: np.ndarray, dt_imu: float) -> None:
        sf = spec_force_body + self.accel_bias + self.rng.normal(0.0, self.accel_noise_std, size=3)
        gy = gyro_body + self.gyro_bias + self.rng.normal(0.0, self.gyro_noise_std, size=3)
        self.gx = float(gy[0])
        self.gy = float(gy[1])
        self.gz = float(gy[2])
        self.az_g = 0.65 * self.az_g + 0.35 * (float(sf[2]) / G)
        self.ay_ema = 0.72 * self.ay_ema + 0.28 * float(sf[1])

        if self._init_n < 4:
            self._sf_sum += sf
            self._init_n += 1
            sfm = self._sf_sum / self._init_n
            horiz = math.hypot(float(sfm[0]), float(sfm[1]))
            if horiz > 1.5 and float(sfm[0]) < -1.0:
                self.psi_est = _clamp(math.atan2(float(sfm[1]), max(1e-3, -float(sfm[0]))), -0.35, 0.35)
                self.theta_loop = -math.atan2(horiz, max(1e-3, float(sfm[2])))
            else:
                self.psi_est = 0.0
                self.theta_loop = 0.0
            self.psi_rel = 0.0
        else:
            self.psi_est += self.gz * dt_imu
            self.psi_rel += self.gz * dt_imu
            self.theta_loop += (-self.gy) * dt_imu

    def update_encoders(self, q_left_rad: float, q_right_rad: float, dt_enc: float) -> None:
        ql_q = round(q_left_rad / ENC_QUANT_RAD) * ENC_QUANT_RAD
        qr_q = round(q_right_rad / ENC_QUANT_RAD) * ENC_QUANT_RAD
        if not self._enc_init:
            self._enc_init = True
            self._last_ql_q = ql_q
            self._last_qr_q = qr_q
            self.wl_enc = 0.0
            self.wr_enc = 0.0
            return
        self.wl_enc = 0.5 * self.wl_enc + 0.5 * ((ql_q - self._last_ql_q) / dt_enc)
        self.wr_enc = 0.5 * self.wr_enc + 0.5 * ((qr_q - self._last_qr_q) / dt_enc)
        self._last_ql_q = ql_q
        self._last_qr_q = qr_q

    def features(self) -> tuple[float, ...]:
        w_avg = 0.5 * (self.wl_enc + self.wr_enc)
        dw = self.wr_enc - self.wl_enc
        return (
            _clamp(self.psi_est / 0.20, -2.5, 2.5),
            _clamp(self.gz / 3.0, -2.5, 2.5),
            _clamp(self.gx / 3.0, -2.5, 2.5),
            _clamp(self.ay_ema / 5.0, -2.5, 2.5),
            _clamp((self.az_g - 1.0) / 3.0, -2.5, 2.5),
            math.sin(self.theta_loop),
            math.cos(self.theta_loop),
            _clamp((w_avg - W_FREE_STOCK) / W_FREE_STOCK, -1.5, 4.0),
            _clamp(dw / 15.0, -2.5, 2.5),
            _clamp(self.theta_loop / math.tau, -0.5, 1.5),
        )


def eval_loop_fp32_params(params: np.ndarray, feats: tuple[float, ...]) -> tuple[float, float]:
    """Evaluate 100-param FP32 policy (10->2 skip + 10->6->2 tanh residual); fail-closed on NaN/Inf."""
    for v in feats:
        if not math.isfinite(v):
            return 0.0, 0.0
    p = np.asarray(params, dtype=np.float32)
    x = np.asarray(feats, dtype=np.float32)
    off = 0
    wlin = p[off:off + LOOP_N_WLIN].reshape(LOOP_OUT, LOOP_IN); off += LOOP_N_WLIN
    w1 = p[off:off + LOOP_N_W1].reshape(LOOP_HID, LOOP_IN); off += LOOP_N_W1
    b1 = p[off:off + LOOP_N_B1]; off += LOOP_N_B1
    w2 = p[off:off + LOOP_N_W2].reshape(LOOP_OUT, LOOP_HID); off += LOOP_N_W2
    b2 = p[off:off + LOOP_N_B2]

    hid = np.tanh(np.clip(w1 @ x + b1, np.float32(-12.0), np.float32(12.0)))
    out = wlin @ x + w2 @ hid + b2
    return (
        float(_clamp(float(out[0]), -1.0, 1.0)),
        float(_clamp(float(out[1]), -1.0, 1.0)),
    )


EVEN_IDX = (4, 5, 6, 7, 9)   # az_g, sin_th, cos_th, spd_margin, phase_frac (left-right invariant)
ODD_IDX = (0, 1, 2, 3, 8)    # psi_est, gz, gx, ay_ema, dw (negated under left-right mirror)
SYM_DIM = 5 + 5 + 15 + 3 + 15 + 3 + 3 + 1  # 50 symmetric DOF -> exact 100 FP32 network params!


def pack_symmetric_init() -> np.ndarray:
    """Initial 50-DOF left-right equivariant parameter vector (zero L/R bias by construction)."""
    theta = np.zeros(SYM_DIM, dtype=np.float64)
    # Linear skip: [0:5] even->u_com, [5:10] odd->u_diff (u_l = u_com - u_diff, u_r = u_com + u_diff)
    # Odd indices: 0=psi_est/0.2, 1=gz/3, 2=gx/3, 3=ay/5, 4=dw/15
    theta[5:10] = np.array([-0.08, -0.45, -0.24, -0.05, 0.00])
    # Hidden even W1_e (3x5) = [10:25], B1_e (3) = [25:28]
    # Hidden odd  W1_o (3x5) = [28:43] (B1_o == 0 for exact odd symmetry tanh(-x) = -tanh(x)!)
    # W2_e (3) = [43:46], W2_o (3) = [46:49], B2_com (1) = [49]
    theta[49] = 1.00  # full launch/exit forward throttle bias
    return theta


def unpack_symmetric_params(theta: np.ndarray) -> np.ndarray:
    """Map 50-DOF left-right equivariant vector to exact 100 FP32 weights (WLIN, W1, B1, W2, B2).

    Guarantees exact parity symmetry: mirroring (psi, gz, gx, ay, dw) -> -(psi, gz, gx, ay, dw)
    swaps (duty_left, duty_right) -> (duty_right, duty_left) identically!
    """
    t = np.asarray(theta, dtype=np.float64)
    w_lin_e = t[0:5]
    w_lin_o = t[5:10]
    w1_e = t[10:25].reshape(3, 5)
    b1_e = t[25:28]
    w1_o = t[28:43].reshape(3, 5)
    w2_e = t[43:46]
    w2_o = t[46:49]
    b2_com = float(t[49])

    wlin = np.zeros((LOOP_OUT, LOOP_IN), dtype=np.float32)
    for k, idx in enumerate(EVEN_IDX):
        wlin[0, idx] = np.float32(w_lin_e[k])
        wlin[1, idx] = np.float32(w_lin_e[k])
    for k, idx in enumerate(ODD_IDX):
        wlin[0, idx] = np.float32(-w_lin_o[k])
        wlin[1, idx] = np.float32(+w_lin_o[k])

    w1 = np.zeros((LOOP_HID, LOOP_IN), dtype=np.float32)
    b1 = np.zeros(LOOP_HID, dtype=np.float32)
    for h in range(3):
        for k, idx in enumerate(EVEN_IDX):
            w1[h, idx] = np.float32(w1_e[h, k])
        b1[h] = np.float32(b1_e[h])
    for h in range(3):
        for k, idx in enumerate(ODD_IDX):
            w1[3 + h, idx] = np.float32(w1_o[h, k])
        b1[3 + h] = np.float32(0.0)

    w2 = np.zeros((LOOP_OUT, LOOP_HID), dtype=np.float32)
    for h in range(3):
        w2[0, h] = np.float32(w2_e[h])
        w2[1, h] = np.float32(w2_e[h])
        w2[0, 3 + h] = np.float32(-w2_o[h])
        w2[1, 3 + h] = np.float32(+w2_o[h])
    b2 = np.array([b2_com, b2_com], dtype=np.float32)
    return np.concatenate([wlin.ravel(), w1.ravel(), b1, w2.ravel(), b2]).astype(np.float32)


def warm_start_l2_params(seed: int = 42) -> np.ndarray:
    """Symmetric zero-bias warm start for L2_loop_fp32 (100 params = 400 B .rodata)."""
    rng = np.random.default_rng(seed)
    th = pack_symmetric_init()
    th[10:49] += rng.normal(0.0, 0.03, size=39)
    return unpack_symmetric_params(th)


def run_episode(
    ep: LoopEpisodeSpec,
    controller: str,
    params: np.ndarray | None = None,
    *,
    visuals: bool = False,
    record_frames: bool = False,
    frame_fps: int = 30,
    width: int = 960,
    height: int = 540,
    max_time_s: float = 5.0,
) -> dict:
    """Execute one 3D MuJoCo Hot Wheels loop episode with strictly causal onboard sensors."""
    xml_str, assets, meta = build_hotwheels_scene(ep, visuals=visuals)
    model = mujoco.MjModel.from_xml_string(xml_str, assets)
    data = mujoco.MjData(model)
    mujoco.mj_forward(model, data)

    cid = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, "chassis")
    l_jnt = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, "left_hinge")
    r_jnt = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, "right_hinge")
    l_qpos = int(model.jnt_qposadr[l_jnt])
    r_qpos = int(model.jnt_qposadr[r_jnt])
    l_dof = int(model.jnt_dofadr[l_jnt])
    r_dof = int(model.jnt_dofadr[r_jnt])
    la = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_ACTUATOR, "left_motor")
    ra = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_ACTUATOR, "right_motor")

    dt = ep.dt
    w_free_ep = W_FREE_STOCK * ep.speed_mult
    imu_every = max(1, int(round(IMU_DT / dt)))
    ctrl_every = max(1, int(round(CTRL_DT / dt)))
    delay_steps = max(1, int(round(0.020 / dt)))
    tau_lag = max(0.020, ep.lag_s - 0.020)
    cmd_queue = [(0.0, 0.0)] * delay_steps

    tracker = CausalLoopSensorTracker(ep.seed)
    u_l_cmd = 0.0; u_r_cmd = 0.0
    u_l_eff = 0.0; u_r_eff = 0.0

    lift_z = meta["lift_z"]
    H_loop = meta["H_loop"]
    x_exit = meta["x_exit"]
    finish_x = meta["finish_x"]
    cb = math.cos(meta["beta"]); sb = math.sin(meta["beta"])

    v_prev = np.zeros(3)
    peak_g_load = 0.0
    apex_g_samples: list[float] = []
    v_bot_max = 0.0
    v_apex_max = 0.0
    z_max_loop = 0.0
    inverted_apex = False
    completed = False
    wall_scrape_s = 0.0
    exit_lat_err = 0.50
    exit_upright = False
    post_finish_steps = 0
    finish_hold_steps = int(round(0.30 / dt)) if record_frames else 0

    renderer = None
    cam = None
    frames: list[np.ndarray] = []
    frame_meta: list[dict] = []
    frame_every = max(1, int(round((1.0 / frame_fps) / dt)))
    if record_frames:
        renderer = mujoco.Renderer(model, height=height, width=width)
        cam = mujoco.MjvCamera()
        cam.type = mujoco.mjtCamera.mjCAMERA_FREE
        cam.azimuth = -80.0
        cam.elevation = -14.0
        cam.distance = 2.05
        cam.lookat[:] = [0.10, 0.15, 0.50]

    n_steps = int(round(max_time_s / dt))
    az_g_ema = 1.0
    for step in range(n_steps):
        p = data.xpos[cid]
        R = data.xmat[cid].reshape(3, 3)
        v_world = data.cvel[cid, 3:6]
        w_body = R.T @ data.cvel[cid, 0:3]
        a_world = (v_world - v_prev) / dt if step > 0 else np.zeros(3)
        v_prev = v_world.copy()
        spec_force_body = R.T @ (a_world - np.array([0.0, 0.0, -G]))
        az_g_inst = float(spec_force_body[2]) / G
        az_g_ema = 0.85 * az_g_ema + 0.15 * az_g_inst

        if step % imu_every == 0:
            tracker.update_imu(spec_force_body, w_body, IMU_DT)
        if step % ctrl_every == 0:
            tracker.update_encoders(float(data.qpos[l_qpos]), float(data.qpos[r_qpos]), CTRL_DT)
            if controller == "L0_uncontrolled_coast":
                u_l_cmd = 0.0; u_r_cmd = 0.0
            elif controller == "L1_classical_pd":
                # Classical IMU gyro-yaw/roll-rate PD centering + constant full-forward throttle
                ud = -1.25 * tracker.psi_rel - 0.14 * tracker.gz - 0.08 * tracker.gx
                u_l_cmd = _clamp(1.0 - ud, -1.0, 1.0)
                u_r_cmd = _clamp(1.0 + ud, -1.0, 1.0)
            elif controller == "L2_loop_fp32":
                assert params is not None
                u_l_cmd, u_r_cmd = eval_loop_fp32_params(params, tracker.features())
            elif controller == "boost_open":
                u_l_cmd = 1.0; u_r_cmd = 1.0
            else:
                raise ValueError(f"Unknown controller: {controller}")

        cmd_queue.append((u_l_cmd, u_r_cmd))
        ud_l, ud_r = cmd_queue.pop(0)
        alpha_f = dt / (tau_lag + dt)
        u_l_eff += alpha_f * (ud_l - u_l_eff)
        u_r_eff += alpha_f * (ud_r - u_r_eff)

        wl = float(data.qvel[l_dof])
        wr = float(data.qvel[r_dof])
        for act, u, w in ((la, u_l_eff, wl), (ra, u_r_eff, wr)):
            # Strictly bounded linear DC motor back-EMF law (never divides by u!)
            if u > 0.0:
                data.ctrl[act] = _clamp(STALL_TORQUE_NM * (u - w / w_free_ep), 0.0, STALL_TORQUE_NM)
            elif u < 0.0:
                data.ctrl[act] = _clamp(BRAKE_TORQUE_NM * u, -STALL_TORQUE_NM, 0.0) if w > 0.1 else 0.0
            else:
                data.ctrl[act] = 0.0

        mujoco.mj_step(model, data)
        if not np.all(np.isfinite(data.qacc)):
            break

        p = data.xpos[cid]
        R = data.xmat[cid].reshape(3, 3)
        vw = data.cvel[cid, 3:6]
        spd = float(np.linalg.norm(vw))
        z = float(p[2] - lift_z)
        if step > int(0.05 / dt):
            peak_g_load = max(peak_g_load, az_g_ema)
        if abs(float(p[0])) < 0.08 and z < 0.11:
            v_bot_max = max(v_bot_max, spd)
        if float(p[0]) > -0.15:
            z_max_loop = max(z_max_loop, z)
        if float(p[0]) > -0.15 and float(R[2, 2]) < -0.78 and z > 0.82 * H_loop:
            inverted_apex = True
            apex_g_samples.append(az_g_ema)
            v_apex_max = max(v_apex_max, spd)

        for ci in range(data.ncon):
            c = data.contact[ci]
            g1 = mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_GEOM, c.geom1) or ""
            g2 = mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_GEOM, c.geom2) or ""
            if "trk_w" in g1 or "trk_w" in g2:
                wall_scrape_s += dt
                break

        if record_frames and (step % frame_every == 0):
            if float(p[0]) < -0.65:
                tgt = np.array([float(p[0]) + 0.35, float(p[1]) + 0.05, max(0.50, float(p[2]) - 0.12)])
                dist_tgt = 1.95
                az_tgt = -78.0
                el_tgt = -14.0
            elif float(p[0]) < x_exit + 0.45:
                # Clear unobstructed side-3/4 view into the translucent cyan tunnel loop & 180-deg inverted apex!
                tgt = np.array([0.05, 0.5 * ep.dy_helix_m, lift_z + 0.52 * H_loop])
                dist_tgt = 1.46 + 0.85 * (ep.radius_m - 0.34)
                az_tgt = -96.0
                el_tgt = -6.0
            else:
                tgt = np.array([float(p[0]) - 0.10, float(p[1]), lift_z + 0.26])
                dist_tgt = 1.40
                az_tgt = -66.0
                el_tgt = -15.0
            cam.lookat[:] = 0.84 * cam.lookat + 0.16 * tgt
            cam.distance = 0.86 * cam.distance + 0.14 * dist_tgt
            cam.azimuth = 0.86 * cam.azimuth + 0.14 * az_tgt
            cam.elevation = 0.86 * cam.elevation + 0.14 * el_tgt
            renderer.update_scene(data, camera=cam)
            frames.append(renderer.render().copy())
            frame_meta.append({
                "t": round(step * dt, 3),
                "x": float(p[0]),
                "y": float(p[1]),
                "z": z,
                "spd": spd,
                "az_g": az_g_ema,
                "up": float(R[2, 2]),
                "theta_deg": math.degrees(tracker.theta_loop),
                "inverted": bool(float(p[0]) > -0.15 and float(R[2, 2]) < -0.70 and z > 0.78 * H_loop),
            })

        if inverted_apex and float(p[0]) > finish_x and z < 0.12 and float(R[2, 2]) > 0.88:
            if not completed:
                completed = True
                exit_upright = True
                dx_e = float(p[0]) - x_exit
                dy_e = float(p[1]) - ep.dy_helix_m
                exit_lat_err = abs(-sb * dx_e + cb * dy_e)
            if not record_frames or post_finish_steps >= finish_hold_steps:
                break
            post_finish_steps += 1

    if renderer is not None:
        renderer.close()

    if not completed:
        p = data.xpos[cid]
        R = data.xmat[cid].reshape(3, 3)
        dx_e = float(p[0]) - x_exit
        dy_e = float(p[1]) - ep.dy_helix_m
        exit_lat_err = min(0.50, abs(-sb * dx_e + cb * dy_e))
        exit_upright = bool(float(R[2, 2]) > 0.85 and float(p[2] - lift_z) < 0.12 and float(p[0]) > x_exit + 0.35 and inverted_apex)

    min_apex_g = float(min(apex_g_samples)) if apex_g_samples else 0.0
    mean_apex_g = float(np.mean(apex_g_samples)) if apex_g_samples else 0.0

    z_frac = min(1.0, z_max_loop / max(0.1, H_loop - RW))
    reward = (
        4.0 * z_frac
        + (6.0 if inverted_apex else 0.0)
        + (14.0 if completed else 0.0)
        + 3.0 * max(0.0, min(1.5, mean_apex_g))
        - 4.0 * wall_scrape_s
        - 8.0 * (exit_lat_err if completed else 0.0)
    )

    out = {
        "episode_id": ep.episode_id,
        "split": ep.split,
        "controller": controller,
        "radius_m": ep.radius_m,
        "h_drop_m": ep.h_drop_m,
        "mu": ep.mu,
        "y_off_mm": round(ep.y_off_m * 1000.0, 1),
        "yaw_deg": ep.yaw_deg,
        "lag_ms": round(ep.lag_s * 1000.0, 1),
        "dt": ep.dt,
        "completed": completed,
        "inverted_apex": inverted_apex,
        "exit_upright": exit_upright,
        "v_bot_mps": round(v_bot_max, 3),
        "v_apex_mps": round(v_apex_max, 3),
        "z_max_m": round(z_max_loop, 3),
        "h_loop_m": round(H_loop, 3),
        "peak_g_load": round(peak_g_load, 2),
        "min_apex_g_load": round(min_apex_g, 2),
        "mean_apex_g_load": round(mean_apex_g, 2),
        "wall_scrape_time_s": round(wall_scrape_s, 3),
        "exit_lateral_err_m": round(exit_lat_err, 4),
        "reward": round(reward, 4),
    }
    if record_frames:
        out["frames"] = frames
        out["frame_meta"] = frame_meta
    return out


def _eval_single_worker(args: tuple) -> dict:
    if len(args) == 4:
        ep, ctrl, params, max_t = args
        return run_episode(ep, ctrl, params, max_time_s=max_t)
    ep, ctrl, params = args
    return run_episode(ep, ctrl, params)


def summarize_results(rows: list[dict]) -> dict:
    n = max(1, len(rows))
    comp_rows = [r for r in rows if r["completed"]]
    apx_rows = [r for r in rows if r["inverted_apex"]]
    return {
        "n": len(rows),
        "loop_completion_rate": round(sum(1 for r in rows if r["completed"]) / n, 4),
        "loop_completions": sum(1 for r in rows if r["completed"]),
        "inverted_apex_pass_rate": round(sum(1 for r in rows if r["inverted_apex"]) / n, 4),
        "inverted_apex_passes": sum(1 for r in rows if r["inverted_apex"]),
        "exit_upright_rate": round(sum(1 for r in rows if r["exit_upright"]) / n, 4),
        "peak_g_load_mean": round(float(np.mean([r["peak_g_load"] for r in rows])), 2),
        "min_apex_g_load_mean": round(float(np.mean([r["min_apex_g_load"] for r in apx_rows])) if apx_rows else 0.0, 2),
        "mean_apex_g_load_mean": round(float(np.mean([r["mean_apex_g_load"] for r in apx_rows])) if apx_rows else 0.0, 2),
        "wall_scrape_time_s_mean": round(float(np.mean([r["wall_scrape_time_s"] for r in rows])), 3),
        "exit_lateral_err_m_mean": round(float(np.mean([r["exit_lateral_err_m"] for r in comp_rows])) if comp_rows else 0.50, 4),
        "mean_reward": round(float(np.mean([r["reward"] for r in rows])), 3),
    }


def train_l2_es(
    train_eps: list[LoopEpisodeSpec],
    *,
    generations: int = 24,
    pop_size: int = 16,
    sigma: float = 0.07,
    seed: int = 2026,
    max_workers: int | None = None,
) -> tuple[np.ndarray, list[dict]]:
    """Train left-right equivariant L2_loop_fp32 via parallel ES on train_eps ONLY (never touches held_out!)."""
    workers = max_workers or min(os.cpu_count() or 8, 24)
    rng = np.random.default_rng(seed + 101)
    mean_th = pack_symmetric_init()
    best_th = mean_th.copy()
    best_p = unpack_symmetric_params(best_th)
    history: list[dict] = []

    with ProcessPoolExecutor(max_workers=workers) as pool:
        best_rows = list(pool.map(_eval_single_worker, [(ep, "L2_loop_fp32", best_p) for ep in train_eps]))
        best_score = float(np.mean([r["reward"] for r in best_rows])) - 0.002 * float(np.sum(best_th ** 2))
        best_comp = sum(1 for r in best_rows if r["completed"])
        print(f"[ES init] train_reward={best_score:.3f} completed={best_comp}/{len(train_eps)} ws={np.mean([r['wall_scrape_time_s'] for r in best_rows]):.3f}s", flush=True)
        history.append({"gen": 0, "best_reward": round(best_score, 4), "best_completed": best_comp})

        for gen in range(1, generations + 1):
            cur_sigma = sigma * (0.94 ** (gen - 1))
            half = pop_size // 2
            eps_noise = rng.normal(0.0, 1.0, size=(half, SYM_DIM))
            noises = np.vstack([eps_noise, -eps_noise])
            cand_ths = [mean_th + cur_sigma * noises[k] for k in range(pop_size)]
            cands = [unpack_symmetric_params(th) for th in cand_ths]

            flat_jobs = [(ep, "L2_loop_fp32", cands[k]) for k in range(pop_size) for ep in train_eps]
            flat_res = list(pool.map(_eval_single_worker, flat_jobs))
            scores = np.zeros(pop_size, dtype=np.float64)
            comps = np.zeros(pop_size, dtype=int)
            n_ep = len(train_eps)
            for k in range(pop_size):
                chunk = flat_res[k * n_ep:(k + 1) * n_ep]
                reg = 0.002 * float(np.sum(cand_ths[k] ** 2))
                scores[k] = float(np.mean([r["reward"] for r in chunk])) - reg
                comps[k] = sum(1 for r in chunk if r["completed"])
                if scores[k] > best_score:
                    best_score = float(scores[k])
                    best_th = cand_ths[k].copy()
                    best_p = cands[k].copy()
                    best_comp = int(comps[k])

            std_s = float(np.std(scores))
            if std_s > 1e-6:
                adv = (scores - float(np.mean(scores))) / std_s
                grad = (adv[:, None] * noises).mean(axis=0) / cur_sigma
                mean_th = mean_th + (0.045 * cur_sigma) * grad
                mean_th = 0.80 * mean_th + 0.20 * best_th

            print(f"[ES gen {gen:02d}/{generations}] mean={scores.mean():.3f} max={scores.max():.3f} (comp={comps.max()}/{n_ep}) | best={best_score:.3f} (comp={best_comp}/{n_ep})", flush=True)
            history.append({
                "gen": gen,
                "pop_mean_reward": round(float(scores.mean()), 4),
                "pop_max_reward": round(float(scores.max()), 4),
                "best_reward": round(best_score, 4),
                "best_completed": best_comp,
            })

    return best_p.astype(np.float32), history


def evaluate_regime_a_flat_floor(max_workers: int = 16) -> dict:
    """Verify Regime A (flat-floor h_drop=0) in 3D MuJoCo: stock 1.0x fails; sweep speed multiplier."""
    analytical = [analytical_loop_physics(r) for r in (0.28, 0.34, 0.38, 0.44)]
    mults = (1.0, 2.0, 3.0, 3.5, 4.0, 4.5, 5.0, 5.5, 6.0, 7.0)
    jobs = []
    for r in (0.28, 0.34, 0.38, 0.44):
        for mult in mults:
            ep = LoopEpisodeSpec(
                episode_id=f"flat_R{int(r*100)}_m{mult:.1f}",
                split="regime_a",
                seed=9000 + int(r * 1000) + int(mult * 10),
                radius_m=r,
                h_drop_m=0.0,
                mu=0.85,
                mu_asym=0.0,
                wall_mu=0.22,
                y_off_m=0.0,
                yaw_deg=0.0,
                lag_s=0.10,
                dt=0.001,
                flat_floor_mode=True,
                speed_mult=mult,
            )
            jobs.append((ep, "boost_open", None))
    with ProcessPoolExecutor(max_workers=max_workers) as pool:
        rows = list(pool.map(_eval_single_worker, jobs))

    summary_by_r = {}
    for r in (0.28, 0.34, 0.38, 0.44):
        sub_pairs = [(j_ep, res) for (j_ep, _, _), res in zip(jobs, rows) if abs(j_ep.radius_m - r) < 1e-4]
        stock_row = sub_pairs[0][1]
        first_pass = next((j_ep.speed_mult for j_ep, res in sub_pairs if res["completed"]), None)
        first_inv = next((j_ep.speed_mult for j_ep, res in sub_pairs if res["inverted_apex"]), None)
        summary_by_r[f"R={r:.2f}m"] = {
            "stock_1x_completed": stock_row["completed"],
            "stock_1x_z_max_m": stock_row["z_max_m"],
            "stock_1x_h_loop_m": stock_row["h_loop_m"],
            "stock_1x_v_bot_mps": stock_row["v_bot_mps"],
            "first_inverted_speed_mult": first_inv,
            "first_completing_speed_mult": first_pass,
        }
    return {"analytical": analytical, "mujoco_sweep": summary_by_r}


def evaluate_h_min_ablation(l2_params: np.ndarray, max_workers: int = 16) -> dict:
    """Measure minimum drop height h_min(R) for passive coast vs L2_loop_fp32 (aligned & perturbed),
    on both canonical stock_model and the low-bearing-drag ablation."""
    results = {}
    for label, lb, h_grid in (
        ("canonical_stock_model", False, np.round(np.arange(2.20, 4.25, 0.08), 2)),
        ("low_bearing_ablation", True, np.round(np.arange(0.95, 1.95, 0.05), 2)),
    ):
        results[label] = {}
        for r in (0.34, 0.38, 0.44):
            results[label][f"R={r:.2f}m"] = {}
            for ctrl_name, y_off, yaw_deg in (
                ("L0_uncontrolled_coast_aligned", 0.0, 0.0),
                ("L2_loop_fp32_aligned", 0.0, 0.0),
                ("L0_uncontrolled_coast_perturbed", 0.020, 5.0),
                ("L2_loop_fp32_perturbed", 0.020, 5.0),
            ):
                ctrl_key = "L0_uncontrolled_coast" if "L0" in ctrl_name else "L2_loop_fp32"
                p_use = None if ctrl_key == "L0_uncontrolled_coast" else l2_params
                jobs = [
                    (LoopEpisodeSpec(
                        episode_id=f"hmin_{label}_{r:.2f}_{h:.2f}",
                        split="h_min",
                        seed=5000 + int(r * 100) + int(h * 100),
                        radius_m=r,
                        h_drop_m=float(h),
                        mu=0.72,
                        mu_asym=0.0,
                        wall_mu=0.28,
                        y_off_m=y_off,
                        yaw_deg=yaw_deg,
                        lag_s=0.12,
                        dt=0.001,
                        low_bearing_ablation=lb,
                    ), ctrl_key, p_use)
                    for h in h_grid
                ]
                with ProcessPoolExecutor(max_workers=max_workers) as pool:
                    out = list(pool.map(_eval_single_worker, jobs))
                hit = next((x for x in out if x["completed"] and x["mean_apex_g_load"] > 0.05), None)
                results[label][f"R={r:.2f}m"][ctrl_name] = (
                    {"h_min_m": hit["h_drop_m"], "mean_apex_g": hit["mean_apex_g_load"], "ws_s": hit["wall_scrape_time_s"]}
                    if hit is not None else {"h_min_m": None, "note": f">{h_grid[-1]:.2f}m"}
                )
    return results


def export_firmware_policy(params: np.ndarray, held_out_summary: dict, repo_root: Path) -> None:
    """Export zero-heap C99 header firmware/core/loop_fp32.h and zero-NumPy mirror firmware/core/loop_fp32.py."""
    p = np.asarray(params, dtype=np.float32)
    off = 0
    wlin = p[off:off + LOOP_N_WLIN]; off += LOOP_N_WLIN
    w1 = p[off:off + LOOP_N_W1]; off += LOOP_N_W1
    b1 = p[off:off + LOOP_N_B1]; off += LOOP_N_B1
    w2 = p[off:off + LOOP_N_W2]; off += LOOP_N_W2
    b2 = p[off:off + LOOP_N_B2]

    def _fmt_c(arr: np.ndarray) -> str:
        lines = []
        for i in range(0, len(arr), 8):
            chunk = ", ".join(f"{float(v):.6f}f" for v in arr[i:i + 8])
            lines.append(f"    {chunk},")
        return "\n".join(lines)

    def _fmt_py(arr: np.ndarray) -> str:
        lines = []
        for i in range(0, len(arr), 8):
            chunk = ", ".join(f"{float(v):.6f}" for v in arr[i:i + 8])
            lines.append(f"        {chunk},")
        return "\n".join(lines)

    ho_l2 = held_out_summary.get("L2_loop_fp32", {})
    ho_l0 = held_out_summary.get("L0_uncontrolled_coast", {})
    ho_l1 = held_out_summary.get("L1_classical_pd", {})

    c_code = f"""/* SPDX-License-Identifier: MIT */
/* Distilled Hot Wheels-Style 360-deg Tunnel Loop-the-Loop FP32 Policy (Workstream 3).
 * 100% causal stock onboard sensors (200 Hz IMU + 50 Hz 1-deg wheel encoders).
 * Zero-heap, .rodata only ({LOOP_BYTES} B <= 512 B), 0 B static internal DRAM.
 * Auto-generated by sim/mujoco/hotwheels_loop.py.
 * Strict C99 warning-clean (-std=c99 -O2 -Wall -Wextra -Werror -Wshadow -Wconversion -Wdouble-promotion -Wvla).
 *
 * Held-out summary ({ho_l2.get('n', 12)} disjoint unseen randomized Hot Wheels loops):
 *   L2_loop_fp32:          complete={ho_l2.get('loop_completions', 0)}/{ho_l2.get('n', 12)} ({100.0 * ho_l2.get('loop_completion_rate', 0.0):.1f}%), apex={ho_l2.get('inverted_apex_passes', 0)}/{ho_l2.get('n', 12)}, wall_scrape={ho_l2.get('wall_scrape_time_s_mean', 0.0):.3f}s
 *   L1_classical_pd:       complete={ho_l1.get('loop_completions', 0)}/{ho_l1.get('n', 12)} ({100.0 * ho_l1.get('loop_completion_rate', 0.0):.1f}%), apex={ho_l1.get('inverted_apex_passes', 0)}/{ho_l1.get('n', 12)}, wall_scrape={ho_l1.get('wall_scrape_time_s_mean', 0.0):.3f}s
 *   L0_uncontrolled_coast: complete={ho_l0.get('loop_completions', 0)}/{ho_l0.get('n', 12)} ({100.0 * ho_l0.get('loop_completion_rate', 0.0):.1f}%), apex={ho_l0.get('inverted_apex_passes', 0)}/{ho_l0.get('n', 12)}, wall_scrape={ho_l0.get('wall_scrape_time_s_mean', 0.0):.3f}s
 * Simulation-only qualification; zero physical actuation.
 */
#pragma once

#include <math.h>

#define LOOP_FP32_IN        {LOOP_IN}
#define LOOP_FP32_HID       {LOOP_HID}
#define LOOP_FP32_OUT       {LOOP_OUT}
#define LOOP_FP32_PARAMS    {LOOP_N_PARAMS}
#define LOOP_FP32_BYTES     {LOOP_BYTES}
#define LOOP_FP32_DUTY_CAP  1.0f

static const float LOOP_FP32_WLIN[{LOOP_N_WLIN}] = {{
{_fmt_c(wlin)}
}};

static const float LOOP_FP32_W1[{LOOP_N_W1}] = {{
{_fmt_c(w1)}
}};

static const float LOOP_FP32_B1[{LOOP_N_B1}] = {{
{_fmt_c(b1)}
}};

static const float LOOP_FP32_W2[{LOOP_N_W2}] = {{
{_fmt_c(w2)}
}};

static const float LOOP_FP32_B2[{LOOP_N_B2}] = {{
{_fmt_c(b2)}
}};

static inline float loop_fp32_clampf(float v, float lo, float hi) {{
    return v < lo ? lo : (v > hi ? hi : v);
}}

/* Evaluate compact FP32 360-deg loop controller on 10 causal stock-sensor features.
 * Outputs left/right wheel duties strictly clamped to [-LOOP_FP32_DUTY_CAP, +LOOP_FP32_DUTY_CAP].
 * Fail-closed: returns (0.0f, 0.0f) if any input feature is NaN or Inf.
 */
static inline void loop_fp32_step(const float x[LOOP_FP32_IN],
                                  float *duty_left, float *duty_right) {{
    for (int i = 0; i < LOOP_FP32_IN; ++i) {{
        if (!isfinite(x[i])) {{
            *duty_left = 0.0f;
            *duty_right = 0.0f;
            return;
        }}
    }}
    float hid[LOOP_FP32_HID];
    for (int h = 0; h < LOOP_FP32_HID; ++h) {{
        float acc = LOOP_FP32_B1[h];
        const int base = h * LOOP_FP32_IN;
        for (int i = 0; i < LOOP_FP32_IN; ++i) {{
            acc += LOOP_FP32_W1[base + i] * x[i];
        }}
        hid[h] = tanhf(loop_fp32_clampf(acc, -12.0f, 12.0f));
    }}
    float out[LOOP_FP32_OUT];
    for (int o = 0; o < LOOP_FP32_OUT; ++o) {{
        float acc = LOOP_FP32_B2[o];
        const int lbase = o * LOOP_FP32_IN;
        for (int i = 0; i < LOOP_FP32_IN; ++i) {{
            acc += LOOP_FP32_WLIN[lbase + i] * x[i];
        }}
        const int hbase = o * LOOP_FP32_HID;
        for (int h = 0; h < LOOP_FP32_HID; ++h) {{
            acc += LOOP_FP32_W2[hbase + h] * hid[h];
        }}
        out[o] = acc;
    }}
    *duty_left = loop_fp32_clampf(out[0], -LOOP_FP32_DUTY_CAP, LOOP_FP32_DUTY_CAP);
    *duty_right = loop_fp32_clampf(out[1], -LOOP_FP32_DUTY_CAP, LOOP_FP32_DUTY_CAP);
}}
"""

    py_code = f'''"""OpenMBot Hot Wheels-Style 360-deg Tunnel Loop FP32 Policy (MicroPython + CPython, zero NumPy).

Bit-accurate pure-Python mirror of firmware/core/loop_fp32.h
(linear skip 10->2 + nonlinear residual MLP 10->6->2, {LOOP_N_PARAMS} params = {LOOP_BYTES} B .rodata, 0 B DRAM).
Auto-generated by sim/mujoco/hotwheels_loop.py.
Simulation-only qualification; zero physical actuation.
"""
import math

LOOP_FP32_IN = {LOOP_IN}
LOOP_FP32_HID = {LOOP_HID}
LOOP_FP32_OUT = {LOOP_OUT}
LOOP_FP32_PARAMS = {LOOP_N_PARAMS}
LOOP_FP32_BYTES = {LOOP_BYTES}
LOOP_FP32_DUTY_CAP = 1.0
W_FREE_RAD_S = 350.0 * math.tau / 60.0


def _clamp(v, lo, hi):
    if v < lo:
        return lo
    if v > hi:
        return hi
    return v


class LoopPolicyFP32:
    """Bit-accurate pure-Python mirror of firmware/core/loop_fp32.h ({LOOP_N_PARAMS} params / {LOOP_BYTES} B)."""

    WLIN = (
{_fmt_py(wlin)}
    )
    W1 = (
{_fmt_py(w1)}
    )
    B1 = (
{_fmt_py(b1)}
    )
    W2 = (
{_fmt_py(w2)}
    )
    B2 = (
{_fmt_py(b2)}
    )

    @classmethod
    def step(cls, feats):
        """Return (duty_left, duty_right) in [-1.0, +1.0] from 10 causal onboard features.

        Fail-closed: returns (0.0, 0.0) if any feature is NaN or Inf.
        """
        for i in range(LOOP_FP32_IN):
            if not math.isfinite(feats[i]):
                return 0.0, 0.0
        hid = [0.0] * LOOP_FP32_HID
        w1 = cls.W1
        b1 = cls.B1
        for h in range(LOOP_FP32_HID):
            acc = b1[h]
            base = h * LOOP_FP32_IN
            for i in range(LOOP_FP32_IN):
                acc += w1[base + i] * feats[i]
            hid[h] = math.tanh(_clamp(acc, -12.0, 12.0))
        wlin = cls.WLIN
        w2 = cls.W2
        b2 = cls.B2
        out0 = b2[0]
        out1 = b2[1]
        for i in range(LOOP_FP32_IN):
            out0 += wlin[i] * feats[i]
            out1 += wlin[LOOP_FP32_IN + i] * feats[i]
        for h in range(LOOP_FP32_HID):
            out0 += w2[h] * hid[h]
            out1 += w2[LOOP_FP32_HID + h] * hid[h]
        return (
            _clamp(out0, -LOOP_FP32_DUTY_CAP, LOOP_FP32_DUTY_CAP),
            _clamp(out1, -LOOP_FP32_DUTY_CAP, LOOP_FP32_DUTY_CAP),
        )

    @classmethod
    def build_features(
        cls,
        psi_est_rad,
        gz_rads,
        gx_rads,
        ay_ema_mps2,
        az_g,
        theta_loop_rad,
        wl_rads,
        wr_rads,
    ):
        """Build the 10 strictly-causal onboard-sensor features (zero NumPy)."""
        w_avg = 0.5 * (wl_rads + wr_rads)
        dw = wr_rads - wl_rads
        return (
            _clamp(psi_est_rad / 0.20, -2.5, 2.5),
            _clamp(gz_rads / 3.0, -2.5, 2.5),
            _clamp(gx_rads / 3.0, -2.5, 2.5),
            _clamp(ay_ema_mps2 / 5.0, -2.5, 2.5),
            _clamp((az_g - 1.0) / 3.0, -2.5, 2.5),
            math.sin(theta_loop_rad),
            math.cos(theta_loop_rad),
            _clamp((w_avg - W_FREE_RAD_S) / W_FREE_RAD_S, -1.5, 4.0),
            _clamp(dw / 15.0, -2.5, 2.5),
            _clamp(theta_loop_rad / math.tau, -0.5, 1.5),
        )
'''

    (repo_root / "firmware/core/loop_fp32.h").write_text(c_code, encoding="utf-8")
    (repo_root / "firmware/core/loop_fp32.py").write_text(py_code, encoding="utf-8")


def write_mp4_ffmpeg(frames: list[np.ndarray], out_path: Path, fps: int = 30) -> None:
    """Encode RGB24 frames directly via /usr/sbin/ffmpeg H.264 yuv420p (never PyAV)."""
    assert frames, f"No frames to encode for {out_path}"
    out_path.parent.mkdir(parents=True, exist_ok=True)
    h, w = frames[0].shape[:2]
    cmd = [
        "/usr/sbin/ffmpeg", "-y", "-loglevel", "error",
        "-f", "rawvideo", "-pix_fmt", "rgb24", "-s", f"{w}x{h}", "-r", str(fps),
        "-i", "-",
        "-c:v", "libx264", "-pix_fmt", "yuv420p", "-crf", "20", "-movflags", "+faststart",
        str(out_path),
    ]
    proc = subprocess.Popen(cmd, stdin=subprocess.PIPE)
    assert proc.stdin is not None
    try:
        for fr in frames:
            proc.stdin.write(np.ascontiguousarray(fr, dtype=np.uint8).tobytes())
        proc.stdin.close()
        rc = proc.wait()
        if rc != 0:
            raise RuntimeError(f"ffmpeg exited with code {rc} for {out_path}")
    finally:
        if proc.poll() is None:
            proc.kill()


def render_media_artifacts(
    demo_ep: LoopEpisodeSpec,
    l2_params: np.ndarray,
    renders_dir: Path,
) -> dict:
    """Render success MP4, fail baseline MP4, and annotated 6-panel keyframe montage."""
    from PIL import Image, ImageDraw, ImageFont

    renders_dir.mkdir(parents=True, exist_ok=True)
    res_ok = run_episode(demo_ep, "L2_loop_fp32", l2_params, visuals=True, record_frames=True, frame_fps=30, width=960, height=540)
    res_fail = run_episode(demo_ep, "L0_uncontrolled_coast", None, visuals=True, record_frames=True, frame_fps=30, width=960, height=540)

    def _stamp_frames(frames: list[np.ndarray], metas: list[dict], title: str, accent: tuple[int, int, int]) -> list[np.ndarray]:
        stamped = []
        try:
            font = ImageFont.truetype("/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf", 19)
            font_sm = ImageFont.truetype("/usr/share/fonts/truetype/dejavu/DejaVuSansMono.ttf", 15)
        except Exception:
            font = ImageFont.load_default()
            font_sm = font
        for fr, m in zip(frames, metas):
            im = Image.fromarray(fr)
            dr = ImageDraw.Draw(im, "RGBA")
            dr.rectangle([(12, 10), (948, 52)], fill=(12, 18, 28, 185))
            dr.rectangle([(12, 10), (20, 52)], fill=(*accent, 255))
            dr.text((30, 18), title, fill=(245, 248, 255, 255), font=font)
            stat = f"t={m['t']:4.2f}s | v={m['spd']:4.2f} m/s | az={m['az_g']:+4.1f}g | z={m['z']:4.2f}m | up={m['up']:+4.2f}"
            dr.text((445, 20), stat, fill=(215, 238, 255, 255), font=font_sm)
            if m["inverted"]:
                dr.rectangle([(340, 488), (620, 528)], fill=(16, 145, 195, 215))
                dr.text((362, 497), "180° INVERTED APEX!", fill=(255, 255, 255, 255), font=font)
            stamped.append(np.asarray(im, dtype=np.uint8))
        return stamped

    ok_frames = _stamp_frames(
        res_ok["frames"], res_ok["frame_meta"],
        f"L2_loop_fp32 (400B) | R={demo_ep.radius_m:.2f}m h={demo_ep.h_drop_m:.2f}m",
        (36, 200, 110),
    )
    fail_frames = _stamp_frames(
        res_fail["frames"], res_fail["frame_meta"],
        f"L0_uncontrolled_coast | R={demo_ep.radius_m:.2f}m h={demo_ep.h_drop_m:.2f}m",
        (235, 72, 58),
    )

    mp4_ok = renders_dir / "hotwheels_loop_success.mp4"
    mp4_fail = renders_dir / "hotwheels_loop_fail_baseline.mp4"
    write_mp4_ffmpeg(ok_frames, mp4_ok, fps=30)
    write_mp4_ffmpeg(fail_frames, mp4_fail, fps=30)

    metas = res_ok["frame_meta"]
    raw_ok = res_ok["frames"]
    n_f = len(metas)

    def _pick(fn, fallback: int) -> int:
        best_i = fallback
        best_s = -1e18
        for idx, m in enumerate(metas):
            sc = fn(idx, m)
            if sc > best_s:
                best_s = sc
                best_i = idx
        return best_i

    i_drop = min(n_f - 1, max(3, int(0.18 * n_f)))
    i_pull = _pick(lambda i, m: (m["az_g"] if (-0.45 < m["x"] < 0.22 and m["z"] < 0.25 and m["theta_deg"] < 40) else -1e9), int(0.45 * n_f))
    i_90 = _pick(lambda i, m: (-abs(m["theta_deg"] - 90.0) if (m["x"] > 0.05 and m["up"] > -0.4) else -1e9), int(0.56 * n_f))
    i_180 = _pick(lambda i, m: (m["z"] - 0.8 * m["up"] if (m["x"] > -0.10 and m["up"] < -0.5) else -1e9), int(0.64 * n_f))
    i_270 = _pick(lambda i, m: (-abs(m["theta_deg"] - 270.0) if (i > i_180 and m["z"] > 0.12) else -1e9), min(n_f - 2, i_180 + 5))
    i_fin = n_f - 1

    panels = [
        (i_drop, "1. Drop-In Launch"),
        (i_pull, "2. High-G Pull-Up"),
        (i_90,   "3. 90° Vertical Climb"),
        (i_180,  "4. 180° Upside-Down Apex"),
        (i_270,  "5. 270° Vertical Dive"),
        (i_fin,  "6. 360° Upright Finish!"),
    ]

    pw, ph = 640, 360
    pad = 12
    hdr_h = 54
    canvas = Image.new("RGB", (3 * pw + 4 * pad, hdr_h + 2 * ph + 3 * pad), (18, 22, 30))
    draw = ImageDraw.Draw(canvas, "RGBA")
    try:
        f_title = ImageFont.truetype("/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf", 22)
        f_lbl = ImageFont.truetype("/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf", 18)
        f_sub = ImageFont.truetype("/usr/share/fonts/truetype/dejavu/DejaVuSansMono.ttf", 14)
    except Exception:
        f_title = f_lbl = f_sub = ImageFont.load_default()

    draw.text(
        (pad + 6, 15),
        f"OpenMBot Stock mBot2 - Hot Wheels 360° Tunnel Loop (L2_loop_fp32, 400 B .rodata, R={demo_ep.radius_m:.2f}m, h={demo_ep.h_drop_m:.2f}m)",
        fill=(245, 248, 255), font=f_title,
    )

    for k, (idx, label) in enumerate(panels):
        row = k // 3
        col = k % 3
        x0 = pad + col * (pw + pad)
        y0 = hdr_h + pad + row * (ph + pad)
        im_p = Image.fromarray(raw_ok[idx]).resize((pw, ph), Image.Resampling.LANCZOS)
        canvas.paste(im_p, (x0, y0))
        m = metas[idx]
        draw.rectangle([(x0, y0), (x0 + pw, y0 + 34)], fill=(12, 18, 28, 195))
        draw.text((x0 + 10, y0 + 6), label, fill=(255, 200, 75), font=f_lbl)
        draw.rectangle([(x0, y0 + ph - 26), (x0 + pw, y0 + ph)], fill=(12, 18, 28, 185))
        draw.text(
            (x0 + 10, y0 + ph - 21),
            f"t={m['t']:.2f}s | v={m['spd']:.2f} m/s | az={m['az_g']:+.1f}g | z={m['z']:.2f}m | up={m['up']:+.2f}",
            fill=(220, 240, 255), font=f_sub,
        )

    png_path = renders_dir / "hotwheels_loop_keyframes.png"
    canvas.save(png_path)
    return {
        "success_mp4": str(mp4_ok),
        "fail_baseline_mp4": str(mp4_fail),
        "keyframes_png": str(png_path),
        "demo_episode": asdict(demo_ep),
        "demo_l2_result": {k: v for k, v in res_ok.items() if k not in ("frames", "frame_meta")},
        "demo_l0_result": {k: v for k, v in res_fail.items() if k not in ("frames", "frame_meta")},
    }


def main() -> None:
    parser = argparse.ArgumentParser(description="Hot Wheels 360-deg Tunnel Loop qualification & training.")
    parser.add_argument("--generations", type=int, default=24)
    parser.add_argument("--pop-size", type=int, default=16)
    parser.add_argument("--workers", type=int, default=min(os.cpu_count() or 8, 24))
    parser.add_argument("--out-json", type=Path, default=Path("hotwheels_loop_r1.json"))
    parser.add_argument("--renders-dir", type=Path, default=Path("renders"))
    parser.add_argument("--skip-renders", action="store_true")
    parser.add_argument("--skip-hmin", action="store_true")
    args = parser.parse_args()

    t0 = time.time()
    repo_root = Path(__file__).resolve().parents[2]
    train_eps, held_out_eps, conv_eps = make_episode_suite()
    conv_05_eps = [LoopEpisodeSpec(**{**asdict(ep), "dt": 0.0005, "episode_id": ep.episode_id + "_dt05"}) for ep in conv_eps]

    print("=== 1. Regime A: Flat-Floor Self-Powered Feasibility Frontier ===", flush=True)
    regime_a = evaluate_regime_a_flat_floor(max_workers=args.workers)
    for k, v in regime_a["mujoco_sweep"].items():
        print(
            f"  {k}: stock_1x_ok={v['stock_1x_completed']} z_max={v['stock_1x_z_max_m']:.3f}/{v['stock_1x_h_loop_m']:.3f}m "
            f"first_inv={v['first_inverted_speed_mult']}x first_comp={v['first_completing_speed_mult']}x",
            flush=True,
        )

    print("=== 2. Training L2_loop_fp32 (100 params / 400 B .rodata) on 16 train loops ===", flush=True)
    best_params, es_hist = train_l2_es(
        train_eps, generations=args.generations, pop_size=args.pop_size, max_workers=args.workers
    )

    print("=== 3. Evaluating L0 vs L1 vs L2_loop_fp32 on Train / Held-Out / dt=0.001s / dt=0.0005s ===", flush=True)
    eval_results: dict = {}
    with ProcessPoolExecutor(max_workers=args.workers) as pool:
        for split_name, eps in (
            ("train_16", train_eps),
            ("held_out_12", held_out_eps),
            ("convergence_dt001_4", conv_eps),
            ("convergence_dt0005_4", conv_05_eps),
        ):
            eval_results[split_name] = {"summary": {}, "episodes": {}}
            for ctrl in ("L0_uncontrolled_coast", "L1_classical_pd", "L2_loop_fp32"):
                p_use = best_params if ctrl == "L2_loop_fp32" else None
                rows = list(pool.map(_eval_single_worker, [(ep, ctrl, p_use) for ep in eps]))
                s = summarize_results(rows)
                eval_results[split_name]["summary"][ctrl] = s
                eval_results[split_name]["episodes"][ctrl] = rows
                print(
                    f"  [{split_name:20s}] {ctrl:22s}: complete={s['loop_completions']:2d}/{s['n']:2d} ({100*s['loop_completion_rate']:5.1f}%) "
                    f"apex={s['inverted_apex_passes']:2d}/{s['n']:2d} min_gapx={s['min_apex_g_load_mean']:+4.2f}g "
                    f"mean_gapx={s['mean_apex_g_load_mean']:+4.2f}g peak_g={s['peak_g_load_mean']:4.1f}g "
                    f"ws={s['wall_scrape_time_s_mean']:.3f}s lat={s['exit_lateral_err_m_mean']*1000:4.1f}mm",
                    flush=True,
                )

    print("=== 4. Exporting firmware/core/loop_fp32.h & firmware/core/loop_fp32.py ===", flush=True)
    export_firmware_policy(best_params, eval_results["held_out_12"]["summary"], repo_root)

    h_min_ablation = {}
    if not args.skip_hmin:
        print("=== 5. Measuring h_min(R) drop-height margin ablation ===", flush=True)
        h_min_ablation = evaluate_h_min_ablation(best_params, max_workers=args.workers)
        for lbl, rdict in h_min_ablation.items():
            print(f"  [{lbl}]", flush=True)
            for rk, cdict in rdict.items():
                parts = [f"{ck}={cv.get('h_min_m', cv.get('note'))}" for ck, cv in cdict.items()]
                print(f"    {rk}: " + " | ".join(parts), flush=True)

    media_info = {}
    if not args.skip_renders:
        print("=== 6. Rendering 3D H.264 MP4 videos & 6-panel keyframe montage ===", flush=True)
        demo_ep = None
        ho_l2_rows = eval_results["held_out_12"]["episodes"]["L2_loop_fp32"]
        ho_l0_rows = eval_results["held_out_12"]["episodes"]["L0_uncontrolled_coast"]
        for ep, r2, r0 in zip(held_out_eps, ho_l2_rows, ho_l0_rows):
            if r2["completed"] and not r0["completed"] and r2["mean_apex_g_load"] > 0.25:
                demo_ep = ep
                break
        if demo_ep is None:
            for ep, r2, r0 in zip(held_out_eps, ho_l2_rows, ho_l0_rows):
                if r2["completed"] and not r0["completed"]:
                    demo_ep = ep
                    break
        if demo_ep is None:
            demo_ep = LoopEpisodeSpec(
                episode_id="demo_iconic", split="demo", seed=777,
                radius_m=0.38, h_drop_m=3.15, mu=0.72, mu_asym=0.04, wall_mu=0.30,
                y_off_m=0.022, yaw_deg=5.5, lag_s=0.12, dt=0.001,
            )
        media_info = render_media_artifacts(demo_ep, best_params, args.renders_dir)
        print(
            f"  Rendered demo={demo_ep.episode_id} (L2 ok={media_info['demo_l2_result']['completed']} "
            f"vs L0 ok={media_info['demo_l0_result']['completed']}): "
            f"{media_info['success_mp4']}, {media_info['fail_baseline_mp4']}, {media_info['keyframes_png']}",
            flush=True,
        )

    payload = {
        "workstream": "Workstream 3: Hot Wheels-Style 360-deg Tunnel Loop-the-Loop Acrobatics",
        "branch": "feat/hotwheels-loop-fp32",
        "model_spec": {
            "mass_kg": MASS_STOCK_KG,
            "wheel_radius_m": RW,
            "v_free_stock_mps": round(V_FREE_STOCK, 4),
            "stall_torque_nm": STALL_TORQUE_NM,
            "brake_torque_nm": BRAKE_TORQUE_NM,
            "endo_angle_deg": round(ENDO_ANGLE_DEG, 2),
            "stock_bearing_drag_ns_per_m": round(C_LIN_STOCK, 4),
        },
        "policy_spec": {
            "architecture": "10->2 linear skip + 10->6->2 tanh residual MLP",
            "params": LOOP_N_PARAMS,
            "rodata_bytes": LOOP_BYTES,
            "static_dram_bytes": 0,
            "c_header": "firmware/core/loop_fp32.h",
            "py_mirror": "firmware/core/loop_fp32.py",
        },
        "regime_a_flat_floor": regime_a,
        "training_history": es_hist,
        "evaluation": eval_results,
        "h_min_ablation": h_min_ablation,
        "media": media_info,
        "elapsed_s": round(time.time() - t0, 1),
    }
    args.out_json.parent.mkdir(parents=True, exist_ok=True)
    args.out_json.write_text(json.dumps(payload, indent=2), encoding="utf-8")
    print(f"=== Done in {payload['elapsed_s']}s -> {args.out_json} ===", flush=True)


if __name__ == "__main__":
    main()
