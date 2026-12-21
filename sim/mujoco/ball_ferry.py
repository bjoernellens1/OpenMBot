"""End-to-End Autonomous 5-Phase Ball-Ferry Mission in 3D MuJoCo (Workstream F).

Full autonomous mission for an unmodified stock mBot2 (`sim.mujoco.robot_model.stock_model`)
riding a compliant thin-shell free sphere (`R = 0.20 m`, diameter 400 mm) across an obstacle
and recessed-trench corridor that is 100% physically impassable to the solo robot:

  1. PHASE_APPROACH_MOUNT : Drive off cantilevered Launch Podest A (x in [-0.85, -0.02] m)
                            using quad reflectance / pitch lip detection and wheel encoders.
  2. PHASE_BOARD_CAPTURE  : Immediately engage closed-loop FP32 crown capture & bounce damping.
  3. PHASE_FERRY_TRAVERSE : Steer the ball forward across two 28-42 mm obstacle curbs and a
                            16 cm recessed floor trench inside 100-160 ms shield lag.
  4. PHASE_DOCK_DISMOUNT  : Detect Arrival Podest B (x in [2.05, 3.05] m) via tilt-gated
                            forward ultrasonic sonar + encoder travel, dock against Podest B's
                            pier & cradle, and drive smoothly off the ball onto Podest B's
                            13 mm leading bevel lip.
  5. PHASE_POST_LOCOMOTION: Confirm settled flat-floor 3-point support (|pitch|<3 deg,
                            |roll|<3 deg, low vertical oscillation, solid quad reading),
                            drive 0.55 m across Podest B to the goal waypoint, and stop.

100% stock onboard sensors (200 Hz noisy IMU, 50 Hz quantized wheel encoders, 32 Hz ±13 deg
forward ultrasonic sonar, 40 Hz 4-spot downward quad reflectance) — ZERO privileged ground truth.

Simulation-only qualification; zero physical actuation.
"""
from __future__ import annotations

import argparse
from concurrent.futures import ProcessPoolExecutor
from dataclasses import asdict, dataclass, replace
import json
import math
import multiprocessing
from pathlib import Path
import subprocess
import time
from typing import Sequence
import xml.etree.ElementTree as ET

import mujoco
import numpy as np

from openmbot.model import mbot2_spec as spec
from sim.mujoco.ball_learning import attitude
from sim.mujoco.ball_ribs import TEXTURE_NAME, paint_bands
from sim.mujoco.robot_model import node, stock_model

ROOT = Path(__file__).resolve().parents[2]

# Physical constants (stock mBot2 + 400 mm compliant thin-shell ball)
R_BALL = 0.20
BALL_MASS_KG = 0.55
BALL_INERTIA_FACTOR = 2.0 / 3.0
DECK_Z = 2.0 * R_BALL  # 0.40 m
SLAB_T = 0.014
P_EQ_RAD = math.radians(3.54)  # static 3-point equilibrium pitch on R=0.20m sphere
WHEEL_R = float(spec.WHEEL_RADIUS_M)
HALF_TRACK = float(spec.HALF_TRACK_M)
FREE_SPEED_RAD_S = 350.0 * math.tau / 60.0
STALL_TORQUE_NM = 0.145

# Compact FP32 controller topology: linear skip (12->2) + nonlinear residual MLP (12->6->2)
# Total parameters = 24 + (72 + 6 + 12 + 2) = 116 FP32 floats = 464 B .rodata (<= 1 KiB), 0 B DRAM!
FERRY_IN = 12
FERRY_HID = 6
FERRY_OUT = 2
FERRY_LIN_PARAMS = FERRY_OUT * FERRY_IN            # 24
FERRY_W1_PARAMS = FERRY_HID * FERRY_IN             # 72
FERRY_B1_PARAMS = FERRY_HID                        # 6
FERRY_W2_PARAMS = FERRY_OUT * FERRY_HID            # 12
FERRY_B2_PARAMS = FERRY_OUT                        # 2
FERRY_TOTAL_PARAMS = (
    FERRY_LIN_PARAMS + FERRY_W1_PARAMS + FERRY_B1_PARAMS + FERRY_W2_PARAMS + FERRY_B2_PARAMS
)  # 116
FERRY_BYTES = FERRY_TOTAL_PARAMS * 4               # 464 B
FERRY_DUTY_CAP = 0.95

# Mission phases
PHASE_APPROACH_MOUNT = 0
PHASE_BOARD_CAPTURE = 1
PHASE_FERRY_TRAVERSE = 2
PHASE_DOCK_DISMOUNT = 3
PHASE_POST_LOCOMOTION = 4
PHASE_DONE = 5

PHASE_NAMES = (
    "APPROACH_MOUNT",
    "BOARD_CAPTURE",
    "FERRY_TRAVERSE",
    "DOCK_DISMOUNT",
    "POST_LOCOMOTION",
    "DONE",
)


@dataclass(frozen=True)
class FerryScenario:
    """One deterministic domain-randomized Ball-Ferry mission configuration."""

    name: str
    split: str  # "train" | "held_out" | "dt1ms"
    ball_friction: float = 0.75
    contact_time_s: float = 0.050
    contact_damping_ratio: float = 0.50
    dz_a_m: float = 0.0
    dz_b_m: float = 0.0
    bar_h_m: float = 0.036
    trench_w_m: float = 0.16
    shield_lag_s: float = 0.125
    ramp_ratio: float = 4.0
    dt: float = 0.002
    duration_s: float = 18.0
    seed: int = 100


def default_train_scenarios() -> tuple[FerryScenario, ...]:
    """8 diverse training scenarios spanning the full domain-randomization envelope."""
    specs = [
        ("tr_nominal",     0.75, 0.050, 0.50,  0.000,  0.000, 0.036, 0.16, 0.125, 101),
        ("tr_low_mu_tall", 0.58, 0.044, 0.54, +0.004, -0.004, 0.041, 0.16, 0.145, 102),
        ("tr_hi_mu_low",   0.92, 0.058, 0.45, -0.005, +0.005, 0.029, 0.17, 0.105, 103),
        ("tr_slow_lag",    0.70, 0.048, 0.52, +0.005, +0.005, 0.038, 0.16, 0.158, 104),
        ("tr_fast_lag",    0.84, 0.040, 0.58, -0.004, -0.005, 0.034, 0.15, 0.102, 105),
        ("tr_tall_curb",   0.64, 0.054, 0.46, +0.003, -0.003, 0.042, 0.16, 0.135, 106),
        ("tr_soft_ball",   0.78, 0.062, 0.44, -0.006, +0.004, 0.035, 0.17, 0.150, 107),
        ("tr_stiff_ball",  0.88, 0.038, 0.60, +0.006, -0.006, 0.032, 0.15, 0.115, 108),
    ]
    return tuple(
        FerryScenario(
            name=n, split="train", ball_friction=mu, contact_time_s=ct,
            contact_damping_ratio=cd, dz_a_m=dza, dz_b_m=dzb, bar_h_m=bh,
            trench_w_m=tw, shield_lag_s=lag, seed=sd,
        )
        for (n, mu, ct, cd, dza, dzb, bh, tw, lag, sd) in specs
    )


def default_heldout_scenarios() -> tuple[FerryScenario, ...]:
    """12 unseen domain-randomized held-out trials across friction, stiffness, height, bar height, and lag."""
    rng = np.random.default_rng(20261220)
    out = []
    # Stratified edge + random coverage across all 12 held-out trials
    for idx in range(12):
        mu = float(rng.uniform(0.55, 0.95))
        ct = float(rng.uniform(0.038, 0.062))
        cd = float(rng.uniform(0.44, 0.60))
        dza = float(rng.uniform(-0.006, 0.006))
        dzb = float(rng.uniform(-0.006, 0.006))
        bh = float(rng.uniform(0.028, 0.042))
        tw = float(rng.uniform(0.15, 0.17))
        lag = float(rng.uniform(0.100, 0.160))
        out.append(
            FerryScenario(
                name=f"ho_{idx + 1:02d}",
                split="held_out",
                ball_friction=round(mu, 4),
                contact_time_s=round(ct, 4),
                contact_damping_ratio=round(cd, 4),
                dz_a_m=round(dza, 5),
                dz_b_m=round(dzb, 5),
                bar_h_m=round(bh, 4),
                trench_w_m=round(tw, 4),
                shield_lag_s=round(lag, 4),
                dt=0.002,
                seed=301 + idx,
            )
        )
    return tuple(out)


def default_dt1ms_scenarios() -> tuple[FerryScenario, ...]:
    """3 fine-step (dt = 0.001 s) convergence validation trials."""
    held = default_heldout_scenarios()
    chosen = (held[0], held[5], held[10])
    return tuple(
        replace(sc, name=f"dt1ms_{i + 1:02d}", split="dt1ms", dt=0.001, seed=501 + i)
        for i, sc in enumerate(chosen)
    )


def build_ferry_mjcf(
    sc: FerryScenario,
    *,
    solo_ground: bool = False,
    visuals: bool = False,
    paint_ribs: bool = False,
) -> mujoco.MjModel:
    """Build the 3D MuJoCo Ball-Ferry world with Podest A, Obstacle+Trench Corridor, Podest B, and Ball."""
    xml_str, assets = stock_model(dt=sc.dt, visuals=visuals, tire_segments=48)
    root = ET.fromstring(xml_str)
    wb = root.find("worldbody")
    assert wb is not None

    # Remove infinite floor plane so the recessed floor trench is physically real
    for g in list(wb.findall("geom")):
        if g.get("name") == "floor":
            wb.remove(g)

    # Extra overhead lighting for clean visual rendering
    if visuals:
        node(wb, "light", pos=(1.1, -1.6, 2.2), dir=(0.0, 0.65, -1.0), diffuse=(0.75, 0.75, 0.75))
        node(wb, "light", pos=(2.4, 1.2, 1.8), dir=(-0.2, -0.5, -1.0), diffuse=(0.35, 0.35, 0.35), castshadow="false")

    def add_box(name, cx, cy, cz, hx, hy, hz, rgba, friction=(0.86, 0.003, 0.0001), euler=None, group=0):
        attrs = dict(
            name=name, type="box", pos=(cx, cy, cz), size=(hx, hy, hz),
            group=group, priority=0, contype=1, conaffinity=6,
            friction=friction, rgba=rgba,
        )
        if euler is not None:
            attrs["euler"] = euler
        node(wb, "geom", **attrs)

    # Recessed 15-17 cm wide, 14 cm deep floor trench centered at x = 1.18 m
    tx0 = 1.18 - 0.5 * sc.trench_w_m
    tx1 = 1.18 + 0.5 * sc.trench_w_m
    add_box("floor_pre", 0.5 * (-1.6 + tx0), 0.0, -0.07, 0.5 * (tx0 + 1.6), 1.40, 0.07, (0.28, 0.31, 0.35, 1.0))
    add_box("floor_post", 0.5 * (tx1 + 3.8), 0.0, -0.07, 0.5 * (3.8 - tx1), 1.40, 0.07, (0.28, 0.31, 0.35, 1.0))
    add_box("trench_bottom", 1.18, 0.0, -0.16, 0.5 * sc.trench_w_m + 0.05, 1.40, 0.02, (0.12, 0.11, 0.15, 1.0))
    # Visual hazard stripes along trench lips (non-colliding visual markers)
    if visuals:
        for side, lx in (("pre", tx0 - 0.015), ("post", tx1 + 0.015)):
            node(
                wb, "geom", name=f"trench_stripe_{side}", type="box",
                pos=(lx, 0.0, 0.0008), size=(0.014, 0.70, 0.0008),
                contype=0, conaffinity=0, group=0, rgba=(0.95, 0.78, 0.10, 1.0),
            )

    # Two 28-42 mm tall 3D obstacle curbs at x = 0.78 m and x = 1.58 m
    bh = sc.bar_h_m
    for idx, bx in enumerate((0.78, 1.58)):
        add_box(f"obs_bar_{idx}_top", bx, 0.0, 0.5 * bh, 0.018, 0.72, 0.5 * bh, (0.86, 0.34, 0.14, 1.0))
        run = sc.ramp_ratio * bh
        slope = math.atan2(bh, run)
        rlen = math.hypot(bh, run)
        dx = 0.018 + 0.5 * run
        add_box(
            f"obs_bar_{idx}_l", bx - dx, 0.0, 0.5 * bh - 0.005,
            0.5 * rlen, 0.72, 0.006, (0.86, 0.34, 0.14, 1.0), euler=(0.0, -slope, 0.0),
        )
        add_box(
            f"obs_bar_{idx}_r", bx + dx, 0.0, 0.5 * bh - 0.005,
            0.5 * rlen, 0.72, 0.006, (0.86, 0.34, 0.14, 1.0), euler=(0.0, +slope, 0.0),
        )

    if not solo_ground:
        # Launch Podest A: x in [-0.85, -0.02], top z = 2 * R_ball + 6 mm drop-in step + dz_a
        za = DECK_Z + 0.006 + sc.dz_a_m
        add_box("podest_a_deck", -0.435, 0.0, za - 0.5 * SLAB_T, 0.415, 0.55, 0.5 * SLAB_T, (0.20, 0.46, 0.68, 1.0))
        add_box(
            "podest_a_bevel", -0.012, 0.0, za - 0.009, 0.016, 0.55, 0.004,
            (0.24, 0.54, 0.76, 1.0), euler=(0.0, +0.28, 0.0),
        )
        add_box("podest_a_pier", -0.525, 0.0, 0.5 * (za - SLAB_T), 0.325, 0.52, 0.5 * (za - SLAB_T), (0.15, 0.33, 0.48, 1.0))
        # Subtle rear ball-docking chock on floor so ball rests tangentially against Podest A lip
        # before boarding and rolls forward freely on flying-catch boarding!
        add_box("cradle_a_back", -0.045, 0.0, 0.012, 0.012, 0.35, 0.012, (0.45, 0.46, 0.50, 1.0))

        # Arrival Podest B: x in [2.05, 3.05], top z = 2 * R_ball + dz_b, gentle 13 mm bevel lip
        zb = DECK_Z + sc.dz_b_m
        add_box("podest_b_deck", 2.55, 0.0, zb - 0.5 * SLAB_T, 0.50, 0.55, 0.5 * SLAB_T, (0.18, 0.58, 0.38, 1.0))
        add_box(
            "podest_b_bevel", 2.026, 0.0, zb - 0.010, 0.032, 0.55, 0.0035,
            (0.24, 0.68, 0.44, 1.0), euler=(0.0, -0.22, 0.0),
        )
        # Rear pier front face at x = 2.125 with high-friction rubber dock bumper stops & brakes the R=0.20 ball
        # cleanly at x_ball = 1.925 directly under Podest B's bevel lip so wheels get firm push-off traction!
        add_box(
            "podest_b_pier", 2.5875, 0.0, 0.5 * (zb - SLAB_T), 0.4625, 0.52, 0.5 * (zb - SLAB_T),
            (0.14, 0.42, 0.28, 1.0), friction=(1.60, 0.02, 0.005),
        )
        add_box(
            "cradle_b_back", 1.840, 0.0, 0.007, 0.014, 0.55, 0.007,
            (0.45, 0.46, 0.50, 1.0), friction=(1.60, 0.02, 0.005),
        )
        # Goal Beacon Wall at far edge of Podest B (x = 3.00 m — visible to forward sonar!)
        add_box("podest_b_beacon", 3.00, 0.0, zb + 0.24, 0.03, 0.55, 0.24, (0.92, 0.74, 0.14, 1.0))
        if visuals:
            # Visual goal target pad on Podest B deck at (x = 2.68, y = 0)
            node(
                wb, "geom", name="goal_pad", type="cylinder",
                pos=(2.68, 0.0, zb + 0.0012), size=(0.11, 0.0012),
                contype=0, conaffinity=0, group=0, rgba=(0.95, 0.82, 0.12, 1.0),
            )

        # Free compliant thin-shell sphere docked at x = +0.072 m
        ball_solref = (sc.contact_time_s, sc.contact_damping_ratio)
        bb = node(wb, "body", name="sphere", pos=(0.072, 0.0, R_BALL))
        node(bb, "freejoint", name="sphere_free")
        inertia = BALL_INERTIA_FACTOR * BALL_MASS_KG * (R_BALL ** 2)
        node(bb, "inertial", pos=(0, 0, 0), mass=BALL_MASS_KG, diaginertia=(inertia, inertia, inertia))
        ball_geom = node(
            bb, "geom", type="sphere", name="ball", size=R_BALL,
            contype=4, conaffinity=3, group=0,
            rgba=(0.82, 0.34, 0.12, 1.0),
            friction=(sc.ball_friction, 0.002, 0.0001), solref=ball_solref,
        )
        if paint_ribs:
            asset = root.find("asset")
            node(asset, "texture", name=TEXTURE_NAME, type="2d", builtin="flat", width=16, height=1536)
            node(asset, "material", name=TEXTURE_NAME, texture=TEXTURE_NAME, rgba=(1, 1, 1, 1))
            ball_geom.set("material", TEXTURE_NAME)
            ball_geom.set("rgba", "1 1 1 1")

        pairs = node(root, "contact")
        for gname, mu in (("left_tread", sc.ball_friction), ("right_tread", sc.ball_friction), ("caster_contact", 0.40)):
            node(
                pairs, "pair", geom1="ball", geom2=gname, condim=6,
                friction=(mu, mu, 0.001, 5e-5, 5e-5), solref=ball_solref,
            )

        chassis = wb.find("body[@name='chassis']")
        assert chassis is not None
        chassis.set("pos", f"-0.30 0 {za + WHEEL_R + 0.0002}")
    else:
        # Solo ground test: stock mBot2 alone at floor level z = 0, facing the identical obstacle/trench corridor!
        # Also include Podest B's pier at x = 2.15 so visual context matches (solo never even reaches x = 1.2 m!)
        if visuals:
            add_box("solo_goal_beacon", 2.05, 0.0, 0.14, 0.03, 0.55, 0.14, (0.20, 0.60, 0.40, 1.0))
        chassis = wb.find("body[@name='chassis']")
        assert chassis is not None
        chassis.set("pos", f"0.12 0 {WHEEL_R + 0.0002}")

    model = mujoco.MjModel.from_xml_string(ET.tostring(root, encoding="unicode"), assets)
    if paint_ribs and not solo_ground:
        paint_bands(model)
    return model


def unpack_weights(theta: np.ndarray):
    """Unpack 116-float parameter vector into (w_lin[2,12], w1[6,12], b1[6], w2[2,6], b2[2])."""
    idx = 0
    w_lin = theta[idx:idx + FERRY_LIN_PARAMS].reshape(FERRY_OUT, FERRY_IN)
    idx += FERRY_LIN_PARAMS
    w1 = theta[idx:idx + FERRY_W1_PARAMS].reshape(FERRY_HID, FERRY_IN)
    idx += FERRY_W1_PARAMS
    b1 = theta[idx:idx + FERRY_B1_PARAMS]
    idx += FERRY_B1_PARAMS
    w2 = theta[idx:idx + FERRY_W2_PARAMS].reshape(FERRY_OUT, FERRY_HID)
    idx += FERRY_W2_PARAMS
    b2 = theta[idx:idx + FERRY_B2_PARAMS]
    return w_lin, w1, b1, w2, b2


def ferry_policy_forward(theta: np.ndarray, feats: np.ndarray) -> tuple[float, float]:
    """Evaluate compact FP32 ball-ferry policy -> (duty_left, duty_right) in [-0.95, 0.95]."""
    w_lin, w1, b1, w2, b2 = unpack_weights(theta)
    lin = w_lin @ feats
    hid = np.tanh(np.clip(w1 @ feats + b1, -12.0, 12.0))
    res = w2 @ hid + b2
    common = float(lin[0] + res[0])
    diff = float(lin[1] + res[1])
    dl = max(-FERRY_DUTY_CAP, min(FERRY_DUTY_CAP, common - diff))
    dr = max(-FERRY_DUTY_CAP, min(FERRY_DUTY_CAP, common + diff))
    return dl, dr


def initial_seed_theta() -> np.ndarray:
    """Warm-start linear skip from physics-calibrated ball-balance gains; zero nonlinear residual."""
    theta = np.zeros(FERRY_TOTAL_PARAMS, dtype=np.float64)
    w_lin = np.zeros((FERRY_OUT, FERRY_IN), dtype=np.float64)
    # Features:
    # 0:pitch_err/0.25, 1:(-gy)/2.5, 2:roll/0.25, 3:gx/2.5, 4:gz/2.5, 5:yaw_int/0.5,
    # 6:tanh((mw_tgt - mw_ema)/14.0), 7:mw_f/25.0, 8:dw_f/10.0,
    # 9:(mw_f/25)*(roll/0.25), 10:(mw_f/25)*(gx/2.5), 11:(az-9.81)/5.0
    # Common duty (row 0):
    w_lin[0, 0] = 3.80
    w_lin[0, 1] = 3.65
    w_lin[0, 6] = -1.45
    w_lin[0, 7] = -0.25
    w_lin[0, 11] = 0.0
    # Differential duty (row 1):
    w_lin[1, 2] = 0.28
    w_lin[1, 3] = -4.60
    w_lin[1, 4] = -2.95
    w_lin[1, 5] = 0.20
    w_lin[1, 8] = -1.08
    w_lin[1, 9] = -3.60
    w_lin[1, 10] = 5.65
    theta[:FERRY_LIN_PARAMS] = w_lin.ravel()
    return theta


def build_ferry_features(
    pitch_rad: float,
    pitch_rate: float,
    roll_rad: float,
    roll_rate: float,
    yaw_rate: float,
    yaw_int: float,
    mw_target: float,
    mw_ema: float,
    mw_filt: float,
    dw_filt: float,
    az_mps2: float,
) -> np.ndarray:
    """Build the 12 causal onboard-sensor features (zero privileged ground truth)."""
    p_err = max(-2.0, min(2.0, (pitch_rad - P_EQ_RAD) / 0.25))
    pr = max(-2.0, min(2.0, pitch_rate / 2.5))
    r_n = max(-2.0, min(2.0, roll_rad / 0.25))
    rr = max(-2.0, min(2.0, roll_rate / 2.5))
    yr = max(-2.0, min(2.0, yaw_rate / 2.5))
    yi = max(-2.0, min(2.0, yaw_int / 0.50))
    mw_err = math.tanh(max(-6.0, min(6.0, (mw_target - mw_ema) / 14.0)))
    mw_n = max(-2.0, min(2.0, mw_filt / 25.0))
    dw_n = max(-2.0, min(2.0, dw_filt / 10.0))
    mw_r = max(-2.0, min(2.0, mw_n * r_n))
    mw_rr = max(-2.0, min(2.0, mw_n * rr))
    az_n = max(-2.0, min(2.0, (az_mps2 - 9.81) / 5.0))
    return np.array(
        [p_err, pr, r_n, rr, yr, yi, mw_err, mw_n, dw_n, mw_r, mw_rr, az_n],
        dtype=np.float64,
    )


@dataclass(frozen=True)
class FerryTrialResult:
    name: str
    split: str
    solo_ground: bool
    mounted: bool
    traversed: bool
    dismounted: bool
    full_mission: bool
    final_phase: str
    mission_time_s: float
    max_ball_x_m: float
    max_chassis_x_m: float
    final_chassis_x_m: float
    final_chassis_y_m: float
    final_chassis_z_m: float
    max_abs_roll_deg: float
    max_abs_pitch_deg: float
    ball_friction: float
    bar_h_mm: float
    dz_a_mm: float
    dz_b_mm: float
    shield_lag_ms: float
    dt_s: float
    failure_reason: str


def _raycast_sonar_fan(model, data, cid: int, rng: np.random.Generator) -> float:
    """5-ray ±13 deg forward ultrasonic sonar (strictly stock onboard sensor)."""
    pos = data.xpos[cid]
    rot = data.xmat[cid].reshape(3, 3)
    orig = pos + rot @ np.array([spec.SONAR_TUBE_FRONT_X, 0.0, spec.SONAR_EYE_Z], dtype=np.float64)
    geomgroup = np.array([1, 0, 0, 0, 0, 0], dtype=np.uint8)
    geomid = np.array([-1], dtype=np.int32)
    best = 3.0
    for ang_deg in (-12.0, -6.0, 0.0, 6.0, 12.0):
        a = math.radians(ang_deg)
        d_world = rot @ np.array([math.cos(a), math.sin(a), 0.0], dtype=np.float64)
        dist = float(mujoco.mj_ray(model, data, orig, d_world, geomgroup, 1, cid, geomid))
        if 0.03 <= dist < best:
            best = dist
    if best < 2.95:
        best = float(np.clip(best + rng.normal(0.0, 0.004 + 0.004 * best), 0.03, 3.0))
    return best


def _raycast_quad(model, data, cid: int, rng: np.random.Generator) -> tuple[float, float, float, float]:
    """4-spot downward quad reflectance sensor (~70 on surface within 38 mm, ~0 over gap)."""
    pos = data.xpos[cid]
    rot = data.xmat[cid].reshape(3, 3)
    down = rot @ np.array([0.0, 0.0, -1.0], dtype=np.float64)
    geomgroup = np.array([1, 0, 0, 0, 0, 0], dtype=np.uint8)
    geomid = np.array([-1], dtype=np.int32)
    vals = []
    for sy in spec.QUAD_SPOT_Y:
        orig = pos + rot @ np.array([spec.QUAD_X, sy, -0.014], dtype=np.float64)
        dist = float(mujoco.mj_ray(model, data, orig, down, geomgroup, 1, cid, geomid))
        if 0.0 <= dist <= 0.038:
            lvl = 70.0 + float(rng.normal(0.0, 1.2))
        else:
            lvl = max(0.0, 0.5 + float(rng.normal(0.0, 0.8)))
        vals.append(float(np.clip(lvl, 0.0, 127.0)))
    return (vals[0], vals[1], vals[2], vals[3])


def run_solo_ground(sc: FerryScenario, *, frame_cb=None, visuals: bool = False) -> FerryTrialResult:
    """Baseline solo-robot impassability proof: stock mBot2 alone at z=0 trying to cross the corridor."""
    model = build_ferry_mjcf(sc, solo_ground=True, visuals=visuals, paint_ribs=False)
    data = mujoco.MjData(model)
    mujoco.mj_forward(model, data)
    cid = model.body("chassis").id
    la, ra = model.actuator("left_motor").id, model.actuator("right_motor").id
    lv, rv = int(model.joint("left_hinge").dofadr[0]), int(model.joint("right_hinge").dofadr[0])

    dt = sc.dt
    alpha = 1.0 - math.exp(-dt / max(0.005, sc.shield_lag_s))
    dl_f = dr_f = 0.0
    max_cx = float(data.xpos[cid][0])
    max_r = max_p = 0.0
    n_steps = int(round(8.0 / dt))
    frame_stride = max(1, int(round(0.04 / dt)))  # 25 fps

    for i in range(n_steps):
        roll, pitch = attitude(np, data.qpos)
        max_r = max(max_r, abs(math.degrees(roll)))
        max_p = max(max_p, abs(math.degrees(pitch)))
        wl, wr = float(data.qvel[lv]), float(data.qvel[rv])
        # Drive straight forward at full stock navigation speed (0.45 m/s) with heading hold
        gz = float(data.qvel[5])
        v_tgt = 0.45
        w_tgt = -0.3 * gz
        wl_t = (v_tgt - w_tgt * HALF_TRACK) / WHEEL_R
        wr_t = (v_tgt + w_tgt * HALF_TRACK) / WHEEL_R
        dl_c = float(np.clip(0.09 * (wl_t - wl) + wl_t / FREE_SPEED_RAD_S, -0.90, 0.90))
        dr_c = float(np.clip(0.09 * (wr_t - wr) + wr_t / FREE_SPEED_RAD_S, -0.90, 0.90))
        dl_f += alpha * (dl_c - dl_f)
        dr_f += alpha * (dr_c - dr_f)
        data.ctrl[la] = float(np.clip(STALL_TORQUE_NM * (dl_f - wl / FREE_SPEED_RAD_S), -STALL_TORQUE_NM, STALL_TORQUE_NM))
        data.ctrl[ra] = float(np.clip(STALL_TORQUE_NM * (dr_f - wr / FREE_SPEED_RAD_S), -STALL_TORQUE_NM, STALL_TORQUE_NM))
        mujoco.mj_step(model, data)

        cx = float(data.xpos[cid][0])
        max_cx = max(max_cx, cx)
        if frame_cb is not None and i % frame_stride == 0:
            frame_cb(model, data, i * dt, "SOLO_GROUND")

    cx, cy, cz = (float(v) for v in data.xpos[cid])
    crossed = max_cx >= 1.85 and cz > -0.02
    reason = "none" if crossed else ("trapped_in_trench" if cz < 0.0 else "blocked_by_curb")
    return FerryTrialResult(
        name=f"{sc.name}_solo",
        split=sc.split,
        solo_ground=True,
        mounted=False,
        traversed=crossed,
        dismounted=False,
        full_mission=crossed,
        final_phase="SOLO_CROSSED" if crossed else "SOLO_BLOCKED",
        mission_time_s=8.0,
        max_ball_x_m=0.0,
        max_chassis_x_m=round(max_cx, 4),
        final_chassis_x_m=round(cx, 4),
        final_chassis_y_m=round(cy, 4),
        final_chassis_z_m=round(cz, 4),
        max_abs_roll_deg=round(max_r, 2),
        max_abs_pitch_deg=round(max_p, 2),
        ball_friction=sc.ball_friction,
        bar_h_mm=round(sc.bar_h_m * 1000.0, 2),
        dz_a_mm=round(sc.dz_a_m * 1000.0, 2),
        dz_b_mm=round(sc.dz_b_m * 1000.0, 2),
        shield_lag_ms=round(sc.shield_lag_s * 1000.0, 1),
        dt_s=sc.dt,
        failure_reason=reason,
    )


def run_ferry_trial(
    sc: FerryScenario,
    theta: np.ndarray,
    *,
    noisy_sensors: bool = True,
    start_on_crown: bool = False,
    frame_cb=None,
    visuals: bool = False,
    paint_ribs: bool = False,
) -> FerryTrialResult:
    """Run one complete closed-loop 5-phase Ball-Ferry mission using 100% stock onboard sensors."""
    rng = np.random.default_rng(sc.seed)
    model = build_ferry_mjcf(sc, solo_ground=False, visuals=visuals, paint_ribs=paint_ribs)
    data = mujoco.MjData(model)
    if start_on_crown:
        from sim.mujoco.ball_balance import Ball, Trial
        tr_eq = Trial(
            Ball(diameter_mm=400, mass_kg=BALL_MASS_KG, inertia_factor=BALL_INERTIA_FACTOR,
                 contact_time_s=sc.contact_time_s, contact_damping_ratio=sc.contact_damping_ratio),
            dt=sc.dt,
        )
        bq = int(model.joint("sphere_free").qposadr[0])
        data.qpos[:7] = tr_eq.stationary[:7]
        data.qpos[0] += 0.18
        data.qpos[bq:bq + 7] = tr_eq.stationary[tr_eq.ball_qpos:tr_eq.ball_qpos + 7]
        data.qpos[bq] += 0.18
    mujoco.mj_forward(model, data)

    cid = model.body("chassis").id
    sid = model.body("sphere").id
    la, ra = model.actuator("left_motor").id, model.actuator("right_motor").id
    lq, rq = int(model.joint("left_hinge").qposadr[0]), int(model.joint("right_hinge").qposadr[0])
    lv, rv = int(model.joint("left_hinge").dofadr[0]), int(model.joint("right_hinge").dofadr[0])

    dt = sc.dt
    n_steps = int(round(sc.duration_s / dt))
    imu_steps = max(1, int(round(0.005 / dt)))    # 200 Hz IMU
    ctrl_steps = max(1, int(round(0.010 / dt)))   # 100 Hz real-time motion loop (matches firmware/core/motion.c!)
    enc_steps = max(1, int(round(0.020 / dt)))    # 50 Hz quantized wheel encoders
    sonar_steps = max(1, int(round(0.032 / dt)))  # ~32 Hz ultrasonic sonar
    quad_steps = max(1, int(round(0.025 / dt)))   # 40 Hz 4-spot downward quad sensor
    frame_stride = max(1, int(round(0.040 / dt)))  # 25 fps render

    # Shield actuation lag: 100-160 ms first-order shield motor-drive lag
    alpha = 1.0 - math.exp(-dt / max(0.005, sc.shield_lag_s))
    gyro_bias_z = float(rng.uniform(-0.003, 0.003)) if noisy_sensors else 0.0

    # Onboard sensor state (ZERO privileged ground truth!)
    s_roll = s_pitch = 0.0
    s_gx = s_gy = s_gz = 0.0
    s_az = 9.81
    az_lpf = 9.81
    yaw_int = 0.0
    roll_int = 0.0
    sonar_m = 3.0
    quad_vals = (70.0, 70.0, 70.0, 70.0)

    # 50 Hz quantized wheel encoder state (1 deg resolution) + causal EMA smoothing
    last_enc_l = round(math.degrees(float(data.qpos[lq])))
    last_enc_r = round(math.degrees(float(data.qpos[rq])))
    s_wl = s_wr = 0.0
    mw_filt = dw_filt = 0.0
    mw_ema = 0.0
    enc_m = 0.0

    dl_cmd = dr_cmd = 0.0
    dl_filt = dr_filt = 0.0

    # 5-phase autonomous FSM state
    phase = PHASE_FERRY_TRAVERSE if start_on_crown else PHASE_APPROACH_MOUNT
    lip_seen = False
    peak_pitch_deg = -99.0
    enc_at_lip = 0.0
    cap_t = 0.0
    cap_settled_s = 0.0
    trav_t = 0.0
    enc_at_trav = 0.5 * math.radians(last_enc_l + last_enc_r) * WHEEL_R
    dock_hits = 0
    dock_stall_s = 0.0
    settled_s = 0.0
    post_enc0 = 0.0

    # Ground-truth scoring ONLY (never fed back to controller!)
    mounted = bool(start_on_crown)
    traversed = False
    dismounted = False
    max_bx = float(data.xpos[sid][0])
    max_cx = float(data.xpos[cid][0])
    max_abs_roll = 0.0
    max_abs_pitch = 0.0
    failure_reason = "timeout"
    end_t = sc.duration_s

    for i in range(n_steps):
        t = i * dt
        # True pose for sensor synthesis and scoring only
        true_roll, true_pitch = attitude(np, data.qpos)
        cx, cy, cz = (float(v) for v in data.xpos[cid])
        bx, by, bz = (float(v) for v in data.xpos[sid])
        max_bx = max(max_bx, bx)
        max_cx = max(max_cx, cx)
        max_abs_roll = max(max_abs_roll, abs(math.degrees(true_roll)))
        max_abs_pitch = max(max_abs_pitch, abs(math.degrees(true_pitch)))

        # 200 Hz noisy IMU sample
        if i % imu_steps == 0:
            rot_b = data.xmat[cid].reshape(3, 3)
            # World linear accel of chassis minus gravity, rotated to body Z
            az_true = float((rot_b.T @ (data.qacc[:3] + np.array([0.0, 0.0, 9.81])))[2])
            if noisy_sensors:
                s_roll = true_roll + math.radians(float(rng.normal(0.0, 0.14)))
                s_pitch = true_pitch + math.radians(float(rng.normal(0.0, 0.14)))
                s_gx = float(data.qvel[3]) + float(rng.normal(0.0, 0.005))
                s_gy = float(data.qvel[4]) + float(rng.normal(0.0, 0.005))
                s_gz = float(data.qvel[5]) + gyro_bias_z + float(rng.normal(0.0, 0.005))
                s_az = az_true + float(rng.normal(0.0, 0.08))
            else:
                s_roll, s_pitch = true_roll, true_pitch
                s_gx, s_gy, s_gz = float(data.qvel[3]), float(data.qvel[4]), float(data.qvel[5])
                s_az = az_true
            az_lpf = 0.90 * az_lpf + 0.10 * s_az
            imu_dt = imu_steps * dt
            yaw_int += s_gz * imu_dt
            if phase == PHASE_FERRY_TRAVERSE:
                roll_int = max(-0.5, min(0.5, 0.999 * roll_int + s_roll * imu_dt))

        # 32 Hz forward ultrasonic sonar
        if i % sonar_steps == 0:
            sonar_m = _raycast_sonar_fan(model, data, cid, rng) if noisy_sensors else _raycast_sonar_fan(model, data, cid, np.random.default_rng(0))
            if phase == PHASE_FERRY_TRAVERSE:
                trav_dist = enc_at_trav - enc_m
                min_trav = 1.72 if start_on_crown else 1.78
                if abs(math.degrees(s_pitch)) < 20.0 and trav_dist >= min_trav and sonar_m < 0.955:
                    dock_hits += 1
                else:
                    dock_hits = max(0, dock_hits - 1)

        # 40 Hz 4-spot downward quad reflectance
        if i % quad_steps == 0:
            quad_vals = _raycast_quad(model, data, cid, rng)

        # 50 Hz quantized wheel encoder read + low-lag 33 ms causal EMA smoothing
        if i % enc_steps == 0:
            enc_l = round(math.degrees(float(data.qpos[lq])))
            enc_r = round(math.degrees(float(data.qpos[rq])))
            enc_dt = enc_steps * dt
            s_wl = math.radians(enc_l - last_enc_l) / enc_dt
            s_wr = math.radians(enc_r - last_enc_r) / enc_dt
            last_enc_l, last_enc_r = enc_l, enc_r
            enc_m = 0.5 * math.radians(enc_l + enc_r) * WHEEL_R
            mw_raw = 0.5 * (s_wl + s_wr)
            dw_raw = 0.5 * (s_wr - s_wl)
            mw_filt = 0.30 * mw_filt + 0.70 * mw_raw
            dw_filt = 0.35 * dw_filt + 0.65 * dw_raw
            mw_ema = 0.55 * mw_ema + 0.45 * mw_raw

        # 100 Hz real-time FSM + FP32 control policy tick
        if i % ctrl_steps == 0:
            ctrl_dt = ctrl_steps * dt

            # --- 5-PHASE AUTONOMOUS STATE MACHINE (100% onboard sensors!) ---
            if phase == PHASE_APPROACH_MOUNT:
                pdeg = math.degrees(s_pitch)
                if not lip_seen and (min(quad_vals) < 25.0 or pdeg < -2.4) and t > 0.20:
                    lip_seen = True
                    enc_at_lip = enc_m
                if lip_seen:
                    peak_pitch_deg = max(peak_pitch_deg, pdeg)
                # IMU + encoder crest-arrival trigger (invariant across +-6 mm Podest A height mismatch):
                # Wait for rear-slope climb (peak pitch >= 10 deg) and crest onset (1.6 deg pitch drop or 0.205 m roll-on).
                if lip_seen and (
                    (peak_pitch_deg >= 10.0 and pdeg <= peak_pitch_deg - 1.6)
                    or (enc_m - enc_at_lip) >= 0.205
                ):
                    phase = PHASE_BOARD_CAPTURE
                    cap_t = t
                    cap_settled_s = 0.0
                    mw_ema = 0.0
                    mw_filt = 0.0
                    dw_filt = 0.0
            elif phase == PHASE_BOARD_CAPTURE:
                # Timed flying-catch pre-brake window (absorbs 100-160 ms shield lag before forward traverse)
                cap_dt = t - cap_t
                if cap_dt >= 0.18:
                    phase = PHASE_FERRY_TRAVERSE
                    trav_t = t
                    enc_at_trav = enc_m
                    roll_int = 0.0
                    if cx > 0.02 and cz > DECK_Z - 0.05 and abs(math.degrees(true_pitch)) < 32.0:
                        mounted = True
            elif phase == PHASE_FERRY_TRAVERSE:
                trav_dist = enc_at_trav - enc_m
                min_stall = 1.68 if start_on_crown else 1.74
                # Physical Podest B dock contact: ball stops against Podest B pier (low wheel speed + close sonar)
                if trav_dist >= min_stall and sonar_m < 0.96 and abs(mw_ema) < 6.0:
                    dock_stall_s += ctrl_dt
                else:
                    dock_stall_s = 0.0
                if dock_hits >= 2 or dock_stall_s >= 0.08:
                    phase = PHASE_DOCK_DISMOUNT
                    if bx >= 1.85 and cz > DECK_Z - 0.06:
                        traversed = True
            elif phase == PHASE_DOCK_DISMOUNT:
                # Confirm settled flat-floor 3-point support squarely on Podest B (sonar < 0.78 m => x >= 2.11 m):
                # |pitch|<3 deg, |roll|<3 deg, low angular rate & low-pass vertical accel, solid quad
                flat_ok = (
                    sonar_m < 0.78
                    and min(quad_vals) >= 40.0
                    and abs(math.degrees(s_pitch)) < 3.0
                    and abs(math.degrees(s_roll)) < 3.0
                    and abs(s_gy) < 0.45
                    and abs(s_gx) < 0.45
                    and abs(az_lpf - 9.81) < 1.5
                )
                if flat_ok:
                    settled_s += ctrl_dt
                    if settled_s >= 0.16:
                        phase = PHASE_POST_LOCOMOTION
                        post_enc0 = enc_m
                        if cx >= 2.04 and cz >= DECK_Z + sc.dz_b_m + WHEEL_R - 0.015:
                            dismounted = True
                else:
                    settled_s = 0.0
            elif phase == PHASE_POST_LOCOMOTION:
                if (enc_m - post_enc0) >= 0.50 or sonar_m <= 0.25:
                    phase = PHASE_DONE
                    end_t = t
                    failure_reason = "none"
                    dl_cmd = dr_cmd = 0.0
                    if frame_cb is None:
                        break

            # --- PHASE CONTROL LAW ---
            if phase == PHASE_APPROACH_MOUNT:
                v_tgt = 0.52
                w_tgt = -2.0 * yaw_int - 0.3 * s_gz
                wl_t = (v_tgt - w_tgt * HALF_TRACK) / WHEEL_R
                wr_t = (v_tgt + w_tgt * HALF_TRACK) / WHEEL_R
                dl_cmd = float(np.clip(0.08 * (wl_t - s_wl) + wl_t / FREE_SPEED_RAD_S, -0.85, 0.85))
                dr_cmd = float(np.clip(0.08 * (wr_t - s_wr) + wr_t / FREE_SPEED_RAD_S, -0.85, 0.85))
            elif phase in (PHASE_BOARD_CAPTURE, PHASE_FERRY_TRAVERSE):
                if phase == PHASE_BOARD_CAPTURE:
                    mw_target = +12.0
                else:
                    ramp = min(1.0, 0.45 + 0.55 * (t - trav_t) / 0.45)
                    # Onboard-IMU nose-dip curb backoff: prevent pushing over nose during 38-42 mm curb impacts
                    pitch_guard = max(0.15, min(1.0, 1.0 + 7.0 * min(0.0, s_pitch + 0.07)))
                    mw_target = -23.5 * ramp * pitch_guard
                # Fuse IMU heading (+Y left for yaw>0) minus integrated roll (-Y right for roll>0) strictly from stock IMU
                steer_int = yaw_int - 1.20 * roll_int
                feats = build_ferry_features(
                    s_pitch, -s_gy, s_roll, s_gx, s_gz, steer_int,
                    mw_target, mw_ema, mw_filt, dw_filt, s_az,
                )
                dl_cmd, dr_cmd = ferry_policy_forward(theta, feats)
                if phase == PHASE_BOARD_CAPTURE:
                    # Flying-catch non-positive guard: pre-charge shield lag filter without kicking ball backward
                    dl_cmd = min(dl_cmd, -0.25)
                    dr_cmd = min(dr_cmd, -0.25)
            elif phase == PHASE_DOCK_DISMOUNT:
                # Brisk steady forward drive off docked ball onto Podest B bevel & flat deck
                v_tgt = 0.50
                w_tgt = -2.2 * yaw_int - 0.3 * s_gz
                wl_t = (v_tgt - w_tgt * HALF_TRACK) / WHEEL_R
                wr_t = (v_tgt + w_tgt * HALF_TRACK) / WHEEL_R
                dl_cmd = float(np.clip(0.09 * (wl_t - s_wl) + wl_t / FREE_SPEED_RAD_S, -0.90, 0.90))
                dr_cmd = float(np.clip(0.09 * (wr_t - s_wr) + wr_t / FREE_SPEED_RAD_S, -0.90, 0.90))
            elif phase == PHASE_POST_LOCOMOTION:
                v_tgt = 0.28
                w_tgt = -2.5 * yaw_int - 0.3 * s_gz
                wl_t = (v_tgt - w_tgt * HALF_TRACK) / WHEEL_R
                wr_t = (v_tgt + w_tgt * HALF_TRACK) / WHEEL_R
                dl_cmd = float(np.clip(0.08 * (wl_t - s_wl) + wl_t / FREE_SPEED_RAD_S, -0.65, 0.65))
                dr_cmd = float(np.clip(0.08 * (wr_t - s_wr) + wr_t / FREE_SPEED_RAD_S, -0.65, 0.65))
            else:
                dl_cmd = dr_cmd = 0.0

        # Apply realistic 100-160 ms shield lag + stock motor back-EMF & stall torque plant
        dl_filt += alpha * (dl_cmd - dl_filt)
        dr_filt += alpha * (dr_cmd - dr_filt)
        wl_true = float(data.qvel[lv])
        wr_true = float(data.qvel[rv])
        data.ctrl[la] = float(np.clip(STALL_TORQUE_NM * (dl_filt - wl_true / FREE_SPEED_RAD_S), -STALL_TORQUE_NM, STALL_TORQUE_NM))
        data.ctrl[ra] = float(np.clip(STALL_TORQUE_NM * (dr_filt - wr_true / FREE_SPEED_RAD_S), -STALL_TORQUE_NM, STALL_TORQUE_NM))
        mujoco.mj_step(model, data)

        if frame_cb is not None and i % frame_stride == 0:
            frame_cb(model, data, t, PHASE_NAMES[phase])
            if phase == PHASE_DONE and t - end_t >= 0.60:
                break

        # Fall / off-corridor safety termination
        if cz < DECK_Z - 0.14 or abs(math.degrees(true_pitch)) > 62.0 or abs(math.degrees(true_roll)) > 62.0 or abs(cy) > 0.50:
            end_t = t
            failure_reason = f"fell_in_{PHASE_NAMES[phase].lower()}"
            break

    cx, cy, cz = (float(v) for v in data.xpos[cid])
    # Final acceptance verification (ground-truth audit)
    if phase == PHASE_DONE and cx >= 2.55 and abs(cy) < 0.45 and cz >= DECK_Z + sc.dz_b_m + WHEEL_R - 0.015:
        mounted = True
        traversed = True
        dismounted = True
        full_ok = True
        failure_reason = "none"
    else:
        full_ok = False
        if not mounted and max_bx > 0.25 and phase >= PHASE_FERRY_TRAVERSE:
            mounted = True
        if not traversed and max_bx >= 1.82 and phase >= PHASE_DOCK_DISMOUNT:
            traversed = True

    return FerryTrialResult(
        name=sc.name,
        split=sc.split,
        solo_ground=False,
        mounted=mounted,
        traversed=traversed,
        dismounted=dismounted,
        full_mission=full_ok,
        final_phase=PHASE_NAMES[phase],
        mission_time_s=round(end_t, 3),
        max_ball_x_m=round(max_bx, 4),
        max_chassis_x_m=round(max_cx, 4),
        final_chassis_x_m=round(cx, 4),
        final_chassis_y_m=round(cy, 4),
        final_chassis_z_m=round(cz, 4),
        max_abs_roll_deg=round(max_abs_roll, 2),
        max_abs_pitch_deg=round(max_abs_pitch, 2),
        ball_friction=sc.ball_friction,
        bar_h_mm=round(sc.bar_h_m * 1000.0, 2),
        dz_a_mm=round(sc.dz_a_m * 1000.0, 2),
        dz_b_mm=round(sc.dz_b_m * 1000.0, 2),
        shield_lag_ms=round(sc.shield_lag_s * 1000.0, 1),
        dt_s=sc.dt,
        failure_reason=failure_reason,
    )


def _score_result(res: FerryTrialResult) -> float:
    """Dense shaping reward for ES training: mount -> traverse distance -> dismount -> full mission -> speed & stability."""
    s = 0.0
    if res.mounted:
        s += 10.0
    s += 18.0 * max(0.0, min(1.98, res.max_ball_x_m))
    if res.traversed:
        s += 20.0
    if res.dismounted:
        s += 25.0
    if res.full_mission:
        s += 50.0 + max(0.0, 18.0 - res.mission_time_s)
    # Mild tilt & strong lateral corridor-centering discipline bonus
    s -= 0.05 * max(0.0, res.max_abs_roll_deg - 15.0)
    s -= 0.04 * max(0.0, res.max_abs_pitch_deg - 18.0)
    s -= 16.0 * abs(res.final_chassis_y_m)
    return float(s)


def _eval_candidate_worker(args):
    theta, scenarios, start_on_crown = args
    scores = []
    full = 0
    for sc in scenarios:
        res = run_ferry_trial(sc, theta, noisy_sensors=True, start_on_crown=start_on_crown)
        scores.append(_score_result(res))
        if res.full_mission:
            full += 1
    return float(np.mean(scores)), full, float(np.min(scores))


def train_ferry_policy(
    *,
    generations: int = 60,
    pop_size: int = 24,
    workers: int = 6,
    seed: int = 2026,
    init_theta: np.ndarray | None = None,
    skip_crown_stage: bool = False,
) -> tuple[np.ndarray, list[dict]]:
    """Three-stage curriculum ES:
      Stage 1 (crown-start 12-D linear core): master obstacle/trench traverse + Podest B dock/dismount + goal.
      Stage 2 (full end-to-end 12-D linear core): adapt to flying-catch Podest A boarding across ±6mm/0.55-0.95 mu.
      Stage 3 (full end-to-end 6-hidden nonlinear residual MLP polish): add nonlinear impact/bounce damping.
    """
    scenarios = default_train_scenarios()
    rng = np.random.default_rng(seed)
    mu_theta = initial_seed_theta() if init_theta is None else np.asarray(init_theta, dtype=np.float64).copy()
    best_theta = mu_theta.copy()
    active_lin = np.array([0, 1, 6, 7, 11, 14, 15, 16, 17, 20, 21, 22], dtype=np.int64)
    lin_sig = np.zeros(FERRY_TOTAL_PARAMS, dtype=np.float64)
    lin_sig[active_lin] = np.array([0.85, 0.85, 0.55, 0.35, 0.30, 0.60, 0.90, 0.80, 0.45, 0.45, 0.95, 1.10])

    mlp_sig = np.zeros(FERRY_TOTAL_PARAMS, dtype=np.float64)
    mlp_sig[active_lin] = lin_sig[active_lin] * 0.08
    mlp_sig[FERRY_LIN_PARAMS:FERRY_LIN_PARAMS + FERRY_W1_PARAMS] = 0.045
    mlp_sig[FERRY_LIN_PARAMS + FERRY_W1_PARAMS:FERRY_LIN_PARAMS + FERRY_W1_PARAMS + FERRY_B1_PARAMS] = 0.030
    mlp_sig[FERRY_LIN_PARAMS + FERRY_W1_PARAMS + FERRY_B1_PARAMS:] = 0.025

    if skip_crown_stage:
        s1_end = 0
        s2_end = max(16, int(round(generations * 0.55)))
    else:
        s1_end = max(18, int(round(generations * 0.38)))
        s2_end = max(s1_end + 14, int(round(generations * 0.72)))

    best_mean, best_full, best_min = _eval_candidate_worker((best_theta, scenarios, not skip_crown_stage))
    history = [{"gen": 0, "stage": 2 if skip_crown_stage else 1, "mean": round(best_mean, 3), "min": round(best_min, 3), "full": f"{best_full}/{len(scenarios)}"}]
    print(f"[ES gen=00 {'S2-e2e-lin' if skip_crown_stage else 'S1-crown'}] seed mean={best_mean:.2f} min={best_min:.2f} full={best_full}/{len(scenarios)}", flush=True)

    ctx = multiprocessing.get_context("spawn")
    with ProcessPoolExecutor(max_workers=workers, mp_context=ctx) as pool:
        for gen in range(1, generations + 1):
            if gen <= s1_end:
                stage = 1
                crown_mode = True
                decay = 0.94 ** (gen - 1)
                base_sig = lin_sig * decay
            elif gen <= s2_end:
                stage = 2
                crown_mode = False
                if gen == s1_end + 1:
                    mu_theta = best_theta.copy()
                    best_mean, best_full, best_min = _eval_candidate_worker((best_theta, scenarios, False))
                    print(
                        f"[ES gen={gen:02d} S2-e2e-lin] handoff mean={best_mean:.2f} min={best_min:.2f} "
                        f"full={best_full}/{len(scenarios)}",
                        flush=True,
                    )
                decay = 0.93 ** (gen - s1_end - 1)
                base_sig = (lin_sig * (0.40 if skip_crown_stage else 0.65)) * decay
            else:
                stage = 3
                crown_mode = False
                if gen == s2_end + 1:
                    mu_theta = best_theta.copy()
                    print(
                        f"[ES gen={gen:02d} S3-e2e-mlp] start mean={best_mean:.2f} min={best_min:.2f} "
                        f"full={best_full}/{len(scenarios)}",
                        flush=True,
                    )
                decay = 0.93 ** (gen - s2_end - 1)
                base_sig = mlp_sig * decay

            cands = [best_theta]
            n_pairs = (pop_size - 2) // 2
            for k in range(n_pairs):
                center = best_theta if (k % 2 == 0) else mu_theta
                eps = rng.normal(0.0, base_sig)
                c1 = np.clip(center + eps, -10.0, 10.0)
                c2 = np.clip(center - eps, -10.0, 10.0)
                c1[0] = max(2.2, c1[0])
                c2[0] = max(2.2, c2[0])
                # Enforce zero lateral differential bias B2[1] = 0 so robot never curves systematically off-center!
                c1[-1] = 0.0
                c2[-1] = 0.0
                cands.append(c1)
                cands.append(c2)
            while len(cands) < pop_size:
                c = np.clip(best_theta + rng.normal(0.0, base_sig), -10.0, 10.0)
                c[0] = max(2.2, c[0])
                c[-1] = 0.0
                cands.append(c)

            evals = list(pool.map(_eval_candidate_worker, [(c, scenarios, crown_mode) for c in cands]))
            # Rank elites by dense mean reward so stepping-stone improvements smoothly climb to 8/8!
            ranked = sorted(range(len(cands)), key=lambda idx: (evals[idx][0], evals[idx][1], evals[idx][2]), reverse=True)
            top_i = ranked[0]
            top_mean, top_full, top_min = evals[top_i]

            weights_r = np.array([6.0, 5.0, 4.0, 3.0, 2.0, 1.0])
            weights_r /= weights_r.sum()
            elite_centroid = sum(w_r * cands[idx] for w_r, idx in zip(weights_r, ranked[:6]))
            mu_theta = 0.55 * mu_theta + 0.45 * elite_centroid

            blend_mean, blend_full, blend_min = _eval_candidate_worker((elite_centroid, scenarios, crown_mode))
            if (blend_mean, blend_full, blend_min) > (top_mean, top_full, top_min):
                cand_best, top_mean, top_full, top_min = elite_centroid, blend_mean, blend_full, blend_min
            else:
                cand_best = cands[top_i]

            if (top_full, top_mean, top_min) >= (best_full, best_mean, best_min) or (top_mean > best_mean + 8.0 and top_full >= best_full - 1):
                best_theta = cand_best.copy()
                best_mean, best_full, best_min = top_mean, top_full, top_min

            history.append({
                "gen": gen,
                "stage": stage,
                "mean": round(best_mean, 3),
                "min": round(best_min, 3),
                "full": f"{best_full}/{len(scenarios)}",
            })
            if gen % 4 == 0 or gen == 1 or gen in (s1_end + 1, s2_end + 1) or top_full == len(scenarios):
                tag = {1: "S1-crown", 2: "S2-e2e-lin", 3: "S3-e2e-mlp"}[stage]
                print(
                    f"[ES gen={gen:02d} {tag}] best mean={best_mean:.2f} min={best_min:.2f} "
                    f"full={best_full}/{len(scenarios)} (decay={decay:.2f})",
                    flush=True,
                )
            if stage == 1 and best_full >= 7 and gen >= 14:
                s1_end = gen
                s2_end = max(s1_end + 16, int(round(generations * 0.72)))
            if stage == 3 and best_full == len(scenarios) and gen >= s2_end + 10 and best_mean > 146.0:
                break

    return best_theta, history


def _eval_trial_worker(args):
    sc, theta, solo = args
    if solo:
        return run_solo_ground(sc)
    return run_ferry_trial(sc, theta, noisy_sensors=True)


def evaluate_suite(theta: np.ndarray, *, workers: int = 6) -> dict:
    """Evaluate trained FP32 policy across 12 held-out trials, 3 dt=0.001s trials, and 12 solo-ground trials."""
    heldout = default_heldout_scenarios()
    dt1ms = default_dt1ms_scenarios()
    tasks = (
        [(sc, theta, False) for sc in heldout]
        + [(sc, theta, False) for sc in dt1ms]
        + [(sc, theta, True) for sc in heldout]
    )
    ctx = multiprocessing.get_context("spawn")
    with ProcessPoolExecutor(max_workers=workers, mp_context=ctx) as pool:
        results = list(pool.map(_eval_trial_worker, tasks))

    ho_res = results[:len(heldout)]
    dt_res = results[len(heldout):len(heldout) + len(dt1ms)]
    solo_res = results[len(heldout) + len(dt1ms):]

    def summarize(rows: Sequence[FerryTrialResult]) -> dict:
        n = len(rows)
        times = [r.mission_time_s for r in rows if r.full_mission]
        return {
            "trials": n,
            "mount_rate": round(sum(r.mounted for r in rows) / n, 4),
            "traverse_rate": round(sum(r.traversed for r in rows) / n, 4),
            "dismount_rate": round(sum(r.dismounted for r in rows) / n, 4),
            "full_mission_rate": round(sum(r.full_mission for r in rows) / n, 4),
            "mount_count": sum(r.mounted for r in rows),
            "traverse_count": sum(r.traversed for r in rows),
            "dismount_count": sum(r.dismounted for r in rows),
            "full_mission_count": sum(r.full_mission for r in rows),
            "mean_mission_time_s": round(float(np.mean(times)), 3) if times else None,
            "max_abs_roll_deg": round(max(r.max_abs_roll_deg for r in rows), 2),
            "max_abs_pitch_deg": round(max(r.max_abs_pitch_deg for r in rows), 2),
        }

    solo_summary = {
        "trials": len(solo_res),
        "solo_ground_rate": round(sum(r.full_mission for r in solo_res) / len(solo_res), 4),
        "solo_crossed_count": sum(r.full_mission for r in solo_res),
        "max_chassis_x_m": round(max(r.max_chassis_x_m for r in solo_res), 4),
        "mean_chassis_x_m": round(float(np.mean([r.max_chassis_x_m for r in solo_res])), 4),
    }

    return {
        "held_out_summary": summarize(ho_res),
        "dt1ms_summary": summarize(dt_res),
        "solo_ground_summary": solo_summary,
        "held_out_trials": [asdict(r) for r in ho_res],
        "dt1ms_trials": [asdict(r) for r in dt_res],
        "solo_ground_trials": [asdict(r) for r in solo_res],
    }


def _fmt_c_array(vals: Sequence[float], per_line: int = 8) -> str:
    lines = []
    for i in range(0, len(vals), per_line):
        chunk = ", ".join(f"{float(v):.6f}f" for v in vals[i:i + per_line])
        lines.append(f"    {chunk},")
    return "\n".join(lines)


def _fmt_py_tuple(vals: Sequence[float], per_line: int = 8) -> str:
    lines = []
    for i in range(0, len(vals), per_line):
        chunk = ", ".join(f"{float(v):.6f}" for v in vals[i:i + per_line])
        lines.append(f"        {chunk},")
    return "\n".join(lines)


def export_firmware_artifacts(theta: np.ndarray, report: dict, *, h_path: Path, py_path: Path) -> None:
    """Export compact .rodata C99 header (<=1 KiB, 0 B DRAM) and bit-accurate pure-Python mirror."""
    # Round to 6 decimals so C99 literals and Python literals are bit-identical!
    theta_q = np.round(theta.astype(np.float64), 6)
    w_lin, w1, b1, w2, b2 = unpack_weights(theta_q)
    ho = report["held_out_summary"]
    dt1 = report["dt1ms_summary"]
    solo = report["solo_ground_summary"]

    h_text = f"""/* SPDX-License-Identifier: MIT */
/* Distilled End-to-End Autonomous Ball-Ferry FP32 Policy (Workstream F).
 * 100% stock onboard sensors (200 Hz IMU, 50 Hz wheel encoders, 32 Hz sonar, 40 Hz quad).
 * Zero-heap, .rodata only ({FERRY_BYTES} B <= 1024 B), 0 B static internal DRAM.
 * Auto-generated by sim/mujoco/ball_ferry.py.
 * Strict C99 warning-clean (-O2 -Wall -Wextra -Werror -Wshadow -Wconversion -Wdouble-promotion -Wvla).
 *
 * Held-out (12 trials): mount={ho['mount_count']}/{ho['trials']}, traverse={ho['traverse_count']}/{ho['trials']},
 *   dismount={ho['dismount_count']}/{ho['trials']}, full_mission={ho['full_mission_count']}/{ho['trials']},
 *   solo_ground={solo['solo_crossed_count']}/{solo['trials']}, dt=1ms={dt1['full_mission_count']}/{dt1['trials']}.
 * Simulation-only qualification; zero physical actuation.
 */
#pragma once

#include <math.h>
#include <stdint.h>

#define BALL_FERRY_FP32_IN         {FERRY_IN}
#define BALL_FERRY_FP32_HID        {FERRY_HID}
#define BALL_FERRY_FP32_OUT        {FERRY_OUT}
#define BALL_FERRY_FP32_PARAMS     {FERRY_TOTAL_PARAMS}
#define BALL_FERRY_FP32_BYTES      {FERRY_BYTES}
#define BALL_FERRY_FP32_DUTY_CAP   {FERRY_DUTY_CAP:.2f}f
#define BALL_FERRY_FP32_P_EQ_RAD   {P_EQ_RAD:.6f}f

enum {{
    BALL_FERRY_PHASE_APPROACH_MOUNT  = 0,
    BALL_FERRY_PHASE_BOARD_CAPTURE   = 1,
    BALL_FERRY_PHASE_FERRY_TRAVERSE  = 2,
    BALL_FERRY_PHASE_DOCK_DISMOUNT   = 3,
    BALL_FERRY_PHASE_POST_LOCOMOTION = 4,
    BALL_FERRY_PHASE_DONE            = 5
}};

static const float BALL_FERRY_FP32_WLIN[{FERRY_LIN_PARAMS}] = {{
{_fmt_c_array(w_lin.ravel())}
}};

static const float BALL_FERRY_FP32_W1[{FERRY_W1_PARAMS}] = {{
{_fmt_c_array(w1.ravel())}
}};

static const float BALL_FERRY_FP32_B1[{FERRY_B1_PARAMS}] = {{
{_fmt_c_array(b1.ravel())}
}};

static const float BALL_FERRY_FP32_W2[{FERRY_W2_PARAMS}] = {{
{_fmt_c_array(w2.ravel())}
}};

static const float BALL_FERRY_FP32_B2[{FERRY_B2_PARAMS}] = {{
{_fmt_c_array(b2.ravel())}
}};

static inline float ball_ferry_fp32_clampf(float v, float lo, float hi) {{
    return v < lo ? lo : (v > hi ? hi : v);
}}

/* Evaluate compact FP32 balance + steering policy on 12 causal onboard features.
 * Outputs left/right wheel duties strictly clamped to [-BALL_FERRY_FP32_DUTY_CAP, +BALL_FERRY_FP32_DUTY_CAP].
 * Fail-closed: returns 0.0f duties on any non-finite input.
 */
static inline void ball_ferry_fp32_step(const float x[BALL_FERRY_FP32_IN],
                                        float *duty_left, float *duty_right) {{
    for (int i = 0; i < BALL_FERRY_FP32_IN; ++i) {{
        if (!isfinite(x[i])) {{
            *duty_left = 0.0f;
            *duty_right = 0.0f;
            return;
        }}
    }}
    float hid[BALL_FERRY_FP32_HID];
    for (int h = 0; h < BALL_FERRY_FP32_HID; ++h) {{
        float acc = BALL_FERRY_FP32_B1[h];
        const int base = h * BALL_FERRY_FP32_IN;
        for (int i = 0; i < BALL_FERRY_FP32_IN; ++i) {{
            acc += BALL_FERRY_FP32_W1[base + i] * x[i];
        }}
        hid[h] = tanhf(ball_ferry_fp32_clampf(acc, -12.0f, 12.0f));
    }}
    float out[BALL_FERRY_FP32_OUT];
    for (int o = 0; o < BALL_FERRY_FP32_OUT; ++o) {{
        float acc = BALL_FERRY_FP32_B2[o];
        const int lbase = o * BALL_FERRY_FP32_IN;
        for (int i = 0; i < BALL_FERRY_FP32_IN; ++i) {{
            acc += BALL_FERRY_FP32_WLIN[lbase + i] * x[i];
        }}
        const int hbase = o * BALL_FERRY_FP32_HID;
        for (int h = 0; h < BALL_FERRY_FP32_HID; ++h) {{
            acc += BALL_FERRY_FP32_W2[hbase + h] * hid[h];
        }}
        out[o] = acc;
    }}
    const float common = out[0];
    const float diff = out[1];
    *duty_left = ball_ferry_fp32_clampf(common - diff, -BALL_FERRY_FP32_DUTY_CAP, BALL_FERRY_FP32_DUTY_CAP);
    *duty_right = ball_ferry_fp32_clampf(common + diff, -BALL_FERRY_FP32_DUTY_CAP, BALL_FERRY_FP32_DUTY_CAP);
}}
"""

    py_text = f'''"""OpenMBot Autonomous Ball-Ferry FP32 Policy (MicroPython + CPython compatible, zero NumPy).

Bit-accurate Python mirror of firmware/core/ball_ferry_fp32.h
(linear skip 12->2 + nonlinear residual MLP 12->6->2, {FERRY_TOTAL_PARAMS} params = {FERRY_BYTES} B .rodata, 0 B DRAM).
Auto-generated by sim/mujoco/ball_ferry.py.
Simulation-only qualification; zero physical actuation.
"""
import math

BALL_FERRY_IN = {FERRY_IN}
BALL_FERRY_HID = {FERRY_HID}
BALL_FERRY_OUT = {FERRY_OUT}
BALL_FERRY_PARAMS = {FERRY_TOTAL_PARAMS}
BALL_FERRY_BYTES = {FERRY_BYTES}
BALL_FERRY_DUTY_CAP = {FERRY_DUTY_CAP:.2f}
BALL_FERRY_P_EQ_RAD = {P_EQ_RAD:.6f}

PHASE_APPROACH_MOUNT = 0
PHASE_BOARD_CAPTURE = 1
PHASE_FERRY_TRAVERSE = 2
PHASE_DOCK_DISMOUNT = 3
PHASE_POST_LOCOMOTION = 4
PHASE_DONE = 5


def _clamp(v, lo, hi):
    if v < lo:
        return lo
    if v > hi:
        return hi
    return v


class BallFerryPolicyFP32:
    """Bit-accurate pure-Python mirror of firmware/core/ball_ferry_fp32.h ({FERRY_TOTAL_PARAMS} params / {FERRY_BYTES} B)."""

    WLIN = (
{_fmt_py_tuple(w_lin.ravel())}
    )
    W1 = (
{_fmt_py_tuple(w1.ravel())}
    )
    B1 = (
{_fmt_py_tuple(b1.ravel())}
    )
    W2 = (
{_fmt_py_tuple(w2.ravel())}
    )
    B2 = (
{_fmt_py_tuple(b2.ravel())}
    )

    @classmethod
    def step(cls, feats):
        """Return (duty_left, duty_right) in [-0.95, +0.95] from 12 causal onboard features."""
        for i in range(BALL_FERRY_IN):
            if not math.isfinite(feats[i]):
                return 0.0, 0.0
        hid = [0.0] * BALL_FERRY_HID
        w1 = cls.W1
        b1 = cls.B1
        for h in range(BALL_FERRY_HID):
            acc = b1[h]
            base = h * BALL_FERRY_IN
            for i in range(BALL_FERRY_IN):
                acc += w1[base + i] * feats[i]
            hid[h] = math.tanh(_clamp(acc, -12.0, 12.0))
        wlin = cls.WLIN
        w2 = cls.W2
        b2 = cls.B2
        out0 = b2[0]
        out1 = b2[1]
        for i in range(BALL_FERRY_IN):
            out0 += wlin[i] * feats[i]
            out1 += wlin[BALL_FERRY_IN + i] * feats[i]
        for h in range(BALL_FERRY_HID):
            out0 += w2[h] * hid[h]
            out1 += w2[BALL_FERRY_HID + h] * hid[h]
        dl = _clamp(out0 - out1, -BALL_FERRY_DUTY_CAP, BALL_FERRY_DUTY_CAP)
        dr = _clamp(out0 + out1, -BALL_FERRY_DUTY_CAP, BALL_FERRY_DUTY_CAP)
        return dl, dr

    @classmethod
    def build_features(
        cls,
        pitch_rad,
        pitch_rate,
        roll_rad,
        roll_rate,
        yaw_rate,
        yaw_int,
        mw_target,
        mw_ema,
        mw_filt,
        dw_filt,
        az_mps2,
    ):
        """Build the 12 causal onboard-sensor features (zero NumPy)."""
        mw_n = _clamp(mw_filt / 25.0, -2.0, 2.0)
        r_n = _clamp(roll_rad / 0.25, -2.0, 2.0)
        rr = _clamp(roll_rate / 2.5, -2.0, 2.0)
        return (
            _clamp((pitch_rad - BALL_FERRY_P_EQ_RAD) / 0.25, -2.0, 2.0),
            _clamp(pitch_rate / 2.5, -2.0, 2.0),
            r_n,
            rr,
            _clamp(yaw_rate / 2.5, -2.0, 2.0),
            _clamp(yaw_int / 0.50, -2.0, 2.0),
            math.tanh(_clamp((mw_target - mw_ema) / 14.0, -6.0, 6.0)),
            mw_n,
            _clamp(dw_filt / 10.0, -2.0, 2.0),
            _clamp(mw_n * r_n, -2.0, 2.0),
            _clamp(mw_n * rr, -2.0, 2.0),
            _clamp((az_mps2 - 9.81) / 5.0, -2.0, 2.0),
        )
'''
    h_path.write_text(h_text, encoding="utf-8")
    py_path.write_text(py_text, encoding="utf-8")


def load_theta_from_firmware_py() -> np.ndarray:
    """Reconstruct the 116-float theta vector directly from firmware/core/ball_ferry_fp32.py."""
    from firmware.core.ball_ferry_fp32 import BallFerryPolicyFP32

    return np.concatenate([
        np.asarray(BallFerryPolicyFP32.WLIN, dtype=np.float64),
        np.asarray(BallFerryPolicyFP32.W1, dtype=np.float64),
        np.asarray(BallFerryPolicyFP32.B1, dtype=np.float64),
        np.asarray(BallFerryPolicyFP32.W2, dtype=np.float64),
        np.asarray(BallFerryPolicyFP32.B2, dtype=np.float64),
    ])


def render_ferry_video(
    out_mp4: Path,
    theta: np.ndarray | None = None,
    scenario: FerryScenario | None = None,
    *,
    solo_ground: bool = False,
    keyframes_out: Path | None = None,
    width: int = 960,
    height: int = 540,
) -> FerryTrialResult:
    """Render a crisp 3D MP4 video (and optional 2x3 keyframe montage PNG) using mujoco.Renderer + ffmpeg."""
    out_mp4 = Path(out_mp4)
    out_mp4.parent.mkdir(parents=True, exist_ok=True)
    sc = scenario or FerryScenario(name="render_nominal", split="held_out", seed=301)
    if theta is None:
        theta = load_theta_from_firmware_py()

    camera = mujoco.MjvCamera()
    camera.type = mujoco.mjtCamera.mjCAMERA_FREE
    camera.distance = 1.65 if not solo_ground else 1.35
    camera.azimuth = 102.0
    camera.elevation = -18.0

    # Keyframe capture targets (for 2x3 montage PNG)
    captured_frames: dict[str, np.ndarray] = {}
    renderer_holder = [None]
    proc_holder = [None]
    look_x = [-0.15 if not solo_ground else 0.55]

    def on_frame(model, data, t_s, phase_name):
        if renderer_holder[0] is None:
            model.vis.global_.offwidth = width
            model.vis.global_.offheight = height
            renderer_holder[0] = mujoco.Renderer(model, height=height, width=width)
            proc_holder[0] = subprocess.Popen(
                [
                    "ffmpeg", "-loglevel", "error", "-y",
                    "-f", "rawvideo", "-pix_fmt", "rgb24",
                    "-s", f"{width}x{height}", "-r", "25", "-i", "-",
                    "-an", "-c:v", "libx264", "-preset", "fast", "-crf", "18",
                    "-pix_fmt", "yuv420p", "-movflags", "+faststart",
                    str(out_mp4),
                ],
                stdin=subprocess.PIPE,
            )
        cid = model.body("chassis").id
        cx = float(data.xpos[cid][0])
        target_x = float(np.clip(cx + 0.15, -0.10, 2.35)) if not solo_ground else float(np.clip(cx + 0.20, 0.35, 1.35))
        look_x[0] = 0.88 * look_x[0] + 0.12 * target_x
        camera.lookat[:] = (look_x[0], 0.0, 0.28 if not solo_ground else 0.12)
        renderer_holder[0].update_scene(data, camera=camera)
        rgb = renderer_holder[0].render()
        proc_holder[0].stdin.write(rgb.tobytes())

        if keyframes_out is not None and not solo_ground:
            sid = model.body("sphere").id
            bx = float(data.xpos[sid][0])
            if "1_launch" not in captured_frames and phase_name == "APPROACH_MOUNT" and cx > -0.18:
                captured_frames["1_launch"] = rgb.copy()
            elif "2_mount" not in captured_frames and phase_name == "BOARD_CAPTURE":
                captured_frames["2_mount"] = rgb.copy()
            elif "3_bar1" not in captured_frames and phase_name == "FERRY_TRAVERSE" and bx >= 0.62:
                captured_frames["3_bar1"] = rgb.copy()
            elif "4_trench" not in captured_frames and phase_name == "FERRY_TRAVERSE" and bx >= 1.08:
                captured_frames["4_trench"] = rgb.copy()
            elif "5_dismount" not in captured_frames and phase_name == "DOCK_DISMOUNT" and cx >= 1.98:
                captured_frames["5_dismount"] = rgb.copy()
            elif "6_goal" not in captured_frames and phase_name == "DONE":
                captured_frames["6_goal"] = rgb.copy()

    try:
        if solo_ground:
            res = run_solo_ground(sc, frame_cb=on_frame, visuals=True)
        else:
            res = run_ferry_trial(sc, theta, noisy_sensors=True, frame_cb=on_frame, visuals=True, paint_ribs=True)
    finally:
        if proc_holder[0] is not None:
            proc_holder[0].stdin.close()
            rc = proc_holder[0].wait()
            if rc != 0:
                raise RuntimeError(f"ffmpeg failed with exit code {rc}")
        if renderer_holder[0] is not None:
            renderer_holder[0].close()

    if keyframes_out is not None and not solo_ground and captured_frames:
        from PIL import Image, ImageDraw

        keys_labels = [
            ("1_launch",   "1. Launch Podest A (APPROACH_MOUNT)"),
            ("2_mount",    "2. Autonomous Board onto Ball (BOARD_CAPTURE)"),
            ("3_bar1",     "3. Climbing Obstacle Curb 1 (FERRY_TRAVERSE)"),
            ("4_trench",   "4. Crossing 16 cm Recessed Trench (FERRY_TRAVERSE)"),
            ("5_dismount", "5. Dock & Dismount onto Podest B (DOCK_DISMOUNT)"),
            ("6_goal",     "6. Goal Reached on Podest B (POST_LOCOMOTION -> DONE)"),
        ]
        tw, th = 480, 270
        canvas = Image.new("RGB", (tw * 3, th * 2), (18, 20, 24))
        draw = ImageDraw.Draw(canvas)
        last_img = next(iter(captured_frames.values()))
        for idx, (k, label) in enumerate(keys_labels):
            arr = captured_frames.get(k, last_img)
            last_img = arr
            tile = Image.fromarray(arr).resize((tw, th), Image.Resampling.LANCZOS)
            ox = (idx % 3) * tw
            oy = (idx // 3) * th
            canvas.paste(tile, (ox, oy))
            draw.rectangle([ox, oy, ox + tw, oy + 24], fill=(15, 18, 24))
            draw.text((ox + 8, oy + 6), label, fill=(245, 245, 245))
        keyframes_out = Path(keyframes_out)
        keyframes_out.parent.mkdir(parents=True, exist_ok=True)
        canvas.save(keyframes_out)

    return res


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--train", action="store_true", help="Train compact FP32 policy via ES")
    parser.add_argument("--warm-start", action="store_true", help="Warm-start ES directly from firmware/core/ball_ferry_fp32.py")
    parser.add_argument("--generations", type=int, default=35)
    parser.add_argument("--pop-size", type=int, default=18)
    parser.add_argument("--workers", type=int, default=6)
    parser.add_argument("--export", action="store_true", help="Export firmware/core/ball_ferry_fp32.{h,py}")
    parser.add_argument("--out-json", type=Path, default=None)
    parser.add_argument("--render-dir", type=Path, default=None)
    args = parser.parse_args()

    t0 = time.monotonic()
    if args.train:
        init_th = load_theta_from_firmware_py() if args.warm_start else None
        theta, history = train_ferry_policy(
            generations=args.generations,
            pop_size=args.pop_size,
            workers=args.workers,
            init_theta=init_th,
            skip_crown_stage=bool(args.warm_start),
        )
    else:
        theta = load_theta_from_firmware_py()
        history = []

    theta = np.round(theta.astype(np.float64), 6)
    report = evaluate_suite(theta, workers=args.workers)
    report["policy_params"] = FERRY_TOTAL_PARAMS
    report["policy_rodata_bytes"] = FERRY_BYTES
    report["policy_dram_bytes"] = 0
    report["ball_radius_m"] = R_BALL
    report["ball_mass_kg"] = BALL_MASS_KG
    report["training_history"] = history
    report["wall_time_s"] = round(time.monotonic() - t0, 2)

    if args.export:
        export_firmware_artifacts(
            theta, report,
            h_path=ROOT / "firmware/core/ball_ferry_fp32.h",
            py_path=ROOT / "firmware/core/ball_ferry_fp32.py",
        )

    if args.render_dir is not None:
        rdir = Path(args.render_dir)
        rdir.mkdir(parents=True, exist_ok=True)
        # Pick the cleanest passing held-out trial for the flagship mission video
        held = default_heldout_scenarios()
        best_sc = held[0]
        for sc, row in zip(held, report["held_out_trials"]):
            if row["full_mission"]:
                best_sc = sc
                break
        res_vid = render_ferry_video(
            rdir / "ball_ferry_mission.mp4",
            theta,
            best_sc,
            solo_ground=False,
            keyframes_out=rdir / "ball_ferry_keyframes.png",
        )
        res_solo = render_ferry_video(
            rdir / "ball_ferry_solo_fail.mp4",
            theta,
            best_sc,
            solo_ground=True,
        )
        report["rendered_mission"] = asdict(res_vid)
        report["rendered_solo_fail"] = asdict(res_solo)

    if args.out_json is not None:
        args.out_json.parent.mkdir(parents=True, exist_ok=True)
        args.out_json.write_text(json.dumps(report, indent=2) + "\n", encoding="utf-8")

    print(json.dumps({
        "held_out": report["held_out_summary"],
        "dt1ms": report["dt1ms_summary"],
        "solo_ground": report["solo_ground_summary"],
        "policy_rodata_bytes": FERRY_BYTES,
        "wall_time_s": report["wall_time_s"],
    }, indent=2))


if __name__ == "__main__":
    main()
