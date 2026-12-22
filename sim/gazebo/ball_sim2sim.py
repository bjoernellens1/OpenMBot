"""Zero-Shot MuJoCo -> Gazebo Harmonic/DART Ball Balancing, Steering & Wheelie Sim2Sim Validation.

Evaluates frozen MuJoCo-distilled FP32 policies (ZERO retraining, ZERO Gazebo-specific weight
tuning!) inside the independent `localhost/openmbot-gazebo:motor` container (Gazebo Sim 8 /
DART rigid+compliant contact solver + C++ `motor.cc` 5 ms wheel PID + 20 ms latch / 150 ms
expiry + Gazebo 200 Hz IMU & 50 Hz wheel encoders):

  Part 1 -- Gazebo DART Ball Arena (`ball_world.sdf`):
    - Exact `openmbot` model from `sim/gazebo/generate.py` placed atop a freely rolling
      thin-shell compliant sphere (R = 0.125 m, m = 0.24 kg, I = 2/3 m R^2 = 0.0025 kg m^2,
      DART compliant kp/kd contact, mu = 0.85 rubber-PVC friction).
    - Includes flat floor + a 14 mm floor obstacle bar + a 5 deg tilted ramp section.
    - Runs 4 zero-shot scenarios comparing:
        * uncontrolled (0 command)
        * classical balance/steer (BS1)
        * frozen MuJoCo `BallSteerTier1Fusion` (`firmware/core/ball_steer_fp32.py`, 920 B)
      using strictly causal Gazebo 200 Hz IMU + 50 Hz wheel encoders + causal IMU crown proxy:
        1. `gz_ball_hold`
        2. `gz_ball_straight_steer`
        3. `gz_ball_curved_steer`
        4. `gz_ball_terrain_5deg_bar`

  Part 2 -- Gazebo DART Stock Wheelie & 15 mm Curb-Hop (`wheelie_world.sdf`):
    - Runs frozen MuJoCo `WheelieStateTracker` (`firmware/core/wheelie_fp32.py`,
      `WHEELIE_MODE_STOCK`, 216 B) zero-shot on Gazebo DART `office` floor (`mu = 0.80`):
        1. `gz_stock_dynamic_wheelie` (open_loop vs frozen wheelie_fp32)
        2. `gz_stock_curb_hop_15mm`   (open_loop vs frozen wheelie_fp32 over solid 15 mm bar)

Runs Part 1 & Part 2 containers in parallel with isolated `GZ_PARTITION` & `ROS_DOMAIN_ID`.
Simulation-only cross-validation; zero physical actuation.
"""
from __future__ import annotations

import argparse
from concurrent.futures import ThreadPoolExecutor
import json
import math
import os
from pathlib import Path
import subprocess
import threading
import time
import xml.etree.ElementTree as ET

import numpy as np

from firmware.core.ball_steer_fp32 import (
    BALL_STEER_DUTY_CAP,
    BallSteerTier1Fusion,
)
from firmware.core.wheelie_fp32 import (
    WHEELIE_MODE_STOCK,
    WheelieStateTracker,
)
from openmbot.model import mbot2_spec as spec
from openmbot.model.ball_caster_physics import (
    BALL_CASTER_CENTER_M,
    BALL_CASTER_RADIUS_M,
    ball_caster_assembled,
    normalize_caster_profile,
)
from openmbot.model.mass_properties import ASSEMBLED
from sim.gazebo import generate

ROOT = Path(__file__).resolve().parents[2]
IMAGE = "localhost/openmbot-gazebo:motor"
WORLD = "/world/bench"
ROBOT = "/openmbot"
SIDES = ("left", "right")
JOINTS = tuple(f"{side}_wheel_joint" for side in SIDES)

# Thin-shell compliant inflatable ball physical constants
BALL_RADIUS_M = 0.125
BALL_MASS_KG = 0.24
BALL_KP = 2400.0
BALL_KD = 28.0
BALL_MU = 0.85

# Arena terrain lane (y = -1.80 m) features: 14 mm obstacle bar + 5 deg tilted ramp
TERRAIN_LANE_Y_M = -1.80
TERRAIN_BAR_X_M = 0.32
TERRAIN_BAR_H_M = 0.014
TERRAIN_RAMP_START_X_M = 0.58
TERRAIN_RAMP_LEN_M = 1.20
TERRAIN_RAMP_ANGLE_DEG = 5.0

# Wheelie 15 mm curb-hop bar location
CURB_HOP_BAR_X_M = 0.38
CURB_HOP_BAR_H_M = 0.015

# Physical duty-to-rad/s unit conversions (zero tuning: direct motor constants)
# Ball: MotorPlant.low_duty_rpm mean = (216.01 + 224.21) / 2 = 220.11 RPM/duty
BALL_DUTY_TO_RAD_S = 220.11 * math.tau / 60.0
# Wheelie: motor.cc kSpeedLimit = 250 RPM = 26.1799 rad/s (gives 0.0055 * 26.18 = 0.144 Nm stall)
WHEELIE_DUTY_TO_RAD_S = 250.0 * math.tau / 60.0

BALL_SCENARIOS = (
    "gz_ball_hold",
    "gz_ball_straight_steer",
    "gz_ball_curved_steer",
    "gz_ball_terrain_5deg_bar",
)
BALL_CONTROLLERS = ("uncontrolled", "classical", "ball_steer_fp32")

WHEELIE_SCENARIOS = (
    "gz_stock_dynamic_wheelie",
    "gz_stock_curb_hop_15mm",
)
WHEELIE_CONTROLLERS = ("open_loop", "wheelie_fp32")


def _clamp(v: float, lo: float, hi: float) -> float:
    return lo if v < lo else (hi if v > hi else v)


def _wrap(a: float) -> float:
    return math.atan2(math.sin(a), math.cos(a))


def thin_shell_inertia(mass_kg: float = BALL_MASS_KG, radius_m: float = BALL_RADIUS_M) -> float:
    """Thin-shell spherical moment of inertia I = (2/3) * m * R^2."""
    if not (math.isfinite(mass_kg) and math.isfinite(radius_m) and mass_kg > 0.0 and radius_m > 0.0):
        raise ValueError("mass_kg and radius_m must be finite and positive")
    return (2.0 / 3.0) * mass_kg * (radius_m ** 2)


def compute_ball_crown_pose(
    ball_radius: float = BALL_RADIUS_M,
    ball_xy: tuple[float, float] = (0.0, 0.0),
    z_clearance: float = 0.0004,
    caster_profile: str = "stock",
) -> dict:
    """Exact analytical static crown contact pose for `openmbot` atop a sphere of radius R.

    Computes sphere center `(cx, 0, cz)` in `base_link` tangent simultaneously to both cylinder
    tires (inner face at `y = HALF_TRACK_M - WHEEL_WIDTH_M / 2`, radius `WHEEL_RADIUS_M`) and
    the front spherical caster (stock or `pom25_ball`), then rotates `base_link` about Y so the
    assembled robot CoM sits vertically above the sphere center.
    """
    rw = spec.WHEEL_RADIUS_M
    profile = normalize_caster_profile(caster_profile)
    if profile == "pom25_ball":
        rc = BALL_CASTER_RADIUS_M
        xc = BALL_CASTER_CENTER_M[0]
        com = np.asarray(ball_caster_assembled().centroid_m, dtype=np.float64)
    else:
        rc = spec.CASTER_RADIUS_M
        xc = spec.CASTER_X_M
        com = np.asarray(ASSEMBLED.centroid_m, dtype=np.float64)
    zc = rc - rw
    y_in = spec.HALF_TRACK_M - 0.5 * spec.WHEEL_WIDTH_M
    if ball_radius <= y_in + 1e-4:
        raise ValueError(f"ball_radius {ball_radius} too small for wheel inner track {y_in}")

    d_w = rw + math.sqrt(ball_radius ** 2 - y_in ** 2)
    d_c = ball_radius + rc
    rhs = d_w ** 2 - d_c ** 2 + xc ** 2 + zc ** 2
    a_coef = 1.0 + (zc / xc) ** 2
    b_coef = -rhs * zc / (xc ** 2)
    c_coef = (rhs / (2.0 * xc)) ** 2 - d_w ** 2
    disc = b_coef ** 2 - 4.0 * a_coef * c_coef
    if disc < 0.0:
        raise ValueError("No valid sphere-wheel-caster tangent geometry")
    cz = (-b_coef - math.sqrt(disc)) / (2.0 * a_coef)
    cx = (rhs - 2.0 * zc * cz) / (2.0 * xc)

    from_center = com - np.array([cx, 0.0, cz], dtype=np.float64)
    # SDF pitch Ry(theta_y): nose-down is +theta_y, nose-up is -theta_y
    sdf_pitch_y = math.atan2(-float(from_center[0]), float(from_center[2]))
    nose_up_pitch_rad = -sdf_pitch_y

    cy_t, sy_t = math.cos(sdf_pitch_y), math.sin(sdf_pitch_y)
    rot_c_x = cx * cy_t + cz * sy_t
    rot_c_z = -cx * sy_t + cz * cy_t
    bx, by = float(ball_xy[0]), float(ball_xy[1])
    ball_world = (bx, by, ball_radius)
    base_world = (bx - rot_c_x, by, ball_radius - rot_c_z + z_clearance)
    return {
        "sphere_in_axle": (cx, 0.0, cz),
        "ball_pose": (*ball_world, 0.0, 0.0, 0.0),
        "robot_pose": (*base_world, 0.0, sdf_pitch_y, 0.0),
        "sdf_pitch_y_rad": sdf_pitch_y,
        "nose_up_pitch_rad": nose_up_pitch_rad,
    }


def _strip_rendering_sensors(world: ET.Element) -> None:
    """Remove ogre2 rendering plugin and camera/gpu_lidar sensors for deterministic CPU DART."""
    for p in list(world.findall("plugin")):
        if "sensors-system" in (p.get("filename") or ""):
            world.remove(p)
    model = world.find("model[@name='openmbot']")
    if model is None:
        return
    for link in model.findall("link"):
        for s in list(link.findall("sensor")):
            if s.get("type") in ("camera", "gpu_lidar"):
                link.remove(s)


def _add_compliant_surface(collision: ET.Element, mu: float, kp: float, kd: float) -> None:
    """Attach DART-compatible ODE compliant contact (kp/kd) and Coulomb friction (mu/mu2)."""
    surf = collision.find("surface")
    if surf is None:
        surf = generate.element(collision, "surface")
    fric = surf.find("friction")
    if fric is None:
        fric = generate.element(surf, "friction")
    ode_f = fric.find("ode")
    if ode_f is None:
        ode_f = generate.element(fric, "ode")
    for tag in ("mu", "mu2"):
        node = ode_f.find(tag)
        if node is None:
            generate.element(ode_f, tag, mu)
        else:
            node.text = f"{mu:.9g}"
    contact = surf.find("contact")
    if contact is None:
        contact = generate.element(surf, "contact")
    ode_c = contact.find("ode")
    if ode_c is None:
        ode_c = generate.element(contact, "ode")
    generate.element(ode_c, "kp", kp)
    generate.element(ode_c, "kd", kd)
    generate.element(ode_c, "max_vel", 0.25)
    generate.element(ode_c, "min_depth", 0.0001)


def build_ball_world_sdf(
    out_path: Path | None = None,
    *,
    ball_xy: tuple[float, float] = (0.0, 0.0),
    ball_radius: float = BALL_RADIUS_M,
    ball_mass: float = BALL_MASS_KG,
    ball_kp: float = BALL_KP,
    ball_kd: float = BALL_KD,
    ball_mu: float = BALL_MU,
    rtf: float = 1.0,
    caster_profile: str = "stock",
    ball_inertia: float | None = None,
) -> ET.ElementTree:
    """Build Gazebo DART Ball Arena SDF (`ball_world.sdf`) reusing `sim/gazebo/generate.py`."""
    tree = generate.build(
        (0.0055, 0.012, 0.00006),
        None,
        0.145,
        0.115,
        0.11,
        limit_fixtures=False,
        surface="office",
        caster_profile=caster_profile,
    )
    sdf = tree.getroot()
    world = sdf.find("world")
    assert world is not None
    world.find("physics/real_time_factor").text = f"{rtf:.9g}"

    # Remove unrelated bench fixtures; retain canonical `openmbot` model
    for model in list(world.findall("model")):
        if model.get("name") != "openmbot":
            world.remove(model)
    _strip_rendering_sensors(world)

    # Wide flat arena floor (6.0 m x 6.0 m, top at z = 0)
    generate.stage(
        world,
        "arena_floor",
        (0.5, -0.5, -0.025, 0, 0, 0),
        (6.0, 6.0, 0.05),
        (0.55, 0.57, 0.60, 1),
        friction=ball_mu,
    )

    # Terrain lane (y = -1.80 m): 14 mm floor obstacle bar + 5 deg tilted ramp section
    generate.stage(
        world,
        "terrain_bar_14mm",
        (TERRAIN_BAR_X_M, TERRAIN_LANE_Y_M, 0.5 * TERRAIN_BAR_H_M, 0, 0, 0),
        (0.018, 1.40, TERRAIN_BAR_H_M),
        (0.78, 0.49, 0.20, 1),
        friction=ball_mu,
    )
    ramp_rad = math.radians(TERRAIN_RAMP_ANGLE_DEG)
    ramp_thick = 0.020
    # Tilt upward (+Z as +X increases -> negative SDF Ry pitch) with leading top edge flush at z=0
    ramp_cx = TERRAIN_RAMP_START_X_M + 0.5 * TERRAIN_RAMP_LEN_M * math.cos(ramp_rad)
    ramp_cz = 0.5 * TERRAIN_RAMP_LEN_M * math.sin(ramp_rad) - 0.5 * ramp_thick * math.cos(ramp_rad)
    generate.stage(
        world,
        "terrain_ramp_5deg",
        (ramp_cx, TERRAIN_LANE_Y_M, ramp_cz, 0, -ramp_rad, 0),
        (TERRAIN_RAMP_LEN_M, 1.40, ramp_thick),
        (0.34, 0.63, 0.40, 1),
        friction=ball_mu,
    )

    # Freely rolling thin-shell compliant sphere: I = (2/3) * m * R^2 (or explicit ball_inertia override)
    pose_info = compute_ball_crown_pose(ball_radius=ball_radius, ball_xy=ball_xy, caster_profile=caster_profile)
    i_shell = thin_shell_inertia(ball_mass, ball_radius) if ball_inertia is None else float(ball_inertia)
    ball_model = generate.element(world, "model", name="ball", canonical_link="sphere_link")
    generate.element(ball_model, "pose", pose_info["ball_pose"])
    ball_link = generate.element(ball_model, "link", name="sphere_link")
    inertial = generate.element(ball_link, "inertial")
    generate.element(inertial, "mass", ball_mass)
    inertia_el = generate.element(inertial, "inertia")
    for axis in ("ixx", "iyy", "izz"):
        generate.element(inertia_el, axis, i_shell)
    for axis in ("ixy", "ixz", "iyz"):
        generate.element(inertia_el, axis, 0.0)
    col = generate.shape(ball_link, "shell", {"sphere": {"radius": ball_radius}}, friction=ball_mu)
    _add_compliant_surface(col, mu=ball_mu, kp=ball_kp, kd=ball_kd)
    generate.shape(
        ball_link,
        "shell_visual",
        {"sphere": {"radius": ball_radius}},
        color=(0.73, 0.32, 0.13, 1.0),
    )

    # Place canonical `openmbot` atop the ball crown equilibrium
    robot_model = world.find("model[@name='openmbot']")
    assert robot_model is not None
    robot_pose_el = robot_model.find("pose")
    assert robot_pose_el is not None
    robot_pose_el.text = " ".join(f"{n:.9g}" for n in pose_info["robot_pose"])
    # Disable WheelSlip on sphere contact (WheelSlip assumes flat ground plane z=0 normal)
    for p in list(robot_model.findall("plugin")):
        if "wheel-slip" in (p.get("filename") or ""):
            robot_model.remove(p)

    ET.indent(sdf)
    if out_path is not None:
        out_path.parent.mkdir(parents=True, exist_ok=True)
        tree.write(out_path, encoding="utf-8", xml_declaration=True)
    return tree


def build_wheelie_world_sdf(
    out_path: Path | None = None,
    *,
    curb_height_m: float = 0.0,
    curb_x_m: float = CURB_HOP_BAR_X_M,
    surface: str = "office",
    rtf: float = 1.0,
) -> ET.ElementTree:
    """Build Gazebo DART Wheelie & Curb-Hop SDF (`wheelie_world.sdf`) reusing `generate.py`."""
    tree = generate.build(
        (0.0055, 0.012, 0.00006),
        None,
        0.145,
        0.115,
        0.11,
        limit_fixtures=True,
        surface=surface,
    )
    sdf = tree.getroot()
    world = sdf.find("world")
    assert world is not None
    world.find("physics/real_time_factor").text = f"{rtf:.9g}"

    for model in list(world.findall("model")):
        if model.get("name") != "openmbot":
            world.remove(model)
    _strip_rendering_sensors(world)

    floor_color, floor_mu, _, _ = generate.SURFACES[surface]
    generate.stage(
        world,
        f"{surface}_floor",
        (1.0, 0.0, -0.025, 0, 0, 0),
        (6.0, 3.0, 0.05),
        floor_color,
        friction=floor_mu,
    )
    if curb_height_m > 0.0:
        generate.stage(
            world,
            "curb_bar",
            (curb_x_m, 0.0, 0.5 * curb_height_m, 0, 0, 0),
            (0.018, 2.40, curb_height_m),
            (0.78, 0.49, 0.20, 1),
            friction=floor_mu,
        )

    ET.indent(sdf)
    if out_path is not None:
        out_path.parent.mkdir(parents=True, exist_ok=True)
        tree.write(out_path, encoding="utf-8", xml_declaration=True)
    return tree


# ---------------------------------------------------------------------------
# Pure-Python causal controllers (shared by Gazebo runner and Host-CI tests)
# ---------------------------------------------------------------------------

def ball_classical_step(
    roll: float,
    pitch: float,
    pitch_ref: float,
    gx: float,
    gy: float,
    gz: float,
    wm: float,
    az_centered: float,
    d_az: float,
    v_des_x: float,
    w_des_z: float,
) -> tuple[float, float]:
    """BS1 classical balance + tilt-guarded steering base (identical to ball_steer_fp32.py)."""
    c_bal = 7.4 * (pitch - pitch_ref) + 1.28 * (-gy) + 0.022 * wm - 0.006 * az_centered - 0.003 * d_az
    d_bal = 5.2 * roll + 0.88 * gx - 0.048 * gz
    risk_deg = math.degrees(abs(roll + 0.12 * gx) + 0.65 * abs(pitch - pitch_ref - 0.12 * gy))
    guard = _clamp((8.5 - risk_deg) / 4.8, 0.0, 1.0)
    wm_des = -v_des_x / spec.WHEEL_RADIUS_M
    c_steer = guard * _clamp(-0.022 * wm_des, -0.070, 0.070)
    d_steer = guard * _clamp(-0.044 * w_des_z, -0.042, 0.042)
    c = _clamp(c_bal + c_steer, -BALL_STEER_DUTY_CAP, BALL_STEER_DUTY_CAP)
    d = _clamp(d_bal + d_steer, -BALL_STEER_DUTY_CAP, BALL_STEER_DUTY_CAP)
    left = _clamp(c - d, -BALL_STEER_DUTY_CAP, BALL_STEER_DUTY_CAP)
    right = _clamp(c + d, -BALL_STEER_DUTY_CAP, BALL_STEER_DUTY_CAP)
    return left, right


def ball_course_reference(
    scenario: str, t_s: float, pos_est: tuple[float, float], yaw_est: float
) -> tuple[float, float, float]:
    """Causal outer course reference `(v_des_x, w_des_z, yaw_ref)` using ONLY onboard odometry."""
    px, py = pos_est
    if scenario == "gz_ball_hold":
        cy, sy = math.cos(yaw_est), math.sin(yaw_est)
        fwd_err = -(px * cy + py * sy)
        v_des = _clamp(0.22 * fwd_err, -0.045, 0.045)
        yaw_ref = 0.0
        w_des = _clamp(0.60 * _wrap(yaw_ref - yaw_est), -0.30, 0.30)
        return v_des, w_des, yaw_ref

    if scenario == "gz_ball_straight_steer":
        rem = 0.80 - px
        ramp = min(1.0, t_s / 0.8)
        if t_s < 5.5 and rem > 0.06:
            v_des = ramp * _clamp(0.55 * rem, 0.0, 0.130)
        else:
            v_des = _clamp(0.35 * rem, -0.04, 0.04)
        yaw_ref = _clamp(-0.65 * py, -0.25, 0.25)
        w_des = _clamp(0.75 * _wrap(yaw_ref - yaw_est), -0.35, 0.35)
        return v_des, w_des, yaw_ref

    if scenario == "gz_ball_curved_steer":
        ramp = min(1.0, t_s / 0.8)
        brake = _clamp((6.5 - t_s) / 1.0, 0.0, 1.0)
        v_des = 0.105 * ramp * brake
        yaw_ref = 0.0 if t_s < 0.8 else 0.58 * math.sin(2.0 * math.pi * (t_s - 0.8) / 5.4)
        w_des = _clamp(0.90 * _wrap(yaw_ref - yaw_est), -0.45, 0.45)
        return v_des, w_des, yaw_ref

    # gz_ball_terrain_5deg_bar: steady forward approach toward 14 mm bar & 5 deg ramp
    ramp = min(1.0, t_s / 0.8)
    brake = _clamp((6.5 - t_s) / 0.8, 0.0, 1.0)
    v_des = 0.120 * ramp * brake
    yaw_ref = _clamp(-0.60 * py, -0.20, 0.20)
    w_des = _clamp(0.75 * _wrap(yaw_ref - yaw_est), -0.35, 0.35)
    return v_des, w_des, yaw_ref


def causal_crown_proxy(roll_est: float, pitch_est: float, pitch_ref: float, az_centered: float) -> tuple[float, float]:
    """Strictly causal IMU geometric proxy for QUAD_X=+94 mm crown dropoff & L/R asymmetry."""
    drop_m = 0.094 * (pitch_est - pitch_ref) + 0.004 * max(0.0, -az_centered)
    quad_drop_front = _clamp(drop_m / 0.025, -1.0, 1.0)
    quad_lr_asym = _clamp((0.030 * roll_est) / 0.015, -1.0, 1.0)
    return quad_drop_front, quad_lr_asym


def wheelie_outer_reference(
    scenario: str,
    t_s: float,
    tracker: WheelieStateTracker,
    phase_state: dict,
    bar_x_m: float = CURB_HOP_BAR_X_M,
) -> tuple[float, float, float]:
    """Causal outer wheelie task reference `(target_pitch_rad, w_req_rps, v_req_hint)`."""
    yaw_ref = 0.0
    w_req = _clamp(2.4 * _wrap(yaw_ref - tracker.yaw_est), -2.5, 2.5)
    if scenario == "gz_stock_dynamic_wheelie":
        if t_s < 0.24:
            return math.radians(-12.0), w_req, -0.45
        if t_s < 1.75:
            return math.radians(16.5), w_req, 0.85
        return 0.0, w_req, 0.0

    # gz_stock_curb_hop_15mm (exact causal trigger from sim/mujoco/wheelie_acrobatics_train.py)
    dist_bar = bar_x_m - tracker.x_odo
    if not phase_state.get("popped", False):
        if dist_bar > 0.21:
            return math.radians(2.5), w_req, 0.24
        if not phase_state.get("braked", False):
            if tracker.v_wheel_lpf <= 0.08 or dist_bar <= 0.15:
                phase_state["braked"] = True
                phase_state["popped"] = True
                phase_state["t_pop"] = t_s
            else:
                return math.radians(-10.0), w_req, -0.35
        else:
            phase_state["popped"] = True
            phase_state["t_pop"] = t_s
    dt_pop = t_s - phase_state.get("t_pop", t_s)
    if dt_pop < 0.58:
        return math.radians(21.0), w_req, 0.90
    if dt_pop < 1.15:
        return math.radians(3.0), w_req, 0.35
    return 0.0, w_req, 0.0


def _quat_roll_pitch_yaw(q: tuple[float, float, float, float]) -> tuple[float, float, float]:
    """Extract (roll, nose_up_pitch, yaw) in radians from FLU quaternion (w, x, y, z)."""
    w, x, y, z = q
    up_x = 2.0 * (x * z - w * y)
    up_y = 2.0 * (y * z + w * x)
    up_z = 1.0 - 2.0 * (x * x + y * y)
    roll = math.atan2(up_y, up_z)
    pitch = math.atan2(up_x, math.hypot(up_y, up_z))  # nose-up positive
    yaw = math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))
    return roll, pitch, yaw


# ---------------------------------------------------------------------------
# In-container Gazebo Harmonic / DART closed-loop runners
# ---------------------------------------------------------------------------

def _gz_stamp(msg) -> float:
    return float(msg.header.stamp.sec) + float(msg.header.stamp.nsec) * 1e-9


def _run_gz_ball_episode_in_container(
    scenario: str,
    controller: str,
    work_dir: Path,
    seed: int,
    *,
    motor_mode: str = "pid",
    gyro_zero: bool = False,
    gyro_cal_s: float = 0.20,
    ball_radius: float = BALL_RADIUS_M,
    ball_mass: float = BALL_MASS_KG,
    ball_mu: float = BALL_MU,
    ball_inertia: float | None = None,
    caster_profile: str = "stock",
    duty_gain: float = 1.0,
    weights: dict | None = None,
) -> dict:
    """Launch fresh CPU-only Gazebo DART server for one ball episode and run closed-loop."""
    import gz.msgs10  # noqa: F401
    from gz.msgs import double_pb2, imu_pb2, model_pb2, pose_v_pb2
    from gz.transport13 import Node

    ball_xy = (0.0, TERRAIN_LANE_Y_M) if scenario == "gz_ball_terrain_5deg_bar" else (0.0, 0.0)
    duration_s = 6.0 if scenario == "gz_ball_hold" else 7.0
    sdf_path = work_dir / f"{scenario}_{controller}_{motor_mode}_{caster_profile}_r{int(round(ball_radius * 2000))}.sdf"
    build_ball_world_sdf(
        sdf_path,
        ball_xy=ball_xy,
        ball_radius=ball_radius,
        ball_mass=ball_mass,
        ball_mu=ball_mu,
        ball_inertia=ball_inertia,
        caster_profile=caster_profile,
        rtf=1.0,
    )

    part = f"ball-{scenario}-{controller}-{motor_mode}-{os.getpid()}-{int(time.time() * 1000) % 100000}"
    env = dict(os.environ)
    env["GZ_PARTITION"] = part
    os.environ["GZ_PARTITION"] = part

    gz_proc = subprocess.Popen(
        ["gz", "sim", "-s", "-r", "-v", "1", "--seed", str(seed), str(sdf_path)],
        stdout=subprocess.DEVNULL,
        stderr=subprocess.PIPE,
        env=env,
    )

    node = Node()
    lock = threading.Lock()
    state = {
        "clock": 0.0,
        "robot_pose": None,
        "ball_pose": None,
        "imu_buf": [],
        "joints": None,
        "truth_log": [],
    }
    topic_suffix = "cmd_duty" if motor_mode == "duty" else "cmd_rad_s"
    pubs = [node.advertise(f"{ROBOT}/{side}/{topic_suffix}", double_pb2.Double) for side in SIDES]

    def on_pose(msg):
        t = _gz_stamp(msg)
        r_p = None
        b_p = None
        for p in msg.pose:
            if p.name == "openmbot":
                r_p = (p.position.x, p.position.y, p.position.z,
                       p.orientation.w, p.orientation.x, p.orientation.y, p.orientation.z)
            elif p.name == "ball":
                b_p = (p.position.x, p.position.y, p.position.z,
                       p.orientation.w, p.orientation.x, p.orientation.y, p.orientation.z)
        with lock:
            if r_p is not None:
                state["robot_pose"] = r_p
                state["clock"] = t
            if b_p is not None:
                state["ball_pose"] = b_p
            if state["robot_pose"] is not None and state["ball_pose"] is not None:
                state["truth_log"].append((t, state["robot_pose"], state["ball_pose"]))

    def on_imu(msg):
        t = _gz_stamp(msg)
        la = msg.linear_acceleration
        av = msg.angular_velocity
        with lock:
            state["imu_buf"].append((t, la.x, la.y, la.z, av.x, av.y, av.z))
            if t > state["clock"]:
                state["clock"] = t

    def on_joints(msg):
        t = _gz_stamp(msg)
        jm = {j.name.rsplit("::", 1)[-1]: (j.axis1.position, j.axis1.velocity) for j in msg.joint}
        if all(n in jm for n in JOINTS):
            with lock:
                state["joints"] = (t, jm[JOINTS[0]][0], jm[JOINTS[1]][0], jm[JOINTS[0]][1], jm[JOINTS[1]][1])

    node.subscribe(pose_v_pb2.Pose_V, f"{WORLD}/pose/info", on_pose)
    node.subscribe(imu_pb2.IMU, f"{ROBOT}/imu", on_imu)
    node.subscribe(model_pb2.Model, f"{ROBOT}/joints", on_joints)

    try:
        # Wait for first synchronized pose + IMU + joints packets
        deadline = time.monotonic() + 30.0
        while True:
            with lock:
                ready = (
                    state["clock"] > 0.0
                    and state["robot_pose"] is not None
                    and state["ball_pose"] is not None
                    and len(state["imu_buf"]) > 0
                    and state["joints"] is not None
                )
            if ready:
                break
            if time.monotonic() > deadline or gz_proc.poll() is not None:
                raise RuntimeError(f"Gazebo ball server failed to start for {scenario}/{controller}")
            time.sleep(0.01)

        with lock:
            t_cal0 = state["clock"]
            cal_imu = list(state["imu_buf"])
            state["imu_buf"].clear()

        fusion = BallSteerTier1Fusion(pitch_ref=0.042)
        if gyro_zero and gyro_cal_s > 0.0:
            # Causal startup stationary gyro-bias calibration (zero privileged ground truth)
            for _t_i, _ax, _ay, _az, gx_c, gy_c, gz_c in cal_imu:
                fusion.calibrate_rest_gyro(gx_c, gy_c, gz_c)
            cal_deadline = time.monotonic() + 15.0
            while True:
                with lock:
                    now_c = state["clock"]
                    batch_c = list(state["imu_buf"])
                    state["imu_buf"].clear()
                for _t_i, _ax, _ay, _az, gx_c, gy_c, gz_c in batch_c:
                    fusion.calibrate_rest_gyro(gx_c, gy_c, gz_c)
                if now_c - t_cal0 >= gyro_cal_s and fusion._gyro_cal_n >= 10:
                    break
                if time.monotonic() > cal_deadline or gz_proc.poll() is not None:
                    break
                time.sleep(0.002)

        with lock:
            t_start = state["clock"]
            imu0 = state["imu_buf"][-1] if state["imu_buf"] else (cal_imu[-1] if cal_imu else (t_start, 0.0, 0.0, 9.80665, 0.0, 0.0, 0.0))
            j0 = state["joints"]
            ball0 = state["ball_pose"]
            robot0 = state["robot_pose"]
            state["imu_buf"].clear()
            state["truth_log"].clear()

        # Causal IMU complementary filter initialized from initial resting gravity vector
        roll_est = math.atan2(imu0[2], imu0[3])
        pitch_est = math.atan2(imu0[1], math.hypot(imu0[2], imu0[3]))
        pitch_ref = pitch_est
        last_imu_t = imu0[0]
        ax_ema = imu0[1]
        ay_ema = imu0[2]
        az_ema = imu0[3] - 9.80665
        az_prev = az_ema
        az_hf_ema = 0.0
        gx_raw, gy_raw, gz_raw = imu0[4], imu0[5], imu0[6]
        gx_s, gy_s, gz_s = fusion.remove_gyro_bias(gx_raw, gy_raw, gz_raw)

        last_enc_deg_l = round(math.degrees(j0[1]))
        last_enc_deg_r = round(math.degrees(j0[2]))
        yaw_est = 0.0
        pos_est_x = 0.0
        pos_est_y = 0.0

        fusion.pitch_ref = pitch_ref
        custom_net = None
        if weights is not None:
            from firmware.core.explore_policy_fp32 import TinyMLPFP32
            custom_net = TinyMLPFP32(
                int(weights["n_in"]),
                int(weights["n_hid"]),
                2,
                [float(v) for v in weights["params"]],
            )

        start_ball_x, start_ball_y = ball0[0], ball0[1]
        _, pitch0_true, yaw0_true = _quat_roll_pitch_yaw(robot0[3:])
        prev_true_yaw = yaw0_true
        unwrapped_yaw = 0.0
        min_yaw_deg = 0.0
        max_yaw_deg = 0.0
        prev_ball_xy = (start_ball_x, start_ball_y)
        ball_path_m = 0.0
        max_tilt_deg = 0.0
        v_errs = []
        yaw_errs_deg = []
        cmd_sat_count = 0
        ctrl_ticks = 0
        fallen = False
        fall_reason = "survived"
        surv_s = 0.0

        next_ctrl_t = t_start
        last_ctrl_t = t_start - 0.02
        wall_deadline = time.monotonic() + duration_s * 6.0 + 30.0
        prev_b_t = t_start
        prev_b_x, prev_b_y = start_ball_x, start_ball_y

        while True:
            if time.monotonic() > wall_deadline:
                raise TimeoutError(f"Gazebo ball episode timed out: {scenario}/{controller}")
            with lock:
                now = state["clock"]
                imu_batch = list(state["imu_buf"])
                state["imu_buf"].clear()
                j_now = state["joints"]
                r_pose = state["robot_pose"]
                b_pose = state["ball_pose"]

            # Process 200 Hz IMU packets causally
            for t_i, ax, ay, az, gx_in, gy_in, gz_in in imu_batch:
                dt_i = _clamp(t_i - last_imu_t, 0.001, 0.05)
                last_imu_t = t_i
                gx_raw, gy_raw, gz_raw = gx_in, gy_in, gz_in
                gx, gy, gz = fusion.remove_gyro_bias(gx_in, gy_in, gz_in)
                r_acc = math.atan2(ay, az) if abs(az) > 1.0 else roll_est
                p_acc = math.atan2(ax, math.hypot(ay, az)) if abs(az) > 1.0 else pitch_est
                roll_est = 0.985 * (roll_est + gx * dt_i) + 0.015 * r_acc
                pitch_est = 0.985 * (pitch_est + (-gy) * dt_i) + 0.015 * p_acc
                yaw_rate_est = (gy * math.sin(roll_est) + gz * math.cos(roll_est)) / max(0.3, math.cos(pitch_est))
                yaw_est += yaw_rate_est * dt_i
                gx_s, gy_s, gz_s = gx, gy, gz
                az_c = az - 9.80665
                ax_ema = 0.65 * ax_ema + 0.35 * ax
                ay_ema = 0.65 * ay_ema + 0.35 * ay
                az_hf_ema = 0.75 * az_hf_ema + 0.25 * abs(az_c - az_ema)
                az_ema = 0.60 * az_ema + 0.40 * az_c

            elapsed = now - t_start
            if elapsed >= duration_s:
                surv_s = duration_s
                break

            # Ground-truth survival & metrics check (never exposed to controller)
            r_t, p_t, y_t = _quat_roll_pitch_yaw(r_pose[3:])
            tilt_deg = math.degrees(math.hypot(r_t, p_t - pitch0_true))
            if tilt_deg > max_tilt_deg:
                max_tilt_deg = tilt_deg
            horiz_off = math.hypot(r_pose[0] - b_pose[0], r_pose[1] - b_pose[1])
            horiz_lim = max(0.14, 1.12 * ball_radius)
            z_floor_lim = ball_radius + 0.015
            if tilt_deg > 35.0 or horiz_off > horiz_lim or r_pose[2] < z_floor_lim:
                fallen = True
                surv_s = elapsed
                if r_pose[2] < z_floor_lim:
                    fall_reason = "chassis_floor_hit"
                elif horiz_off > horiz_lim:
                    fall_reason = "off_crown"
                else:
                    fall_reason = "tilt_exceeded_35deg"
                break

            # 50 Hz control tick
            if now >= next_ctrl_t - 1e-6:
                dt_c = _clamp(now - last_ctrl_t, 0.005, 0.08)
                last_ctrl_t = now
                next_ctrl_t += 0.02
                if now - next_ctrl_t > 0.04:
                    next_ctrl_t = now + 0.02
                ctrl_ticks += 1

                enc_l = round(math.degrees(j_now[1]))
                enc_r = round(math.degrees(j_now[2]))
                wl = math.radians(enc_l - last_enc_deg_l) / dt_c
                wr = math.radians(enc_r - last_enc_deg_r) / dt_c
                last_enc_deg_l, last_enc_deg_r = enc_l, enc_r
                wm = 0.5 * (wl + wr)
                v_est_fwd = -wm * spec.WHEEL_RADIUS_M
                pos_est_x += v_est_fwd * math.cos(yaw_est) * dt_c
                pos_est_y += v_est_fwd * math.sin(yaw_est) * dt_c

                d_az = az_ema - az_prev
                az_prev = az_ema
                v_des_x, w_des_z, yaw_ref = ball_course_reference(
                    scenario, elapsed, (pos_est_x, pos_est_y), yaw_est
                )
                q_drop, q_asym = causal_crown_proxy(roll_est, pitch_est, pitch_ref, az_ema)

                if controller == "uncontrolled":
                    left_d, right_d = 0.0, 0.0
                elif controller == "classical":
                    left_d, right_d = ball_classical_step(
                        roll=roll_est,
                        pitch=pitch_est,
                        pitch_ref=pitch_ref,
                        gx=gx_s,
                        gy=gy_s,
                        gz=gz_s,
                        wm=wm,
                        az_centered=az_ema,
                        d_az=d_az,
                        v_des_x=v_des_x,
                        w_des_z=w_des_z,
                    )
                else:
                    left_d, right_d, ok, feats = fusion.step(
                        roll=roll_est,
                        pitch=pitch_est,
                        gx=gx_raw,
                        gy=gy_raw,
                        gz=gz_raw,
                        wl_rad_s=wl,
                        wr_rad_s=wr,
                        a_imu_x=ax_ema,
                        a_imu_y=ay_ema,
                        az_centered=az_ema,
                        az_hf_vib=az_hf_ema,
                        quad_drop_front=q_drop,
                        quad_lr_asym=q_asym,
                        v_des_x=v_des_x,
                        w_des_z=w_des_z,
                        dt=dt_c,
                    )
                    if custom_net is not None and ok:
                        cl, cr = ball_classical_step(
                            roll=roll_est,
                            pitch=pitch_est,
                            pitch_ref=pitch_ref,
                            gx=gx_s,
                            gy=gy_s,
                            gz=gz_s,
                            wm=wm,
                            az_centered=az_ema,
                            d_az=d_az,
                            v_des_x=v_des_x,
                            w_des_z=w_des_z,
                        )
                        c_base = 0.5 * (cl + cr)
                        d_base = 0.5 * (cr - cl)
                        out_nn = custom_net.forward(feats)
                        dc = 0.14 * math.tanh(_clamp(out_nn[0], -12.0, 12.0))
                        dd = 0.14 * math.tanh(_clamp(out_nn[1], -12.0, 12.0))
                        c_cmd = _clamp(c_base + dc, -BALL_STEER_DUTY_CAP, BALL_STEER_DUTY_CAP)
                        d_cmd = _clamp(d_base + dd, -BALL_STEER_DUTY_CAP, BALL_STEER_DUTY_CAP)
                        left_d = _clamp(c_cmd - d_cmd, -BALL_STEER_DUTY_CAP, BALL_STEER_DUTY_CAP)
                        right_d = _clamp(c_cmd + d_cmd, -BALL_STEER_DUTY_CAP, BALL_STEER_DUTY_CAP)
                        fusion.prev_common = 0.5 * (left_d + right_d)
                        fusion.prev_diff = 0.5 * (right_d - left_d)
                    if not ok:
                        left_d, right_d = 0.0, 0.0

                if max(abs(left_d), abs(right_d)) >= BALL_STEER_DUTY_CAP - 1e-4:
                    cmd_sat_count += 1

                for pub, duty in zip(pubs, (left_d, right_d)):
                    scaled_d = duty * duty_gain
                    if motor_mode == "duty":
                        cmd = 0.0 if abs(scaled_d) < 1e-5 else _clamp(scaled_d, -1.0, 1.0)
                    else:
                        cmd = 0.0 if abs(scaled_d) < 1e-5 else scaled_d * BALL_DUTY_TO_RAD_S
                    pub.publish(double_pb2.Double(data=cmd))

                # Ground-truth tracking metrics
                unwrapped_yaw += _wrap(y_t - prev_true_yaw)
                prev_true_yaw = y_t
                min_yaw_deg = min(min_yaw_deg, math.degrees(unwrapped_yaw))
                max_yaw_deg = max(max_yaw_deg, math.degrees(unwrapped_yaw))
                yaw_errs_deg.append(abs(math.degrees(_wrap(unwrapped_yaw - yaw_ref))))

                cur_bx, cur_by = b_pose[0], b_pose[1]
                ball_path_m += math.hypot(cur_bx - prev_ball_xy[0], cur_by - prev_ball_xy[1])
                prev_ball_xy = (cur_bx, cur_by)
                dt_b = now - prev_b_t
                if dt_b > 1e-4:
                    bvx = (cur_bx - prev_b_x) / dt_b
                    bvy = (cur_by - prev_b_y) / dt_b
                    v_fwd_true = bvx * math.cos(y_t) + bvy * math.sin(y_t)
                    v_errs.append(abs(v_fwd_true - v_des_x))
                    prev_b_t, prev_b_x, prev_b_y = now, cur_bx, cur_by

            time.sleep(0.002)

        with lock:
            b_end = state["ball_pose"]
        dx = b_end[0] - start_ball_x
        dy = b_end[1] - start_ball_y
        disp = math.hypot(dx, dy)
        return {
            "scenario": scenario,
            "controller": controller,
            "duration_s": duration_s,
            "surv_s": round(surv_s, 3),
            "surv_pct": round(100.0 * surv_s / duration_s, 1),
            "survived_full": not fallen,
            "end_reason": fall_reason,
            "max_tilt_deg": round(max_tilt_deg, 2),
            "ball_dx_m": round(dx, 4),
            "ball_dy_m": round(dy, 4),
            "ball_disp_m": round(disp, 4),
            "ball_path_m": round(ball_path_m, 4),
            "ball_end_z_m": round(b_end[2], 4),
            "yaw_net_deg": round(math.degrees(unwrapped_yaw), 1),
            "yaw_span_deg": round(max_yaw_deg - min_yaw_deg, 1),
            "yaw_mae_deg": round(float(np.mean(yaw_errs_deg)), 1) if yaw_errs_deg else 0.0,
            "v_mae_m_s": round(float(np.mean(v_errs)), 4) if v_errs else 0.0,
            "ctrl_ticks": ctrl_ticks,
            "cmd_sat_pct": round(100.0 * cmd_sat_count / max(1, ctrl_ticks), 1),
            "pitch_ref_deg": round(math.degrees(pitch_ref), 2),
            "motor_mode": motor_mode,
            "gyro_zero": gyro_zero,
            "gyro_bias_x_rps": round(fusion.gyro_bias_x, 5),
            "ball_radius_m": ball_radius,
            "reached_14mm_bar": bool(scenario == "gz_ball_terrain_5deg_bar" and b_end[0] >= TERRAIN_BAR_X_M - ball_radius),
            "cleared_14mm_bar": bool(scenario == "gz_ball_terrain_5deg_bar" and b_end[0] >= TERRAIN_BAR_X_M + 0.04),
            "reached_5deg_ramp": bool(scenario == "gz_ball_terrain_5deg_bar" and b_end[0] >= TERRAIN_RAMP_START_X_M),
        }
    finally:
        for pub in pubs:
            try:
                pub.publish(double_pb2.Double(data=0.0))
            except Exception:
                pass
        for topic in (f"{WORLD}/pose/info", f"{ROBOT}/imu", f"{ROBOT}/joints"):
            try:
                node.unsubscribe(topic)
            except Exception:
                pass
        gz_proc.terminate()
        try:
            gz_proc.wait(timeout=5)
        except subprocess.TimeoutExpired:
            gz_proc.kill()
            gz_proc.wait(timeout=5)


def _run_gz_wheelie_episode_in_container(
    scenario: str,
    controller: str,
    work_dir: Path,
    seed: int,
    *,
    motor_mode: str = "pid",
    gyro_zero: bool = False,
    gyro_cal_s: float = 0.20,
    weights: dict | None = None,
) -> dict:
    """Launch fresh CPU-only Gazebo DART server for one wheelie/curb-hop episode and run closed-loop."""
    import gz.msgs10  # noqa: F401
    from gz.msgs import contacts_pb2, double_pb2, imu_pb2, model_pb2, pose_v_pb2
    from gz.transport13 import Node

    is_curb = scenario == "gz_stock_curb_hop_15mm"
    duration_s = 3.2 if is_curb else 2.6
    sdf_path = work_dir / f"{scenario}_{controller}_{motor_mode}.sdf"
    build_wheelie_world_sdf(
        sdf_path,
        curb_height_m=CURB_HOP_BAR_H_M if is_curb else 0.0,
        curb_x_m=CURB_HOP_BAR_X_M,
        surface="office",
        rtf=1.0,
    )

    part = f"wheelie-{scenario}-{controller}-{motor_mode}-{os.getpid()}-{int(time.time() * 1000) % 100000}"
    env = dict(os.environ)
    env["GZ_PARTITION"] = part
    os.environ["GZ_PARTITION"] = part

    gz_proc = subprocess.Popen(
        ["gz", "sim", "-s", "-r", "-v", "1", "--seed", str(seed), str(sdf_path)],
        stdout=subprocess.DEVNULL,
        stderr=subprocess.PIPE,
        env=env,
    )

    node = Node()
    lock = threading.Lock()
    state = {
        "clock": 0.0,
        "robot_pose": None,
        "imu_buf": [],
        "joints": None,
        "rear_hit": False,
        "rear_contact_log": [],
        "truth_log": [],
        "wheel_log": [],
    }
    topic_suffix = "cmd_duty" if motor_mode == "duty" else "cmd_rad_s"
    pubs = [node.advertise(f"{ROBOT}/{side}/{topic_suffix}", double_pb2.Double) for side in SIDES]

    def on_pose(msg):
        t = _gz_stamp(msg)
        for p in msg.pose:
            if p.name == "openmbot":
                rp = (p.position.x, p.position.y, p.position.z,
                      p.orientation.w, p.orientation.x, p.orientation.y, p.orientation.z)
                with lock:
                    state["robot_pose"] = rp
                    state["clock"] = t
                    state["truth_log"].append((t, rp))
                return

    def on_imu(msg):
        t = _gz_stamp(msg)
        la = msg.linear_acceleration
        av = msg.angular_velocity
        with lock:
            state["imu_buf"].append((t, la.x, la.y, la.z, av.x, av.y, av.z))
            if t > state["clock"]:
                state["clock"] = t

    def on_joints(msg):
        t = _gz_stamp(msg)
        jm = {j.name.rsplit("::", 1)[-1]: (j.axis1.position, j.axis1.velocity) for j in msg.joint}
        if all(n in jm for n in JOINTS):
            entry = (t, jm[JOINTS[0]][0], jm[JOINTS[1]][0], jm[JOINTS[0]][1], jm[JOINTS[1]][1])
            with lock:
                state["joints"] = entry
                state["wheel_log"].append(entry)

    def on_rear_contact(msg):
        t = _gz_stamp(msg)
        hit = bool(msg.contact)
        with lock:
            state["rear_hit"] = hit
            if hit:
                state["rear_contact_log"].append(t)

    node.subscribe(pose_v_pb2.Pose_V, f"{WORLD}/pose/info", on_pose)
    node.subscribe(imu_pb2.IMU, f"{ROBOT}/imu", on_imu)
    node.subscribe(model_pb2.Model, f"{ROBOT}/joints", on_joints)
    node.subscribe(contacts_pb2.Contacts, f"{ROBOT}/contacts/rear_bracket", on_rear_contact)
    node.subscribe(contacts_pb2.Contacts, f"{ROBOT}/contacts/deck", on_rear_contact)

    try:
        deadline = time.monotonic() + 30.0
        while True:
            with lock:
                ready = (
                    state["clock"] > 0.05
                    and state["robot_pose"] is not None
                    and len(state["imu_buf"]) > 0
                    and state["joints"] is not None
                )
            if ready:
                break
            if time.monotonic() > deadline or gz_proc.poll() is not None:
                raise RuntimeError(f"Gazebo wheelie server failed to start for {scenario}/{controller}")
            time.sleep(0.01)

        tracker = WheelieStateTracker(track_m=spec.WHEEL_TRACK_M)
        if gyro_zero and gyro_cal_s > 0.0:
            with lock:
                t_cal0 = state["clock"]
                cal_batch = list(state["imu_buf"])
                state["imu_buf"].clear()
            for _t_i, _ax, _ay, _az, gx_c, gy_c, gz_c in cal_batch:
                tracker.calibrate_rest_gyro(gx_c, gy_c, gz_c)
            cal_deadline = time.monotonic() + 15.0
            while True:
                with lock:
                    now_c = state["clock"]
                    batch_c = list(state["imu_buf"])
                    state["imu_buf"].clear()
                for _t_i, _ax, _ay, _az, gx_c, gy_c, gz_c in batch_c:
                    tracker.calibrate_rest_gyro(gx_c, gy_c, gz_c)
                if now_c - t_cal0 >= gyro_cal_s and tracker._gyro_cal_n >= 10:
                    break
                if time.monotonic() > cal_deadline or gz_proc.poll() is not None:
                    break
                time.sleep(0.002)

        with lock:
            t_start = state["clock"]
            imu0 = state["imu_buf"][-1] if state["imu_buf"] else (t_start, 0.0, 0.0, 9.80665, 0.0, 0.0, 0.0)
            j0 = state["joints"]
            state["imu_buf"].clear()
            state["truth_log"].clear()
            state["wheel_log"].clear()
            state["rear_contact_log"].clear()

        custom_net = None
        if weights is not None:
            from firmware.core.explore_policy_fp32 import TinyMLPFP32
            custom_net = TinyMLPFP32(10, int(weights["n_hid"]), 2, [float(v) for v in weights["params"]])
        phase_state: dict = {}
        last_imu_t = imu0[0]
        sfz_ema = imu0[3]
        sfx_acc = sfy_acc = prate_acc = gz_acc = vib_sq_acc = 0.0
        imu_n = 0
        prev_ql, prev_qr = j0[1], j0[2]
        next_ctrl_t = t_start
        last_ctrl_t = t_start - 0.02
        ctrl_ticks = 0

        wall_deadline = time.monotonic() + duration_s * 6.0 + 30.0
        while True:
            if time.monotonic() > wall_deadline:
                raise TimeoutError(f"Gazebo wheelie episode timed out: {scenario}/{controller}")
            with lock:
                now = state["clock"]
                imu_batch = list(state["imu_buf"])
                state["imu_buf"].clear()
                j_now = state["joints"]

            for t_i, ax, ay, az, gx_in, gy_in, gz_in in imu_batch:
                dt_i = _clamp(t_i - last_imu_t, 0.001, 0.05)
                last_imu_t = t_i
                _gx, gy, gz = tracker.remove_gyro_bias(gx_in, gy_in, gz_in)
                prate = -gy  # positive = nose up
                tracker.update_imu_200hz(ax, az, prate, gz, dt=dt_i)
                sfx_acc += ax
                sfy_acc += ay
                prate_acc += prate
                gz_acc += gz
                sfz_ema = 0.70 * sfz_ema + 0.30 * az
                vib = abs(az - sfz_ema) / 9.80665
                vib_sq_acc += vib * vib
                imu_n += 1

            elapsed = now - t_start
            if elapsed >= duration_s:
                break

            if now >= next_ctrl_t - 1e-6:
                dt_c = _clamp(now - last_ctrl_t, 0.005, 0.08)
                last_ctrl_t = now
                next_ctrl_t += 0.02
                if now - next_ctrl_t > 0.04:
                    next_ctrl_t = now + 0.02
                ctrl_ticks += 1

                ql, qr = j_now[1], j_now[2]
                v_l = (ql - prev_ql) * spec.WHEEL_RADIUS_M / dt_c
                v_r = (qr - prev_qr) * spec.WHEEL_RADIUS_M / dt_c
                prev_ql, prev_qr = ql, qr

                inv_n = 1.0 / max(1, imu_n)
                sfx_m = sfx_acc * inv_n if imu_n else 0.0
                sfy_m = sfy_acc * inv_n if imu_n else 0.0
                prate_m = prate_acc * inv_n if imu_n else 0.0
                gz_m = gz_acc * inv_n if imu_n else 0.0
                imu_hf_vib = math.sqrt(vib_sq_acc * inv_n) if imu_n else 0.0
                sfx_acc = sfy_acc = prate_acc = gz_acc = vib_sq_acc = 0.0
                imu_n = 0

                target_pitch, w_req, v_hint = wheelie_outer_reference(
                    scenario, elapsed, tracker, phase_state, bar_x_m=CURB_HOP_BAR_X_M
                )
                u_l, u_r, _uv, _uw, feats = tracker.step(
                    mode=WHEELIE_MODE_STOCK,
                    v_l=v_l,
                    v_r=v_r,
                    sf_x=sfx_m,
                    sf_y=sfy_m,
                    pitch_rate=prate_m,
                    gyro_z=gz_m,
                    imu_hf_vib=imu_hf_vib,
                    target_pitch=target_pitch,
                    w_req=w_req,
                    v_req_hint=v_hint,
                    dt=dt_c,
                )
                if custom_net is not None and controller != "open_loop":
                    out_nn = custom_net.forward(feats)
                    uv_c = math.tanh(_clamp(out_nn[0], -12.0, 12.0))
                    uw_c = math.tanh(_clamp(out_nn[1], -12.0, 12.0))
                    tracker.prev_v = uv_c
                    u_l = _clamp(uv_c - uw_c, -1.0, 1.0)
                    u_r = _clamp(uv_c + uw_c, -1.0, 1.0)

                if controller == "open_loop":
                    if scenario == "gz_stock_dynamic_wheelie":
                        u_l = u_r = 1.0 if elapsed < 1.50 else 0.0
                    else:
                        u_l = u_r = 0.45 if elapsed < 2.60 else 0.0

                for pub, duty in zip(pubs, (u_l, u_r)):
                    if motor_mode == "duty":
                        cmd = 0.0 if abs(duty) < 1e-4 else _clamp(duty, -1.0, 1.0)
                    else:
                        cmd = 0.0 if abs(duty) < 1e-4 else duty * WHEELIE_DUTY_TO_RAD_S
                    pub.publish(double_pb2.Double(data=cmd))

            time.sleep(0.002)

        with lock:
            truth = list(state["truth_log"])
            wheels = list(state["wheel_log"])
            rear_hits = list(state["rear_contact_log"])

        if len(truth) < 5 or len(wheels) < 5:
            raise RuntimeError(f"Insufficient Gazebo samples for {scenario}/{controller}")

        times = np.array([t for t, _ in truth], dtype=np.float64)
        poses = np.array([p for _, p in truth], dtype=np.float64)
        w, x, y, z = poses[:, 3:].T
        up_x = 2.0 * (x * z - w * y)
        up_z = 1.0 - 2.0 * (x * x + y * y)
        pitch = np.arcsin(np.clip(up_x, -1.0, 1.0))
        pitch_deg = np.degrees(pitch)
        yaw = np.unwrap(np.arctan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z)))
        roll_deg = np.degrees(np.arctan2(2.0 * (w * x + y * z), 1.0 - 2.0 * (x * x + y * y)))
        axle_z = poses[:, 2]
        caster_clear_m = (
            axle_z
            + up_x * spec.CASTER_X_M
            + up_z * (spec.CASTER_RADIUS_M - spec.WHEEL_RADIUS_M)
            - spec.CASTER_RADIUS_M
        )
        caster_clear_mm = caster_clear_m * 1000.0

        # Slip relative to forward ground speed (identical to bench.py)
        axle_vx = np.gradient(poses[:, 0], times)
        pitch_rate = np.gradient(pitch, times)
        wt = np.array([row[0] for row in wheels], dtype=np.float64)
        w_l_v = np.array([row[3] for row in wheels], dtype=np.float64)
        w_r_v = np.array([row[4] for row in wheels], dtype=np.float64)
        tread_l = np.interp(times, wt, w_l_v) * spec.WHEEL_RADIUS_M
        tread_r = np.interp(times, wt, w_r_v) * spec.WHEEL_RADIUS_M
        expected_v = axle_vx + pitch_rate * spec.WHEEL_RADIUS_M
        slip = np.maximum(np.abs(tread_l - expected_v), np.abs(tread_r - expected_v))

        # Rear slams: rear_bracket/deck floor contacts while pitched nose-up (> 12 deg)
        rear_hit_mask = np.zeros(len(times), dtype=bool)
        if rear_hits:
            rh = np.array(rear_hits, dtype=np.float64)
            idx = np.clip(np.searchsorted(rh, times), 0, len(rh) - 1)
            idx_prev = np.maximum(0, idx - 1)
            dt_hit = np.minimum(np.abs(rh[idx] - times), np.abs(rh[idx_prev] - times))
            rear_hit_mask = (dt_hit <= 0.015) & (pitch_deg > 12.0)
        # Count distinct slam events (rising edges of rear_hit_mask)
        rear_slams = int(np.sum(rear_hit_mask & ~np.roll(rear_hit_mask, 1))) if np.any(rear_hit_mask) else 0
        if rear_hit_mask[0]:
            rear_slams = max(1, rear_slams)

        dt_arr = np.diff(times, prepend=times[0])
        hover_mask = (caster_clear_m > 0.003) & (~rear_hit_mask)
        band_mask = hover_mask & (pitch_deg >= 10.0) & (pitch_deg <= 21.0)
        hover_s = float(dt_arr[hover_mask].sum())
        band_hover_s = float(dt_arr[band_mask].sum())

        near_bar_mask = np.abs((CURB_HOP_BAR_X_M - 0.06) - poses[:, 0]) < 0.07
        caster_clear_near_bar_mm = (
            float(caster_clear_mm[near_bar_mask].max()) if np.any(near_bar_mask) else 0.0
        )
        max_x_m = float(poses[:, 0].max())
        end_x_m = float(poses[-1, 0])
        cleared_15mm = bool(is_curb and max_x_m >= CURB_HOP_BAR_X_M + 0.15)

        return {
            "scenario": scenario,
            "controller": controller,
            "duration_s": duration_s,
            "max_caster_clear_mm": round(float(caster_clear_mm.max()), 2),
            "caster_clear_near_bar_mm": round(caster_clear_near_bar_mm, 2) if is_curb else None,
            "hover_s": round(hover_s, 3),
            "band_hover_s": round(band_hover_s, 3),
            "max_pitch_deg": round(float(pitch_deg.max()), 2),
            "max_abs_roll_deg": round(float(np.abs(roll_deg).max()), 2),
            "yaw_net_deg": round(float(math.degrees(yaw[-1] - yaw[0])), 2),
            "peak_slip_m_s": round(float(slip.max()), 3),
            "slip_p95_m_s": round(float(np.percentile(slip, 95)), 3),
            "rear_slams": rear_slams,
            "rear_contact_ms": round(float(dt_arr[rear_hit_mask].sum() * 1000.0), 1),
            "max_x_m": round(max_x_m, 3),
            "end_x_m": round(end_x_m, 3),
            "cleared_15mm_bar": cleared_15mm if is_curb else None,
            "ctrl_ticks": ctrl_ticks,
            "motor_mode": motor_mode,
            "gyro_zero": gyro_zero,
        }
    finally:
        for pub in pubs:
            try:
                pub.publish(double_pb2.Double(data=0.0))
            except Exception:
                pass
        for topic in (
            f"{WORLD}/pose/info",
            f"{ROBOT}/imu",
            f"{ROBOT}/joints",
            f"{ROBOT}/contacts/rear_bracket",
            f"{ROBOT}/contacts/deck",
        ):
            try:
                node.unsubscribe(topic)
            except Exception:
                pass
        gz_proc.terminate()
        try:
            gz_proc.wait(timeout=5)
        except subprocess.TimeoutExpired:
            gz_proc.kill()
            gz_proc.wait(timeout=5)


def _in_container_entry(
    part: str,
    scenarios: list[str],
    out_json: Path,
    work_dir: Path,
    seed: int,
    *,
    motor_mode: str = "pid",
    gyro_zero: bool = False,
    gyro_cal_s: float = 0.20,
    ball_radius: float = BALL_RADIUS_M,
    ball_mass: float = BALL_MASS_KG,
    ball_mu: float = BALL_MU,
    ball_inertia: float | None = None,
    caster_profile: str = "stock",
    duty_gain: float = 1.0,
    controllers: list[str] | None = None,
    weights: dict | None = None,
) -> None:
    """Execute one container batch (`ball` or `wheelie`) and write JSON results."""
    work_dir.mkdir(parents=True, exist_ok=True)
    out: dict[str, dict] = {}
    if part == "ball":
        ctrls = controllers if controllers else list(BALL_CONTROLLERS)
        for sc in scenarios:
            out[sc] = {}
            for ctrl in ctrls:
                res = _run_gz_ball_episode_in_container(
                    sc,
                    ctrl,
                    work_dir,
                    seed,
                    motor_mode=motor_mode,
                    gyro_zero=gyro_zero,
                    gyro_cal_s=gyro_cal_s,
                    ball_radius=ball_radius,
                    ball_mass=ball_mass,
                    ball_mu=ball_mu,
                    ball_inertia=ball_inertia,
                    caster_profile=caster_profile,
                    duty_gain=duty_gain,
                    weights=weights if ctrl == "ball_steer_fp32" else None,
                )
                out[sc][ctrl] = res
                print(
                    f"  [Gazebo Ball {motor_mode}{'+gz' if gyro_zero else ''} R={ball_radius*2000:.0f}mm | {sc:24s} | {ctrl:16s}] "
                    f"surv={res['surv_s']:4.2f}/{res['duration_s']:.1f}s ({res['surv_pct']:5.1f}%) "
                    f"tilt={res['max_tilt_deg']:5.1f}deg dx={res['ball_dx_m']:+.3f}m "
                    f"disp={res['ball_disp_m']:.3f}m yaw_span={res['yaw_span_deg']:4.1f}deg "
                    f"end={res['end_reason']}",
                    flush=True,
                )
    else:
        ctrls = controllers if controllers else list(WHEELIE_CONTROLLERS)
        for sc in scenarios:
            out[sc] = {}
            for ctrl in ctrls:
                res = _run_gz_wheelie_episode_in_container(
                    sc,
                    ctrl,
                    work_dir,
                    seed,
                    motor_mode=motor_mode,
                    gyro_zero=gyro_zero,
                    gyro_cal_s=gyro_cal_s,
                    weights=weights if ctrl == "wheelie_fp32" else None,
                )
                out[sc][ctrl] = res
                extra = f" cleared={res['cleared_15mm_bar']} near_bar={res['caster_clear_near_bar_mm']}mm" if sc == "gz_stock_curb_hop_15mm" else ""
                print(
                    f"  [Gazebo Wheelie {motor_mode}{'+gz' if gyro_zero else ''} | {sc:24s} | {ctrl:12s}] "
                    f"clr={res['max_caster_clear_mm']:5.1f}mm hov={res['hover_s']:.3f}s "
                    f"band={res['band_hover_s']:.3f}s pitch={res['max_pitch_deg']:4.1f}deg "
                    f"slip95={res['slip_p95_m_s']:.3f}m/s peak_slip={res['peak_slip_m_s']:.3f}m/s "
                    f"slams={res['rear_slams']} max_x={res['max_x_m']:.3f}m{extra}",
                    flush=True,
                )
    out_json.parent.mkdir(parents=True, exist_ok=True)
    out_json.write_text(json.dumps(out, indent=2), encoding="utf-8")


# ---------------------------------------------------------------------------
# Host orchestrator: parallel Podman containers with isolated GZ_PARTITION
# ---------------------------------------------------------------------------

def _run_container_batch(
    tag: str,
    part: str,
    scenarios: list[str],
    out_dir: Path,
    seed: int,
    *,
    image: str = IMAGE,
    motor_mode: str = "pid",
    gyro_zero: bool = False,
    gyro_cal_s: float = 0.20,
    ball_radius: float = BALL_RADIUS_M,
    ball_mass: float = BALL_MASS_KG,
    ball_mu: float = BALL_MU,
    ball_inertia: float | None = None,
    caster_profile: str = "stock",
    duty_gain: float = 1.0,
    controllers: list[str] | None = None,
    weights: dict | None = None,
) -> dict:
    """Run one isolated Gazebo container batch cleanly."""
    bdir = out_dir / tag
    bdir.mkdir(parents=True, exist_ok=True)
    res_file = bdir / "batch_results.json"
    res_file.unlink(missing_ok=True)
    cname = f"openmbot-ball-s2s-{tag}-{os.getpid()}-{int(time.time() * 100) % 100000}"
    domain_id = 40 + (abs(hash(cname)) % 120)
    sc_arg = ",".join(scenarios)

    extra_args = (
        f" --motor-mode {motor_mode}"
        f" --gyro-cal-s {gyro_cal_s}"
        f" --ball-radius {ball_radius}"
        f" --ball-mass {ball_mass}"
        f" --ball-mu {ball_mu}"
        f" --caster-profile {caster_profile}"
        f" --duty-gain {duty_gain}"
    )
    if ball_inertia is not None:
        extra_args += f" --ball-inertia {ball_inertia}"
    if gyro_zero:
        extra_args += " --gyro-zero"
    if controllers:
        extra_args += f" --controllers {','.join(controllers)}"
    if weights is not None:
        wpath = bdir / "weights.json"
        wpath.write_text(json.dumps(weights), encoding="utf-8")
        extra_args += " --weights-json /data/weights.json"

    cmd = [
        "podman", "run", "--rm", "--name", cname,
        "--security-opt", "label=disable",
        "-e", f"GZ_PARTITION={cname}",
        "-e", f"ROS_DOMAIN_ID={domain_id}",
        "-e", "PYTHONPATH=/work",
        "-v", f"{ROOT}:/work:ro",
        "-v", f"{bdir}:/data",
        "-w", "/work",
        image,
        "bash", "-c",
        (
            f"source /opt/ros/jazzy/setup.bash && "
            f"python3 -m sim.gazebo.ball_sim2sim --in-container {part} "
            f"--scenarios {sc_arg} --work-dir /data --json /data/batch_results.json --seed {seed}"
            f"{extra_args}"
        ),
    ]
    proc = subprocess.run(cmd, capture_output=True, text=True, timeout=360)
    if proc.stdout:
        print(proc.stdout.rstrip(), flush=True)
    # Handle gz-transport exit-139 cleanly on Python shutdown (same pattern as sim2sim_fp32_validate.py)
    if not res_file.exists() or proc.returncode not in (0, 139):
        raise RuntimeError(
            f"Gazebo container batch {tag} failed (rc={proc.returncode}):\n"
            f"STDOUT:\n{proc.stdout[-800:]}\nSTDERR:\n{proc.stderr[-800:]}"
        )
    return json.loads(res_file.read_text(encoding="utf-8"))


def main() -> None:
    ap = argparse.ArgumentParser(
        description="Zero-shot MuJoCo -> Gazebo Harmonic/DART Ball & Wheelie Sim2Sim Validation"
    )
    ap.add_argument("--in-container", choices=("ball", "wheelie"), default=None)
    ap.add_argument("--scenarios", default="")
    ap.add_argument("--controllers", default="")
    ap.add_argument("--work-dir", type=Path, default=Path("/tmp/openmbot_gazebo_ball_s2s"))
    ap.add_argument("--json", type=Path, default=Path("/tmp/openmbot_gazebo_ball_s2s/results.json"))
    ap.add_argument("--seed", type=int, default=42)
    ap.add_argument("--image", default=IMAGE)
    ap.add_argument("--motor-mode", choices=("pid", "duty"), default="pid")
    ap.add_argument("--gyro-zero", action="store_true")
    ap.add_argument("--gyro-cal-s", type=float, default=0.20)
    ap.add_argument("--ball-radius", type=float, default=BALL_RADIUS_M)
    ap.add_argument("--ball-mass", type=float, default=BALL_MASS_KG)
    ap.add_argument("--ball-mu", type=float, default=BALL_MU)
    ap.add_argument("--ball-inertia", type=float, default=None)
    ap.add_argument("--caster-profile", default="stock")
    ap.add_argument("--duty-gain", type=float, default=1.0)
    ap.add_argument("--weights-json", type=Path, default=None)
    args = ap.parse_args()

    weights = json.loads(args.weights_json.read_text(encoding="utf-8")) if args.weights_json else None
    ctrl_list = [c.strip() for c in args.controllers.split(",") if c.strip()] or None

    if args.in_container is not None:
        sc_list = [s.strip() for s in args.scenarios.split(",") if s.strip()]
        if not sc_list:
            sc_list = list(BALL_SCENARIOS if args.in_container == "ball" else WHEELIE_SCENARIOS)
        _in_container_entry(
            args.in_container,
            sc_list,
            args.json,
            args.work_dir,
            args.seed,
            motor_mode=args.motor_mode,
            gyro_zero=args.gyro_zero,
            gyro_cal_s=args.gyro_cal_s,
            ball_radius=args.ball_radius,
            ball_mass=args.ball_mass,
            ball_mu=args.ball_mu,
            ball_inertia=args.ball_inertia,
            caster_profile=args.caster_profile,
            duty_gain=args.duty_gain,
            controllers=ctrl_list,
            weights=weights,
        )
        return

    args.work_dir.mkdir(parents=True, exist_ok=True)
    # Also emit canonical reference SDFs for inspection/verification
    build_ball_world_sdf(
        args.work_dir / "ball_world.sdf",
        ball_radius=args.ball_radius,
        ball_mass=args.ball_mass,
    )
    build_wheelie_world_sdf(args.work_dir / "wheelie_world.sdf", curb_height_m=CURB_HOP_BAR_H_M)

    print(
        f"Running MuJoCo -> Gazebo Harmonic/DART Ball & Wheelie Sim2Sim Pass "
        f"(image={args.image}, motor_mode={args.motor_mode}, gyro_zero={args.gyro_zero}, "
        f"ball_R={args.ball_radius}m, 3 parallel isolated containers)...",
        flush=True,
    )
    t0 = time.monotonic()
    with ThreadPoolExecutor(max_workers=3) as ex:
        f_ball_a = ex.submit(
            _run_container_batch,
            "ball_flat",
            "ball",
            ["gz_ball_hold", "gz_ball_straight_steer"],
            args.work_dir,
            args.seed,
            image=args.image,
            motor_mode=args.motor_mode,
            gyro_zero=args.gyro_zero,
            gyro_cal_s=args.gyro_cal_s,
            ball_radius=args.ball_radius,
            ball_mass=args.ball_mass,
            controllers=ctrl_list,
            weights=weights,
        )
        f_ball_b = ex.submit(
            _run_container_batch,
            "ball_steer_terrain",
            "ball",
            ["gz_ball_curved_steer", "gz_ball_terrain_5deg_bar"],
            args.work_dir,
            args.seed,
            image=args.image,
            motor_mode=args.motor_mode,
            gyro_zero=args.gyro_zero,
            gyro_cal_s=args.gyro_cal_s,
            ball_radius=args.ball_radius,
            ball_mass=args.ball_mass,
            controllers=ctrl_list,
            weights=weights,
        )
        f_wheelie = ex.submit(
            _run_container_batch,
            "wheelie",
            "wheelie",
            list(WHEELIE_SCENARIOS),
            args.work_dir,
            args.seed,
            image=args.image,
            motor_mode=args.motor_mode,
            gyro_zero=args.gyro_zero,
            gyro_cal_s=args.gyro_cal_s,
            controllers=ctrl_list,
            weights=weights,
        )
        ball_a = f_ball_a.result()
        ball_b = f_ball_b.result()
        wheelie_res = f_wheelie.result()

    ball_res = {**ball_a, **ball_b}
    pose_info = compute_ball_crown_pose(ball_radius=args.ball_radius)
    summary = {
        "elapsed_s": round(time.monotonic() - t0, 1),
        "seed": args.seed,
        "image": args.image,
        "motor_mode": args.motor_mode,
        "gyro_zero": args.gyro_zero,
        "physics": {
            "ball_radius_m": args.ball_radius,
            "ball_mass_kg": args.ball_mass,
            "ball_inertia_kg_m2": round(thin_shell_inertia(args.ball_mass, args.ball_radius), 8),
            "ball_kp_n_m": BALL_KP,
            "ball_kd_ns_m": BALL_KD,
            "ball_mu": BALL_MU,
            "crown_eq_pitch_deg": round(math.degrees(pose_info["nose_up_pitch_rad"]), 3),
            "ball_duty_to_rad_s": round(BALL_DUTY_TO_RAD_S, 4),
            "wheelie_duty_to_rad_s": round(WHEELIE_DUTY_TO_RAD_S, 4),
            "curb_hop_bar_h_m": CURB_HOP_BAR_H_M,
            "terrain_bar_h_m": TERRAIN_BAR_H_M,
            "terrain_ramp_deg": TERRAIN_RAMP_ANGLE_DEG,
        },
        "part1_ball": ball_res,
        "part2_wheelie": wheelie_res,
    }
    args.json.parent.mkdir(parents=True, exist_ok=True)
    args.json.write_text(json.dumps(summary, indent=2), encoding="utf-8")
    print(f"\nSaved Gazebo Ball & Wheelie sim2sim results to {args.json} ({summary['elapsed_s']} s)")


if __name__ == "__main__":
    main()
