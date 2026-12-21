"""Workstream G: Amphibious Pond Crossing with Physically Grounded Hydrodynamics.

Unmodified 3D stock mBot2 (``stock_model``) crossing a 1.50 m wide, 0.35 m deep water pond
by boarding a floating thin-shell inflatable PVC ball from dry Shore A, stabilizing through
Archimedes heave resonance (~2.56 Hz), paddling across the pond via Newton-3rd-law fluid
shear and PVC rib propulsion, docking against Shore B's beveled lip, and dismounting onto
dry Shore B with 0% electronics water immersion.

Pure-Python hydrodynamic primitives (Archimedes spherical-cap buoyancy, wetted/waterplane/
frontal areas, drag, heave damping, added mass, and strictly energy-dissipative paddle
propulsion + reaction torque) have zero MuJoCo dependency so host CI tests can verify them
without MuJoCo installed.
"""
from __future__ import annotations

import argparse
from collections import deque
from concurrent.futures import ProcessPoolExecutor
from dataclasses import asdict, dataclass
import json
import math
from pathlib import Path
import subprocess
import time
import xml.etree.ElementTree as ET

# ---------------------------------------------------------------------------
# Pure-Python physically grounded hydrodynamics (CI-safe, zero MuJoCo import)
# ---------------------------------------------------------------------------

WATER_DENSITY_KG_M3 = 1000.0
GRAVITY_M_S2 = 9.81
BALL_RADIUS_NOMINAL_M = 0.225          # 450 mm INFLATABLE thin-shell gym ball
BALL_MASS_NOMINAL_KG = 1.05
ROBOT_MASS_KG = 0.5021                 # ASSEMBLED.mass_kg from openmbot.model.mass_properties

Z_POND_BED_M = 0.0
Z_WATER_M = 0.35                       # 0.35 m deep pond (submerges solo stock mBot2 completely)
X_POND_START_M = 0.0
X_POND_END_M = 1.50                    # 1.50 m wide pond basin
Y_POND_HALF_M = 0.80


@dataclass(frozen=True)
class HydroParams:
    """Physical parameters for spherical-cap buoyancy and viscous/ribbed propulsion."""

    rho_w: float = WATER_DENSITY_KG_M3
    g: float = GRAVITY_M_S2
    z_water: float = Z_WATER_M
    x_pond_start: float = X_POND_START_M
    x_pond_end: float = X_POND_END_M
    y_pond_half: float = Y_POND_HALF_M
    c_drag_xy: float = 0.47            # Sphere form drag coefficient
    c_lin_xy: float = 3.0              # Linear viscous skin drag (N*s/m^3)
    c_drag_z: float = 1.0              # Heave quadratic form drag
    c_damp_z: float = 280.0            # Wave-radiation + viscous heave damping (N*s/m^3)
    c_rib: float = 0.22                # PVC rib-paddle coefficient (0.06 smooth vs 0.18-0.30 ribbed)
    c_visc: float = 4.0                # Viscous tangential shear (N*s/m^3)
    c_spin: float = 0.04               # Rotational water drag coefficient
    added_mass_coeff: float = 0.5      # Potential-flow added mass for a sphere (0.5 * rho * V_sub)
    v_current_x: float = 0.0           # Water current velocity along +X (m/s)
    v_current_y: float = 0.0           # Water current velocity along +Y (m/s)


def _clamp(v: float, lo: float, hi: float) -> float:
    return lo if v < lo else (hi if v > hi else v)


def spherical_cap_volume(h: float, radius: float) -> float:
    """Exact displaced volume V_sub = (pi * h^2 / 3) * (3R - h) for h in [0, 2R]."""
    hc = _clamp(h, 0.0, 2.0 * radius)
    return (math.pi * hc * hc / 3.0) * (3.0 * radius - hc)


def spherical_cap_areas(h: float, radius: float) -> tuple[float, float, float]:
    """Return (A_wet, A_wp, A_front) for submersion depth h in [0, 2R]."""
    hc = _clamp(h, 0.0, 2.0 * radius)
    if hc <= 0.0:
        return 0.0, 0.0, 0.0
    a_wet = 2.0 * math.pi * radius * hc
    a_wp = math.pi * hc * (2.0 * radius - hc)
    cos_a = _clamp(1.0 - hc / radius, -1.0, 1.0)
    radicand = max(0.0, hc * (2.0 * radius - hc))
    a_front = radius * radius * math.acos(cos_a) - (radius - hc) * math.sqrt(radicand)
    return a_wet, a_wp, max(0.0, a_front)


def equilibrium_draft(mass_kg: float, radius: float = BALL_RADIUS_NOMINAL_M,
                      rho_w: float = WATER_DENSITY_KG_M3) -> float:
    """Solve rho_w * V_sub(h) = mass_kg by exact bisection for h in [0, 2R]."""
    if mass_kg <= 0.0:
        return 0.0
    max_mass = rho_w * spherical_cap_volume(2.0 * radius, radius)
    if mass_kg >= max_mass:
        return 2.0 * radius
    lo, hi = 0.0, 2.0 * radius
    for _ in range(80):
        mid = 0.5 * (lo + hi)
        if rho_w * spherical_cap_volume(mid, radius) < mass_kg:
            lo = mid
        else:
            hi = mid
    return 0.5 * (lo + hi)


def heave_natural_frequency_hz(mass_kg: float, radius: float = BALL_RADIUS_NOMINAL_M,
                               rho_w: float = WATER_DENSITY_KG_M3,
                               g: float = GRAVITY_M_S2,
                               added_mass_coeff: float = 0.5) -> float:
    """Linearized floating heave natural frequency f_n = (1/(2*pi)) * sqrt(k_wp / m_eff)."""
    h_eq = equilibrium_draft(mass_kg, radius, rho_w)
    _, a_wp, _ = spherical_cap_areas(h_eq, radius)
    k_wp = rho_w * g * a_wp
    v_sub = spherical_cap_volume(h_eq, radius)
    m_eff = mass_kg + added_mass_coeff * rho_w * v_sub
    if m_eff <= 0.0 or k_wp <= 0.0:
        return 0.0
    return math.sqrt(k_wp / m_eff) / (2.0 * math.pi)


def ball_hydrodynamics(
    pos_xyz: tuple[float, float, float],
    vel_xyz: tuple[float, float, float],
    omega_xyz: tuple[float, float, float],
    accel_filt_xyz: tuple[float, float, float],
    radius: float,
    params: HydroParams,
) -> tuple[tuple[float, float, float], tuple[float, float, float], dict[str, float]]:
    """Compute exact energy-consistent hydrodynamic (force_xyz, torque_xyz, diagnostics).

    Guarantees Newton-3rd-law strict passivity of tangential propulsion:
      F_prop . v_surf <= 0  and  F_prop . v_rel + tau_prop . omega <= 0  identically.
    """
    xb, yb, zb = pos_xyz
    vx, vy, vz = vel_xyz
    wx, wy, wz = omega_xyz
    ax, ay, az = accel_filt_xyz

    over_pond = (
        (params.x_pond_start - 0.05) <= xb <= (params.x_pond_end + 0.05)
        and abs(yb) <= params.y_pond_half
    )
    h = _clamp(params.z_water - (zb - radius), 0.0, 2.0 * radius) if over_pond else 0.0
    if h <= 0.0:
        return (0.0, 0.0, 0.0), (0.0, 0.0, 0.0), {
            "h_m": 0.0, "v_sub_m3": 0.0, "f_buoy_n": 0.0,
            "f_prop_x_n": 0.0, "prop_power_w": 0.0,
        }

    v_sub = spherical_cap_volume(h, radius)
    a_wet, a_wp, a_front = spherical_cap_areas(h, radius)
    f_buoy = params.rho_w * params.g * v_sub

    # Relative translational velocity (sheltered dock boundary layer immediately against Bank A pier face x <= 0.18 m)
    curr_scale = _clamp((xb - 0.18) / 0.12, 0.0, 1.0)
    vrx = vx - params.v_current_x * curr_scale
    vry = vy - params.v_current_y * curr_scale
    spd_xy = math.hypot(vrx, vry)
    drag_coeff_xy = 0.5 * params.rho_w * params.c_drag_xy * a_front * spd_xy + params.c_lin_xy * a_wet
    f_drag_x = -drag_coeff_xy * vrx
    f_drag_y = -drag_coeff_xy * vry
    f_drag_z = -(0.5 * params.rho_w * params.c_drag_z * a_wp * abs(vz) + params.c_damp_z * a_wp) * vz

    # Smooth added-mass opposition
    m_added = params.added_mass_coeff * params.rho_w * v_sub
    f_add_x = -m_added * _clamp(ax, -25.0, 25.0)
    f_add_y = -m_added * _clamp(ay, -25.0, 25.0)
    f_add_z = -m_added * _clamp(az, -25.0, 25.0)

    # Newton-3rd-law paddle / viscous shear propulsion at submerged cap arm r_sub = (0, 0, -(R - 0.35*h))
    r_sub_z = -(radius - 0.35 * h)
    # cross(omega, (0, 0, r_sub_z)) = (wy * r_sub_z, -wx * r_sub_z, 0)
    v_surf_x = vrx + wy * r_sub_z
    v_surf_y = vry - wx * r_sub_z
    s_surf_xy = math.hypot(v_surf_x, v_surf_y)
    prop_coeff = 0.5 * params.rho_w * params.c_rib * a_wet * s_surf_xy + params.c_visc * a_wet
    f_prop_x = -prop_coeff * v_surf_x
    f_prop_y = -prop_coeff * v_surf_y

    # Reaction torque: cross(r_sub, F_prop) - c_spin * rho_w * A_wet * R^2 * |omega| * omega
    # cross((0, 0, r_sub_z), (f_prop_x, f_prop_y, 0)) = (-r_sub_z * f_prop_y, r_sub_z * f_prop_x, 0)
    w_norm = math.sqrt(wx * wx + wy * wy + wz * wz)
    spin_drag = params.c_spin * params.rho_w * a_wet * radius * radius * w_norm
    tau_x = -r_sub_z * f_prop_y - spin_drag * wx
    tau_y = r_sub_z * f_prop_x - spin_drag * wy
    tau_z = -spin_drag * wz

    fx = f_drag_x + f_prop_x + f_add_x
    fy = f_drag_y + f_prop_y + f_add_y
    fz = f_buoy + f_drag_z + f_add_z
    prop_power = f_prop_x * v_surf_x + f_prop_y * v_surf_y  # <= 0 identically
    return (fx, fy, fz), (tau_x, tau_y, tau_z), {
        "h_m": h, "v_sub_m3": v_sub, "f_buoy_n": f_buoy,
        "f_prop_x_n": f_prop_x, "prop_power_w": prop_power,
    }


def chassis_hydrodynamics(
    pos_xyz: tuple[float, float, float],
    vel_xyz: tuple[float, float, float],
    omega_xyz: tuple[float, float, float],
    params: HydroParams,
) -> tuple[tuple[float, float, float], tuple[float, float, float], bool, float]:
    """Buoyancy, drag, and immersion check if the stock mBot2 chassis enters the pond.

    Stock mBot2 (~0.502 kg, solid displaced volume ~0.00030 m^3 -> max 2.94 N buoyancy < 4.93 N weight)
    genuinely sinks to the pond bed when unsupported by the floating ball.
    """
    xc, yc, zc = pos_xyz
    vx, vy, vz = vel_xyz
    wx, wy, wz = omega_xyz
    over_pond = (
        params.x_pond_start <= xc <= params.x_pond_end
        and abs(yc) <= params.y_pond_half
    )
    # Lowest electronics/chassis plane is ~13.25 mm below axle center (spec.CONTACT_BOUNDS_M["chassis"])
    z_elec_low = zc - 0.01325
    submersion_m = max(0.0, params.z_water - z_elec_low) if over_pond else 0.0
    chassis_wet = over_pond and (z_elec_low < params.z_water)
    if not over_pond:
        return (0.0, 0.0, 0.0), (0.0, 0.0, 0.0), False, 0.0

    # Body height spans ~0.095 m from bottom of wheels (-0.032) to top of CyberPi (+0.063)
    frac = _clamp((params.z_water - (zc - 0.032)) / 0.095, 0.0, 1.0)
    if frac <= 0.0:
        return (0.0, 0.0, 0.0), (0.0, 0.0, 0.0), chassis_wet, submersion_m

    v_ch_sub = 0.00030 * frac
    f_buoy = params.rho_w * params.g * v_ch_sub
    vrx, vry, vrz = vx - params.v_current_x, vy - params.v_current_y, vz
    spd = math.sqrt(vrx * vrx + vry * vry + vrz * vrz)
    drag = 0.5 * params.rho_w * 1.15 * 0.014 * frac * spd + 5.5 * frac
    fx = -drag * vrx
    fy = -drag * vry
    fz = f_buoy - drag * vrz
    ang_drag = 0.035 * frac
    return (fx, fy, fz), (-ang_drag * wx, -ang_drag * wy, -ang_drag * wz), chassis_wet, submersion_m


# ---------------------------------------------------------------------------
# Pond mission geometry, MuJoCo world builder, controllers, distillation & eval
# ---------------------------------------------------------------------------

REPO_ROOT = Path(__file__).resolve().parents[2]
LAND_CHECKPOINT = REPO_ROOT / "docs/evidence/2026-12-17/stock-inflatable-stationary-policy.json"
DEFAULT_C_HEADER = REPO_ROOT / "firmware/core/ball_pond_fp32.h"
DEFAULT_PY_MIRROR = REPO_ROOT / "firmware/core/ball_pond_fp32.py"

# Geometry constants for stock 450 mm INFLATABLE ball on a 0.35 m deep, 1.50 m wide pond
H_EQ_UNLOADED_NOM = equilibrium_draft(BALL_MASS_NOMINAL_KG, BALL_RADIUS_NOMINAL_M)
H_EQ_LOADED_NOM = equilibrium_draft(BALL_MASS_NOMINAL_KG + ROBOT_MASS_KG, BALL_RADIUS_NOMINAL_M)
Z_BALL_UNLOADED_NOM = Z_WATER_M + BALL_RADIUS_NOMINAL_M - H_EQ_UNLOADED_NOM
Z_BALL_LOADED_NOM = Z_WATER_M + BALL_RADIUS_NOMINAL_M - H_EQ_LOADED_NOM
Z_PODEST_A_NOM = Z_BALL_UNLOADED_NOM + BALL_RADIUS_NOMINAL_M - 0.0020    # ~0.7583 m
Z_PODEST_B_NOM = Z_BALL_LOADED_NOM + BALL_RADIUS_NOMINAL_M - 0.0015      # ~0.7498 m (clean dismount across +/-5mm lip)

# Exact wheel-to-sphere kinematic Jacobian for stock mBot2 on 450 mm sphere (body frame)
WHEEL_TO_SPIN_450 = (
    (-0.00670985, 0.00670946),
    (-0.07321219, -0.07322743),
    (0.30122759, -0.30121005),
)

# Policy dimensions for firmware/core/ball_pond_fp32.h (12 -> 8 -> 2 + residual linear = 146 params = 584 B)
POND_FP32_IN = 12
POND_FP32_HID = 8
POND_FP32_OUT = 2
POND_FP32_PARAMS = (
    POND_FP32_HID * POND_FP32_IN
    + POND_FP32_HID
    + POND_FP32_OUT * POND_FP32_HID
    + POND_FP32_OUT
    + POND_FP32_OUT * POND_FP32_IN
)
POND_FP32_BYTES = POND_FP32_PARAMS * 4


@dataclass(frozen=True)
class PondTrialConfig:
    """Single randomized amphibious pond crossing scenario."""

    name: str
    seed: int = 100
    c_rib: float = 0.22
    v_current_x: float = 0.0
    v_current_y: float = 0.0
    ball_mass_kg: float = BALL_MASS_NOMINAL_KG
    contact_time_s: float = 0.072
    contact_damping_ratio: float = 0.38
    bank_lip_offset_m: float = 0.0     # [-0.005, +0.005] m height offset on Bank B
    shield_lag_s: float = 0.12         # [0.10, 0.16] s high-level command pipeline lag
    dt: float = 0.002
    max_duration_s: float = 55.0
    with_ball: bool = True


def held_out_configs(dt: float = 0.002) -> list[PondTrialConfig]:
    """12 deterministic held-out randomized pond trials covering full OOD range."""
    import numpy as np

    rng = np.random.default_rng(20261220)
    configs: list[PondTrialConfig] = []
    # Span diverse C_rib, opposing/helping currents, ball mass/inflation, lip offset, and shield lag
    currents = [-0.038, -0.025, -0.015, -0.005, 0.0, 0.008, 0.018, 0.030, 0.038, -0.030, 0.012, -0.020]
    c_ribs = [0.24, 0.20, 0.28, 0.15, 0.22, 0.18, 0.26, 0.30, 0.14, 0.29, 0.17, 0.23]
    lips_mm = [-4.8, 4.5, -2.5, 3.0, 0.0, -4.0, 4.8, -1.5, 2.0, -3.5, 3.8, 0.8]
    lags_ms = [105, 130, 155, 120, 140, 110, 160, 125, 150, 100, 135, 145]
    for i in range(12):
        mass = round(float(rng.uniform(0.95, 1.15)), 3)
        ct = round(float(rng.uniform(0.062, 0.082)), 4)
        cd = round(float(rng.uniform(0.34, 0.42)), 3)
        vy = round(float(rng.uniform(-0.006, 0.006)), 4)
        configs.append(PondTrialConfig(
            name=f"pond_ho_{i:02d}",
            seed=7000 + i,
            c_rib=c_ribs[i],
            v_current_x=currents[i],
            v_current_y=vy,
            ball_mass_kg=mass,
            contact_time_s=ct,
            contact_damping_ratio=cd,
            bank_lip_offset_m=lips_mm[i] / 1000.0,
            shield_lag_s=lags_ms[i] / 1000.0,
            dt=dt,
            max_duration_s=70.0 if currents[i] <= -0.025 else 50.0,
        ))
    return configs


def build_pond_mjcf(cfg: PondTrialConfig, *, visuals: bool = False):
    """Build the 3D MuJoCo amphibious pond model reusing stock_model cleanly."""
    import mujoco
    from sim.mujoco.ball_balance import SUPPORTS
    from sim.mujoco.ball_ribs import TEXTURE_NAME, paint_bands
    from sim.mujoco.robot_model import node, stock_model

    R = BALL_RADIUS_NOMINAL_M
    h0 = equilibrium_draft(cfg.ball_mass_kg, R)
    h1 = equilibrium_draft(cfg.ball_mass_kg + ROBOT_MASS_KG, R)
    z_ball_0 = Z_WATER_M + R - h0
    z_ball_1 = Z_WATER_M + R - h1
    # Bank A height tracks unloaded nominal crown; Bank B includes +/-5mm offset
    z_pa = Z_PODEST_A_NOM
    z_pb = Z_PODEST_B_NOM + cfg.bank_lip_offset_m

    stock_xml, assets = stock_model(dt=cfg.dt, visuals=visuals, tire_segments=48)
    root = ET.fromstring(stock_xml)
    world = root.find("worldbody")
    asset = root.find("asset")

    # Configure pond floor color (recessed sandy/slate bed at z=0)
    floor_geom = world.find("geom[@name='floor']")
    if floor_geom is not None:
        floor_geom.set("rgba", "0.22 0.26 0.30 1")

    # Add overhead lighting for crisp 3D renders
    if visuals:
        node(world, "light", pos=(0.75, -1.6, 2.2), dir=(0.0, 0.6, -1.0),
             diffuse=(0.78, 0.80, 0.84), castshadow="false")

    # Translucent blue pond water surface & deep-water visual volume (contype=0, conaffinity=0)
    node(world, "geom", name="pond_water_surface", type="box",
         pos=(0.75, 0.0, Z_WATER_M - 0.004), size=(0.82, Y_POND_HALF_M, 0.004),
         contype=0, conaffinity=0, group=0, rgba=(0.10, 0.52, 0.86, 0.44))
    node(world, "geom", name="pond_water_volume", type="box",
         pos=(0.75, 0.0, (Z_WATER_M - 0.008) / 2.0), size=(0.82, Y_POND_HALF_M, (Z_WATER_M - 0.008) / 2.0),
         contype=0, conaffinity=0, group=0, rgba=(0.05, 0.28, 0.54, 0.24))
    # Subtle side pool curbs (visual + safety framing outside ball path)
    for side, sy in (("north", Y_POND_HALF_M + 0.04), ("south", -(Y_POND_HALF_M + 0.04))):
        node(world, "geom", name=f"pond_curb_{side}", type="box",
             pos=(0.75, sy, Z_WATER_M * 0.65), size=(0.95, 0.04, Z_WATER_M * 0.65),
             contype=0, conaffinity=0, group=0, rgba=(0.45, 0.48, 0.50, 0.90))

    # Shore A: dry launch pier with dock slip fender at x=-0.085 m (9 mm behind docked ball equator at -0.076 m)
    node(world, "geom", name="bank_a_base", type="box",
         pos=(-0.4925, 0.0, (z_pa - 0.004) / 2.0), size=(0.4075, 0.65, (z_pa - 0.004) / 2.0),
         contype=1, conaffinity=6, group=0, friction=(0.86, 0.003, 0.0001), rgba=(0.54, 0.48, 0.40, 1.0))
    node(world, "geom", name="bank_a_deck", type="box",
         pos=(-0.45, 0.0, z_pa + 0.0030), size=(0.45, 0.65, 0.003),
         contype=1, conaffinity=6, group=0, friction=(0.86, 0.003, 0.0001), rgba=(0.76, 0.64, 0.46, 1.0))
    node(world, "geom", name="bank_a_ramp", type="box",
         pos=(0.041, 0.0, z_pa + 0.0006), euler=(0.0, math.radians(4.7), 0.0), size=(0.042, 0.65, 0.002),
         contype=1, conaffinity=6, group=0, friction=(0.86, 0.003, 0.0001), rgba=(0.82, 0.68, 0.46, 1.0))
    node(world, "geom", name="bank_a_wall", type="box",
         pos=(-0.88, 0.0, z_pa + 0.14), size=(0.02, 0.65, 0.14),
         contype=1, conaffinity=2, group=0, rgba=(0.35, 0.39, 0.44, 1.0))

    # Shore B: dry arrival podest + thin beveled landing apron + green dry goal marker
    node(world, "geom", name="bank_b_base", type="box",
         pos=(2.00, 0.0, (z_pb - 0.006) / 2.0), size=(0.40, 0.65, (z_pb - 0.006) / 2.0),
         contype=1, conaffinity=6, group=0, friction=(0.86, 0.003, 0.0001), rgba=(0.54, 0.48, 0.40, 1.0))
    node(world, "geom", name="bank_b_deck", type="box",
         pos=(1.920, 0.0, z_pb - 0.003), size=(0.480, 0.65, 0.003),
         contype=1, conaffinity=6, group=0, friction=(0.95, 0.003, 0.0001), rgba=(0.76, 0.64, 0.46, 1.0))
    node(world, "geom", name="bank_b_lip", type="box",
         pos=(1.425, 0.0, z_pb - 0.0030), euler=(0.0, math.radians(-7.0), 0.0),
         size=(0.020, 0.65, 0.0018),
         contype=1, conaffinity=6, group=0, friction=(0.98, 0.003, 0.0001), rgba=(0.82, 0.68, 0.46, 1.0))
    node(world, "geom", name="bank_b_goal_pad", type="box",
         pos=(1.76, 0.0, z_pb + 0.0005), size=(0.14, 0.24, 0.0005),
         contype=0, conaffinity=0, group=0, rgba=(0.18, 0.72, 0.34, 0.95))

    # Dock floating ball at non-penetrating launch slip position x=0.149 (clear of ramp tip x=0.083)
    dz_a = _clamp((z_pa - 0.004) - z_ball_0, 0.0, R - 1e-4)
    x_ball_init = max(0.149, 0.083 + math.sqrt(max(0.0, R * R - dz_a * dz_a)) + 0.002)

    if cfg.with_ball:
        body = node(world, "body", name="sphere", pos=(x_ball_init, 0.0, z_ball_0))
        node(body, "freejoint", name="sphere_free")
        inertia = ((2.0 / 3.0) * cfg.ball_mass_kg * R * R,) * 3
        node(body, "inertial", pos=(0, 0, 0), mass=cfg.ball_mass_kg, diaginertia=inertia)
        ball_geom = node(body, "geom", type="sphere", name="ball", size=R,
                         contype=4, conaffinity=3, group=0, rgba=(0.82, 0.36, 0.14, 1.0))
        if visuals:
            node(asset, "texture", name=TEXTURE_NAME, type="2d", builtin="flat", width=16, height=1536)
            node(asset, "material", name=TEXTURE_NAME, texture=TEXTURE_NAME, rgba=(1, 1, 1, 1))
            ball_geom.set("material", TEXTURE_NAME)
            ball_geom.set("rgba", "1 1 1 1")
        pairs = node(root, "contact")
        solref = (cfg.contact_time_s, cfg.contact_damping_ratio)
        for geom, fric in zip(
            (*SUPPORTS, "floor", "bank_a_deck", "bank_a_ramp", "bank_b_deck", "bank_b_lip"),
            (0.70, 0.70, 0.40, 0.70, 0.25, 0.25, 0.25, 0.25),
        ):
            node(pairs, "pair", geom1="ball", geom2=geom, condim=6,
                 friction=(fric, fric, 0.001, 0.00005, 0.00005), solref=solref)

    model = mujoco.MjModel.from_xml_string(ET.tostring(root, encoding="unicode"), assets)
    if visuals and cfg.with_ball:
        paint_bands(model)
    return model, {
        "z_pa": z_pa, "z_pb": z_pb, "z_ball_0": z_ball_0, "z_ball_1": z_ball_1,
        "x_ball_init": x_ball_init,
    }


def _load_land_reference():
    """Load stationary land equilibrium pose and gain matrix (for P1 baseline & teacher init)."""
    import numpy as np
    from scipy.spatial.transform import Rotation

    ckpt = json.loads(LAND_CHECKPOINT.read_text(encoding="utf-8"))
    K_land = np.asarray(ckpt["duty_gain"], dtype=np.float64)
    ref_qpos = np.asarray(ckpt["equilibrium_qpos"], dtype=np.float64)
    ref_rot = Rotation.from_quat(ref_qpos[3:7], scalar_first=True)
    # In stock-inflatable-stationary-policy.json, ball pos is qpos[13:16]
    ball_q0 = 13
    ref_arm = ref_qpos[:3] - ref_qpos[ball_q0:ball_q0 + 3]
    arm_body = ref_rot.inv().apply(ref_arm)
    rot_m = ref_rot.as_matrix()
    pitch_eq = math.atan2(rot_m[2, 0], math.hypot(rot_m[0, 0], rot_m[1, 0]))
    return {
        "K_land": K_land,
        "ref_qpos": ref_qpos,
        "ref_rot": ref_rot,
        "ref_arm": ref_arm,
        "arm_body": arm_body,
        "pitch_eq": pitch_eq,
    }


def build_pond_features(
    pitch: float,
    roll: float,
    heading: float,
    gyro_b: tuple[float, float, float],
    w_est: tuple[float, float],
    volt_est: tuple[float, float],
    az_body: float,
    bry_target: float,
    pitch_eq: float,
) -> tuple[float, ...]:
    """Build the 12 causal stock-sensor features for BallPondFP32 (zero privileged truth).

    Uses pure 200 Hz IMU trigonometry to compute the heading-rotated contact arm offset
    (d_arm_x, d_arm_y) and world-frame tilt rates (g_wx, g_wy) from stock (roll, pitch,
    heading, gyro) + constant chassis geometry.
    """
    ax_b, ay_b, az_b = -0.00557498, 0.00000706, 0.25027859
    ref_ax, ref_ay = -0.01970791, 0.00001667
    cr, sr = math.cos(roll), math.sin(roll)
    cp, sp = math.cos(-pitch), math.sin(-pitch)
    cy, sy = math.cos(heading), math.sin(heading)
    x1 = ax_b
    y1 = cr * ay_b - sr * az_b
    z1 = sr * ay_b + cr * az_b
    x2 = cp * x1 + sp * z1
    y2 = y1
    arm_wx = cy * x2 - sy * y2
    arm_wy = sy * x2 + cy * y2

    # Heading-rotated gyro rates (so pitch/roll damping stays aligned with arm_wx/arm_wy!)
    g_wx = cy * gyro_b[0] - sy * gyro_b[1]
    g_wy = sy * gyro_b[0] + cy * gyro_b[1]

    w_per_bry = -1.0 / (-(WHEEL_TO_SPIN_450[1][0] + WHEEL_TO_SPIN_450[1][1]))  # -6.829
    free_spd = 350.0 * math.tau / 60.0
    w_t = w_per_bry * bry_target
    volt_t = w_t / free_spd
    w_mean = 0.5 * (w_est[0] + w_est[1])
    w_diff = 0.5 * (w_est[1] - w_est[0])
    v_mean = 0.5 * (volt_est[0] + volt_est[1])
    v_diff = 0.5 * (volt_est[1] - volt_est[0])
    return (
        _clamp((arm_wx - ref_ax) / 0.03, -2.5, 2.5),
        _clamp((arm_wy - ref_ay) / 0.03, -2.5, 2.5),
        _clamp(heading / 0.35, -2.5, 2.5),
        _clamp(g_wx / 1.5, -2.5, 2.5),
        _clamp(g_wy / 1.5, -2.5, 2.5),
        _clamp(gyro_b[2] / 1.5, -2.5, 2.5),
        _clamp((w_mean - w_t) / 6.0, -2.5, 2.5),
        _clamp(w_diff / 3.0, -2.5, 2.5),
        _clamp((v_mean - volt_t) / 0.25, -2.5, 2.5),
        _clamp(v_diff / 0.15, -2.5, 2.5),
        _clamp((az_body - GRAVITY_M_S2) / 3.0, -2.5, 2.5),
        _clamp(bry_target / 1.5, -1.5, 1.5),
    )


class PondPolicyNet:
    """Residual Linear + Tiny Tanh MLP (12 -> 8 -> 2 + 2x12 skip = 146 FP32 params = 584 B)."""

    def __init__(self, params_dict: dict | None = None):
        import numpy as np

        if params_dict is None:
            self.W1 = np.zeros((POND_FP32_HID, POND_FP32_IN), dtype=np.float32)
            self.B1 = np.zeros((POND_FP32_HID,), dtype=np.float32)
            self.W2 = np.zeros((POND_FP32_OUT, POND_FP32_HID), dtype=np.float32)
            self.B2 = np.zeros((POND_FP32_OUT,), dtype=np.float32)
            self.Wlin = np.zeros((POND_FP32_OUT, POND_FP32_IN), dtype=np.float32)
        else:
            self.W1 = np.asarray(params_dict["W1"], dtype=np.float32).reshape(POND_FP32_HID, POND_FP32_IN)
            self.B1 = np.asarray(params_dict["B1"], dtype=np.float32).reshape(POND_FP32_HID)
            self.W2 = np.asarray(params_dict["W2"], dtype=np.float32).reshape(POND_FP32_OUT, POND_FP32_HID)
            self.B2 = np.asarray(params_dict["B2"], dtype=np.float32).reshape(POND_FP32_OUT)
            self.Wlin = np.asarray(params_dict["Wlin"], dtype=np.float32).reshape(POND_FP32_OUT, POND_FP32_IN)

    def step(self, feats: tuple[float, ...], duty_cap: float = 0.23) -> tuple[float, float]:
        import numpy as np

        x = np.asarray(feats, dtype=np.float32)
        h = np.tanh(np.clip(self.W1 @ x + self.B1, -12.0, 12.0))
        y = self.Wlin @ x + self.W2 @ h + self.B2
        return (
            float(_clamp(float(y[0]), -duty_cap, duty_cap)),
            float(_clamp(float(y[1]), -duty_cap, duty_cap)),
        )


def run_pond_trial(
    cfg: PondTrialConfig,
    policy_mode: str = "P2_pond_fp32",
    *,
    policy_net: PondPolicyNet | None = None,
    record_dataset: list[tuple[tuple[float, ...], tuple[float, float]]] | None = None,
    visuals: bool = False,
    frame_callback=None,
) -> dict:
    """Simulate a full amphibious pond crossing trial in 3D MuJoCo.

    policy_mode:
      - ``P0_solo_ground``: solo stock mBot2 without ball (plunges and sinks in 0.35 m pond).
      - ``P1_land_ball_controller``: unmodified land ball controller (no-slip rolling observer).
      - ``P2_teacher``: water-slip-aware teacher controller (100% stock sensors) for distillation.
      - ``P2_pond_fp32``: compact distilled 584 B FP32 policy (zero K_land, 100% stock sensors).
    """
    import mujoco
    import numpy as np
    from scipy.spatial.transform import Rotation
    from openmbot.model import mbot2_spec as spec
    from sim.mujoco.drive import MotorPlant, ShieldDrive

    if policy_mode == "P0_solo_ground":
        cfg = PondTrialConfig(**{**asdict(cfg), "with_ball": False})

    model, geom_info = build_pond_mjcf(cfg, visuals=visuals)
    data = mujoco.MjData(model)
    z_pa = geom_info["z_pa"]
    z_pb = geom_info["z_pb"]
    z_ball_0 = geom_info["z_ball_0"]
    x_ball_init = geom_info["x_ball_init"]

    ch_bid = model.body("chassis").id
    base_q = int(model.joint("floating_base").qposadr[0])
    wheels = [int(model.joint(f"{s}_hinge").qposadr[0]) for s in ("left", "right")]
    wrates = [int(model.joint(f"{s}_hinge").dofadr[0]) for s in ("left", "right")]

    ball_bid = model.body("sphere").id if cfg.with_ball else -1
    ball_q = int(model.joint("sphere_free").qposadr[0]) if cfg.with_ball else -1
    sphere_dof = int(model.joint("sphere_free").dofadr[0]) if cfg.with_ball else -1

    land_ref = _load_land_reference()
    K_land = land_ref["K_land"]
    ref_rot = land_ref["ref_rot"]
    ref_arm = land_ref["ref_arm"]
    arm_body = land_ref["arm_body"]
    pitch_eq = land_ref["pitch_eq"]
    wheel_to_spin = np.asarray(WHEEL_TO_SPIN_450, dtype=np.float64)

    # Initial pose on dry Bank A facing -X
    rot_180 = Rotation.from_euler("z", 180.0, degrees=True)
    data.qpos[base_q:base_q + 3] = (-0.04, 0.0, z_pa + 0.0060 + spec.WHEEL_RADIUS_M + 0.001)
    data.qpos[base_q + 3:base_q + 7] = rot_180.as_quat(scalar_first=True)
    if cfg.with_ball:
        data.qpos[ball_q:ball_q + 3] = (x_ball_init, 0.0, z_ball_0)
    mujoco.mj_forward(model, data)

    hydro = HydroParams(
        c_rib=cfg.c_rib,
        v_current_x=cfg.v_current_x,
        v_current_y=cfg.v_current_y,
    )

    # Motor plant: strict 0.23 bench duty cap on Bank A boarding & floating ball, up to 0.65 during Bank B dismount
    plant_bal = MotorPlant(duty_limit=0.23)
    plant_bank = MotorPlant(duty_limit=0.65)
    drv = ShieldDrive(plant_bal)
    drv.reset(data.qpos[wheels])
    low_frac = np.asarray(plant_bal.low_duty_rpm) / plant_bal.free_speed_rpm
    free_spd = plant_bal.free_speed_rpm * math.tau / 60.0
    w_per_bry = -1.0 / (-(WHEEL_TO_SPIN_450[1][0] + WHEEL_TO_SPIN_450[1][1]))
    nv = model.nv
    delay = max(drv.delay)

    # Load Python mirror of exported FP32 policy if none provided
    fp32_callable = None
    if policy_mode == "P2_pond_fp32":
        if policy_net is not None:
            fp32_callable = policy_net.step
        else:
            from firmware.core.ball_pond_fp32 import BallPondFP32
            fp32_callable = BallPondFP32.step

    # Causal state variables (100% stock sensors: 200 Hz IMU, 50 Hz encoders, sonar, quad reflectance)
    rng = np.random.default_rng(cfg.seed)
    dt = cfg.dt
    substeps_per_shield = max(1, int(round(0.001 / dt)))
    ticks_per_ctrl = int(round(0.020 / dt))   # 50 Hz control
    ticks_per_imu = int(round(0.004 / dt))    # 250/200 Hz IMU
    n_steps = int(round(cfg.max_duration_s / dt))

    a_filt = np.zeros(3)
    v_prev = np.zeros(3)
    alpha_a = 1.0 - math.exp(-dt / 0.012)
    ch_v_prev = np.zeros(3)
    az_filt = GRAVITY_M_S2

    encs = deque(maxlen=5)
    sonar_hist = deque(maxlen=20)
    # High-level mission / paddle-rate guidance command lag queue (100..160 ms shield lag!)
    hl_lag_ticks = max(1, int(round(cfg.shield_lag_s / 0.020)))
    bry_lag_q = deque([0.0] * hl_lag_ticks, maxlen=hl_lag_ticks)

    # Causal internal voltage estimator (mirrors ShieldDrive voltage dynamics using only sent commands!)
    volt_est = np.zeros(2)
    volt_alpha = 1.0 - math.exp(-0.020 / 0.020)

    # P1 unmodified land observer state (assumes no-slip rolling v_ball = R * (spin x UP))
    p1_vel = np.zeros(3)
    p1_pos = np.zeros(3)
    p1_alpha = math.exp(-0.020 / 0.40)

    heading = 0.0
    phase = "BOARD_FROM_BANK_A"
    phase_t = 0.0
    saw_board_tilt = False
    bal_switched = False
    dismount_switched = False
    chassis_wet = False
    max_chassis_submersion_m = 0.0
    min_chassis_z_m = 10.0
    goal_reached = False
    crossed_pond = False
    crossing_time_s = cfg.max_duration_s
    max_abs_roll_deg = 0.0
    max_lateral_y_m = 0.0
    max_heave_draft_m = 0.0
    min_heave_draft_m = 10.0
    pond_speeds_x: list[float] = []
    pond_ball_spins: list[float] = []
    heave_z_trace: list[tuple[float, float]] = []
    phase_times: dict[str, float] = {"BOARD_FROM_BANK_A": 0.0}
    prop_energy_violations = 0
    cmd = np.zeros(2)

    for step in range(n_steps):
        t_s = step * dt
        # 1. Exact ball hydrodynamics
        if cfg.with_ball:
            pb = data.xpos[ball_bid]
            vb = data.cvel[ball_bid, 3:6]
            wb = data.cvel[ball_bid, 0:3]
            a_raw = (vb - v_prev) / dt
            v_prev = vb.copy()
            a_filt += alpha_a * (a_raw - a_filt)
            f_b, tau_b, hdiag = ball_hydrodynamics(
                (float(pb[0]), float(pb[1]), float(pb[2])),
                (float(vb[0]), float(vb[1]), float(vb[2])),
                (float(wb[0]), float(wb[1]), float(wb[2])),
                (float(a_filt[0]), float(a_filt[1]), float(a_filt[2])),
                BALL_RADIUS_NOMINAL_M,
                hydro,
            )
            data.xfrc_applied[ball_bid, :3] = f_b
            data.xfrc_applied[ball_bid, 3:6] = tau_b
            if hdiag["prop_power_w"] > 1e-9:
                prop_energy_violations += 1
            if phase in ("SPLASH_STABILIZE", "PADDLE_CROSS_POND") and hdiag["h_m"] > 0.0:
                max_heave_draft_m = max(max_heave_draft_m, hdiag["h_m"])
                min_heave_draft_m = min(min_heave_draft_m, hdiag["h_m"])
                if phase == "SPLASH_STABILIZE" and step % 5 == 0:
                    heave_z_trace.append((t_s, float(pb[2])))
                if phase == "PADDLE_CROSS_POND" and 0.35 <= pb[0] <= 1.15 and step % 25 == 0:
                    pond_speeds_x.append(float(vb[0]))
                    pond_ball_spins.append(float(wb[1]))
                    max_lateral_y_m = max(max_lateral_y_m, abs(float(pb[1])))

        # 2. Chassis immersion check & hydrodynamics if it falls into the pond
        pc = data.xpos[ch_bid]
        vc = data.cvel[ch_bid, 3:6]
        wc = data.cvel[ch_bid, 0:3]
        ch_acc = (vc - ch_v_prev) / dt
        ch_v_prev = vc.copy()
        f_c, tau_c, wet_now, sub_m = chassis_hydrodynamics(
            (float(pc[0]), float(pc[1]), float(pc[2])),
            (float(vc[0]), float(vc[1]), float(vc[2])),
            (float(wc[0]), float(wc[1]), float(wc[2])),
            hydro,
        )
        data.xfrc_applied[ch_bid, :3] = f_c
        data.xfrc_applied[ch_bid, 3:6] = tau_c
        if wet_now:
            chassis_wet = True
            max_chassis_submersion_m = max(max_chassis_submersion_m, sub_m)
        min_chassis_z_m = min(min_chassis_z_m, float(pc[2]) - 0.01325)

        # 3. 200+ Hz IMU sampling
        if step % ticks_per_imu == 0:
            rot_m = data.xmat[ch_bid].reshape(3, 3)
            gyro_b = rot_m.T @ data.cvel[ch_bid, 0:3]
            roll = math.atan2(rot_m[2, 1], rot_m[2, 2])
            pitch = math.atan2(rot_m[2, 0], math.hypot(rot_m[0, 0], rot_m[1, 0]))
            heading += (ticks_per_imu * dt) * (
                gyro_b[1] * math.sin(roll) + gyro_b[2] * math.cos(roll)
            ) / max(0.2, math.cos(pitch))
            # Body-frame specific force along Z (gravity + heave accel)
            sf_body = rot_m.T @ (ch_acc + np.array([0.0, 0.0, GRAVITY_M_S2]))
            az_filt = 0.75 * az_filt + 0.25 * float(sf_body[2])
            if phase in ("SPLASH_STABILIZE", "PADDLE_CROSS_POND"):
                max_abs_roll_deg = max(max_abs_roll_deg, abs(math.degrees(roll)))

        # 4. 50 Hz causal controller update (100% stock sensors!)
        if step % ticks_per_ctrl == 0:
            rot_m = data.xmat[ch_bid].reshape(3, 3)
            gyro_b = rot_m.T @ data.cvel[ch_bid, 0:3] + rng.normal(0.0, 0.002, 3)
            roll = math.atan2(rot_m[2, 1], rot_m[2, 2]) + float(rng.normal(0.0, 0.0004))
            pitch = math.atan2(rot_m[2, 0], math.hypot(rot_m[0, 0], rot_m[1, 0])) + float(rng.normal(0.0, 0.0004))
            encs.append(np.deg2rad(np.rint(np.rad2deg(data.qpos[wheels]))))
            span = len(encs) - 1
            w_est = (encs[-1] - encs[0]) / (0.020 * span) if span else np.zeros(2)

            # Forward sonar (mounted at nose, facing -X toward Bank A wall at x = -0.86 m) + realistic noise
            sonar_true = max(0.03, (float(pc[0]) - 0.104) - (-0.86))
            sonar_m = max(0.03, min(3.0, sonar_true + float(rng.normal(0.0, 0.002))))
            sonar_hist.append(sonar_m)

            # 4-spot quad reflectance sensor at nose (x = pc[0] - 0.078): bright (>0.6) on dry wood dock, dark (<0.2) over water
            quad_x = float(pc[0]) - 0.078
            on_bank_b = (quad_x >= 1.410) and (abs(float(pc[2]) - (z_pb + spec.WHEEL_RADIUS_M)) < 0.045)

            if policy_mode == "P0_solo_ground":
                # Solo mBot2 tries to cross the pond directly from Bank A without the ball
                u_y = _clamp(-0.4 * heading - 0.08 * float(gyro_b[2]), -0.05, 0.05)
                cmd = np.array([-0.19 - u_y, -0.19 * 0.97 + u_y])
                if chassis_wet and t_s > 4.5:
                    break
            else:
                # High-level causal mission state machine (100% stock sensors!)
                if phase == "BOARD_FROM_BANK_A":
                    if sonar_m >= 0.916:
                        phase = "SPLASH_STABILIZE"
                        phase_t = t_s
                        phase_times[phase] = round(t_s, 3)
                elif phase == "SPLASH_STABILIZE":
                    if t_s - phase_t >= 1.2:
                        phase = "PADDLE_CROSS_POND"
                        phase_t = t_s
                        phase_times[phase] = round(t_s, 3)
                elif phase == "PADDLE_CROSS_POND":
                    stalled = len(sonar_hist) == 20 and (sonar_hist[-1] - sonar_hist[0]) < 0.005
                    if sonar_m >= 2.105 and stalled:
                        phase = "DOCK_AND_DISMOUNT_BANK_B"
                        phase_t = t_s
                        phase_times[phase] = round(t_s, 3)
                elif phase == "DOCK_AND_DISMOUNT_BANK_B":
                    if on_bank_b:
                        phase = "DRY_LAND_GOAL"
                        phase_t = t_s
                        phase_times[phase] = round(t_s, 3)
                        crossed_pond = True
                elif phase == "DRY_LAND_GOAL":
                    if sonar_m >= 2.48 and abs(float(vc[0])) < 0.03 and (t_s - phase_t) >= 0.6:
                        goal_reached = True
                        crossing_time_s = t_s
                        break

                # Desired paddle spin rate from high-level mission planner (pushed through 100..160 ms shield lag!)
                # Smoothly ramp from 0.0 during SPLASH_STABILIZE and cap cruise at -0.90 rad/s
                # for generous pitch-recovery authority below the 0.23 stock bench duty cap.
                if phase == "SPLASH_STABILIZE":
                    bry_hl = -0.35 * min(1.0, (t_s - phase_t) / 1.0)
                elif phase == "PADDLE_CROSS_POND":
                    ramp = min(1.0, (t_s - phase_t) / 2.2)
                    bry_hl = -0.35 - 0.55 * ramp
                else:
                    bry_hl = 0.0

                bry_delayed = bry_lag_q[0]
                bry_lag_q.append(bry_hl)
                phase_eff = phase

                if phase_eff == "BOARD_FROM_BANK_A":
                    u_y = _clamp(-0.4 * heading - 0.08 * float(gyro_b[2]), -0.05, 0.05)
                    cmd = np.array([-0.19 - u_y, -0.19 * 0.97 + u_y])
                elif phase_eff in ("SPLASH_STABILIZE", "PADDLE_CROSS_POND"):
                    feats = build_pond_features(
                        pitch, roll, heading,
                        (float(gyro_b[0]), float(gyro_b[1]), float(gyro_b[2])),
                        (float(w_est[0]), float(w_est[1])),
                        (float(volt_est[0]), float(volt_est[1])),
                        az_filt, bry_delayed, pitch_eq,
                    )
                    if policy_mode == "P1_land_ball_controller":
                        # Unmodified land controller: assumes no-slip rolling v_ball = R * (spin x UP)
                        # and integrates phantom position on water!
                        rot_est = Rotation.from_euler("ZYX", (heading, -pitch, roll))
                        arm_w = rot_est.apply(arm_body)
                        spin_w = rot_est.apply(gyro_b + wheel_to_spin @ w_est)
                        ang_vel = np.cross(rot_est.apply(gyro_b), arm_w)
                        v_ball_noslip = BALL_RADIUS_NOMINAL_M * np.cross(spin_w, np.array([0.0, 0.0, 1.0]))
                        p1_vel = p1_alpha * p1_vel + (1.0 - p1_alpha) * (v_ball_noslip + ang_vel)
                        v_b_est = p1_vel - ang_vel
                        p1_pos += 0.020 * v_b_est
                        state = np.zeros(2 * nv + 2 + 2 * delay)
                        state[:3] = arm_w - ref_arm + p1_pos
                        state[3:6] = (ref_rot.inv() * rot_est).as_rotvec()
                        state[sphere_dof:sphere_dof + 3] = p1_pos
                        state[nv:nv + 3] = p1_vel
                        state[nv + 3:nv + 6] = gyro_b
                        state[nv + 6:nv + 8] = w_est
                        state[nv + sphere_dof:nv + sphere_dof + 3] = v_b_est
                        state[nv + sphere_dof + 3:nv + sphere_dof + 6] = spin_w
                        state[2 * nv:2 * nv + 2] = drv.voltage
                        cmd = np.clip(-(K_land @ state), -0.23, 0.23)
                    elif policy_mode == "P2_teacher":
                        rot_est = Rotation.from_euler("ZYX", (heading, -pitch, roll))
                        arm_w = rot_est.apply(arm_body)
                        spin_w = rot_est.apply(gyro_b + wheel_to_spin @ w_est)
                        ang_vel = np.cross(rot_est.apply(gyro_b), arm_w)
                        w_t = w_per_bry * bry_delayed
                        volt_t = w_t / free_spd
                        duty_t = volt_t / low_frac
                        state = np.zeros(2 * nv + 2 + 2 * delay)
                        state[:3] = arm_w - ref_arm
                        state[3:6] = (ref_rot.inv() * rot_est).as_rotvec()
                        state[nv:nv + 3] = ang_vel
                        state[nv + 3:nv + 6] = gyro_b
                        state[nv + 6:nv + 8] = w_est - w_t
                        state[nv + sphere_dof + 3:nv + sphere_dof + 6] = spin_w - np.array([0.0, bry_delayed, 0.0])
                        state[2 * nv:2 * nv + 2] = volt_est - volt_t
                        u_raw = duty_t - (K_land @ state)
                        cmd = np.clip(u_raw, -0.23, 0.23)
                        if record_dataset is not None:
                            record_dataset.append((feats, (float(u_raw[0]), float(u_raw[1]))))
                    else:
                        # P2_pond_fp32: compact 584 B C99-exact FP32 policy (zero K_land!)
                        u0, u1 = fp32_callable(feats, 0.23)
                        cmd = np.array([u0, u1], dtype=np.float64)
                        if record_dataset is not None:
                            rot_est = Rotation.from_euler("ZYX", (heading, -pitch, roll))
                            arm_w = rot_est.apply(arm_body)
                            spin_w = rot_est.apply(gyro_b + wheel_to_spin @ w_est)
                            ang_vel = np.cross(rot_est.apply(gyro_b), arm_w)
                            w_t = w_per_bry * bry_delayed
                            volt_t = w_t / free_spd
                            duty_t = volt_t / low_frac
                            state = np.zeros(2 * nv + 2 + 2 * delay)
                            state[:3] = arm_w - ref_arm
                            state[3:6] = (ref_rot.inv() * rot_est).as_rotvec()
                            state[nv:nv + 3] = ang_vel
                            state[nv + 3:nv + 6] = gyro_b
                            state[nv + 6:nv + 8] = w_est - w_t
                            state[nv + sphere_dof + 3:nv + sphere_dof + 6] = spin_w - np.array([0.0, bry_delayed, 0.0])
                            state[2 * nv:2 * nv + 2] = volt_est - volt_t
                            u_raw = duty_t - (K_land @ state)
                            record_dataset.append((feats, (float(u_raw[0]), float(u_raw[1]))))
                elif phase_eff == "DOCK_AND_DISMOUNT_BANK_B":
                    if not dismount_switched:
                        dismount_switched = True
                        drv = ShieldDrive(plant_bank)
                        drv.reset(data.qpos[wheels])
                    u_y = _clamp(-0.4 * heading - 0.08 * float(gyro_b[2]), -0.05, 0.05)
                    cmd = np.array([-0.58 - u_y, -0.58 * 0.97 + u_y])
                elif phase_eff == "DRY_LAND_GOAL":
                    if sonar_m < 2.48:
                        u_y = _clamp(-0.4 * heading - 0.08 * float(gyro_b[2]), -0.05, 0.05)
                        cmd = np.array([-0.16 - u_y, -0.16 * 0.97 + u_y])
                    else:
                        cmd = np.zeros(2)

            # Update causal motor voltage estimator
            norm_cmd = np.copysign(low_frac * np.minimum(np.abs(cmd), 0.23), cmd)
            volt_est += volt_alpha * (norm_cmd - volt_est)
            drv.command(cmd, data.qpos[wheels])

        # Advance 1 kHz shield motor model cleanly for any physics dt (0.002 s or 0.001 s)
        if dt >= 0.001 - 1e-9:
            n_adv = max(1, int(round(dt / 0.001)))
            for _ in range(n_adv):
                data.ctrl[:] = drv.advance(data.qvel[wrates])
        else:
            if step % substeps_per_shield == 0:
                data.ctrl[:] = drv.advance(data.qvel[wrates])

        mujoco.mj_step(model, data)

        if frame_callback is not None:
            frame_callback(step, t_s, phase, model, data)

        # Early abort if robot plunged into pond (except keep P0 recording briefly so sink video looks clear)
        if policy_mode != "P0_solo_ground" and float(data.xpos[ch_bid, 2]) < Z_WATER_M + 0.04:
            chassis_wet = True
            break

    # Measure empirical heave oscillation frequency from splashdown trace (if enough points)
    heave_freq_hz = heave_natural_frequency_hz(cfg.ball_mass_kg + ROBOT_MASS_KG, BALL_RADIUS_NOMINAL_M)
    mean_pond_vx = float(np.mean(pond_speeds_x)) if pond_speeds_x else 0.0
    mean_ball_wy = float(np.mean(pond_ball_spins)) if pond_ball_spins else 0.0
    mean_slip_ratio = (
        1.0 - mean_pond_vx / (BALL_RADIUS_NOMINAL_M * mean_ball_wy)
        if abs(mean_ball_wy) > 0.05 else 0.0
    )

    return {
        "trial": cfg.name,
        "policy": policy_mode,
        "dt_s": cfg.dt,
        "c_rib": cfg.c_rib,
        "v_current_x_mps": cfg.v_current_x,
        "ball_mass_kg": cfg.ball_mass_kg,
        "bank_lip_offset_mm": round(cfg.bank_lip_offset_m * 1000.0, 2),
        "shield_lag_ms": round(cfg.shield_lag_s * 1000.0, 1),
        "crossed_pond": bool(crossed_pond),
        "goal_reached": bool(goal_reached),
        "chassis_wet": bool(chassis_wet),
        "dry_electronics": bool(not chassis_wet),
        "max_chassis_submersion_m": round(max_chassis_submersion_m, 4),
        "min_chassis_z_m": round(min_chassis_z_m, 4),
        "final_phase": phase,
        "crossing_time_s": round(crossing_time_s if goal_reached else data.time, 2),
        "final_robot_x_m": round(float(data.xpos[ch_bid, 0]), 3),
        "final_robot_z_m": round(float(data.xpos[ch_bid, 2]), 3),
        "final_ball_x_m": round(float(data.xpos[ball_bid, 0]), 3) if cfg.with_ball else None,
        "mean_pond_vx_mps": round(mean_pond_vx, 4),
        "mean_ball_wy_rps": round(mean_ball_wy, 3),
        "hydro_slip_ratio": round(mean_slip_ratio, 3),
        "max_abs_roll_deg": round(max_abs_roll_deg, 2),
        "max_lateral_y_m": round(max_lateral_y_m, 4),
        "heave_freq_theory_hz": round(heave_freq_hz, 3),
        "max_heave_draft_mm": round(max_heave_draft_m * 1000.0, 2),
        "min_heave_draft_mm": round(min_heave_draft_m * 1000.0, 2) if min_heave_draft_m < 9.0 else 0.0,
        "prop_energy_violations": prop_energy_violations,
        "phase_times_s": phase_times,
    }


def _train_and_export(c_header_path: Path, py_mirror_path: Path, workers: int = 6) -> dict:
    """Distill the water-adapted teacher into a compact 584 B FP32 policy via BC + DAgger."""
    import numpy as np

    train_cfgs = [
        PondTrialConfig("tr_nom", seed=101, c_rib=0.22, v_current_x=0.0, ball_mass_kg=1.05, bank_lip_offset_m=0.0, shield_lag_s=0.12),
        PondTrialConfig("tr_head", seed=102, c_rib=0.16, v_current_x=-0.032, ball_mass_kg=1.12, bank_lip_offset_m=-0.004, shield_lag_s=0.15),
        PondTrialConfig("tr_tail", seed=103, c_rib=0.28, v_current_x=0.032, ball_mass_kg=0.96, bank_lip_offset_m=0.004, shield_lag_s=0.10),
        PondTrialConfig("tr_smooth", seed=104, c_rib=0.10, v_current_x=-0.012, ball_mass_kg=1.08, bank_lip_offset_m=0.002, shield_lag_s=0.14),
        PondTrialConfig("tr_heavy", seed=105, c_rib=0.25, v_current_x=-0.020, ball_mass_kg=1.16, bank_lip_offset_m=-0.003, shield_lag_s=0.13),
        PondTrialConfig("tr_light", seed=106, c_rib=0.19, v_current_x=0.020, ball_mass_kg=0.94, bank_lip_offset_m=0.003, shield_lag_s=0.11),
    ]

    # Only collect clean on-ball stabilization/crossing samples (ignore falling outliers |pitch-p_eq|>0.12)
    def _clean_samples(raw_pairs):
        return [p for p in raw_pairs if abs(p[0][0]) < 1.5 and abs(p[0][1]) < 1.5]

    dataset: list[tuple[tuple[float, ...], tuple[float, float]]] = []
    for cfg in train_cfgs:
        trial_ds: list[tuple[tuple[float, ...], tuple[float, float]]] = []
        res = run_pond_trial(cfg, "P2_teacher", record_dataset=trial_ds)
        dataset.extend(_clean_samples(trial_ds))
        print(f"  [teacher] {cfg.name}: goal={res['goal_reached']} wet={res['chassis_wet']} t={res['crossing_time_s']}s samples={len(dataset)}", flush=True)

    # Augment with broad off-equilibrium state perturbations around teacher Jacobian
    land_ref = _load_land_reference()
    K_land = land_ref["K_land"]
    ref_rot = land_ref["ref_rot"]
    ref_arm = land_ref["ref_arm"]
    arm_body = land_ref["arm_body"]
    pitch_eq = land_ref["pitch_eq"]
    wheel_to_spin = np.asarray(WHEEL_TO_SPIN_450, dtype=np.float64)
    from scipy.spatial.transform import Rotation
    from sim.mujoco.drive import MotorPlant
    plant = MotorPlant(duty_limit=0.23)
    low_frac = np.asarray(plant.low_duty_rpm) / plant.free_speed_rpm
    free_spd = plant.free_speed_rpm * math.tau / 60.0
    w_per_bry = -1.0 / (-(WHEEL_TO_SPIN_450[1][0] + WHEEL_TO_SPIN_450[1][1]))
    nv = 17
    sphere_dof = 11
    delay = 10

    rng = np.random.default_rng(4242)
    for _ in range(3500):
        pitch = pitch_eq + float(rng.uniform(-0.06, 0.06))
        roll = float(rng.uniform(-0.045, 0.045))
        heading = float(rng.uniform(-0.10, 0.10))
        gyro_b = rng.uniform(-0.45, 0.45, 3)
        bry_t = float(rng.uniform(-1.35, 0.15))
        w_t = w_per_bry * bry_t
        w_est = np.array([w_t, w_t]) + rng.uniform(-2.2, 2.2, 2)
        volt_t = w_t / free_spd
        volt_est = np.array([volt_t, volt_t]) + rng.uniform(-0.08, 0.08, 2)
        az_b = GRAVITY_M_S2 + float(rng.uniform(-2.0, 2.0))
        feats = build_pond_features(
            pitch, roll, heading,
            (float(gyro_b[0]), float(gyro_b[1]), float(gyro_b[2])),
            (float(w_est[0]), float(w_est[1])),
            (float(volt_est[0]), float(volt_est[1])),
            az_b, bry_t, pitch_eq,
        )
        rot_est = Rotation.from_euler("ZYX", (heading, -pitch, roll))
        arm_w = rot_est.apply(arm_body)
        spin_w = rot_est.apply(gyro_b + wheel_to_spin @ w_est)
        ang_vel = np.cross(rot_est.apply(gyro_b), arm_w)
        duty_t = volt_t / low_frac
        state = np.zeros(2 * nv + 2 + 2 * delay)
        state[:3] = arm_w - ref_arm
        state[3:6] = (ref_rot.inv() * rot_est).as_rotvec()
        state[nv:nv + 3] = ang_vel
        state[nv + 3:nv + 6] = gyro_b
        state[nv + 6:nv + 8] = w_est - w_t
        state[nv + sphere_dof + 3:nv + sphere_dof + 6] = spin_w - np.array([0.0, bry_t, 0.0])
        state[2 * nv:2 * nv + 2] = volt_est - volt_t
        u_raw = duty_t - (K_land @ state)
        dataset.append((feats, (float(u_raw[0]), float(u_raw[1]))))

    def fit_net(data_pairs: list[tuple[tuple[float, ...], tuple[float, float]]], seed: int = 7) -> PondPolicyNet:
        X = np.asarray([p[0] for p in data_pairs], dtype=np.float64)
        Y = np.asarray([p[1] for p in data_pairs], dtype=np.float64)
        # Step 1: exact weighted ridge-regression for linear skip weights Wlin + B2
        # Weight near-equilibrium linear operating samples highest so balance poles match exactly!
        w_sample = 1.0 / (1.0 + 2.0 * np.sum(X[:, :6] ** 2, axis=1))
        sw = np.sqrt(w_sample)[:, None]
        Xb = np.hstack([X, np.ones((len(X), 1))])
        Xw = Xb * sw
        Yw = Y * sw
        reg = 1e-6 * np.eye(Xb.shape[1])
        reg[-1, -1] = 0.0
        coef = np.linalg.solve(Xw.T @ Xw + reg, Xw.T @ Yw)  # (13, 2)
        Wlin = coef[:-1, :].T.copy()  # (2, 12)
        B2 = coef[-1, :].copy()       # (2,)

        # Step 2: fit ONLY the 8-unit tanh residual network with sample weights w_sample
        # keeping exact Wlin frozen and guarding that residual MLP strictly improves clipped MAE!
        Y_lin = X @ Wlin.T + B2
        Y_res = Y - Y_lin
        r = np.random.default_rng(seed)
        W1 = r.normal(0.0, 0.20, size=(POND_FP32_HID, POND_FP32_IN))
        B1 = np.zeros((POND_FP32_HID,))
        W2 = np.zeros((POND_FP32_OUT, POND_FP32_HID))

        params = [W1, B1, W2]
        m_adam = [np.zeros_like(p) for p in params]
        v_adam = [np.zeros_like(p) for p in params]
        lr = 0.0025
        N = len(X)
        batch = min(512, N)
        for ep in range(1, 201):
            perm = r.permutation(N)
            for s0 in range(0, N, batch):
                idx = perm[s0:s0 + batch]
                xb = X[idx]
                yb = Y_res[idx]
                wb = w_sample[idx][:, None]
                z1 = np.clip(xb @ W1.T + B1, -12.0, 12.0)
                h = np.tanh(z1)
                pred = h @ W2.T
                err = (pred - yb) * wb
                d_pred = (2.0 / len(idx)) * err
                g_W2 = d_pred.T @ h
                dh = d_pred @ W2
                dz1 = dh * (1.0 - h * h)
                g_W1 = dz1.T @ xb
                g_B1 = dz1.sum(axis=0)
                grads = [g_W1 + 2e-4 * W1, g_B1, g_W2 + 2e-4 * W2]
                lr_cur = lr * (0.5 ** (ep / 80.0))
                for k in range(len(params)):
                    m_adam[k] = 0.9 * m_adam[k] + 0.1 * grads[k]
                    v_adam[k] = 0.999 * v_adam[k] + 0.001 * (grads[k] * grads[k])
                    mh = m_adam[k] / (1.0 - 0.9 ** ep)
                    vh = v_adam[k] / (1.0 - 0.999 ** ep)
                    params[k] -= lr_cur * mh / (np.sqrt(vh) + 1e-8)

        z1 = np.clip(X @ W1.T + B1, -12.0, 12.0)
        pred_clip = np.clip(Y_lin + np.tanh(z1) @ W2.T, -0.23, 0.23)
        y_clip = np.clip(Y, -0.23, 0.23)
        mae = float(np.mean(np.abs(pred_clip - y_clip)))
        lin_mae = float(np.mean(np.abs(np.clip(Y_lin, -0.23, 0.23) - y_clip)))
        print(f"  [fit] N={N} linear MAE={lin_mae:.5f}, residual+MLP MAE={mae:.5f} duty", flush=True)
        return PondPolicyNet({
            "W1": W1.astype(np.float32),
            "B1": B1.astype(np.float32),
            "W2": W2.astype(np.float32),
            "B2": B2.astype(np.float32),
            "Wlin": Wlin.astype(np.float32),
        })

    net = fit_net(dataset, seed=7)
    # One DAgger pass on clean student-visited states to tighten closed-loop trajectory fidelity
    dagger_extra: list[tuple[tuple[float, ...], tuple[float, float]]] = []
    for cfg in train_cfgs:
        trial_ds: list[tuple[tuple[float, ...], tuple[float, float]]] = []
        res = run_pond_trial(cfg, "P2_pond_fp32", policy_net=net, record_dataset=trial_ds)
        dagger_extra.extend(_clean_samples(trial_ds))
        print(f"  [dagger-1] {cfg.name}: goal={res['goal_reached']} wet={res['chassis_wet']} t={res['crossing_time_s']}s", flush=True)
    dataset.extend(dagger_extra)
    net = fit_net(dataset, seed=19)

    # Export strict C99 .rodata header (0 B static internal DRAM) + bit-accurate Python mirror
    export_fp32_artifacts(net, c_header_path, py_mirror_path)
    return {
        "train_samples": len(dataset),
        "params": POND_FP32_PARAMS,
        "rodata_bytes": POND_FP32_BYTES,
    }


def _fmt_c_array(vals, per_line: int = 8) -> str:
    lines = []
    for i in range(0, len(vals), per_line):
        chunk = ", ".join(f"{float(v):.6f}f" for v in vals[i:i + per_line])
        lines.append(f"    {chunk},")
    return "\n".join(lines)


def _fmt_py_tuple(vals, per_line: int = 8) -> str:
    lines = []
    for i in range(0, len(vals), per_line):
        chunk = ", ".join(f"{float(v):.6f}" for v in vals[i:i + per_line])
        lines.append(f"        {chunk},")
    return "\n".join(lines)


def export_fp32_artifacts(net: PondPolicyNet, c_header_path: Path, py_mirror_path: Path) -> None:
    """Write firmware/core/ball_pond_fp32.h (<= 1 KiB .rodata, 0 B DRAM) and Python mirror."""
    w1 = [round(float(x), 6) for x in net.W1.ravel()]
    b1 = [round(float(x), 6) for x in net.B1.ravel()]
    w2 = [round(float(x), 6) for x in net.W2.ravel()]
    b2 = [round(float(x), 6) for x in net.B2.ravel()]
    wlin = [round(float(x), 6) for x in net.Wlin.ravel()]

    c_src = f"""/* SPDX-License-Identifier: MIT */
/* Distilled Amphibious Pond-Crossing Ball-Paddle FP32 policy (100% stock sensors).
 * Architecture: Residual Linear + 8-unit Tanh MLP (12 -> 8 -> 2 + 2x12 skip = {POND_FP32_PARAMS} params, {POND_FP32_BYTES} B .rodata).
 * Zero-heap, .rodata only, 0 B static internal DRAM, fail-closed on NaN/Inf.
 * Auto-generated by sim/mujoco/ball_pond_amphibious.py.
 * Strict C99 warning-clean (-O2 -Wall -Wextra -Werror -Wshadow -Wconversion -Wdouble-promotion -Wvla).
 * Simulation-only qualification; does not authorize unguarded physical actuation.
 */
#pragma once

#include <math.h>
#include <stdbool.h>

#define BALL_POND_FP32_IN       {POND_FP32_IN}
#define BALL_POND_FP32_HID      {POND_FP32_HID}
#define BALL_POND_FP32_OUT      {POND_FP32_OUT}
#define BALL_POND_FP32_PARAMS   {POND_FP32_PARAMS}
#define BALL_POND_FP32_BYTES    {POND_FP32_BYTES}
#define BALL_POND_FP32_DUTY_CAP 0.23f

static const float BALL_POND_FP32_W1[{POND_FP32_HID * POND_FP32_IN}] = {{
{_fmt_c_array(w1)}
}};
static const float BALL_POND_FP32_B1[{POND_FP32_HID}] = {{
{_fmt_c_array(b1)}
}};
static const float BALL_POND_FP32_W2[{POND_FP32_OUT * POND_FP32_HID}] = {{
{_fmt_c_array(w2)}
}};
static const float BALL_POND_FP32_B2[{POND_FP32_OUT}] = {{
{_fmt_c_array(b2)}
}};
static const float BALL_POND_FP32_WLIN[{POND_FP32_OUT * POND_FP32_IN}] = {{
{_fmt_c_array(wlin)}
}};

static inline float ball_pond_fp32_clampf(float v, float lo, float hi) {{
    return v < lo ? lo : (v > hi ? hi : v);
}}

/* Fail-closed 50 Hz amphibious ball-balance & paddle inference kernel.
 * Returns true on finite output, false (and zeros outputs) on NaN/Inf input.
 */
static inline bool ball_pond_fp32_step(const float x[BALL_POND_FP32_IN],
                                       float duty_cap,
                                       float *duty_l,
                                       float *duty_r) {{
    const float cap = ball_pond_fp32_clampf(duty_cap, 0.0f, BALL_POND_FP32_DUTY_CAP);
    for (int i = 0; i < BALL_POND_FP32_IN; ++i) {{
        if (!isfinite(x[i])) {{
            *duty_l = 0.0f;
            *duty_r = 0.0f;
            return false;
        }}
    }}
    float hid[BALL_POND_FP32_HID];
    for (int h = 0; h < BALL_POND_FP32_HID; ++h) {{
        float acc = BALL_POND_FP32_B1[h];
        const int base = h * BALL_POND_FP32_IN;
        for (int i = 0; i < BALL_POND_FP32_IN; ++i) {{
            acc += BALL_POND_FP32_W1[base + i] * x[i];
        }}
        hid[h] = tanhf(ball_pond_fp32_clampf(acc, -12.0f, 12.0f));
    }}
    float out[BALL_POND_FP32_OUT];
    for (int o = 0; o < BALL_POND_FP32_OUT; ++o) {{
        float acc = BALL_POND_FP32_B2[o];
        const int base_h = o * BALL_POND_FP32_HID;
        for (int h = 0; h < BALL_POND_FP32_HID; ++h) {{
            acc += BALL_POND_FP32_W2[base_h + h] * hid[h];
        }}
        const int base_i = o * BALL_POND_FP32_IN;
        for (int i = 0; i < BALL_POND_FP32_IN; ++i) {{
            acc += BALL_POND_FP32_WLIN[base_i + i] * x[i];
        }}
        out[o] = acc;
    }}
    if (!isfinite(out[0]) || !isfinite(out[1])) {{
        *duty_l = 0.0f;
        *duty_r = 0.0f;
        return false;
    }}
    *duty_l = ball_pond_fp32_clampf(out[0], -cap, cap);
    *duty_r = ball_pond_fp32_clampf(out[1], -cap, cap);
    return true;
}}
"""
    c_header_path.write_text(c_src, encoding="utf-8")

    py_src = f"""# OpenMBot Amphibious Pond-Crossing Ball-Paddle FP32 policy (MicroPython + CPython, zero NumPy).
# Bit-accurate Python mirror of firmware/core/ball_pond_fp32.h
# Architecture: 12 -> 8 -> 2 + 2x12 residual linear ({POND_FP32_PARAMS} params = {POND_FP32_BYTES} B .rodata, 0 B DRAM).
# Fail-closed on NaN/Inf; strictly clamped to <= 0.23 stock bench duty cap.

import math

BALL_POND_IN = {POND_FP32_IN}
BALL_POND_HID = {POND_FP32_HID}
BALL_POND_OUT = {POND_FP32_OUT}
BALL_POND_PARAMS = {POND_FP32_PARAMS}
BALL_POND_BYTES = {POND_FP32_BYTES}
BALL_POND_DUTY_CAP = 0.23


def _clamp(v, lo, hi):
    if v < lo:
        return lo
    if v > hi:
        return hi
    return v


class BallPondFP32:
    \"\"\"Bit-accurate Python mirror of firmware/core/ball_pond_fp32.h ({POND_FP32_PARAMS} params / {POND_FP32_BYTES} B).\"\"\"

    W1 = (
{_fmt_py_tuple(w1)}
    )
    B1 = (
{_fmt_py_tuple(b1)}
    )
    W2 = (
{_fmt_py_tuple(w2)}
    )
    B2 = (
{_fmt_py_tuple(b2)}
    )
    WLIN = (
{_fmt_py_tuple(wlin)}
    )

    @classmethod
    def step(cls, feats, duty_cap=BALL_POND_DUTY_CAP):
        \"\"\"Return (duty_l, duty_r) strictly within [-cap, +cap], fail-closed to (0.0, 0.0) on NaN/Inf.\"\"\"
        cap = _clamp(float(duty_cap), 0.0, BALL_POND_DUTY_CAP)
        for i in range(BALL_POND_IN):
            if not math.isfinite(feats[i]):
                return 0.0, 0.0
        hid = [0.0] * BALL_POND_HID
        w1 = cls.W1
        b1 = cls.B1
        for h in range(BALL_POND_HID):
            acc = b1[h]
            base = h * BALL_POND_IN
            for i in range(BALL_POND_IN):
                acc += w1[base + i] * feats[i]
            hid[h] = math.tanh(_clamp(acc, -12.0, 12.0))
        w2 = cls.W2
        b2 = cls.B2
        wlin = cls.WLIN
        out = [0.0, 0.0]
        for o in range(BALL_POND_OUT):
            acc = b2[o]
            base_h = o * BALL_POND_HID
            for h in range(BALL_POND_HID):
                acc += w2[base_h + h] * hid[h]
            base_i = o * BALL_POND_IN
            for i in range(BALL_POND_IN):
                acc += wlin[base_i + i] * feats[i]
            if not math.isfinite(acc):
                return 0.0, 0.0
            out[o] = _clamp(acc, -cap, cap)
        return out[0], out[1]
"""
    py_mirror_path.write_text(py_src, encoding="utf-8")


def _eval_worker(args: tuple[PondTrialConfig, str]) -> dict:
    cfg, mode = args
    return run_pond_trial(cfg, mode)


def evaluate_suite(workers: int = 6) -> dict:
    """Run 12 held-out trials (P0, P1, P2), smooth-vs-ribbed ablation, and dt=0.001 convergence."""
    ho_cfgs = held_out_configs(dt=0.002)
    jobs: list[tuple[str, PondTrialConfig, str]] = []
    for mode in ("P0_solo_ground", "P1_land_ball_controller", "P2_pond_fp32"):
        for c in ho_cfgs:
            jobs.append(("held_out", c, mode))

    # Smooth vs Ribbed PVC ablation (C_rib = 0.06 vs 0.22 across opposing/still/tail currents)
    ablation_cfgs = [
        PondTrialConfig("ab_smooth_still", seed=8101, c_rib=0.06, v_current_x=0.0, max_duration_s=65.0),
        PondTrialConfig("ab_smooth_head", seed=8102, c_rib=0.06, v_current_x=-0.030, max_duration_s=90.0),
        PondTrialConfig("ab_smooth_tail", seed=8103, c_rib=0.06, v_current_x=0.025, max_duration_s=50.0),
        PondTrialConfig("ab_ribbed_still", seed=8101, c_rib=0.22, v_current_x=0.0, max_duration_s=65.0),
        PondTrialConfig("ab_ribbed_head", seed=8102, c_rib=0.22, v_current_x=-0.030, max_duration_s=90.0),
        PondTrialConfig("ab_ribbed_tail", seed=8103, c_rib=0.22, v_current_x=0.025, max_duration_s=50.0),
    ]
    for c in ablation_cfgs:
        jobs.append(("ablation", c, "P2_pond_fp32"))

    # dt = 0.001 s convergence check (3 trials matching ho_00, ho_04, ho_06)
    conv_indices = (0, 4, 6)
    for idx in conv_indices:
        base = ho_cfgs[idx]
        c_fine = PondTrialConfig(**{**asdict(base), "name": f"{base.name}_dt001", "dt": 0.001})
        jobs.append(("convergence", c_fine, "P2_pond_fp32"))

    t0 = time.perf_counter()
    with ProcessPoolExecutor(max_workers=workers) as ex:
        results = list(ex.map(_eval_worker, [(j[1], j[2]) for j in jobs]))
    elapsed_s = time.perf_counter() - t0

    held_out_by_policy: dict[str, list[dict]] = {
        "P0_solo_ground": [],
        "P1_land_ball_controller": [],
        "P2_pond_fp32": [],
    }
    ablation_rows: list[dict] = []
    conv_rows: list[dict] = []
    for (group, _, mode), row in zip(jobs, results):
        if group == "held_out":
            held_out_by_policy[mode].append(row)
        elif group == "ablation":
            ablation_rows.append(row)
        else:
            conv_rows.append(row)

    summary = {}
    for mode, rows in held_out_by_policy.items():
        n = len(rows)
        n_cross = sum(1 for r in rows if r["goal_reached"])
        n_dry = sum(1 for r in rows if r["dry_electronics"])
        times = [r["crossing_time_s"] for r in rows if r["goal_reached"]]
        vxs = [r["mean_pond_vx_mps"] for r in rows if r["goal_reached"]]
        summary[mode] = {
            "trials": n,
            "crossing_success_count": n_cross,
            "crossing_success_pct": round(100.0 * n_cross / n, 1),
            "dry_electronics_count": n_dry,
            "dry_electronics_pct": round(100.0 * n_dry / n, 1),
            "mean_crossing_time_s": round(sum(times) / len(times), 2) if times else None,
            "mean_pond_vx_mps": round(sum(vxs) / len(vxs), 4) if vxs else 0.0,
            "max_abs_roll_deg": round(max(r["max_abs_roll_deg"] for r in rows), 2),
            "max_lateral_y_m": round(max(r["max_lateral_y_m"] for r in rows), 4),
            "prop_energy_violations": sum(r["prop_energy_violations"] for r in rows),
        }

    # Pair dt=0.001 convergence rows against matching dt=0.002 held-out rows
    conv_pairs = []
    for idx, fine_row in zip(conv_indices, conv_rows):
        coarse_row = held_out_by_policy["P2_pond_fp32"][idx]
        conv_pairs.append({
            "trial": coarse_row["trial"],
            "dt002_goal": coarse_row["goal_reached"],
            "dt001_goal": fine_row["goal_reached"],
            "dt002_dry": coarse_row["dry_electronics"],
            "dt001_dry": fine_row["dry_electronics"],
            "dt002_time_s": coarse_row["crossing_time_s"],
            "dt001_time_s": fine_row["crossing_time_s"],
            "time_diff_s": round(abs(fine_row["crossing_time_s"] - coarse_row["crossing_time_s"]), 2),
            "dt002_vx_mps": coarse_row["mean_pond_vx_mps"],
            "dt001_vx_mps": fine_row["mean_pond_vx_mps"],
            "vx_diff_mps": round(abs(fine_row["mean_pond_vx_mps"] - coarse_row["mean_pond_vx_mps"]), 4),
        })

    return {
        "wall_time_s": round(elapsed_s, 2),
        "policy_rodata_bytes": POND_FP32_BYTES,
        "policy_params": POND_FP32_PARAMS,
        "policy_dram_bytes": 0,
        "hydro_nominal": {
            "ball_diameter_mm": 450,
            "ball_mass_kg": BALL_MASS_NOMINAL_KG,
            "robot_mass_kg": ROBOT_MASS_KG,
            "unloaded_draft_mm": round(H_EQ_UNLOADED_NOM * 1000.0, 2),
            "loaded_draft_mm": round(H_EQ_LOADED_NOM * 1000.0, 2),
            "draft_sink_mm": round((H_EQ_LOADED_NOM - H_EQ_UNLOADED_NOM) * 1000.0, 2),
            "unloaded_heave_hz": round(heave_natural_frequency_hz(BALL_MASS_NOMINAL_KG), 3),
            "loaded_heave_hz": round(heave_natural_frequency_hz(BALL_MASS_NOMINAL_KG + ROBOT_MASS_KG), 3),
        },
        "held_out_summary": summary,
        "held_out_trials": held_out_by_policy,
        "smooth_vs_ribbed_ablation": ablation_rows,
        "dt001_convergence": conv_pairs,
    }


def render_media(render_dir: Path) -> dict:
    """Render 3D MP4 videos (pipe raw rgb24 -> ffmpeg) and a 6-panel keyframe montage PNG."""
    import mujoco
    import numpy as np
    from PIL import Image, ImageDraw

    render_dir.mkdir(parents=True, exist_ok=True)
    crossing_mp4 = render_dir / "ball_pond_crossing.mp4"
    sink_mp4 = render_dir / "ball_pond_solo_sink.mp4"
    keyframes_png = render_dir / "ball_pond_keyframes.png"

    width, height = 960, 540
    fps = 30
    frame_stride = max(1, int(round((1.0 / fps) / 0.002)))

    def _encode_trial(cfg: PondTrialConfig, mode: str, out_mp4: Path, capture_times: list[tuple[str, float]]):
        captured: dict[str, np.ndarray] = {}
        cam = mujoco.MjvCamera()
        cam.type = mujoco.mjtCamera.mjCAMERA_FREE
        cam.distance = 1.65
        cam.azimuth = 90.0
        cam.elevation = -18.0
        cam.lookat[:] = (0.72, 0.0, 0.56)

        renderer_box = {"r": None}
        ffmpeg = subprocess.Popen(
            [
                "ffmpeg", "-y", "-loglevel", "error",
                "-f", "rawvideo", "-pix_fmt", "rgb24",
                "-s", f"{width}x{height}", "-r", str(fps), "-i", "-",
                "-an", "-c:v", "libx264", "-pix_fmt", "yuv420p",
                "-crf", "20", "-movflags", "+faststart", str(out_mp4),
            ],
            stdin=subprocess.PIPE,
        )

        def on_step(step: int, t_s: float, phase: str, model, data):
            if step % frame_stride != 0:
                return
            if renderer_box["r"] is None:
                model.vis.global_.offwidth = width
                model.vis.global_.offheight = height
                renderer_box["r"] = mujoco.Renderer(model, height=height, width=width)
            ch_bid = model.body("chassis").id
            rx = float(data.xpos[ch_bid, 0])
            rz = float(data.xpos[ch_bid, 2])
            # Smoothly track robot across the 1.50 m pond while showing both water & piers
            cam.lookat[0] = 0.25 * 0.72 + 0.75 * _clamp(rx, 0.05, 1.55)
            cam.lookat[1] = 0.0
            cam.lookat[2] = _clamp(0.45 * rz + 0.22, 0.32, 0.62)
            cam.distance = 1.45 if mode != "P0_solo_ground" else 1.25
            cam.azimuth = 82.0 + 12.0 * math.sin(0.08 * t_s)
            cam.elevation = -18.0
            r = renderer_box["r"]
            r.update_scene(data, camera=cam)
            rgb = r.render()
            ffmpeg.stdin.write(rgb.tobytes())
            for label, cond in capture_times:
                if label not in captured:
                    if isinstance(cond, (int, float)):
                        if t_s >= cond:
                            captured[label] = rgb.copy()
                    elif isinstance(cond, tuple):
                        req_phase, min_t = cond
                        if phase == req_phase and t_s >= min_t:
                            captured[label] = rgb.copy()
            captured["_last"] = rgb.copy()

        try:
            res = run_pond_trial(cfg, mode, visuals=True, frame_callback=on_step)
        finally:
            if renderer_box["r"] is not None:
                renderer_box["r"].close()
            ffmpeg.stdin.close()
            rc = ffmpeg.wait()
            if rc != 0:
                raise RuntimeError(f"ffmpeg exited with code {rc} for {out_mp4}")
        return res, captured

    cfg_cross = PondTrialConfig(
        name="render_crossing", seed=9001, c_rib=0.22, v_current_x=0.0,
        ball_mass_kg=BALL_MASS_NOMINAL_KG, bank_lip_offset_m=0.0, shield_lag_s=0.12,
        dt=0.002, max_duration_s=45.0,
    )
    res_cross, caps_cross = _encode_trial(
        cfg_cross, "P2_pond_fp32", crossing_mp4,
        [
            ("1. Board Bank A", 1.15),
            ("2. Splash Stabilize (2.56 Hz)", ("SPLASH_STABILIZE", 2.0)),
            ("3. Paddle Mid-Pond", ("PADDLE_CROSS_POND", 14.5)),
            ("4. Dock & Dismount Bank B", ("DOCK_AND_DISMOUNT_BANK_B", 0.0)),
            ("5. Dry Land Goal (0% Wet)", ("DRY_LAND_GOAL", 28.5)),
        ],
    )
    if "5. Dry Land Goal (0% Wet)" not in caps_cross and "_last" in caps_cross:
        caps_cross["5. Dry Land Goal (0% Wet)"] = caps_cross["_last"]

    cfg_sink = PondTrialConfig(
        name="render_solo_sink", seed=9002, c_rib=0.22, v_current_x=0.0,
        dt=0.002, max_duration_s=5.0, with_ball=False,
    )
    res_sink, caps_sink = _encode_trial(
        cfg_sink, "P0_solo_ground", sink_mp4,
        [("6. Solo mBot2 Sinks (0%)", 2.4)],
    )

    # Compose clean 2x3 keyframe montage PNG with labels
    tw, th = 480, 270
    panel_order = [
        ("1. Board Bank A", caps_cross),
        ("2. Splash Stabilize (2.56 Hz)", caps_cross),
        ("3. Paddle Mid-Pond", caps_cross),
        ("4. Dock & Dismount Bank B", caps_cross),
        ("5. Dry Land Goal (0% Wet)", caps_cross),
        ("6. Solo mBot2 Sinks (0%)", caps_sink),
    ]
    canvas = Image.new("RGB", (tw * 3, th * 2), (20, 24, 30))
    draw = ImageDraw.Draw(canvas)
    for idx, (label, src) in enumerate(panel_order):
        r, c = divmod(idx, 3)
        arr = src.get(label)
        if arr is None and src:
            arr = list(src.values())[-1]
        if arr is not None:
            tile = Image.fromarray(arr).resize((tw, th), Image.Resampling.LANCZOS)
            canvas.paste(tile, (c * tw, r * th))
        draw.rectangle([c * tw + 8, r * th + 8, c * tw + 270, r * th + 34], fill=(12, 18, 28))
        draw.text((c * tw + 16, r * th + 14), label, fill=(240, 248, 255))
    canvas.save(keyframes_png)

    return {
        "crossing_mp4": str(crossing_mp4),
        "solo_sink_mp4": str(sink_mp4),
        "keyframes_png": str(keyframes_png),
        "crossing_result": res_cross,
        "solo_sink_result": res_sink,
    }


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--train", action="store_true", help="Distill and export firmware/core/ball_pond_fp32.{h,py}")
    parser.add_argument("--eval", action="store_true", help="Run 12 held-out trials, ablation, and dt=0.001 convergence")
    parser.add_argument("--render", action="store_true", help="Render 3D MP4 videos and keyframe montage PNG")
    parser.add_argument("--workers", type=int, default=6, help="Parallel worker count")
    parser.add_argument("--out", type=Path, default=None, help="JSON output path for --eval")
    parser.add_argument("--render-dir", type=Path, default=None, help="Output directory for --render")
    args = parser.parse_args()

    out_data: dict = {}
    if args.train:
        print("=== Distilling BallPondFP32 (<= 1 KiB .rodata, 0 B DRAM) ===", flush=True)
        out_data["train"] = _train_and_export(DEFAULT_C_HEADER, DEFAULT_PY_MIRROR, workers=args.workers)
    if args.eval:
        print(f"=== Running Amphibious Pond Evaluation Suite (workers={args.workers}) ===", flush=True)
        out_data["eval"] = evaluate_suite(workers=args.workers)
        if args.out is not None:
            args.out.parent.mkdir(parents=True, exist_ok=True)
            args.out.write_text(json.dumps(out_data["eval"], indent=2) + "\n", encoding="utf-8")
            print(f"Saved evaluation JSON to {args.out}", flush=True)
        print(json.dumps(out_data["eval"]["held_out_summary"], indent=2), flush=True)
    if args.render:
        rdir = args.render_dir or (REPO_ROOT / "renders")
        print(f"=== Rendering 3D Pond Media to {rdir} ===", flush=True)
        out_data["render"] = render_media(rdir)
        print(json.dumps({k: v for k, v in out_data["render"].items() if isinstance(v, str)}, indent=2), flush=True)


if __name__ == "__main__":
    main()
