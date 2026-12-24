"""Bi-Directional Smooth `2-Wheel Balancing <-> 3-Wheel Caster Driving` Transitions
for 204 mm & 220 mm PETG+TPU Wheels (Mode 1 Caster Drop-Spacer + Mode 2 TPU Nose-Skid Soft Park).

Models exact CAD-traced Mode 1 hardware from `openmbot.model.big_wheel_physics`:
  - `big_204` Mode 1: Ø204 mm wheels + 24.9 g PETG drop-spacer (+69.75 mm) + dropped stock crowned roller
    (`eq_pitch = +71.07 deg`, rear clearance +33.4 mm, popup/brake torque margin 2.57x).
  - `big_220` Mode 1: Ø220 mm wheels + 26.8 g PETG drop-spacer (+77.75 mm) + dropped stock crowned roller
    (`eq_pitch = +73.01 deg`, rear clearance +41.4 mm, popup/brake torque margin 2.52x).

Benchmarks (100% strictly causal stock 200 Hz IMU + 50 Hz wheel encoders, zero privileged ground truth)
in BOTH MuJoCo and zero-shot real Gazebo Harmonic/DART:
  1. `m1_naive_cutoff_drop`   (Baseline): Cut balance power at +71 deg -> measures hard caster clash/bounce
  2. `m1_soft_land_to_drive`  (Mode 1):   Balanced cruise -> gravity-braked flared touchdown -> 3-wheel drive
  3. `m1_drive_to_balance`    (Mode 1):   Rolling 3-wheel caster drive -> smooth pop-up -> 2-wheel cruise
  4. `m1_full_roundtrip`      (Mode 1):   3-wheel drive -> pop-up -> 2-wheel balance -> soft land -> 3-wheel drive
  5. `m2_soft_park_and_rise`  (Mode 2):   Balanced +56.3 deg -> soft park on TPU nose-skid -> self-standup

Simulation-only qualification; ZERO physical hardware actuation (`SECURITY.md`).
"""
from __future__ import annotations

import argparse
from concurrent.futures import ThreadPoolExecutor, as_completed
from dataclasses import dataclass
import json
import math
import os
from pathlib import Path
import subprocess
import time
from typing import Any
import xml.etree.ElementTree as ET

import numpy as np

from firmware.core.wheelie_fp32 import (
    WHEELIE_BIG_HID,
    WHEELIE_BIG_WHEEL_EQ_PITCH_RAD,
    WHEELIE_BIG_WHEEL_PITCH_SCALE,
    WHEELIE_BIG_WHEEL_V_SCALE,
    WHEELIE_MODE_BIG_WHEELS,
    WheelieBigWheelOuter,
    WheeliePolicyFP32,
    WheelieStateTracker,
    wheelie_world_yaw_rate,
)
from openmbot.model.big_wheel_physics import (
    BIG_WHEEL_SPECS,
    CASTER_SPACER_SPECS,
    big_wheel_eq_pitch_rad,
    big_wheel_mode1_caster_origin,
    big_wheel_mode1_eq_pitch_rad,
    big_wheel_mode1_links,
)
from sim.gazebo.train_big_wheel_locomotion import (
    BRAKE_TORQUE_NM,
    DEFAULT_IMAGE,
    FREE_SPEED_RPS,
    REPO_ROOT,
    STALL_TORQUE_NM,
    LocoEpisode,
    _attitude_from_quat_wxyz,
    _attitude_from_rot,
    _clamp,
    _wrap,
    build_loco_gazebo_sdf,
    build_loco_mj_model,
)

TRANS_CASTER_DRIVE = 0
TRANS_POPUP = 1
TRANS_BALANCING = 2
TRANS_SOFT_LAND = 3

SCENARIOS: tuple[str, ...] = (
    "m1_naive_cutoff_drop",
    "m1_soft_land_to_drive",
    "m1_drive_to_balance",
    "m1_full_roundtrip",
    "m2_naive_cutoff_drop",
    "m2_soft_park_and_rise",
)


# ---------------------------------------------------------------------------
# Causal Zero-Heap Bi-Directional Transition Controller
# ---------------------------------------------------------------------------

class BigWheelTransitionController:
    """Strictly causal state machine for seamless `3-wheel caster <-> 2-wheel balancing` transitions.

    Uses exact gravity-torque feedforward + motor back-EMF compensation + damped pitch-rate tracking
    with pre-touchdown flare for zero-clash landings and zero-overshoot pop-ups.
    """

    __slots__ = (
        "state",
        "eq_pitch_rad",
        "land_pitch_rad",
        "v_free_mps",
        "grav_ff",
        "pitch_ref",
        "pre_brake_s",
        "settle_s",
        "blend_s",
        "last_uv",
        "outer",
    )

    def __init__(
        self,
        *,
        eq_pitch_rad: float,
        land_pitch_rad: float = 0.0,
        v_free_mps: float = 3.74,
        grav_ff: float = 0.42,
        initial_state: int = TRANS_CASTER_DRIVE,
    ):
        self.eq_pitch_rad = float(eq_pitch_rad)
        self.land_pitch_rad = float(land_pitch_rad)
        self.v_free_mps = float(v_free_mps)
        self.grav_ff = float(grav_ff)
        self.state = int(initial_state)
        self.pitch_ref = self.eq_pitch_rad if initial_state == TRANS_BALANCING else self.land_pitch_rad
        self.pre_brake_s = 0.0
        self.settle_s = 0.0
        self.blend_s = 0.0
        self.last_uv = 0.0
        self.outer = WheelieBigWheelOuter(eq_pitch_rad=self.eq_pitch_rad, standup_done=(initial_state == TRANS_BALANCING))

    def request_balance(self, pitch_est: float) -> None:
        if self.state in (TRANS_CASTER_DRIVE, TRANS_SOFT_LAND):
            self.state = TRANS_POPUP
            self.pitch_ref = float(pitch_est)
            self.pre_brake_s = 0.0
            self.settle_s = 0.0

    def request_caster_land(self, pitch_est: float) -> None:
        if self.state in (TRANS_BALANCING, TRANS_POPUP):
            self.state = TRANS_SOFT_LAND
            self.pitch_ref = float(pitch_est)
            # For large >90 deg Mode-2 soft-park arcs onto a non-rolling high-grip TPU nose-skid,
            # pre-roll backward so gravity-braking forward acceleration brings v <= 0 at skid contact!
            arc = self.eq_pitch_rad - self.land_pitch_rad
            self.pre_brake_s = 1.90 if arc > 1.55 else 0.0
            self.settle_s = 0.0

    def step(
        self,
        *,
        v_cmd: float,
        w_cmd: float,
        v_wheel: float,
        v_lpf: float,
        pitch_est: float,
        pitch_rate: float,
        w_yaw_world: float,
        tracker: WheelieStateTracker,
        v_l: float,
        v_r: float,
        sf_x: float,
        sf_y: float,
        hf_vib: float,
        dt: float = 0.020,
        naive_cutoff: bool = False,
    ) -> tuple[float, float, float, float]:
        """Execute one 50 Hz causal step -> (u_l, u_r, u_v, u_w)."""
        if self.state == TRANS_BALANCING:
            target_pitch, w_req, v_ref = self.outer.step(v_cmd, w_cmd, v_lpf, pitch_est, dt=dt)
            u_l, u_r, u_v, u_w, _ = tracker.step(
                mode=WHEELIE_MODE_BIG_WHEELS,
                v_l=v_l, v_r=v_r, sf_x=sf_x, sf_y=sf_y,
                pitch_rate=pitch_rate, gyro_z=w_yaw_world, imu_hf_vib=hf_vib,
                target_pitch=target_pitch, w_req=w_req, v_req_hint=v_ref, dt=dt,
            )
            self.last_uv = u_v
            return u_l, u_r, u_v, u_w

        # Keep tracker traction/odometry warm during non-balancing phases too!
        tracker.build_features(
            v_l=v_l, v_r=v_r, sf_x=sf_x, sf_y=sf_y,
            pitch_rate=pitch_rate, gyro_z=w_yaw_world, imu_hf_vib=hf_vib,
            target_pitch=self.eq_pitch_rad, w_req=w_cmd, v_req_hint=v_cmd, dt=dt,
        )

        if self.state == TRANS_SOFT_LAND:
            if naive_cutoff:
                # Unassisted baseline: zero motor torque -> chassis free-falls onto caster/skid
                u_v, u_w = 0.0, 0.0
                if pitch_est <= self.land_pitch_rad + 0.06 and abs(pitch_rate) < 0.35:
                    self.settle_s += dt
                    if self.settle_s >= 0.12:
                        self.state = TRANS_CASTER_DRIVE
                        self.blend_s = 0.0
                        self.last_uv = 0.0
                else:
                    self.settle_s = 0.0
                tracker.prev_v = 0.0
                return 0.0, 0.0, 0.0, 0.0

            # Optional causal pre-brake/reverse-start for deep >90 deg Mode-2 arcs
            if self.pre_brake_s > 0.0:
                self.pre_brake_s = max(0.0, self.pre_brake_s - dt)
                self.pitch_ref = float(pitch_est)
                # Once backward speed reaches -0.75 m/s, begin the gravity-braked descent immediately!
                if v_lpf <= -0.75:
                    self.pre_brake_s = 0.0
                target_pitch, w_req, v_ref = self.outer.step(-1.00, 0.0, v_lpf, pitch_est, dt=dt)
                u_l, u_r, u_v, u_w, _ = tracker.step(
                    mode=WHEELIE_MODE_BIG_WHEELS,
                    v_l=v_l, v_r=v_r, sf_x=sf_x, sf_y=sf_y,
                    pitch_rate=pitch_rate, gyro_z=w_yaw_world, imu_hf_vib=hf_vib,
                    target_pitch=target_pitch, w_req=w_req, v_req_hint=v_ref, dt=dt,
                )
                self.last_uv = u_v
                return u_l, u_r, u_v, u_w

            # Active gravity-braked smooth descent + pre-touchdown flare!
            arc = self.eq_pitch_rad - self.land_pitch_rad
            cruise_rate = -2.05 if arc > 1.55 else -1.25
            flare_band = 0.34  # ~19 deg flare window above floor contact
            rem = self.pitch_ref - self.land_pitch_rad
            if rem > flare_band:
                rate_ref = cruise_rate
            elif rem > 0.0:
                frac = _clamp(rem / flare_band, 0.0, 1.0)
                rate_ref = -(0.14 + (abs(cruise_rate) - 0.14) * frac)
            else:
                rate_ref = -0.06

            # Keep pitch_ref gently tethered to actual pitch_est; allow -0.05 rad past land_pitch so it never hovers 1-2 deg above contact
            self.pitch_ref = max(self.land_pitch_rad - 0.05, min(self.pitch_ref + rate_ref * dt, pitch_est + 0.10))

            # Exact gravity torque feedforward + back-EMF compensation + damped pitch-rate tracking
            u_grav = self.grav_ff * math.sin(_clamp(self.eq_pitch_rad - pitch_est, -1.55, 1.55))
            u_bemf = _clamp(v_wheel / max(1.0, self.v_free_mps), -0.82, 0.82)
            u_fb = 2.10 * (self.pitch_ref - pitch_est) + 0.52 * (rate_ref - pitch_rate)
            u_v = _clamp(u_grav + u_bemf + u_fb, -0.75, 0.98)
            u_w = _clamp(0.18 * (w_cmd - w_yaw_world), -0.35, 0.35)

            # Causal touchdown detection: wait until pitch actually reaches land_pitch & settles!
            tol = 0.045 if arc > 1.55 else 0.018
            if pitch_est <= self.land_pitch_rad + tol and abs(pitch_rate) < 0.45:
                self.settle_s += dt
                if self.settle_s >= 0.06:
                    self.state = TRANS_CASTER_DRIVE
                    self.blend_s = 0.12  # gentle 120 ms cross-fade (floor now supports gravity!)
                    self.last_uv = _clamp(u_v, -0.30, 0.30)
            else:
                self.settle_s = 0.0

            tracker.prev_v = u_v
            self.last_uv = u_v
            return _clamp(u_v - u_w, -1.0, 1.0), _clamp(u_v + u_w, -1.0, 1.0), u_v, u_w

        if self.state == TRANS_POPUP:
            # For deep Mode-2 nose-skid rest (pitch < -20 deg), use the proven MLP standup kick
            # until the chassis clears horizontal, then smoothly capture equilibrium!
            if self.land_pitch_rad < -0.20:
                u_l, u_r, u_v, u_w, _ = tracker.step(
                    mode=WHEELIE_MODE_BIG_WHEELS,
                    v_l=v_l, v_r=v_r, sf_x=sf_x, sf_y=sf_y,
                    pitch_rate=pitch_rate, gyro_z=w_yaw_world, imu_hf_vib=hf_vib,
                    target_pitch=self.eq_pitch_rad + 0.20943951, w_req=0.0, v_req_hint=0.0, dt=dt,
                )
                if pitch_est >= self.eq_pitch_rad - 0.31415927:
                    self.state = TRANS_BALANCING
                    self.outer.standup_done = True
                    self.outer.v_int = 0.0
                    self.outer.v_ref = _clamp(v_lpf, -0.8, 0.8)
                self.last_uv = u_v
                return u_l, u_r, u_v, u_w

            # Mode-1 smooth controlled pitch-up from 0 deg caster -> eq_pitch with arrival flare!
            rem = self.eq_pitch_rad - self.pitch_ref
            decel_band = 0.30  # ~17 deg arrival flare prevents backward flip overshoot!
            if rem > decel_band:
                rate_ref = 2.10
            elif rem > 0.0:
                frac = _clamp(rem / decel_band, 0.0, 1.0)
                rate_ref = 0.35 + (2.10 - 0.35) * frac
            else:
                rate_ref = 0.0
            self.pitch_ref = min(self.eq_pitch_rad, max(self.pitch_ref + rate_ref * dt, pitch_est - 0.14))

            u_grav = self.grav_ff * math.sin(_clamp(self.eq_pitch_rad - pitch_est, -1.55, 1.55))
            u_bemf = _clamp(v_wheel / max(1.0, self.v_free_mps), -0.80, 0.80)
            u_fb = 2.10 * (self.pitch_ref - pitch_est) + 0.38 * (rate_ref - pitch_rate)
            u_v = _clamp(u_grav + u_bemf + u_fb, -0.70, 0.98)
            u_w = _clamp(0.16 * (w_cmd - w_yaw_world), -0.35, 0.35)

            # Bumpless capture into 2-wheel balancing once within 10 deg of equilibrium & calm rate
            if pitch_est >= self.eq_pitch_rad - 0.18 and pitch_rate < 1.8:
                self.state = TRANS_BALANCING
                self.outer.standup_done = True
                self.outer.v_int = 0.0
                self.outer.v_ref = _clamp(v_lpf, -0.8, 0.8)

            tracker.prev_v = u_v
            self.last_uv = u_v
            return _clamp(u_v - u_w, -1.0, 1.0), _clamp(u_v + u_w, -1.0, 1.0), u_v, u_w

        # TRANS_CASTER_DRIVE: normal 3-wheel differential drive (or zero-torque coast-park on Mode-2 TPU nose-skid)
        if self.land_pitch_rad < -0.20 and abs(v_cmd) < 0.05 and abs(w_cmd) < 0.05:
            # Mode-2 TPU nose-skid park: NEVER apply negative braking torque while gliding on high-grip TPU skid!
            u_v, u_w = 0.0, 0.0
            self.blend_s = 0.0
            tracker.prev_v = 0.0
            self.last_uv = 0.0
            return 0.0, 0.0, 0.0, 0.0

        u_drive = _clamp(v_cmd / max(1.0, self.v_free_mps) + 0.35 * (v_cmd - v_wheel), -0.40, 0.40)
        # Keep drive acceleration gentle enough not to accidentally pop a wheelie during 3-wheel driving!
        if self.blend_s > 0.0:
            alpha = _clamp(self.blend_s / 0.12, 0.0, 1.0)
            u_v = alpha * self.last_uv + (1.0 - alpha) * u_drive
            self.blend_s = max(0.0, self.blend_s - dt)
        else:
            u_v = u_drive
        u_w = _clamp(0.18 * w_cmd + 0.14 * (w_cmd - w_yaw_world), -0.55, 0.55)
        tracker.prev_v = u_v
        self.last_uv = u_v
        return _clamp(u_v - u_w, -1.0, 1.0), _clamp(u_v + u_w, -1.0, 1.0), u_v, u_w


# ---------------------------------------------------------------------------
# Mode 1 MuJoCo & Gazebo Harmonic Model Builders (CAD-Traced Drop-Spacer + Stock Axle)
# ---------------------------------------------------------------------------

def build_mode1_mj_model(wheel_profile: str, mu: float = 0.84, dt: float = 0.002, *, visuals: bool = False):
    """Build exact Mode-1 MuJoCo model: 204/220 mm PETG+TPU wheels + PETG drop-spacer + dropped stock_axle caster."""
    import mujoco
    from sim.mujoco.robot_model import node, stock_model

    wspec = BIG_WHEEL_SPECS[wheel_profile]
    sp = CASTER_SPACER_SPECS[wheel_profile]
    links = big_wheel_mode1_links(wheel_profile)
    c_origin = big_wheel_mode1_caster_origin(wheel_profile)

    xml_str, assets = stock_model(dt=dt, visuals=visuals, stand=False, caster_profile="stock_axle")
    root = ET.fromstring(xml_str)
    wb = root.find("worldbody")
    assert wb is not None

    floor = wb.find("geom[@name='floor']")
    if floor is not None:
        floor.set("friction", f"{mu:.4f} 0.003 0.0001")
        if visuals:
            floor.set("size", "20 20 0.1")
            floor.set("rgba", "0.86 0.88 0.90 1")
            asset = root.find("asset")
            if asset is not None:
                ET.SubElement(
                    asset, "texture", name="m1_grid_tex", type="2d", builtin="checker",
                    rgb1="0.88 0.90 0.92", rgb2="0.76 0.80 0.84", width="512", height="512",
                )
                ET.SubElement(
                    asset, "material", name="m1_grid_mat", texture="m1_grid_tex",
                    texrepeat="24 24", reflectance="0.08",
                )
                floor.set("material", "m1_grid_mat")
            ET.SubElement(wb, "light", pos="2.0 -3.0 4.5", dir="-0.3 0.5 -1", diffuse="0.95 0.95 0.95", specular="0.2 0.2 0.2")
            ET.SubElement(wb, "light", pos="-2.0 3.0 3.5", dir="0.3 -0.5 -1", diffuse="0.55 0.55 0.55", castshadow="false")

    chassis = wb.find("body[@name='chassis']")
    assert chassis is not None
    chassis.set("pos", f"0.0 0.0 {wspec.radius_m + 0.0002}")

    ch_in = chassis.find("inertial")
    if ch_in is not None:
        cp = links["base_link"]
        ch_in.set("pos", " ".join(str(x) for x in cp.centroid_m))
        ch_in.set("mass", str(cp.mass_kg))
        ch_in.set("fullinertia", " ".join(str(x) for x in cp.tensor_kg_m2))

    # Add visible PETG drop-spacer column (non-colliding strut visually connecting flange to dropped caster)
    z_top = -0.01655
    node(
        chassis, "geom", name="caster_drop_spacer", type="box",
        pos=(sp.mount_x_m, 0.0, z_top - 0.5 * sp.drop_m),
        size=(0.5 * sp.size_x_m, 0.5 * sp.size_y_m, 0.5 * sp.drop_m),
        group=0, contype=0, conaffinity=0, rgba=(0.18, 0.20, 0.24, 1.0),
    )

    # Shift quad collision box down by drop_m (Mode 1 carries Quad RGB at bottom of drop-spacer)
    quad_g = chassis.find("geom[@name='quad']")
    if quad_g is not None and quad_g.get("pos"):
        qx, qy, qz = (float(v) for v in quad_g.get("pos", "0 0 0").split())
        quad_g.set("pos", f"{qx:.6f} {qy:.6f} {qz - sp.drop_m:.6f}")

    # Reposition stock_axle caster body down to exact Mode-1 ground-tangent origin!
    caster_body = chassis.find("body[@name='caster']")
    assert caster_body is not None
    caster_body.set("pos", f"{c_origin[0]:.6f} {c_origin[1]:.6f} {c_origin[2]:.6f}")
    for g in caster_body.findall("geom"):
        g.set("group", "0")
        g.set("rgba", "0.92 0.92 0.94 1.0")
    cin = caster_body.find("inertial")
    if cin is not None:
        cl = links["caster_link"]
        cin.set("pos", "0 0 0")
        cin.set("mass", str(cl.mass_kg))
        cin.set("fullinertia", " ".join(str(x) for x in cl.tensor_kg_m2))

    # Replace left & right wheels with exact 204/220 mm PETG+TPU wheels
    for side, sign in (("left", 1.0), ("right", -1.0)):
        wb_node = chassis.find(f"body[@name='{side}_wheel']")
        assert wb_node is not None
        wb_node.set("pos", f"0.0 {sign * wspec.half_track_m:.6f} 0.0")
        win = wb_node.find("inertial")
        wp = links[f"{side}_wheel"]
        if win is not None:
            win.set("pos", "0 0 0")
            win.set("mass", str(wp.mass_kg))
            win.set("fullinertia", " ".join(str(x) for x in wp.tensor_kg_m2))
        jnt = wb_node.find(f"joint[@name='{side}_hinge']")
        if jnt is not None:
            jnt.set("armature", "0.00012")
            jnt.set("damping", "0.00015")
        for g in list(wb_node.findall("geom")):
            wb_node.remove(g)
        node(
            wb_node, "geom", name=f"{side}_tread", type="cylinder",
            size=(wspec.radius_m, 0.5 * wspec.width_m), euler=(math.pi / 2.0, 0.0, 0.0),
            group=0, condim=6, contype=2, conaffinity=1,
            friction=(mu, 0.003, 0.00008), solref=(0.005, 1.0), rgba=(0.10, 0.13, 0.16, 1.0),
        )
        if visuals:
            node(
                wb_node, "geom", name=f"{side}_hub_vis", type="cylinder",
                size=(wspec.radius_m * 0.88, 0.5 * wspec.width_m + 0.0008),
                euler=(math.pi / 2.0, 0.0, 0.0), group=0, contype=0, conaffinity=0,
                rgba=(0.14, 0.62, 0.72, 1.0),  # teal Mode-1 hub distinguishes from orange Mode-2!
            )
            node(
                wb_node, "geom", name=f"{side}_spoke_a", type="box",
                size=(wspec.radius_m * 0.84, 0.5 * wspec.width_m + 0.0014, 0.007),
                group=0, contype=0, conaffinity=0, rgba=(0.96, 0.97, 0.98, 1.0),
            )
            node(
                wb_node, "geom", name=f"{side}_spoke_b", type="box",
                size=(0.007, 0.5 * wspec.width_m + 0.0014, wspec.radius_m * 0.84),
                group=0, contype=0, conaffinity=0, rgba=(0.96, 0.97, 0.98, 1.0),
            )

    return mujoco.MjModel.from_xml_string(ET.tostring(root, encoding="unicode"), assets)


def build_mode1_gazebo_sdf(
    out_path: Path,
    *,
    wheel_profile: str = "big_204",
    init_pitch_rad: float = 0.0,
    mu: float = 0.84,
) -> ET.ElementTree:
    """Build unobstructed 60x60 m Gazebo Harmonic/DART SDF for Mode-1 (204/220 mm + drop-spacer + stock_axle)."""
    from sim.gazebo import generate

    wspec = BIG_WHEEL_SPECS[wheel_profile]
    links = big_wheel_mode1_links(wheel_profile)
    c_origin = big_wheel_mode1_caster_origin(wheel_profile)

    tree = generate.build(
        (0.0055, 0.012, 0.00006), None,
        STALL_TORQUE_NM, BRAKE_TORQUE_NM, 0.11,
        limit_fixtures=False, caster_profile="stock_axle",
    )
    world = tree.getroot().find("world")
    assert world is not None

    for p in list(world.findall("plugin")):
        if "sensors-system" in (p.get("filename") or ""):
            world.remove(p)

    # Strip bench walls/fixtures and expand floor to 60x60 m
    for m in list(world.findall("model")):
        if m.get("name") not in ("office_floor", "openmbot"):
            world.remove(m)
    floor_m = world.find("model[@name='office_floor']")
    if floor_m is not None:
        fp = floor_m.find("pose")
        if fp is not None:
            fp.text = "0 0 -0.025 0 0 0"
        for sz in floor_m.findall(".//box/size"):
            sz.text = "60 60 0.05"
        for mu_el in floor_m.findall(".//friction/ode/mu") + floor_m.findall(".//friction/ode/mu2"):
            mu_el.text = f"{mu:.4f}"

    model = world.find("model[@name='openmbot']")
    assert model is not None
    for link in model.findall("link"):
        for s in list(link.findall("sensor")):
            if s.get("type") in ("camera", "gpu_lidar"):
                link.remove(s)

    pose_el = model.find("pose")
    if pose_el is not None:
        pose_el.text = f"0 0 {wspec.radius_m + 0.001:.6f} 0 {-init_pitch_rad:.6f} 0"

    base_link = model.find("link[@name='base_link']")
    assert base_link is not None
    old_in = base_link.find("inertial")
    if old_in is not None:
        base_link.remove(old_in)
    generate.inertia(base_link, links["base_link"])

    # Drop stock_axle caster_link & caster_joint to exact Mode-1 ground-tangent origin
    cl = model.find("link[@name='caster_link']")
    assert cl is not None
    cp_el = cl.find("pose")
    if cp_el is not None:
        cp_el.text = f"{c_origin[0]:.6f} {c_origin[1]:.6f} {c_origin[2]:.6f} 0 0 0"
    old_ci = cl.find("inertial")
    if old_ci is not None:
        cl.remove(old_ci)
    generate.inertia(cl, links["caster_link"])

    # Update wheels to 204/220 mm CAD dimensions, track, inertia
    for side, sign in (("left", 1.0), ("right", -1.0)):
        wl = model.find(f"link[@name='{side}_wheel_link']")
        assert wl is not None
        wp_el = wl.find("pose")
        if wp_el is not None:
            wp_el.text = f"0 {sign * wspec.half_track_m:.6f} 0 0 0 0"
        old_wi = wl.find("inertial")
        if old_wi is not None:
            wl.remove(old_wi)
        generate.inertia(wl, links[f"{side}_wheel"])
        for col in list(wl.findall("collision")):
            wl.remove(col)
        generate.shape(
            wl, "tire",
            {"cylinder": {"radius": wspec.radius_m, "length": wspec.width_m}},
            (0, 0, 0, math.pi / 2.0, 0, 0),
            friction=mu,
        )

    for plug in model.findall("plugin"):
        if "wheel-slip" in (plug.get("filename") or ""):
            for w_el in plug.findall("wheel"):
                r_el = w_el.find("wheel_radius")
                if r_el is not None:
                    r_el.text = f"{wspec.radius_m:.6f}"
    for jnt in model.findall("joint"):
        if jnt.get("name") in ("left_wheel_joint", "right_wheel_joint"):
            vel = jnt.find(".//limit/velocity")
            if vel is not None:
                vel.text = f"{FREE_SPEED_RPS:.6f}"

    out_path.parent.mkdir(parents=True, exist_ok=True)
    ET.indent(tree, space="  ")
    tree.write(out_path, encoding="utf-8", xml_declaration=True)
    return tree


# ---------------------------------------------------------------------------
# Scenario Schedule & MuJoCo Runner
# ---------------------------------------------------------------------------

def _transition_schedule(scenario: str, t_s: float, ctrl: BigWheelTransitionController, pitch_est: float, yaw_est: float) -> tuple[float, float]:
    """Drive mission timeline and return causal (v_cmd_mps, w_cmd_rps)."""
    if scenario in ("m1_naive_cutoff_drop", "m1_soft_land_to_drive"):
        if t_s < 1.8:
            return 0.35, _clamp(2.2 * _wrap(0.0 - yaw_est), -2.0, 2.0)
        if t_s >= 1.8 and ctrl.state == TRANS_BALANCING:
            ctrl.request_caster_land(pitch_est)
        if t_s < 5.0:
            return 0.55, _clamp(2.0 * _wrap(0.0 - yaw_est), -2.0, 2.0)
        if t_s < 7.0:
            return 0.50, _clamp(2.0 * _wrap(math.radians(60.0) - yaw_est), -2.0, 2.0)
        return 0.0, 0.0

    if scenario == "m1_drive_to_balance":
        if t_s < 1.6:
            return 0.40, _clamp(2.0 * _wrap(0.0 - yaw_est), -2.0, 2.0)
        if t_s >= 1.6 and ctrl.state == TRANS_CASTER_DRIVE:
            ctrl.request_balance(pitch_est)
        if t_s < 6.2:
            return 0.50, _clamp(2.2 * _wrap(0.0 - yaw_est), -2.0, 2.0)
        return 0.0, _clamp(2.2 * _wrap(0.0 - yaw_est), -2.0, 2.0)

    if scenario == "m1_full_roundtrip":
        # 0..1.8s: 3-wheel caster drive -> 1.8s: pop-up -> 2.5..6.8s: 2-wheel balance cruise+turn
        # -> 6.8s: feather-soft touchdown -> 8.2..12.8s: 3-wheel caster drive+turn -> stop
        if t_s < 1.8:
            return 0.40, _clamp(2.0 * _wrap(0.0 - yaw_est), -2.0, 2.0)
        if 1.8 <= t_s < 6.8:
            if ctrl.state == TRANS_CASTER_DRIVE:
                ctrl.request_balance(pitch_est)
            yaw_ref = math.radians(40.0) if t_s > 4.2 else 0.0
            v_c = 0.55 if t_s < 6.2 else 0.25
            return v_c, _clamp(2.2 * _wrap(yaw_ref - yaw_est), -2.0, 2.0)
        if ctrl.state in (TRANS_BALANCING, TRANS_POPUP):
            ctrl.request_caster_land(pitch_est)
        if t_s < 11.4:
            yaw_ref = math.radians(105.0) if t_s > 9.4 else math.radians(40.0)
            return 0.55, _clamp(2.0 * _wrap(yaw_ref - yaw_est), -2.0, 2.0)
        return 0.0, 0.0

    # m2_naive_cutoff_drop / m2_soft_park_and_rise
    if t_s < 1.5:
        return 0.0, 0.0
    if 1.5 <= t_s < 6.0:
        if ctrl.state == TRANS_BALANCING:
            ctrl.request_caster_land(pitch_est)
        return 0.0, 0.0
    if scenario == "m2_soft_park_and_rise" and ctrl.state == TRANS_CASTER_DRIVE:
        ctrl.request_balance(pitch_est)
    return 0.0, 0.0


def run_transition_mujoco(
    scenario: str,
    wheel_profile: str = "big_204",
    *,
    mu: float = 0.84,
    lag_s: float = 0.025,
    torque_scale: float = 1.0,
    dt: float = 0.002,
    seed: int = 42,
    visuals: bool = False,
    frame_cb: Any = None,
) -> dict:
    """Run one strictly causal 3D MuJoCo transition episode and measure impact kinematics & forces."""
    import mujoco
    from scipy.spatial.transform import Rotation

    wspec = BIG_WHEEL_SPECS[wheel_profile]
    is_mode1 = scenario.startswith("m1_")
    naive_cutoff = "naive_cutoff" in scenario
    v_free = FREE_SPEED_RPS * wspec.radius_m

    if is_mode1:
        eq_rad = big_wheel_mode1_eq_pitch_rad(wheel_profile)
        land_rad = 0.0
        grav_ff = 0.42
        model = build_mode1_mj_model(wheel_profile, mu=mu, dt=dt, visuals=visuals)
        contact_geom_id = int(model.geom("caster_contact").id)
    else:
        eq_rad = big_wheel_eq_pitch_rad()
        land_rad = math.radians(wspec.skid_rest_pitch_deg)
        grav_ff = 0.45
        ep_m2 = LocoEpisode(name="m2", split="tr", wheel_profile=wheel_profile, kind="bw_heavy_shove", mu=mu, dt=dt)
        model, _ = build_loco_mj_model(ep_m2, visuals=visuals)
        contact_geom_id = int(model.geom("tpu_nose_skid").id)

    data = mujoco.MjData(model)
    mujoco.mj_resetData(model, data)

    base_qpos = int(model.joint("floating_base").qposadr[0])
    base_dof = int(model.joint("floating_base").dofadr[0])
    l_qpos = int(model.joint("left_hinge").qposadr[0])
    r_qpos = int(model.joint("right_hinge").qposadr[0])
    l_dof = int(model.joint("left_hinge").dofadr[0])
    r_dof = int(model.joint("right_hinge").dofadr[0])
    chassis_id = int(model.body("chassis").id)

    starts_balanced = scenario in ("m1_naive_cutoff_drop", "m1_soft_land_to_drive", "m2_naive_cutoff_drop", "m2_soft_park_and_rise")
    init_pitch = eq_rad if starts_balanced else 0.0
    init_state = TRANS_BALANCING if starts_balanced else TRANS_CASTER_DRIVE

    quat_wxyz = Rotation.from_euler("y", -init_pitch).as_quat(scalar_first=True)
    data.qpos[base_qpos : base_qpos + 3] = (0.0, 0.0, wspec.radius_m + 0.0004)
    data.qpos[base_qpos + 3 : base_qpos + 7] = quat_wxyz
    mujoco.mj_forward(model, data)

    dur_map = {
        "m1_naive_cutoff_drop": 7.5,
        "m1_soft_land_to_drive": 8.0,
        "m1_drive_to_balance": 8.5,
        "m1_full_roundtrip": 13.0,
        "m2_naive_cutoff_drop": 5.5,
        "m2_soft_park_and_rise": 10.5,
    }
    dur_s = dur_map[scenario]

    rng = np.random.default_rng(seed + 701)
    tracker = WheelieStateTracker(
        track_m=wspec.track_m,
        pitch_offset_rad=eq_rad,
        v_scale=WHEELIE_BIG_WHEEL_V_SCALE,
        pitch_scale=WHEELIE_BIG_WHEEL_PITCH_SCALE,
    )
    rot0 = data.xmat[chassis_id].reshape(3, 3)
    g0 = rot0.T @ np.array((0.0, 0.0, 9.80665), dtype=np.float64)
    tracker.pitch_est = math.atan2(float(g0[0]), float(g0[2]))

    ctrl = BigWheelTransitionController(
        eq_pitch_rad=eq_rad,
        land_pitch_rad=land_rad,
        v_free_mps=v_free,
        grav_ff=grav_ff,
        initial_state=init_state,
    )

    last_enc_l = round(math.degrees(float(data.qpos[l_qpos])))
    last_enc_r = round(math.degrees(float(data.qpos[r_qpos])))
    n_steps = int(round(dur_s / dt))
    imu_every = max(1, int(round(0.005 / dt)))
    ctrl_every = max(1, int(round(0.020 / dt)))
    render_every = max(1, int(round(0.040 / dt)))
    lag_alpha = 1.0 - math.exp(-dt / max(0.005, lag_s))

    u_l_cmd = u_r_cmd = 0.0
    u_l_filt = u_r_filt = 0.0
    sf_x, sf_y, sf_z = float(g0[0]), float(g0[1]), float(g0[2])
    prate_s = gz_world = 0.0
    az_ema = sf_z
    hf_vib = 0.0

    # Detailed impact & transition telemetry
    in_landing_window = False
    touchdown_recorded = False
    touchdown_t: float | None = None
    touchdown_pitch_rate_rps = 0.0
    touchdown_vz_mps = 0.0
    peak_contact_force_n = 0.0
    peak_imu_impact_g = 0.0
    real_bounces = 0
    airborne_s = 0.0
    prev_in_contact = not starts_balanced
    popup_succeeded = False
    re_rise_succeeded = False
    max_pitch_deg = math.degrees(init_pitch)
    fallen = False
    alive_steps = 0
    cforce = np.zeros(6, dtype=np.float64)

    for step in range(n_steps):
        t_s = step * dt

        if step % imu_every == 0:
            rot_b = data.xmat[chassis_id].reshape(3, 3)
            g_raw = data.qvel[base_dof + 3 : base_dof + 6]
            lin_sf = rot_b.T @ (data.qacc[base_dof : base_dof + 3] - np.array((0.0, 0.0, -9.80665)))
            n6 = rng.standard_normal(6)
            sf_x = float(lin_sf[0]) + 0.025 * float(n6[0])
            sf_y = float(lin_sf[1]) + 0.025 * float(n6[1])
            sf_z = float(lin_sf[2]) + 0.030 * float(n6[2])
            gx_s = float(g_raw[0]) + 0.006 * float(n6[3])
            prate_s = float(-g_raw[1]) + 0.008 * float(n6[4])
            gz_raw_s = float(g_raw[2]) + 0.006 * float(n6[5])
            gz_world = wheelie_world_yaw_rate(gx_s, gz_raw_s, tracker.pitch_est)
            hf_vib = 0.80 * hf_vib + 0.20 * abs(sf_z - az_ema)
            az_ema = 0.70 * az_ema + 0.30 * sf_z

            imu_dt = imu_every * dt
            tracker.pitch_est = _clamp(tracker.pitch_est + prate_s * imu_dt, -1.55, 1.85)
            tracker.yaw_est = _wrap(tracker.yaw_est + gz_world * imu_dt)
            a_w = _clamp(tracker.traction.a_wheel_ema, -5.0, 5.0)
            cp, sp_v = math.cos(tracker.pitch_est), math.sin(tracker.pitch_est)
            g_x_est = sf_x - a_w * cp
            g_z_est = sf_z + a_w * sp_v
            g_norm = math.hypot(g_x_est, g_z_est)
            if g_norm > 4.0:
                p_acc = math.atan2(g_x_est, g_z_est)
                dyn_err = abs(g_norm - 9.80665)
                alpha_acc = 0.022 if dyn_err < 1.5 else 0.004
                tracker.pitch_est = _clamp((1.0 - alpha_acc) * tracker.pitch_est + alpha_acc * p_acc, -1.55, 1.85)

            if in_landing_window and touchdown_t is not None and (t_s - touchdown_t) < 0.08:
                peak_imu_impact_g = max(peak_imu_impact_g, math.hypot(sf_x, sf_y, sf_z) / 9.80665)

        if step % ctrl_every == 0:
            enc_l = round(math.degrees(float(data.qpos[l_qpos])))
            enc_r = round(math.degrees(float(data.qpos[r_qpos])))
            v_l = (math.radians(enc_l - last_enc_l) / 0.020) * wspec.radius_m
            v_r = (math.radians(enc_r - last_enc_r) / 0.020) * wspec.radius_m
            last_enc_l, last_enc_r = enc_l, enc_r
            v_wheel = 0.5 * (v_l + v_r)

            prev_st = ctrl.state
            v_cmd, w_cmd = _transition_schedule(scenario, t_s, ctrl, tracker.pitch_est, tracker.yaw_est)
            if ctrl.state == TRANS_SOFT_LAND:
                in_landing_window = True

            u_l_cmd, u_r_cmd, _, _ = ctrl.step(
                v_cmd=v_cmd, w_cmd=w_cmd, v_wheel=v_wheel, v_lpf=tracker.v_wheel_lpf,
                pitch_est=tracker.pitch_est, pitch_rate=prate_s, w_yaw_world=gz_world,
                tracker=tracker, v_l=v_l, v_r=v_r, sf_x=sf_x, sf_y=sf_y, hf_vib=hf_vib,
                dt=0.020, naive_cutoff=naive_cutoff,
            )
            if prev_st == TRANS_POPUP and ctrl.state == TRANS_BALANCING:
                if scenario == "m2_soft_park_and_rise":
                    re_rise_succeeded = True
                else:
                    popup_succeeded = True

        # DC motor plant
        u_l_filt += lag_alpha * (u_l_cmd - u_l_filt)
        u_r_filt += lag_alpha * (u_r_cmd - u_r_filt)
        wl_now = float(data.qvel[l_dof])
        wr_now = float(data.qvel[r_dof])
        tq_l = STALL_TORQUE_NM * torque_scale * (u_l_filt - wl_now / FREE_SPEED_RPS)
        tq_r = STALL_TORQUE_NM * torque_scale * (u_r_filt - wr_now / FREE_SPEED_RPS)
        lim_l = BRAKE_TORQUE_NM if tq_l * wl_now < 0.0 else STALL_TORQUE_NM
        lim_r = BRAKE_TORQUE_NM if tq_r * wr_now < 0.0 else STALL_TORQUE_NM
        data.ctrl[0] = _clamp(tq_l, -lim_l * torque_scale, lim_l * torque_scale)
        data.ctrl[1] = _clamp(tq_r, -lim_r * torque_scale, lim_r * torque_scale)
        mujoco.mj_step(model, data)

        if frame_cb is not None and step % render_every == 0:
            frame_cb(model, data, t_s, chassis_id, ctrl.state)

        # Contact force & touchdown kinematics inspection (never fed to controller!)
        in_con = False
        step_force = 0.0
        for ci in range(data.ncon):
            con = data.contact[ci]
            if int(con.geom1) == contact_geom_id or int(con.geom2) == contact_geom_id:
                in_con = True
                mujoco.mj_contactForce(model, data, ci, cforce)
                step_force += abs(float(cforce[0]))

        if in_landing_window:
            if in_con and not prev_in_contact:
                if not touchdown_recorded:
                    touchdown_recorded = True
                    touchdown_t = t_s
                    true_prate = abs(float(-data.qvel[base_dof + 4]))
                    touchdown_pitch_rate_rps = true_prate
                    lever_m = 0.06014 if is_mode1 else 0.1185
                    touchdown_vz_mps = true_prate * lever_m
                elif touchdown_t is not None and (t_s - touchdown_t) < 0.45 and airborne_s >= 0.015:
                    real_bounces += 1
            if not in_con:
                airborne_s += dt
            else:
                airborne_s = 0.0
            if touchdown_recorded and touchdown_t is not None and (t_s - touchdown_t) < 0.06:
                peak_contact_force_n = max(peak_contact_force_n, step_force)
        prev_in_contact = in_con

        r_now, p_now, _ = _attitude_from_rot(data.xmat[chassis_id].reshape(3, 3))
        max_pitch_deg = max(max_pitch_deg, math.degrees(p_now))
        if p_now > math.radians(118.0) or abs(r_now) > math.radians(38.0):
            fallen = True
            break
        alive_steps += 1

    surv_pct = 100.0 * alive_steps / max(1, n_steps)
    final_x = float(data.xpos[chassis_id, 0])
    return {
        "scenario": scenario,
        "wheel_profile": wheel_profile,
        "surv_pct": round(surv_pct, 1),
        "survived_full": bool(not fallen and alive_steps == n_steps),
        "final_state": int(ctrl.state),
        "final_x_m": round(final_x, 3),
        "max_pitch_deg": round(max_pitch_deg, 1),
        "popup_ok": bool(popup_succeeded) if scenario in ("m1_drive_to_balance", "m1_full_roundtrip") else None,
        "re_rise_ok": bool(re_rise_succeeded) if scenario == "m2_soft_park_and_rise" else None,
        "touchdown_recorded": bool(touchdown_recorded),
        "touchdown_t_s": round(touchdown_t, 3) if touchdown_t is not None else None,
        "touchdown_pitch_rate_rps": round(touchdown_pitch_rate_rps, 3),
        "touchdown_vz_mps": round(touchdown_vz_mps, 4),
        "peak_contact_force_n": round(peak_contact_force_n, 2),
        "peak_imu_impact_g": round(peak_imu_impact_g, 2),
        "bounces": int(real_bounces),
    }


# ---------------------------------------------------------------------------
# Zero-Shot Real Gazebo Harmonic/DART Runner
# ---------------------------------------------------------------------------

def _run_gz_transition_in_container(scenario: str, wheel_profile: str, work_dir: Path) -> dict:
    """Inside-container real Gazebo Harmonic/DART closed-loop transition episode."""
    import threading
    from gz.msgs10 import double_pb2, imu_pb2, model_pb2, pose_v_pb2
    from gz.transport13 import Node

    wspec = BIG_WHEEL_SPECS[wheel_profile]
    is_mode1 = scenario.startswith("m1_")
    naive_cutoff = "naive_cutoff" in scenario
    v_free = FREE_SPEED_RPS * wspec.radius_m
    starts_balanced = scenario in ("m1_naive_cutoff_drop", "m1_soft_land_to_drive", "m2_naive_cutoff_drop", "m2_soft_park_and_rise")
    eq_rad = big_wheel_mode1_eq_pitch_rad(wheel_profile) if is_mode1 else big_wheel_eq_pitch_rad()
    land_rad = 0.0 if is_mode1 else math.radians(wspec.skid_rest_pitch_deg)
    grav_ff = 0.42 if is_mode1 else 0.45
    init_pitch = eq_rad if starts_balanced else 0.0
    init_state = TRANS_BALANCING if starts_balanced else TRANS_CASTER_DRIVE

    dur_map = {
        "m1_naive_cutoff_drop": 7.5,
        "m1_soft_land_to_drive": 8.0,
        "m1_drive_to_balance": 8.5,
        "m1_full_roundtrip": 13.0,
        "m2_naive_cutoff_drop": 5.5,
        "m2_soft_park_and_rise": 10.5,
    }
    dur_s = dur_map[scenario]
    sdf_path = work_dir / f"trans_{wheel_profile}_{scenario}.sdf"
    if is_mode1:
        build_mode1_gazebo_sdf(sdf_path, wheel_profile=wheel_profile, init_pitch_rad=init_pitch, mu=0.84)
    else:
        ep_m2 = LocoEpisode(name="m2", split="gz", wheel_profile=wheel_profile, kind="bw_heavy_shove", mu=0.84)
        build_loco_gazebo_sdf(ep_m2, sdf_path)

    gz_proc = subprocess.Popen(["gz", "sim", "-s", "-r", str(sdf_path)], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    node = Node()
    pub_l = node.advertise("/openmbot/left/cmd_duty", double_pb2.Double)
    pub_r = node.advertise("/openmbot/right/cmd_duty", double_pb2.Double)

    lock = threading.Lock()
    state: dict[str, Any] = {"clock": 0.0, "imu_buf": [], "joints": None, "robot_pose": None}

    def _stamp(msg) -> float:
        s = msg.header.stamp
        return float(s.sec) + float(s.nsec) * 1e-9

    def on_pose(msg):
        t = _stamp(msg)
        for p in msg.pose:
            if p.name == "openmbot":
                with lock:
                    state["robot_pose"] = (
                        p.position.x, p.position.y, p.position.z,
                        p.orientation.w, p.orientation.x, p.orientation.y, p.orientation.z,
                    )
                    state["clock"] = t

    def on_imu(msg):
        t = _stamp(msg)
        la, av = msg.linear_acceleration, msg.angular_velocity
        with lock:
            state["imu_buf"].append((t, la.x, la.y, la.z, av.x, av.y, av.z))
            if t > state["clock"]:
                state["clock"] = t

    def on_joints(msg):
        t = _stamp(msg)
        jm = {j.name.rsplit("::", 1)[-1]: (j.axis1.position, j.axis1.velocity) for j in msg.joint}
        if "left_wheel_joint" in jm and "right_wheel_joint" in jm:
            with lock:
                state["joints"] = (t, jm["left_wheel_joint"][0], jm["right_wheel_joint"][0])

    node.subscribe(pose_v_pb2.Pose_V, "/world/bench/pose/info", on_pose)
    node.subscribe(imu_pb2.IMU, "/openmbot/imu", on_imu)
    node.subscribe(model_pb2.Model, "/openmbot/joints", on_joints)

    try:
        deadline = time.monotonic() + 30.0
        while True:
            with lock:
                ready = state["clock"] > 0.0 and state["robot_pose"] is not None and state["joints"] is not None and len(state["imu_buf"]) > 0
            if ready:
                break
            if time.monotonic() > deadline or gz_proc.poll() is not None:
                raise RuntimeError(f"Gazebo failed to start for {wheel_profile}/{scenario}")
            time.sleep(0.01)

        with lock:
            t_start = state["clock"]
            imu0 = state["imu_buf"][-1]
            j0 = state["joints"]
            r0 = state["robot_pose"]
            state["imu_buf"].clear()

        tracker = WheelieStateTracker(
            track_m=wspec.track_m,
            pitch_offset_rad=eq_rad,
            v_scale=WHEELIE_BIG_WHEEL_V_SCALE,
            pitch_scale=WHEELIE_BIG_WHEEL_PITCH_SCALE,
        )
        tracker.pitch_est = math.atan2(imu0[1], imu0[3])
        ctrl = BigWheelTransitionController(
            eq_pitch_rad=eq_rad, land_pitch_rad=land_rad, v_free_mps=v_free, grav_ff=grav_ff, initial_state=init_state,
        )
        last_imu_t = imu0[0]
        last_l = round(math.degrees(j0[1]))
        last_r = round(math.degrees(j0[2]))
        sf_x, sf_y, sf_z = imu0[1], imu0[2], imu0[3]
        prate_s = -imu0[5]
        gz_world = wheelie_world_yaw_rate(imu0[4], imu0[6], tracker.pitch_est)
        az_ema = sf_z
        hf_vib = 0.0

        next_ctrl = t_start
        fallen = False
        surv_s = 0.0
        in_landing = False
        touchdown_recorded = False
        touchdown_t: float | None = None
        touchdown_prate = 0.0
        peak_impact_g = 0.0
        popup_ok = False
        re_rise_ok = False
        prev_x = r0[0]
        wall_end = time.monotonic() + dur_s * 6.0 + 35.0

        while True:
            if time.monotonic() > wall_end:
                raise TimeoutError(f"Gazebo transition timed out: {wheel_profile}/{scenario}")
            with lock:
                now = state["clock"]
                imu_batch = list(state["imu_buf"])
                state["imu_buf"].clear()
                j_now = state["joints"]
                r_pose = state["robot_pose"]

            for ti, ax, ay, az, gx, gy, gz in imu_batch:
                dt_i = _clamp(ti - last_imu_t, 0.001, 0.05)
                last_imu_t = ti
                sf_x, sf_y, sf_z = ax, ay, az
                prate_s = -gy
                gz_world = wheelie_world_yaw_rate(gx, gz, tracker.pitch_est)
                hf_vib = 0.80 * hf_vib + 0.20 * abs(sf_z - az_ema)
                az_ema = 0.70 * az_ema + 0.30 * sf_z
                tracker.pitch_est = _clamp(tracker.pitch_est + prate_s * dt_i, -1.55, 1.85)
                tracker.yaw_est = _wrap(tracker.yaw_est + gz_world * dt_i)
                a_w = _clamp(tracker.traction.a_wheel_ema, -5.0, 5.0)
                cp, sp_v = math.cos(tracker.pitch_est), math.sin(tracker.pitch_est)
                g_x_est = sf_x - a_w * cp
                g_z_est = sf_z + a_w * sp_v
                g_norm = math.hypot(g_x_est, g_z_est)
                if g_norm > 4.0:
                    p_acc = math.atan2(g_x_est, g_z_est)
                    dyn_err = abs(g_norm - 9.80665)
                    alpha_acc = 0.022 if dyn_err < 1.5 else 0.004
                    tracker.pitch_est = _clamp((1.0 - alpha_acc) * tracker.pitch_est + alpha_acc * p_acc, -1.55, 1.85)
                if in_landing and touchdown_t is not None and (ti - t_start - touchdown_t) < 0.35:
                    peak_impact_g = max(peak_impact_g, math.hypot(sf_x, sf_y, sf_z) / 9.80665)

            t_rel = now - t_start
            if now >= next_ctrl and j_now is not None and r_pose is not None:
                next_ctrl = now + 0.020
                enc_l = round(math.degrees(j_now[1]))
                enc_r = round(math.degrees(j_now[2]))
                v_l = (math.radians(enc_l - last_l) / 0.020) * wspec.radius_m
                v_r = (math.radians(enc_r - last_r) / 0.020) * wspec.radius_m
                last_l, last_r = enc_l, enc_r
                v_wheel = 0.5 * (v_l + v_r)

                prev_st = ctrl.state
                v_cmd, w_cmd = _transition_schedule(scenario, t_rel, ctrl, tracker.pitch_est, tracker.yaw_est)
                if ctrl.state == TRANS_SOFT_LAND:
                    in_landing = True
                u_l, u_r, _, _ = ctrl.step(
                    v_cmd=v_cmd, w_cmd=w_cmd, v_wheel=v_wheel, v_lpf=tracker.v_wheel_lpf,
                    pitch_est=tracker.pitch_est, pitch_rate=prate_s, w_yaw_world=gz_world,
                    tracker=tracker, v_l=v_l, v_r=v_r, sf_x=sf_x, sf_y=sf_y, hf_vib=hf_vib,
                    dt=0.020, naive_cutoff=naive_cutoff,
                )
                if prev_st == TRANS_POPUP and ctrl.state == TRANS_BALANCING:
                    if scenario == "m2_soft_park_and_rise":
                        re_rise_ok = True
                    else:
                        popup_ok = True
                pub_l.publish(double_pb2.Double(data=u_l))
                pub_r.publish(double_pb2.Double(data=u_r))

                true_r, true_p, _ = _attitude_from_quat_wxyz(r_pose[3:])
                prev_x = r_pose[0]
                if in_landing and not touchdown_recorded and true_p <= land_rad + 0.04:
                    touchdown_recorded = True
                    touchdown_t = t_rel
                    touchdown_prate = abs(prate_s)
                surv_s = t_rel
                if true_p > math.radians(118.0) or abs(true_r) > math.radians(38.0):
                    fallen = True
                    break
            if t_rel >= dur_s:
                surv_s = dur_s
                break
            time.sleep(0.002)

        lever = 0.06014 if is_mode1 else 0.1185
        return {
            "scenario": scenario,
            "wheel_profile": wheel_profile,
            "surv_pct": round(100.0 * surv_s / dur_s, 1),
            "survived_full": bool(not fallen and surv_s >= dur_s - 0.1),
            "final_state": int(ctrl.state),
            "final_x_m": round(prev_x, 3),
            "popup_ok": bool(popup_ok) if scenario in ("m1_drive_to_balance", "m1_full_roundtrip") else None,
            "re_rise_ok": bool(re_rise_ok) if scenario == "m2_soft_park_and_rise" else None,
            "touchdown_recorded": bool(touchdown_recorded),
            "touchdown_pitch_rate_rps": round(touchdown_prate, 3),
            "touchdown_vz_mps": round(touchdown_prate * lever, 4),
            "peak_imu_impact_g": round(peak_impact_g, 2),
        }
    finally:
        gz_proc.terminate()
        try:
            gz_proc.wait(timeout=5.0)
        except subprocess.TimeoutExpired:
            gz_proc.kill()


def run_gazebo_transition_batch(tag: str, wheel_profile: str, scenarios: list[str], work_dir: Path) -> list[dict]:
    bdir = work_dir / tag
    bdir.mkdir(parents=True, exist_ok=True)
    in_j, out_j = bdir / "in.json", bdir / "out.json"
    out_j.unlink(missing_ok=True)
    in_j.write_text(json.dumps({"wheel_profile": wheel_profile, "scenarios": scenarios}))
    cname = f"openmbot-tr-{tag}-{os.getpid()}-{int(time.time() * 100) % 100000}"
    cmd = [
        "podman", "run", "--rm", "--name", cname,
        "--security-opt", "label=disable",
        "-e", f"GZ_PARTITION={cname}",
        "-e", "PYTHONPATH=/work",
        "-v", f"{REPO_ROOT}:/work:ro",
        "-v", f"{bdir}:/run_io",
        "-w", "/work",
        DEFAULT_IMAGE,
        "bash", "-c",
        (
            "source /opt/ros/jazzy/setup.bash && "
            "python3 -m sim.gazebo.big_wheel_transitions "
            "--in-container /run_io/in.json --in-container-out /run_io/out.json"
        ),
    ]
    proc = subprocess.run(cmd, capture_output=True, text=True, timeout=480)
    if proc.returncode != 0 or not out_j.exists():
        raise RuntimeError(f"Gazebo transition batch failed ({tag}): rc={proc.returncode}\n{proc.stderr[-800:]}")
    return json.loads(out_j.read_text(encoding="utf-8"))["rows"]


# ---------------------------------------------------------------------------
# Visual Showcase Video & 2x2 Keyframes Renderer
# ---------------------------------------------------------------------------

def render_transition_showcase(out_dir: Path, wheel_profile: str = "big_204") -> dict[str, str]:
    """Render MP4 clips + 2x2 keyframes grid of bi-directional smooth transitions."""
    import mujoco
    from PIL import Image, ImageDraw

    out_dir.mkdir(parents=True, exist_ok=True)
    clips = [
        ("m1_full_roundtrip", "Mode 1 Full Round-Trip: 3W -> Pop-Up -> 2W -> Soft Land -> 3W"),
        ("m1_soft_land_to_drive", "Mode 1 Soft Touchdown -> Seamless 3-Wheel Drive"),
        ("m1_drive_to_balance", "Mode 1 Rolling 3-Wheel Drive -> Smooth Pop-Up to 2-Wheel"),
        ("m2_soft_park_and_rise", "Mode 2 Soft Park on TPU Nose-Skid -> Self-Standup"),
    ]
    state_labels = {
        TRANS_CASTER_DRIVE: "3W CASTER DRIVE",
        TRANS_POPUP: "POP-UP -> 2W",
        TRANS_BALANCING: "2W BALANCING",
        TRANS_SOFT_LAND: "SOFT LANDING (FLARE)",
    }
    width, height = 640, 400
    saved: dict[str, str] = {}
    tiles: list[Image.Image] = []

    for sc, title in clips:
        mp4_path = out_dir / f"transition_{sc}.mp4"
        frames: list[np.ndarray] = []
        is_m1 = sc.startswith("m1_")
        if is_m1:
            model = build_mode1_mj_model(wheel_profile, mu=0.84, dt=0.002, visuals=True)
        else:
            ep_m2 = LocoEpisode(name="m2v", split="render", wheel_profile=wheel_profile, kind="bw_heavy_shove", mu=0.84, dt=0.002)
            model, _ = build_loco_mj_model(ep_m2, visuals=True)
        model.vis.global_.offwidth = width
        model.vis.global_.offheight = height
        cam = mujoco.MjvCamera()
        cam.type = mujoco.mjtCamera.mjCAMERA_FREE
        cam.distance = 0.72
        cam.azimuth = 128.0
        cam.elevation = -18.0
        renderer = mujoco.Renderer(model, height=height, width=width)
        try:
            def _on_frame(_m, d, t_s, cid, st_id):
                pos = d.xpos[cid]
                cam.lookat[:] = (float(pos[0]) + 0.04, float(pos[1]), max(0.10, float(pos[2])))
                renderer.update_scene(d, camera=cam)
                im = Image.fromarray(renderer.render().copy())
                draw = ImageDraw.Draw(im)
                draw.rectangle([(0, 0), (width, 28)], fill=(14, 20, 28))
                draw.text((10, 7), f"{title[:44]}  |  t={t_s:4.1f}s  [{state_labels.get(st_id, '')}]", fill=(240, 248, 255))
                frames.append(np.asarray(im))

            res = run_transition_mujoco(sc, wheel_profile, visuals=True, frame_cb=_on_frame)
        finally:
            renderer.close()

        with subprocess.Popen(
            [
                "ffmpeg", "-loglevel", "error", "-y",
                "-f", "rawvideo", "-pix_fmt", "rgb24", "-s", f"{width}x{height}", "-r", "25",
                "-i", "-", "-an", "-c:v", "libx264", "-preset", "fast", "-crf", "20",
                "-pix_fmt", "yuv420p", "-movflags", "+faststart", str(mp4_path),
            ],
            stdin=subprocess.PIPE,
        ) as ff:
            assert ff.stdin is not None
            for fr in frames:
                ff.stdin.write(fr.tobytes())
            ff.stdin.close()
            ff.wait(timeout=60)
        saved[sc] = str(mp4_path)

        if frames:
            pick = int(len(frames) * (0.62 if sc == "m1_full_roundtrip" else 0.42))
            im = Image.fromarray(frames[min(pick, len(frames) - 1)])
            draw = ImageDraw.Draw(im)
            draw.rectangle([(0, height - 26), (width, height)], fill=(14, 20, 28))
            footer = f"surv={res['surv_pct']:.0f}%  td_rate={res['touchdown_pitch_rate_rps']:.2f}rad/s  F_pk={res['peak_contact_force_n']:.1f}N  bounces={res['bounces']}"
            draw.text((10, height - 20), footer, fill=(150, 245, 195))
            tiles.append(im)

    if len(tiles) == 4:
        grid = Image.new("RGB", (width * 2, height * 2), (12, 16, 22))
        for idx, tile in enumerate(tiles):
            grid.paste(tile, ((idx % 2) * width, (idx // 2) * height))
        gp = out_dir / "big_wheel_transitions_keyframes.png"
        grid.save(gp)
        saved["keyframes"] = str(gp)
    return saved


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--skip-gazebo", action="store_true")
    ap.add_argument("--render-dir", type=Path, default=None)
    ap.add_argument("--out", type=Path, default=Path("/tmp/big_wheel_transitions.json"))
    ap.add_argument("--in-container", type=Path, default=None)
    ap.add_argument("--in-container-out", type=Path, default=None)
    args = ap.parse_args()

    if args.in_container is not None:
        cfg = json.loads(args.in_container.read_text(encoding="utf-8"))
        wdir = args.in_container.parent / "sdfs"
        wdir.mkdir(parents=True, exist_ok=True)
        rows = [_run_gz_transition_in_container(sc, cfg["wheel_profile"], wdir) for sc in cfg["scenarios"]]
        assert args.in_container_out is not None
        args.in_container_out.write_text(json.dumps({"rows": rows}, indent=2))
        return 0

    print("=== 1. MuJoCo Bi-Directional Transition Benchmark (204 mm & 220 mm) ===", flush=True)
    mj_rows = []
    for wp in ("big_204", "big_220"):
        for sc in SCENARIOS:
            r = run_transition_mujoco(sc, wp)
            mj_rows.append(r)
            print(
                f"  [MJ] {wp} {sc:23s}: surv={r['surv_pct']:5.1f}% td_rate={r['touchdown_pitch_rate_rps']:5.2f}rad/s "
                f"vz={r['touchdown_vz_mps']:5.3f}m/s F_pk={r['peak_contact_force_n']:6.2f}N "
                f"imu_g={r['peak_imu_impact_g']:4.2f}g bounces={r['bounces']} pop={r['popup_ok']} x={r['final_x_m']:4.2f}m",
                flush=True,
            )

    gz_rows: list[dict] = []
    if not args.skip_gazebo:
        print("\n=== 2. Zero-Shot Real Gazebo Harmonic/DART Validation ===", flush=True)
        gz_work = args.out.parent / "gz_trans_work"
        gz_work.mkdir(parents=True, exist_ok=True)
        jobs = [
            ("204_a", "big_204", list(SCENARIOS[:3])),
            ("204_b", "big_204", list(SCENARIOS[3:])),
            ("220_a", "big_220", list(SCENARIOS[:3])),
            ("220_b", "big_220", list(SCENARIOS[3:])),
        ]
        with ThreadPoolExecutor(max_workers=4) as tp:
            futs = [tp.submit(run_gazebo_transition_batch, t, wp, scs, gz_work) for t, wp, scs in jobs]
            for f in as_completed(futs):
                gz_rows.extend(f.result())
        gz_rows.sort(key=lambda r: (r["wheel_profile"], SCENARIOS.index(r["scenario"])))
        for r in gz_rows:
            print(
                f"  [GZ] {r['wheel_profile']} {r['scenario']:23s}: surv={r['surv_pct']:5.1f}% "
                f"td_rate={r['touchdown_pitch_rate_rps']:5.2f}rad/s vz={r['touchdown_vz_mps']:5.3f}m/s "
                f"imu_g={r['peak_imu_impact_g']:4.2f}g pop={r['popup_ok']} x={r['final_x_m']:4.2f}m",
                flush=True,
            )

    renders = render_transition_showcase(args.render_dir) if args.render_dir is not None else {}
    report = {"mujoco": mj_rows, "gazebo": gz_rows, "renders": renders}
    args.out.parent.mkdir(parents=True, exist_ok=True)
    args.out.write_text(json.dumps(report, indent=2))
    print(f"\nSaved -> {args.out}", flush=True)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
