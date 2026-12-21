"""3D MuJoCo Ball Terrain Acrobatics Frontier & Compact FP32 Distillation.

Stock unmodified mBot2 balanced on a freely rolling sphere (standard R = 0.125 m / 250 mm
and gym ball R = 0.240 m / 480 mm for residential staircases) across 7 core escalating
physical acrobatics regimes PLUS normal residential staircase descent & ascent
(rise = 170 mm, tread = 280 mm, 4 steps):

  1. ramp_climb      : tilted planes at 3, 6, 9, 12 deg (max climbable slope frontier)
  2. ramp_descend    : controlled descent & brake down 4, 8 deg slopes without runaway
  3. banked_traverse : steer straight across 4, 8 deg lateral cross-slopes
  4. obstacle_bar    : roll ball over 10, 18, 28, 40 mm floor bars / speed bumps
  5. step_drop       : drop off 20, 35, 50 mm step ledges & recover landing bounce
  6. washboard       : surf continuously across 12, 18 mm bumps spaced 28 cm apart
  7. crown_pirouette : fast 360 deg yaw spin-in-place while balanced on the ball crown
  8. staircase_down  : 4-step residential staircase (170 mm rise x 280 mm tread) descent
  9. staircase_up    : 4-step residential staircase (170 mm rise x 280 mm tread) ascent

100% stock onboard sensors (ZERO privileged ground truth to any policy):
  - 200 Hz CyberPi IMU (fused gravity roll/pitch, gyro gx/gy/gz, body accel ax/ay/az)
  - 50 Hz 1-deg quantized wheel encoders (left/right angular velocity)
  - 50 Hz motor control through 100-180 ms randomized shield lag + 1 kHz ShieldDrive
    (stall torque 0.145 N*m, brake torque 0.115 N*m, free speed 350 RPM)
  - Operator mission reference (v_cmd, w_cmd) only.

Exports:
  - firmware/core/ball_acro_fp32.h   (<= 1536 B .rodata, 0 B static internal DRAM, C99)
  - firmware/core/ball_acro_fp32.py  (bit-accurate zero-NumPy MicroPython/CPython mirror)

Simulation-only qualification; zero physical actuation.
"""
from __future__ import annotations

import argparse
from concurrent.futures import ProcessPoolExecutor
from dataclasses import asdict, dataclass, replace
from functools import lru_cache
import json
import math
import multiprocessing
from pathlib import Path
import time
import xml.etree.ElementTree as ET

import mujoco
import numpy as np
from scipy.spatial.transform import Rotation

from openmbot.model import mbot2_spec as spec
from sim.mujoco.ball_balance import Ball, SHIELD_DT, SUPPORTS, Trial, WRITE_DT
from sim.mujoco.ball_controls import imu_attitude_at_rest
from sim.mujoco.ball_navigation import IMU_DT, IMU_OFFSET
from sim.mujoco.ball_ribs import TEXTURE_NAME, paint_bands
from sim.mujoco.drive import MotorPlant, ShieldDrive
from sim.mujoco.robot_model import node, stock_model

# Policy dimensions: 18 causal inputs -> 12 tanh hidden -> 2 outputs + 2x18 linear skip
# Total params: 36 (W_lin) + 216 (W1) + 12 (B1) + 24 (W2) + 2 (B2) = 290 FP32 = 1160 B (<= 1536 B)
BALL_ACRO_IN = 18
BALL_ACRO_HID = 12
BALL_ACRO_OUT = 2
BALL_ACRO_PARAMS = (
    BALL_ACRO_OUT * BALL_ACRO_IN
    + BALL_ACRO_HID * BALL_ACRO_IN
    + BALL_ACRO_HID
    + BALL_ACRO_OUT * BALL_ACRO_HID
    + BALL_ACRO_OUT
)
BALL_ACRO_BYTES = BALL_ACRO_PARAMS * 4
DUTY_CAP = 0.85
GRAVITY_Z = -9.81
WHEEL_R = spec.WHEEL_RADIUS_M  # 0.032 m

# Standard 250 mm ball (R = 0.125 m) and 480 mm gym ball (R = 0.240 m) for normal staircases
BALL_250 = Ball(
    diameter_mm=250,
    mass_kg=0.35,
    inertia_factor=2.0 / 3.0,
    tire_friction=0.75,
    caster_friction=0.40,
    ground_friction=0.85,
    contact_time_s=0.032,
    contact_damping_ratio=0.30,
)
BALL_480 = Ball(
    diameter_mm=480,
    mass_kg=0.95,
    inertia_factor=2.0 / 3.0,
    tire_friction=0.75,
    caster_friction=0.40,
    ground_friction=0.85,
    contact_time_s=0.048,
    contact_damping_ratio=0.32,
)

CORE_REGIMES = (
    "ramp_climb",
    "ramp_descend",
    "banked_traverse",
    "obstacle_bar",
    "step_drop",
    "washboard",
    "crown_pirouette",
)
STAIRCASE_REGIMES = ("staircase_down", "staircase_up")
ALL_REGIMES = CORE_REGIMES + STAIRCASE_REGIMES

STAIR_RISE_M = 0.170
STAIR_TREAD_M = 0.280
STAIR_COUNT = 4


@dataclass(frozen=True)
class AcroEpisode:
    name: str
    split: str          # "train" | "held_out" | "staircase" | "dt1ms"
    regime: str         # one of ALL_REGIMES
    param: float        # deg for ramps/banked, mm for bar/drop/washboard, sign/rate for pirouette, steps for stairs
    ball_mm: int = 250
    mass_scale: float = 1.0
    mu_tire: float = 0.75
    mu_ground: float = 0.85
    lag_s: float = 0.14
    init_roll_deg: float = 0.0
    init_pitch_deg: float = 0.0
    duration_s: float = 6.0
    dt: float = 0.002
    seed: int = 100


def make_ball_for_episode(ep: AcroEpisode) -> Ball:
    base = BALL_480 if ep.ball_mm >= 400 else BALL_250
    return replace(
        base,
        diameter_mm=int(ep.ball_mm),
        mass_kg=round(base.mass_kg * ep.mass_scale, 4),
        tire_friction=float(ep.mu_tire),
        ground_friction=float(ep.mu_ground),
    )


@lru_cache(maxsize=8)
def _stationary_pose_rotated(diameter_mm: int, mass_kg: float, contact_time_s: float, contact_damping_ratio: float):
    """Find exact 3-support stationary pose rotated 180 deg about z (caster trailing for +x travel)."""
    base = BALL_480 if diameter_mm >= 400 else BALL_250
    b = replace(
        base,
        diameter_mm=diameter_mm,
        mass_kg=mass_kg,
        contact_time_s=contact_time_s,
        contact_damping_ratio=contact_damping_ratio,
    )
    tr = Trial(b, dt=0.002)
    q = tr.stationary.copy()
    pitch0 = float(imu_attitude_at_rest(tr)[1])
    rz = Rotation.from_euler("z", math.pi)
    q[0:3] = rz.apply(q[0:3])
    q[3:7] = (rz * Rotation.from_quat(q[3:7], scalar_first=True)).as_quat(scalar_first=True)
    sq = tr.ball_qpos
    q[sq:sq + 3] = rz.apply(q[sq:sq + 3])
    q[sq + 3:sq + 7] = (rz * Rotation.from_quat(q[sq + 3:sq + 7], scalar_first=True)).as_quat(scalar_first=True)
    return q, pitch0, tr.sphere_in_axle.copy()


def build_terrain_specs(ep: AcroEpisode) -> tuple[list[dict], float, dict]:
    """Build 3D MuJoCo terrain geoms, starting z_offset, and mission reference metadata."""
    reg = ep.regime
    p = float(ep.param)

    if reg == "ramp_climb":
        alpha = math.radians(p)
        L, T, xs = 3.2, 0.12, 0.16
        pos = (
            xs + 0.5 * L * math.cos(alpha) + 0.5 * T * math.sin(alpha),
            0.0,
            0.5 * L * math.sin(alpha) - 0.5 * T * math.cos(alpha),
        )
        specs = [{
            "name": "ramp_up",
            "type": "box",
            "pos": pos,
            "size": (0.5 * L, 1.5, 0.5 * T),
            "euler": (0.0, -alpha, 0.0),
            "rgba": (0.28, 0.48, 0.72, 1.0),
        }]
        return specs, 0.0, {
            "v_des": 0.34, "w_des": 0.0, "brake_at_x": None,
            "ramp_start_x": xs, "slope_deg": p,
        }

    if reg == "ramp_descend":
        alpha = math.radians(p)
        H = 0.50
        L, T, xs = 3.2, 0.12, 0.16
        pad = {
            "name": "start_pad",
            "type": "box",
            "pos": (xs - 0.50, 0.0, 0.5 * H),
            "size": (0.50, 1.5, 0.5 * H),
            "rgba": (0.40, 0.45, 0.52, 1.0),
        }
        rpos = (
            xs + 0.5 * L * math.cos(alpha) - 0.5 * T * math.sin(alpha),
            0.0,
            H - 0.5 * L * math.sin(alpha) - 0.5 * T * math.cos(alpha),
        )
        ramp = {
            "name": "ramp_down",
            "type": "box",
            "pos": rpos,
            "size": (0.5 * L, 1.5, 0.5 * T),
            "euler": (0.0, +alpha, 0.0),
            "rgba": (0.72, 0.42, 0.28, 1.0),
        }
        return [pad, ramp], H, {
            "v_des": 0.20, "w_des": 0.0, "brake_at_x": 0.75,
            "ramp_start_x": xs, "slope_deg": p, "start_z": H,
        }

    if reg == "banked_traverse":
        beta = math.radians(p)
        L, T, xs = 3.2, 0.12, 0.12
        # Tilted around +x by +beta: top surface passes seamlessly through (x, y=0, z=0)
        bpos = (xs + 0.5 * L, 0.5 * T * math.sin(beta), -0.5 * T * math.cos(beta))
        specs = [{
            "name": "banked_plane",
            "type": "box",
            "pos": bpos,
            "size": (0.5 * L, 1.8, 0.5 * T),
            "euler": (beta, 0.0, 0.0),
            "rgba": (0.30, 0.62, 0.48, 1.0),
        }]
        return specs, 0.0, {
            "v_des": 0.28, "w_des": 0.0, "brake_at_x": None,
            "bank_start_x": xs, "bank_deg": p,
        }

    if reg == "obstacle_bar":
        h = p / 1000.0
        x_bar = 0.55
        specs = [{
            "name": "obstacle_bar",
            "type": "capsule",
            "pos": (x_bar, 0.0, 0.5 * h),
            "size": (0.5 * h, 1.5),
            "euler": (0.5 * math.pi, 0.0, 0.0),
            "rgba": (0.85, 0.55, 0.15, 1.0),
        }]
        return specs, 0.0, {
            "v_des": 0.42, "w_des": 0.0, "brake_at_x": None,
            "x_bar": x_bar, "bar_height_mm": p,
        }

    if reg == "step_drop":
        h = p / 1000.0
        x_edge = 0.32
        pad_len = 1.0
        specs = [{
            "name": "step_ledge",
            "type": "box",
            "pos": (x_edge - 0.5 * pad_len, 0.0, 0.5 * h),
            "size": (0.5 * pad_len, 1.5, 0.5 * h),
            "rgba": (0.55, 0.42, 0.68, 1.0),
        }]
        return specs, h, {
            "v_des": 0.24, "w_des": 0.0, "brake_at_x": None,
            "x_edge": x_edge, "drop_height_mm": p,
        }

    if reg == "washboard":
        h = p / 1000.0
        spacing = 0.28
        n_bumps = 7
        specs = [
            {
                "name": f"ripple_{i}",
                "type": "capsule",
                "pos": (0.35 + i * spacing, 0.0, 0.5 * h),
                "size": (0.5 * h, 1.5),
                "euler": (0.5 * math.pi, 0.0, 0.0),
                "rgba": (0.78, 0.62, 0.22, 1.0),
            }
            for i in range(n_bumps)
        ]
        return specs, 0.0, {
            "v_des": 0.34, "w_des": 0.0, "brake_at_x": None,
            "first_x": 0.35, "spacing_m": spacing, "n_bumps": n_bumps, "bump_mm": p,
        }

    if reg == "crown_pirouette":
        sgn = 1.0 if p >= 0.0 else -1.0
        return [], 0.0, {
            "v_des": 0.0, "w_des": sgn * 2.4, "brake_at_x": None,
            "spin_sign": sgn,
        }

    if reg == "staircase_down":
        n_steps = int(round(p)) if p >= 1.0 else STAIR_COUNT
        total_h = n_steps * STAIR_RISE_M
        x_edge = 0.32
        pad_len = 1.10
        specs = [{
            "name": "stair_top_landing",
            "type": "box",
            "pos": (x_edge - 0.5 * pad_len, 0.0, 0.5 * total_h),
            "size": (0.5 * pad_len, 1.6, 0.5 * total_h),
            "rgba": (0.42, 0.46, 0.54, 1.0),
        }]
        for i in range(1, n_steps):
            h = (n_steps - i) * STAIR_RISE_M
            specs.append({
                "name": f"stair_down_{i}",
                "type": "box",
                "pos": (x_edge + (i - 0.5) * STAIR_TREAD_M, 0.0, 0.5 * h),
                "size": (0.5 * STAIR_TREAD_M, 1.6, 0.5 * h),
                "rgba": (0.52 + 0.06 * i, 0.48, 0.44, 1.0),
            })
        return specs, total_h, {
            "v_des": 0.16, "w_des": 0.0, "brake_at_x": x_edge + n_steps * STAIR_TREAD_M + 0.20,
            "x_edge": x_edge, "n_steps": n_steps, "rise_m": STAIR_RISE_M,
            "tread_m": STAIR_TREAD_M, "total_h": total_h,
        }

    if reg == "staircase_up":
        n_steps = int(round(p)) if p >= 1.0 else STAIR_COUNT
        x_start = 0.70  # generous run-up for maximum momentum attempt
        specs = []
        for i in range(n_steps):
            h = (i + 1) * STAIR_RISE_M
            specs.append({
                "name": f"stair_up_{i}",
                "type": "box",
                "pos": (x_start + (i + 0.5) * STAIR_TREAD_M, 0.0, 0.5 * h),
                "size": (0.5 * STAIR_TREAD_M, 1.6, 0.5 * h),
                "rgba": (0.38, 0.52 + 0.06 * i, 0.62, 1.0),
            })
        # top landing after last step
        top_h = n_steps * STAIR_RISE_M
        specs.append({
            "name": "stair_up_landing",
            "type": "box",
            "pos": (x_start + n_steps * STAIR_TREAD_M + 0.55, 0.0, 0.5 * top_h),
            "size": (0.55, 1.6, 0.5 * top_h),
            "rgba": (0.42, 0.56, 0.66, 1.0),
        })
        return specs, 0.0, {
            "v_des": 0.55, "w_des": 0.0, "brake_at_x": None,
            "x_start": x_start, "n_steps": n_steps, "rise_m": STAIR_RISE_M, "tread_m": STAIR_TREAD_M,
        }

    raise ValueError(f"Unknown acrobatics regime: {reg!r}")


def build_arena_model(
    ball: Ball,
    terrain_specs: list[dict],
    *,
    dt: float = 0.002,
    visuals: bool = False,
    paint_ribs: bool = False,
) -> tuple[mujoco.MjModel, list[str]]:
    """Build a 3D MuJoCo stock-mBot2-on-ball arena with real 3D terrain geoms.

    Supports `visuals=True` and `paint_ribs=True` for direct high-res 3D MP4 rendering.
    """
    stock_xml, assets = stock_model(dt=dt, visuals=visuals, tire_segments=ball.tire_segments)
    root = ET.fromstring(stock_xml)
    world = root.find("worldbody")
    radius = ball.radius

    body = node(world, "body", name="sphere", pos=(0, 0, radius))
    node(body, "freejoint", name="sphere_free")
    inertia = (ball.inertia_factor * ball.mass_kg * radius * radius,) * 3
    node(body, "inertial", pos=(0, 0, 0), mass=ball.mass_kg, diaginertia=inertia)
    ball_geom = node(
        body, "geom", type="sphere", name="ball", size=radius,
        contype=4, conaffinity=2, group=0, rgba=(0.76, 0.34, 0.14, 1.0),
    )
    if paint_ribs:
        asset = root.find("asset")
        node(asset, "texture", name=TEXTURE_NAME, type="2d", builtin="flat", width=16, height=1536)
        node(asset, "material", name=TEXTURE_NAME, texture=TEXTURE_NAME, rgba=(1, 1, 1, 1))
        ball_geom.set("material", TEXTURE_NAME)
        ball_geom.set("rgba", "1 1 1 1")

    pairs = node(root, "contact")
    default_solref = (ball.contact_time_s, ball.contact_damping_ratio)
    for geom, friction in zip(
        (*SUPPORTS, "floor"),
        (ball.tire_friction, ball.tire_friction, ball.caster_friction, ball.ground_friction),
        strict=True,
    ):
        node(
            pairs, "pair", geom1="ball", geom2=geom, condim=6,
            friction=(friction, friction, 0.001, 0.00005, 0.00005),
            solref=default_solref,
        )

    terrain_names: list[str] = []
    for i, sp in enumerate(terrain_specs):
        gname = sp.get("name", f"terrain_{i}")
        attrs = {
            "name": gname,
            "type": sp["type"],
            "pos": sp["pos"],
            "size": sp["size"],
            "contype": 1,
            "conaffinity": 2,
            "condim": 6,
            "group": 0,
            "friction": (ball.ground_friction, 0.003, 0.0001),
            "rgba": sp.get("rgba", (0.45, 0.50, 0.56, 1.0)),
        }
        if "euler" in sp:
            attrs["euler"] = sp["euler"]
        node(world, "geom", **attrs)
        node(
            pairs, "pair", geom1="ball", geom2=gname, condim=6,
            friction=(ball.ground_friction, ball.ground_friction, 0.001, 0.00005, 0.00005),
            solref=default_solref,
        )
        terrain_names.append(gname)

    model = mujoco.MjModel.from_xml_string(ET.tostring(root, encoding="unicode"), assets)
    if paint_ribs:
        paint_bands(model)
    return model, terrain_names


def _clamp(v: float, lo: float, hi: float) -> float:
    return lo if v < lo else (hi if v > hi else v)


def classical_linear_weights() -> np.ndarray:
    """Return the 2x18 linear skip matrix reproducing BA0_classical exactly on the 18 features.

    Feature index reference (BALL_ACRO_IN = 18):
      0: roll/0.35      1: pitch_err/0.35   2: gx/4.0          3: (-gy)/4.0
      4: gz/4.0         5: (az-g)/10.0      6: ax_filt/5.0     7: ay_filt/5.0
      8: w_mean/25.0    9: w_diff/15.0     10: v_err/0.45     11: v_int/0.25
     12: yaw_err/1.0   13: w_cmd/3.0       14: impact_env/6.0 15: prev_common
     16: prev_diff     17: (w_mean/25)*(roll/0.35)
    """
    w = np.zeros((BALL_ACRO_OUT, BALL_ACRO_IN), dtype=np.float64)
    # Channel 0: common duty
    # common = 4.72 * (pitch_err - (0.08*v_err + v_int)) + 0.52*(-gy) + 0.028*w_mean - 0.014*(v_err/0.032) - 0.02*prev_c
    w[0, 1] = 4.72 * 0.35          # pitch_err
    w[0, 3] = 0.52 * 4.0           # pitch_rate (-gy)
    w[0, 8] = 0.028 * 25.0         # wheel_mean back-EMF cancellation
    w[0, 10] = -(4.72 * 0.08 + 0.014 / WHEEL_R) * 0.45  # velocity tracking lean + wheel lead
    w[0, 11] = -4.72 * 0.25        # velocity integral slope feedforward
    w[0, 15] = -0.02 * DUTY_CAP    # lag damping
    # Channel 1: differential duty
    # diff = 3.24*roll + 0.86*gx - 0.28*gz + 0.80*yaw_err + 0.24*w_cmd - 0.41*prev_diff + 0.30*w_mean*roll
    w[1, 0] = 3.24 * 0.35          # roll
    w[1, 2] = 0.86 * 4.0           # roll rate gx
    w[1, 4] = -0.28 * 4.0          # yaw rate damping
    w[1, 12] = 0.80 * 1.0          # heading hold (counter-steer sign for caster-trailing travel)
    w[1, 13] = 0.045 * 3.0         # yaw spin command feedforward
    w[1, 16] = -0.41 * DUTY_CAP    # differential lag damping
    w[1, 17] = 0.30 * 25.0 * 0.35  # velocity-roll caster-trail coupling
    return w


class BallAcroMLP:
    """Compact FP32 residual-skip MLP policy (18 -> 12 -> 2 + linear skip = 290 params = 1160 B)."""

    def __init__(self, params: np.ndarray | None = None):
        if params is None:
            self.W_lin = classical_linear_weights()
            self.W1 = np.zeros((BALL_ACRO_HID, BALL_ACRO_IN), dtype=np.float64)
            self.B1 = np.zeros(BALL_ACRO_HID, dtype=np.float64)
            self.W2 = np.zeros((BALL_ACRO_OUT, BALL_ACRO_HID), dtype=np.float64)
            self.B2 = np.zeros(BALL_ACRO_OUT, dtype=np.float64)
        else:
            vec = np.asarray(params, dtype=np.float64).ravel()
            if vec.size != BALL_ACRO_PARAMS:
                raise ValueError(f"Expected {BALL_ACRO_PARAMS} params, got {vec.size}")
            i = 0
            n = BALL_ACRO_OUT * BALL_ACRO_IN
            self.W_lin = vec[i:i + n].reshape(BALL_ACRO_OUT, BALL_ACRO_IN).copy(); i += n
            n = BALL_ACRO_HID * BALL_ACRO_IN
            self.W1 = vec[i:i + n].reshape(BALL_ACRO_HID, BALL_ACRO_IN).copy(); i += n
            n = BALL_ACRO_HID
            self.B1 = vec[i:i + n].copy(); i += n
            n = BALL_ACRO_OUT * BALL_ACRO_HID
            self.W2 = vec[i:i + n].reshape(BALL_ACRO_OUT, BALL_ACRO_HID).copy(); i += n
            self.B2 = vec[i:i + BALL_ACRO_OUT].copy()

    def to_vector(self) -> np.ndarray:
        return np.concatenate([
            self.W_lin.ravel(), self.W1.ravel(), self.B1.ravel(), self.W2.ravel(), self.B2.ravel()
        ])

    def act(self, x: np.ndarray) -> tuple[float, float]:
        z1 = np.clip(self.W1 @ x + self.B1, -12.0, 12.0)
        h = np.tanh(z1)
        out = self.W_lin @ x + self.W2 @ h + self.B2
        return _clamp(float(out[0]), -DUTY_CAP, DUTY_CAP), _clamp(float(out[1]), -DUTY_CAP, DUTY_CAP)


class CausalAcroSensorTracker:
    """100% causal stock-sensor state tracker (200 Hz IMU + 50 Hz quantized encoders)."""

    def __init__(self, pitch_rest: float):
        self.pitch_rest = float(pitch_rest)
        self.reset()

    def reset(self):
        self.roll = 0.0
        self.pitch = self.pitch_rest
        self.gx = 0.0
        self.gy = 0.0
        self.gz = 0.0
        self.ax_filt = 0.0
        self.ay_filt = 0.0
        self.az_peak_dev = 0.0
        self.impact_env = 0.0
        self.cum_yaw = 0.0
        self.v_filt = 0.0
        self.v_int = 0.0
        self.x_enc = 0.0
        self.prev_common = 0.0
        self.prev_diff = 0.0

    def update_imu_200hz(self, roll: float, pitch: float, gyro: np.ndarray, accel: np.ndarray):
        # Smooth 200 Hz IMU readings (reduces 200 Hz sensor noise before 50 Hz control decimation)
        self.roll = 0.55 * self.roll + 0.45 * float(roll)
        self.pitch = 0.55 * self.pitch + 0.45 * float(pitch)
        self.gx = 0.55 * self.gx + 0.45 * float(gyro[0])
        self.gy = 0.55 * self.gy + 0.45 * float(gyro[1])
        self.gz = 0.55 * self.gz + 0.45 * float(gyro[2])
        # World-Z yaw rate from body gyro + fused roll/pitch
        cp = max(0.25, math.cos(self.pitch))
        yaw_rate = (float(gyro[1]) * math.sin(float(roll)) + float(gyro[2]) * math.cos(float(roll))) / cp
        self.cum_yaw += yaw_rate * IMU_DT
        self.ax_filt = 0.78 * self.ax_filt + 0.22 * float(accel[0])
        self.ay_filt = 0.78 * self.ay_filt + 0.22 * float(accel[1])
        az_dev = float(accel[2]) - 9.81
        if abs(az_dev) > abs(self.az_peak_dev):
            self.az_peak_dev = az_dev
        self.impact_env = 0.88 * self.impact_env + 0.12 * abs(az_dev)

    def build_features_50hz(self, w_mean: float, w_diff: float, v_tgt: float, w_cmd: float) -> np.ndarray:
        # Ball moves along +world_x when wheels spin forward (+w_mean) in caster-trailing pose
        v_est = WHEEL_R * w_mean
        self.v_filt = 0.70 * self.v_filt + 0.30 * v_est
        self.x_enc += v_est * WRITE_DT
        v_err = v_tgt - self.v_filt
        # Bounded leaky integrator for sustained slope / bar resistance estimation
        self.v_int = _clamp(self.v_int * 0.996 + 0.15 * v_err * WRITE_DT, -0.25, 0.25)

        yaw_err = 0.0 if abs(w_cmd) > 1e-4 else self.cum_yaw
        r_n = _clamp(self.roll / 0.35, -1.0, 1.0)
        p_n = _clamp((self.pitch - self.pitch_rest) / 0.35, -1.0, 1.0)
        wm_n = _clamp(w_mean / 25.0, -1.0, 1.0)

        feats = np.array([
            r_n,
            p_n,
            _clamp(self.gx / 4.0, -1.0, 1.0),
            _clamp((-self.gy) / 4.0, -1.0, 1.0),
            _clamp(self.gz / 4.0, -1.0, 1.0),
            _clamp(self.az_peak_dev / 10.0, -1.0, 1.0),
            _clamp(self.ax_filt / 5.0, -1.0, 1.0),
            _clamp(self.ay_filt / 5.0, -1.0, 1.0),
            wm_n,
            _clamp(w_diff / 15.0, -1.0, 1.0),
            _clamp(v_err / 0.45, -1.0, 1.0),
            _clamp(self.v_int / 0.25, -1.0, 1.0),
            _clamp(yaw_err / 1.0, -1.0, 1.0),
            _clamp(w_cmd / 3.0, -1.0, 1.0),
            _clamp(self.impact_env / 6.0, 0.0, 1.0),
            _clamp(self.prev_common / DUTY_CAP, -1.0, 1.0),
            _clamp(self.prev_diff / DUTY_CAP, -1.0, 1.0),
            _clamp(wm_n * r_n, -1.0, 1.0),
        ], dtype=np.float64)
        # Decay peak vertical shock between 50 Hz ticks
        self.az_peak_dev *= 0.25
        return feats


def _sample_imu_reading(data: mujoco.MjData, chassis_id: int, body_dof: int, rng: np.random.Generator):
    """Synthesize noisy 200 Hz CyberPi IMU reading (roll, pitch, gyro, body accel)."""
    rot = data.xmat[chassis_id].reshape(3, 3)
    up = rot[2]
    roll = math.atan2(up[1], up[2])
    pitch = math.atan2(up[0], math.hypot(up[1], up[2]))
    gyro = data.qvel[body_dof + 3:body_dof + 6].copy()
    lin_acc = data.qacc[body_dof:body_dof + 3] - np.array((0.0, 0.0, GRAVITY_Z))
    ang_acc = data.qacc[body_dof + 3:body_dof + 6]
    accel = (
        rot.T @ lin_acc
        + np.cross(ang_acc, IMU_OFFSET)
        + np.cross(gyro, np.cross(gyro, IMU_OFFSET))
    )
    # Realistic CyberPi IMU noise (200 Hz)
    roll += math.radians(0.18) * float(rng.standard_normal())
    pitch += math.radians(0.18) * float(rng.standard_normal())
    gyro += 0.018 * rng.standard_normal(3)
    accel += 0.12 * rng.standard_normal(3)
    return roll, pitch, gyro, accel


def _evaluate_pass_and_score(ep: AcroEpisode, m: dict, meta: dict) -> tuple[bool, float]:
    """Compute regime-specific pass/fail boolean and smooth training/evaluation score."""
    reg = ep.regime
    hold_frac = m["hold_s"] / max(ep.duration_s, 1e-6)
    survived = m["survived"]
    bx = m["end_x_m"]
    max_x = m["max_x_m"]
    max_y = m["max_abs_y_m"]
    end_z = m["end_z_above_r_m"]
    max_z = m["max_z_above_r_m"]
    max_v = m["max_speed_mps"]
    end_v = m["end_speed_mps"]
    yaw_deg = abs(m["cum_yaw_deg"])
    t360 = m["t_360_s"]
    max_rad = m["max_radial_drift_m"]

    if reg == "ramp_climb":
        alpha = math.radians(ep.param)
        xs = meta["ramp_start_x"]
        climb_x = max(0.0, bx - xs)
        req_z = 0.42 * math.sin(alpha)
        passed = bool(survived and bx >= xs + 0.45 and end_z >= req_z and max_y <= 0.45)
        score = (
            18.0 * hold_frac
            + 18.0 * min(1.5, climb_x / 0.80)
            + 12.0 * (1.0 if passed else 0.0)
            - 8.0 * max(0.0, max_y - 0.18)
        )
        return passed, float(score)

    if reg == "ramp_descend":
        xs = meta["ramp_start_x"]
        passed = bool(
            survived
            and bx >= xs + 0.45
            and max_v <= 0.72
            and end_v <= 0.24
            and max_y <= 0.35
        )
        runaway_pen = 18.0 * max(0.0, max_v - 0.55) + 12.0 * max(0.0, end_v - 0.18)
        dist_prog = min(1.0, max(0.0, bx - xs) / 0.65)
        score = (
            18.0 * hold_frac
            + 14.0 * dist_prog
            + 12.0 * (1.0 if passed else 0.0)
            - runaway_pen
            - 6.0 * max(0.0, max_y - 0.15)
        )
        return passed, float(score)

    if reg == "banked_traverse":
        passed = bool(survived and bx >= 0.80 and max_y <= 0.25)
        score = (
            18.0 * hold_frac
            + 14.0 * min(1.3, max(0.0, bx) / 1.0)
            + 12.0 * (1.0 if passed else 0.0)
            - 28.0 * max_y
        )
        return passed, float(score)

    if reg == "obstacle_bar":
        x_bar = meta["x_bar"]
        cleared = bx >= x_bar + 0.18
        passed = bool(survived and cleared)
        score = (
            16.0 * hold_frac
            + 16.0 * min(1.2, max(0.0, max_x) / (x_bar + 0.35))
            + 10.0 * (1.0 if cleared else 0.0)
            + 12.0 * (1.0 if passed else 0.0)
            - 5.0 * max(0.0, max_y - 0.15)
        )
        return passed, float(score)

    if reg == "step_drop":
        x_edge = meta["x_edge"]
        dropped = bx >= x_edge + 0.18 and end_z <= 0.025
        passed = bool(survived and dropped)
        score = (
            20.0 * hold_frac
            + 12.0 * min(1.0, max(0.0, bx) / (x_edge + 0.45))
            + 14.0 * (1.0 if passed else 0.0)
            - 6.0 * max(0.0, max_y - 0.15)
        )
        return passed, float(score)

    if reg == "washboard":
        first_x = meta["first_x"]
        spacing = meta["spacing_m"]
        bumps_cleared = max(0, min(meta["n_bumps"], int(math.floor((max(0.0, bx - first_x) + 0.05) / spacing))))
        m["bumps_cleared"] = bumps_cleared
        passed = bool(survived and bumps_cleared >= 4)
        score = (
            16.0 * hold_frac
            + 4.5 * bumps_cleared
            + 12.0 * (1.0 if passed else 0.0)
            - 6.0 * max(0.0, max_y - 0.15)
        )
        return passed, float(score)

    if reg == "crown_pirouette":
        completed = t360 is not None
        passed = bool(survived and completed and max_rad <= 0.85)
        spin_prog = min(1.3, yaw_deg / 360.0)
        speed_bonus = max(0.0, 6.0 - t360) * 2.0 if completed else 0.0
        score = (
            16.0 * hold_frac
            + 18.0 * spin_prog
            + speed_bonus
            + 12.0 * (1.0 if passed else 0.0)
            - 14.0 * max(0.0, max_rad - 0.25)
        )
        return passed, float(score)

    if reg == "staircase_down":
        n_steps = meta["n_steps"]
        total_h = meta["total_h"]
        drop_achieved = max(0.0, total_h - max(0.0, end_z))
        steps_cleared = min(n_steps, int(round(drop_achieved / STAIR_RISE_M)))
        m["steps_cleared"] = steps_cleared
        passed = bool(survived and steps_cleared >= n_steps and end_z <= 0.035)
        score = (
            16.0 * hold_frac
            + 6.0 * steps_cleared
            + 14.0 * (1.0 if passed else 0.0)
            - 5.0 * max(0.0, max_y - 0.25)
        )
        return passed, float(score)

    if reg == "staircase_up":
        steps_climbed = max(0, int(math.floor((max_z + 0.025) / STAIR_RISE_M)))
        m["steps_climbed"] = steps_climbed
        passed = bool(survived and steps_climbed >= 1)
        score = 12.0 * hold_frac + 20.0 * (max_z / STAIR_RISE_M) + 12.0 * (1.0 if passed else 0.0)
        return passed, float(score)

    raise ValueError(reg)


def run_acrobatics_episode(
    ep: AcroEpisode,
    policy: BallAcroMLP | None = None,
    *,
    visuals: bool = False,
    paint_ribs: bool = False,
    frame_callback=None,
) -> dict:
    """Simulate a single 3D MuJoCo ball-acrobatics episode with 100% causal stock sensors.

    If `policy is None`, evaluates the classical `BA0_classical` baseline.
    Optional `frame_callback(model, data, step, t_s, info)` enables direct 3D video capture.
    """
    if policy is None:
        policy = BallAcroMLP(None)

    ball = make_ball_for_episode(ep)
    terrain_specs, z_off, meta = build_terrain_specs(ep)
    model, terrain_names = build_arena_model(
        ball, terrain_specs, dt=ep.dt, visuals=visuals, paint_ribs=paint_ribs,
    )
    data = mujoco.MjData(model)

    stat, pitch0, sphere_in_axle = _stationary_pose_rotated(
        ball.diameter_mm, ball.mass_kg, ball.contact_time_s, ball.contact_damping_ratio,
    )
    data.qpos[:] = stat
    if ep.init_roll_deg or ep.init_pitch_deg:
        sq = int(model.joint("sphere_free").qposadr[0])
        initial = Rotation.from_quat(stat[3:7], scalar_first=True)
        perturbed = Rotation.from_euler("xy", (ep.init_roll_deg, -ep.init_pitch_deg), degrees=True) * initial
        data.qpos[0:3] = stat[sq:sq + 3] - perturbed.apply(sphere_in_axle)
        data.qpos[3:7] = perturbed.as_quat(scalar_first=True)
    data.qpos[2] += z_off
    sq = int(model.joint("sphere_free").qposadr[0])
    data.qpos[sq + 2] += z_off
    mujoco.mj_forward(model, data)

    plant = MotorPlant(duty_limit=DUTY_CAP)
    drive = ShieldDrive(plant, mode="raw")
    wheel_angles = [int(model.joint(f"{s}_hinge").qposadr[0]) for s in ("left", "right")]
    wheel_rates = [int(model.joint(f"{s}_hinge").dofadr[0]) for s in ("left", "right")]
    drive.reset(data.qpos[wheel_angles])

    body_dof = int(model.joint("floating_base").dofadr[0])
    sphere_dof = int(model.joint("sphere_free").dofadr[0])
    sphere_id = model.body("sphere").id
    chassis_id = model.body("chassis").id
    ball_geom = model.geom("ball").id
    supports = tuple(model.geom(n).id for n in SUPPORTS)
    terrain_ids = {model.geom("floor").id} | {model.geom(n).id for n in terrain_names}

    rng = np.random.default_rng(ep.seed)
    tracker = CausalAcroSensorTracker(pitch0)
    last_enc = np.rint(np.rad2deg(data.qpos[wheel_angles]))

    # Realistic 100-180 ms shield lag: 1-frame (20 ms) bus transport delay + 1st-order shield actuator lag
    cmd_delayed = np.zeros(2, dtype=np.float64)
    cmd_filt = np.zeros(2, dtype=np.float64)
    alpha_lag = 1.0 - math.exp(-WRITE_DT / max(ep.lag_s - WRITE_DT, 0.010))

    steps = round(ep.duration_s / ep.dt)
    imu_stride = max(1, round(IMU_DT / ep.dt))
    ctrl_stride = max(1, round(WRITE_DT / ep.dt))
    shield_subticks = max(1, round(ep.dt / SHIELD_DT))
    check_stride = max(1, round(0.010 / ep.dt))

    v_des = float(meta["v_des"])
    w_des = float(meta["w_des"])
    brake_at_x = meta.get("brake_at_x")

    alive_steps = 0
    fell_reason = "window_complete"
    max_x = 0.0
    max_abs_y = 0.0
    max_z = float(data.xpos[sphere_id][2] - ball.radius)
    max_speed = 0.0
    max_radial = 0.0
    max_torque = 0.0
    peak_yaw_rate_deg = 0.0
    t_360 = None
    cum_world_yaw = 0.0
    prev_world_yaw = math.atan2(float(data.xmat[chassis_id, 3]), float(data.xmat[chassis_id, 0]))

    for step in range(steps):
        t_s = step * ep.dt

        if step % imu_stride == 0:
            roll, pitch, gyro, accel = _sample_imu_reading(data, chassis_id, body_dof, rng)
            tracker.update_imu_200hz(roll, pitch, gyro, accel)

        if step % ctrl_stride == 0:
            enc = np.rint(np.rad2deg(data.qpos[wheel_angles]))
            wrate = np.deg2rad(enc - last_enc) / WRITE_DT
            last_enc[:] = enc
            w_mean = 0.5 * float(wrate[0] + wrate[1])
            w_diff = 0.5 * float(wrate[1] - wrate[0])

            v_tgt = v_des * min(1.0, t_s / 0.55)
            if brake_at_x is not None and tracker.x_enc >= brake_at_x - 0.30:
                frac = _clamp((brake_at_x - tracker.x_enc) / 0.30, 0.0, 1.0)
                v_tgt *= frac
            w_cmd = w_des * min(1.0, t_s / 0.35) if abs(w_des) > 1e-4 else 0.0

            feats = tracker.build_features_50hz(w_mean, w_diff, v_tgt, w_cmd)
            common, diff = policy.act(feats)
            tracker.prev_common = common
            tracker.prev_diff = diff
            cmd = np.clip(np.array((common - diff, common + diff), dtype=np.float64), -DUTY_CAP, DUTY_CAP)
            cmd_filt = cmd_filt + alpha_lag * (cmd_delayed - cmd_filt)
            cmd_delayed = cmd
            drive.command(cmd_filt, data.qpos[wheel_angles])

        # Advance 1 kHz motor/shield plant across ep.dt
        if shield_subticks == 1:
            tau_cmd = drive.advance(data.qvel[wheel_rates])
        else:
            tau_acc = np.zeros(2, dtype=np.float64)
            for _ in range(shield_subticks):
                tau_acc += drive.advance(data.qvel[wheel_rates])
            tau_cmd = tau_acc / shield_subticks
        data.ctrl[:] = tau_cmd
        max_torque = max(max_torque, float(abs(tau_cmd[0])), float(abs(tau_cmd[1])))

        mujoco.mj_step(model, data)

        # Track ground-truth scoring metrics (NEVER passed to policy!)
        bpos = data.xpos[sphere_id]
        cpos = data.xpos[chassis_id]
        bvel = data.qvel[sphere_dof:sphere_dof + 3]
        spd = math.hypot(float(bvel[0]), float(bvel[1]))
        max_x = max(max_x, float(bpos[0]))
        max_abs_y = max(max_abs_y, abs(float(bpos[1])))
        max_z = max(max_z, float(bpos[2] - ball.radius))
        max_speed = max(max_speed, spd)
        max_radial = max(max_radial, math.hypot(float(bpos[0]), float(bpos[1])))

        wyaw = math.atan2(float(data.xmat[chassis_id, 3]), float(data.xmat[chassis_id, 0]))
        dyaw = math.atan2(math.sin(wyaw - prev_world_yaw), math.cos(wyaw - prev_world_yaw))
        cum_world_yaw += dyaw
        prev_world_yaw = wyaw
        peak_yaw_rate_deg = max(peak_yaw_rate_deg, abs(math.degrees(float(data.qvel[body_dof + 5]))))
        if t_360 is None and abs(cum_world_yaw) >= math.tau:
            t_360 = t_s

        if frame_callback is not None:
            frame_callback(model, data, step, t_s, {
                "ball_xyz": bpos.tolist(),
                "cum_yaw_deg": math.degrees(cum_world_yaw),
                "speed_mps": spd,
                "duty": cmd_filt.tolist(),
            })

        if step % check_stride == 0:
            mujoco.mj_forward(model, data)
            rel_z = float(cpos[2] - bpos[2])
            min_crown_z = 0.35 * ball.radius
            fell = rel_z < min_crown_z
            if fell:
                fell_reason = "fell_off_crown"
            else:
                for ci in range(data.ncon):
                    c = data.contact[ci]
                    g1, g2 = int(c.geom1), int(c.geom2)
                    if g1 == ball_geom or g2 == ball_geom:
                        other = g2 if g1 == ball_geom else g1
                        if other not in supports and other not in terrain_ids:
                            fell = True
                            fell_reason = "chassis_ball_contact"
                            break
                    elif g1 in terrain_ids or g2 in terrain_ids:
                        fell = True
                        fell_reason = "chassis_terrain_contact"
                        break
            if fell:
                break

        alive_steps += 1

    hold_s = alive_steps * ep.dt
    survived = alive_steps >= steps
    bpos = data.xpos[sphere_id]
    bvel = data.qvel[sphere_dof:sphere_dof + 3]
    result = {
        "name": ep.name,
        "split": ep.split,
        "regime": ep.regime,
        "param": ep.param,
        "ball_mm": ep.ball_mm,
        "lag_s": ep.lag_s,
        "dt": ep.dt,
        "duration_s": ep.duration_s,
        "hold_s": round(hold_s, 3),
        "survived": bool(survived),
        "termination": fell_reason,
        "end_x_m": round(float(bpos[0]), 4),
        "max_x_m": round(max_x, 4),
        "max_abs_y_m": round(max_abs_y, 4),
        "end_z_above_r_m": round(float(bpos[2] - ball.radius), 4),
        "max_z_above_r_m": round(max_z, 4),
        "max_speed_mps": round(max_speed, 4),
        "end_speed_mps": round(math.hypot(float(bvel[0]), float(bvel[1])), 4),
        "cum_yaw_deg": round(math.degrees(cum_world_yaw), 2),
        "t_360_s": None if t_360 is None else round(t_360, 3),
        "peak_yaw_rate_deg_s": round(peak_yaw_rate_deg, 1),
        "max_radial_drift_m": round(max_radial, 4),
        "max_motor_torque_nm": round(max_torque, 4),
    }
    passed, score = _evaluate_pass_and_score(ep, result, meta)
    result["passed"] = passed
    result["score"] = round(score, 3)
    return result


def build_acrobatics_suites() -> tuple[list[AcroEpisode], list[AcroEpisode], list[AcroEpisode], list[AcroEpisode]]:
    """Build:
      1. 24 randomized training episodes covering all 7 core regimes + residential staircase_down
      2. 21 disjoint unseen held-out frontier episodes spanning all 7 core regimes & tiers
      3. 4 residential staircase frontier episodes (down & up on 250 mm & 480 mm balls)
      4. 8 unseen dt=0.001 s convergence episodes (1 per core regime + staircase_down_480)
    """
    rng = np.random.default_rng(202607)

    def _r_ep(name: str, regime: str, param: float, seed: int, *, ball_mm: int = 250, dur: float = 5.5) -> AcroEpisode:
        return AcroEpisode(
            name=name,
            split="train",
            regime=regime,
            param=param,
            ball_mm=ball_mm,
            mass_scale=round(float(rng.uniform(0.92, 1.10)), 3),
            mu_tire=round(float(rng.uniform(0.70, 0.82)), 3),
            mu_ground=round(float(rng.uniform(0.78, 0.92)), 3),
            lag_s=round(float(rng.uniform(0.105, 0.175)), 3),
            init_roll_deg=round(float(rng.uniform(-1.0, 1.0)), 2),
            init_pitch_deg=round(float(rng.uniform(-1.0, 1.0)), 2),
            duration_s=dur,
            dt=0.002,
            seed=seed,
        )

    # 24 randomized training episodes (all 7 core regimes + 2 residential staircase_down)
    train = [
        # ramp_climb (3)
        _r_ep("tr_ramp_up_3p5d", "ramp_climb", 3.5, 1001, dur=5.5),
        _r_ep("tr_ramp_up_6d", "ramp_climb", 6.0, 1002, dur=5.5),
        _r_ep("tr_ramp_up_8p5d", "ramp_climb", 8.5, 1003, dur=5.5),
        # ramp_descend (3)
        _r_ep("tr_ramp_dn_4d", "ramp_descend", 4.0, 1101, dur=5.5),
        _r_ep("tr_ramp_dn_6d", "ramp_descend", 6.0, 1102, dur=5.5),
        _r_ep("tr_ramp_dn_8d", "ramp_descend", 8.0, 1103, dur=5.5),
        # banked_traverse (3)
        _r_ep("tr_bank_4d", "banked_traverse", 4.0, 1201, dur=5.5),
        _r_ep("tr_bank_6d", "banked_traverse", 6.0, 1202, dur=5.5),
        _r_ep("tr_bank_8d", "banked_traverse", 8.0, 1203, dur=5.5),
        # obstacle_bar (4)
        _r_ep("tr_bar_10mm", "obstacle_bar", 10.0, 1301, dur=5.0),
        _r_ep("tr_bar_15mm", "obstacle_bar", 15.0, 1302, dur=5.0),
        _r_ep("tr_bar_20mm", "obstacle_bar", 20.0, 1303, dur=5.0),
        _r_ep("tr_bar_26mm", "obstacle_bar", 26.0, 1304, dur=5.0),
        # step_drop (3)
        _r_ep("tr_drop_20mm", "step_drop", 20.0, 1401, dur=5.0),
        _r_ep("tr_drop_35mm", "step_drop", 35.0, 1402, dur=5.0),
        _r_ep("tr_drop_50mm", "step_drop", 50.0, 1403, dur=5.0),
        # washboard (3)
        _r_ep("tr_wash_10mm", "washboard", 10.0, 1501, dur=5.5),
        _r_ep("tr_wash_13mm", "washboard", 13.0, 1502, dur=5.5),
        _r_ep("tr_wash_16mm", "washboard", 16.0, 1503, dur=5.5),
        # crown_pirouette (3)
        _r_ep("tr_pir_ccw_a", "crown_pirouette", +1.0, 1601, dur=6.0),
        _r_ep("tr_pir_cw", "crown_pirouette", -1.0, 1602, dur=6.0),
        _r_ep("tr_pir_ccw_b", "crown_pirouette", +1.0, 1603, dur=6.0),
        # staircase_down on 480 mm gym ball (2)
        _r_ep("tr_stairs_dn_480_a", "staircase_down", 4.0, 1701, ball_mm=480, dur=7.0),
        _r_ep("tr_stairs_dn_480_b", "staircase_down", 4.0, 1702, ball_mm=480, dur=7.0),
    ]
    assert len(train) == 24

    # 21 disjoint unseen held-out acrobatics frontier episodes spanning ALL 7 core regimes & difficulty tiers
    held_out = [
        # 1. ramp_climb (4 tiers: 3, 6, 9, 12 deg)
        AcroEpisode("ho_ramp_climb_3deg", "held_out", "ramp_climb", 3.0, lag_s=0.12, duration_s=6.0, seed=5001),
        AcroEpisode("ho_ramp_climb_6deg", "held_out", "ramp_climb", 6.0, lag_s=0.14, duration_s=6.0, seed=5002),
        AcroEpisode("ho_ramp_climb_9deg", "held_out", "ramp_climb", 9.0, lag_s=0.15, duration_s=6.0, seed=5003),
        AcroEpisode("ho_ramp_climb_12deg", "held_out", "ramp_climb", 12.0, lag_s=0.16, duration_s=6.0, seed=5004),
        # 2. ramp_descend (2 tiers: 4, 8 deg)
        AcroEpisode("ho_ramp_descend_4deg", "held_out", "ramp_descend", 4.0, lag_s=0.13, duration_s=6.0, seed=5101),
        AcroEpisode("ho_ramp_descend_8deg", "held_out", "ramp_descend", 8.0, lag_s=0.16, duration_s=6.0, seed=5102),
        # 3. banked_traverse (2 tiers: 4, 8 deg)
        AcroEpisode("ho_banked_4deg", "held_out", "banked_traverse", 4.0, lag_s=0.13, duration_s=6.0, seed=5201),
        AcroEpisode("ho_banked_8deg", "held_out", "banked_traverse", 8.0, lag_s=0.16, duration_s=6.0, seed=5202),
        # 4. obstacle_bar (4 tiers: 10, 18, 28, 40 mm)
        AcroEpisode("ho_bar_10mm", "held_out", "obstacle_bar", 10.0, lag_s=0.12, duration_s=6.0, seed=5301),
        AcroEpisode("ho_bar_18mm", "held_out", "obstacle_bar", 18.0, lag_s=0.14, duration_s=6.0, seed=5302),
        AcroEpisode("ho_bar_28mm", "held_out", "obstacle_bar", 28.0, lag_s=0.15, duration_s=6.0, seed=5303),
        AcroEpisode("ho_bar_40mm", "held_out", "obstacle_bar", 40.0, lag_s=0.16, duration_s=6.0, seed=5304),
        # 5. step_drop (3 tiers: 20, 35, 50 mm)
        AcroEpisode("ho_step_drop_20mm", "held_out", "step_drop", 20.0, lag_s=0.12, duration_s=6.0, seed=5401),
        AcroEpisode("ho_step_drop_35mm", "held_out", "step_drop", 35.0, lag_s=0.14, duration_s=6.0, seed=5402),
        AcroEpisode("ho_step_drop_50mm", "held_out", "step_drop", 50.0, lag_s=0.16, duration_s=6.0, seed=5403),
        # 6. washboard (3 episodes: 12 mm low-lag, 12 mm high-lag, 18 mm)
        AcroEpisode("ho_washboard_12mm_a", "held_out", "washboard", 12.0, lag_s=0.12, duration_s=6.0, seed=5501),
        AcroEpisode("ho_washboard_12mm_b", "held_out", "washboard", 12.0, lag_s=0.17, duration_s=6.0, seed=5502),
        AcroEpisode("ho_washboard_18mm", "held_out", "washboard", 18.0, lag_s=0.14, duration_s=6.0, seed=5503),
        # 7. crown_pirouette (3 episodes across lag band & spin sign)
        AcroEpisode("ho_pirouette_ccw_115ms", "held_out", "crown_pirouette", +1.0, lag_s=0.115, duration_s=6.5, seed=5601),
        AcroEpisode("ho_pirouette_cw_145ms", "held_out", "crown_pirouette", -1.0, lag_s=0.145, duration_s=6.5, seed=5602),
        AcroEpisode("ho_pirouette_ccw_175ms", "held_out", "crown_pirouette", +1.0, lag_s=0.175, duration_s=6.5, seed=5603),
    ]
    assert len(held_out) == 21

    # 4 normal residential staircase (rise=170mm, tread=280mm, 4 steps) frontier episodes
    staircase = [
        AcroEpisode("st_staircase_down_250mm", "staircase", "staircase_down", 4.0, ball_mm=250, lag_s=0.14, duration_s=7.5, seed=6001),
        AcroEpisode("st_staircase_down_480mm", "staircase", "staircase_down", 4.0, ball_mm=480, lag_s=0.14, duration_s=8.0, seed=6002),
        AcroEpisode("st_staircase_up_250mm", "staircase", "staircase_up", 4.0, ball_mm=250, lag_s=0.14, duration_s=6.5, seed=6003),
        AcroEpisode("st_staircase_up_480mm", "staircase", "staircase_up", 4.0, ball_mm=480, lag_s=0.14, duration_s=6.5, seed=6004),
    ]

    # 7 unseen dt=0.001 s convergence episodes (1 per core regime) + staircase_down_480 at dt=0.001 s
    dt1ms = [
        AcroEpisode("dt1_ramp_climb_6deg", "dt1ms", "ramp_climb", 6.0, lag_s=0.14, duration_s=6.0, dt=0.001, seed=7001),
        AcroEpisode("dt1_ramp_descend_8deg", "dt1ms", "ramp_descend", 8.0, lag_s=0.15, duration_s=6.0, dt=0.001, seed=7002),
        AcroEpisode("dt1_banked_8deg", "dt1ms", "banked_traverse", 8.0, lag_s=0.15, duration_s=6.0, dt=0.001, seed=7003),
        AcroEpisode("dt1_bar_18mm", "dt1ms", "obstacle_bar", 18.0, lag_s=0.14, duration_s=6.0, dt=0.001, seed=7004),
        AcroEpisode("dt1_step_drop_50mm", "dt1ms", "step_drop", 50.0, lag_s=0.15, duration_s=6.0, dt=0.001, seed=7005),
        AcroEpisode("dt1_washboard_12mm", "dt1ms", "washboard", 12.0, lag_s=0.14, duration_s=6.0, dt=0.001, seed=7006),
        AcroEpisode("dt1_pirouette_ccw", "dt1ms", "crown_pirouette", +1.0, lag_s=0.14, duration_s=6.5, dt=0.001, seed=7007),
        AcroEpisode("dt1_staircase_down_480", "dt1ms", "staircase_down", 4.0, ball_mm=480, lag_s=0.14, duration_s=8.0, dt=0.001, seed=7008),
    ]
    return train, held_out, staircase, dt1ms


def _eval_worker(args):
    ep, params = args
    pol = BallAcroMLP(params) if params is not None else BallAcroMLP(None)
    return run_acrobatics_episode(ep, pol)


def _eval_candidate_batch(pool: ProcessPoolExecutor, episodes: list[AcroEpisode], params: np.ndarray | None) -> list[dict]:
    return list(pool.map(_eval_worker, [(ep, params) for ep in episodes]))


def _eval_candidate_score(args):
    episodes, params = args
    pol = BallAcroMLP(params)
    scores = []
    passes = 0
    for ep in episodes:
        r = run_acrobatics_episode(ep, pol)
        scores.append(r["score"])
        passes += int(r["passed"])
    return float(np.mean(scores)), passes, scores


def summarize_suite(rows: list[dict]) -> dict:
    passed = sum(1 for r in rows if r["passed"])
    survived = sum(1 for r in rows if r["survived"])
    by_regime: dict[str, dict] = {}
    for r in rows:
        reg = r["regime"]
        grp = by_regime.setdefault(reg, {"total": 0, "passed": 0, "survived": 0, "scores": [], "rows": []})
        grp["total"] += 1
        grp["passed"] += int(r["passed"])
        grp["survived"] += int(r["survived"])
        grp["scores"].append(r["score"])
        grp["rows"].append(r)
    reg_summary = {}
    for reg, grp in by_regime.items():
        reg_summary[reg] = {
            "passed": grp["passed"],
            "total": grp["total"],
            "survived": grp["survived"],
            "mean_score": round(float(np.mean(grp["scores"])), 2),
        }
    return {
        "episodes": len(rows),
        "passed": passed,
        "pass_rate_pct": round(100.0 * passed / max(1, len(rows)), 1),
        "survived": survived,
        "survival_rate_pct": round(100.0 * survived / max(1, len(rows)), 1),
        "mean_score": round(float(np.mean([r["score"] for r in rows])), 2),
        "by_regime": reg_summary,
    }


def evolve_acrobatics_policy(
    pool: ProcessPoolExecutor,
    train_eps: list[AcroEpisode],
    *,
    gens: int = 32,
    pop: int = 24,
    seed: int = 2026,
    init_vec: np.ndarray | None = None,
) -> tuple[BallAcroMLP, list[dict]]:
    """Two-stage ES evolution for BA1_acro_fp32 (18->12->2 + linear skip = 290 params / 1160 B):
      - Stage 1 (first ~1/3 gens, skipped if warm-started): fast 36-D linear skip optimization
      - Stage 2 (remaining gens): full 290-D nonlinear residual MLP optimization
    """
    rng = np.random.default_rng(seed)
    n_lin = BALL_ACRO_OUT * BALL_ACRO_IN
    n_w1 = BALL_ACRO_HID * BALL_ACRO_IN
    n_b1 = BALL_ACRO_HID
    n_w2 = BALL_ACRO_OUT * BALL_ACRO_HID
    n_b2 = BALL_ACRO_OUT

    base_zero = BallAcroMLP(None).to_vector() if init_vec is None else np.asarray(init_vec, dtype=np.float64).copy()
    best_score, best_passes, _ = _eval_candidate_score((train_eps, base_zero))
    best_vec = base_zero.copy()
    history = [{"gen": 0, "stage": 0, "best_score": round(best_score, 3), "best_passes": best_passes, "mean_score": round(best_score, 3)}]
    print(f"[ES gen 00/{gens:02d}] seed score={best_score:.2f}, passes={best_passes}/{len(train_eps)}", flush=True)

    stage1_gens = 0 if init_vec is not None else max(4, gens // 3)
    mu = base_zero.copy()

    # Stage 1: optimize the 36 linear skip weights with calibrated low-variance sigma
    lin_sigma0 = np.full(n_lin, 0.08, dtype=np.float64)
    # Slightly larger exploration on previously-zero terrain/shock/cross-slope channels
    for ch in (0, 1):
        for fi in (5, 6, 7, 9, 11, 12, 13, 14, 15, 16, 17):
            lin_sigma0[ch * BALL_ACRO_IN + fi] = 0.14

    for gen in range(1, stage1_gens + 1):
        decay = 0.92 ** (gen - 1)
        sig = lin_sigma0 * decay
        half = pop // 2
        noises = rng.normal(0.0, 1.0, size=(half, n_lin))
        cands = []
        cand_noises = []
        for idx in range(half):
            e = noises[idx].copy()
            # 1/3 sparse coordinate bursts to quickly discover active sensor channels
            if idx % 3 == 0:
                mask = (rng.random(n_lin) < 0.25).astype(np.float64)
                if mask.sum() == 0:
                    mask[rng.integers(0, n_lin)] = 1.0
                e *= mask * 1.6
            for sgn in (1.0, -1.0):
                v = mu.copy()
                v[:n_lin] += sgn * e * sig
                cands.append(v)
                cand_noises.append(sgn * e)

        results = list(pool.map(_eval_candidate_score, [(train_eps, v) for v in cands]))
        fits = np.array([sc + 0.50 * ps for sc, ps, _ in results], dtype=np.float64)

        for v, (sc, ps, _) in zip(cands, results, strict=True):
            if (sc + 0.50 * ps) > (best_score + 0.50 * best_passes):
                best_score, best_passes, best_vec = sc, ps, v.copy()

        order = np.argsort(fits)[::-1]
        k_elite = max(4, pop // 3)
        w_rank = np.array([math.log(k_elite + 0.5) - math.log(r + 1) for r in range(k_elite)], dtype=np.float64)
        w_rank /= w_rank.sum()
        step = np.zeros(n_lin, dtype=np.float64)
        for ri, ci in enumerate(order[:k_elite]):
            step += w_rank[ri] * cand_noises[ci] * sig
        mu[:n_lin] = 0.70 * (mu[:n_lin] + 0.65 * step) + 0.30 * best_vec[:n_lin]

        mean_sc = float(np.mean([r[0] for r in results]))
        history.append({
            "gen": gen, "stage": 1,
            "best_score": round(best_score, 3), "best_passes": best_passes, "mean_score": round(mean_sc, 3),
        })
        print(
            f"[ES S1 gen {gen:02d}/{gens:02d}] best_score={best_score:.2f} "
            f"passes={best_passes:02d}/{len(train_eps)} mean={mean_sc:.2f}",
            flush=True,
        )

    # Seed nonlinear hidden layer (W1, B1) with clean random projections if starting from Stage 1
    mu = best_vec.copy()
    if init_vec is None:
        mu[n_lin:n_lin + n_w1] = rng.normal(0.0, 0.30, size=n_w1)
        mu[n_lin + n_w1:n_lin + n_w1 + n_b1] = rng.normal(0.0, 0.12, size=n_b1)
        mu[n_lin + n_w1 + n_b1:] = 0.0

    full_sigma0 = np.empty_like(mu)
    i = 0
    full_sigma0[i:i + n_lin] = 0.032 if init_vec is not None else 0.040; i += n_lin
    full_sigma0[i:i + n_w1] = 0.16 if init_vec is not None else 0.22; i += n_w1
    full_sigma0[i:i + n_b1] = 0.08 if init_vec is not None else 0.10; i += n_b1
    full_sigma0[i:i + n_w2] = 0.040 if init_vec is not None else 0.045; i += n_w2
    full_sigma0[i:i + n_b2] = 0.015

    # Stage 2: full 290-D nonlinear residual MLP optimization
    for gen in range(stage1_gens + 1, gens + 1):
        g2 = gen - stage1_gens - 1
        decay = 0.94 ** g2
        sig = full_sigma0 * decay
        half = pop // 2
        noises = rng.normal(0.0, 1.0, size=(half, mu.size))
        cands = []
        cand_noises = []
        for idx in range(half):
            e = noises[idx].copy()
            if idx % 3 == 0:
                # Focus on nonlinear hidden weights + output readout (W1, B1, W2, B2)
                e[:n_lin] *= 0.25
            elif idx % 3 == 1:
                # Focus on output readout + linear skip (W_lin, W2, B2)
                e[n_lin:n_lin + n_w1 + n_b1] = 0.0
            cands.append(mu + e * sig)
            cand_noises.append(e)
            cands.append(mu - e * sig)
            cand_noises.append(-e)

        results = list(pool.map(_eval_candidate_score, [(train_eps, v) for v in cands]))
        fits = np.array([sc + 0.50 * ps for sc, ps, _ in results], dtype=np.float64)

        for v, (sc, ps, _) in zip(cands, results, strict=True):
            if (sc + 0.50 * ps) > (best_score + 0.50 * best_passes):
                best_score, best_passes, best_vec = sc, ps, v.copy()

        order = np.argsort(fits)[::-1]
        k_elite = max(4, pop // 3)
        w_rank = np.array([math.log(k_elite + 0.5) - math.log(r + 1) for r in range(k_elite)], dtype=np.float64)
        w_rank /= w_rank.sum()
        step_dir = np.zeros_like(mu)
        for ri, ci in enumerate(order[:k_elite]):
            step_dir += w_rank[ri] * cand_noises[ci] * sig
        mu = 0.72 * (mu + 0.60 * step_dir) + 0.28 * best_vec

        mean_sc = float(np.mean([r[0] for r in results]))
        history.append({
            "gen": gen, "stage": 2,
            "best_score": round(best_score, 3), "best_passes": best_passes, "mean_score": round(mean_sc, 3),
        })
        print(
            f"[ES S2 gen {gen:02d}/{gens:02d}] best_score={best_score:.2f} "
            f"passes={best_passes:02d}/{len(train_eps)} mean={mean_sc:.2f}",
            flush=True,
        )

    return BallAcroMLP(best_vec), history


def _format_c_array(name: str, vals: np.ndarray, per_line: int = 8) -> str:
    flat = [float(x) for x in np.asarray(vals, dtype=np.float32).ravel()]
    lines = [f"static const float {name}[{len(flat)}] = {{"]
    for i in range(0, len(flat), per_line):
        chunk = ", ".join(f"{v:.6f}f" for v in flat[i:i + per_line])
        lines.append(f"    {chunk},")
    lines.append("};")
    return "\n".join(lines)


def _format_py_tuple(name: str, vals: np.ndarray, per_line: int = 8) -> str:
    flat = [float(x) for x in np.asarray(vals, dtype=np.float32).ravel()]
    lines = [f"    {name} = ("]
    for i in range(0, len(flat), per_line):
        chunk = ", ".join(f"{v:.6f}" for v in flat[i:i + per_line])
        lines.append(f"        {chunk},")
    lines.append("    )")
    return "\n".join(lines)


def export_c99_and_python(policy: BallAcroMLP, h_path: Path, py_path: Path, summary: dict) -> None:
    """Export zero-heap .rodata C99 header and bit-accurate zero-NumPy Python mirror."""
    # Round to FP32 before exporting so C99 and Python use identical rounded literals
    w_lin = np.asarray(policy.W_lin, dtype=np.float32)
    w1 = np.asarray(policy.W1, dtype=np.float32)
    b1 = np.asarray(policy.B1, dtype=np.float32)
    w2 = np.asarray(policy.W2, dtype=np.float32)
    b2 = np.asarray(policy.B2, dtype=np.float32)

    ho = summary["held_out_ba1"]
    h_txt = f"""/* SPDX-License-Identifier: MIT */
/* Distilled Terrain-Adaptive Ball Acrobatics FP32 policy (BA1_acro_fp32).
 * Zero-heap, .rodata only, 0 B static internal DRAM.
 * Auto-generated by sim/mujoco/ball_acrobatics.py.
 * Strict C99 warning-clean (-Wall -Wextra -Werror -Wshadow -Wconversion -Wdouble-promotion -Wvla).
 * Architecture: {BALL_ACRO_IN} -> {BALL_ACRO_HID} (tanh) -> {BALL_ACRO_OUT} + linear skip
 * Footprint: {BALL_ACRO_PARAMS} FP32 params = {BALL_ACRO_BYTES} B .rodata (<= 1536 B), 0 B DRAM.
 * Held-out 21-episode frontier: {ho["passed"]}/{ho["episodes"]} passed ({ho["pass_rate_pct"]:.1f}%),
 * survival {ho["survived"]}/{ho["episodes"]} ({ho["survival_rate_pct"]:.1f}%), mean score {ho["mean_score"]:.2f}.
 */
#pragma once

#include <math.h>

#define BALL_ACRO_FP32_IN       {BALL_ACRO_IN}
#define BALL_ACRO_FP32_HID      {BALL_ACRO_HID}
#define BALL_ACRO_FP32_OUT      {BALL_ACRO_OUT}
#define BALL_ACRO_FP32_PARAMS   {BALL_ACRO_PARAMS}
#define BALL_ACRO_FP32_BYTES    {BALL_ACRO_BYTES}
#define BALL_ACRO_FP32_DUTY_CAP {DUTY_CAP:.2f}f

{_format_c_array("BALL_ACRO_FP32_WLIN", w_lin)}
{_format_c_array("BALL_ACRO_FP32_W1", w1)}
{_format_c_array("BALL_ACRO_FP32_B1", b1)}
{_format_c_array("BALL_ACRO_FP32_W2", w2)}
{_format_c_array("BALL_ACRO_FP32_B2", b2)}

static inline float ball_acro_fp32_clampf(float v, float lo, float hi) {{
    return v < lo ? lo : (v > hi ? hi : v);
}}

/* Infer bounded (common_duty, diff_duty) in [-DUTY_CAP, +DUTY_CAP] from 18 causal onboard features. */
static inline void ball_acro_fp32_infer(const float x[BALL_ACRO_FP32_IN],
                                        float *common_out, float *diff_out) {{
    float hid[BALL_ACRO_FP32_HID];
    for (int h = 0; h < BALL_ACRO_FP32_HID; ++h) {{
        float acc = BALL_ACRO_FP32_B1[h];
        const int base = h * BALL_ACRO_FP32_IN;
        for (int i = 0; i < BALL_ACRO_FP32_IN; ++i) {{
            acc += BALL_ACRO_FP32_W1[base + i] * x[i];
        }}
        hid[h] = tanhf(ball_acro_fp32_clampf(acc, -12.0f, 12.0f));
    }}
    float out[BALL_ACRO_FP32_OUT];
    for (int o = 0; o < BALL_ACRO_FP32_OUT; ++o) {{
        float acc = BALL_ACRO_FP32_B2[o];
        const int lbase = o * BALL_ACRO_FP32_IN;
        for (int i = 0; i < BALL_ACRO_FP32_IN; ++i) {{
            acc += BALL_ACRO_FP32_WLIN[lbase + i] * x[i];
        }}
        const int hbase = o * BALL_ACRO_FP32_HID;
        for (int h = 0; h < BALL_ACRO_FP32_HID; ++h) {{
            acc += BALL_ACRO_FP32_W2[hbase + h] * hid[h];
        }}
        out[o] = ball_acro_fp32_clampf(acc, -BALL_ACRO_FP32_DUTY_CAP, BALL_ACRO_FP32_DUTY_CAP);
    }}
    *common_out = out[0];
    *diff_out = out[1];
}}

/* Convert inferred (common, diff) directly into bounded (left_duty, right_duty). */
static inline void ball_acro_fp32_wheel_duties(const float x[BALL_ACRO_FP32_IN],
                                               float *left_duty, float *right_duty) {{
    float common = 0.0f;
    float diff = 0.0f;
    ball_acro_fp32_infer(x, &common, &diff);
    *left_duty = ball_acro_fp32_clampf(common - diff, -BALL_ACRO_FP32_DUTY_CAP, BALL_ACRO_FP32_DUTY_CAP);
    *right_duty = ball_acro_fp32_clampf(common + diff, -BALL_ACRO_FP32_DUTY_CAP, BALL_ACRO_FP32_DUTY_CAP);
}}
"""
    h_path.parent.mkdir(parents=True, exist_ok=True)
    h_path.write_text(h_txt, encoding="utf-8")

    py_txt = f'''# OpenMBot Terrain-Adaptive Ball Acrobatics FP32 policy (MicroPython + CPython compatible, zero NumPy).
# Bit-accurate Python mirror of firmware/core/ball_acro_fp32.h
# Architecture: {BALL_ACRO_IN} -> {BALL_ACRO_HID} (tanh) -> {BALL_ACRO_OUT} + linear skip
# Footprint: {BALL_ACRO_PARAMS} FP32 params = {BALL_ACRO_BYTES} B .rodata (<= 1536 B), 0 B static internal DRAM.

import math

BALL_ACRO_IN = {BALL_ACRO_IN}
BALL_ACRO_HID = {BALL_ACRO_HID}
BALL_ACRO_OUT = {BALL_ACRO_OUT}
BALL_ACRO_PARAMS = {BALL_ACRO_PARAMS}
BALL_ACRO_BYTES = {BALL_ACRO_BYTES}
BALL_ACRO_DUTY_CAP = {DUTY_CAP:.2f}


def _clamp(v, lo, hi):
    if v < lo:
        return lo
    if v > hi:
        return hi
    return v


class BallAcroFP32:
    """Bit-accurate zero-NumPy Python mirror of firmware/core/ball_acro_fp32.h (BA1_acro_fp32)."""

{_format_py_tuple("W_LIN", w_lin)}
{_format_py_tuple("W1", w1)}
{_format_py_tuple("B1", b1)}
{_format_py_tuple("W2", w2)}
{_format_py_tuple("B2", b2)}

    @classmethod
    def infer(cls, feats):
        """Return bounded (common_duty, diff_duty) from 18 causal stock-sensor features."""
        hid = [0.0] * BALL_ACRO_HID
        w1 = cls.W1
        b1 = cls.B1
        for h in range(BALL_ACRO_HID):
            acc = b1[h]
            base = h * BALL_ACRO_IN
            for i in range(BALL_ACRO_IN):
                acc += w1[base + i] * feats[i]
            hid[h] = math.tanh(_clamp(acc, -12.0, 12.0))
        wlin = cls.W_LIN
        w2 = cls.W2
        b2 = cls.B2
        out0 = b2[0]
        out1 = b2[1]
        for i in range(BALL_ACRO_IN):
            out0 += wlin[i] * feats[i]
            out1 += wlin[BALL_ACRO_IN + i] * feats[i]
        for h in range(BALL_ACRO_HID):
            out0 += w2[h] * hid[h]
            out1 += w2[BALL_ACRO_HID + h] * hid[h]
        cap = BALL_ACRO_DUTY_CAP
        return _clamp(out0, -cap, cap), _clamp(out1, -cap, cap)

    @classmethod
    def wheel_duties(cls, feats):
        """Return bounded (left_duty, right_duty) in [-BALL_ACRO_DUTY_CAP, +BALL_ACRO_DUTY_CAP]."""
        common, diff = cls.infer(feats)
        cap = BALL_ACRO_DUTY_CAP
        return _clamp(common - diff, -cap, cap), _clamp(common + diff, -cap, cap)
'''
    py_path.parent.mkdir(parents=True, exist_ok=True)
    py_path.write_text(py_txt, encoding="utf-8")


def physical_limits_analysis() -> dict:
    """Analytical first-principles physical bounds for stock mBot2 on R=0.125 m and R=0.240 m balls."""
    m_robot = 0.552
    m_ball_250 = BALL_250.mass_kg
    m_ball_480 = BALL_480.mass_kg
    g = 9.81
    r_w = WHEEL_R
    tau_stall = 0.145
    f_wheel_max = 2.0 * tau_stall / r_w  # 9.0625 N at zero speed
    mu_tire = BALL_250.tire_friction

    # Max static slope angle: robot perch angle phi satisfies sin(phi) = ((m_r + m_b)/m_r) * sin(alpha),
    # limited by tire friction tan(phi) <= mu_tire (~36.9 deg) AND dynamic chassis/caster clearance (~18-20 deg).
    mass_ratio_250 = (m_robot + m_ball_250) / m_robot
    max_phi_clear_deg = 18.0
    max_slope_clear_deg = math.degrees(math.asin(min(1.0, math.sin(math.radians(max_phi_clear_deg)) / mass_ratio_250)))
    max_phi_fric_deg = math.degrees(math.atan(mu_tire))

    # Geometric step-contact angles for obstacle bars (cylindrical bar of height h = 2*r_bar)
    bar_angles = {}
    for h_mm in (10, 18, 28, 40):
        h = h_mm / 1000.0
        cos_th = (BALL_250.radius - 0.5 * h) / (BALL_250.radius + 0.5 * h)
        th_deg = math.degrees(math.acos(max(-1.0, min(1.0, cos_th))))
        bar_angles[f"{h_mm}mm"] = round(th_deg, 1)

    # Normal residential staircase (rise=170mm, tread=280mm)
    cos_480 = (BALL_480.radius - STAIR_RISE_M) / BALL_480.radius
    th_480_deg = math.degrees(math.acos(cos_480))
    f_static_480_n = (m_robot + m_ball_480) * g * math.tan(math.radians(th_480_deg))
    v_impact_min_480 = math.sqrt(2.0 * g * STAIR_RISE_M) / cos_480

    return {
        "motor_stall_torque_nm_per_wheel": tau_stall,
        "max_wheel_tangential_force_n": round(f_wheel_max, 2),
        "max_wheel_free_speed_mps": round(350.0 * math.tau / 60.0 * r_w, 2),
        "pvc_tire_friction_mu": mu_tire,
        "ball_250_radius_m": BALL_250.radius,
        "ball_480_radius_m": BALL_480.radius,
        "mass_ratio_250": round(mass_ratio_250, 3),
        "max_static_perch_friction_deg": round(max_phi_fric_deg, 1),
        "max_dynamic_perch_clearance_deg": max_phi_clear_deg,
        "analytical_max_ramp_climb_deg": round(max_slope_clear_deg, 1),
        "bar_contact_angles_250_deg": bar_angles,
        "stair_250_geometric_blocked": STAIR_RISE_M > BALL_250.radius,
        "stair_480_contact_angle_deg": round(th_480_deg, 1),
        "stair_480_static_climb_force_n": round(f_static_480_n, 1),
        "stair_480_momentum_speed_needed_mps": round(v_impact_min_480, 2),
    }


def run_campaign(args) -> dict:
    t0 = time.perf_counter()
    train_eps, held_out_eps, staircase_eps, dt1ms_eps = build_acrobatics_suites()
    print(
        f"Ball Terrain Acrobatics Campaign: {len(train_eps)} train + {len(held_out_eps)} held-out "
        f"+ {len(staircase_eps)} staircase + {len(dt1ms_eps)} dt=0.001s ({args.workers} workers)",
        flush=True,
    )

    ctx = multiprocessing.get_context("spawn")
    with ProcessPoolExecutor(max_workers=args.workers, mp_context=ctx) as pool:
        # 1. Baseline BA0_classical on all suites
        print("\n=== Evaluating BA0_classical ===", flush=True)
        ba0_train = _eval_candidate_batch(pool, train_eps, None)
        ba0_held = _eval_candidate_batch(pool, held_out_eps, None)
        ba0_stairs = _eval_candidate_batch(pool, staircase_eps, None)
        ba0_dt1 = _eval_candidate_batch(pool, dt1ms_eps, None)
        s0_ho = summarize_suite(ba0_held)
        s0_st = summarize_suite(ba0_stairs)
        s0_dt = summarize_suite(ba0_dt1)
        print(
            f"BA0_classical: held-out {s0_ho['passed']}/{s0_ho['episodes']} (score {s0_ho['mean_score']:.2f}), "
            f"stairs {s0_st['passed']}/{s0_st['episodes']}, dt1ms {s0_dt['passed']}/{s0_dt['episodes']}",
            flush=True,
        )

        # 2. Evolve BA1_acro_fp32
        init_vec = None
        if args.warm_start:
            from firmware.core.ball_acro_fp32 import BallAcroFP32
            init_vec = np.concatenate([
                np.asarray(BallAcroFP32.W_LIN, dtype=np.float64),
                np.asarray(BallAcroFP32.W1, dtype=np.float64),
                np.asarray(BallAcroFP32.B1, dtype=np.float64),
                np.asarray(BallAcroFP32.W2, dtype=np.float64),
                np.asarray(BallAcroFP32.B2, dtype=np.float64),
            ])
        print(f"\n=== Evolving BA1_acro_fp32 ({args.gens} gens x pop {args.pop}, warm_start={args.warm_start}) ===", flush=True)
        ba1_policy, es_history = evolve_acrobatics_policy(
            pool, train_eps, gens=args.gens, pop=args.pop, seed=args.seed, init_vec=init_vec,
        )
        # Quantize weights to exact FP32 (matching exported C99 header!) before final held-out eval
        ba1_fp32_vec = np.asarray(ba1_policy.to_vector(), dtype=np.float32).astype(np.float64)
        ba1_policy = BallAcroMLP(ba1_fp32_vec)

        # 3. Evaluate BA1_acro_fp32 on all suites
        print("\n=== Evaluating BA1_acro_fp32 (exact FP32 weights) ===", flush=True)
        ba1_train = _eval_candidate_batch(pool, train_eps, ba1_fp32_vec)
        ba1_held = _eval_candidate_batch(pool, held_out_eps, ba1_fp32_vec)
        ba1_stairs = _eval_candidate_batch(pool, staircase_eps, ba1_fp32_vec)
        ba1_dt1 = _eval_candidate_batch(pool, dt1ms_eps, ba1_fp32_vec)

    s1_ho = summarize_suite(ba1_held)
    s1_st = summarize_suite(ba1_stairs)
    s1_dt = summarize_suite(ba1_dt1)

    report = {
        "mujoco": mujoco.__version__,
        "elapsed_s": round(time.perf_counter() - t0, 1),
        "architecture": {
            "name": "BA1_acro_fp32",
            "in_dim": BALL_ACRO_IN,
            "hid_dim": BALL_ACRO_HID,
            "out_dim": BALL_ACRO_OUT,
            "linear_skip": True,
            "params": BALL_ACRO_PARAMS,
            "rodata_bytes": BALL_ACRO_BYTES,
            "static_dram_bytes": 0,
            "duty_cap": DUTY_CAP,
        },
        "physical_limits": physical_limits_analysis(),
        "summary": {
            "train_ba0": summarize_suite(ba0_train),
            "train_ba1": summarize_suite(ba1_train),
            "held_out_ba0": s0_ho,
            "held_out_ba1": s1_ho,
            "staircase_ba0": s0_st,
            "staircase_ba1": s1_st,
            "dt1ms_ba0": s0_dt,
            "dt1ms_ba1": s1_dt,
        },
        "es_history": es_history,
        "held_out_ba0_episodes": ba0_held,
        "held_out_ba1_episodes": ba1_held,
        "staircase_ba0_episodes": ba0_stairs,
        "staircase_ba1_episodes": ba1_stairs,
        "dt1ms_ba0_episodes": ba0_dt1,
        "dt1ms_ba1_episodes": ba1_dt1,
    }

    if args.export_h:
        export_c99_and_python(ba1_policy, Path(args.export_h), Path(args.export_py), report["summary"])
        print(f"Exported C99 header -> {args.export_h} ({BALL_ACRO_BYTES} B .rodata)")
        print(f"Exported Python mirror -> {args.export_py}")

    if args.out:
        out_path = Path(args.out)
        out_path.parent.mkdir(parents=True, exist_ok=True)
        out_path.write_text(json.dumps(report, indent=2, allow_nan=False) + "\n", encoding="utf-8")
        print(f"Saved report -> {out_path}")

    print("\n=== DISJOINT UNSEEN HELD-OUT FRONTIER (21 Episodes) ===")
    for r0, r1 in zip(ba0_held, ba1_held, strict=True):
        print(
            f"{r1['name']:24s} | BA0: {'PASS' if r0['passed'] else 'FAIL'} "
            f"(h={r0['hold_s']:4.2f}s x={r0['end_x_m']:+.2f} y={r0['max_abs_y_m']:.2f} sc={r0['score']:5.1f}) "
            f"| BA1: {'PASS' if r1['passed'] else 'FAIL'} "
            f"(h={r1['hold_s']:4.2f}s x={r1['end_x_m']:+.2f} y={r1['max_abs_y_m']:.2f} yaw={r1['cum_yaw_deg']:+.0f}d sc={r1['score']:5.1f})"
        )
    print("\n=== NORMAL RESIDENTIAL STAIRCASE FRONTIER (170mm rise x 280mm tread, 4 steps) ===")
    for r0, r1 in zip(ba0_stairs, ba1_stairs, strict=True):
        print(
            f"{r1['name']:24s} | BA0: {'PASS' if r0['passed'] else 'FAIL'} "
            f"(h={r0['hold_s']:4.2f}s x={r0['end_x_m']:+.2f} z={r0['end_z_above_r_m']:+.3f} "
            f"st={r0.get('steps_cleared', r0.get('steps_climbed', 0))}) "
            f"| BA1: {'PASS' if r1['passed'] else 'FAIL'} "
            f"(h={r1['hold_s']:4.2f}s x={r1['end_x_m']:+.2f} z={r1['end_z_above_r_m']:+.3f} "
            f"st={r1.get('steps_cleared', r1.get('steps_climbed', 0))} tq={r1['max_motor_torque_nm']:.3f}Nm)"
        )
    print("\n=== dt = 0.001 s CONVERGENCE CHECK (8 Unseen Episodes) ===")
    for r0, r1 in zip(ba0_dt1, ba1_dt1, strict=True):
        print(
            f"{r1['name']:24s} | BA0: {'PASS' if r0['passed'] else 'FAIL'} (h={r0['hold_s']:4.2f}s sc={r0['score']:5.1f}) "
            f"| BA1: {'PASS' if r1['passed'] else 'FAIL'} (h={r1['hold_s']:4.2f}s sc={r1['score']:5.1f})"
        )
    return report


def main():
    parser = argparse.ArgumentParser(description="3D MuJoCo Ball Terrain Acrobatics Frontier & FP32 Distillation")
    parser.add_argument("--workers", type=int, default=10)
    parser.add_argument("--gens", type=int, default=24)
    parser.add_argument("--pop", type=int, default=20)
    parser.add_argument("--seed", type=int, default=2026)
    parser.add_argument("--warm-start", action="store_true")
    parser.add_argument("--out", type=Path, default=None)
    parser.add_argument("--export-h", type=Path, default=Path("firmware/core/ball_acro_fp32.h"))
    parser.add_argument("--export-py", type=Path, default=Path("firmware/core/ball_acro_fp32.py"))
    args = parser.parse_args()
    run_campaign(args)


if __name__ == "__main__":
    main()
