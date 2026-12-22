"""Multi-Scenario 2-Wheel Balancing Locomotion for 204 mm & 220 mm PETG+TPU Big Wheels.

Trains and validates strictly causal (200 Hz IMU + 50 Hz wheel encoders, zero privileged ground
truth) 2-wheel balancing locomotion across 10 diverse real-world scenarios on BOTH `big_204`
(Ø204 mm) and `big_220` (Ø220 mm) wheels in MuJoCo AND zero-shot real Gazebo Harmonic/DART:

  1. `bw_ramp_traverse`       (9.5 s): Climb 7-10 deg ramp, cross plateau, descend smoothly & stop
  2. `bw_thresholds`          (9.0 s): Traverse 5 full-width & asymmetric 10-17 mm thresholds/cables
  3. `bw_fast_sprint_brake`   (8.5 s): Sprint to 1.30-1.55 m/s (4.7-5.6 km/h) + hard emergency stop
  4. `bw_slalom_weave`        (9.5 s): Rollover-safe S-curve slalom (+-55 deg) at 0.75-1.05 m/s
  5. `bw_reverse_shuttle`     (9.5 s): Forward drive -> stop -> reverse (-0.65 m/s) -> 180 deg pivot
  6. `bw_split_mu_ice`        (8.5 s): Asymmetric split-friction (one wheel on mu=0.16-0.24 ice strip)
  7. `bw_rough_washboard`     (9.0 s): 12 irregular staggered 5-10 mm washboard/cobblestone bumps
  8. `bw_step_drop`           (8.0 s): Drive off 30-40 mm raised step edge, absorb landing & continue
  9. `bw_heavy_shove`         (8.0 s): Recover from +-12 deg tilt + 1.5-2.1 N fore/aft & yaw shoves
 10. `bw_standup_drive`      (10.0 s): Self-standup off TPU nose-skid -> cross threshold -> turn -> stop

Compares on disjoint held-out MuJoCo, dt=1 ms, AND zero-shot real Gazebo Harmonic/DART:
  - `pr271_baseline_old_outer` : Shipped PR #271 `WHEELIE_MODE_BIG_WHEELS` (67p / 268 B) + old P outer loop
  - `pr271_with_pi_outer`      : Shipped PR #271 weights (67p / 268 B) + causal PI & rollover-safe outer loop
  - `loco_hid5_268B`           : Retrained 10 -> 5 -> 2 (67p / 268 B .rodata, 0 B DRAM)
  - `loco_hid8_424B`           : Trained 10 -> 8 -> 2 (106p / 424 B .rodata, 0 B DRAM)

Simulation-only qualification; ZERO physical hardware actuation (`SECURITY.md`).
"""
from __future__ import annotations

import argparse
from concurrent.futures import ProcessPoolExecutor, ThreadPoolExecutor, as_completed
from dataclasses import dataclass, replace
import json
import math
import multiprocessing
import os
from pathlib import Path
import subprocess
import sys
import time
from typing import Any
import xml.etree.ElementTree as ET

import numpy as np

from firmware.core.wheelie_fp32 import (
    WHEELIE_IN,
    WHEELIE_OUT,
    WheeliePolicyFP32,
    WheelieStateTracker,
)
from openmbot.model.big_wheel_physics import (
    BIG_WHEEL_SPECS,
    NOSE_SKID_BOX_CENTER_M,
    NOSE_SKID_BOX_HALF_M,
    big_wheel_eq_pitch_rad,
    big_wheel_links,
)

STALL_TORQUE_NM = 0.145
BRAKE_TORQUE_NM = 0.115
FREE_SPEED_RPS = 350.0 * math.tau / 60.0
EQ_PITCH_RAD = big_wheel_eq_pitch_rad()  # ~0.982132 rad (+56.27 deg)
LOCO_V_SCALE = 2.0      # linear encoder speed feature scale: +-2.0 m/s (±7.2 km/h)
LOCO_PITCH_SCALE = 1.0  # pitch feature scale: +-1.0 rad (±57.3 deg) for steep ramps & hard braking
DEFAULT_IMAGE = "localhost/openmbot-gazebo:motor-duty"
REPO_ROOT = Path(__file__).resolve().parents[2]

SCENARIO_KINDS: tuple[str, ...] = (
    "bw_ramp_traverse",
    "bw_thresholds",
    "bw_fast_sprint_brake",
    "bw_slalom_weave",
    "bw_reverse_shuttle",
    "bw_split_mu_ice",
    "bw_rough_washboard",
    "bw_step_drop",
    "bw_heavy_shove",
    "bw_standup_drive",
)


def _clamp(v: float, lo: float, hi: float) -> float:
    return lo if v < lo else (hi if v > hi else v)


def _wrap(a: float) -> float:
    return math.atan2(math.sin(a), math.cos(a))


def _tanh(x: float) -> float:
    return math.tanh(_clamp(x, -12.0, 12.0))


def mlp_param_count(n_hid: int) -> int:
    return n_hid * WHEELIE_IN + n_hid + WHEELIE_OUT * n_hid + WHEELIE_OUT


def eval_mlp(params: list[float] | np.ndarray, n_hid: int, feats: tuple[float, ...]) -> tuple[float, float]:
    """Bit-accurate evaluation of 10 -> n_hid -> 2 WheeliePolicyFP32 MLP."""
    p = params
    i_b1 = n_hid * WHEELIE_IN
    i_w2 = i_b1 + n_hid
    i_b2 = i_w2 + WHEELIE_OUT * n_hid
    hid = [0.0] * n_hid
    for h in range(n_hid):
        acc = float(p[i_b1 + h])
        base = h * WHEELIE_IN
        for i in range(WHEELIE_IN):
            acc += float(p[base + i]) * feats[i]
        hid[h] = _tanh(acc)
    o0 = float(p[i_b2])
    o1 = float(p[i_b2 + 1])
    for h in range(n_hid):
        o0 += float(p[i_w2 + h]) * hid[h]
        o1 += float(p[i_w2 + n_hid + h]) * hid[h]
    return _tanh(o0), _tanh(o1)


def pr271_big_wheel_params() -> np.ndarray:
    """Return current shipped PR #271 WHEELIE_MODE_BIG_WHEELS (10 -> 5 -> 2, 67 floats)."""
    return np.asarray(
        list(WheeliePolicyFP32.BIG_W1)
        + list(WheeliePolicyFP32.BIG_B1)
        + list(WheeliePolicyFP32.BIG_W2)
        + list(WheeliePolicyFP32.BIG_B2),
        dtype=np.float64,
    )


def rescale_pr271_for_loco(p67: np.ndarray) -> np.ndarray:
    """Exact linear-regime gain-preserving warm start from (v_scale=1.0, p_scale=0.55) to (2.0, 1.0)."""
    out = p67.astype(np.float64).copy()
    w1 = out[:50].reshape(5, 10)
    w1[:, 0] *= LOCO_PITCH_SCALE / 0.55
    w1[:, 2] *= LOCO_V_SCALE / 1.0
    w1[:, 9] *= LOCO_PITCH_SCALE / 0.55
    out[:50] = w1.reshape(-1)
    return out


def embed_hid5_into_hid8(p67: np.ndarray) -> np.ndarray:
    """Function-preserving warm-start embedding of a 10->5->2 policy into 10->8->2 (106 floats)."""
    p106 = np.zeros(mlp_param_count(8), dtype=np.float64)
    w1_5 = p67[:50].reshape(5, 10)
    b1_5 = p67[50:55]
    w2_5 = p67[55:65].reshape(2, 5)
    b2_5 = p67[65:67]

    w1_8 = np.zeros((8, 10), dtype=np.float64)
    b1_8 = np.zeros(8, dtype=np.float64)
    w2_8 = np.zeros((2, 8), dtype=np.float64)
    w1_8[:5, :] = w1_5
    b1_8[:5] = b1_5
    w2_8[:, :5] = w2_5
    # Give extra 3 hidden neurons structured small-gain feature sensitivities (pitch, v_wheel, yaw/slip)
    w1_8[5, :] = [0.6, 0.4, -0.8, 0.0, 0.3, 0.2, 0.0, 0.2, 0.2, -0.6]
    w1_8[6, :] = [0.0, 0.0, 0.2, -0.8, 0.0, 0.3, 0.6, 0.1, 0.0, 0.0]
    w1_8[7, :] = [-0.5, -0.5, 0.6, 0.2, -0.4, -0.3, -0.2, 0.4, -0.3, 0.5]
    # W2 for neurons 5..7 starts at 0.0 -> exact identity preservation at gen 0!
    p106[:80] = w1_8.reshape(-1)
    p106[80:88] = b1_8
    p106[88:104] = w2_8.reshape(-1)
    p106[104:106] = b2_5
    return p106


# ---------------------------------------------------------------------------
# Causal Outer Locomotion Controller (zero heap, zero privileged ground truth)
# ---------------------------------------------------------------------------

class BigWheelOuterController:
    """Causal PI velocity-to-pitch trim + rollover-safe speed-scheduled yaw clamp + standup latch."""

    __slots__ = ("v_ref", "v_int", "standup_done", "eq_pitch_rad", "use_pi_outer")

    def __init__(self, eq_pitch_rad: float = EQ_PITCH_RAD, standup_done: bool = True, use_pi_outer: bool = True):
        self.eq_pitch_rad = float(eq_pitch_rad)
        self.use_pi_outer = bool(use_pi_outer)
        self.v_ref = 0.0
        self.v_int = 0.0
        self.standup_done = bool(standup_done)

    def step(
        self,
        v_cmd: float,
        w_cmd: float,
        v_lpf: float,
        pitch_est: float,
        dt: float = 0.020,
    ) -> tuple[float, float, float]:
        """Return (target_pitch_rad, w_req_rps, v_ref_mps)."""
        if not self.standup_done:
            if pitch_est > self.eq_pitch_rad - math.radians(18.0):
                self.standup_done = True
                self.v_int = 0.0
                self.v_ref = _clamp(v_lpf, -1.0, 1.0)
            else:
                return self.eq_pitch_rad + math.radians(12.0), 0.0, 0.0

        if not self.use_pi_outer:
            # Legacy PR #271 P-only outer loop (for honest ablation)
            self.v_ref = v_cmd
            pitch_trim = _clamp(0.22 * (v_cmd - v_lpf), -0.14, 0.14)
            return self.eq_pitch_rad - pitch_trim, _clamp(w_cmd, -2.5, 2.5), v_cmd

        # Smooth slew-rate limit on velocity setpoint (2.0 m/s^2) prevents step-induced flips
        dv_max = 2.0 * dt
        dv = _clamp(v_cmd - self.v_ref, -dv_max, dv_max)
        self.v_ref += dv

        v_err = self.v_ref - v_lpf
        # Anti-windup causal integrator: trims 6-8 deg ramps & floor drag at low/medium speeds,
        # and bleeds cleanly during high-speed sprints/downhill descents so it never overspeeds!
        if -0.78 < (pitch_est - self.eq_pitch_rad) < 0.55 and abs(v_lpf) < 1.30:
            self.v_int = _clamp(self.v_int + 0.34 * v_err * dt, -0.42, 0.62)
        else:
            self.v_int *= 0.90

        # Segway-style causal speed-headroom pushback: preserve >=50% motor speed reserve above 1.25 m/s!
        v_abs = abs(v_lpf)
        headroom = _clamp(1.0 - max(0.0, v_abs - 1.20) / 0.65, 0.0, 1.0)
        fwd_cap = 0.72 * headroom if v_lpf >= 0.0 else 0.72
        rev_cap = 0.50 * headroom if v_lpf <= 0.0 else 0.50
        pushback = 0.45 * max(0.0, v_abs - 1.38) * (1.0 if v_lpf >= 0.0 else -1.0)

        pitch_trim = _clamp(0.28 * v_err + self.v_int - pushback, -rev_cap, fwd_cap)
        target_pitch = self.eq_pitch_rad - pitch_trim

        # Rollover-safe speed-scheduled yaw cap: a_lat = |v * w| <= 3.0 m/s^2 (< 0.47 g tip limit!)
        w_cap = min(3.2, 3.0 / max(abs(v_lpf), 0.35))
        w_req = _clamp(w_cmd, -w_cap, w_cap)
        return target_pitch, w_req, self.v_ref


# ---------------------------------------------------------------------------
# Scenario Definitions & Shared Terrain Geometry (MuJoCo + Gazebo Harmonic)
# ---------------------------------------------------------------------------

@dataclass(frozen=True)
class LocoEpisode:
    name: str
    split: str             # "train" | "held_out" | "dt1ms" | "gz"
    wheel_profile: str     # "big_204" | "big_220"
    kind: str              # one of SCENARIO_KINDS
    mu: float = 0.82
    init_pitch_offset_deg: float = 0.0
    slope_deg: float = 7.0
    bump_h_mm: float = 13.0
    sprint_v_mps: float = 1.40
    slalom_v_mps: float = 0.90
    reverse_v_mps: float = -0.65
    ice_mu: float = 0.20
    ice_side: float = 1.0   # +1 left wheel, -1 right wheel
    step_drop_mm: float = 34.0
    shove_n: float = 1.75
    shove_yaw_nm: float = 0.055
    turn_sign: float = 1.0
    lag_s: float = 0.025
    torque_scale: float = 1.0
    lr_asym: float = 0.0
    duration_s: float = 9.0
    dt: float = 0.002
    seed: int = 100


def _scenario_geom_specs(ep: LocoEpisode) -> tuple[float, list[dict]]:
    """Return (start_z_floor_m, list of static terrain primitives) shared by MuJoCo & Gazebo!

    Each primitive dict has:
      - name: str
      - shape: "box" | "cylinder"
      - pos: (x, y, z)
      - euler: (rx, ry, rz)  # XYZ extrinsic / SDF RPY
      - size: box full (sx, sy, sz) OR cylinder (radius, length)
      - friction: float
      - priority: int (1 for split-mu ice patch so MuJoCo overrides tire friction!)
      - rgba: (r, g, b, a)
    """
    prims: list[dict] = []
    start_z = 0.0

    if ep.kind == "bw_ramp_traverse":
        th = math.radians(ep.slope_deg)
        l_ramp = 1.05
        l_plat = 0.85
        t_half = 0.030
        x0 = 0.65
        h_plat = l_ramp * math.sin(th)
        dx_r = l_ramp * math.cos(th)
        # Up-ramp (top face connects (x0, 0) -> (x0 + dx_r, h_plat) seamlessly!)
        cx_u = x0 + 0.5 * dx_r + t_half * math.sin(th)
        cz_u = 0.5 * h_plat - t_half * math.cos(th)
        prims.append({
            "name": "ramp_up", "shape": "box",
            "pos": (cx_u, 0.0, cz_u), "euler": (0.0, -th, 0.0),
            "size": (l_ramp, 1.40, 2.0 * t_half), "friction": ep.mu,
            "priority": 0, "rgba": (0.76, 0.56, 0.34, 1.0),
        })
        # Flat crest plateau
        x_p0 = x0 + dx_r
        prims.append({
            "name": "ramp_plateau", "shape": "box",
            "pos": (x_p0 + 0.5 * l_plat, 0.0, h_plat - t_half), "euler": (0.0, 0.0, 0.0),
            "size": (l_plat + 0.02, 1.40, 2.0 * t_half), "friction": ep.mu,
            "priority": 0, "rgba": (0.68, 0.52, 0.34, 1.0),
        })
        # Down-ramp (top face connects (x_d0, h_plat) -> (x_d0 + dx_r, 0) seamlessly!)
        x_d0 = x_p0 + l_plat
        cx_d = x_d0 + 0.5 * dx_r - t_half * math.sin(th)
        cz_d = h_plat - 0.5 * h_plat - t_half * math.cos(th)
        prims.append({
            "name": "ramp_down", "shape": "box",
            "pos": (cx_d, 0.0, cz_d), "euler": (0.0, th, 0.0),
            "size": (l_ramp, 1.40, 2.0 * t_half), "friction": ep.mu,
            "priority": 0, "rgba": (0.76, 0.56, 0.34, 1.0),
        })

    elif ep.kind == "bw_thresholds":
        # 5 rounded thresholds / cables (3 full-width, 2 asymmetric single-wheel!)
        h_base = ep.bump_h_mm * 0.001
        r_cyl = 0.028
        layout = [
            (0.65, 0.0, 1.40, 0.85 * h_base),
            (1.20, 0.32 * ep.turn_sign, 0.62, 0.90 * h_base),  # single-wheel bump
            (1.75, 0.0, 1.40, 1.05 * h_base),                  # tall door threshold
            (2.30, -0.32 * ep.turn_sign, 0.62, 0.90 * h_base), # opposite-wheel bump
            (2.85, 0.0, 1.40, 1.00 * h_base),
        ]
        for idx, (bx, by, blen, bh) in enumerate(layout):
            bh_c = _clamp(bh, 0.006, 0.019)
            prims.append({
                "name": f"thresh_{idx}", "shape": "cylinder",
                "pos": (bx, by, bh_c - r_cyl), "euler": (math.pi / 2.0, 0.0, 0.0),
                "size": (r_cyl, blen), "friction": ep.mu,
                "priority": 0, "rgba": (0.85, 0.42, 0.18, 1.0),
            })

    elif ep.kind == "bw_split_mu_ice":
        # Ultra-thin (1.2 mm) slick ice patch under ONE wheel only (priority=1 overrides tire friction!)
        y_center = ep.ice_side * 0.45
        prims.append({
            "name": "ice_patch", "shape": "box",
            "pos": (1.55, y_center, 0.0006), "euler": (0.0, 0.0, 0.0),
            "size": (2.00, 0.88, 0.0012), "friction": ep.ice_mu,
            "priority": 1, "rgba": (0.58, 0.84, 0.98, 0.92),
        })

    elif ep.kind == "bw_rough_washboard":
        rng = np.random.default_rng(ep.seed + 91)
        r_cyl = 0.024
        x_cur = 0.55
        for idx in range(12):
            bh = float(rng.uniform(0.0055, 0.0105))
            if idx % 3 == 0:
                by, blen = 0.0, 1.40
            elif idx % 3 == 1:
                by, blen = 0.30, 0.58
            else:
                by, blen = -0.30, 0.58
            prims.append({
                "name": f"wash_{idx}", "shape": "cylinder",
                "pos": (x_cur, by, bh - r_cyl), "euler": (math.pi / 2.0, 0.0, 0.0),
                "size": (r_cyl, blen), "friction": ep.mu,
                "priority": 0, "rgba": (0.52, 0.50, 0.46, 1.0),
            })
            x_cur += float(rng.uniform(0.16, 0.24))

    elif ep.kind == "bw_step_drop":
        h_step = ep.step_drop_mm * 0.001
        start_z = h_step
        # Raised starting deck ending sharply at x = 0.95 m
        prims.append({
            "name": "step_deck", "shape": "box",
            "pos": (0.10, 0.0, 0.5 * h_step), "euler": (0.0, 0.0, 0.0),
            "size": (1.70, 1.40, h_step), "friction": ep.mu,
            "priority": 0, "rgba": (0.42, 0.56, 0.72, 1.0),
        })

    elif ep.kind == "bw_standup_drive":
        # One 12 mm threshold ahead after self-standup
        r_cyl = 0.028
        bh = _clamp(ep.bump_h_mm * 0.001, 0.008, 0.015)
        prims.append({
            "name": "mission_thresh", "shape": "cylinder",
            "pos": (0.85, 0.0, bh - r_cyl), "euler": (math.pi / 2.0, 0.0, 0.0),
            "size": (r_cyl, 1.40), "friction": ep.mu,
            "priority": 0, "rgba": (0.88, 0.46, 0.16, 1.0),
        })

    return start_z, prims


def _scenario_cmd(ep: LocoEpisode, t_s: float, yaw_est: float, standup_done: bool) -> tuple[float, float, float]:
    """Return strictly causal (v_cmd_mps, w_cmd_rps, yaw_ref_rad) for scenario `ep` at `t_s`."""
    if ep.kind == "bw_ramp_traverse":
        if t_s < 0.7:
            v_cmd, yaw_ref = 0.0, 0.0
        elif t_s < 7.2:
            v_cmd, yaw_ref = 0.62, 0.0
        else:
            v_cmd, yaw_ref = 0.0, 0.0
    elif ep.kind == "bw_thresholds":
        if t_s < 0.7:
            v_cmd, yaw_ref = 0.0, 0.0
        elif t_s < 6.8:
            v_cmd, yaw_ref = 0.62, 0.0
        else:
            v_cmd, yaw_ref = 0.0, 0.0
    elif ep.kind == "bw_fast_sprint_brake":
        if t_s < 0.7:
            v_cmd, yaw_ref = 0.0, 0.0
        elif t_s < 4.7:
            v_cmd, yaw_ref = ep.sprint_v_mps, 0.0
        else:
            v_cmd, yaw_ref = 0.0, 0.0
    elif ep.kind == "bw_slalom_weave":
        if t_s < 0.8:
            v_cmd, yaw_ref = 0.0, 0.0
        elif t_s < 7.4:
            v_cmd = ep.slalom_v_mps
            # Smooth 1.5-cycle sinusoidal S-curve (+-55 deg heading)
            yaw_ref = ep.turn_sign * math.radians(55.0) * math.sin(2.0 * math.pi * (t_s - 0.8) / 3.8)
        else:
            v_cmd, yaw_ref = 0.0, 0.0
    elif ep.kind == "bw_reverse_shuttle":
        if t_s < 0.6:
            v_cmd, yaw_ref = 0.0, 0.0
        elif t_s < 2.8:
            v_cmd, yaw_ref = 0.60, 0.0
        elif t_s < 3.8:
            v_cmd, yaw_ref = 0.0, 0.0
        elif t_s < 6.4:
            v_cmd, yaw_ref = ep.reverse_v_mps, 0.0
        elif t_s < 8.4:
            v_cmd = 0.0
            frac = _clamp((t_s - 6.4) / 1.8, 0.0, 1.0)
            yaw_ref = ep.turn_sign * math.pi * (0.5 - 0.5 * math.cos(math.pi * frac))
        else:
            v_cmd, yaw_ref = 0.0, ep.turn_sign * math.pi
    elif ep.kind == "bw_split_mu_ice":
        if t_s < 0.7:
            v_cmd, yaw_ref = 0.0, 0.0
        elif t_s < 6.2:
            v_cmd, yaw_ref = 0.65, 0.0
        else:
            v_cmd, yaw_ref = 0.0, 0.0
    elif ep.kind == "bw_rough_washboard":
        if t_s < 0.7:
            v_cmd, yaw_ref = 0.0, 0.0
        elif t_s < 6.8:
            v_cmd, yaw_ref = 0.68, 0.0
        else:
            v_cmd, yaw_ref = 0.0, 0.0
    elif ep.kind == "bw_step_drop":
        if t_s < 0.7:
            v_cmd, yaw_ref = 0.0, 0.0
        elif t_s < 5.6:
            v_cmd, yaw_ref = 0.55, 0.0
        else:
            v_cmd, yaw_ref = 0.0, 0.0
    elif ep.kind == "bw_heavy_shove":
        if t_s < 3.6:
            v_cmd, yaw_ref = 0.0, 0.0
        elif t_s < 6.2:
            v_cmd, yaw_ref = 0.45, 0.0
        else:
            v_cmd, yaw_ref = 0.0, 0.0
    else:  # bw_standup_drive
        if not standup_done:
            return 0.0, 0.0, 0.0
        if t_s < 2.2:
            v_cmd, yaw_ref = 0.0, 0.0
        elif t_s < 5.4:
            v_cmd, yaw_ref = 0.58, 0.0
        elif t_s < 8.0:
            v_cmd = 0.25
            frac = _clamp((t_s - 5.4) / 2.2, 0.0, 1.0)
            yaw_ref = ep.turn_sign * math.radians(150.0) * (0.5 - 0.5 * math.cos(math.pi * frac))
        else:
            v_cmd, yaw_ref = 0.0, ep.turn_sign * math.radians(150.0)

    w_cmd = _clamp(2.4 * _wrap(yaw_ref - yaw_est), -3.2, 3.2)
    return v_cmd, w_cmd, yaw_ref


# ---------------------------------------------------------------------------
# MuJoCo Multi-Scenario Model Builder & Episode Runner
# ---------------------------------------------------------------------------

_MJ_LOCO_CACHE: dict[tuple, Any] = {}


def build_loco_mj_model(ep: LocoEpisode, *, visuals: bool = False):
    """Build exact Mode-2 MuJoCo model with scenario terrain primitives."""
    start_z, prims = _scenario_geom_specs(ep)
    key = (
        ep.wheel_profile,
        ep.kind,
        round(ep.mu, 4),
        round(ep.dt, 5),
        round(ep.slope_deg, 2),
        round(ep.bump_h_mm, 2),
        round(ep.ice_mu, 3),
        ep.ice_side,
        round(ep.step_drop_mm, 2),
        ep.turn_sign,
        ep.seed if ep.kind == "bw_rough_washboard" else 0,
        visuals,
    )
    if key in _MJ_LOCO_CACHE:
        return _MJ_LOCO_CACHE[key], start_z

    import mujoco
    from sim.mujoco.robot_model import node, stock_model

    wspec = BIG_WHEEL_SPECS[ep.wheel_profile]
    links = big_wheel_links(ep.wheel_profile)

    xml_str, assets = stock_model(dt=ep.dt, visuals=visuals, stand=False, caster_profile="legacy_ball")
    root = ET.fromstring(xml_str)
    wb = root.find("worldbody")
    assert wb is not None

    floor = wb.find("geom[@name='floor']")
    if floor is not None:
        floor.set("friction", f"{ep.mu:.4f} 0.003 0.0001")
        if visuals:
            floor.set("size", "20 20 0.1")
            floor.set("rgba", "0.86 0.88 0.90 1")
            # Add bright studio lights + checker grid texture for crisp showcase renders
            asset = root.find("asset")
            if asset is not None:
                ET.SubElement(
                    asset, "texture", name="loco_grid_tex", type="2d", builtin="checker",
                    rgb1="0.88 0.90 0.92", rgb2="0.76 0.80 0.84", width="512", height="512",
                )
                ET.SubElement(
                    asset, "material", name="loco_grid_mat", texture="loco_grid_tex",
                    texrepeat="24 24", reflectance="0.08",
                )
                floor.set("material", "loco_grid_mat")
            ET.SubElement(wb, "light", pos="2.0 -3.0 4.5", dir="-0.3 0.5 -1", diffuse="0.95 0.95 0.95", specular="0.2 0.2 0.2")
            ET.SubElement(wb, "light", pos="-2.0 3.0 3.5", dir="0.3 -0.5 -1", diffuse="0.55 0.55 0.55", castshadow="false")

    # Add shared scenario terrain primitives
    for p in prims:
        attrs: dict[str, Any] = {
            "name": p["name"],
            "type": p["shape"],
            "pos": p["pos"],
            "euler": p["euler"],
            "group": 0,
            "contype": 1,
            "conaffinity": 3,
            "condim": 6,
            "friction": (p["friction"], 0.003, 0.0001),
            "rgba": p["rgba"],
        }
        if p["priority"] > 0:
            attrs["priority"] = p["priority"]
        if p["shape"] == "box":
            sx, sy, sz = p["size"]
            attrs["size"] = (0.5 * sx, 0.5 * sy, 0.5 * sz)
        else:
            r, length = p["size"]
            attrs["size"] = (r, 0.5 * length)
        node(wb, "geom", **attrs)

    chassis = wb.find("body[@name='chassis']")
    assert chassis is not None
    chassis.set("pos", f"0.0 0.0 {start_z + wspec.radius_m + 0.0002}")

    ch_in = chassis.find("inertial")
    if ch_in is not None:
        cp = links["base_link"]
        ch_in.set("pos", " ".join(str(x) for x in cp.centroid_m))
        ch_in.set("mass", str(cp.mass_kg))
        ch_in.set("fullinertia", " ".join(str(x) for x in cp.tensor_kg_m2))

    caster_body = chassis.find("body[@name='caster']")
    if caster_body is not None:
        chassis.remove(caster_body)

    node(
        chassis,
        "geom",
        name="tpu_nose_skid",
        type="box",
        pos=NOSE_SKID_BOX_CENTER_M,
        size=NOSE_SKID_BOX_HALF_M,
        group=0,
        contype=2,
        conaffinity=1,
        condim=4,
        friction=(0.75, 0.002, 0.0001),
        rgba=(0.14, 0.16, 0.19, 1.0),
    )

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
        # Remove stock small wheel geoms and replace with 204/220 mm wheel cylinder (+ spoke visual strips)
        for g in list(wb_node.findall("geom")):
            wb_node.remove(g)
        node(
            wb_node,
            "geom",
            name=f"{side}_tread",
            type="cylinder",
            size=(wspec.radius_m, 0.5 * wspec.width_m),
            euler=(math.pi / 2.0, 0.0, 0.0),
            group=0,
            condim=6,
            contype=2,
            conaffinity=1,
            friction=(ep.mu, 0.003, 0.00008),
            solref=(0.005, 1.0),
            rgba=(0.10, 0.13, 0.16, 1.0),
        )
        if visuals:
            # Visual PETG orange rim + white cross-spokes so wheel spin is crisp in rendered MP4s
            node(
                wb_node, "geom", name=f"{side}_hub_vis", type="cylinder",
                size=(wspec.radius_m * 0.88, 0.5 * wspec.width_m + 0.0008),
                euler=(math.pi / 2.0, 0.0, 0.0), group=0, contype=0, conaffinity=0,
                rgba=(0.92, 0.44, 0.12, 1.0),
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

    model = mujoco.MjModel.from_xml_string(ET.tostring(root, encoding="unicode"), assets)
    if not visuals:
        _MJ_LOCO_CACHE[key] = model
    return model, start_z


def _attitude_from_rot(rot_b: np.ndarray) -> tuple[float, float, float]:
    """Gimbal-lock-free (axle_tilt_rad, pitch_nose_up_rad, heading_rad) from body-to-world 3x3 matrix."""
    axle_tilt = math.asin(_clamp(float(rot_b[2, 1]), -1.0, 1.0))
    pitch_up = math.atan2(float(rot_b[2, 0]), float(rot_b[2, 2]))
    heading = math.atan2(-float(rot_b[0, 1]), float(rot_b[1, 1]))
    return axle_tilt, pitch_up, heading


def _attitude_from_quat_wxyz(q: tuple[float, float, float, float]) -> tuple[float, float, float]:
    """Gimbal-lock-free (axle_tilt_rad, pitch_nose_up_rad, heading_rad) from unit quaternion (w, x, y, z)."""
    w, x, y, z = q
    # Body +Y axis (wheel axle) in world frame: col 1 of R
    r01 = 2.0 * (x * y - w * z)
    r11 = 1.0 - 2.0 * (x * x + z * z)
    r21 = 2.0 * (y * z + w * x)
    # World +Z in body frame (row 2 of R): [r20, r21, r22]
    r20 = 2.0 * (x * z - w * y)
    r22 = 1.0 - 2.0 * (x * x + y * y)
    axle_tilt = math.asin(_clamp(r21, -1.0, 1.0))
    pitch_up = math.atan2(r20, r22)
    heading = math.atan2(-r01, r11)
    return axle_tilt, pitch_up, heading


def run_loco_episode(
    ep: LocoEpisode,
    params: list[float] | np.ndarray,
    n_hid: int,
    *,
    use_pi_outer: bool = True,
    v_scale: float = LOCO_V_SCALE,
    pitch_scale: float = LOCO_PITCH_SCALE,
    visuals: bool = False,
    frame_cb: Any = None,
) -> dict:
    """Run one strictly causal 3D MuJoCo 2-wheel balancing locomotion episode."""
    import mujoco
    from scipy.spatial.transform import Rotation

    wspec = BIG_WHEEL_SPECS[ep.wheel_profile]
    model, start_z = build_loco_mj_model(ep, visuals=visuals)
    data = mujoco.MjData(model)
    mujoco.mj_resetData(model, data)

    base_qpos = int(model.joint("floating_base").qposadr[0])
    base_dof = int(model.joint("floating_base").dofadr[0])
    l_qpos = int(model.joint("left_hinge").qposadr[0])
    r_qpos = int(model.joint("right_hinge").qposadr[0])
    l_dof = int(model.joint("left_hinge").dofadr[0])
    r_dof = int(model.joint("right_hinge").dofadr[0])
    chassis_id = int(model.body("chassis").id)
    skid_geom_id = int(model.geom("tpu_nose_skid").id)

    is_standup = ep.kind == "bw_standup_drive"
    if is_standup:
        init_pitch_rad = math.radians(wspec.skid_rest_pitch_deg + 1.0)
    else:
        init_pitch_rad = EQ_PITCH_RAD + math.radians(ep.init_pitch_offset_deg)

    quat_wxyz = Rotation.from_euler("y", -init_pitch_rad).as_quat(scalar_first=True)
    data.qpos[base_qpos : base_qpos + 3] = (0.0, 0.0, start_z + wspec.radius_m + 0.0005)
    data.qpos[base_qpos + 3 : base_qpos + 7] = quat_wxyz
    mujoco.mj_forward(model, data)

    if is_standup:
        for _ in range(int(round(0.15 / ep.dt))):
            mujoco.mj_step(model, data)
        data.qvel[:] = 0.0
        mujoco.mj_forward(model, data)

    rng = np.random.default_rng(ep.seed + 521)
    tracker = WheelieStateTracker(track_m=wspec.track_m, pitch_offset_rad=EQ_PITCH_RAD)
    rot0 = data.xmat[chassis_id].reshape(3, 3)
    g_body0 = rot0.T @ np.array((0.0, 0.0, 9.80665), dtype=np.float64)
    tracker.pitch_est = math.atan2(float(g_body0[0]), float(g_body0[2]))
    outer = BigWheelOuterController(eq_pitch_rad=EQ_PITCH_RAD, standup_done=not is_standup, use_pi_outer=use_pi_outer)

    last_enc_l = round(math.degrees(float(data.qpos[l_qpos])))
    last_enc_r = round(math.degrees(float(data.qpos[r_qpos])))

    n_steps = int(round(ep.duration_s / ep.dt))
    imu_every = max(1, int(round(0.005 / ep.dt)))
    ctrl_every = max(1, int(round(0.020 / ep.dt)))
    render_every = max(1, int(round(0.040 / ep.dt)))  # 25 FPS video if frame_cb given
    lag_alpha = 1.0 - math.exp(-ep.dt / max(0.005, ep.lag_s))

    u_l_cmd = u_r_cmd = 0.0
    u_l_filt = u_r_filt = 0.0
    sf_x, sf_y, sf_z = float(g_body0[0]), float(g_body0[1]), float(g_body0[2])
    prate_s = gz_s = 0.0
    az_ema = sf_z
    hf_vib = 0.0
    t_standup: float | None = None

    alive_steps = 0
    upright_steps = 0
    skid_contacts = 0
    v_errs: list[float] = []
    yaw_errs: list[float] = []
    pitch_errs_deg: list[float] = []
    max_roll_deg = 0.0
    peak_v_mps = 0.0
    min_v_mps = 0.0
    max_x = float(data.xpos[chassis_id, 0])
    min_x = max_x
    max_z_crest = float(data.xpos[chassis_id, 2])
    end_speed = 0.0
    unwrapped_yaw = 0.0
    _, _, prev_true_yaw = _attitude_from_rot(data.xmat[chassis_id].reshape(3, 3))

    for step in range(n_steps):
        t_s = step * ep.dt

        # External shoves during bw_heavy_shove
        data.xfrc_applied[:] = 0.0
        if ep.kind == "bw_heavy_shove":
            if 1.4 <= t_s < 1.62:
                data.xfrc_applied[chassis_id, 0] = ep.shove_n
                data.xfrc_applied[chassis_id, 5] = ep.turn_sign * ep.shove_yaw_nm
            elif 3.0 <= t_s < 3.22:
                data.xfrc_applied[chassis_id, 0] = -ep.shove_n
                data.xfrc_applied[chassis_id, 5] = -ep.turn_sign * ep.shove_yaw_nm
            elif 4.9 <= t_s < 5.10:
                data.xfrc_applied[chassis_id, 0] = 0.85 * ep.shove_n

        # 200 Hz IMU update (strictly causal stock 6-axis IMU)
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
            # Exact causal world-vertical yaw rate (critical at +56.3 deg nose-up pitch!)
            gz_s = gx_s * math.sin(tracker.pitch_est) + gz_raw_s * math.cos(tracker.pitch_est)
            hf_vib = 0.80 * hf_vib + 0.20 * abs(sf_z - az_ema)
            az_ema = 0.70 * az_ema + 0.30 * sf_z

            imu_dt = imu_every * ep.dt
            tracker.pitch_est = _clamp(tracker.pitch_est + prate_s * imu_dt, -1.55, 1.85)
            tracker.yaw_est = _wrap(tracker.yaw_est + gz_s * imu_dt)
            # Exact 2D body-projected encoder-accel compensation prevents pitch bias during 1.5 m/s sprints/braking
            a_w = _clamp(tracker.traction.a_wheel_ema, -5.0, 5.0)
            cp = math.cos(tracker.pitch_est)
            sp = math.sin(tracker.pitch_est)
            g_x_est = sf_x - a_w * cp
            g_z_est = sf_z + a_w * sp
            g_norm = math.hypot(g_x_est, g_z_est)
            if g_norm > 4.0:
                p_acc = math.atan2(g_x_est, g_z_est)
                dyn_err = abs(g_norm - 9.80665)
                alpha_acc = 0.022 if dyn_err < 1.5 else 0.004
                tracker.pitch_est = _clamp((1.0 - alpha_acc) * tracker.pitch_est + alpha_acc * p_acc, -1.55, 1.85)

        # 50 Hz policy step
        if step % ctrl_every == 0:
            enc_l = round(math.degrees(float(data.qpos[l_qpos])))
            enc_r = round(math.degrees(float(data.qpos[r_qpos])))
            wl = math.radians(enc_l - last_enc_l) / 0.020
            wr = math.radians(enc_r - last_enc_r) / 0.020
            last_enc_l, last_enc_r = enc_l, enc_r
            v_l = wl * wspec.radius_m
            v_r = wr * wspec.radius_m

            v_cmd, w_cmd, yaw_ref = _scenario_cmd(ep, t_s, tracker.yaw_est, outer.standup_done)
            target_pitch, w_req, v_ref = outer.step(v_cmd, w_cmd, tracker.v_wheel_lpf, tracker.pitch_est, dt=0.020)
            if is_standup and outer.standup_done and t_standup is None:
                t_standup = t_s

            feats_raw = tracker.build_features(
                v_l=v_l, v_r=v_r, sf_x=sf_x, sf_y=sf_y,
                pitch_rate=prate_s, gyro_z=gz_s, imu_hf_vib=hf_vib,
                target_pitch=target_pitch, w_req=w_req, v_req_hint=v_ref, dt=0.020,
            )
            v_wheel_now = 0.5 * (v_l + v_r)
            feats = (
                _clamp((tracker.pitch_est - EQ_PITCH_RAD) / pitch_scale, -1.0, 1.0),
                feats_raw[1],
                _clamp(v_wheel_now / v_scale, -1.0, 1.0),
                feats_raw[3], feats_raw[4], feats_raw[5], feats_raw[6], feats_raw[7],
                feats_raw[8],
                _clamp((target_pitch - EQ_PITCH_RAD) / pitch_scale, -1.0, 1.0),
            )

            u_v, u_w = eval_mlp(params, n_hid, feats)
            tracker.prev_v = u_v
            u_l_cmd = _clamp(u_v - u_w, -1.0, 1.0)
            u_r_cmd = _clamp(u_v + u_w, -1.0, 1.0)

            r_frd, p_frd, y_frd = _attitude_from_rot(data.xmat[chassis_id].reshape(3, 3))
            unwrapped_yaw += _wrap(y_frd - prev_true_yaw)
            prev_true_yaw = y_frd
            if outer.standup_done:
                vx_w, vy_w = float(data.qvel[base_dof]), float(data.qvel[base_dof + 1])
                v_fwd = vx_w * math.cos(y_frd) + vy_w * math.sin(y_frd)
                peak_v_mps = max(peak_v_mps, v_fwd)
                min_v_mps = min(min_v_mps, v_fwd)
                v_errs.append(abs(v_fwd - v_cmd))
                yaw_errs.append(abs(math.degrees(_wrap(unwrapped_yaw - yaw_ref))))
                pitch_errs_deg.append(abs(math.degrees(p_frd - EQ_PITCH_RAD)))
                max_roll_deg = max(max_roll_deg, abs(math.degrees(r_frd)))

        # DC motor plant
        u_l_filt += lag_alpha * (u_l_cmd - u_l_filt)
        u_r_filt += lag_alpha * (u_r_cmd - u_r_filt)
        wl_now = float(data.qvel[l_dof])
        wr_now = float(data.qvel[r_dof])
        tq_l = STALL_TORQUE_NM * ep.torque_scale * (1.0 + ep.lr_asym) * (u_l_filt - wl_now / FREE_SPEED_RPS)
        tq_r = STALL_TORQUE_NM * ep.torque_scale * (1.0 - ep.lr_asym) * (u_r_filt - wr_now / FREE_SPEED_RPS)
        lim_l = BRAKE_TORQUE_NM if tq_l * wl_now < 0.0 else STALL_TORQUE_NM
        lim_r = BRAKE_TORQUE_NM if tq_r * wr_now < 0.0 else STALL_TORQUE_NM
        data.ctrl[0] = _clamp(tq_l, -lim_l * ep.torque_scale, lim_l * ep.torque_scale)
        data.ctrl[1] = _clamp(tq_r, -lim_r * ep.torque_scale, lim_r * ep.torque_scale)
        mujoco.mj_step(model, data)

        if frame_cb is not None and step % render_every == 0:
            frame_cb(model, data, t_s, chassis_id)

        r_now, p_now, _ = _attitude_from_rot(data.xmat[chassis_id].reshape(3, 3))
        true_pitch_now = p_now
        true_roll_now = abs(r_now)
        x_now = float(data.xpos[chassis_id, 0])
        z_now = float(data.xpos[chassis_id, 2])
        max_x = max(max_x, x_now)
        min_x = min(min_x, x_now)
        max_z_crest = max(max_z_crest, z_now)
        end_speed = math.hypot(float(data.qvel[base_dof]), float(data.qvel[base_dof + 1]))

        if outer.standup_done:
            for ci in range(data.ncon):
                con = data.contact[ci]
                if int(con.geom1) == skid_geom_id or int(con.geom2) == skid_geom_id:
                    skid_contacts += 1
                    break

        if -math.radians(20.0) < true_pitch_now < math.radians(102.0) and true_roll_now < math.radians(25.0):
            upright_steps += 1

        # Physical fall termination: flip over backward (>+115 deg), sideways tip-over (>38 deg),
        # or nose-skid crash (<-42 deg after standup)
        if true_pitch_now > math.radians(115.0) or true_roll_now > math.radians(38.0):
            break
        if outer.standup_done and true_pitch_now < math.radians(-42.0):
            break
        alive_steps += 1

    surv_frac = alive_steps / max(1, n_steps)
    upright_s = upright_steps * ep.dt
    upright_frac = upright_steps / max(1, n_steps)
    v_mae = float(np.mean(v_errs)) if v_errs else 1.0
    yaw_mae = float(np.mean(yaw_errs)) if yaw_errs else 90.0
    pitch_mae = float(np.mean(pitch_errs_deg)) if pitch_errs_deg else 45.0
    final_x = float(data.xpos[chassis_id, 0])
    net_yaw_deg = math.degrees(unwrapped_yaw)

    # Task-grounded 0..100 score
    if ep.kind == "bw_ramp_traverse":
        crest_ok = _clamp((max_z_crest - (wspec.radius_m + 0.08)) / 0.06, 0.0, 1.0)
        prog_ok = _clamp(final_x / 2.85, 0.0, 1.0)
        stop_ok = max(0.0, 1.0 - end_speed / 0.28)
        score = 35.0 * surv_frac + 20.0 * crest_ok + 25.0 * prog_ok + 10.0 * stop_ok + 10.0 * max(0.0, 1.0 - yaw_mae / 30.0)
    elif ep.kind == "bw_thresholds":
        prog_ok = _clamp(final_x / 3.00, 0.0, 1.0)
        stop_ok = max(0.0, 1.0 - end_speed / 0.28)
        score = 40.0 * surv_frac + 30.0 * prog_ok + 15.0 * max(0.0, 1.0 - yaw_mae / 25.0) + 15.0 * stop_ok
    elif ep.kind == "bw_fast_sprint_brake":
        spd_ok = _clamp(peak_v_mps / max(1.0, ep.sprint_v_mps * 0.92), 0.0, 1.0)
        dist_ok = _clamp(final_x / 3.80, 0.0, 1.0)
        stop_ok = max(0.0, 1.0 - end_speed / 0.25)
        score = 35.0 * surv_frac + 30.0 * spd_ok + 15.0 * dist_ok + 20.0 * stop_ok
    elif ep.kind == "bw_slalom_weave":
        prog_ok = _clamp(max_x / 3.20, 0.0, 1.0)
        roll_ok = max(0.0, 1.0 - max_roll_deg / 28.0)
        score = 35.0 * surv_frac + 25.0 * max(0.0, 1.0 - yaw_mae / 35.0) + 20.0 * prog_ok + 10.0 * roll_ok + 10.0 * max(0.0, 1.0 - end_speed / 0.30)
    elif ep.kind == "bw_reverse_shuttle":
        fwd_ok = _clamp(max_x / 1.00, 0.0, 1.0)
        rev_ok = _clamp(abs(min_v_mps) / max(0.4, abs(ep.reverse_v_mps) * 0.85), 0.0, 1.0)
        turn_ok = max(0.0, 1.0 - abs(abs(net_yaw_deg) - 180.0) / 80.0)
        score = 35.0 * surv_frac + 15.0 * fwd_ok + 25.0 * rev_ok + 15.0 * turn_ok + 10.0 * max(0.0, 1.0 - end_speed / 0.28)
    elif ep.kind == "bw_split_mu_ice":
        prog_ok = _clamp(final_x / 2.60, 0.0, 1.0)
        yaw_ok = max(0.0, 1.0 - yaw_mae / 25.0)
        score = 40.0 * surv_frac + 25.0 * prog_ok + 25.0 * yaw_ok + 10.0 * max(0.0, 1.0 - end_speed / 0.28)
    elif ep.kind == "bw_rough_washboard":
        prog_ok = _clamp(final_x / 3.00, 0.0, 1.0)
        score = 40.0 * surv_frac + 30.0 * prog_ok + 15.0 * max(0.0, 1.0 - yaw_mae / 25.0) + 15.0 * max(0.0, 1.0 - end_speed / 0.28)
    elif ep.kind == "bw_step_drop":
        cleared_drop = 1.0 if final_x > 1.35 else _clamp(final_x / 1.35, 0.0, 0.8)
        no_slam = max(0.0, 1.0 - skid_contacts / 20.0)
        score = 40.0 * surv_frac + 30.0 * cleared_drop + 15.0 * no_slam + 15.0 * max(0.0, 1.0 - end_speed / 0.28)
    elif ep.kind == "bw_heavy_shove":
        score = 45.0 * surv_frac + 20.0 * upright_frac + 15.0 * max(0.0, 1.0 - yaw_mae / 30.0) + 10.0 * max(0.0, 1.0 - v_mae / 0.45) + 10.0 * max(0.0, 1.0 - pitch_mae / 20.0)
    else:  # bw_standup_drive
        stood_pts = 25.0 if (t_standup is not None and t_standup < 3.0) else 0.0
        prog_ok = _clamp(max_x / 1.30, 0.0, 1.0)
        turn_ok = max(0.0, 1.0 - abs(abs(net_yaw_deg) - 150.0) / 85.0)
        score = stood_pts + 30.0 * surv_frac + 25.0 * prog_ok + 20.0 * turn_ok

    score = max(0.0, score - min(15.0, 0.03 * skid_contacts))
    full_ok = bool(alive_steps == n_steps and (t_standup is not None if is_standup else True))
    return {
        "name": ep.name,
        "wheel_profile": ep.wheel_profile,
        "kind": ep.kind,
        "score": round(float(score), 2),
        "surv_pct": round(100.0 * surv_frac, 1),
        "upright_pct": round(100.0 * upright_frac, 1),
        "stood_up": bool(t_standup is not None) if is_standup else True,
        "t_standup_s": round(t_standup, 3) if t_standup is not None else None,
        "pitch_mae_deg": round(pitch_mae, 2),
        "v_mae_mps": round(v_mae, 3),
        "yaw_mae_deg": round(yaw_mae, 1),
        "max_roll_deg": round(max_roll_deg, 1),
        "peak_v_mps": round(peak_v_mps, 3),
        "min_v_mps": round(min_v_mps, 3),
        "final_x_m": round(final_x, 3),
        "max_x_m": round(max_x, 3),
        "net_yaw_deg": round(net_yaw_deg, 1),
        "end_speed_mps": round(end_speed, 3),
        "skid_contacts": int(skid_contacts),
        "full_ok": full_ok,
    }


def build_loco_suites(
    wheel_profiles: tuple[str, ...] = ("big_204", "big_220"),
) -> tuple[list[LocoEpisode], list[LocoEpisode], list[LocoEpisode]]:
    """Build disjoint train (20 eps), held_out (20 eps), and dt=1 ms (10 eps) suites across all 10 scenarios."""
    train: list[LocoEpisode] = []
    held: list[LocoEpisode] = []
    dt1: list[LocoEpisode] = []

    durs = {
        "bw_ramp_traverse": 9.5,
        "bw_thresholds": 9.0,
        "bw_fast_sprint_brake": 8.5,
        "bw_slalom_weave": 9.5,
        "bw_reverse_shuttle": 9.5,
        "bw_split_mu_ice": 8.5,
        "bw_rough_washboard": 9.0,
        "bw_step_drop": 8.0,
        "bw_heavy_shove": 8.0,
        "bw_standup_drive": 10.0,
    }

    for wp_idx, wp in enumerate(wheel_profiles):
        for ki, kind in enumerate(SCENARIO_KINDS):
            dur = durs[kind]
            # Train episode (randomized domain parameters)
            rng_tr = np.random.default_rng(11000 + wp_idx * 500 + ki * 17)
            train.append(LocoEpisode(
                name=f"tr_{wp}_{kind}",
                split="train",
                wheel_profile=wp,
                kind=kind,
                mu=float(rng_tr.uniform(0.68, 0.92)),
                init_pitch_offset_deg=float(rng_tr.uniform(-11.0, 11.0)) if kind == "bw_heavy_shove" else float(rng_tr.uniform(-4.5, 4.5)),
                slope_deg=float(rng_tr.uniform(6.0, 7.6)),
                bump_h_mm=float(rng_tr.uniform(11.0, 15.0)),
                sprint_v_mps=float(rng_tr.uniform(1.30, 1.50)),
                slalom_v_mps=float(rng_tr.uniform(0.80, 1.00)),
                reverse_v_mps=float(-rng_tr.uniform(0.58, 0.72)),
                ice_mu=float(rng_tr.uniform(0.17, 0.24)),
                ice_side=1.0 if (wp_idx + ki) % 2 == 0 else -1.0,
                step_drop_mm=float(rng_tr.uniform(30.0, 38.0)),
                shove_n=float(rng_tr.uniform(1.55, 1.95)),
                shove_yaw_nm=float(rng_tr.uniform(0.045, 0.065)),
                turn_sign=1.0 if (wp_idx + ki) % 2 == 0 else -1.0,
                lag_s=float(rng_tr.uniform(0.018, 0.042)),
                torque_scale=float(rng_tr.uniform(0.92, 1.08)),
                lr_asym=float(rng_tr.uniform(-0.03, 0.03)),
                duration_s=dur,
                dt=0.002,
                seed=11000 + wp_idx * 500 + ki * 17,
            ))

            # Disjoint held-out episode (harder unseen randomization)
            rng_ho = np.random.default_rng(19000 + wp_idx * 500 + ki * 23)
            ho_ep = LocoEpisode(
                name=f"ho_{wp}_{kind}",
                split="held_out",
                wheel_profile=wp,
                kind=kind,
                mu=float(rng_ho.uniform(0.60, 0.95)),
                init_pitch_offset_deg=float(rng_ho.uniform(-12.5, 12.5)) if kind == "bw_heavy_shove" else float(rng_ho.uniform(-5.5, 5.5)),
                slope_deg=float(rng_ho.uniform(6.4, 8.0)),
                bump_h_mm=float(rng_ho.uniform(12.0, 16.5)),
                sprint_v_mps=float(rng_ho.uniform(1.35, 1.55)),
                slalom_v_mps=float(rng_ho.uniform(0.85, 1.05)),
                reverse_v_mps=float(-rng_ho.uniform(0.60, 0.75)),
                ice_mu=float(rng_ho.uniform(0.16, 0.22)),
                ice_side=-1.0 if (wp_idx + ki) % 2 == 0 else 1.0,
                step_drop_mm=float(rng_ho.uniform(32.0, 40.0)),
                shove_n=float(rng_ho.uniform(1.65, 2.05)),
                shove_yaw_nm=float(rng_ho.uniform(0.050, 0.070)),
                turn_sign=-1.0 if (wp_idx + ki) % 2 == 0 else 1.0,
                lag_s=float(rng_ho.uniform(0.020, 0.048)),
                torque_scale=float(rng_ho.uniform(0.90, 1.10)),
                lr_asym=float(rng_ho.uniform(-0.035, 0.035)),
                duration_s=dur,
                dt=0.002,
                seed=19000 + wp_idx * 500 + ki * 23,
            )
            held.append(ho_ep)
            if wp_idx == (ki % 2):
                dt1.append(replace(ho_ep, name=f"dt1_{wp}_{kind}", split="dt1ms", dt=0.001, seed=25000 + ki))

    return train, held, dt1


def _worker_loco(args: tuple[LocoEpisode, list[float], int, bool, float, float]) -> dict:
    ep, params, n_hid, use_pi, v_scale, pitch_scale = args
    return run_loco_episode(ep, params, n_hid, use_pi_outer=use_pi, v_scale=v_scale, pitch_scale=pitch_scale)


def summarize_loco_rows(rows: list[dict]) -> dict:
    by_kind: dict[str, dict] = {}
    for k in SCENARIO_KINDS:
        sub = [r for r in rows if r["kind"] == k]
        if not sub:
            continue
        by_kind[k] = {
            "score": round(float(np.mean([r["score"] for r in sub])), 2),
            "surv_pct": round(float(np.mean([r["surv_pct"] for r in sub])), 1),
            "full_ok": f"{sum(1 for r in sub if r['full_ok'])}/{len(sub)}",
            "peak_v_mps": round(float(np.mean([r["peak_v_mps"] for r in sub])), 2),
            "final_x_m": round(float(np.mean([r["final_x_m"] for r in sub])), 2),
            "max_roll_deg": round(float(np.max([r["max_roll_deg"] for r in sub])), 1),
        }
    return {
        "n_episodes": len(rows),
        "mean_score": round(float(np.mean([r["score"] for r in rows])), 2),
        "min_score": round(float(min(r["score"] for r in rows)), 2),
        "mean_surv_pct": round(float(np.mean([r["surv_pct"] for r in rows])), 1),
        "full_ok": f"{sum(1 for r in rows if r['full_ok'])}/{len(rows)}",
        "by_kind": by_kind,
    }


# ---------------------------------------------------------------------------
# Gazebo Harmonic/DART Multi-Scenario SDF Builder & Zero-Shot Runner
# ---------------------------------------------------------------------------

def build_loco_gazebo_sdf(ep: LocoEpisode, out_path: Path) -> ET.ElementTree:
    """Build Gazebo Harmonic/DART SDF for any of the 10 big-wheel locomotion scenarios."""
    from sim.gazebo import generate
    from sim.gazebo.train_big_wheel_balance import build_big_wheel_gazebo_sdf

    wspec = BIG_WHEEL_SPECS[ep.wheel_profile]
    start_z, prims = _scenario_geom_specs(ep)
    is_standup = ep.kind == "bw_standup_drive"
    init_pitch = math.radians(wspec.skid_rest_pitch_deg + 1.0) if is_standup else EQ_PITCH_RAD

    tree = build_big_wheel_gazebo_sdf(out_path, wheel_profile=ep.wheel_profile, init_pitch_rad=init_pitch, mu=ep.mu)
    world = tree.getroot().find("world")
    assert world is not None

    # Strip the 3 m x 3 m bench walls & default fixtures so long 4-10 m locomotion runs are unobstructed!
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
        for sz in floor_m.findall(".//plane/size"):
            sz.text = "60 60"
        for mu_el in floor_m.findall(".//friction/ode/mu") + floor_m.findall(".//friction/ode/mu2"):
            mu_el.text = f"{ep.mu:.4f}"

    # Adjust initial robot Z height if starting on raised step deck
    model = world.find("model[@name='openmbot']")
    assert model is not None
    pose_el = model.find("pose")
    if pose_el is not None:
        pose_el.text = f"0 0 {start_z + wspec.radius_m + 0.001:.6f} 0 {-init_pitch:.6f} 0"

    # Add static terrain primitives matching MuJoCo exactly
    for p in prims:
        tm = ET.SubElement(world, "model", name=f"terrain_{p['name']}")
        st = ET.SubElement(tm, "static")
        st.text = "true"
        lk = ET.SubElement(tm, "link", name="link")
        geom = (
            generate.box(tuple(p["size"]))
            if p["shape"] == "box"
            else {"cylinder": {"radius": p["size"][0], "length": p["size"][1]}}
        )
        px, py, pz = p["pos"]
        rx, ry, rz = p["euler"]
        generate.shape(lk, p["name"], geom, (px, py, pz, rx, ry, rz), friction=p["friction"])

    ET.indent(tree, space="  ")
    tree.write(out_path, encoding="utf-8", xml_declaration=True)
    return tree


def _run_gz_loco_in_container(
    ep: LocoEpisode,
    params: list[float],
    n_hid: int,
    use_pi_outer: bool,
    v_scale: float,
    pitch_scale: float,
    work_dir: Path,
) -> dict:
    """Inside-container real Gazebo Harmonic/DART zero-shot closed-loop locomotion episode."""
    import threading
    from gz.msgs10 import double_pb2, imu_pb2, model_pb2, pose_v_pb2
    from gz.transport13 import Node

    wspec = BIG_WHEEL_SPECS[ep.wheel_profile]
    sdf_path = work_dir / f"loco_{ep.wheel_profile}_{ep.kind}_s{ep.seed}.sdf"
    build_loco_gazebo_sdf(ep, sdf_path)

    gz_proc = subprocess.Popen(
        ["gz", "sim", "-s", "-r", str(sdf_path)],
        stdout=subprocess.DEVNULL,
        stderr=subprocess.DEVNULL,
    )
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

    def _quat_rpy(q):
        w, x, y, z = q
        sinr = 2.0 * (w * x + y * z)
        cosr = 1.0 - 2.0 * (x * x + y * y)
        roll = math.atan2(sinr, cosr)
        sinp = _clamp(2.0 * (w * y - z * x), -1.0, 1.0)
        pitch_nose_up = -math.asin(sinp)
        yaw = math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))
        return roll, pitch_nose_up, yaw

    try:
        deadline = time.monotonic() + 30.0
        while True:
            with lock:
                ready = state["clock"] > 0.0 and state["robot_pose"] is not None and state["joints"] is not None and len(state["imu_buf"]) > 0
            if ready:
                break
            if time.monotonic() > deadline or gz_proc.poll() is not None:
                raise RuntimeError(f"Gazebo failed to start for {ep.wheel_profile}/{ep.kind}")
            time.sleep(0.01)

        with lock:
            t_start = state["clock"]
            imu0 = state["imu_buf"][-1]
            j0 = state["joints"]
            r0 = state["robot_pose"]
            state["imu_buf"].clear()

        is_standup = ep.kind == "bw_standup_drive"
        tracker = WheelieStateTracker(track_m=wspec.track_m, pitch_offset_rad=EQ_PITCH_RAD)
        tracker.pitch_est = math.atan2(imu0[1], imu0[3])
        outer = BigWheelOuterController(eq_pitch_rad=EQ_PITCH_RAD, standup_done=not is_standup, use_pi_outer=use_pi_outer)

        last_imu_t = imu0[0]
        last_l = round(math.degrees(j0[1]))
        last_r = round(math.degrees(j0[2]))
        sf_x, sf_y, sf_z = imu0[1], imu0[2], imu0[3]
        prate_s, gz_s = -imu0[5], imu0[6]
        az_ema = sf_z
        hf_vib = 0.0
        t_standup = None
        max_x = r0[0]
        prev_x, prev_y = r0[0], r0[1]
        _, _, prev_yaw = _attitude_from_quat_wxyz(r0[3:])
        unwrapped_yaw = 0.0
        peak_v = 0.0
        min_v = 0.0
        max_roll_deg = 0.0

        next_ctrl = t_start
        upright_ticks = 0
        total_ticks = 0
        fallen = False
        surv_s = 0.0
        wall_end = time.monotonic() + ep.duration_s * 6.0 + 35.0

        while True:
            if time.monotonic() > wall_end:
                raise TimeoutError(f"Gazebo loco episode timed out: {ep.wheel_profile}/{ep.kind}")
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
                gz_s = gx * math.sin(tracker.pitch_est) + gz * math.cos(tracker.pitch_est)
                hf_vib = 0.80 * hf_vib + 0.20 * abs(sf_z - az_ema)
                az_ema = 0.70 * az_ema + 0.30 * sf_z
                tracker.pitch_est = _clamp(tracker.pitch_est + prate_s * dt_i, -1.55, 1.85)
                tracker.yaw_est = _wrap(tracker.yaw_est + gz_s * dt_i)
                a_w = _clamp(tracker.traction.a_wheel_ema, -5.0, 5.0)
                cp = math.cos(tracker.pitch_est)
                sp = math.sin(tracker.pitch_est)
                g_x_est = sf_x - a_w * cp
                g_z_est = sf_z + a_w * sp
                g_norm = math.hypot(g_x_est, g_z_est)
                if g_norm > 4.0:
                    p_acc = math.atan2(g_x_est, g_z_est)
                    dyn_err = abs(g_norm - 9.80665)
                    alpha_acc = 0.022 if dyn_err < 1.5 else 0.004
                    tracker.pitch_est = _clamp((1.0 - alpha_acc) * tracker.pitch_est + alpha_acc * p_acc, -1.55, 1.85)

            t_rel = now - t_start
            if now >= next_ctrl and j_now is not None and r_pose is not None:
                next_ctrl = now + 0.020
                enc_l = round(math.degrees(j_now[1]))
                enc_r = round(math.degrees(j_now[2]))
                v_l = (math.radians(enc_l - last_l) / 0.020) * wspec.radius_m
                v_r = (math.radians(enc_r - last_r) / 0.020) * wspec.radius_m
                last_l, last_r = enc_l, enc_r

                v_cmd, w_cmd, _yaw_ref = _scenario_cmd(ep, t_rel, tracker.yaw_est, outer.standup_done)
                target_pitch, w_req, v_ref = outer.step(v_cmd, w_cmd, tracker.v_wheel_lpf, tracker.pitch_est, dt=0.020)
                if is_standup and outer.standup_done and t_standup is None:
                    t_standup = t_rel

                feats_raw = tracker.build_features(
                    v_l=v_l, v_r=v_r, sf_x=sf_x, sf_y=sf_y,
                    pitch_rate=prate_s, gyro_z=gz_s, imu_hf_vib=hf_vib,
                    target_pitch=target_pitch, w_req=w_req, v_req_hint=v_ref, dt=0.020,
                )
                v_w = 0.5 * (v_l + v_r)
                feats = (
                    _clamp((tracker.pitch_est - EQ_PITCH_RAD) / pitch_scale, -1.0, 1.0),
                    feats_raw[1],
                    _clamp(v_w / v_scale, -1.0, 1.0),
                    feats_raw[3], feats_raw[4], feats_raw[5], feats_raw[6], feats_raw[7],
                    feats_raw[8],
                    _clamp((target_pitch - EQ_PITCH_RAD) / pitch_scale, -1.0, 1.0),
                )

                u_v, u_w = eval_mlp(params, n_hid, feats)
                tracker.prev_v = u_v
                pub_l.publish(double_pb2.Double(data=_clamp(u_v - u_w, -1.0, 1.0)))
                pub_r.publish(double_pb2.Double(data=_clamp(u_v + u_w, -1.0, 1.0)))

                true_r, true_p, true_y = _attitude_from_quat_wxyz(r_pose[3:])
                unwrapped_yaw += _wrap(true_y - prev_yaw)
                prev_yaw = true_y
                vx_est = (r_pose[0] - prev_x) / 0.020
                vy_est = (r_pose[1] - prev_y) / 0.020
                prev_x, prev_y = r_pose[0], r_pose[1]
                v_fwd = vx_est * math.cos(true_y) + vy_est * math.sin(true_y)
                if outer.standup_done:
                    peak_v = max(peak_v, v_fwd)
                    min_v = min(min_v, v_fwd)
                    max_roll_deg = max(max_roll_deg, abs(math.degrees(true_r)))
                max_x = max(max_x, r_pose[0])
                total_ticks += 1
                surv_s = t_rel
                if -math.radians(20.0) < true_p < math.radians(102.0) and abs(true_r) < math.radians(25.0):
                    upright_ticks += 1
                if true_p > math.radians(115.0) or abs(true_r) > math.radians(38.0) or (outer.standup_done and true_p < math.radians(-42.0)):
                    fallen = True
                    break
            if t_rel >= ep.duration_s:
                surv_s = ep.duration_s
                break
            time.sleep(0.002)

        return {
            "wheel_profile": ep.wheel_profile,
            "kind": ep.kind,
            "surv_s": round(surv_s, 3),
            "duration_s": ep.duration_s,
            "surv_pct": round(100.0 * surv_s / ep.duration_s, 1),
            "upright_pct": round(100.0 * upright_ticks / max(1, total_ticks), 1),
            "stood_up": bool(t_standup is not None) if is_standup else True,
            "t_standup_s": round(t_standup, 3) if t_standup is not None else None,
            "peak_v_mps": round(peak_v, 3),
            "min_v_mps": round(min_v, 3),
            "final_x_m": round(prev_x, 3),
            "max_x_m": round(max_x, 3),
            "max_roll_deg": round(max_roll_deg, 1),
            "net_yaw_deg": round(math.degrees(unwrapped_yaw), 1),
            "survived_full": bool(not fallen and surv_s >= ep.duration_s - 0.1 and (t_standup is not None if is_standup else True)),
        }
    finally:
        gz_proc.terminate()
        try:
            gz_proc.wait(timeout=5.0)
        except subprocess.TimeoutExpired:
            gz_proc.kill()


def run_gazebo_loco_batch(
    tag: str,
    wheel_profile: str,
    kinds: list[str],
    params: list[float],
    n_hid: int,
    use_pi_outer: bool,
    v_scale: float,
    pitch_scale: float,
    work_dir: Path,
    *,
    seed: int = 42,
    image: str = DEFAULT_IMAGE,
) -> dict:
    """Run Gazebo Harmonic/DART locomotion batch inside an isolated Podman container."""
    bdir = work_dir / tag
    bdir.mkdir(parents=True, exist_ok=True)
    in_json = bdir / "in.json"
    out_json = bdir / "out.json"
    out_json.unlink(missing_ok=True)
    in_json.write_text(json.dumps({
        "wheel_profile": wheel_profile,
        "kinds": kinds,
        "params": params,
        "n_hid": n_hid,
        "use_pi_outer": use_pi_outer,
        "v_scale": v_scale,
        "pitch_scale": pitch_scale,
        "seed": seed,
    }))
    cname = f"openmbot-loco-{tag}-{os.getpid()}-{int(time.time() * 100) % 100000}"

    cmd = [
        "podman", "run", "--rm", "--name", cname,
        "--security-opt", "label=disable",
        "-e", f"GZ_PARTITION={cname}",
        "-e", "PYTHONPATH=/work",
        "-v", f"{REPO_ROOT}:/work:ro",
        "-v", f"{bdir}:/run_io",
        "-w", "/work",
        image,
        "bash", "-c",
        (
            "source /opt/ros/jazzy/setup.bash && "
            "python3 -m sim.gazebo.train_big_wheel_locomotion "
            "--in-container /run_io/in.json --in-container-out /run_io/out.json"
        ),
    ]
    proc = subprocess.run(cmd, capture_output=True, text=True, timeout=600)
    if proc.returncode != 0 or not out_json.exists():
        raise RuntimeError(f"Gazebo loco container failed ({tag}): rc={proc.returncode}\n{proc.stderr[-800:]}")
    return json.loads(out_json.read_text(encoding="utf-8"))


# ---------------------------------------------------------------------------
# Multi-Scenario Evolution Strategies Trainer
# ---------------------------------------------------------------------------

def train_loco_es(
    pool: ProcessPoolExecutor,
    train_eps: list[LocoEpisode],
    *,
    n_hid: int,
    init_params: np.ndarray,
    gens: int = 34,
    pop: int = 32,
    seed: int = 2026,
    label: str = "LocoES",
) -> dict:
    """Risk-aware (mean + worst-case floor) Evolution Strategies across all 10 scenarios."""
    rng = np.random.default_rng(seed)
    mu = init_params.astype(np.float64).copy()
    dim = len(mu)
    sigma = 0.24 if n_hid == 5 else 0.20
    nc = len(train_eps)

    def _fit(rows: list[dict]) -> float:
        scores = np.array([r["score"] for r in rows], dtype=np.float64)
        full_bonus = 6.0 * float(np.mean([1.0 if r["full_ok"] else 0.0 for r in rows]))
        # Mean + bottom-3 worst-scenario average so no single scenario gets left behind!
        worst3 = float(np.mean(np.sort(scores)[:3]))
        return float(0.75 * np.mean(scores) + 0.25 * worst3 + full_bonus)

    base_rows = list(pool.map(_worker_loco, [(ep, mu.tolist(), n_hid, True, LOCO_V_SCALE, LOCO_PITCH_SCALE) for ep in train_eps]))
    best_p = mu.copy()
    best_fit = _fit(base_rows)
    best_mean = float(np.mean([r["score"] for r in base_rows]))
    best_full = sum(1 for r in base_rows if r["full_ok"])
    print(f"[{label}] init: fit={best_fit:.2f}, mean={best_mean:.2f}, full={best_full}/{nc}", flush=True)

    for g in range(1, gens + 1):
        half = pop // 2
        eps_noise = rng.standard_normal((half, dim))
        cands = [mu]
        for i in range(half):
            cands.append(mu + sigma * eps_noise[i])
            cands.append(mu - sigma * eps_noise[i])

        jobs = [
            (ep, c.tolist(), n_hid, True, LOCO_V_SCALE, LOCO_PITCH_SCALE)
            for c in cands
            for ep in train_eps
        ]
        all_rows = list(pool.map(_worker_loco, jobs))

        fits = np.zeros(len(cands), dtype=np.float64)
        for ci in range(len(cands)):
            sub = all_rows[ci * nc : (ci + 1) * nc]
            fits[ci] = _fit(sub)
            if fits[ci] > best_fit:
                best_fit = float(fits[ci])
                best_p = cands[ci].copy()
                best_mean = float(np.mean([r["score"] for r in sub]))
                best_full = sum(1 for r in sub if r["full_ok"])

        order = np.argsort(fits)[::-1]
        n_elites = max(5, len(cands) // 4)
        wts = np.log(n_elites + 0.5) - np.log(np.arange(1, n_elites + 1))
        wts /= np.sum(wts)
        elite_mean = np.zeros(dim, dtype=np.float64)
        for rank, idx in enumerate(order[:n_elites]):
            elite_mean += wts[rank] * cands[int(idx)]
        mu = 0.65 * elite_mean + 0.35 * best_p
        sigma = max(0.035, sigma * 0.945)

        if g % 4 == 0 or g == gens:
            print(
                f"[{label}] gen {g:2d}/{gens}: best_fit={best_fit:.2f}, mean={best_mean:.2f}, "
                f"full={best_full}/{nc}, sigma={sigma:.3f}",
                flush=True,
            )

    return {
        "n_hid": n_hid,
        "n_params": dim,
        "rodata_bytes": dim * 4,
        "best_fit": round(best_fit, 2),
        "best_train_mean": round(best_mean, 2),
        "best_train_full": f"{best_full}/{nc}",
        "params": [round(float(x), 6) for x in best_p.tolist()],
    }


# ---------------------------------------------------------------------------
# Visual Showcase Video + Keyframes Renderer
# ---------------------------------------------------------------------------

def render_showcase(
    params: list[float],
    n_hid: int,
    out_dir: Path,
    wheel_profile: str = "big_204",
) -> dict[str, str]:
    """Render MP4 clips + 2x3 keyframes PNG for the 6 most dramatic locomotion scenarios."""
    import mujoco
    from PIL import Image, ImageDraw

    out_dir.mkdir(parents=True, exist_ok=True)
    showcase_specs = [
        ("bw_ramp_traverse", "1. Ramp Traverse (7.0 deg Up/Down)", 9.5),
        ("bw_thresholds", "2. Door Thresholds & Cables (14 mm)", 9.0),
        ("bw_fast_sprint_brake", "3. 1.45 m/s Sprint & Emergency Stop", 8.5),
        ("bw_slalom_weave", "4. High-Speed Rollover-Safe Slalom", 9.5),
        ("bw_step_drop", "5. 35 mm Step-Drop Landing Catch", 8.0),
        ("bw_standup_drive", "6. Self-Standup -> Threshold -> Turn", 10.0),
    ]
    width, height = 640, 400
    saved: dict[str, str] = {}
    keyframe_tiles: list[Image.Image] = []

    for kind, title, dur in showcase_specs:
        ep = LocoEpisode(
            name=f"vid_{wheel_profile}_{kind}",
            split="render",
            wheel_profile=wheel_profile,
            kind=kind,
            mu=0.84,
            slope_deg=7.0,
            bump_h_mm=14.0,
            sprint_v_mps=1.45,
            slalom_v_mps=0.92,
            step_drop_mm=35.0,
            duration_s=dur,
            dt=0.002,
            seed=4242,
        )
        mp4_path = out_dir / f"big_wheel_{kind}.mp4"
        frames_rgb: list[np.ndarray] = []

        model, _ = build_loco_mj_model(ep, visuals=True)
        model.vis.global_.offwidth = width
        model.vis.global_.offheight = height
        cam = mujoco.MjvCamera()
        cam.type = mujoco.mjtCamera.mjCAMERA_FREE
        cam.distance = 0.85
        cam.azimuth = 130.0
        cam.elevation = -22.0

        renderer = mujoco.Renderer(model, height=height, width=width)
        try:
            def _on_frame(_m, d, _t, cid):
                pos = d.xpos[cid]
                cam.lookat[:] = (float(pos[0]) + 0.08, float(pos[1]), max(0.11, float(pos[2])))
                renderer.update_scene(d, camera=cam)
                frames_rgb.append(renderer.render().copy())

            res = run_loco_episode(
                ep, params, n_hid,
                use_pi_outer=True, v_scale=LOCO_V_SCALE, pitch_scale=LOCO_PITCH_SCALE,
                visuals=True, frame_cb=_on_frame,
            )
        finally:
            renderer.close()

        # Encode MP4 via ffmpeg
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
            for fr in frames_rgb:
                ff.stdin.write(fr.tobytes())
            ff.stdin.close()
            ff.wait(timeout=60)
        saved[kind] = str(mp4_path)

        # Pick action keyframe (~45% into episode) for 2x3 contact sheet
        if frames_rgb:
            idx_k = int(len(frames_rgb) * (0.48 if kind != "bw_standup_drive" else 0.35))
            im = Image.fromarray(frames_rgb[min(idx_k, len(frames_rgb) - 1)])
            draw = ImageDraw.Draw(im)
            draw.rectangle([(0, 0), (width, 32)], fill=(15, 22, 30))
            badge = f"{title}  |  surv={res['surv_pct']:.0f}%  v_pk={res['peak_v_mps']:.2f}m/s  x={res['final_x_m']:.2f}m"
            draw.text((10, 8), badge, fill=(240, 248, 255))
            keyframe_tiles.append(im)

    if len(keyframe_tiles) == 6:
        grid = Image.new("RGB", (width * 3, height * 2), (12, 16, 22))
        for idx, tile in enumerate(keyframe_tiles):
            grid.paste(tile, ((idx % 3) * width, (idx // 3) * height))
        grid_path = out_dir / "big_wheel_locomotion_keyframes.png"
        grid.save(grid_path)
        saved["keyframes"] = str(grid_path)

    return saved


# ---------------------------------------------------------------------------
# Main CLI Entry Point
# ---------------------------------------------------------------------------

def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--workers", type=int, default=max(2, min(12, multiprocessing.cpu_count())))
    ap.add_argument("--gens", type=int, default=32)
    ap.add_argument("--pop", type=int, default=32)
    ap.add_argument("--baseline-only", action="store_true")
    ap.add_argument("--eval-saved", type=Path, default=None)
    ap.add_argument("--skip-gazebo", action="store_true")
    ap.add_argument("--render-dir", type=Path, default=None)
    ap.add_argument("--out", type=Path, default=Path("/tmp/big_wheel_locomotion.json"))
    ap.add_argument("--in-container", type=Path, default=None)
    ap.add_argument("--in-container-out", type=Path, default=None)
    args = ap.parse_args()

    if args.in_container is not None:
        cfg = json.loads(args.in_container.read_text(encoding="utf-8"))
        wdir = args.in_container.parent / "sdfs"
        wdir.mkdir(parents=True, exist_ok=True)
        durs = {
            "bw_ramp_traverse": 9.5, "bw_thresholds": 9.0, "bw_fast_sprint_brake": 8.5,
            "bw_slalom_weave": 9.5, "bw_reverse_shuttle": 9.5, "bw_split_mu_ice": 8.5,
            "bw_rough_washboard": 9.0, "bw_step_drop": 8.0, "bw_heavy_shove": 8.0,
            "bw_standup_drive": 10.0,
        }
        rows = []
        for kind in cfg["kinds"]:
            ep = LocoEpisode(
                name=f"gz_{cfg['wheel_profile']}_{kind}",
                split="gz",
                wheel_profile=cfg["wheel_profile"],
                kind=kind,
                duration_s=durs[kind],
                seed=int(cfg.get("seed", 42)),
            )
            rows.append(_run_gz_loco_in_container(
                ep, cfg["params"], int(cfg["n_hid"]),
                bool(cfg["use_pi_outer"]), float(cfg["v_scale"]), float(cfg.get("pitch_scale", LOCO_PITCH_SCALE)), wdir,
            ))
        out = {
            "wheel_profile": cfg["wheel_profile"],
            "rows": rows,
            "mean_surv_pct": round(float(np.mean([r["surv_pct"] for r in rows])), 1),
            "full_survived": f"{sum(1 for r in rows if r['survived_full'])}/{len(rows)}",
        }
        assert args.in_container_out is not None
        args.in_container_out.write_text(json.dumps(out, indent=2))
        return 0

    t0 = time.monotonic()
    train_eps, held_eps, dt1_eps = build_loco_suites()
    pr271_p67 = pr271_big_wheel_params()

    if args.eval_saved is not None:
        saved_rep = json.loads(args.eval_saved.read_text(encoding="utf-8"))
        tr_hid5 = saved_rep["trained"]["loco_hid5_268B"]
        tr_hid8 = saved_rep["trained"]["loco_hid8_424B"]
        candidates = {
            "pr271_old_outer": (pr271_p67.tolist(), 5, False, 1.0, 0.55, 268),
            "pr271_pi_outer": (pr271_p67.tolist(), 5, True, 1.0, 0.55, 268),
            "loco_hid5_268B": (tr_hid5["params"], 5, True, LOCO_V_SCALE, LOCO_PITCH_SCALE, 268),
            "loco_hid8_424B": (tr_hid8["params"], 8, True, LOCO_V_SCALE, LOCO_PITCH_SCALE, 424),
        }
        mj_eval: dict[str, dict] = {}
        ctx = multiprocessing.get_context("fork")
        with ProcessPoolExecutor(max_workers=args.workers, mp_context=ctx) as pool:
            print("=== 4. Disjoint Held-Out MuJoCo (20 eps) + dt=1ms (10 eps) ===", flush=True)
            for name, (p, nh, use_pi, vs, ps, nbytes) in candidates.items():
                ho_rows = list(pool.map(_worker_loco, [(ep, p, nh, use_pi, vs, ps) for ep in held_eps]))
                dt_rows = list(pool.map(_worker_loco, [(ep, p, nh, use_pi, vs, ps) for ep in dt1_eps]))
                ho_sum = summarize_loco_rows(ho_rows)
                dt_sum = summarize_loco_rows(dt_rows)
                mj_eval[name] = {"rodata_bytes": nbytes, "n_hid": nh, "held_out": ho_sum, "dt1ms": dt_sum}
                print(
                    f"  {name:18s} ({nbytes:3d} B): held={ho_sum['mean_score']:5.2f} (surv={ho_sum['mean_surv_pct']:5.1f}%, "
                    f"full={ho_sum['full_ok']:5s}) | dt1ms={dt_sum['mean_score']:5.2f} ({dt_sum['full_ok']})",
                    flush=True,
                )
    else:
        ctx = multiprocessing.get_context("fork")
        with ProcessPoolExecutor(max_workers=args.workers, mp_context=ctx) as pool:
            print("=== 1. Evaluating PR #271 Baseline Across All 10 Locomotion Scenarios ===", flush=True)
            b_old_ho = summarize_loco_rows(list(pool.map(_worker_loco, [(ep, pr271_p67.tolist(), 5, False, 1.0, 0.55) for ep in held_eps])))
            b_pi_ho = summarize_loco_rows(list(pool.map(_worker_loco, [(ep, pr271_p67.tolist(), 5, True, 1.0, 0.55) for ep in held_eps])))
            print(f"  PR #271 + old P outer  (held_out): mean={b_old_ho['mean_score']:.2f}, surv={b_old_ho['mean_surv_pct']:.1f}%, full={b_old_ho['full_ok']}", flush=True)
            print(f"  PR #271 + PI/roll outer(held_out): mean={b_pi_ho['mean_score']:.2f}, surv={b_pi_ho['mean_surv_pct']:.1f}%, full={b_pi_ho['full_ok']}", flush=True)
            for k in SCENARIO_KINDS:
                r0 = b_old_ho["by_kind"][k]
                r1 = b_pi_ho["by_kind"][k]
                print(f"    {k:22s}: old={r0['score']:5.1f} ({r0['full_ok']})  ->  pi_outer={r1['score']:5.1f} ({r1['full_ok']})", flush=True)

            if args.baseline_only:
                args.out.write_text(json.dumps({"pr271_old_outer": b_old_ho, "pr271_pi_outer": b_pi_ho}, indent=2))
                return 0

            print("\n=== 2. Training 10 -> 5 -> 2 (67p / 268 B) Multi-Scenario Policy ===", flush=True)
            tr_hid5 = train_loco_es(
                pool, train_eps, n_hid=5, init_params=rescale_pr271_for_loco(pr271_p67),
                gens=args.gens, pop=args.pop, seed=3001, label="loco_hid5_268B",
            )

            print("\n=== 3. Training 10 -> 8 -> 2 (106p / 424 B) Multi-Scenario Policy ===", flush=True)
            tr_hid8 = train_loco_es(
                pool, train_eps, n_hid=8, init_params=embed_hid5_into_hid8(np.asarray(tr_hid5["params"], dtype=np.float64)),
                gens=args.gens, pop=args.pop, seed=3002, label="loco_hid8_424B",
            )

            # Evaluate all candidates on disjoint held-out MuJoCo + dt=1ms
            candidates = {
                "pr271_old_outer": (pr271_p67.tolist(), 5, False, 1.0, 0.55, 268),
                "pr271_pi_outer": (pr271_p67.tolist(), 5, True, 1.0, 0.55, 268),
                "loco_hid5_268B": (tr_hid5["params"], 5, True, LOCO_V_SCALE, LOCO_PITCH_SCALE, 268),
                "loco_hid8_424B": (tr_hid8["params"], 8, True, LOCO_V_SCALE, LOCO_PITCH_SCALE, 424),
            }
            mj_eval: dict[str, dict] = {}
            print("\n=== 4. Disjoint Held-Out MuJoCo (20 eps) + dt=1ms (10 eps) ===", flush=True)
            for name, (p, nh, use_pi, vs, ps, nbytes) in candidates.items():
                ho_rows = list(pool.map(_worker_loco, [(ep, p, nh, use_pi, vs, ps) for ep in held_eps]))
                dt_rows = list(pool.map(_worker_loco, [(ep, p, nh, use_pi, vs, ps) for ep in dt1_eps]))
                ho_sum = summarize_loco_rows(ho_rows)
                dt_sum = summarize_loco_rows(dt_rows)
                mj_eval[name] = {"rodata_bytes": nbytes, "n_hid": nh, "held_out": ho_sum, "dt1ms": dt_sum}
                print(
                    f"  {name:18s} ({nbytes:3d} B): held={ho_sum['mean_score']:5.2f} (surv={ho_sum['mean_surv_pct']:5.1f}%, "
                    f"full={ho_sum['full_ok']:5s}) | dt1ms={dt_sum['mean_score']:5.2f} ({dt_sum['full_ok']})",
                    flush=True,
                )

    # Zero-Shot Real Gazebo Harmonic/DART validation across ALL 10 scenarios on BOTH wheel sizes!
    gz_eval: dict[str, Any] = {}
    if not args.skip_gazebo:
        print("\n=== 5. Zero-Shot Real Gazebo Harmonic/DART Validation (All 10 Scenarios x 2 Wheels) ===", flush=True)
        gz_work = args.out.parent / "gz_bw_loco_work"
        gz_work.mkdir(parents=True, exist_ok=True)
        gz_kinds_all = list(SCENARIO_KINDS)
        gz_jobs = []
        for name in ("pr271_old_outer", "loco_hid5_268B", "loco_hid8_424B"):
            p, nh, use_pi, vs, ps, _ = candidates[name]
            for wp in ("big_204", "big_220"):
                gz_jobs.append((name, wp, "a", gz_kinds_all[:5], p, nh, use_pi, vs, ps))
                gz_jobs.append((name, wp, "b", gz_kinds_all[5:], p, nh, use_pi, vs, ps))

        raw_gz: dict[str, list[dict]] = {n: [] for n in ("pr271_old_outer", "loco_hid5_268B", "loco_hid8_424B")}
        with ThreadPoolExecutor(max_workers=4) as tpool:
            futs = {
                tpool.submit(
                    run_gazebo_loco_batch,
                    f"{name}_{wp}_{part}", wp, ks, p, nh, use_pi, vs, ps, gz_work,
                ): (name, wp, part)
                for (name, wp, part, ks, p, nh, use_pi, vs, ps) in gz_jobs
            }
            for fut in as_completed(futs):
                name, wp, part = futs[fut]
                res = fut.result()
                raw_gz[name].extend(res["rows"])
                print(
                    f"  [Gazebo] {name:16s} {wp} ({part}): surv={res['mean_surv_pct']:5.1f}% full={res['full_survived']}",
                    flush=True,
                )

        for name, rows in raw_gz.items():
            gz_eval[name] = {
                "n_episodes": len(rows),
                "mean_surv_pct": round(float(np.mean([r["surv_pct"] for r in rows])), 1),
                "mean_upright_pct": round(float(np.mean([r["upright_pct"] for r in rows])), 1),
                "full_survived": f"{sum(1 for r in rows if r['survived_full'])}/{len(rows)}",
                "rows": sorted(rows, key=lambda r: (r["wheel_profile"], SCENARIO_KINDS.index(r["kind"]))),
            }
            print(
                f"  => Gazebo TOTAL {name:16s}: surv={gz_eval[name]['mean_surv_pct']:5.1f}%, "
                f"upright={gz_eval[name]['mean_upright_pct']:5.1f}%, full={gz_eval[name]['full_survived']}",
                flush=True,
            )

    # Pick winner (prefer Gazebo full_survived -> Gazebo mean_surv_pct -> MuJoCo held_out mean_score -> smaller bytes)
    def _rank_key(nm: str) -> tuple:
        g_full = sum(1 for r in gz_eval.get(nm, {}).get("rows", []) if r["survived_full"]) if nm in gz_eval else 0
        g_surv = gz_eval.get(nm, {}).get("mean_surv_pct", 0.0) if nm in gz_eval else 0.0
        m_full = int(mj_eval[nm]["held_out"]["full_ok"].split("/")[0])
        m_score = mj_eval[nm]["held_out"]["mean_score"]
        nbytes = mj_eval[nm]["rodata_bytes"]
        return (g_full, g_surv, m_full, m_score, -nbytes)

    winner = max(("loco_hid5_268B", "loco_hid8_424B"), key=_rank_key)
    win_p, win_nh, _, _, _, _ = candidates[winner]

    renders: dict[str, str] = {}
    if args.render_dir is not None:
        print(f"\n=== 6. Rendering Showcase Videos for Winner ({winner}) ===", flush=True)
        renders = render_showcase(win_p, win_nh, args.render_dir)
        print("  Rendered:", renders, flush=True)

    report = {
        "winner": winner,
        "elapsed_s": round(time.monotonic() - t0, 1),
        "trained": {"loco_hid5_268B": tr_hid5, "loco_hid8_424B": tr_hid8},
        "mujoco_eval": mj_eval,
        "gazebo_eval": gz_eval,
        "renders": renders,
    }
    args.out.parent.mkdir(parents=True, exist_ok=True)
    args.out.write_text(json.dumps(report, indent=2), encoding="utf-8")
    print(f"\nSaved complete report -> {args.out} ({report['elapsed_s']}s)", flush=True)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
