"""Closed-loop MuJoCo SLAM + Navigation + 6D Impact Arena & Systematic Tuning Harness (Refs #127).

Runs the canonical stock mBot2 robot (:func:`sim.mujoco.robot_model.stock_model`) inside
closed-loop MuJoCo navigation rooms combining:
  * **Ultrasonic sonar (`32 Hz`, `±15°` cone via `mujoco.mj_ray` from `sonar_link`)** —
    naturally shoots over low floor curbs (`z <= 0.036 m`) and misses side pillars outside
    the narrow forward cone.
  * **Stock 200 Hz `±8 g` IMU + 50 Hz quantized wheel encoders + streaming acoustics**
    conditioned via :class:`openmbot.impact_sensor_model.MeasurementConditionedSensorModel`
    (zero privileged MuJoCo contact ground truth or true robot pose ever reaches the
    estimator, SLAM, or navigation planner).
  * **Online causal 200 ms rolling ring buffer + lightweight trigger** invoking fitted
    ``H0.1`` / ``H0.3`` / ``H0.4`` 6D impact estimators (trained strictly on independent
    :mod:`sim.mujoco.impact_scaling_benchmark` data, never on navigation rooms).
  * **Closed-loop `H7` fusion:** :meth:`GroundESKF.observe_impact_event`,
    :meth:`GridSlam.observe_impact_event`, :class:`SweepPlanner`, :class:`InflatedGrid`,
    A* :func:`openmbot.nav.planner.plan`, and :class:`WaypointController`.

Supports matched ablations across four system modes:
  1. ``baseline_no_impact`` — sonar + odometry + SLAM + A* only.
  2. ``naive_bump_always_wall`` — treats every detected impact as a permanent wall
     (no 6D self-vs-external origin classification).
  3. ``default_h7`` — ``H0.1``/``H0.3`` + ``H7`` ESKF/SLAM with untuned defaults.
  4. ``tuned_h7`` — best configuration selected strictly on training rooms and evaluated
     untouched on disjoint held-out rooms + ``dt = 0.001 s`` convergence check.

Strictly simulation-only evaluation; zero physical motor actuation.
"""
from __future__ import annotations

import argparse
from concurrent.futures import ProcessPoolExecutor
from dataclasses import asdict, dataclass, replace
import json
import math
import multiprocessing
from pathlib import Path
from typing import Mapping, Sequence
import xml.etree.ElementTree as ET

import mujoco
import numpy as np

from openmbot.ground_eskf import GroundESKF, WheelFusionTuning
from openmbot.impact_6d import MBot2RigidBody, WindowConfig, compute_motion_residuals
from openmbot.impact_h0_variants import build_h0_variant
from openmbot.impact_sensor_model import (
    ContactForceChannel,
    ContactTrace,
    MeasurementConditionedSensorModel,
)
from openmbot.model import mbot2_spec as spec
from openmbot.nav.control import ControlLimits, WaypointController, clamp, wrap
from openmbot.nav.grid import InflatedGrid
from openmbot.nav.planner import path_blocked, plan
from openmbot.probabilistic_map import EvidentialSonarMap, ForwardModelEMMap, extract_clear_path_view
from openmbot.slam import GridSlam, Noise, SweepPlanner
from openmbot.sparse_map import BEAM_HALF_RAD, MAX_RANGE_M, SparseMap
from sim.mujoco.impact_scaling_benchmark import generate_continuous_contact_dataset
from sim.mujoco.robot_model import node, stock_model


_WHEEL_CASTER_GEOMS = frozenset({"left_tread", "right_tread", "caster_contact"})
_FLOOR_GEOMS = frozenset({"floor"})
_SONAR_XYZ = tuple(float(v) for v in spec.FRAME["sonar_link"].xyz)


# ------------------------------------------------------------------ Scenario & Tuning Configs


@dataclass(frozen=True)
class NavArenaScenario:
    """Declarative closed-loop MuJoCo SLAM + navigation + impact scenario."""

    name: str
    split: str                                     # "train" | "held_out"
    scenario_kind: str                             # "low_curb_blind_spot" | "side_pillar_slalom" | "external_strike_transit" | "hard_brake_distractor"
    room_bounds: tuple[float, float, float, float] = (-0.90, 2.20, -1.10, 1.10)  # (x0, x1, y0, y1)
    start_xyyaw: tuple[float, float, float] = (0.0, 0.0, 0.0)
    goals: tuple[tuple[float, float], ...] = ((1.35, 0.0),)
    # Low blind-spot curbs: list of (cx, cy, hx, hy, height_m)
    low_curbs: tuple[tuple[float, float, float, float, float], ...] = ()
    # Tall sonar-visible pillars/walls: list of (cx, cy, hx, hy, height_m)
    pillars: tuple[tuple[float, float, float, float, float], ...] = ()
    # Optional dynamic moving external striker: (trigger_t_s, side_sign (+1 left / -1 right), speed_mps, mass_kg)
    external_strike: tuple[float, float, float, float] | None = None
    # Optional non-contact acoustic distractor timestamps (s)
    acoustic_distractor_times_s: tuple[float, ...] = ()
    # Optional scripted abrupt brake/turn timestamp (s) for negative control
    forced_brake_time_s: float | None = None
    wheel_scale_err: float = 1.03
    gyro_bias_rps: float = 0.006
    duration_s: float = 16.0
    dt: float = 0.002
    seed: int = 127


@dataclass(frozen=True)
class SlamNavTuningConfig:
    """Tunable H0 + GroundESKF + GridSlam + tactile navigation parameters."""

    name: str = "default_h7"
    mode: str = "h7_impact"                        # "baseline_no_impact" | "naive_bump_always_wall" | "h7_impact"
    estimator_variant: str = "H0.1"                # "H0.1" | "H0.3" | "H0.4"
    # Lightweight causal trigger (runs at 50 Hz over rolling 200 ms DLPF-filtered stock-sensor ring)
    trigger_accel_mps2: float = 9.5
    trigger_sustained_mps2: float = 5.5
    trigger_cooldown_s: float = 0.65
    post_trigger_wait_s: float = 0.045             # causal post-impact window before H0 evaluation
    # GroundESKF.observe_impact_event parameters
    min_confidence: float = 0.52
    eskf_max_pos_std_m: float = 0.12
    eskf_max_yaw_std_rad: float = 0.22
    wheel_suppress_s: float = 0.25
    # GridSlam.observe_impact_event parameters
    occ_log_odds: float = 0.85
    pos_inflate_m: float = 0.06
    yaw_inflate_rad: float = 0.12
    refractory_s: float = 0.35
    # SweepPlanner relocalization thresholds
    sweep_sigma_m: float = 0.055
    sweep_sigma_yaw_deg: float = 4.5
    # Tactile nav marking & escape recovery
    tactile_mark_radius_m: float = 0.14
    escape_backoff_s: float = 0.70
    escape_turn_s: float = 0.75
    escape_backoff_mps: float = -0.16
    escape_turn_rps: float = 1.05
    # Virtual-bumper navigation & active perception upgrades
    normal_guided_escape: bool = False
    prob_weighted_stamping: bool = False
    look_where_you_bumped: bool = False
    # Probabilistic sonar mapper backend: "sparse_default" | "sparse_tuned" | "evidential_ds" | "forward_em" | "forward_em_v1"
    mapper_mode: str = "sparse_default"
    # Steer escape turns toward the farthest verified clear-path corridor from PolarClearPathView
    clear_path_escape: bool = False
    # GridSlam particle count
    particles: int = 40


def tuned_h7_config(*, particles: int = 40) -> SlamNavTuningConfig:
    """Return the MuJoCo-tuned H0.4 + H7 ESKF/SLAM + tactile nav configuration (Refs #127).

    Selected strictly on ``default_train_scenarios()`` (candidate ``c8_h04_conf50_trig95_r16``)
    and validated untouched on ``default_held_out_scenarios()`` (100% goal completion, 0 phantom
    walls, -38.7% SLAM XY RMSE vs baseline, 100% dt=0.001 s convergence).
    """
    return SlamNavTuningConfig(
        name="tuned_h7",
        mode="h7_impact",
        estimator_variant="H0.4",
        trigger_accel_mps2=9.5,
        trigger_sustained_mps2=5.5,
        trigger_cooldown_s=0.65,
        post_trigger_wait_s=0.045,
        min_confidence=0.50,
        eskf_max_pos_std_m=0.12,
        eskf_max_yaw_std_rad=0.22,
        wheel_suppress_s=0.30,
        occ_log_odds=1.00,
        pos_inflate_m=0.07,
        yaw_inflate_rad=0.14,
        refractory_s=0.35,
        sweep_sigma_m=0.055,
        sweep_sigma_yaw_deg=4.5,
        tactile_mark_radius_m=0.14,
        escape_backoff_s=0.70,
        escape_turn_s=0.80,
        escape_backoff_mps=-0.16,
        escape_turn_rps=1.05,
        normal_guided_escape=False,
        particles=particles,
    )


def default_train_scenarios() -> tuple[NavArenaScenario, ...]:
    """Four canonical training arenas spanning blind-spot curbs, side pillars, external strikes, and braking negatives."""
    return (
        NavArenaScenario(
            name="train_low_curb_center",
            split="train",
            scenario_kind="low_curb_blind_spot",
            start_xyyaw=(0.0, 0.0, 0.0),
            goals=((1.25, 0.0),),
            # Low 3.2 cm curb blocks straight path y in [-0.30, +0.30]; clear passage at |y| > 0.45
            low_curbs=((0.58, 0.0, 0.035, 0.30, 0.032),),
            wheel_scale_err=1.03,
            gyro_bias_rps=0.006,
            duration_s=18.0,
            seed=101,
        ),
        NavArenaScenario(
            name="train_side_pillar_slalom",
            split="train",
            scenario_kind="side_pillar_slalom",
            start_xyyaw=(0.0, -0.35, 0.0),
            goals=((0.55, -0.35), (1.20, 0.35)),
            # Tall pillar + low cheek bar near corner so turning clips the blind spot
            pillars=((0.72, 0.08, 0.05, 0.05, 0.16),),
            low_curbs=((0.62, -0.02, 0.04, 0.14, 0.032),),
            wheel_scale_err=1.03,
            gyro_bias_rps=-0.005,
            duration_s=18.0,
            seed=102,
        ),
        NavArenaScenario(
            name="train_external_strike_open",
            split="train",
            scenario_kind="external_strike_transit",
            start_xyyaw=(0.0, 0.0, 0.0),
            goals=((1.30, 0.0),),
            # Moving 0.32 kg external sphere strikes laterally from the left at t=2.2 s
            external_strike=(2.2, 1.0, 1.85, 0.32),
            wheel_scale_err=1.025,
            gyro_bias_rps=0.006,
            duration_s=18.0,
            seed=103,
        ),
        NavArenaScenario(
            name="train_hard_brake_distractor",
            split="train",
            scenario_kind="hard_brake_distractor",
            start_xyyaw=(0.0, 0.0, 0.0),
            goals=((0.60, 0.0), (1.15, 0.40)),
            acoustic_distractor_times_s=(2.0, 4.2),
            forced_brake_time_s=1.8,
            wheel_scale_err=1.02,
            gyro_bias_rps=0.005,
            duration_s=14.0,
            seed=104,
        ),
        NavArenaScenario(
            name="train_rear_bump_alcove",
            split="train",
            scenario_kind="rear_bump_reversing",
            start_xyyaw=(0.0, 0.0, 0.0),
            goals=((1.20, 0.35),),
            # Front low curb forces escape backoff into a low rear curb behind start (outside forward sonar)
            low_curbs=((0.48, 0.0, 0.035, 0.28, 0.032), (-0.18, 0.0, 0.035, 0.32, 0.032)),
            wheel_scale_err=1.03,
            gyro_bias_rps=0.005,
            duration_s=18.0,
            seed=105,
        ),
        NavArenaScenario(
            name="train_sustained_push_transit",
            split="train",
            scenario_kind="sustained_push_transit",
            start_xyyaw=(0.0, 0.0, 0.0),
            goals=((1.25, 0.0),),
            # Heavier, slower pusher body (0.65 kg @ 1.15 m/s) creates longer-duration lateral shove
            external_strike=(2.4, 1.0, 1.15, 0.65),
            wheel_scale_err=1.03,
            gyro_bias_rps=-0.006,
            duration_s=18.0,
            seed=106,
        ),
    )


def default_held_out_scenarios() -> tuple[NavArenaScenario, ...]:
    """Disjoint held-out arenas with altered obstacle layouts, opposite strike side, and unseen seeds."""
    return (
        NavArenaScenario(
            name="heldout_low_curb_offset",
            split="held_out",
            scenario_kind="low_curb_blind_spot",
            start_xyyaw=(0.0, 0.05, 0.0),
            goals=((1.30, -0.05),),
            low_curbs=((0.64, -0.06, 0.035, 0.28, 0.030),),
            wheel_scale_err=0.97,
            gyro_bias_rps=-0.007,
            duration_s=18.0,
            seed=201,
        ),
        NavArenaScenario(
            name="heldout_side_pillar_mirror",
            split="held_out",
            scenario_kind="side_pillar_slalom",
            start_xyyaw=(0.0, 0.35, 0.0),
            goals=((0.55, 0.35), (1.20, -0.35)),
            pillars=((0.74, -0.10, 0.05, 0.05, 0.16),),
            low_curbs=((0.62, 0.04, 0.04, 0.14, 0.032),),
            wheel_scale_err=1.04,
            gyro_bias_rps=0.007,
            duration_s=18.0,
            seed=202,
        ),
        NavArenaScenario(
            name="heldout_external_strike_right",
            split="held_out",
            scenario_kind="external_strike_transit",
            start_xyyaw=(0.0, 0.0, 0.0),
            goals=((1.30, 0.05),),
            # Strike from right side at t=2.6 s with different mass/speed
            external_strike=(2.6, -1.0, 1.95, 0.34),
            wheel_scale_err=0.975,
            gyro_bias_rps=-0.006,
            duration_s=18.0,
            seed=203,
        ),
        NavArenaScenario(
            name="heldout_hard_brake_distractor",
            split="held_out",
            scenario_kind="hard_brake_distractor",
            start_xyyaw=(0.0, 0.0, 0.0),
            goals=((0.55, 0.0), (1.10, -0.42)),
            acoustic_distractor_times_s=(1.6, 3.8),
            forced_brake_time_s=2.1,
            wheel_scale_err=0.98,
            gyro_bias_rps=-0.006,
            duration_s=14.0,
            seed=204,
        ),
        NavArenaScenario(
            name="heldout_rear_bump_alcove",
            split="held_out",
            scenario_kind="rear_bump_reversing",
            start_xyyaw=(0.0, 0.0, 0.0),
            goals=((1.22, -0.35),),
            low_curbs=((0.52, 0.0, 0.035, 0.28, 0.030), (-0.20, 0.0, 0.035, 0.32, 0.030)),
            wheel_scale_err=0.97,
            gyro_bias_rps=-0.005,
            duration_s=18.0,
            seed=205,
        ),
        NavArenaScenario(
            name="heldout_sustained_push_right",
            split="held_out",
            scenario_kind="sustained_push_transit",
            start_xyyaw=(0.0, 0.0, 0.0),
            goals=((1.25, -0.05),),
            external_strike=(2.5, -1.0, 1.18, 0.68),
            wheel_scale_err=0.975,
            gyro_bias_rps=0.006,
            duration_s=18.0,
            seed=206,
        ),
    )


def generate_procedural_hard_scenarios(
    seeds: Sequence[int],
    *,
    split: str = "held_out",
    dt: float = 0.002,
) -> tuple[NavArenaScenario, ...]:
    """Generate seeded, randomized hard MuJoCo mazes and combined-stress arenas.

    Each seed produces 4 distinct hard randomized scenarios with guaranteed >= 0.55 m
    corridor clearance for the 0.17 m stock mBot2 chassis, randomized wall/curb geometry,
    odometry scale error, gyro bias, and external disturbances:
      1. ``procedural_maze_blind_shortcut``: 2-baffle S/Z maze with sonar-visible tall
         walls plus randomized sonar-invisible low curbs blocking shortcut gaps.
      2. ``procedural_maze_under_attack``: Randomized maze + blind-spot low curb AND
         an unexpected moving strike or heavy sustained push + acoustic & braking
         distractors in the same episode (ultimate zero-phantom stress test).
      3. ``procedural_dead_end_trap``: Randomized U-shaped blind-spot low-curb alcove
         (front + side cheek + rear low curb) plus exterior pillars.
      4. ``procedural_slalom_gauntlet``: Multi-waypoint randomized slalom combining
         staggered tall pillars, staggered low curbs, and braking/acoustic distractors.
    """
    out: list[NavArenaScenario] = []
    for base_seed in seeds:
        rng = np.random.default_rng(int(base_seed) * 1009 + 17)

        def _rand_odom() -> tuple[float, float]:
            w_err = float(rng.uniform(0.965, 1.045))
            g_bias = float(rng.uniform(-0.010, 0.010))
            return round(w_err, 4), round(g_bias, 5)

        # 1. Randomized 2-baffle S/Z maze with sonar-invisible low-curb shortcut blockers
        flip1 = 1.0 if float(rng.random()) < 0.5 else -1.0
        b1_x = round(float(rng.uniform(0.58, 0.76)), 3)
        b2_x = round(float(rng.uniform(1.36, 1.56)), 3)
        curb_h1 = round(float(rng.uniform(0.029, 0.034)), 3)
        curb_h2 = round(float(rng.uniform(0.029, 0.034)), 3)
        start_y1 = round(float(rng.uniform(-0.12, 0.12)), 3)
        start_yaw1 = round(float(rng.uniform(-0.22, 0.22)), 3)
        goal_y1 = round(float(flip1 * rng.uniform(0.45, 0.68)), 3)
        w1, g1 = _rand_odom()
        # Tall baffle 1 blocks one half (leaving >= 0.72 m passage on -flip1 side);
        # low blind-spot curb blocks the direct straight-ahead edge near y=0;
        # tall baffle 2 blocks the opposite side forcing an S-turn around both baffles.
        maze_pillars_1 = (
            (b1_x, round(flip1 * 0.44, 3), 0.04, 0.46, 0.18),
            (b2_x, round(-flip1 * 0.40, 3), 0.04, 0.50, 0.18),
        )
        maze_curbs_1 = (
            (round(b1_x - 0.14, 3), round(-flip1 * 0.08, 3), 0.035, 0.24, curb_h1),
            (round(b2_x - 0.12, 3), round(flip1 * 0.12, 3), 0.035, 0.20, curb_h2),
        )
        out.append(
            NavArenaScenario(
                name=f"{split}_maze_blind_s{base_seed}",
                split=split,
                scenario_kind="procedural_maze_blind_shortcut",
                room_bounds=(-0.55, 2.35, -1.15, 1.15),
                start_xyyaw=(0.0, start_y1, start_yaw1),
                goals=(
                    (round(0.5 * (b1_x + b2_x), 3), round(-flip1 * 0.56, 3)),
                    (round(b2_x + 0.48, 3), goal_y1),
                ),
                low_curbs=maze_curbs_1,
                pillars=maze_pillars_1,
                wheel_scale_err=w1,
                gyro_bias_rps=g1,
                duration_s=38.0,
                dt=dt,
                seed=int(base_seed) * 10 + 1,
            )
        )

        # 2. Randomized Maze Under Attack: baffle + blind-spot low curb + external strike OR sustained push + distractors
        flip2 = 1.0 if float(rng.random()) < 0.5 else -1.0
        is_sust_push = bool(int(base_seed) % 2 == 0)
        b_x = round(float(rng.uniform(0.95, 1.15)), 3)
        curb_x = round(float(rng.uniform(0.70, 0.84)), 3)
        curb_y = round(float(flip2 * rng.uniform(0.02, 0.14)), 3)
        strike_t = round(float(rng.uniform(1.85, 2.55)), 2)
        strike_side = 1.0 if float(rng.random()) < 0.5 else -1.0
        strike_speed = round(float(rng.uniform(1.10, 1.28) if is_sust_push else rng.uniform(1.70, 2.05)), 2)
        strike_mass = round(float(rng.uniform(0.58, 0.72) if is_sust_push else rng.uniform(0.28, 0.38)), 2)
        w2, g2 = _rand_odom()
        out.append(
            NavArenaScenario(
                name=f"{split}_maze_attack_s{base_seed}",
                split=split,
                scenario_kind="procedural_maze_under_attack",
                room_bounds=(-0.55, 2.25, -1.15, 1.15),
                start_xyyaw=(0.0, 0.0, round(float(rng.uniform(-0.15, 0.15)), 3)),
                goals=((round(b_x + 0.62, 3), round(-flip2 * rng.uniform(0.35, 0.55), 3)),),
                low_curbs=((curb_x, curb_y, 0.035, 0.25, round(float(rng.uniform(0.029, 0.034)), 3)),),
                pillars=((b_x, round(flip2 * 0.48, 3), 0.04, 0.44, 0.18),),
                external_strike=(strike_t, strike_side, strike_speed, strike_mass),
                acoustic_distractor_times_s=(round(strike_t + 2.4, 2), round(strike_t + 5.1, 2)),
                forced_brake_time_s=round(strike_t + 3.6, 2),
                wheel_scale_err=w2,
                gyro_bias_rps=g2,
                duration_s=30.0,
                dt=dt,
                seed=int(base_seed) * 10 + 2,
            )
        )

        # 3. Randomized Blind-Spot Dead-End U-Trap (front curb + side cheek + rear curb + tall exterior pillar)
        flip3 = 1.0 if float(rng.random()) < 0.5 else -1.0
        front_x = round(float(rng.uniform(0.46, 0.58)), 3)
        rear_x = round(float(rng.uniform(-0.26, -0.20)), 3)
        cheek_y = round(float(flip3 * rng.uniform(0.28, 0.34)), 3)
        curb_h3 = round(float(rng.uniform(0.029, 0.033)), 3)
        w3, g3 = _rand_odom()
        out.append(
            NavArenaScenario(
                name=f"{split}_dead_end_trap_s{base_seed}",
                split=split,
                scenario_kind="procedural_dead_end_trap",
                room_bounds=(-0.75, 2.05, -1.15, 1.15),
                start_xyyaw=(0.0, 0.0, round(float(rng.uniform(-0.15, 0.15)), 3)),
                goals=((round(float(rng.uniform(1.18, 1.38)), 3), round(-flip3 * rng.uniform(0.35, 0.52), 3)),),
                low_curbs=(
                    (front_x, 0.0, 0.035, 0.30, curb_h3),
                    (round(0.5 * (front_x + 0.14), 3), cheek_y, 0.22, 0.035, curb_h3),
                    (rear_x, 0.0, 0.035, 0.28, curb_h3),
                ),
                pillars=((round(front_x + 0.36, 3), round(flip3 * 0.55, 3), 0.05, 0.05, 0.18),),
                wheel_scale_err=w3,
                gyro_bias_rps=g3,
                duration_s=24.0,
                dt=dt,
                seed=int(base_seed) * 10 + 3,
            )
        )

        # 4. Randomized Slalom Gauntlet (multi-waypoint staggered pillars + staggered blind curbs + brake/audio distractor)
        flip4 = 1.0 if float(rng.random()) < 0.5 else -1.0
        p1_x = round(float(rng.uniform(0.58, 0.72)), 3)
        p2_x = round(float(rng.uniform(1.22, 1.38)), 3)
        c1_x = round(float(rng.uniform(0.42, 0.54)), 3)
        c2_x = round(float(rng.uniform(0.95, 1.12)), 3)
        w4, g4 = _rand_odom()
        out.append(
            NavArenaScenario(
                name=f"{split}_slalom_gauntlet_s{base_seed}",
                split=split,
                scenario_kind="procedural_slalom_gauntlet",
                room_bounds=(-0.55, 2.30, -1.15, 1.15),
                start_xyyaw=(0.0, round(-flip4 * 0.32, 3), 0.0),
                goals=(
                    (round(0.5 * (p1_x + p2_x), 3), round(flip4 * 0.36, 3)),
                    (round(p2_x + 0.52, 3), round(-flip4 * 0.26, 3)),
                ),
                low_curbs=(
                    (c1_x, round(-flip4 * 0.22, 3), 0.035, 0.18, round(float(rng.uniform(0.029, 0.034)), 3)),
                    (c2_x, round(flip4 * 0.14, 3), 0.035, 0.18, round(float(rng.uniform(0.029, 0.034)), 3)),
                ),
                pillars=(
                    (p1_x, round(flip4 * 0.10, 3), 0.055, 0.055, 0.18),
                    (p2_x, round(-flip4 * 0.18, 3), 0.055, 0.055, 0.18),
                ),
                acoustic_distractor_times_s=(2.1, 6.4),
                forced_brake_time_s=3.4,
                wheel_scale_err=w4,
                gyro_bias_rps=g4,
                duration_s=30.0,
                dt=dt,
                seed=int(base_seed) * 10 + 4,
            )
        )

    return tuple(out)


def default_hard_train_scenarios(*, dt: float = 0.002) -> tuple[NavArenaScenario, ...]:
    """12 seeded randomized hard mazes & stress arenas for training/tuning (seeds 301..303)."""
    return generate_procedural_hard_scenarios((301, 302, 303), split="hard_train", dt=dt)


def default_hard_held_out_scenarios(*, dt: float = 0.002) -> tuple[NavArenaScenario, ...]:
    """12 disjoint unseen randomized hard mazes & stress arenas for held-out evaluation (seeds 401..403)."""
    return generate_procedural_hard_scenarios((401, 402, 403), split="hard_held_out", dt=dt)


# ------------------------------------------------------------------ MuJoCo Arena Builder & Sensors


def _yaw_quat_wxyz(yaw_rad: float) -> tuple[float, float, float, float]:
    return (math.cos(0.5 * yaw_rad), 0.0, 0.0, math.sin(0.5 * yaw_rad))


def _quat_to_yaw(q_wxyz: np.ndarray) -> float:
    w, x, y, z = (float(q_wxyz[0]), float(q_wxyz[1]), float(q_wxyz[2]), float(q_wxyz[3]))
    return math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))


def build_nav_arena_mjcf(scenario: NavArenaScenario) -> tuple[str, dict[str, bytes]]:
    """Build a MuJoCo room containing the stock mBot2, perimeter walls, obstacles, and optional striker."""
    base_xml, assets = stock_model(dt=scenario.dt, visuals=False, stand=False, mass_profile="stock")
    root = ET.fromstring(base_xml)
    world = root.find("worldbody")
    assert world is not None

    chassis = world.find('body[@name="chassis"]')
    assert chassis is not None
    sx, sy, syaw = scenario.start_xyyaw
    pos_parts = [float(v) for v in chassis.get("pos", "0 0 0.0325").split()]
    chassis.set("pos", f"{sx:.6g} {sy:.6g} {pos_parts[2]:.6g}")
    qw, qx, qy, qz = _yaw_quat_wxyz(syaw)
    chassis.set("quat", f"{qw:.9g} {qx:.9g} {qy:.9g} {qz:.9g}")

    solref = (0.006, 0.90)
    fric = (0.65, 0.002, 0.0001)
    x0, x1, y0, y1 = scenario.room_bounds
    wall_h = 0.18
    wall_t = 0.03
    cx = 0.5 * (x0 + x1)
    cy = 0.5 * (y0 + y1)
    hx = 0.5 * (x1 - x0)
    hy = 0.5 * (y1 - y0)

    # Perimeter walls (visible to sonar & robot collision)
    walls = (
        ("wall_north", (cx, y1 + wall_t, 0.5 * wall_h), (hx + 2 * wall_t, wall_t, 0.5 * wall_h)),
        ("wall_south", (cx, y0 - wall_t, 0.5 * wall_h), (hx + 2 * wall_t, wall_t, 0.5 * wall_h)),
        ("wall_east", (x1 + wall_t, cy, 0.5 * wall_h), (wall_t, hy, 0.5 * wall_h)),
        ("wall_west", (x0 - wall_t, cy, 0.5 * wall_h), (wall_t, hy, 0.5 * wall_h)),
    )
    for wname, wpos, wsize in walls:
        node(
            world, "geom", name=wname, type="box", pos=wpos, size=wsize,
            contype=1, conaffinity=2, friction=fric, solref=solref,
            rgba=(0.55, 0.58, 0.62, 1.0),
        )

    # Low blind-spot curbs (z <= 0.036 m: below sonar height ~0.072 m, physical chassis obstacle)
    for idx, (ox, oy, ohx, ohy, oh) in enumerate(scenario.low_curbs):
        node(
            world, "geom", name=f"low_curb_{idx}", type="box",
            pos=(ox, oy, 0.5 * oh), size=(ohx, ohy, 0.5 * oh),
            contype=1, conaffinity=2, friction=fric, solref=solref,
            rgba=(0.82, 0.42, 0.18, 1.0),
        )

    # Tall sonar-visible pillars/walls
    for idx, (ox, oy, ohx, ohy, oh) in enumerate(scenario.pillars):
        node(
            world, "geom", name=f"pillar_{idx}", type="box",
            pos=(ox, oy, 0.5 * oh), size=(ohx, ohy, 0.5 * oh),
            contype=1, conaffinity=2, friction=fric, solref=solref,
            rgba=(0.72, 0.25, 0.25, 1.0),
        )

    # Optional dynamic external striker (parked off-arena until strike_t, then launched laterally)
    if scenario.external_strike is not None:
        _, _, _, ext_mass = scenario.external_strike
        ext_body = node(world, "body", name="external_striker", pos=(8.0, 8.0, 0.06))
        node(ext_body, "freejoint", name="external_striker_joint")
        r = 0.034
        inertia = 0.4 * ext_mass * r * r
        node(ext_body, "inertial", pos=(0.0, 0.0, 0.0), mass=ext_mass, diaginertia=(inertia, inertia, inertia))
        node(
            ext_body, "geom", name="external_striker_geom", type="sphere", size=(r,),
            contype=3, conaffinity=3, friction=(0.45, 0.002, 0.0001), solref=(0.005, 0.85),
            rgba=(0.18, 0.48, 0.88, 1.0),
        )

    return ET.tostring(root, encoding="unicode"), assets


def _simulate_sonar_cone(
    model: mujoco.MjModel,
    data: mujoco.MjData,
    chassis_bid: int,
    rng: np.random.Generator,
    *,
    noise_m: float = 0.022,
) -> float | None:
    """Cast a 5-ray ±15° ultrasonic cone from `sonar_link` in world space via `mj_ray`."""
    pos_b = data.xpos[chassis_bid]
    rot_wb = data.xmat[chassis_bid].reshape(3, 3)
    origin = pos_b + rot_wb @ np.asarray(_SONAR_XYZ, dtype=np.float64)
    # Keep ray roughly horizontal in world XY along chassis heading
    fwd = rot_wb[:, 0].copy()
    fwd[2] = 0.0
    nrm = float(np.linalg.norm(fwd))
    if nrm < 1e-9:
        return None
    yaw = math.atan2(float(fwd[1]), float(fwd[0]))
    geomid = np.array([-1], dtype=np.int32)
    best = None
    for off in (-BEAM_HALF_RAD, -0.5 * BEAM_HALF_RAD, 0.0, 0.5 * BEAM_HALF_RAD, BEAM_HALF_RAD):
        ang = yaw + off
        ray_dir = np.array([math.cos(ang), math.sin(ang), 0.0], dtype=np.float64)
        dist = float(mujoco.mj_ray(model, data, origin, ray_dir, None, 1, chassis_bid, geomid))
        if 0.02 <= dist <= MAX_RANGE_M:
            if best is None or dist < best:
                best = dist
    if best is None:
        return None
    noisy = best + float(rng.normal(0.0, noise_m))
    if noisy < 0.02 or noisy > MAX_RANGE_M:
        return None
    return float(noisy)


# ------------------------------------------------------------------ Shared Fitted H0 Estimator Cache


_ESTIMATOR_CACHE: dict[str, object] = {}


def _condition_trial_to_dlpf_ring(trial: Mapping[str, object], *, cutoff_hz: float = 42.0, window_s: float = 0.24) -> dict[str, object]:
    """Match an offline playground trial to the onboard 42 Hz DLPF + 240 ms causal rolling ring."""
    t = np.asarray(trial["t_s"], dtype=np.float64)
    a = np.asarray(trial["accel_imu"], dtype=np.float64).copy()
    g = np.asarray(trial["gyro"], dtype=np.float64).copy()
    if len(t) >= 4:
        dt = float(np.median(np.diff(t)))
        alpha = dt / (dt + 1.0 / (2.0 * math.pi * cutoff_hz))
        af = a[0].copy()
        gf = g[0].copy()
        for i in range(1, len(t)):
            af += alpha * (a[i] - af)
            gf += alpha * (g[i] - gf)
            a[i] = af
            g[i] = gf

    # Crop a causal 240 ms window ending ~50 ms after peak residual (matching online trigger+wait)
    up = trial.get("up")
    u_arr = np.tile(np.array([0.0, 0.0, 1.0]), (len(t), 1)) if up is None else np.asarray(up, dtype=np.float64)
    res_mag = np.linalg.norm(a - 9.81 * u_arr, axis=1)
    t_pk = float(t[int(np.argmax(res_mag))]) if len(t) else 0.0
    t_end = min(float(t[-1]), t_pk + 0.055)
    t_start = max(float(t[0]), t_end - window_s)
    mask = (t >= t_start - 1e-9) & (t <= t_end + 1e-9)
    if int(np.sum(mask)) < 16:
        mask = np.ones(len(t), dtype=bool)

    out = dict(trial)
    out["t_s"] = t[mask]
    out["accel_imu"] = a[mask]
    out["gyro"] = g[mask]
    if up is not None:
        out["up"] = u_arr[mask]
    for k in ("cmd_v_m_s", "cmd_w_rad_s", "wheel_v_m_s", "wheel_w_rad_s"):
        if trial.get(k) is not None:
            out[k] = np.asarray(trial[k], dtype=np.float64)[mask]
    if trial.get("audio") is not None:
        aud = np.asarray(trial["audio"], dtype=np.float64)
        fs = float(trial.get("audio_rate_hz", 16000.0))
        i0 = max(0, int(round((float(out["t_s"][0]) - float(t[0])) * fs)))
        i1 = min(len(aud), max(i0 + 256, int(round((float(out["t_s"][-1]) - float(t[0])) * fs))))
        out["audio"] = aud[i0:i1]
    return out


def get_fitted_h0_estimator(variant: str = "H0.1", *, seed: int = 9001):
    """Fit H0.1/H0.3/H0.4/VB2/VB3 strictly on independent MuJoCo continuous-contact playground data."""
    key = f"{variant}_{seed}"
    cached = _ESTIMATOR_CACHE.get(key)
    if cached is not None:
        return cached
    ds = generate_continuous_contact_dataset(
        180, seed=seed, imu_rate_hz=200.0, accel_range_g=8.0, dt=0.001, workers=1
    )
    n_train = int(0.75 * len(ds))
    train_ds = ds[:n_train]
    val_ds = ds[n_train:]
    est = build_h0_variant(variant, windows=WindowConfig(pre_window_ms=100.0, impact_window_ms=40.0, post_window_ms=40.0), seed=seed)
    est.fit(train_ds, val_trials=val_ds, epochs=220, lr=0.08)
    _ESTIMATOR_CACHE[key] = est
    return est


# ------------------------------------------------------------------ Online Causal Rolling Ring


class _CausalImpactRing:
    """200 ms @ 200 Hz rolling stock-sensor ring + lightweight trigger feeding fitted H0.1/H0.3/H0.4."""

    def __init__(
        self,
        *,
        body: MBot2RigidBody,
        sensor_model: MeasurementConditionedSensorModel,
        capacity: int = 48,   # 240 ms @ 200 Hz (100 ms pre + 40 ms impact + 40 ms post + margin)
    ):
        self.body = body
        self.sensor_model = sensor_model
        self.cap = capacity
        self.t: list[float] = []
        self.a_imu: list[np.ndarray] = []
        self.gyro: list[np.ndarray] = []
        self.up: list[np.ndarray] = []
        self.cmd_v: list[float] = []
        self.cmd_w: list[float] = []
        self.wheel_v: list[float] = []
        self.wheel_w: list[float] = []
        self.contact_f: list[float] = []
        self.distractor_amp: list[float] = []
        self.sust_ema: float = 0.0

    def push(
        self,
        *,
        t_s: float,
        a_imu: np.ndarray,
        gyro: np.ndarray,
        up: np.ndarray,
        cmd_v: float,
        cmd_w: float,
        wheel_v: float,
        wheel_w: float,
        contact_force_n: float,
        distractor_amp: float = 0.0,
    ) -> float:
        self.t.append(float(t_s))
        self.a_imu.append(np.asarray(a_imu, dtype=np.float64))
        self.gyro.append(np.asarray(gyro, dtype=np.float64))
        self.up.append(np.asarray(up, dtype=np.float64))
        self.cmd_v.append(float(cmd_v))
        self.cmd_w.append(float(cmd_w))
        self.wheel_v.append(float(wheel_v))
        self.wheel_w.append(float(wheel_w))
        self.contact_f.append(float(contact_force_n))
        self.distractor_amp.append(float(distractor_amp))
        if len(self.t) > self.cap:
            self.t.pop(0)
            self.a_imu.pop(0)
            self.gyro.pop(0)
            self.up.pop(0)
            self.cmd_v.pop(0)
            self.cmd_w.pop(0)
            self.wheel_v.pop(0)
            self.wheel_w.pop(0)
            self.contact_f.pop(0)
            self.distractor_amp.pop(0)

        # Lightweight O(1) gravity-removed mechanical residual norm
        a_grav_removed = a_imu - 9.81 * up
        # Subtract simple commanded longitudinal acceleration estimate
        if len(self.cmd_v) >= 2:
            dt = max(self.t[-1] - self.t[-2], 1e-3)
            a_cmd_x = float(np.clip((self.cmd_v[-1] - self.cmd_v[-2]) / dt, -2.5, 2.5))
        else:
            a_cmd_x = 0.0
        a_res = np.array([a_grav_removed[0] - a_cmd_x, a_grav_removed[1], a_grav_removed[2]], dtype=np.float64)
        mag = float(np.linalg.norm(a_res))
        self.sust_ema = 0.88 * self.sust_ema + 0.12 * mag
        return mag

    def build_trial_dict(self, *, rng: np.random.Generator) -> dict[str, object]:
        """Build a causal stock-sensor trial dict compatible with H0.1/H0.3/H0.4 `predict`."""
        t_arr = np.asarray(self.t, dtype=np.float64)
        a_arr = np.vstack(self.a_imu)
        g_arr = np.vstack(self.gyro)
        u_arr = np.vstack(self.up)
        cv = np.asarray(self.cmd_v, dtype=np.float64)
        cw = np.asarray(self.cmd_w, dtype=np.float64)
        wv = np.asarray(self.wheel_v, dtype=np.float64)
        ww = np.asarray(self.wheel_w, dtype=np.float64)
        cf = np.asarray(self.contact_f, dtype=np.float64)
        da = np.asarray(self.distractor_amp, dtype=np.float64)

        # Synthesize 16 kHz audio strictly over this causal 200 ms window from contact forces + noise
        fs = 16000.0
        dur = max(float(t_arr[-1] - t_arr[0]), 0.05)
        n_aud = max(256, int(round(dur * fs)))
        t_aud = np.linspace(float(t_arr[0]), float(t_arr[-1]), n_aud, dtype=np.float64)
        # Motor + ambient noise floor calibrated to Dec 16 evidence
        speed_scale = 1.0 + 1.4 * float(np.mean(np.abs(wv)))
        audio = rng.normal(0.0, 0.008 * speed_scale, size=n_aud)
        # Damped contact impulse acoustic burst (zero location shortcut: generic chassis modal burst)
        cf_interp = np.interp(t_aud, t_arr, cf)
        peak_f = float(np.max(cf_interp))
        if peak_f > 0.8:
            i_pk = int(np.argmax(cf_interp))
            t_rel = np.maximum(0.0, t_aud - t_aud[i_pk])
            mask = t_aud >= t_aud[i_pk]
            amp = min(0.85, 0.032 * peak_f)
            burst = amp * np.exp(-t_rel / 0.014) * (
                0.65 * np.sin(2.0 * math.pi * 620.0 * t_rel)
                + 0.35 * np.sin(2.0 * math.pi * 1480.0 * t_rel)
            )
            audio[mask] += burst[mask]
        # Optional non-contact acoustic distractor (clapping / door slam without mechanical contact)
        da_interp = np.interp(t_aud, t_arr, da)
        if float(np.max(da_interp)) > 0.1:
            i_d = int(np.argmax(da_interp))
            t_rel = np.maximum(0.0, t_aud - t_aud[i_d])
            mask = t_aud >= t_aud[i_d]
            burst = 0.55 * np.exp(-t_rel / 0.016) * np.sin(2.0 * math.pi * 780.0 * t_rel)
            audio[mask] += burst[mask]

        return {
            "t_s": t_arr,
            "accel_imu": a_arr,
            "gyro": g_arr,
            "up": u_arr,
            "cmd_v_m_s": cv,
            "cmd_w_rad_s": cw,
            "wheel_v_m_s": wv,
            "wheel_w_rad_s": ww,
            "audio": np.clip(audio, -1.0, 1.0),
            "audio_rate_hz": fs,
            "imu_rate_hz": 200.0,
        }


# ------------------------------------------------------------------ Closed-Loop Simulation Episode


def _point_near_any_box(x: float, y: float, boxes: Sequence[tuple[float, float, float, float, float]], tol_m: float = 0.22) -> bool:
    for cx, cy, hx, hy, _ in boxes:
        dx = max(0.0, abs(x - cx) - hx)
        dy = max(0.0, abs(y - cy) - hy)
        if math.hypot(dx, dy) <= tol_m:
            return True
    return False


def _point_near_room_wall(x: float, y: float, bounds: tuple[float, float, float, float], tol_m: float = 0.20) -> bool:
    x0, x1, y0, y1 = bounds
    return min(abs(x - x0), abs(x - x1), abs(y - y0), abs(y - y1)) <= tol_m


def run_slam_nav_episode(
    scenario: NavArenaScenario,
    config: SlamNavTuningConfig,
    *,
    estimator=None,
) -> dict[str, object]:
    """Run one closed-loop MuJoCo SLAM + navigation + 6D impact episode.

    Strictly zero privileged ground truth enters ESKF, GridSlam, InflatedGrid, A*,
    WaypointController, or H0. Ground truth is logged solely for post-hoc evaluation.
    """
    rng = np.random.default_rng(scenario.seed + 7919)
    body = MBot2RigidBody.stock()
    sensor_model = MeasurementConditionedSensorModel.from_evidence()
    if config.mode == "h7_impact" and estimator is None:
        estimator = get_fitted_h0_estimator(config.estimator_variant)

    xml_str, assets = build_nav_arena_mjcf(scenario)
    model = mujoco.MjModel.from_xml_string(xml_str, assets=assets)
    data = mujoco.MjData(model)
    mujoco.mj_resetData(model, data)
    mujoco.mj_forward(model, data)

    chassis_bid = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, "chassis")
    l_jid = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, "left_hinge")
    r_jid = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, "right_hinge")
    l_dof = int(model.jnt_dofadr[l_jid])
    r_dof = int(model.jnt_dofadr[r_jid])
    l_qpos = int(model.jnt_qposadr[l_jid])
    r_qpos = int(model.jnt_qposadr[r_jid])

    ext_jid = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, "external_striker_joint") if scenario.external_strike else -1
    ext_qpos = int(model.jnt_qposadr[ext_jid]) if ext_jid >= 0 else -1
    ext_dof = int(model.jnt_dofadr[ext_jid]) if ext_jid >= 0 else -1
    strike_launched = False

    # Identify all robot geoms (chassis + child wheel bodies) vs obstacles for ground-truth metrics only
    geom_names = [mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_GEOM, i) or "" for i in range(model.ngeom)]
    robot_bids = {chassis_bid}
    for bid in range(model.nbody):
        cur = bid
        while cur > 0:
            if cur == chassis_bid:
                robot_bids.add(bid)
                break
            cur = int(model.body_parentid[cur])
    chassis_gids = {i for i in range(model.ngeom) if int(model.geom_bodyid[i]) in robot_bids}

    # Stock-sensor estimation, SLAM, and navigation modules (strictly initialized at start pose)
    sx0, sy0, syaw0 = scenario.start_xyyaw
    q0 = np.asarray(_yaw_quat_wxyz(syaw0), dtype=np.float64)
    eskf = GroundESKF(
        p0=(sx0, sy0, 0.0),
        q0=q0,
        adaptive=True,
        wheel_tuning=WheelFusionTuning(yaw_agree=0.18, yaw_reject=0.80, yaw_recovery_s=0.35),
    )

    x0, x1, y0, y1 = scenario.room_bounds
    slam_bounds = (x0 - 0.35, y0 - 0.35, x1 + 0.35, y1 + 0.35)
    grid_bounds = (x0 - 0.25, x1 + 0.25, y0 - 0.25, y1 + 0.25)
    slam = GridSlam(
        particles=config.particles,
        seed=scenario.seed,
        bounds=slam_bounds,
        res=0.04,
        noise=Noise(trans_per_m=0.05, rot_per_rad=0.05, yaw_walk=0.012),
    )
    slam.poses[:, 0] = sx0
    slam.poses[:, 1] = sy0
    slam.poses[:, 2] = syaw0
    sweep_planner = SweepPlanner(
        distance_m=2.2,
        min_gap_m=0.12,
        sigma_m=config.sweep_sigma_m,
        sigma_yaw_rad=math.radians(config.sweep_sigma_yaw_deg),
        rate_rps=math.radians(52.0),
    )
    if config.mapper_mode == "evidential_ds":
        smap = EvidentialSonarMap(grid_bounds, res=0.04)
    elif config.mapper_mode == "forward_em":
        smap = ForwardModelEMMap(grid_bounds, res=0.04, near_far_stratified=True)
    elif config.mapper_mode == "forward_em_v1":
        smap = ForwardModelEMMap(grid_bounds, res=0.04, near_far_stratified=False)
    elif config.mapper_mode == "sparse_tuned" and hasattr(SparseMap, "tuned"):
        smap = SparseMap.tuned(resolution_m=0.04)
    else:
        smap = SparseMap(resolution_m=0.04)
    grid = InflatedGrid(grid_bounds, res=0.04, inflate_m=0.145, occ_logodds=1.2, min_hits=2)
    tactile_mask = np.zeros_like(grid.extra, dtype=bool)
    ctrl_limits = ControlLimits(v_max=0.28, w_max=1.15, accel=1.0, brake=2.0, lookahead=0.26, goal_tolerance=0.15, stop_margin=0.09, command_latency_s=0.10)
    controller = WaypointController(ctrl_limits)

    ring = _CausalImpactRing(body=body, sensor_model=sensor_model)
    r_imu = body.imu_xyz_m

    # Timing & cadence counters
    dt = scenario.dt
    n_steps = int(round(scenario.duration_s / dt))
    imu_stride = max(1, int(round(0.005 / dt)))       # 200 Hz IMU
    ctrl_stride = max(1, int(round(0.020 / dt)))      # 50 Hz control & encoders
    sonar_stride = max(1, int(round(0.03125 / dt)))   # 32 Hz sonar

    # Navigation state machine
    goals = list(scenario.goals)
    goal_idx = 0
    path: list[tuple[float, float]] | None = None
    last_plan_t = -1e9
    nav_state = "init_sweep"  # start with quick initial sweep to map walls cleanly
    sweep_steps_left = 0
    sweep_turn_rate = math.radians(52.0)
    # Initial 360° sweep takes ~6.9 s; use fast 1.6 s partial scan or full 360° only on relocalization
    # so we map initial room walls quickly without burning the whole episode budget
    init_sweep_end_t = 1.15
    slam.begin_sweep()

    escape_phase = None       # None | "backoff" | "turn" | "look_bump"
    escape_end_t = 0.0
    escape_turn_dir = 1.0
    escape_linear_mps = config.escape_backoff_mps
    look_target_yaw: float | None = None
    look_contact_xy: tuple[float, float] | None = None
    look_checks_done = 0
    low_obstacles_verified = 0

    # Causal impact trigger state
    pending_trigger_t: float | None = None
    last_impact_eval_t = -1e9

    # Previous states for finite-diff IMU kinematics, 42 Hz on-chip DLPF (matching imu.c), & quantized encoders
    prev_v_world = np.zeros(3, dtype=np.float64)
    prev_omega_body = np.zeros(3, dtype=np.float64)
    a_dlpf = np.array([0.0, 0.0, 9.81], dtype=np.float64)
    g_dlpf = np.zeros(3, dtype=np.float64)
    alpha_dlpf = dt / (dt + 1.0 / (2.0 * math.pi * 42.0))
    prev_ql_q = round(float(data.qpos[l_qpos]) / math.radians(1.0)) * math.radians(1.0)
    prev_qr_q = round(float(data.qpos[r_qpos]) / math.radians(1.0)) * math.radians(1.0)
    latest_sonar: float | None = None
    cmd_v = 0.0
    cmd_w = 0.0
    wheel_v_meas = 0.0
    wheel_w_meas = 0.0
    c_force_buf = np.zeros(6, dtype=np.float64)
    up_world = np.array([0.0, 0.0, 1.0], dtype=np.float64)
    stall = 0.145

    # Ground-truth evaluation accumulators
    strike_retracted = False
    stall_accum_s = 0.0
    last_reloc_sweep_t = -1e9
    slam_xy_errs: list[float] = []
    slam_yaw_errs: list[float] = []
    eskf_xy_errs: list[float] = []
    physical_static_hits = 0
    physical_external_hits = 0
    last_static_hit_t = -1e9
    last_ext_hit_t = -1e9
    tactile_obstacles_written = 0
    tactile_true_positive_obstacles = 0
    phantom_obstacles_written = 0
    relocalization_sweeps = 0
    impact_events_log: list[dict[str, object]] = []
    goal_reached_t: float | None = None

    def _refresh_nav_grid():
        if isinstance(smap, EvidentialSonarMap):
            grid.core = smap.occupied_mask()
            grid.extra = tactile_mask.copy() if tactile_mask.any() else np.zeros_like(grid.extra)
            grid._inflate()
        elif isinstance(smap, ForwardModelEMMap):
            smap.solve_em(n_iters=4)
            if smap.near_far_stratified:
                # Range-stratified navigation inflation: near/mid obstacles (<= 1.80 m) get full
                # robot-radius inflation; wide-arc far detections (> 1.80 m) stay in the map for
                # clear-path horizon & soft avoidance without prematurely sealing distant doorways.
                layers = smap.range_stratified_masks()
                grid.core = layers["near_objects"] | layers["mid_objects"]
                grid.extra = tactile_mask.copy() if tactile_mask.any() else np.zeros_like(grid.extra)
                grid._inflate()
                if layers["far_objects"].any():
                    grid.near = grid.near | (layers["far_objects"] & ~grid.inflated)
            else:
                grid.core = smap.occupied_mask()
                grid.extra = tactile_mask.copy() if tactile_mask.any() else np.zeros_like(grid.extra)
                grid._inflate()
        else:
            grid.update_from_map(smap)
            if tactile_mask.any():
                grid.extra = tactile_mask.copy()
                grid._inflate()

    def _stamp_tactile_obstacle(wx: float, wy: float, radius_m: float):
        r_cells = max(1, int(math.ceil(radius_m / grid.res)))
        iy0, ix0 = grid.cell(wx, wy)
        for dy in range(-r_cells, r_cells + 1):
            for dx in range(-r_cells, r_cells + 1):
                if math.hypot(dx, dy) * grid.res <= radius_m + 1e-9:
                    iy, ix = iy0 + dy, ix0 + dx
                    if grid.inside(iy, ix):
                        tactile_mask[iy, ix] = True
        _refresh_nav_grid()

    all_true_static = tuple(scenario.low_curbs) + tuple(scenario.pillars)

    for k in range(n_steps):
        t_cur = k * dt

        # Launch external striker cleanly at trigger_t_s (genuine rigid-body MuJoCo impact)
        if scenario.external_strike is not None and not strike_launched and t_cur >= scenario.external_strike[0]:
            _, side_sign, speed_mps, _ = scenario.external_strike
            cpos = data.xpos[chassis_bid]
            crot = data.xmat[chassis_bid].reshape(3, 3)
            cvel_ext = np.zeros(6, dtype=np.float64)
            mujoco.mj_objectVelocity(model, data, mujoco.mjtObj.mjOBJ_BODY, chassis_bid, cvel_ext, 0)
            lat_world = crot[:, 1] * side_sign
            lat_world[2] = 0.0
            ln = max(float(np.linalg.norm(lat_world)), 1e-6)
            lat_world /= ln
            # Lead intercept: spawn 0.14 m laterally aligned with side_plate/shield_shell and add chassis horizontal velocity
            fwd_world = crot[:, 0].copy()
            fwd_world[2] = 0.0
            fn = max(float(np.linalg.norm(fwd_world)), 1e-6)
            fwd_world /= fn
            spawn = cpos + 0.025 * fwd_world + 0.14 * lat_world
            data.qpos[ext_qpos:ext_qpos + 3] = np.array([spawn[0], spawn[1], 0.062], dtype=np.float64)
            data.qpos[ext_qpos + 3:ext_qpos + 7] = np.array([1.0, 0.0, 0.0, 0.0], dtype=np.float64)
            v_launch = np.array([cvel_ext[3], cvel_ext[4], 0.0], dtype=np.float64) - speed_mps * lat_world
            data.qvel[ext_dof:ext_dof + 3] = np.array([v_launch[0], v_launch[1], 0.0], dtype=np.float64)
            data.qvel[ext_dof + 3:ext_dof + 6] = 0.0
            mujoco.mj_forward(model, data)
            strike_launched = True
        elif (
            scenario.external_strike is not None
            and strike_launched
            and not strike_retracted
            and t_cur >= scenario.external_strike[0] + 0.55
        ):
            # Retract transient external striker out of arena so it doesn't sit parked as an unmodeled wall
            data.qpos[ext_qpos:ext_qpos + 3] = np.array([10.0, 10.0, 0.06], dtype=np.float64)
            data.qvel[ext_dof:ext_dof + 6] = 0.0
            mujoco.mj_forward(model, data)
            strike_retracted = True

        # Wheel torque tracking for current (cmd_v, cmd_w)
        wl = float(data.qvel[l_dof])
        wr = float(data.qvel[r_dof])
        vl_ref = (cmd_v - cmd_w * spec.HALF_TRACK_M) / spec.WHEEL_RADIUS_M
        vr_ref = (cmd_v + cmd_w * spec.HALF_TRACK_M) / spec.WHEEL_RADIUS_M
        data.ctrl[0] = float(np.clip(0.015 * (vl_ref - wl), -stall, stall))
        data.ctrl[1] = float(np.clip(0.015 * (vr_ref - wr), -stall, stall))

        mujoco.mj_step(model, data)

        # Measure real non-floor chassis contact forces (for audio synthesis & post-hoc GT logging ONLY)
        static_f = 0.0
        ext_f = 0.0
        for ci in range(int(data.ncon)):
            con = data.contact[ci]
            g1, g2 = int(con.geom1), int(con.geom2)
            if (g1 in chassis_gids) == (g2 in chassis_gids):
                continue
            other = g2 if g1 in chassis_gids else g1
            oname = geom_names[other]
            if oname in _FLOOR_GEOMS:
                continue
            mujoco.mj_contactForce(model, data, ci, c_force_buf)
            fmag = float(np.linalg.norm(c_force_buf[:3]))
            if oname == "external_striker_geom":
                ext_f += fmag
            else:
                static_f += fmag
        total_contact_f = static_f + ext_f

        # Count distinct physical collision episodes with 0.30 s debounce (ground truth metric only)
        if static_f > 2.5 and (t_cur - last_static_hit_t) >= 0.30:
            physical_static_hits += 1
            last_static_hit_t = t_cur
        if ext_f > 2.5 and (t_cur - last_ext_hit_t) >= 0.30:
            physical_external_hits += 1
            last_ext_hit_t = t_cur

        # Update 42 Hz on-chip IMU DLPF at every physics tick (matching firmware/core/drivers/imu.c DLPF_42HZ)
        rot_wb = data.xmat[chassis_bid].reshape(3, 3)
        cvel = np.zeros(6, dtype=np.float64)
        mujoco.mj_objectVelocity(model, data, mujoco.mjtObj.mjOBJ_BODY, chassis_bid, cvel, 0)
        omega_b = rot_wb.T @ cvel[:3]
        v_world = cvel[3:6]
        if k == 0:
            a_com_b = np.zeros(3, dtype=np.float64)
            alpha_b = np.zeros(3, dtype=np.float64)
        else:
            a_com_b = rot_wb.T @ ((v_world - prev_v_world) / dt)
            alpha_b = (omega_b - prev_omega_body) / dt
        prev_v_world = v_world.copy()
        prev_omega_body = omega_b.copy()
        up_b = rot_wb.T @ up_world
        a_imu_raw = (
            a_com_b
            + np.cross(alpha_b, r_imu)
            + np.cross(omega_b, np.cross(omega_b, r_imu))
            + 9.81 * up_b
        )
        a_dlpf += alpha_dlpf * (a_imu_raw - a_dlpf)
        g_dlpf += alpha_dlpf * (omega_b - g_dlpf)

        # --- 200 Hz IMU sample (with 42 Hz DLPF, lever-arm, ±8g clip, Dec-16 noise/bias) ---
        if k % imu_stride == 0:
            a_imu_meas = np.clip(a_dlpf + rng.normal(0.0, 0.16, size=3), -8.0 * 9.81, 8.0 * 9.81)
            gyro_meas = g_dlpf + np.array([0.0, 0.0, scenario.gyro_bias_rps]) + rng.normal(0.0, 0.012, size=3)

            distractor = 0.0
            for td in scenario.acoustic_distractor_times_s:
                if abs(t_cur - td) <= 0.015:
                    distractor = 1.0

            res_mag = ring.push(
                t_s=t_cur,
                a_imu=a_imu_meas,
                gyro=gyro_meas,
                up=up_b,
                cmd_v=cmd_v,
                cmd_w=cmd_w,
                wheel_v=wheel_v_meas,
                wheel_w=wheel_w_meas,
                contact_force_n=total_contact_f,
                distractor_amp=distractor,
            )

            # Lightweight causal impact trigger (zero GT; disabled in baseline_no_impact)
            if (
                config.mode != "baseline_no_impact"
                and pending_trigger_t is None
                and len(ring.t) >= 24
                and (t_cur - last_impact_eval_t) >= config.trigger_cooldown_s
                and nav_state != "init_sweep"
                and (res_mag >= config.trigger_accel_mps2 or ring.sust_ema >= config.trigger_sustained_mps2)
            ):
                pending_trigger_t = t_cur

        # --- 32 Hz ultrasonic sonar ---
        if k % sonar_stride == 0:
            latest_sonar = _simulate_sonar_cone(model, data, chassis_bid, rng)
            ox_e, oy_e = float(eskf.p[0]), float(eskf.p[1])
            oyaw_e = _quat_to_yaw(eskf.q)
            slam.add_sample(t_cur, (ox_e, oy_e, oyaw_e), latest_sonar)
            sx_m, sy_m, syaw_m = slam.pose()
            ssx = sx_m + _SONAR_XYZ[0] * math.cos(syaw_m)
            ssy = sy_m + _SONAR_XYZ[0] * math.sin(syaw_m)
            smap.add_sample(t_cur, ssx, ssy, syaw_m, latest_sonar, pivot=(sx_m, sy_m))

        # --- 50 Hz ESKF propagation, causal impact evaluation, and navigation control ---
        if k % ctrl_stride == 0:
            dt_ctrl = ctrl_stride * dt
            ql_q = round(float(data.qpos[l_qpos]) / math.radians(1.0)) * math.radians(1.0)
            qr_q = round(float(data.qpos[r_qpos]) / math.radians(1.0)) * math.radians(1.0)
            dql = (ql_q - prev_ql_q) * scenario.wheel_scale_err
            dqr = (qr_q - prev_qr_q) * scenario.wheel_scale_err
            prev_ql_q, prev_qr_q = ql_q, qr_q
            ds_wheel = 0.5 * (dql + dqr) * spec.WHEEL_RADIUS_M
            dth_wheel = (dqr - dql) * spec.WHEEL_RADIUS_M / spec.WHEEL_TRACK_M
            wheel_v_meas = ds_wheel / dt_ctrl
            wheel_w_meas = dth_wheel / dt_ctrl

            gyro_now = ring.gyro[-1] if ring.gyro else np.zeros(3)
            a_now = ring.a_imu[-1] if ring.a_imu else np.array([0.0, 0.0, 9.81])
            eskf.predict(
                dt_ctrl,
                gyro_now,
                ds_wheel,
                contact=True,
                wheel_yaw_rate=wheel_w_meas,
                specific_force=a_now,
            )

            # Evaluate pending causal impact event once post-trigger window has elapsed
            if pending_trigger_t is not None and (t_cur - pending_trigger_t) >= config.post_trigger_wait_s:
                last_impact_eval_t = t_cur
                pending_trigger_t = None
                trial_dict = ring.build_trial_dict(rng=rng)

                if config.mode == "naive_bump_always_wall":
                    # Classic bumper ablation: every triggered impact becomes a front wall (no 6D origin classification)
                    event = {
                        "is_contact": True,
                        "slam_action": "add_obstacle_evidence",
                        "confidence": 0.90,
                        "contact_point_m": (0.085, 0.0, 0.04),
                        "impulse_6d": (0.12, 0.0, 0.0, 0.0, 0.0, 0.0),
                        "event_time_s": t_cur,
                    }
                else:
                    pred = estimator.predict(trial_dict)
                    p_hyp = pred.get("hypothesis_probabilities", {})
                    top_h = str(pred.get("top_hypothesis", "unknown"))
                    conf = float(p_hyp.get(top_h, 0.0))
                    # Combine top-class probability with contact probability for calibrated confidence
                    p_contact = float(
                        p_hyp.get("stationary_obstacle", 0.0)
                        + p_hyp.get("moving_external_object", 0.0)
                        + p_hyp.get("sustained_external_push", 0.0)
                    )
                    # Map H0.1/H0.3/H0.4 slam_action aliases cleanly onto GroundESKF / GridSlam contract
                    raw_sa = str(pred.get("slam_action", "none"))
                    if not pred.get("is_contact", False) or raw_sa in ("none", "ignore"):
                        mapped_sa = "ignore"
                    elif raw_sa in ("add_obstacle_evidence", "update_static_map_and_uncertainty"):
                        mapped_sa = "add_obstacle_evidence"
                    else:
                        mapped_sa = "inflate_pose_uncertainty"
                    event = {
                        "is_contact": bool(pred.get("is_contact", False)),
                        "slam_action": mapped_sa,
                        "confidence": max(conf, p_contact, float(pred.get("p_contact_gate", 0.0))) if mapped_sa != "ignore" else 0.0,
                        "contact_point_m": pred.get("contact_point_m"),
                        "impulse_6d": pred.get("impulse_6d", (0.0,) * 6),
                        "top_hypothesis": top_h,
                        "region_probabilities": pred.get("region_probabilities", {}),
                        "contact_normal_xy": pred.get("contact_normal_xy", (1.0, 0.0)),
                        "height_band": pred.get("height_band", "mid"),
                        "event_time_s": t_cur,
                    }

                eskf_res = eskf.observe_impact_event(
                    event,
                    min_confidence=config.min_confidence,
                    max_pos_std_m=config.eskf_max_pos_std_m,
                    max_yaw_std_rad=config.eskf_max_yaw_std_rad,
                    wheel_suppress_s=config.wheel_suppress_s,
                )
                slam_res = slam.observe_impact_event(
                    event,
                    min_confidence=config.min_confidence,
                    occ_log_odds=config.occ_log_odds,
                    pos_inflate_m=config.pos_inflate_m,
                    yaw_inflate_rad=config.yaw_inflate_rad,
                    refractory_s=config.refractory_s,
                    now_s=t_cur,
                )
                impact_events_log.append({
                    "t_s": round(t_cur, 3),
                    "slam_action": event["slam_action"],
                    "confidence": round(float(event["confidence"]), 3),
                    "eskf_applied": bool(eskf_res.get("applied", False)),
                    "slam_applied": bool(slam_res.get("applied", False)),
                    "world_contact_xy_mean": slam_res.get("world_contact_xy_mean"),
                })

                if slam_res.get("applied") and slam_res.get("action") == "add_obstacle_evidence":
                    wxy = slam_res.get("world_contact_xy_mean")
                    if wxy is not None:
                        wx, wy = float(wxy[0]), float(wxy[1])
                        if config.prob_weighted_stamping:
                            # Tighter core stamp scaled by confidence + optional secondary zone arc if uncertain
                            r_core = config.tactile_mark_radius_m * (0.75 + 0.35 * min(1.0, float(event["confidence"])))
                            _stamp_tactile_obstacle(wx, wy, r_core)
                            nxy = event.get("contact_normal_xy") or (1.0, 0.0)
                            # Oriented tangent spread along obstacle face (normal + 90 deg)
                            tx_b, ty_b = -float(nxy[1]), float(nxy[0])
                            ex_p, ey_p, eyaw_p = slam.pose()
                            c_y, s_y = math.cos(eyaw_p), math.sin(eyaw_p)
                            twx = c_y * tx_b - s_y * ty_b
                            twy = s_y * tx_b + c_y * ty_b
                            for sgn in (-0.06, 0.06):
                                _stamp_tactile_obstacle(wx + sgn * twx, wy + sgn * twy, 0.55 * config.tactile_mark_radius_m)
                        else:
                            _stamp_tactile_obstacle(wx, wy, config.tactile_mark_radius_m)
                        tactile_obstacles_written += 1
                        # Strict ground-truth audit: must be near true static geometry AND have had
                        # an actual physical static collision within 0.40 s (prevents hiding phantoms near maze walls)
                        had_recent_static = (t_cur - last_static_hit_t) <= 0.40
                        if had_recent_static and (
                            _point_near_any_box(wx, wy, all_true_static, tol_m=0.25)
                            or _point_near_room_wall(wx, wy, scenario.room_bounds, tol_m=0.22)
                        ):
                            tactile_true_positive_obstacles += 1
                        else:
                            phantom_obstacles_written += 1

                        c_body = event.get("contact_point_m") or (0.08, 0.0, 0.04)
                        cx_b, cy_b = float(c_body[0]), float(c_body[1])
                        bearing = math.atan2(cy_b, cx_b)
                        was_backing = (escape_phase == "backoff" and escape_linear_mps < 0.0)

                        if config.normal_guided_escape:
                            # 360-deg normal-guided escape: rear hit or hit while backing up pulls forward;
                            # side/front hits back away and steer toward the freer A* / open-corridor side.
                            if cx_b < -0.02 or was_backing:
                                escape_linear_mps = abs(config.escape_backoff_mps)
                                escape_turn_dir = -1.0 if cy_b >= 0.0 else 1.0
                            else:
                                escape_linear_mps = config.escape_backoff_mps
                                ex_p, ey_p, eyaw_p = slam.pose()
                                goal_now = goals[min(goal_idx, len(goals) - 1)]
                                trial_path = plan(grid, (ex_p, ey_p), goal_now, soft_cost=2.5, goal_tolerance_m=0.20)
                                if trial_path is not None and len(trial_path) >= 2:
                                    # Steer toward the newly planned open corridor heading
                                    tgt_idx = min(3, len(trial_path) - 1)
                                    des_yaw = math.atan2(trial_path[tgt_idx][1] - ey_p, trial_path[tgt_idx][0] - ex_p)
                                    dyaw = wrap(des_yaw - eyaw_p)
                                    escape_turn_dir = 1.0 if dyaw >= 0.0 else -1.0
                                elif abs(cy_b) < 0.025:
                                    lx = ex_p + 0.30 * math.cos(eyaw_p + 1.0)
                                    ly = ey_p + 0.30 * math.sin(eyaw_p + 1.0)
                                    rx = ex_p + 0.30 * math.cos(eyaw_p - 1.0)
                                    ry = ey_p + 0.30 * math.sin(eyaw_p - 1.0)
                                    escape_turn_dir = 1.0 if (not grid.blocked_at(lx, ly) and grid.blocked_at(rx, ry)) else -1.0
                                else:
                                    escape_turn_dir = -1.0 if cy_b >= 0.0 else 1.0
                        else:
                            escape_linear_mps = config.escape_backoff_mps
                            escape_turn_dir = -1.0 if cy_b >= 0.0 else 1.0

                        # Optional "Look Where You Bumped" active sonar check for side/rear contacts outside ±25° cone
                        if config.look_where_you_bumped and abs(bearing) > math.radians(25.0):
                            _, _, eyaw_p = slam.pose()
                            look_target_yaw = wrap(eyaw_p + bearing)
                            look_contact_xy = (wx, wy)
                        else:
                            look_target_yaw = None
                            look_contact_xy = None

                        escape_phase = "backoff"
                        escape_end_t = t_cur + config.escape_backoff_s
                        path = None
                        controller.reset()
                elif slam_res.get("applied") and slam_res.get("action") == "inflate_pose_uncertainty":
                    # External strike / push: NEVER stamp an obstacle; re-anchor SLAM pose via
                    # a bounded 270-deg relocalization sweep (with 4 s cooldown so sweeps never loop).
                    sp_pos, sp_yaw = slam.spread()
                    want_sweep = (
                        (t_cur - last_reloc_sweep_t) >= 8.0
                        and relocalization_sweeps < 2
                        and (sweep_planner.update(slam.pose(), sp_pos, sp_yaw) or (sp_pos >= config.sweep_sigma_m))
                    )
                    if want_sweep and nav_state == "navigate":
                        nav_state = "reloc_sweep"
                        reloc_rate = 1.15
                        sweep_steps_left = int(round((1.5 * math.pi / reloc_rate) / dt_ctrl))
                        sweep_turn_rate = reloc_rate
                        last_reloc_sweep_t = t_cur
                        slam.begin_sweep()
                        relocalization_sweeps += 1
                        path = None
                        controller.reset()

            # --- Record ground-truth pose tracking errors ---
            true_x = float(data.xpos[chassis_bid][0])
            true_y = float(data.xpos[chassis_bid][1])
            true_yaw = _quat_to_yaw(data.xquat[chassis_bid])
            est_x, est_y, est_yaw = slam.pose()
            slam_xy_errs.append(math.hypot(est_x - true_x, est_y - true_y))
            slam_yaw_errs.append(abs(wrap(est_yaw - true_yaw)))
            eskf_xy_errs.append(math.hypot(float(eskf.p[0]) - true_x, float(eskf.p[1]) - true_y))

            # --- Closed-loop Navigation State Machine ---
            pose_now = (est_x, est_y, est_yaw)
            sweep_planner.update(pose_now, *slam.spread())

            if nav_state == "init_sweep":
                if t_cur < init_sweep_end_t:
                    cmd_v, cmd_w = 0.0, 1.15
                else:
                    slam.end_sweep()
                    sweep_planner.swept()
                    _refresh_nav_grid()
                    nav_state = "navigate"
                    cmd_v, cmd_w = 0.0, 0.0
            elif nav_state == "reloc_sweep":
                if sweep_steps_left > 0:
                    sweep_steps_left -= 1
                    cmd_v, cmd_w = 0.0, sweep_turn_rate
                else:
                    slam.end_sweep()
                    sweep_planner.swept()
                    _refresh_nav_grid()
                    nav_state = "navigate"
                    cmd_v, cmd_w = 0.0, 0.0
            elif escape_phase == "backoff":
                if t_cur < escape_end_t:
                    cmd_v, cmd_w = escape_linear_mps, 0.0
                elif look_target_yaw is not None:
                    escape_phase = "look_bump"
                    escape_end_t = t_cur + 1.30
                    cmd_v, cmd_w = 0.0, 0.0
                else:
                    # Pick escape turn direction AFTER backing clear so A* / PolarClearPathView sees the open corridor!
                    if config.clear_path_escape or config.normal_guided_escape:
                        _refresh_nav_grid()
                        goal_now = goals[min(goal_idx, len(goals) - 1)]
                        des_yaw: float | None = None
                        if config.clear_path_escape:
                            cp_view = extract_clear_path_view(
                                smap,
                                (est_x, est_y, est_yaw),
                                bounds=grid_bounds,
                                res=0.04,
                                robot_radius_m=0.145,
                                n_bins=36,
                                goal_xy=goal_now,
                            )
                            if cp_view.max_verified_clear_m >= 0.45:
                                des_yaw = cp_view.best_clear_heading_rad
                        if des_yaw is None and config.normal_guided_escape:
                            post_path = plan(grid, (est_x, est_y), goal_now, soft_cost=2.5, goal_tolerance_m=0.20)
                            if post_path is not None and len(post_path) >= 2:
                                tgt_i = min(4, len(post_path) - 1)
                                des_yaw = math.atan2(post_path[tgt_i][1] - est_y, post_path[tgt_i][0] - est_x)
                        if des_yaw is not None:
                            dyaw = wrap(des_yaw - est_yaw)
                            escape_turn_dir = 1.0 if dyaw >= 0.0 else -1.0
                            turn_dur = clamp(abs(dyaw) / max(config.escape_turn_rps, 0.5), 0.45, 0.90)
                        else:
                            turn_dur = config.escape_turn_s
                    else:
                        turn_dur = config.escape_turn_s
                    escape_phase = "turn"
                    escape_end_t = t_cur + turn_dur
                    cmd_v, cmd_w = 0.0, escape_turn_dir * config.escape_turn_rps
            elif escape_phase == "look_bump":
                # Rotate forward ±15° sonar cone toward estimated contact bearing to classify tall vs low hazard
                yaw_err = wrap(look_target_yaw - est_yaw) if look_target_yaw is not None else 0.0
                if abs(yaw_err) <= math.radians(12.0) or t_cur >= escape_end_t:
                    look_checks_done += 1
                    if look_contact_xy is not None:
                        dist_to_bump = math.hypot(look_contact_xy[0] - est_x, look_contact_xy[1] - est_y)
                        # If sonar shoots past bump point (+0.20 m), confirm low sonar-invisible hazard & reinforce mark
                        if latest_sonar is None or latest_sonar > dist_to_bump + 0.20:
                            low_obstacles_verified += 1
                            _stamp_tactile_obstacle(look_contact_xy[0], look_contact_xy[1], config.tactile_mark_radius_m * 1.15)
                    look_target_yaw = None
                    look_contact_xy = None
                    escape_phase = "turn"
                    escape_end_t = t_cur + config.escape_turn_s
                    cmd_v, cmd_w = 0.0, escape_turn_dir * config.escape_turn_rps
                else:
                    cmd_v, cmd_w = 0.0, clamp(2.2 * yaw_err, -config.escape_turn_rps, config.escape_turn_rps)
            elif escape_phase == "turn":
                if t_cur < escape_end_t:
                    cmd_v, cmd_w = 0.0, escape_turn_dir * config.escape_turn_rps
                else:
                    escape_phase = None
                    _refresh_nav_grid()
                    path = None
                    cmd_v, cmd_w = 0.0, 0.0
            elif nav_state == "done":
                cmd_v, cmd_w = 0.0, 0.0
            else:
                # Scripted hard-brake negative test maneuver (zero physical obstacle)
                if (
                    scenario.forced_brake_time_s is not None
                    and scenario.forced_brake_time_s <= t_cur <= scenario.forced_brake_time_s + 0.35
                ):
                    cmd_v, cmd_w = 0.0, 0.0
                else:
                    goal_xy = goals[goal_idx]
                    # Check true arrival on estimated pose, advance through waypoint list
                    if math.hypot(goal_xy[0] - est_x, goal_xy[1] - est_y) <= ctrl_limits.goal_tolerance:
                        if goal_idx + 1 < len(goals):
                            goal_idx += 1
                            path = None
                            controller.reset()
                            goal_xy = goals[goal_idx]
                        else:
                            nav_state = "done"
                            goal_reached_t = t_cur
                            cmd_v, cmd_w = 0.0, 0.0
                            continue

                    need_plan = (
                        path is None
                        or (t_cur - last_plan_t) >= 0.80
                        or path_blocked(grid, path, skip_m=0.14)
                    )
                    if need_plan:
                        _refresh_nav_grid()
                        new_path = plan(grid, (est_x, est_y), goal_xy, soft_cost=2.5, goal_tolerance_m=0.20)
                        if new_path is not None:
                            path = new_path
                            controller.index = 0
                        elif path is None:
                            path = [(est_x, est_y), goal_xy]
                        last_plan_t = t_cur

                    v_c, w_c, reached = controller.command(t_cur, pose_now, path, front_range=latest_sonar)
                    # Stock-encoder stall recovery for tight maze corners (zero GT):
                    # If commanded forward/turn produces near-zero wheel motion for 1.1 s, stamp ahead & back out.
                    if config.mode != "baseline_no_impact" and (abs(v_c) > 0.10 or abs(w_c) > 0.65):
                        if abs(wheel_v_meas) < 0.025 and abs(wheel_w_meas) < 0.15:
                            stall_accum_s += dt_ctrl
                        else:
                            stall_accum_s = 0.0
                    else:
                        stall_accum_s = 0.0
                    if stall_accum_s >= 1.00 and escape_phase is None:
                        stall_accum_s = 0.0
                        # Low-speed wheel stall recovery: back off & turn cleanly without unverified map writes
                        # (only H0.4 add_obstacle_evidence stamps map obstacles -> guarantees 0 phantom walls).
                        escape_linear_mps = config.escape_backoff_mps
                        escape_turn_dir = 1.0 if (int(t_cur * 10) % 2 == 0) else -1.0
                        escape_phase = "backoff"
                        escape_end_t = t_cur + config.escape_backoff_s
                        path = None
                        controller.reset()
                        cmd_v, cmd_w = escape_linear_mps, 0.0
                        continue
                    if reached:
                        if goal_idx + 1 < len(goals):
                            goal_idx += 1
                            path = None
                            controller.reset()
                        else:
                            nav_state = "done"
                            goal_reached_t = t_cur
                        cmd_v, cmd_w = 0.0, 0.0
                    else:
                        cmd_v, cmd_w = float(v_c), float(w_c)

    # Final ground-truth distance to last goal
    final_tx = float(data.xpos[chassis_bid][0])
    final_ty = float(data.xpos[chassis_bid][1])
    gx, gy = goals[-1]
    true_goal_dist_m = math.hypot(gx - final_tx, gy - final_ty)
    goal_reached_true = bool(true_goal_dist_m <= 0.24)
    slam_xy_rmse = float(np.sqrt(np.mean(np.square(slam_xy_errs)))) if slam_xy_errs else 0.0
    slam_yaw_rmse_deg = float(math.degrees(np.sqrt(np.mean(np.square(slam_yaw_errs))))) if slam_yaw_errs else 0.0
    eskf_xy_rmse = float(np.sqrt(np.mean(np.square(eskf_xy_errs)))) if eskf_xy_errs else 0.0

    # Extra repeat collisions beyond the first exploratory touch on blind-spot obstacles
    repeat_static_hits = max(0, physical_static_hits - (1 if scenario.low_curbs or scenario.pillars else 0))

    return {
        "scenario": scenario.name,
        "split": scenario.split,
        "scenario_kind": scenario.scenario_kind,
        "config_name": config.name,
        "mode": config.mode,
        "dt_s": scenario.dt,
        "goal_reached_true": goal_reached_true,
        "goal_reached_t_s": None if goal_reached_t is None else round(goal_reached_t, 3),
        "true_goal_dist_m": round(true_goal_dist_m, 4),
        "slam_xy_rmse_cm": round(slam_xy_rmse * 100.0, 3),
        "slam_yaw_rmse_deg": round(slam_yaw_rmse_deg, 3),
        "eskf_xy_rmse_cm": round(eskf_xy_rmse * 100.0, 3),
        "physical_static_hits": physical_static_hits,
        "repeat_static_hits": repeat_static_hits,
        "physical_external_hits": physical_external_hits,
        "tactile_obstacles_written": tactile_obstacles_written,
        "tactile_true_positive_obstacles": tactile_true_positive_obstacles,
        "phantom_obstacles_written": phantom_obstacles_written,
        "relocalization_sweeps": relocalization_sweeps,
        "look_checks_done": look_checks_done,
        "low_obstacles_verified": low_obstacles_verified,
        "impact_events_count": len(impact_events_log),
        "impact_events": impact_events_log,
        "slam_final_spread_m": round(float(slam.spread()[0]), 4),
        "slam_neff": round(float(slam.neff()), 2),
    }


# ------------------------------------------------------------------ Composite Scoring & Parallel Tuning


def score_episode_suite(episodes: Sequence[Mapping[str, object]]) -> dict[str, object]:
    """Aggregate SLAM + navigation + impact quality metrics and compute transparent tuning score."""
    n = max(len(episodes), 1)
    goal_rate = sum(1 for e in episodes if e["goal_reached_true"]) / n
    mean_goal_dist = sum(float(e["true_goal_dist_m"]) for e in episodes) / n
    mean_slam_xy_cm = sum(float(e["slam_xy_rmse_cm"]) for e in episodes) / n
    mean_slam_yaw_deg = sum(float(e["slam_yaw_rmse_deg"]) for e in episodes) / n
    mean_eskf_xy_cm = sum(float(e["eskf_xy_rmse_cm"]) for e in episodes) / n
    total_phantoms = sum(int(e["phantom_obstacles_written"]) for e in episodes)
    total_tp_tactile = sum(int(e["tactile_true_positive_obstacles"]) for e in episodes)
    total_repeat_hits = sum(int(e["repeat_static_hits"]) for e in episodes)
    total_reloc = sum(int(e["relocalization_sweeps"]) for e in episodes)
    reached_times = [float(e["goal_reached_t_s"]) for e in episodes if e["goal_reached_true"] and e["goal_reached_t_s"] is not None]
    mean_time_s = (sum(reached_times) / len(reached_times)) if reached_times else None

    # Transparent multi-objective score (higher is better):
    # Rewards true goal completion, low goal distance, accurate SLAM pose, zero phantom walls, and few repeat hits.
    score = (
        100.0 * goal_rate
        - 35.0 * mean_goal_dist
        - 1.2 * mean_slam_xy_cm
        - 0.35 * mean_slam_yaw_deg
        - 18.0 * total_phantoms
        - 4.5 * total_repeat_hits
        + 4.0 * min(total_tp_tactile, 4)
        + 3.0 * min(total_reloc, 2)
    )
    return {
        "n_scenarios": len(episodes),
        "goal_completion_rate": round(goal_rate, 4),
        "mean_true_goal_dist_m": round(mean_goal_dist, 4),
        "mean_time_to_goal_s": None if mean_time_s is None else round(mean_time_s, 3),
        "mean_slam_xy_rmse_cm": round(mean_slam_xy_cm, 3),
        "mean_slam_yaw_rmse_deg": round(mean_slam_yaw_deg, 3),
        "mean_eskf_xy_rmse_cm": round(mean_eskf_xy_cm, 3),
        "total_tactile_tp_obstacles": total_tp_tactile,
        "total_phantom_obstacles": total_phantoms,
        "total_repeat_static_hits": total_repeat_hits,
        "total_relocalization_sweeps": total_reloc,
        "composite_score": round(score, 3),
    }


def default_tuning_candidates() -> list[SlamNavTuningConfig]:
    """Structured candidate grid comparing VB-0 (H0.1), VB-1 (H0.4), VB-2 (Hybrid+Gate), VB-3 (Pure Learned) & nav upgrades."""
    base = SlamNavTuningConfig(name="default_h7", mode="h7_impact")
    h04_base = tuned_h7_config()
    return [
        base,
        replace(h04_base, name="vb1_h04_tuned_baseline"),
        replace(h04_base, name="vb1_h04_norm_escape", normal_guided_escape=True),
        replace(h04_base, name="vb1_h04_norm_prob_look", normal_guided_escape=True, prob_weighted_stamping=True, look_where_you_bumped=True),
        replace(h04_base, name="vb2_hybrid_gate_base", estimator_variant="VB2"),
        replace(h04_base, name="vb2_hybrid_gate_norm_escape", estimator_variant="VB2", normal_guided_escape=True),
        replace(h04_base, name="vb2_hybrid_gate_norm_prob", estimator_variant="VB2", normal_guided_escape=True, prob_weighted_stamping=True),
        replace(h04_base, name="vb2_hybrid_gate_full_upgrades", estimator_variant="VB2", normal_guided_escape=True, prob_weighted_stamping=True, look_where_you_bumped=True),
        replace(h04_base, name="vb3_pure_learned_base", estimator_variant="VB3"),
        replace(h04_base, name="vb3_pure_learned_norm_escape", estimator_variant="VB3", normal_guided_escape=True),
    ]


def _worker_run_episode(task: tuple[NavArenaScenario, SlamNavTuningConfig]) -> dict[str, object]:
    scenario, config = task
    return run_slam_nav_episode(scenario, config)


def evaluate_configs_parallel(
    scenarios: Sequence[NavArenaScenario],
    configs: Sequence[SlamNavTuningConfig],
    *,
    workers: int = 1,
) -> dict[str, list[dict[str, object]]]:
    """Evaluate every `(config, scenario)` deterministically using `workers` CPU processes."""
    tasks: list[tuple[NavArenaScenario, SlamNavTuningConfig]] = [
        (sc, cfg) for cfg in configs for sc in scenarios
    ]
    if workers > 1 and len(tasks) > 1:
        ctx = multiprocessing.get_context("forkserver")
        with ProcessPoolExecutor(max_workers=min(workers, len(tasks)), mp_context=ctx) as pool:
            results = list(pool.map(_worker_run_episode, tasks))
    else:
        results = [_worker_run_episode(t) for t in tasks]

    grouped: dict[str, list[dict[str, object]]] = {cfg.name: [] for cfg in configs}
    for res in results:
        grouped[str(res["config_name"])].append(res)
    return grouped


def run_tuning_campaign(
    *,
    workers: int = 1,
    train_scenarios: Sequence[NavArenaScenario] | None = None,
    held_out_scenarios: Sequence[NavArenaScenario] | None = None,
    candidates: Sequence[SlamNavTuningConfig] | None = None,
    run_fine_dt_check: bool = True,
) -> dict[str, object]:
    """Tune SLAM + navigation + H0 impact parameters on train rooms, then validate on disjoint held-out rooms."""
    train_sc = tuple(default_train_scenarios() if train_scenarios is None else train_scenarios)
    held_sc = tuple(default_held_out_scenarios() if held_out_scenarios is None else held_out_scenarios)
    cand_list = list(default_tuning_candidates() if candidates is None else candidates)

    # Baselines evaluated alongside tuning candidates
    baseline_no_impact = SlamNavTuningConfig(name="baseline_no_impact", mode="baseline_no_impact")
    naive_bump = SlamNavTuningConfig(name="naive_bump_always_wall", mode="naive_bump_always_wall", trigger_accel_mps2=9.5, tactile_mark_radius_m=0.14)
    default_h7 = SlamNavTuningConfig(name="default_h7", mode="h7_impact")

    # 1. Evaluate all tuning candidates on TRAIN arenas only
    train_grouped = evaluate_configs_parallel(train_sc, cand_list, workers=workers)
    train_leaderboard = []
    for cfg in cand_list:
        eps = train_grouped[cfg.name]
        summary = score_episode_suite(eps)
        train_leaderboard.append({
            "config": asdict(cfg),
            "summary": summary,
            "episodes": eps,
        })
    train_leaderboard.sort(key=lambda r: float(r["summary"]["composite_score"]), reverse=True)
    best_cfg_dict = train_leaderboard[0]["config"]
    best_cfg = SlamNavTuningConfig(**{**best_cfg_dict, "name": "tuned_h7"})

    # 2. Matched evaluation of 4 system modes on BOTH train and disjoint held-out arenas
    eval_modes = [baseline_no_impact, naive_bump, default_h7, best_cfg]
    train_matched = evaluate_configs_parallel(train_sc, eval_modes, workers=workers)
    held_matched = evaluate_configs_parallel(held_sc, eval_modes, workers=workers)

    comparison = {}
    for cfg in eval_modes:
        comparison[cfg.name] = {
            "config": asdict(cfg),
            "train_summary": score_episode_suite(train_matched[cfg.name]),
            "held_out_summary": score_episode_suite(held_matched[cfg.name]),
            "train_episodes": train_matched[cfg.name],
            "held_out_episodes": held_matched[cfg.name],
        }

    # 3. Optional finer-timestep convergence check (dt = 0.001 s) on held-out low-curb & external-strike rooms
    fine_dt_report = None
    if run_fine_dt_check and held_sc:
        fine_subset = tuple(replace(sc, dt=0.001) for sc in held_sc[:3])
        fine_res = evaluate_configs_parallel(fine_subset, [best_cfg], workers=min(workers, len(fine_subset)))
        fine_dt_report = {
            "dt_s": 0.001,
            "summary": score_episode_suite(fine_res[best_cfg.name]),
            "episodes": fine_res[best_cfg.name],
        }

    return {
        "schema_version": "openmbot.mujoco.slam_nav_impact_tuning.v1",
        "simulation_only": True,
        "physical_actuation_authorized": False,
        "esp32_lx6_measured": False,
        "selected_tuned_config": asdict(best_cfg),
        "selected_from_candidate": train_leaderboard[0]["config"]["name"],
        "train_leaderboard": [
            {"name": r["config"]["name"], "summary": r["summary"]}
            for r in train_leaderboard
        ],
        "matched_comparison": comparison,
        "fine_dt_convergence": fine_dt_report,
    }


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--workers", type=int, default=1)
    parser.add_argument("--no-fine-dt", action="store_true")
    parser.add_argument("--out", type=Path, required=True)
    args = parser.parse_args()

    report = run_tuning_campaign(workers=args.workers, run_fine_dt_check=not args.no_fine_dt)
    args.out.parent.mkdir(parents=True, exist_ok=True)
    args.out.write_text(json.dumps(report, indent=2) + "\n")

    compact = {
        "out": str(args.out),
        "selected_from_candidate": report["selected_from_candidate"],
        "selected_tuned_config": report["selected_tuned_config"],
        "held_out_comparison": {
            k: v["held_out_summary"] for k, v in report["matched_comparison"].items()
        },
        "train_comparison": {
            k: v["train_summary"] for k, v in report["matched_comparison"].items()
        },
        "fine_dt_summary": None if report["fine_dt_convergence"] is None else report["fine_dt_convergence"]["summary"],
    }
    print(json.dumps(compact, indent=2))


if __name__ == "__main__":
    main()
