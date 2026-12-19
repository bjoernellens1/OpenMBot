"""Procedural gravity-driven MuJoCo impact playground & MAP-Elites coverage-driven scenario factory.

Consolidates MuJoCo as the primary contact-physics research engine for 6D impact sensing
under OpenMBot C5 (Refs #127), reusing :func:`sim.mujoco.robot_model.stock_model` and
bridging directly into PR #200's shared engine-agnostic interfaces:
  * :class:`openmbot.impact_sensor_model.ContactTrace`
  * :class:`openmbot.impact_sensor_model.MeasurementConditionedSensorModel`
  * :func:`openmbot.impact_6d.estimate_impact_6d`
  * :mod:`openmbot.impact_estimators`

Design highlights:
  * **Procedural gravity-driven playground**: inclined/banked surfaces, randomized robot
    yaw, obstacle geometry/height/stiffness/damping/friction, surface bumps, motor modes
    (``released``, ``braking``, ``driving``, ``rotating``), and dynamic falling/rolling
    external objects for externally induced impacts.
  * **Anti-shortcut scientific control**: independent held-out flat-floor environments
    (``inclination_deg == 0.0``, ``bank_deg == 0.0``) covering ``flat_floor_driving``,
    ``stationary_external_strike``, ``active_rotation_strike``, ``unseen_obstacle_geometry``,
    and ``simultaneous_contacts`` so models trained on inclined playgrounds are tested
    strictly against flat-floor generalization with zero gravity-direction shortcuts.
  * **Coverage-driven MAP-Elites scenario search**: optimizes dataset diversity across
    contact sector, impulse direction/magnitude, angular impulse, pre-impact twist,
    contact duration, and simultaneous contacts, benchmarked against equal-budget pure
    random sampling.

Offline acoustic and IMU sensor conditioning is strictly decoupled from MuJoCo step loops.
"""
from __future__ import annotations

import argparse
from dataclasses import asdict, dataclass, replace
import json
import math
from pathlib import Path
from typing import Mapping, Sequence
import xml.etree.ElementTree as ET

import mujoco
import numpy as np

from openmbot.impact_6d import (
    GRAVITY_M_S2,
    MATERIAL_ACOUSTICS,
    MBot2RigidBody,
    classify_sector,
    estimate_impact_6d,
)
from openmbot.impact_estimators import (
    ClassicalBayesianEstimator,
    HybridPhysicsLearnedEstimator,
    LearnedFP32Estimator,
    compare_three_estimator_families,
)
from openmbot.impact_sensor_model import (
    ContactForceChannel,
    ContactTrace,
    MeasurementConditionedSensorModel,
)
from openmbot.model import mbot2_spec as spec
from sim.mujoco.robot_model import node, stock_model


MOTOR_MODES = ("released", "braking", "driving", "rotating")
OBSTACLE_SHAPES = ("wall", "post", "wedge", "dual_post", "curb", "none")
FLAT_FLOOR_CONTROL_KINDS = (
    "flat_floor_driving",
    "stationary_external_strike",
    "active_rotation_strike",
    "unseen_obstacle_geometry",
    "simultaneous_contacts",
)

# Robot geoms belonging to the mBot2 body (used to isolate non-floor impact contacts)
_WHEEL_CASTER_GEOMS = frozenset({"left_tread", "right_tread", "caster_contact"})
_FLOOR_GEOMS = frozenset({"floor"})


@dataclass(frozen=True)
class PlaygroundScenario:
    """Declarative genome for one procedural MuJoCo impact playground rollout."""

    name: str
    env_kind: str = "inclined_obstacle"
    inclination_deg: float = 14.0
    bank_deg: float = 0.0
    robot_yaw_deg: float = 0.0
    motor_mode: str = "released"           # released | braking | driving | rotating
    drive_v_cmd: float = 0.0               # m/s target linear speed when driving
    drive_w_cmd: float = 0.0               # rad/s target yaw rate when rotating/curving
    obstacle_shape: str = "wall"           # wall | post | wedge | dual_post | curb | none
    obstacle_dist_m: float = 0.24
    obstacle_lateral_m: float = 0.0
    obstacle_height_m: float = 0.14
    obstacle_angle_deg: float = 0.0
    solref_timeconst: float = 0.006        # MuJoCo contact stiffness time constant (s)
    solref_dampratio: float = 0.90         # MuJoCo contact damping ratio
    friction: float = 0.60
    surface_roughness_m: float = 0.0       # optional small floor bump height (m)
    external_object: bool = False
    ext_shape: str = "sphere"              # sphere | box | cylinder
    ext_mass_kg: float = 0.18
    ext_radius_m: float = 0.026
    ext_pos_rel_m: tuple[float, float, float] = (0.0, 0.22, 0.055)
    ext_vel_m_s: tuple[float, float, float] = (0.0, -1.6, 0.0)
    material: str = "wood"
    dt: float = 0.001
    duration_s: float = 0.65

    def __post_init__(self):
        if self.motor_mode not in MOTOR_MODES:
            raise ValueError(f"Unknown motor_mode {self.motor_mode!r}; expected {MOTOR_MODES}")
        if self.obstacle_shape not in OBSTACLE_SHAPES:
            raise ValueError(f"Unknown obstacle_shape {self.obstacle_shape!r}; expected {OBSTACLE_SHAPES}")
        if self.env_kind in FLAT_FLOOR_CONTROL_KINDS:
            if abs(self.inclination_deg) > 1e-9 or abs(self.bank_deg) > 1e-9:
                raise ValueError(
                    f"Held-out flat-floor control {self.env_kind!r} MUST have zero slope "
                    f"(got inclination_deg={self.inclination_deg}, bank_deg={self.bank_deg})"
                )


# ------------------------------------------------------------------ MJCF procedural world builder


def _gravity_for_slope(inclination_deg: float, bank_deg: float) -> tuple[float, float, float]:
    inc = math.radians(inclination_deg)
    bnk = math.radians(bank_deg)
    gx = GRAVITY_M_S2 * math.sin(inc) * math.cos(bnk)
    gy = -GRAVITY_M_S2 * math.sin(bnk)
    gz = -GRAVITY_M_S2 * math.cos(inc) * math.cos(bnk)
    return (gx, gy, gz)


def _yaw_quat_wxyz(yaw_rad: float) -> tuple[float, float, float, float]:
    return (math.cos(0.5 * yaw_rad), 0.0, 0.0, math.sin(0.5 * yaw_rad))


def build_playground_mjcf(scenario: PlaygroundScenario) -> tuple[str, dict[str, bytes]]:
    """Build a MuJoCo MJCF XML + mesh asset bundle for ``scenario`` reusing ``stock_model``."""
    base_xml, assets = stock_model(dt=scenario.dt, visuals=False, stand=False, mass_profile="stock")
    root = ET.fromstring(base_xml)

    # Set gravity vector encoding ramp inclination & bank (exact equivalence to tilted plane)
    option = root.find("option")
    assert option is not None
    gx, gy, gz = _gravity_for_slope(scenario.inclination_deg, scenario.bank_deg)
    option.set("gravity", f"{gx:.9g} {gy:.9g} {gz:.9g}")

    world = root.find("worldbody")
    assert world is not None

    # Orient robot chassis on the surface according to robot_yaw_deg
    chassis = world.find('body[@name="chassis"]')
    assert chassis is not None
    qw, qx, qy, qz = _yaw_quat_wxyz(math.radians(scenario.robot_yaw_deg))
    chassis.set("quat", f"{qw:.9g} {qx:.9g} {qy:.9g} {qz:.9g}")

    # Update floor friction
    floor = world.find('geom[@name="floor"]')
    if floor is not None:
        floor.set("friction", f"{scenario.friction:.4g} 0.003 0.0001")

    solref = (scenario.solref_timeconst, scenario.solref_dampratio)
    fric = (scenario.friction, 0.002, 0.0001)

    # Optional subtle surface roughness strips along the path
    if scenario.surface_roughness_m > 1e-4:
        h = scenario.surface_roughness_m
        for idx, x_pos in enumerate((0.08, 0.16)):
            node(
                world, "geom", name=f"floor_rough_{idx}", type="box",
                pos=(x_pos, 0.0, 0.5 * h), size=(0.012, 0.40, 0.5 * h),
                contype=1, conaffinity=2, friction=fric, solref=solref,
                rgba=(0.45, 0.45, 0.42, 1.0),
            )

    # Add static obstacle geometry (contype=1, conaffinity=2 collides with robot contype=2)
    shape = scenario.obstacle_shape
    ox = scenario.obstacle_dist_m
    oy = scenario.obstacle_lateral_m
    oh = scenario.obstacle_height_m
    oq = _yaw_quat_wxyz(math.radians(scenario.obstacle_angle_deg))
    if shape == "wall":
        node(
            world, "geom", name="obs_wall", type="box",
            pos=(ox, oy, 0.5 * oh), quat=oq, size=(0.020, 0.35, 0.5 * oh),
            contype=1, conaffinity=2, friction=fric, solref=solref,
            rgba=(0.82, 0.36, 0.18, 1.0),
        )
    elif shape == "post":
        node(
            world, "geom", name="obs_post", type="cylinder",
            pos=(ox, oy, 0.5 * oh), size=(0.022, 0.5 * oh),
            contype=1, conaffinity=2, friction=fric, solref=solref,
            rgba=(0.75, 0.25, 0.22, 1.0),
        )
    elif shape == "wedge":
        # Two angled faces forming a sharp corner wedge (unseen obstacle geometry)
        for side, ang_off in (("l", 35.0), ("r", -35.0)):
            wq = _yaw_quat_wxyz(math.radians(scenario.obstacle_angle_deg + ang_off))
            node(
                world, "geom", name=f"obs_wedge_{side}", type="box",
                pos=(ox + 0.035, oy + (0.045 if side == "l" else -0.045), 0.5 * oh),
                quat=wq, size=(0.014, 0.09, 0.5 * oh),
                contype=1, conaffinity=2, friction=fric, solref=solref,
                rgba=(0.78, 0.52, 0.16, 1.0),
            )
    elif shape == "dual_post":
        # Two laterally separated posts positioned for simultaneous/rapid dual-point chassis contact
        for side, dy in (("left", 0.036), ("right", -0.036)):
            node(
                world, "geom", name=f"obs_dual_{side}", type="cylinder",
                pos=(ox, oy + dy, 0.5 * oh), size=(0.015, 0.5 * oh),
                contype=1, conaffinity=2, friction=fric, solref=solref,
                rgba=(0.62, 0.22, 0.55, 1.0),
            )
    elif shape == "curb":
        curb_h = min(oh, 0.032)
        node(
            world, "geom", name="obs_curb", type="box",
            pos=(ox, oy, 0.5 * curb_h), quat=oq, size=(0.035, 0.35, 0.5 * curb_h),
            contype=1, conaffinity=2, friction=fric, solref=solref,
            rgba=(0.55, 0.50, 0.35, 1.0),
        )

    # Optional dynamic external striker body (contype=3, conaffinity=3 collides with floor & robot)
    if scenario.external_object:
        ext_body = node(world, "body", name="external_striker", pos=scenario.ext_pos_rel_m)
        node(ext_body, "freejoint", name="external_striker_joint")
        r = scenario.ext_radius_m
        m = scenario.ext_mass_kg
        i_val = 0.4 * m * r * r
        node(ext_body, "inertial", pos=(0.0, 0.0, 0.0), mass=m, diaginertia=(i_val, i_val, i_val))
        if scenario.ext_shape == "box":
            g_attrs = {"type": "box", "size": (r, r, r)}
        elif scenario.ext_shape == "cylinder":
            g_attrs = {"type": "cylinder", "size": (r, r)}
        else:
            g_attrs = {"type": "sphere", "size": (r,)}
        node(
            ext_body, "geom", name="ext_striker_geom",
            contype=3, conaffinity=3, friction=fric, solref=solref,
            rgba=(0.95, 0.78, 0.14, 1.0), **g_attrs,
        )

    return ET.tostring(root, encoding="unicode"), assets


# ------------------------------------------------------------------ Native MuJoCo rollout -> ContactTrace


def _motor_control_torques(
    scenario: PlaygroundScenario,
    wl_rad_s: float,
    wr_rad_s: float,
) -> tuple[float, float, float, float]:
    """Compute wheel motor torques (N·m) and commanded (v_cmd, w_cmd) for each motor mode."""
    stall = 0.145
    brake = 0.115
    if scenario.motor_mode == "released":
        return 0.0, 0.0, 0.0, 0.0
    if scenario.motor_mode == "braking":
        tl = float(np.clip(-0.04 * wl_rad_s, -brake, brake))
        tr = float(np.clip(-0.04 * wr_rad_s, -brake, brake))
        return tl, tr, 0.0, 0.0
    # driving or rotating: simple P-velocity controller matching wheel kinematics
    v_cmd = scenario.drive_v_cmd
    w_cmd = scenario.drive_w_cmd
    vl_ref = (v_cmd - w_cmd * spec.HALF_TRACK_M) / spec.WHEEL_RADIUS_M
    vr_ref = (v_cmd + w_cmd * spec.HALF_TRACK_M) / spec.WHEEL_RADIUS_M
    tl = float(np.clip(0.012 * (vl_ref - wl_rad_s), -stall, stall))
    tr = float(np.clip(0.012 * (vr_ref - wr_rad_s), -stall, stall))
    return tl, tr, v_cmd, w_cmd


def run_mujoco_episode(
    scenario: PlaygroundScenario,
    *,
    sensor_model: MeasurementConditionedSensorModel | None = None,
    sensor_seed: int = 0,
    body: MBot2RigidBody | None = None,
) -> dict[str, object]:
    """Execute one native MuJoCo rollout and return ground-truth ContactTrace + optional sensor obs."""
    body = MBot2RigidBody.stock() if body is None else body
    xml_str, assets = build_playground_mjcf(scenario)
    model = mujoco.MjModel.from_xml_string(xml_str, assets=assets)
    data = mujoco.MjData(model)
    mujoco.mj_resetData(model, data)

    # Set initial velocity of dynamic external striker if present
    if scenario.external_object:
        ext_jid = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, "external_striker_joint")
        ext_dof = int(model.jnt_dofadr[ext_jid])
        data.qvel[ext_dof:ext_dof + 3] = np.asarray(scenario.ext_vel_m_s, dtype=np.float64)

    mujoco.mj_forward(model, data)

    chassis_bid = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, "chassis")
    l_jid = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, "left_hinge")
    r_jid = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, "right_hinge")
    l_dof = int(model.jnt_dofadr[l_jid])
    r_dof = int(model.jnt_dofadr[r_jid])

    # Map geom IDs to names & robot membership
    robot_body_ids = {
        mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, bname)
        for bname in ("chassis", "left_wheel", "right_wheel", "caster")
    }
    geom_names = [mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_GEOM, gid) or f"g{gid}" for gid in range(model.ngeom)]
    geom_is_robot = [int(model.geom_bodyid[gid]) in robot_body_ids for gid in range(model.ngeom)]
    geom_is_floor = [name in _FLOOR_GEOMS or name.startswith("floor_rough_") for name in geom_names]

    n_steps = max(2, int(round(scenario.duration_s / scenario.dt)))
    t_arr = np.zeros(n_steps, dtype=np.float64)
    v_com_world = np.zeros((n_steps, 3), dtype=np.float64)
    rot_wb_all = np.zeros((n_steps, 3, 3), dtype=np.float64)
    omega_body = np.zeros((n_steps, 3), dtype=np.float64)
    up_body = np.zeros((n_steps, 3), dtype=np.float64)
    cmd_v_arr = np.zeros(n_steps, dtype=np.float64)
    cmd_w_arr = np.zeros(n_steps, dtype=np.float64)
    wheel_v_arr = np.zeros(n_steps, dtype=np.float64)
    wheel_w_arr = np.zeros(n_steps, dtype=np.float64)

    g_world = np.asarray(model.opt.gravity, dtype=np.float64)
    g_norm = max(float(np.linalg.norm(g_world)), 1e-9)
    up_world = -g_world / g_norm

    # Per-obstacle contact force accumulation
    channel_forces: dict[str, np.ndarray] = {}
    channel_pts: dict[str, np.ndarray] = {}
    channel_nrms: dict[str, np.ndarray] = {}
    channel_weights: dict[str, float] = {}
    total_f_body = np.zeros((n_steps, 3), dtype=np.float64)
    total_tau_body = np.zeros((n_steps, 3), dtype=np.float64)
    simultaneous_counts = np.zeros(n_steps, dtype=np.int32)
    f6 = np.zeros(6, dtype=np.float64)
    hit_external_striker = False

    for k in range(n_steps):
        wl = float(data.qvel[l_dof])
        wr = float(data.qvel[r_dof])
        tl, tr, cv, cw = _motor_control_torques(scenario, wl, wr)
        data.ctrl[0] = tl
        data.ctrl[1] = tr
        mujoco.mj_step(model, data)

        t_arr[k] = float(data.time)
        rot_wb = data.xmat[chassis_bid].reshape(3, 3).copy()
        rot_wb_all[k] = rot_wb
        pos_chassis = data.xpos[chassis_bid].copy()

        # Body-frame angular velocity and world CoM velocity (cvel is [ang_w(3), lin_w(3)] at subtree CoM)
        cvel = np.zeros(6, dtype=np.float64)
        mujoco.mj_objectVelocity(model, data, mujoco.mjtObj.mjOBJ_BODY, chassis_bid, cvel, 0)
        omega_body[k] = rot_wb.T @ cvel[:3]
        v_com_world[k] = cvel[3:6]
        up_body[k] = rot_wb.T @ up_world

        wl_post = float(data.qvel[l_dof])
        wr_post = float(data.qvel[r_dof])
        vl_m = wl_post * spec.WHEEL_RADIUS_M
        vr_m = wr_post * spec.WHEEL_RADIUS_M
        wheel_v_arr[k] = 0.5 * (vl_m + vr_m)
        wheel_w_arr[k] = (vr_m - vl_m) / spec.WHEEL_TRACK_M
        cmd_v_arr[k] = cv
        cmd_w_arr[k] = cw

        # Inspect active contacts for non-floor obstacle / external-striker hits
        distinct_obs_geoms = set()
        for ci in range(int(data.ncon)):
            con = data.contact[ci]
            g1, g2 = int(con.geom1), int(con.geom2)
            r1, r2 = geom_is_robot[g1], geom_is_robot[g2]
            if r1 == r2:
                continue  # neither or both robot
            robot_g = g1 if r1 else g2
            other_g = g2 if r1 else g1
            if geom_is_floor[other_g]:
                continue  # ground support contact, not an obstacle impact
            # Compute contact wrench in contact frame (force exerted BY geom1 ON geom2 in MuJoCo)
            mujoco.mj_contactForce(model, data, ci, f6)
            frame = con.frame.reshape(3, 3)  # rows are [normal(g1->g2), t1, t2]
            f_world_on_g2 = frame.T @ f6[:3]
            # Force exerted ON robot body:
            f_world_on_robot = f_world_on_g2 if r2 else -f_world_on_g2
            # Outward normal of robot surface points FROM robot TOWARD obstacle:
            n_world_outward = frame[0] if r1 else -frame[0]

            f_mag = float(np.linalg.norm(f_world_on_robot))
            if f_mag < 1e-4:
                continue

            other_name = geom_names[other_g]
            if other_name == "ext_striker_geom":
                hit_external_striker = True
            distinct_obs_geoms.add((other_name, geom_names[robot_g]))

            f_b = rot_wb.T @ f_world_on_robot
            p_b = rot_wb.T @ (con.pos - pos_chassis)
            n_b = rot_wb.T @ n_world_outward
            tau_b = np.cross(p_b - body.com_vec, f_b)

            total_f_body[k] += f_b
            total_tau_body[k] += tau_b

            if other_name not in channel_forces:
                channel_forces[other_name] = np.zeros((n_steps, 3), dtype=np.float64)
                channel_pts[other_name] = np.zeros(3, dtype=np.float64)
                channel_nrms[other_name] = np.zeros(3, dtype=np.float64)
                channel_weights[other_name] = 0.0
            channel_forces[other_name][k] += f_b
            channel_pts[other_name] += f_mag * p_b
            channel_nrms[other_name] += f_mag * n_b
            channel_weights[other_name] += f_mag

        simultaneous_counts[k] = len(distinct_obs_geoms)

    # Compute true CoM linear acceleration in body frame & angular acceleration
    a_world = np.gradient(v_com_world, t_arr, axis=0, edge_order=2 if n_steps >= 3 else 1)
    a_com_body = np.einsum("kji,kj->ki", rot_wb_all, a_world)
    alpha_body = np.gradient(omega_body, t_arr, axis=0, edge_order=2 if n_steps >= 3 else 1)

    channels = []
    for name, f_mat in channel_forces.items():
        w = max(channel_weights[name], 1e-9)
        pt = channel_pts[name] / w
        nrm = channel_nrms[name] / w
        nn = float(np.linalg.norm(nrm))
        if nn > 1e-9:
            nrm = nrm / nn
        channels.append(
            ContactForceChannel(
                contact_point_body_m=tuple(float(v) for v in pt),
                contact_normal_body=tuple(float(v) for v in nrm),
                force_body_n=f_mat,
                material=scenario.material,
                body_name=name,
            )
        )

    trace = ContactTrace(
        t_s=t_arr,
        a_com_body_m_s2=a_com_body,
        omega_body_rad_s=omega_body,
        alpha_body_rad_s2=alpha_body,
        up_body=up_body,
        cmd_v_m_s=cmd_v_arr,
        cmd_w_rad_s=cmd_w_arr,
        wheel_v_m_s=wheel_v_arr,
        wheel_w_rad_s=wheel_w_arr,
        contacts=tuple(channels),
        source_engine="mujoco",
    )

    # Aggregate ground-truth impact summary
    f_mags = np.linalg.norm(total_f_body, axis=1)
    peak_f_mag = float(np.max(f_mags))
    has_contact = peak_f_mag >= 1.5
    trapz = np.trapezoid if hasattr(np, "trapezoid") else np.trapz

    if has_contact:
        active_idx = np.where(f_mags >= 0.10 * peak_f_mag)[0]
        i0 = int(active_idx[0])
        i1 = int(active_idx[-1])
        impact_onset_s = float(t_arr[i0])
        # Duration of primary contact burst (up to first 120 ms window)
        burst_end = min(i1, int(np.searchsorted(t_arr, impact_onset_s + 0.120)))
        contact_duration_ms = float(max(scenario.dt * 1e3, (t_arr[burst_end] - t_arr[i0]) * 1e3))

        # Force-weighted overall contact point & normal across channels
        w_sum = sum(channel_weights.values())
        pt_gt = sum(channel_pts[nm] for nm in channel_pts) / max(w_sum, 1e-9)
        nrm_gt = sum(channel_nrms[nm] for nm in channel_nrms) / max(w_sum, 1e-9)
        nn = float(np.linalg.norm(nrm_gt))
        if nn > 1e-9:
            nrm_gt = nrm_gt / nn

        # Integrate 6D impulse over primary contact burst
        j_win_end = min(n_steps - 1, max(i0 + 2, int(np.searchsorted(t_arr, impact_onset_s + max(contact_duration_ms * 1e-3, 0.020)))))
        lin_imp = trapz(total_f_body[i0:j_win_end + 1], t_arr[i0:j_win_end + 1], axis=0)
        ang_imp = trapz(total_tau_body[i0:j_win_end + 1], t_arr[i0:j_win_end + 1], axis=0)
        pk = int(np.argmax(f_mags))
        peak_f = total_f_body[pk]
        peak_tau = total_tau_body[pk]
        sector = classify_sector(pt_gt, nrm_gt)
        max_sim_contacts = int(np.max(simultaneous_counts))

        # Pre-impact linear & yaw velocity just before contact onset
        pre_i = max(0, i0 - 2)
        v_pre_body = rot_wb_all[pre_i].T @ v_com_world[pre_i]
        v_pre_speed = float(np.linalg.norm(v_pre_body[:2]))
        w_pre_yaw = float(omega_body[pre_i, 2])

        origin = "externally_induced" if hit_external_striker else "self_induced"
        if hit_external_striker:
            exp_hyp = "sustained_external_push" if contact_duration_ms >= 45.0 else "moving_external_object"
            exp_slam = "inflate_pose_uncertainty_only"
        else:
            exp_hyp = "stationary_obstacle"
            exp_slam = "update_static_map_and_uncertainty"
    else:
        impact_onset_s = None
        contact_duration_ms = 0.0
        pt_gt = None
        nrm_gt = None
        lin_imp = np.zeros(3, dtype=np.float64)
        ang_imp = np.zeros(3, dtype=np.float64)
        peak_f = np.zeros(3, dtype=np.float64)
        peak_tau = np.zeros(3, dtype=np.float64)
        sector = "none"
        max_sim_contacts = 0
        v_pre_speed = float(np.mean(np.abs(wheel_v_arr)))
        w_pre_yaw = float(np.mean(np.abs(wheel_w_arr)))
        origin = "no_contact"
        exp_hyp = "internal_disturbance" if scenario.motor_mode in ("braking", "driving", "rotating") else "unknown"
        exp_slam = "none"

    result = {
        "trial_id": scenario.name,
        "source_backend": "mujoco_playground",
        "scenario_kind": scenario.env_kind,
        "scenario": asdict(scenario),
        "is_contact": has_contact,
        "impact_origin": origin,
        "expected_hypothesis": exp_hyp,
        "expected_slam_action": exp_slam,
        "impact_time_s": impact_onset_s,
        "contact_duration_ms": round(contact_duration_ms, 2),
        "max_simultaneous_contacts": max_sim_contacts,
        "impact_sector": sector,
        "contact_point_body_m": pt_gt.tolist() if pt_gt is not None else None,
        "contact_normal_body": nrm_gt.tolist() if nrm_gt is not None else None,
        "force_body_n": peak_f.tolist(),
        "torque_body_nm": peak_tau.tolist(),
        "wrench_6d": np.concatenate((peak_f, peak_tau)).tolist(),
        "impulse_6d": np.concatenate((lin_imp, ang_imp)).tolist(),
        "pre_speed_m_s": round(v_pre_speed, 4),
        "pre_yaw_rate_rad_s": round(w_pre_yaw, 4),
        "contact_trace": trace,
        "finite_ok": bool(np.all(np.isfinite(a_com_body)) and np.all(np.isfinite(omega_body))),
    }

    # Offline measurement-conditioned sensor synthesis (decoupled from physics step loop!)
    if sensor_model is not None:
        obs = sensor_model.observe(trace, seed=sensor_seed)
        result.update({
            "conditioned_on": obs["conditioned_on"],
            "ring": obs["ring"],
            "t_s": obs["t_s"],
            "accel_imu": obs["accel_imu"],
            "gyro": obs["gyro"],
            "cmd_v_m_s": obs["cmd_v_m_s"],
            "cmd_w_rad_s": obs["cmd_w_rad_s"],
            "wheel_v_m_s": obs["wheel_v_m_s"],
            "wheel_w_rad_s": obs["wheel_w_rad_s"],
            "up": obs["up"],
            "audio": obs["audio"],
            "audio_rate_hz": obs["audio_rate_hz"],
        })
    return result


# ------------------------------------------------------------------ Held-out flat-floor anti-shortcut suite


def flat_floor_control_scenarios(*, dt: float = 0.001) -> list[PlaygroundScenario]:
    """Independent flat-floor held-out test environments (inclination_deg == 0.0 strictly)."""
    return [
        PlaygroundScenario(
            name="ff_drive_front_wall",
            env_kind="flat_floor_driving",
            inclination_deg=0.0, bank_deg=0.0, robot_yaw_deg=0.0,
            motor_mode="driving", drive_v_cmd=0.45, drive_w_cmd=0.0,
            obstacle_shape="wall", obstacle_dist_m=0.22, obstacle_angle_deg=0.0,
            material="wood", dt=dt, duration_s=0.65,
        ),
        PlaygroundScenario(
            name="ff_drive_rear_wall",
            env_kind="flat_floor_driving",
            inclination_deg=0.0, bank_deg=0.0, robot_yaw_deg=180.0,
            motor_mode="driving", drive_v_cmd=-0.42, drive_w_cmd=0.0,
            obstacle_shape="wall", obstacle_dist_m=0.21, obstacle_angle_deg=0.0,
            material="drywall", dt=dt, duration_s=0.65,
        ),
        PlaygroundScenario(
            name="ff_stationary_ext_side",
            env_kind="stationary_external_strike",
            inclination_deg=0.0, bank_deg=0.0, robot_yaw_deg=0.0,
            motor_mode="released", obstacle_shape="none",
            external_object=True, ext_shape="sphere", ext_mass_kg=0.24, ext_radius_m=0.028,
            ext_pos_rel_m=(0.02, 0.24, 0.055), ext_vel_m_s=(0.0, -1.8, 0.0),
            material="metal", dt=dt, duration_s=0.55,
        ),
        PlaygroundScenario(
            name="ff_stationary_ext_top",
            env_kind="stationary_external_strike",
            inclination_deg=0.0, bank_deg=0.0, robot_yaw_deg=0.0,
            motor_mode="released", obstacle_shape="none",
            external_object=True, ext_shape="box", ext_mass_kg=0.18, ext_radius_m=0.022,
            ext_pos_rel_m=(0.01, 0.0, 0.28), ext_vel_m_s=(0.0, 0.0, -1.2),
            material="plastic", dt=dt, duration_s=0.55,
        ),
        PlaygroundScenario(
            name="ff_active_rotation_post",
            env_kind="active_rotation_strike",
            inclination_deg=0.0, bank_deg=0.0, robot_yaw_deg=0.0,
            motor_mode="rotating", drive_v_cmd=0.35, drive_w_cmd=2.4,
            obstacle_shape="post", obstacle_dist_m=0.19, obstacle_lateral_m=0.075,
            material="metal", dt=dt, duration_s=0.65,
        ),
        PlaygroundScenario(
            name="ff_unseen_wedge",
            env_kind="unseen_obstacle_geometry",
            inclination_deg=0.0, bank_deg=0.0, robot_yaw_deg=0.0,
            motor_mode="driving", drive_v_cmd=0.44, drive_w_cmd=0.2,
            obstacle_shape="wedge", obstacle_dist_m=0.20, obstacle_lateral_m=0.02,
            obstacle_angle_deg=15.0, material="wood", dt=dt, duration_s=0.65,
        ),
        PlaygroundScenario(
            name="ff_simultaneous_dual_post",
            env_kind="simultaneous_contacts",
            inclination_deg=0.0, bank_deg=0.0, robot_yaw_deg=0.0,
            motor_mode="driving", drive_v_cmd=0.45, drive_w_cmd=0.0,
            obstacle_shape="dual_post", obstacle_dist_m=0.21, obstacle_lateral_m=0.0,
            material="metal", dt=dt, duration_s=0.65,
        ),
    ]


# ------------------------------------------------------------------ MAP-Elites Coverage-Driven Scenario Search


@dataclass(frozen=True)
class ImpactDescriptors:
    """7D behavioral descriptors measuring contact dataset diversity (NOT controller fitness)."""

    sector: str
    impulse_dir_bin: int      # 0..7 horizontal azimuth or 8 (vertical)
    impulse_mag_bin: int      # 0 (low <0.08), 1 (mid 0.08..0.22), 2 (high >=0.22 N·s)
    angular_impulse_bin: int  # 0 (low <0.002), 1 (mid 0.002..0.008), 2 (high >=0.008 N·m·s)
    pre_twist_bin: int        # 0 (stationary), 1 (translating), 2 (rotating/curved)
    duration_bin: int         # 0 (short <15ms), 1 (mid 15..35ms), 2 (long >=35ms)
    multi_contact_bin: int    # 0 (single contact), 1 (simultaneous >=2 contacts)

    def archive_key(self) -> tuple:
        return (
            self.sector,
            self.impulse_mag_bin,
            self.angular_impulse_bin,
            self.pre_twist_bin,
            self.multi_contact_bin,
        )


def compute_impact_descriptors(episode: Mapping[str, object]) -> ImpactDescriptors | None:
    """Extract the 7D diversity descriptors from a completed MuJoCo rollout."""
    if not episode.get("is_contact"):
        return None
    imp = np.asarray(episode["impulse_6d"], dtype=np.float64)
    j_vec, l_vec = imp[:3], imp[3:]
    j_mag = float(np.linalg.norm(j_vec))
    l_mag = float(np.linalg.norm(l_vec))
    if j_mag < 0.015:
        return None

    j_horiz = math.hypot(float(j_vec[0]), float(j_vec[1]))
    if abs(float(j_vec[2])) > 1.2 * max(j_horiz, 1e-6):
        dir_bin = 8
    else:
        az = math.degrees(math.atan2(float(j_vec[1]), float(j_vec[0])))  # -180..180
        dir_bin = int(((az + 180.0) / 45.0)) % 8

    j_bin = 0 if j_mag < 0.08 else (1 if j_mag < 0.22 else 2)
    l_bin = 0 if l_mag < 0.002 else (1 if l_mag < 0.008 else 2)

    v_pre = float(episode.get("pre_speed_m_s", 0.0))
    w_pre = abs(float(episode.get("pre_yaw_rate_rad_s", 0.0)))
    if v_pre < 0.05 and w_pre < 0.25:
        tw_bin = 0
    elif w_pre >= 0.65:
        tw_bin = 2
    else:
        tw_bin = 1

    dur = float(episode.get("contact_duration_ms", 0.0))
    dur_bin = 0 if dur < 15.0 else (1 if dur < 35.0 else 2)
    mc_bin = 1 if int(episode.get("max_simultaneous_contacts", 1)) >= 2 else 0

    return ImpactDescriptors(
        sector=str(episode["impact_sector"]),
        impulse_dir_bin=dir_bin,
        impulse_mag_bin=j_bin,
        angular_impulse_bin=l_bin,
        pre_twist_bin=tw_bin,
        duration_bin=dur_bin,
        multi_contact_bin=mc_bin,
    )


def _sample_random_playground_scenario(rng: np.random.Generator, idx: int, *, dt: float = 0.001) -> PlaygroundScenario:
    materials = tuple(MATERIAL_ACOUSTICS.keys())
    mat = str(materials[int(rng.integers(0, len(materials)))])
    # Mix inclined gravity-driven obstacles (65%) and dynamic external falling/rolling objects (35%)
    is_ext = bool(rng.random() < 0.35)
    if is_ext:
        mode = str(rng.choice(["released", "driving", "rotating"]))
        v_cmd = float(rng.uniform(0.15, 0.40)) if mode == "driving" else 0.0
        w_cmd = float(rng.choice([-1.0, 1.0]) * rng.uniform(1.2, 2.5)) if mode == "rotating" else 0.0
        inc = float(rng.uniform(0.0, 12.0))
        strike_type = int(rng.integers(0, 4))
        if strike_type == 0:  # top drop
            pos = (float(rng.uniform(-0.02, 0.05)), float(rng.uniform(-0.02, 0.02)), float(rng.uniform(0.20, 0.30)))
            vel = (float(rng.uniform(-0.2, 0.2)), float(rng.uniform(-0.2, 0.2)), -float(rng.uniform(0.8, 1.6)))
        elif strike_type == 1:  # side left/right strike
            side = 1.0 if rng.random() < 0.5 else -1.0
            pos = (float(rng.uniform(-0.02, 0.06)), side * 0.22, float(rng.uniform(0.045, 0.07)))
            vel = (float(rng.uniform(-0.2, 0.2)), -side * float(rng.uniform(1.2, 2.2)), 0.0)
        elif strike_type == 2:  # rear strike
            pos = (-0.22, float(rng.uniform(-0.03, 0.03)), float(rng.uniform(0.045, 0.07)))
            vel = (float(rng.uniform(1.2, 2.2)), float(rng.uniform(-0.2, 0.2)), 0.0)
        else:  # front strike
            pos = (0.25, float(rng.uniform(-0.03, 0.03)), float(rng.uniform(0.045, 0.07)))
            vel = (-float(rng.uniform(1.2, 2.2)), float(rng.uniform(-0.2, 0.2)), 0.0)
        return PlaygroundScenario(
            name=f"pg_ext_{idx}",
            env_kind="inclined_external_object",
            inclination_deg=inc,
            bank_deg=float(rng.uniform(-6.0, 6.0)),
            robot_yaw_deg=float(rng.uniform(-180.0, 180.0)),
            motor_mode=mode,
            drive_v_cmd=v_cmd,
            drive_w_cmd=w_cmd,
            obstacle_shape="none",
            solref_timeconst=float(rng.uniform(0.003, 0.018)),
            solref_dampratio=float(rng.uniform(0.4, 1.4)),
            friction=float(rng.uniform(0.35, 0.90)),
            external_object=True,
            ext_shape=str(rng.choice(["sphere", "box", "cylinder"])),
            ext_mass_kg=float(rng.uniform(0.10, 0.30)),
            ext_radius_m=float(rng.uniform(0.020, 0.032)),
            ext_pos_rel_m=pos,
            ext_vel_m_s=vel,
            material=mat,
            dt=dt,
            duration_s=0.55,
        )

    # Gravity-driven inclined ramp/bank obstacle strike
    mode = str(rng.choice(["released", "braking", "driving", "rotating"]))
    inc = float(rng.uniform(8.0, 24.0))
    bank = float(rng.uniform(-10.0, 10.0))
    yaw = float(rng.uniform(-180.0, 180.0))
    shape = str(rng.choice(["wall", "post", "wedge", "dual_post", "curb"]))
    v_cmd = float(rng.uniform(-0.35, 0.45)) if mode == "driving" else 0.0
    w_cmd = float(rng.choice([-1.0, 1.0]) * rng.uniform(1.2, 2.8)) if mode == "rotating" else 0.0
    return PlaygroundScenario(
        name=f"pg_inc_{idx}",
        env_kind="inclined_obstacle",
        inclination_deg=inc,
        bank_deg=bank,
        robot_yaw_deg=yaw,
        motor_mode=mode,
        drive_v_cmd=v_cmd,
        drive_w_cmd=w_cmd,
        obstacle_shape=shape,
        obstacle_dist_m=float(rng.uniform(0.17, 0.28)),
        obstacle_lateral_m=float(rng.uniform(-0.07, 0.07)),
        obstacle_height_m=float(rng.uniform(0.05, 0.16)),
        obstacle_angle_deg=float(rng.uniform(-45.0, 45.0)),
        solref_timeconst=float(rng.uniform(0.003, 0.020)),
        solref_dampratio=float(rng.uniform(0.35, 1.5)),
        friction=float(rng.uniform(0.35, 0.90)),
        surface_roughness_m=float(rng.uniform(0.0, 0.003)) if rng.random() < 0.3 else 0.0,
        external_object=False,
        material=mat,
        dt=dt,
        duration_s=0.60,
    )


def _mutate_scenario(parent: PlaygroundScenario, rng: np.random.Generator, idx: int) -> PlaygroundScenario:
    """Mutate a scenario genome to discover adjacent/unexplored contact descriptor cells."""
    # Occasionally jump across motor mode, obstacle shape, or yaw quadrant to fill missing sectors
    new_yaw = (parent.robot_yaw_deg + float(rng.normal(0.0, 55.0)) + 180.0) % 360.0 - 180.0
    if rng.random() < 0.25:
        new_yaw = float(rng.uniform(-180.0, 180.0))
    new_mode = str(rng.choice(MOTOR_MODES)) if rng.random() < 0.35 else parent.motor_mode
    new_v = float(rng.uniform(-0.38, 0.48)) if new_mode == "driving" else 0.0
    new_w = float(rng.choice([-1.0, 1.0]) * rng.uniform(1.2, 2.8)) if new_mode == "rotating" else 0.0
    new_shape = parent.obstacle_shape
    if not parent.external_object and rng.random() < 0.35:
        new_shape = str(rng.choice(["wall", "post", "wedge", "dual_post", "curb"]))

    ext_pos = parent.ext_pos_rel_m
    ext_vel = parent.ext_vel_m_s
    if parent.external_object:
        ext_pos = tuple(float(p + rng.normal(0.0, 0.03)) for p in ext_pos)
        ext_vel = tuple(float(v * rng.uniform(0.75, 1.30)) for v in ext_vel)

    return replace(
        parent,
        name=f"me_{idx}",
        inclination_deg=float(np.clip(parent.inclination_deg + rng.normal(0.0, 5.0), 4.0, 26.0)),
        bank_deg=float(np.clip(parent.bank_deg + rng.normal(0.0, 4.0), -12.0, 12.0)),
        robot_yaw_deg=new_yaw,
        motor_mode=new_mode,
        drive_v_cmd=new_v,
        drive_w_cmd=new_w,
        obstacle_shape=new_shape,
        obstacle_dist_m=float(np.clip(parent.obstacle_dist_m + rng.normal(0.0, 0.03), 0.16, 0.30)),
        obstacle_lateral_m=float(np.clip(parent.obstacle_lateral_m + rng.normal(0.0, 0.035), -0.09, 0.09)),
        obstacle_angle_deg=float(np.clip(parent.obstacle_angle_deg + rng.normal(0.0, 20.0), -55.0, 55.0)),
        solref_timeconst=float(np.clip(parent.solref_timeconst * math.exp(rng.normal(0.0, 0.35)), 0.002, 0.025)),
        solref_dampratio=float(np.clip(parent.solref_dampratio + rng.normal(0.0, 0.25), 0.3, 1.6)),
        ext_pos_rel_m=ext_pos,
        ext_vel_m_s=ext_vel,
    )


class CoverageArchive:
    """MAP-Elites archive tracking unique contact diversity cells and per-descriptor coverage."""

    def __init__(self):
        self.cells: dict[tuple, tuple[float, PlaygroundScenario, dict[str, object], ImpactDescriptors]] = {}
        self.total_rollouts = 0
        self.valid_contacts = 0
        self.external_contacts = 0
        self.multi_contacts = 0
        self._seen_sectors: set[str] = set()
        self._seen_dirs: set[int] = set()
        self._seen_j_bins: set[int] = set()
        self._seen_l_bins: set[int] = set()
        self._seen_tw_bins: set[int] = set()
        self._seen_dur_bins: set[int] = set()
        self._seen_mc_bins: set[int] = set()

    def add(self, scenario: PlaygroundScenario, episode: dict[str, object]) -> bool:
        self.total_rollouts += 1
        desc = compute_impact_descriptors(episode)
        if desc is None or not episode.get("finite_ok", False):
            return False
        self.valid_contacts += 1
        if episode.get("impact_origin") == "externally_induced":
            self.external_contacts += 1
        if desc.multi_contact_bin == 1:
            self.multi_contacts += 1

        self._seen_sectors.add(desc.sector)
        self._seen_dirs.add(desc.impulse_dir_bin)
        self._seen_j_bins.add(desc.impulse_mag_bin)
        self._seen_l_bins.add(desc.angular_impulse_bin)
        self._seen_tw_bins.add(desc.pre_twist_bin)
        self._seen_dur_bins.add(desc.duration_bin)
        self._seen_mc_bins.add(desc.multi_contact_bin)

        # Fitness favors crisp, cleanly-resolved contact shocks within each diversity cell
        j_mag = float(np.linalg.norm(np.asarray(episode["impulse_6d"])[:3]))
        fitness = min(j_mag, 0.40) + (0.05 if desc.multi_contact_bin == 1 else 0.0)
        key = desc.archive_key()
        prev = self.cells.get(key)
        if prev is None or fitness > prev[0]:
            self.cells[key] = (fitness, scenario, episode, desc)
            return prev is None
        return False

    def summary(self) -> dict[str, object]:
        return {
            "total_rollouts": self.total_rollouts,
            "valid_contacts": self.valid_contacts,
            "valid_contact_rate": round(self.valid_contacts / max(self.total_rollouts, 1), 4),
            "unique_archive_cells": len(self.cells),
            "sector_coverage_count": len(self._seen_sectors),
            "sectors_covered": sorted(self._seen_sectors),
            "impulse_dir_bins_covered": len(self._seen_dirs),
            "impulse_mag_bins_covered": len(self._seen_j_bins),
            "angular_impulse_bins_covered": len(self._seen_l_bins),
            "pre_twist_bins_covered": len(self._seen_tw_bins),
            "duration_bins_covered": len(self._seen_dur_bins),
            "multi_contact_bins_covered": len(self._seen_mc_bins),
            "total_marginal_bins_covered": (
                len(self._seen_sectors) + len(self._seen_dirs) + len(self._seen_j_bins)
                + len(self._seen_l_bins) + len(self._seen_tw_bins)
                + len(self._seen_dur_bins) + len(self._seen_mc_bins)
            ),
            "external_contact_rollouts": self.external_contacts,
            "simultaneous_contact_rollouts": self.multi_contacts,
        }


def _target_missing_sector_scenario(
    missing_sector: str, rng: np.random.Generator, idx: int, *, dt: float = 0.001
) -> PlaygroundScenario:
    """Propose a physically diverse scenario aimed at exploring an uncovered chassis sector."""
    materials = tuple(MATERIAL_ACOUSTICS.keys())
    mat = str(materials[int(rng.integers(0, len(materials)))])
    if missing_sector == "top":
        return PlaygroundScenario(
            name=f"me_top_{idx}",
            env_kind="inclined_external_object",
            inclination_deg=float(rng.uniform(0.0, 10.0)),
            robot_yaw_deg=float(rng.uniform(-180.0, 180.0)),
            motor_mode=str(rng.choice(["released", "driving"])),
            drive_v_cmd=float(rng.uniform(0.0, 0.25)),
            obstacle_shape="none",
            external_object=True,
            ext_shape=str(rng.choice(["sphere", "box"])),
            ext_mass_kg=float(rng.uniform(0.14, 0.28)),
            ext_radius_m=0.024,
            ext_pos_rel_m=(float(rng.uniform(-0.01, 0.04)), float(rng.uniform(-0.02, 0.02)), 0.24),
            ext_vel_m_s=(0.0, 0.0, -float(rng.uniform(1.0, 1.8))),
            material=mat, dt=dt, duration_s=0.55,
        )
    # Map uncovered horizontal sector to either inclined ramp yaw or dynamic lateral/rear striker
    yaw_map = {
        "front": 0.0, "front_left": -45.0, "left": -90.0, "rear_left": -135.0,
        "rear": 180.0, "rear_right": 135.0, "right": 90.0, "front_right": 45.0,
    }
    if missing_sector in ("left", "right") and rng.random() < 0.65:
        side = 1.0 if missing_sector == "left" else -1.0
        return PlaygroundScenario(
            name=f"me_ext_{missing_sector}_{idx}",
            env_kind="inclined_external_object",
            inclination_deg=float(rng.uniform(0.0, 10.0)),
            robot_yaw_deg=0.0,
            motor_mode=str(rng.choice(["released", "driving", "rotating"])),
            drive_v_cmd=float(rng.uniform(0.0, 0.30)),
            drive_w_cmd=float(rng.uniform(-1.5, 1.5)),
            obstacle_shape="none",
            external_object=True,
            ext_shape=str(rng.choice(["sphere", "box", "cylinder"])),
            ext_mass_kg=float(rng.uniform(0.14, 0.28)),
            ext_radius_m=0.026,
            ext_pos_rel_m=(float(rng.uniform(-0.01, 0.05)), side * 0.22, 0.055),
            ext_vel_m_s=(0.0, -side * float(rng.uniform(1.4, 2.2)), 0.0),
            material=mat, dt=dt, duration_s=0.55,
        )
    base_yaw = yaw_map.get(missing_sector, 0.0) + float(rng.normal(0.0, 14.0))
    mode = str(rng.choice(["released", "driving", "rotating", "braking"]))
    return PlaygroundScenario(
        name=f"me_inc_{missing_sector}_{idx}",
        env_kind="inclined_obstacle",
        inclination_deg=float(rng.uniform(12.0, 24.0)),
        bank_deg=float(rng.uniform(-8.0, 8.0)),
        robot_yaw_deg=((base_yaw + 180.0) % 360.0) - 180.0,
        motor_mode=mode,
        drive_v_cmd=float(rng.uniform(-0.30, 0.40)) if mode == "driving" else 0.0,
        drive_w_cmd=float(rng.choice([-1.0, 1.0]) * rng.uniform(1.4, 2.6)) if mode == "rotating" else 0.0,
        obstacle_shape=str(rng.choice(["wall", "post", "wedge", "dual_post"])),
        obstacle_dist_m=float(rng.uniform(0.18, 0.26)),
        obstacle_lateral_m=float(rng.uniform(-0.05, 0.05)),
        obstacle_height_m=float(rng.uniform(0.08, 0.16)),
        obstacle_angle_deg=float(rng.uniform(-35.0, 35.0)),
        solref_timeconst=float(rng.uniform(0.003, 0.018)),
        solref_dampratio=float(rng.uniform(0.4, 1.4)),
        friction=float(rng.uniform(0.35, 0.90)),
        material=mat, dt=dt, duration_s=0.60,
    )


def run_coverage_search(
    *,
    budget: int = 24,
    seed: int = 127,
    dt: float = 0.001,
    sensor_model: MeasurementConditionedSensorModel | None = None,
) -> dict[str, object]:
    """Compare coverage-driven MAP-Elites scenario search vs equal-budget random sampling."""
    if budget < 4:
        raise ValueError("budget must be at least 4 rollouts")

    body = MBot2RigidBody.stock()
    target_sectors = ("front", "front_left", "left", "rear_left", "rear", "rear_right", "right", "front_right", "top")

    # 1. Pure random baseline (equal rollout budget)
    rng_rand = np.random.default_rng(seed)
    rand_archive = CoverageArchive()
    for i in range(budget):
        sc = _sample_random_playground_scenario(rng_rand, i, dt=dt)
        ep = run_mujoco_episode(sc, sensor_model=sensor_model, sensor_seed=seed + i, body=body)
        rand_archive.add(sc, ep)

    # 2. Coverage-driven MAP-Elites (initial exploration + sparsity/missing-sector guided mutation)
    rng_me = np.random.default_rng(seed + 500)
    me_archive = CoverageArchive()
    init_n = max(4, budget // 4)
    for i in range(init_n):
        sc = _sample_random_playground_scenario(rng_me, i, dt=dt)
        ep = run_mujoco_episode(sc, sensor_model=sensor_model, sensor_seed=seed + 500 + i, body=body)
        me_archive.add(sc, ep)

    for i in range(init_n, budget):
        missing = [sec for sec in target_sectors if sec not in me_archive._seen_sectors]
        if missing and rng_me.random() < 0.55:
            sec_choice = str(missing[int(rng_me.integers(0, len(missing)))])
            sc = _target_missing_sector_scenario(sec_choice, rng_me, i, dt=dt)
        elif me_archive.cells and rng_me.random() < 0.80:
            items = list(me_archive.cells.values())
            sector_counts: dict[str, int] = {}
            for _, _, _, desc in items:
                sector_counts[desc.sector] = sector_counts.get(desc.sector, 0) + 1
            weights = np.array([1.0 / sector_counts[d.sector] for _, _, _, d in items], dtype=np.float64)
            weights /= np.sum(weights)
            chosen_idx = int(rng_me.choice(len(items), p=weights))
            parent_sc = items[chosen_idx][1]
            sc = _mutate_scenario(parent_sc, rng_me, i)
        else:
            sc = _sample_random_playground_scenario(rng_me, i, dt=dt)
        ep = run_mujoco_episode(sc, sensor_model=sensor_model, sensor_seed=seed + 500 + i, body=body)
        me_archive.add(sc, ep)

    return {
        "schema_version": "openmbot.mujoco.impact_coverage_search.v1",
        "budget_rollouts": budget,
        "dt_s": dt,
        "map_elites": me_archive.summary(),
        "random_baseline": rand_archive.summary(),
        "map_elites_episodes": [entry[2] for entry in me_archive.cells.values()],
    }


# ------------------------------------------------------------------ Anti-shortcut flat-floor & timestep checks


def evaluate_flat_floor_control(
    *,
    dt: float = 0.001,
    seed: int = 127,
    mode: str = "A4",
    sensor_model: MeasurementConditionedSensorModel | None = None,
) -> dict[str, object]:
    """Run independent flat-floor held-out MuJoCo scenarios through conditioned sensors & 6D estimator."""
    sm = MeasurementConditionedSensorModel.from_evidence() if sensor_model is None else sensor_model
    body = MBot2RigidBody.stock()
    scenarios = flat_floor_control_scenarios(dt=dt)
    rows = []
    loc_errors_cm = []
    origin_hits = 0
    contact_hits = 0

    for i, sc in enumerate(scenarios):
        assert sc.inclination_deg == 0.0 and sc.bank_deg == 0.0
        ep = run_mujoco_episode(sc, sensor_model=sm, sensor_seed=seed + i, body=body)
        est = estimate_impact_6d(
            ep["t_s"], ep["accel_imu"], ep["gyro"],
            cmd_v_m_s=ep["cmd_v_m_s"], cmd_w_rad_s=ep["cmd_w_rad_s"],
            wheel_v_m_s=ep["wheel_v_m_s"], wheel_w_rad_s=ep["wheel_w_rad_s"],
            up=ep["up"], audio=ep["audio"], audio_rate_hz=ep["audio_rate_hz"],
            mode=mode, body=body,
        )
        err_cm = None
        if ep["is_contact"] and est.is_contact and ep["contact_point_body_m"] is not None:
            err_cm = float(
                np.linalg.norm(np.asarray(est.contact_point_map_m) - np.asarray(ep["contact_point_body_m"])) * 100.0
            )
            loc_errors_cm.append(err_cm)
        if est.is_contact == ep["is_contact"]:
            contact_hits += 1
        if est.impact_origin == ep["impact_origin"]:
            origin_hits += 1
        rows.append({
            "name": sc.name,
            "env_kind": sc.env_kind,
            "inclination_deg": sc.inclination_deg,
            "gt_contact": ep["is_contact"],
            "est_contact": est.is_contact,
            "gt_origin": ep["impact_origin"],
            "est_origin": est.impact_origin,
            "gt_sector": ep["impact_sector"],
            "est_sector": est.impact_sector,
            "max_simultaneous_contacts": ep["max_simultaneous_contacts"],
            "loc_error_cm": round(err_cm, 2) if err_cm is not None else None,
            "slam_action": est.slam_action,
        })

    return {
        "schema_version": "openmbot.mujoco.flat_floor_control.v1",
        "mode": mode,
        "dt_s": dt,
        "scenario_count": len(rows),
        "contact_detection_rate": round(contact_hits / max(len(rows), 1), 4),
        "origin_accuracy": round(origin_hits / max(len(rows), 1), 4),
        "loc_mean_cm": round(float(np.mean(loc_errors_cm)), 3) if loc_errors_cm else None,
        "loc_median_cm": round(float(np.median(loc_errors_cm)), 3) if loc_errors_cm else None,
        "conditioned_on": f"docs/evidence/{sm.imu.conditioned_on}",
        "scenarios": rows,
    }


def check_timestep_convergence(
    scenario: PlaygroundScenario | None = None,
    *,
    dts: Sequence[float] = (0.001, 0.0005),
) -> dict[str, object]:
    """Compare MuJoCo ground-truth 6D impulse and contact localization across finer timesteps."""
    base = PlaygroundScenario(
        name="dt_check_inclined_wall",
        env_kind="inclined_obstacle",
        inclination_deg=15.0,
        robot_yaw_deg=12.0,
        motor_mode="released",
        obstacle_shape="wall",
        obstacle_dist_m=0.22,
        duration_s=0.55,
    ) if scenario is None else scenario

    runs = {}
    for dt in dts:
        ep = run_mujoco_episode(replace(base, dt=dt))
        runs[str(dt)] = {
            "finite_ok": ep["finite_ok"],
            "is_contact": ep["is_contact"],
            "impact_sector": ep["impact_sector"],
            "contact_point_body_m": ep["contact_point_body_m"],
            "impulse_6d": ep["impulse_6d"],
            "contact_duration_ms": ep["contact_duration_ms"],
        }

    keys = [str(dt) for dt in dts]
    r0, r1 = runs[keys[0]], runs[keys[-1]]
    pt_diff_cm = None
    imp_rel_diff = None
    if r0["is_contact"] and r1["is_contact"]:
        pt_diff_cm = float(
            np.linalg.norm(np.asarray(r0["contact_point_body_m"]) - np.asarray(r1["contact_point_body_m"])) * 100.0
        )
        j0 = np.asarray(r0["impulse_6d"])[:3]
        j1 = np.asarray(r1["impulse_6d"])[:3]
        imp_rel_diff = float(np.linalg.norm(j0 - j1) / max(float(np.linalg.norm(j1)), 1e-6))

    return {
        "schema_version": "openmbot.mujoco.timestep_convergence.v1",
        "scenario": base.name,
        "runs": runs,
        "contact_point_diff_cm": round(pt_diff_cm, 3) if pt_diff_cm is not None else None,
        "linear_impulse_rel_diff": round(imp_rel_diff, 4) if imp_rel_diff is not None else None,
    }


# ------------------------------------------------------------------ CLI


def main(argv: Sequence[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    sub = parser.add_subparsers(dest="cmd", required=True)

    p_cov = sub.add_parser("coverage-search", help="Run MAP-Elites vs random coverage-driven scenario search")
    p_cov.add_argument("--budget", type=int, default=24)
    p_cov.add_argument("--seed", type=int, default=127)
    p_cov.add_argument("--dt", type=float, default=0.001)
    p_cov.add_argument("--out", type=Path)

    p_ff = sub.add_parser("flat-floor-control", help="Run anti-shortcut held-out flat-floor control suite")
    p_ff.add_argument("--dt", type=float, default=0.001)
    p_ff.add_argument("--seed", type=int, default=127)
    p_ff.add_argument("--mode", default="A4")
    p_ff.add_argument("--out", type=Path)

    p_dt = sub.add_parser("timestep-check", help="Check dt=0.001 vs dt=0.0005 contact impulse convergence")
    p_dt.add_argument("--out", type=Path)

    args = parser.parse_args(argv)
    if args.cmd == "coverage-search":
        res = run_coverage_search(budget=args.budget, seed=args.seed, dt=args.dt)
        # Strip bulky raw episode traces for concise JSON stdout
        printable = {k: v for k, v in res.items() if k != "map_elites_episodes"}
        text = json.dumps(printable, indent=2)
    elif args.cmd == "flat-floor-control":
        res = evaluate_flat_floor_control(dt=args.dt, seed=args.seed, mode=args.mode)
        text = json.dumps(res, indent=2)
    elif args.cmd == "timestep-check":
        res = check_timestep_convergence()
        text = json.dumps(res, indent=2)
    else:
        return 2

    if getattr(args, "out", None) is not None:
        args.out.parent.mkdir(parents=True, exist_ok=True)
        args.out.write_text(text + "\n", encoding="utf-8")
    print(text)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
