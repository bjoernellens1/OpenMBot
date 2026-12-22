"""MuJoCo runtime physics plugin & A/B benchmark for the Ø25.0 mm POM ball roller caster.

Couples the 4-facet PETG-on-POM internal bearing-cup Coulomb friction model
(`openmbot.model.ball_caster_physics`) into MuJoCo's rigid-body dynamics:
  - Reads exact external contact force on `caster_contact` each substep via `mj_contactForce`.
  - Computes unilateral normal loads on the 4 oblique PETG bearing facets (plus lower lip fallback).
  - Applies equal-and-opposite passive resisting torque (+tau on `caster`, -tau on `chassis`) in
    world coordinates, strictly conserving angular momentum and dissipating energy passively.
  - Monitors `caster_housing_lip_*` contact forces to detect gym-ball PVC indentation lip drag.

Also provides a head-to-head MuJoCo A/B benchmark comparing:
  1. `stock_fixed_roller` (1-DOF Y-hinge fixed-axis stock mBot2 plastic roller)
  2. `pom25_ball` dry PETG (`cup_mu = 0.18`)
  3. `pom25_ball` PTFE-lubed (`cup_mu = 0.10`)
across flat-floor yaw spin, slick-floor rolling-vs-sliding transition, and curved Ø600 mm gym-ball
yaw steering.
"""
from __future__ import annotations

import argparse
import json
import math
from pathlib import Path

import mujoco
import numpy as np

from openmbot.model.ball_caster_physics import (
    BALL_CASTER_RADIUS_M,
    BallCasterPhysicsParams,
    HOUSING_COLLISION_BOXES,
    cup_friction_torque,
    rolling_regime_analysis,
)
from sim.mujoco.ball_balance import Ball, sphere_model
from sim.mujoco.robot_model import stock_model


class BallCasterCupPhysics:
    """Applies exact passive 4-facet PETG-on-POM bearing-cup friction in MuJoCo."""

    def __init__(self, model: mujoco.MjModel, params: BallCasterPhysicsParams | None = None):
        self.model = model
        self.params = params or BallCasterPhysicsParams()
        self.chassis_body = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, "chassis")
        self.caster_body = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, "caster")
        self.caster_geom = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_GEOM, "caster_contact")
        self.caster_joint = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, "caster_ball")
        if self.caster_joint < 0:
            raise ValueError("BallCasterCupPhysics requires a 3-DOF 'caster_ball' joint in model")
        self.dof_adr = int(model.jnt_dofadr[self.caster_joint])
        self.housing_geoms = {
            gid
            for name, _, _ in HOUSING_COLLISION_BOXES
            if (gid := mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_GEOM, name)) >= 0
        }
        self._last_tau_world = np.zeros(3, dtype=np.float64)

    def clear(self, data: mujoco.MjData) -> None:
        """Remove previously applied equal-and-opposite cup torque before re-evaluating."""
        if np.any(self._last_tau_world):
            data.xfrc_applied[self.caster_body, 3:6] -= self._last_tau_world
            data.xfrc_applied[self.chassis_body, 3:6] += self._last_tau_world
            self._last_tau_world[:] = 0.0

    def measure_contacts(self, data: mujoco.MjData) -> tuple[np.ndarray, float]:
        """Return (external force ON caster ball in world frame, max normal force on housing lips)."""
        f_world = np.zeros(3, dtype=np.float64)
        housing_normal_n = 0.0
        buf = np.zeros(6, dtype=np.float64)
        for idx in range(data.ncon):
            con = data.contact[idx]
            g1, g2 = int(con.geom1), int(con.geom2)
            if g1 == self.caster_geom or g2 == self.caster_geom:
                mujoco.mj_contactForce(self.model, data, idx, buf)
                # mj_contactForce returns force acting FROM geom1 ON geom2 in contact frame (rows of con.frame)
                rot = con.frame.reshape(3, 3)  # rows = [normal, t1, t2] in world frame
                f_on_g2 = rot.T @ buf[:3]
                f_world += f_on_g2 if g2 == self.caster_geom else -f_on_g2
            elif g1 in self.housing_geoms or g2 in self.housing_geoms:
                mujoco.mj_contactForce(self.model, data, idx, buf)
                housing_normal_n = max(housing_normal_n, float(abs(buf[0])))
        return f_world, housing_normal_n

    def apply(self, data: mujoco.MjData) -> dict:
        """Evaluate 4-facet bearing friction from current state & apply equal-and-opposite world torques."""
        self.clear(data)
        r_chassis = data.xmat[self.chassis_body].reshape(3, 3)  # chassis -> world
        r_caster = data.xmat[self.caster_body].reshape(3, 3)    # caster -> world
        f_world, housing_n = self.measure_contacts(data)
        load_local = r_chassis.T @ f_world
        # MuJoCo ball joint qvel is expressed in the child (caster) body frame -> rotate to chassis frame!
        qvel_ball = np.asarray(data.qvel[self.dof_adr : self.dof_adr + 3], dtype=np.float64)
        omega_rel_local = r_chassis.T @ (r_caster @ qvel_ball)

        tau_local, info = cup_friction_torque(omega_rel_local, load_local, self.params)
        tau_world = r_chassis @ tau_local

        data.xfrc_applied[self.caster_body, 3:6] += tau_world
        data.xfrc_applied[self.chassis_body, 3:6] -= tau_world
        self._last_tau_world[:] = tau_world

        info["housing_lip_contact_n"] = round(housing_n, 5)
        info["caster_ground_load_n"] = round(float(np.linalg.norm(f_world)), 5)
        info["tau_local_nm"] = [round(float(x), 7) for x in tau_local]
        return info

    def add_passive_qfrc(self, data: mujoco.MjData) -> dict:
        """Add passive cup friction directly to data.qfrc_passive (for mjcb_passive callbacks)."""
        r_chassis = data.xmat[self.chassis_body].reshape(3, 3)
        r_caster = data.xmat[self.caster_body].reshape(3, 3)
        f_world, housing_n = self.measure_contacts(data)
        load_local = r_chassis.T @ f_world
        qvel_ball = np.asarray(data.qvel[self.dof_adr : self.dof_adr + 3], dtype=np.float64)
        omega_rel_local = r_chassis.T @ (r_caster @ qvel_ball)

        tau_local, info = cup_friction_torque(omega_rel_local, load_local, self.params)
        tau_ball_frame = r_caster.T @ (r_chassis @ tau_local)
        data.qfrc_passive[self.dof_adr : self.dof_adr + 3] += tau_ball_frame

        info["housing_lip_contact_n"] = round(housing_n, 5)
        info["caster_ground_load_n"] = round(float(np.linalg.norm(f_world)), 5)
        return info

    def step(self, data: mujoco.MjData) -> dict:
        """Apply cup friction torque and advance MuJoCo by one timestep."""
        info = self.apply(data)
        mujoco.mj_step(self.model, data)
        return info


def _set_floor_friction(model: mujoco.MjModel, mu: float) -> None:
    floor_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_GEOM, "floor")
    model.geom_friction[floor_id, 0] = mu
    caster_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_GEOM, "caster_contact")
    model.geom_friction[caster_id, 0] = mu


def _run_flat_yaw_trial(
    caster_profile: str,
    cup_preset: str | None,
    floor_mu: float,
    drive_torque_nm: float = 0.022,
    duration_s: float = 1.0,
    dt: float = 0.001,
) -> dict:
    """Measure steady-state in-place yaw rate, lateral caster slip, and ball roll ratio on flat floor."""
    xml, assets = stock_model(dt=dt, caster_profile=caster_profile)
    model = mujoco.MjModel.from_xml_string(xml, assets)
    _set_floor_friction(model, floor_mu)
    data = mujoco.MjData(model)
    cup = (
        BallCasterCupPhysics(model, BallCasterPhysicsParams.preset(cup_preset))
        if caster_profile == "pom25_ball"
        else None
    )

    # Settle for 0.15 s at rest
    for _ in range(int(0.15 / dt)):
        if cup is not None:
            cup.step(data)
        else:
            mujoco.mj_step(model, data)

    chassis_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, "chassis")
    caster_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, "caster")
    caster_geom = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_GEOM, "caster_contact")
    r_c = float(model.geom_size[caster_geom, 0])

    n_steps = int(duration_s / dt)
    yaw_rates = []
    roll_ratios = []
    max_housing_n = 0.0
    max_power_w = -1e9
    for step in range(n_steps):
        # Differential torque: spin CCW (+yaw)
        data.ctrl[0] = -drive_torque_nm
        data.ctrl[1] = +drive_torque_nm
        if cup is not None:
            info = cup.step(data)
            max_housing_n = max(max_housing_n, info["housing_lip_contact_n"])
            max_power_w = max(max_power_w, -info["dissipated_power_w"])
        else:
            mujoco.mj_step(model, data)

        if step >= int(0.4 / dt):
            yaw_z = float(data.qvel[5])
            yaw_rates.append(yaw_z)
            # Compare tangential rolling velocity (w x (+R*n_up)) against caster center velocity over floor:
            # No-slip rolling => v_lin + w x (-R*n_up) = 0 => w x (+R*n_up) == +v_lin (roll_ratio = +1.0)!
            v_c = np.zeros(6, dtype=np.float64)
            mujoco.mj_objectVelocity(model, data, mujoco.mjtObj.mjOBJ_BODY, caster_id, v_c, 0)
            v_lin = v_c[3:5]
            w_world = v_c[0:3]
            v_roll = np.cross(w_world, np.array([0.0, 0.0, +r_c]))[:2]
            speed = float(np.linalg.norm(v_lin))
            if speed > 0.01:
                roll_ratios.append(float(np.dot(v_roll, v_lin) / (speed * speed)))

    return {
        "caster_profile": caster_profile,
        "cup_preset": cup_preset,
        "floor_mu": floor_mu,
        "mean_yaw_rate_rad_s": round(float(np.mean(yaw_rates)), 3),
        "peak_yaw_rate_rad_s": round(float(np.max(np.abs(yaw_rates))), 3),
        "mean_roll_ratio": round(float(np.mean(roll_ratios)) if roll_ratios else 0.0, 3),
        "max_housing_lip_contact_n": round(max_housing_n, 4),
        "passive_ok": bool(max_power_w <= 1e-9),
    }


def _run_gym_ball_yaw_trial(
    caster_profile: str,
    cup_preset: str | None,
    ball_diameter_mm: int = 600,
    drive_torque_nm: float = 0.022,
    duration_s: float = 0.6,
    dt: float = 0.001,
    soft_pvc: bool = False,
) -> dict:
    """Measure yaw steering ease and housing lip clearance atop an anchored Ø600 mm PVC sphere."""
    from sim.gazebo.ball_sim2sim import compute_ball_crown_pose

    if soft_pvc:
        c_solref = (-1500.0, -18.0) if caster_profile == "pom25_ball" else (-1200.0, -16.0)
        t_solref = (-1800.0, -18.0)
    else:
        # Firmly inflated PVC gym ball (~0.5-1.5 mm local indentation -> zero lip drag!)
        c_solref = (0.008, 1.0)
        t_solref = (0.008, 1.0)

    ball = Ball(
        diameter_mm=ball_diameter_mm,
        mass_kg=1.25,
        tire_friction=0.80,
        caster_friction=0.75,
        ground_friction=0.80,
        caster_solref=c_solref,
        tire_solref=t_solref,
    )
    model = sphere_model(ball, dt=dt, caster_profile=caster_profile)
    ball_jnt = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, "sphere_free")
    ball_qadr = int(model.jnt_qposadr[ball_jnt])
    ball_vadr = int(model.jnt_dofadr[ball_jnt])

    data = mujoco.MjData(model)
    Rb = ball_diameter_mm / 2000.0
    pose_prof = "pom25_ball" if caster_profile == "pom25_ball" else "stock"
    crown = compute_ball_crown_pose(ball_radius=Rb, z_clearance=0.0002, caster_profile=pose_prof)
    rx, ry, rz, _, pitch_y, _ = crown["robot_pose"]
    data.qpos[0:3] = [rx, ry, rz]
    data.qpos[3:7] = [math.cos(0.5 * pitch_y), 0.0, math.sin(0.5 * pitch_y), 0.0]
    data.qpos[ball_qadr : ball_qadr + 3] = [0.0, 0.0, Rb]
    mujoco.mj_forward(model, data)

    cup = (
        BallCasterCupPhysics(model, BallCasterPhysicsParams.preset(cup_preset))
        if caster_profile == "pom25_ball"
        else None
    )

    def _pin_ball():
        data.qpos[ball_qadr : ball_qadr + 3] = [0.0, 0.0, Rb]
        data.qpos[ball_qadr + 3 : ball_qadr + 7] = [1.0, 0.0, 0.0, 0.0]
        data.qvel[ball_vadr : ball_vadr + 6] = 0.0

    # Settle for 0.25 s
    for _ in range(int(0.25 / dt)):
        _pin_ball()
        if cup is not None:
            cup.step(data)
        else:
            mujoco.mj_step(model, data)

    caster_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, "caster")
    caster_geom = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_GEOM, "caster_contact")
    r_c = float(model.geom_size[caster_geom, 0])

    yaw_rates = []
    roll_ratios = []
    max_housing_n = 0.0
    max_indent_mm = 0.0
    for step in range(int(duration_s / dt)):
        _pin_ball()
        data.ctrl[0] = -drive_torque_nm
        data.ctrl[1] = +drive_torque_nm
        if cup is not None:
            info = cup.step(data)
            max_housing_n = max(max_housing_n, info["housing_lip_contact_n"])
        else:
            mujoco.mj_step(model, data)

        # Measure caster indentation into the Ø600 mm PVC sphere
        c_pos = data.geom_xpos[caster_geom]
        dist_to_center = float(np.linalg.norm(c_pos - np.array([0.0, 0.0, Rb])))
        indent_mm = max(0.0, (Rb + r_c - dist_to_center) * 1000.0)
        max_indent_mm = max(max_indent_mm, indent_mm)

        if step >= int(0.25 / dt):
            yaw_rates.append(float(data.qvel[5]))
            v_c = np.zeros(6, dtype=np.float64)
            mujoco.mj_objectVelocity(model, data, mujoco.mjtObj.mjOBJ_BODY, caster_id, v_c, 0)
            v_lin = v_c[3:6]
            w_world = v_c[0:3]
            n_surf = (c_pos - np.array([0.0, 0.0, Rb])) / max(1e-9, dist_to_center)
            v_roll = np.cross(w_world, +r_c * n_surf)
            speed = float(np.linalg.norm(v_lin))
            if speed > 0.01:
                roll_ratios.append(float(np.dot(v_roll, v_lin) / (speed * speed)))

    return {
        "caster_profile": caster_profile,
        "cup_preset": cup_preset,
        "ball_diameter_mm": ball_diameter_mm,
        "mean_yaw_rate_rad_s": round(float(np.mean(yaw_rates)), 3),
        "mean_roll_ratio": round(float(np.mean(roll_ratios)) if roll_ratios else 0.0, 3),
        "max_pvc_indent_mm": round(max_indent_mm, 3),
        "max_housing_lip_contact_n": round(max_housing_n, 4),
    }


def run_frozen_policy_comparison(
    duration_s: float = 4.0,
    dt: float = 0.002,
) -> dict:
    """Compare frozen M2 BallSteerFP32 finalist vs classical steer across legacy_ball, stock_axle, and pom25_ball.

    Runs 4 paired elastic-ball courses (crown_hold_disturb, straight_transport_stop, curve_turn_90,
    slalom_weave) per (caster_profile, policy) using the exact `ball_steer_fusion` pipeline.
    """
    from dataclasses import replace

    from sim.gazebo.cotrain_control import current_ball_steer_net
    from sim.mujoco.ball_steer_fusion import build_course_suites, run_ball_steer_episode

    _, held_courses = build_course_suites()
    # Select 1 paired course of each kind (4 distinct maneuvers: hold, straight, 90 deg turn, slalom)
    selected = []
    seen = set()
    for c in held_courses:
        if c.kind not in seen:
            seen.add(c.kind)
            selected.append(replace(c, duration_s=duration_s, dt=dt))
        if len(selected) == 4:
            break

    m2_net = current_ball_steer_net()
    configs = [
        ("legacy_ball", "dry_petg_pom", "legacy_ball"),
        ("stock_axle", "dry_petg_pom", "stock_axle"),
        ("pom25_ball", "dry_petg_pom", "pom25_dry"),
        ("pom25_ball", "ptfe_lubed", "pom25_ptfe"),
    ]
    summary = {}
    for prof, preset, label in configs:
        summary[label] = {}
        for pol_label, mode, net_d in (
            ("m2_fp32", "BS3_fp32_tier1_fused", m2_net),
            ("classical_steer", "BS1_classical_steer", None),
        ):
            surv_fracs = []
            scores = []
            yaw_maes = []
            full_survives = 0
            for c in selected:
                c_prof = replace(c, caster_profile=prof, cup_preset=preset)
                res = run_ball_steer_episode(c_prof, mode, net_d)
                surv = float(res["surv_frac"])
                surv_fracs.append(surv)
                scores.append(float(res["score"]))
                yaw_maes.append(float(res["yaw_mae_deg"]))
                if surv >= 0.99:
                    full_survives += 1
            summary[label][pol_label] = {
                "mean_survival_pct": round(100.0 * float(np.mean(surv_fracs)), 1),
                "mean_survival_s": round(duration_s * float(np.mean(surv_fracs)), 3),
                "full_survival": f"{full_survives}/{len(selected)}",
                "mean_score": round(float(np.mean(scores)), 2),
                "mean_yaw_mae_deg": round(float(np.mean(yaw_maes)), 1),
            }
    return summary


def run_ab_benchmark() -> dict:
    """Run full head-to-head MuJoCo A/B benchmark across flat floor, slick floor, and Ø600 mm gym ball."""
    configs = [
        ("stock_axle", None),
        ("pom25_ball", "dry_petg_pom"),
        ("pom25_ball", "ptfe_lubed"),
    ]
    return {
        "analytical_regimes": {
            "pvc_gym_ball_mu080_dry": rolling_regime_analysis(0.80, BallCasterPhysicsParams.preset("dry_petg_pom")),
            "pvc_gym_ball_mu080_ptfe": rolling_regime_analysis(0.80, BallCasterPhysicsParams.preset("ptfe_lubed")),
            "slick_floor_mu018_dry": rolling_regime_analysis(0.18, BallCasterPhysicsParams.preset("dry_petg_pom")),
            "slick_floor_mu018_ptfe": rolling_regime_analysis(0.18, BallCasterPhysicsParams.preset("ptfe_lubed")),
        },
        "flat_grippy_yaw_mu086": [
            _run_flat_yaw_trial(prof, preset, floor_mu=0.86) for prof, preset in configs
        ],
        "flat_slick_yaw_mu018": [
            _run_flat_yaw_trial(prof, preset, floor_mu=0.18, drive_torque_nm=0.016) for prof, preset in configs
        ],
        "gym_ball_600mm_firm_yaw": [
            _run_gym_ball_yaw_trial(prof, preset, ball_diameter_mm=600, soft_pvc=False) for prof, preset in configs
        ],
        "gym_ball_600mm_soft_lip_check": _run_gym_ball_yaw_trial(
            "pom25_ball", "dry_petg_pom", ball_diameter_mm=600, soft_pvc=True
        ),
        "frozen_policy_3caster_comparison": run_frozen_policy_comparison(),
    }


def main() -> None:
    ap = argparse.ArgumentParser(description="Run MuJoCo A/B physics benchmark for the Ø25 mm POM ball caster.")
    ap.add_argument("--out-json", type=Path, default=None)
    args = ap.parse_args()
    report = run_ab_benchmark()
    text = json.dumps(report, indent=2)
    print(text)
    if args.out_json is not None:
        args.out_json.parent.mkdir(parents=True, exist_ok=True)
        args.out_json.write_text(text + "\n", encoding="utf-8")


if __name__ == "__main__":
    main()
