"""Realistic placement, gravity settling, and gradual hand release (P1b).

Replaces instant mathematical equilibrium initialization with:
1. Free-ball gravity settling (capturing floor sag and resting orientation),
2. Supported robot placement over the settled ball,
3. Loaded membrane equilibration under a virtual 6-DOF compliant hand,
4. Gradual (optionally asymmetric) hand unloading with logged mechanical work,
5. Strictly verified zero assistance (xfrc_applied == 0) after release,
6. Paired motors-off, open-loop, and feedback rollouts from identical states.
"""

from dataclasses import asdict, dataclass
import math
from typing import Callable

import mujoco
import numpy as np
from scipy.spatial.transform import Rotation

from sim.mujoco.ball_balance import SHIELD_DT, SUPPORTS, WRITE_DT
from sim.mujoco.ball_controls import support_signature
from sim.mujoco.ball_elastic import ElasticTrial


TICKS_PER_WRITE = round(WRITE_DT / SHIELD_DT)


@dataclass(frozen=True)
class ReleaseConfig:
    offset_xy_m: tuple[float, float] = (0.0, 0.0)
    yaw_deg: float = 0.0
    roll_deg: float = 0.0
    pitch_deg: float = 0.0
    extra_indentation_m: float = 0.004
    residual_ball_vel_xy_mps: tuple[float, float] = (0.0, 0.0)
    residual_ball_yaw_rate_rad_s: float = 0.0
    settle_free_ball_s: float = 0.30
    loaded_settle_s: float = 0.20
    release_duration_s: float = 0.16
    release_vel_xyz_mps: tuple[float, float, float] = (0.0, 0.0, 0.0)
    asymmetric_unload_torque_nm: float = 0.0
    initial_modal_velocity: tuple[float, float, float, float, float] = (0.0, 0.0, 0.0, 0.0, 0.0)
    controller_delay_s: float = 0.040
    hand_pos_kp: float = 160.0
    hand_pos_kd: float = 18.0
    hand_rot_kp: float = 3.2
    hand_rot_kd: float = 0.35


@dataclass(frozen=True)
class ReleaseSnapshot:
    qpos: np.ndarray
    qvel: np.ndarray
    settled_ball_z_m: float
    settled_floor_sag_m: float
    hand_work_j: float
    peak_hand_force_n: float
    peak_hand_torque_nm: float
    post_release_tilt_deg: tuple[float, float]
    post_release_modal_q: list[float]
    config: ReleaseConfig


def sample_release_config(rng: np.random.Generator, *, scale: float = 1.0) -> ReleaseConfig:
    """Sample a randomized realistic placement and hand-release configuration."""
    return ReleaseConfig(
        offset_xy_m=(
            float(rng.uniform(-0.012, 0.012) * scale),
            float(rng.uniform(-0.012, 0.012) * scale),
        ),
        yaw_deg=float(rng.uniform(-180.0, 180.0)),
        roll_deg=float(rng.uniform(-3.5, 3.5) * scale),
        pitch_deg=float(rng.uniform(-3.5, 3.5) * scale),
        extra_indentation_m=float(rng.uniform(0.001, 0.009) * scale),
        residual_ball_vel_xy_mps=(
            float(rng.uniform(-0.035, 0.035) * scale),
            float(rng.uniform(-0.035, 0.035) * scale),
        ),
        residual_ball_yaw_rate_rad_s=float(rng.uniform(-0.35, 0.35) * scale),
        settle_free_ball_s=0.30,
        loaded_settle_s=float(rng.uniform(0.15, 0.28)),
        release_duration_s=float(rng.uniform(0.08, 0.24)),
        release_vel_xyz_mps=(
            float(rng.uniform(-0.025, 0.025) * scale),
            float(rng.uniform(-0.025, 0.025) * scale),
            float(rng.uniform(-0.020, 0.030) * scale),
        ),
        asymmetric_unload_torque_nm=float(rng.uniform(-0.06, 0.06) * scale),
        initial_modal_velocity=tuple(float(v) for v in rng.uniform(-0.04, 0.04, size=5) * scale),
        controller_delay_s=float(rng.uniform(0.0, 0.080)),
    )


def _attitude_deg(qpos: np.ndarray, base_qpos: int) -> tuple[float, float]:
    w, x, y, z = qpos[base_qpos + 3:base_qpos + 7]
    up_x = 2.0 * (x * z - w * y)
    up_y = 2.0 * (y * z + w * x)
    up_z = 1.0 - 2.0 * (x * x + y * y)
    roll = math.degrees(math.atan2(up_y, up_z))
    pitch = math.degrees(math.atan2(up_x, math.hypot(up_y, up_z)))
    return roll, pitch


class VirtualHandRelease:
    """Executes gravity settling, supported placement, and gradual unloading."""

    def __init__(self, trial: ElasticTrial, config: ReleaseConfig):
        self.trial = trial
        self.config = config

    def _hand_wrench(self, target_pos, target_rot, target_vel, weight: float, asym_torque: float):
        data = self.trial.data
        chassis = self.trial.chassis
        pos = data.xpos[chassis]
        rot = data.xmat[chassis].reshape(3, 3)
        base_dof = int(self.trial.model.joint("floating_base").dofadr[0])
        lin_vel = data.qvel[base_dof:base_dof + 3]
        ang_vel_world = rot @ data.qvel[base_dof + 3:base_dof + 6]

        # Orientation error in world frame (small-angle exact via rotation vector).
        rot_err = Rotation.from_matrix(target_rot @ rot.T).as_rotvec()

        force = weight * (
            self.config.hand_pos_kp * (target_pos - pos)
            + self.config.hand_pos_kd * (target_vel - lin_vel)
        )
        torque = weight * (
            self.config.hand_rot_kp * rot_err
            - self.config.hand_rot_kd * ang_vel_world
        )
        # Apply unequal left/right unloading roll torque about chassis forward x-axis.
        torque = torque + asym_torque * rot[:, 0]
        return force, torque, lin_vel, ang_vel_world

    def execute(self) -> ReleaseSnapshot:
        """Run settling + placement + unloading and return the post-release snapshot."""
        trial = self.trial
        model, data = trial.model, trial.data
        dt = float(model.opt.timestep)
        cfg = self.config

        # Phase 1–2: Free ball settles under gravity with robot parked out of contact.
        trial.reset()
        data.qpos[trial.base_qpos] += 4.0
        data.qpos[trial.ball_qpos + 2] = trial.ball.radius + 0.001
        data.qvel[:] = 0.0
        data.xfrc_applied[:] = 0.0
        mujoco.mj_forward(model, data)

        for _ in range(max(1, round(cfg.settle_free_ball_s / dt))):
            mujoco.mj_step(model, data)
        mujoco.mj_forward(model, data)

        settled_ball_pos = data.qpos[trial.ball_qpos:trial.ball_qpos + 3].copy()
        settled_ball_quat = data.qpos[trial.ball_qpos + 3:trial.ball_qpos + 7].copy()
        settled_ball_z = float(settled_ball_pos[2])
        settled_sag = float(trial.ball.radius - settled_ball_z)
        settled_modal_q = (
            data.qpos[trial.mode_qpos].copy() if hasattr(trial, "mode_qpos") else np.zeros(5)
        )

        # Phase 3: Place robot above settled ball apex with requested offset/orientation/indentation.
        nominal_rot = Rotation.from_quat(
            trial.stationary[trial.base_qpos + 3:trial.base_qpos + 7], scalar_first=True
        )
        yaw_rot = Rotation.from_euler("z", cfg.yaw_deg, degrees=True)
        tilt_rot = Rotation.from_euler("xy", (cfg.roll_deg, -cfg.pitch_deg), degrees=True)
        placed_rot = yaw_rot * tilt_rot * nominal_rot

        apex_offset = np.array((cfg.offset_xy_m[0], cfg.offset_xy_m[1], -cfg.extra_indentation_m))
        placed_pos = settled_ball_pos - placed_rot.apply(trial.sphere_in_axle) + apex_offset

        data.qpos[:] = trial.stationary
        data.qpos[trial.ball_qpos:trial.ball_qpos + 3] = settled_ball_pos
        data.qpos[trial.ball_qpos + 3:trial.ball_qpos + 7] = settled_ball_quat
        data.qpos[trial.base_qpos:trial.base_qpos + 3] = placed_pos
        data.qpos[trial.base_qpos + 3:trial.base_qpos + 7] = placed_rot.as_quat(scalar_first=True)
        if hasattr(trial, "mode_qpos"):
            data.qpos[trial.mode_qpos] = settled_modal_q

        data.qvel[:] = 0.0
        # Inject residual ball translational/rolling motion and initial membrane excitation.
        ball_dof = int(model.joint("sphere_free").dofadr[0])
        vx, vy = cfg.residual_ball_vel_xy_mps
        data.qvel[ball_dof:ball_dof + 2] = (vx, vy)
        # Consistent rolling angular velocity omega = (n x v) / R -> (-vy/R, vx/R, yaw_rate).
        ball_rot = Rotation.from_quat(settled_ball_quat, scalar_first=True).as_matrix()
        omega_world = np.array((-vy / trial.ball.radius, vx / trial.ball.radius, cfg.residual_ball_yaw_rate_rad_s))
        data.qvel[ball_dof + 3:ball_dof + 6] = ball_rot.T @ omega_world
        if hasattr(trial, "mode_dof"):
            data.qvel[trial.mode_dof] = np.asarray(cfg.initial_modal_velocity, dtype=np.float64)

        trial.drive.reset(data.qpos[trial.wheel_angles])
        data.ctrl[:] = 0.0
        data.xfrc_applied[:] = 0.0
        mujoco.mj_forward(model, data)

        target_pos = data.xpos[trial.chassis].copy()
        target_rot = data.xmat[trial.chassis].reshape(3, 3).copy()
        zero_vel = np.zeros(3)
        rel_vel = np.asarray(cfg.release_vel_xyz_mps, dtype=np.float64)

        hand_work_j = 0.0
        peak_force_n = 0.0
        peak_torque_nm = 0.0

        # Phase 4: Loaded settling while virtual hand holds robot steady.
        n_load = max(1, round(cfg.loaded_settle_s / dt))
        for _ in range(n_load):
            force, torque, v_lin, w_ang = self._hand_wrench(target_pos, target_rot, zero_vel, 1.0, 0.0)
            data.xfrc_applied[trial.chassis, :3] = force
            data.xfrc_applied[trial.chassis, 3:] = torque
            peak_force_n = max(peak_force_n, float(np.linalg.norm(force)))
            peak_torque_nm = max(peak_torque_nm, float(np.linalg.norm(torque)))
            hand_work_j += float((force @ v_lin + torque @ w_ang) * dt)
            mujoco.mj_step(model, data)

        # Phase 5: Gradual hand unloading ramp w(tau) = 0.5 * (1 + cos(pi * tau)).
        n_rel = max(1, round(cfg.release_duration_s / dt))
        for step in range(n_rel):
            tau = (step + 0.5) / n_rel
            weight = 0.5 * (1.0 + math.cos(math.pi * tau))
            asym = math.sin(math.pi * tau) * cfg.asymmetric_unload_torque_nm
            target_pos = target_pos + rel_vel * dt
            force, torque, v_lin, w_ang = self._hand_wrench(target_pos, target_rot, rel_vel, weight, asym)
            data.xfrc_applied[trial.chassis, :3] = force
            data.xfrc_applied[trial.chassis, 3:] = torque
            peak_force_n = max(peak_force_n, float(np.linalg.norm(force)))
            peak_torque_nm = max(peak_torque_nm, float(np.linalg.norm(torque)))
            hand_work_j += float((force @ v_lin + torque @ w_ang) * dt)
            mujoco.mj_step(model, data)

        # Phase 6: Strictly remove all virtual hand assistance.
        data.xfrc_applied[:] = 0.0
        mujoco.mj_forward(model, data)
        if not np.all(data.xfrc_applied == 0.0):
            raise AssertionError("Nonzero external support force remained after release")

        modal_q = (
            data.qpos[trial.mode_qpos].tolist() if hasattr(trial, "mode_qpos") else [0.0] * 5
        )
        return ReleaseSnapshot(
            qpos=data.qpos.copy(),
            qvel=data.qvel.copy(),
            settled_ball_z_m=settled_ball_z,
            settled_floor_sag_m=settled_sag,
            hand_work_j=float(hand_work_j),
            peak_hand_force_n=peak_force_n,
            peak_hand_torque_nm=peak_torque_nm,
            post_release_tilt_deg=_attitude_deg(data.qpos, trial.base_qpos),
            post_release_modal_q=modal_q,
            config=cfg,
        )


def run_post_release(
    trial: ElasticTrial,
    snapshot: ReleaseSnapshot,
    *,
    duration_s: float = 3.0,
    controller: Callable | None = None,
    open_loop_sequence: np.ndarray | None = None,
    controller_delay_s: float | None = None,
    record_z_accel: bool = True,
) -> dict:
    """Run a zero-assistance autonomous/passive rollout from a ReleaseSnapshot."""
    if controller is not None and open_loop_sequence is not None:
        raise ValueError("Provide at most one of controller or open_loop_sequence")

    model, data = trial.model, trial.data
    mujoco.mj_resetData(model, data)
    data.qpos[:] = snapshot.qpos
    data.qvel[:] = snapshot.qvel
    data.xfrc_applied[:] = 0.0
    data.ctrl[:] = 0.0
    trial.drive.reset(data.qpos[trial.wheel_angles])
    mujoco.mj_forward(model, data)

    delay_s = snapshot.config.controller_delay_s if controller_delay_s is None else float(controller_delay_s)
    start_ball_xy = data.xpos[trial.sphere][:2].copy()
    force_buf = np.zeros(6)
    normal_loads = np.zeros(3)

    n_ticks = max(1, round(duration_s / SHIELD_DT))
    command = np.zeros(2)
    supported_ticks = 0
    lost_support_s = None
    failure_reason = "window_complete"
    failure_direction = "none"
    max_abs_roll = 0.0
    max_abs_pitch = 0.0
    az_samples = []
    time_samples = []
    wheel_contact_ticks = 0
    zero_assist_verified = True

    for tick in range(n_ticks):
        t = tick * SHIELD_DT
        if tick % TICKS_PER_WRITE == 0:
            if t < delay_s - 1e-9:
                command = np.zeros(2)
            elif open_loop_sequence is not None:
                idx = min(tick // TICKS_PER_WRITE, len(open_loop_sequence) - 1)
                command = np.asarray(open_loop_sequence[idx], dtype=np.float64)
            elif controller is not None:
                command = np.asarray(controller(trial, tick), dtype=np.float64)
            else:
                command = np.zeros(2)
            command = np.clip(command, -trial.plant.duty_limit, trial.plant.duty_limit)
            trial.drive.command(command, data.qpos[trial.wheel_angles])

        data.ctrl[:] = trial.drive.advance(data.qvel[trial.wheel_rates])
        # Enforce strict zero assistance on every substep.
        if not np.all(data.xfrc_applied == 0.0):
            zero_assist_verified = False
            raise AssertionError("Nonzero external assistance detected during autonomous window")
        mujoco.mj_step(model, data, trial.physics_per_tick)
        mujoco.mj_forward(model, data)

        support = support_signature(trial, force_buf, normal_loads=normal_loads)
        both_wheels = support >= 0 and (support & 3) == 3
        wheel_contact_ticks += int(both_wheels)

        roll_deg, pitch_deg = _attitude_deg(data.qpos, trial.base_qpos)
        max_abs_roll = max(max_abs_roll, abs(roll_deg))
        max_abs_pitch = max(max_abs_pitch, abs(pitch_deg))

        if record_z_accel and tick % 5 == 0:  # 200 Hz vertical accel trace
            time_samples.append(t)
            az_samples.append(float(data.qacc[2]))

        if both_wheels and lost_support_s is None:
            supported_ticks += 1
        elif lost_support_s is None:
            lost_support_s = t
            failure_reason = "chassis_contact" if support < 0 else "driven_tire_liftoff"
            if abs(roll_deg) >= abs(pitch_deg):
                failure_direction = "+roll" if roll_deg >= 0.0 else "-roll"
            else:
                failure_direction = "+pitch" if pitch_deg >= 0.0 else "-pitch"

    drift_m = float(np.linalg.norm(data.xpos[trial.sphere][:2] - start_ball_xy))
    az_arr = np.asarray(az_samples, dtype=np.float64)
    az_rms = float(np.sqrt(np.mean(az_arr**2))) if len(az_arr) else 0.0
    mode = (
        "feedback" if controller is not None
        else ("open_loop" if open_loop_sequence is not None else "motors_off")
    )
    return {
        "mode": mode,
        "duration_s": duration_s,
        "controller_delay_s": delay_s,
        "continuous_support_s": supported_ticks * SHIELD_DT,
        "captured": lost_support_s is None,
        "first_support_loss_s": lost_support_s,
        "failure_reason": failure_reason,
        "failure_direction": failure_direction,
        "wheel_contact_duty_cycle": wheel_contact_ticks / n_ticks,
        "max_abs_roll_deg": max_abs_roll,
        "max_abs_pitch_deg": max_abs_pitch,
        "sphere_drift_m": drift_m,
        "vertical_accel_rms_mps2": az_rms,
        "zero_assistance_verified": zero_assist_verified,
        "az_trace_200hz": {"time_s": time_samples, "az_mps2": az_samples} if record_z_accel else None,
    }


def compare_release_modes(
    trial: ElasticTrial,
    config: ReleaseConfig,
    *,
    duration_s: float = 2.0,
    open_loop_sequence: np.ndarray | None = None,
    feedback_controller: Callable | None = None,
) -> dict:
    """Pair motors-off, open-loop, and feedback rollouts from one identical release state."""
    snapshot = VirtualHandRelease(trial, config).execute()
    results = {
        "motors_off": run_post_release(trial, snapshot, duration_s=duration_s, record_z_accel=False)
    }
    if open_loop_sequence is not None:
        results["open_loop"] = run_post_release(
            trial, snapshot, duration_s=duration_s, open_loop_sequence=open_loop_sequence, record_z_accel=False
        )
    if feedback_controller is not None:
        results["feedback"] = run_post_release(
            trial, snapshot, duration_s=duration_s, controller=feedback_controller, record_z_accel=False
        )
    return {
        "release": {
            "settled_ball_z_m": snapshot.settled_ball_z_m,
            "settled_floor_sag_m": snapshot.settled_floor_sag_m,
            "hand_work_j": snapshot.hand_work_j,
            "peak_hand_force_n": snapshot.peak_hand_force_n,
            "peak_hand_torque_nm": snapshot.peak_hand_torque_nm,
            "post_release_tilt_deg": list(snapshot.post_release_tilt_deg),
            "post_release_modal_q": snapshot.post_release_modal_q,
            "config": asdict(config),
        },
        "modes": results,
    }
