"""Replay stock-sensor controllers on a freely moving pressurized shell."""

import argparse
from concurrent.futures import ProcessPoolExecutor
from contextlib import nullcontext
from dataclasses import dataclass
import json
from pathlib import Path

import mujoco
import numpy as np
from scipy.spatial.transform import Rotation

from release_pressurized_ball import (
    DAMPING_S,
    PRESSURE_PA,
    RELEASE_S,
    RADIUS_M,
    STATE,
    ReleaseRig,
    smoothstep,
)
from sim.mujoco.ball_balance import Ball, SHIELD_DT, Trial, WRITE_DT
from sim.mujoco.ball_course import (
    COURSE_CHECKPOINT,
    FIRST_SPEED,
    Course,
    CourseFeedback,
)
from sim.mujoco.ball_learning import (
    _anchor_observation,
    balance_pitch_target,
    duty_command,
    observation,
)
from sim.mujoco.ball_navigation import IMU_DT, SimulatedImuNoise, simulated_imu

EVIDENCE = Path(__file__).parent
LEARNED = EVIDENCE / "stock-oval-hold-reward-followup.json"
MODELS = ("coast", "rigid", "learned_mjx")


@dataclass(frozen=True)
class Scenario:
    name: str
    pressure_pa: float
    damping: float = 0.0
    roll_deg: float = 0.0
    push_y_n: float = 0.0
    noise_seed: int = 0


@dataclass(frozen=True)
class CaptureProfile:
    pulse_s: float = 0.30
    common: float = 0.0
    differential: float = 0.0
    heading_gain: float = 0.0
    yaw_rate_gain: float = 0.0

    def command(self, command, elapsed, initial_roll, heading, gyro):
        phase = np.clip(elapsed / self.pulse_s, 0.0, 1.0)
        pulse = np.sin(np.pi * phase) ** 2
        # The differential sign follows the original stopped controller.
        yaw = self.differential * np.sign(initial_roll) * pulse
        correction = np.clip(
            self.heading_gain * heading + self.yaw_rate_gain * gyro[2], -0.08, 0.08
        )
        return (
            command + pulse * self.common + (yaw + correction) * np.array((1.0, -1.0))
        )


class Stop:
    stop_s = 0.0
    pause_windows = ()


def matched_course(turn):
    # Stay within the existing grid of rolling speed and turn-rate references.
    course = Course(0.20, turn)
    course.pause_windows = ((0.0, 1.5, 0.0),)
    course.ramp_s = 3.0
    if not turn:
        course.turn_rate = 0.0
    course.turn_start_s, course.turn_end_s = 8.0, 18.5
    course.shift_s, course.brake_s, course.stop_s = 10.0, 19.5, 22.5
    return course


class AnchoredCourseFeedback(CourseFeedback):
    """Follow a moving position reference with the tuned stop feedback."""

    def __init__(self, trial, checkpoint, course, lead_s, velocity_fraction, lean_deg):
        super().__init__(trial, checkpoint, course)
        self.lead_s = lead_s
        gain = 0.5 * (self.gain + self.rest["k"])
        # Both velocity errors are in the path frame. Shift their common-duty
        # reference together while retaining the tuned differential correction.
        self.forward_velocity_gain = velocity_fraction * np.mean(
            gain[:, self.nv] + gain[:, self.nv + self.sphere_rate]
        )
        self.lean_deg = lean_deg
        self.neutral_pitch = self.balance_pitch
        eq = self.rest["eq"]
        self.neutral_rotation = Rotation.from_quat(eq[3:7], scalar_first=True)
        self.neutral_center = eq[self.ball_qpos : self.ball_qpos + 3].copy()
        self.neutral_arm = eq[:3] - self.neutral_center
        self.anchor_origin = None

    def command_on_course(self, encoder, drive, elapsed):
        speed, yaw_rate = self.course.reference(elapsed)
        previous_speed, previous_yaw = self.previous_reference
        yaw_step = np.deg2rad(0.5 * (previous_yaw + yaw_rate) * WRITE_DT)
        mid_heading = self.path_heading + 0.5 * yaw_step
        self.path_heading += yaw_step
        self.path_position += (
            0.5
            * (previous_speed + speed)
            * WRITE_DT
            * np.array((np.cos(mid_heading), np.sin(mid_heading), 0.0))
        )
        self.previous_reference = speed, yaw_rate
        if self.anchor_origin is not None:
            front = np.array(
                (np.cos(self.path_heading), np.sin(self.path_heading), 0.0)
            )
            self.stop_anchor[:] = (
                self.anchor_origin + self.path_position + self.lead_s * speed * front
            )
        if self.lean_deg:
            self._set_lean_reference(speed)
        duty = self.command_stopped(
            encoder, drive.voltage, drive.commands, drive.tick_ms
        )
        if self.anchor_origin is None:
            self.anchor_origin = self.stop_anchor.copy()
        return duty + self.forward_velocity_gain * speed

    def _set_lean_reference(self, speed):
        pitch = np.deg2rad(self.lean_deg) * speed / FIRST_SPEED
        tilt = Rotation.from_euler("y", -pitch)
        eq = self.rest["eq"]
        eq[:3] = self.neutral_center + tilt.apply(self.neutral_arm)
        eq[3:7] = (tilt * self.neutral_rotation).as_quat(scalar_first=True)
        self.balance_pitch = self.neutral_pitch + pitch


class LearnedBalance:
    def __init__(self, reference, weights):
        self.target_pitch = balance_pitch_target(reference)
        self.weights = np.asarray(weights)
        self.origin = None
        self.last = None
        self.heading = self.rate = 0.0

    def sample(self, tilt, gyro, accel):
        self.imu = tilt, gyro

    def command(self, data, rig):
        encoder = np.rint(np.rad2deg(data.qpos[rig.wheel_angles]))
        if self.origin is None:
            self.origin = self.last = encoder
        features, self.last = observation(
            np,
            data.qpos,
            data.qvel,
            rig.wheel_angles,
            self.last,
            self.target_pitch,
            imu=self.imu,
        )
        features, self.heading, self.rate = _anchor_observation(
            np,
            features,
            data.qpos,
            data.qvel,
            self.last,
            self.origin,
            self.heading,
            self.rate,
            imu=self.imu,
        )
        return duty_command(np, self.weights, features, rig.drive.duty_limit)


def prepared_release(rig, scenario, *, transfer_load=False):
    """Match the loaded shell state for all policies within a scenario."""
    prepared = rig.prepare()
    rig.guided_load_work_j = 0.0
    if not scenario.roll_deg and not transfer_load:
        return prepared
    _, position, orientation, _, _ = prepared
    if scenario.roll_deg:
        roll = Rotation.from_euler("x", scenario.roll_deg, degrees=True)
        for k in range(round(0.65 / rig.dt)):
            fraction = smoothstep(k * rig.dt / 0.40)
            shift = Rotation.from_rotvec(fraction * roll.as_rotvec()) * orientation
            rig.step(position, shift, 1.0)
        orientation = roll * orientation
    vertical_scale = 1.0
    if transfer_load:
        # Hand guides the horizontal position and lean while giving the shell the full weight.
        for k in range(round(1.40 / rig.dt)):
            vertical_scale = 1.0 - smoothstep(k * rig.dt / 0.70)
            contact = rig.step(
                position, orientation, 1.0, audit=True, vertical_scale=vertical_scale
            )
            rig.guided_load_work_j += contact["support_work"]
    sample = rig.step(
        position, orientation, 1.0, audit=True, vertical_scale=vertical_scale
    )
    if transfer_load:
        rig.guided_load_work_j += sample["support_work"]
    state = np.empty(mujoco.mj_stateSize(rig.model, STATE))
    mujoco.mj_getState(rig.model, rig.data, state, STATE)
    return state, position, orientation, sample["load"], sample["collision"]


def ball_xy(rig):
    return np.average(rig.data.flexvert_xpos[:, :2], weights=rig.node_mass, axis=0)


def replay(
    rig,
    prepared,
    scenario,
    label,
    duration,
    trace,
    *,
    profile=CaptureProfile(),
    brake_gains=None,
    course=None,
    transfer_load=False,
    anchor_lead=None,
    velocity_fraction=0.0,
    lean_deg=0.0,
):
    m, d = rig.model, rig.data
    state, target, attitude, initial_loads, initial_collision = prepared
    mujoco.mj_setState(m, d, state, STATE)
    mujoco.mj_forward(m, d)
    rig.drive.reset(d.qpos[rig.wheel_angles])
    nominal = Trial(
        Ball(diameter_mm=round(RADIUS_M * 2000), mass_kg=float(rig.node_mass.sum()))
    )
    if label == "rigid":
        checkpoint = json.loads(COURSE_CHECKPOINT.read_bytes())
        if brake_gains is not None:
            checkpoint["stopping"].update(brake_gains)
        if anchor_lead is None:
            policy = CourseFeedback(nominal, checkpoint, course=course or Stop())
        else:
            policy = AnchoredCourseFeedback(
                nominal, checkpoint, course, anchor_lead, velocity_fraction, lean_deg
            )
    elif label == "learned_mjx":
        weights = json.loads(LEARNED.read_bytes())["pose_weighted_gpu"][
            "selected_weights"
        ]
        policy = LearnedBalance(nominal, weights)

    noise = SimulatedImuNoise((0.03, 0.003, 0.012), scenario.noise_seed)
    n_per_tick = round(SHIELD_DT / rig.dt)
    n_per_imu = round(IMU_DT / rig.dt)
    n_per_write = round(WRITE_DT / rig.dt)
    n_release = round(RELEASE_S / rig.dt)
    start_xy = last_xy = ball_xy(rig)
    start_yaw = 0.0
    quiet = quiet_total = supported = max_drift = peak_heading = support_work = 0.0
    hold_error = 0.0
    post_fixture_max = 0.0
    support_lost_s = None
    reason = "window_complete"
    peak_duty = accumulated_yaw = 0.0
    elapsed = 0.0
    previous_heading = 0.0
    initial_roll = 0.0
    previous_direction = np.zeros(2)
    reversals = 0
    forward_rates = [[], []]
    peak_path_error = stop_drift = 0.0
    stop_origin = None
    initial_frame = None
    release_loads = None
    release_velocity = None
    peak_roll = peak_pitch = 0.0
    displacement_m = 0.0
    forward_progress = forward_peak = 0.0
    motor_work = shell_work = pressure_work = damping_work = 0.0
    for tick in range(n_release + round(duration / rig.dt)):
        t = tick * rig.dt
        elapsed = max(0.0, t - RELEASE_S + rig.dt)
        released = tick >= n_release
        fraction = 1.0 - smoothstep(t / RELEASE_S)
        if tick == n_release:
            start_xy = last_xy = ball_xy(rig)
            orientation = d.xmat[rig.chassis]
            start_yaw = float(np.arctan2(orientation[3], orientation[0]))
            initial_frame = Rotation.from_euler("z", -start_yaw)
            initial_roll = float(np.arctan2(orientation[7], orientation[8]))
        if label != "coast" and tick % n_per_imu == 0:
            policy.sample(*noise.apply(*simulated_imu(d, np.zeros(3))))
        if tick % n_per_tick == 0:
            if tick % n_per_write == 0:
                command = np.zeros(2)
                if released and label == "rigid":
                    encoder = np.rint(np.rad2deg(d.qpos[rig.wheel_angles]))
                    command = policy.command_on_course(encoder, rig.drive, elapsed)
                    command = profile.command(
                        command, elapsed, initial_roll, policy.heading, policy.last_gyro
                    )
                elif released and label == "learned_mjx":
                    command = policy.command(d, rig)
                direction = np.where(np.abs(command) > 0.015, np.sign(command), 0.0)
                reversals += int(np.count_nonzero(direction * previous_direction < 0))
                previous_direction = np.where(
                    direction != 0, direction, previous_direction
                )
                rig.drive.command(command, d.qpos[rig.wheel_angles])
            d.ctrl[:] = rig.drive.advance(d.qvel[rig.wheels])
        phase = (elapsed - 1.5) / 0.18
        push = (
            np.array((0.0, scenario.push_y_n * np.sin(np.pi * phase) ** 2, 0.0))
            if 0.0 < phase < 1.0
            else None
        )
        sample = rig.step(
            target,
            attitude,
            fraction,
            scenario.damping if released else 0.0,
            audit=True,
            shell_push=push,
            vertical_scale=0.0 if transfer_load else 1.0,
        )
        support_work += sample["support_work"]
        if not released:
            continue
        motor_work += sample["motor_work"]
        shell_work += sample["shell_on_robot_work"]
        pressure_work += sample["pressure_work"]
        damping_work += sample["damping_work"]
        if release_loads is None:
            release_loads = sample["load"].tolist()
            release_velocity = np.average(
                d.qvel[rig.node_dof], weights=rig.node_mass, axis=0
            ).tolist()
        post_fixture_max = max(post_fixture_max, float(np.linalg.norm(rig.fixture[:6])))
        peak_duty = max(peak_duty, float(np.max(np.abs(rig.drive.duty))))
        xy = ball_xy(rig)
        displacement = xy - start_xy
        displacement_m = float(np.linalg.norm(displacement))
        max_drift = max(max_drift, displacement_m)
        forward_progress = float(displacement @ (np.cos(start_yaw), np.sin(start_yaw)))
        forward_peak = max(forward_peak, forward_progress)
        speed = float(np.linalg.norm(xy - last_xy) / rig.dt)
        last_xy = xy
        orientation = d.xmat[rig.chassis]
        roll_deg = float(np.rad2deg(np.arctan2(orientation[7], orientation[8])))
        pitch_deg = float(
            np.rad2deg(np.arctan2(orientation[6], np.hypot(*orientation[7:9])))
        )
        peak_roll = max(peak_roll, abs(roll_deg))
        peak_pitch = max(peak_pitch, abs(pitch_deg))
        heading = np.arctan2(orientation[3], orientation[0]) - start_yaw
        heading_deg = float(np.rad2deg(np.arctan2(np.sin(heading), np.cos(heading))))
        error_deg = heading_deg
        if course is not None:
            course_xy = initial_frame.apply(np.r_[displacement, 0.0])[:2]
            target_heading = policy.path_heading
            error = heading - target_heading
            error_deg = float(np.rad2deg(np.arctan2(np.sin(error), np.cos(error))))
            peak_path_error = max(
                peak_path_error,
                float(np.linalg.norm(course_xy - policy.path_position[:2])),
            )
            if elapsed >= course.stop_s:
                if stop_origin is None:
                    stop_origin = xy.copy()
                stop_drift = max(stop_drift, float(np.linalg.norm(xy - stop_origin)))
            elif tick % n_per_write == 0:
                # Sample the velocity of the shell's centre in the direction the robot faces.
                if 6.0 <= elapsed <= 8.0 or 17.0 <= elapsed <= 19.0:
                    plateau = int(elapsed >= 17.0)
                    ball_velocity = np.average(
                        d.qvel[rig.node_dof], weights=rig.node_mass, axis=0
                    )
                    forward_rates[plateau].append(
                        float(orientation[[0, 3]] @ ball_velocity[:2])
                    )
        peak_heading = max(peak_heading, abs(error_deg))
        accumulated_yaw += abs((heading_deg - previous_heading + 180.0) % 360.0 - 180.0)
        previous_heading = heading_deg
        yaw_rate = float(orientation[6:9] @ d.qvel[rig.base_dof + 3 : rig.base_dof + 6])
        both = bool(min(sample["load"][:2]) > 0.01 and not sample["collision"])
        supported += rig.dt * both
        settled = (
            both
            and speed < 0.02
            and abs(error_deg) < 5.0
            and abs(yaw_rate) < np.deg2rad(4.0)
            and (course is None or elapsed >= course.stop_s)
        )
        quiet = quiet + rig.dt if settled else 0.0
        quiet_total += rig.dt * settled
        hold_error += rig.dt * (
            min(2.0, speed / 0.02)
            + min(2.0, abs(yaw_rate) / np.deg2rad(4.0))
            + min(2.0, abs(heading_deg) / 5.0)
        )
        if not both and support_lost_s is None:
            support_lost_s = elapsed
        fell = float(orientation[8]) < 0.70
        if trace is not None and (
            tick % n_per_write == 0 or sample["collision"] or fell
        ):
            mask = (
                -1
                if sample["collision"]
                else sum(1 << i for i, f in enumerate(sample["load"]) if f > 0.01)
            )
            trace.write(
                json.dumps(
                    dict(
                        time_s=elapsed,
                        qpos=d.qpos.tolist(),
                        sphere_xy_m=displacement.tolist(),
                        forward_progress_m=forward_progress,
                        support=mask,
                        loads_n=sample["load"].tolist(),
                        heading_deg=heading_deg,
                        duty_request=command.tolist(),
                        applied_duty=rig.drive.duty.tolist(),
                        wheel_rate_rad_s=d.qvel[rig.wheels].tolist(),
                    )
                )
                + "\n"
            )
        if sample["collision"] or fell:
            reason = "chassis_contact" if sample["collision"] else "fallen"
            break
    result = dict(
        name=label,
        scenario=scenario.name,
        pressure_pa=scenario.pressure_pa,
        damping_per_s=scenario.damping,
        roll_deg=scenario.roll_deg,
        push_y_n=scenario.push_y_n,
        reason=reason,
        elapsed_s=elapsed,
        both_tyres_supported_s=supported,
        first_support_loss_s=support_lost_s,
        terminal_quiet_s=quiet,
        quiet_total_s=quiet_total,
        mean_hold_error=float(hold_error / elapsed),
        peak_drift_m=max_drift,
        heading_deg=heading_deg,
        final_roll_deg=roll_deg,
        final_pitch_deg=pitch_deg,
        peak_abs_roll_deg=peak_roll,
        peak_abs_pitch_deg=peak_pitch,
        peak_heading_error_deg=peak_heading,
        accumulated_yaw_deg=accumulated_yaw,
        command_reversals=reversals,
        final_drift_m=displacement_m,
        final_forward_progress_m=forward_progress,
        peak_forward_progress_m=forward_peak,
        final_ball_speed_mps=speed,
        final_yaw_rate_deg_s=float(np.rad2deg(yaw_rate)),
        peak_duty=peak_duty,
        initial_loads_n=initial_loads.tolist(),
        first_released_loads_n=release_loads,
        first_released_ball_velocity_mps=release_velocity,
        initial_chassis_contact=initial_collision,
        support_work_j=support_work,
        post_release_fixture_force_n=post_fixture_max,
        post_release_motor_work_j=motor_work,
        post_release_shell_on_robot_work_j=shell_work,
        post_release_pressure_work_j=pressure_work,
        post_release_material_damping_work_j=damping_work,
        warnings=int(sum(w.number for w in d.warning)),
        guided_load_transfer=transfer_load,
        guided_load_work_j=rig.guided_load_work_j,
    )
    if course is not None:
        result.update(
            commanded_heading_deg=float(np.rad2deg(policy.path_heading)),
            measured_forward_speed_mps=[
                float(np.median(rows)) if rows else None for rows in forward_rates
            ],
            peak_path_error_m=peak_path_error,
            stop_drift_m=stop_drift if stop_origin is not None else None,
        )
    return result


def run_group(job):
    (
        scenario,
        dt,
        duration,
        out,
        labels,
        turn,
        brake_gains,
        anchor_lead,
        velocity_fraction,
    ) = job
    rig = ReleaseRig(dt, 2, pressure_pa=scenario.pressure_pa)
    prepared = prepared_release(rig, scenario)
    course = matched_course(turn) if turn else None
    rows = []
    for label in labels:
        filename = out / f"{scenario.name}-{dt:g}-{label}.jsonl"
        with filename.open("w") if out is not None else nullcontext() as trace:
            row = replay(
                rig,
                prepared,
                scenario,
                label,
                duration,
                trace,
                course=course,
                brake_gains=brake_gains,
                anchor_lead=anchor_lead,
                velocity_fraction=velocity_fraction,
            )
        rows.append(row)
        print(json.dumps(row), flush=True)
    return rows


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out", type=Path, required=True)
    parser.add_argument("--seconds", type=float, default=8.0)
    parser.add_argument("--refined", action="store_true")
    parser.add_argument(
        "--course", action="store_true", help="compare left and right 12-degree routes"
    )
    parser.add_argument(
        "--stop-report",
        type=Path,
        help="use the first training finalist from a stop-gain search",
    )
    parser.add_argument(
        "--anchor-lead",
        type=float,
        help="move the stop target instead of switching controllers",
    )
    parser.add_argument(
        "--anchor-velocity-fraction",
        type=float,
        default=0.0,
        help="signed fraction of the stopped controller's common velocity gains used for tracking",
    )
    args = parser.parse_args()
    if not np.isfinite(args.seconds) or args.seconds < 0.02:
        parser.error("Use a finite observation of at least one control period.")
    if args.course and args.seconds <= 22.5:
        parser.error(
            "The course requires more than 22.5 seconds including the stop window."
        )
    if args.anchor_lead is not None and (
        not args.course or not np.isfinite(args.anchor_lead) or args.anchor_lead < 0.0
    ):
        parser.error(
            "The moving stop target needs a course and a finite nonnegative lead."
        )
    if not -1.0 <= args.anchor_velocity_fraction <= 1.0 or (
        args.anchor_velocity_fraction and args.anchor_lead is None
    ):
        parser.error(
            "The velocity fraction must be in [-1, 1] and needs a moving stop target."
        )
    stop_profile = None
    brake_gains = None
    if args.stop_report:
        stop_report = json.loads(args.stop_report.read_bytes())
        stop_profile = stop_report["finalists"][0]
        brake_gains = stop_report["training"][stop_profile]["gains"]
    args.out.mkdir(parents=True, exist_ok=False)
    variants = [
        Scenario("nominal", PRESSURE_PA, noise_seed=1),
        Scenario(
            "nominal-rolled", PRESSURE_PA, roll_deg=0.40, push_y_n=0.20, noise_seed=2
        ),
        Scenario("soft-rolled", 3200.0, roll_deg=-0.40, push_y_n=-0.20, noise_seed=3),
        Scenario("firm-damped", 4400.0, damping=DAMPING_S, push_y_n=0.20, noise_seed=4),
    ]
    dt = 0.00025 if args.refined else 0.0005
    labels = MODELS
    jobs = [
        (variant, dt, args.seconds, args.out, labels, 0.0, brake_gains, None, 0.0)
        for variant in variants
    ]
    if args.course:
        jobs = [
            (
                Scenario(f"nominal-{side}", PRESSURE_PA, noise_seed=seed),
                dt,
                args.seconds,
                args.out,
                ("rigid",),
                turn,
                brake_gains,
                args.anchor_lead,
                args.anchor_velocity_fraction,
            )
            for side, seed, turn in (("left", 730218, 12.0), ("right", 730219, -12.0))
        ]
    with ProcessPoolExecutor(max_workers=len(jobs)) as pool:
        rows = [
            row
            for group in pool.map(
                run_group,
                jobs,
            )
            for row in group
        ]
    (args.out / "balance.json").write_text(
        json.dumps(
            dict(
                mujoco=mujoco.__version__,
                dt_s=dt,
                seconds=args.seconds,
                stop_profile=stop_profile,
                anchor_lead_s=args.anchor_lead,
                anchor_velocity_fraction=args.anchor_velocity_fraction,
                results=rows,
            ),
            indent=2,
        )
        + "\n"
    )


if __name__ == "__main__":
    main()
