"""Replay learned transport and braking on the stock, freely rolling sphere."""

import argparse
from dataclasses import dataclass
import json
from math import isfinite, radians
from operator import index
from pathlib import Path

import mujoco
import numpy as np
from scipy.spatial.transform import Rotation

from openmbot.model.mbot2_spec import IMU_XYZ
from sim.mujoco.ball_balance import Ball, SHIELD_DT, Trial, WRITE_DT
from sim.mujoco.ball_controls import imu_attitude_at_rest, support_signature
from sim.mujoco.ball_learning import FEATURE_NAMES, TICKS_PER_WRITE, attitude, observation, write_report
from sim.mujoco.robot_model import stock_model


CHECKPOINT = (Path(__file__).resolve().parents[2] /
              "docs/evidence/2026-12-17/stock-ball-navigation-policy.json")
IMU_DT = .005
IMU_TICKS = round(IMU_DT / SHIELD_DT)
IMU_OFFSET = np.array(IMU_XYZ)
GRAVITY = np.array((0., 0., -9.81))
ACCEL_DECAY = np.exp(-IMU_DT / np.array((.12, .6, 1.8))[:, None])


def simulated_imu(data, accel_bias):
    """Synthesize ideal fused tilt and an IMU reading at the stock sensor offset."""
    world_to_body = Rotation.from_quat(data.qpos[3:7], scalar_first=True).inv()
    gyro = data.qvel[3:6].copy()
    accel = (world_to_body.apply(data.qacc[:3] - GRAVITY)
             + np.cross(data.qacc[3:6], IMU_OFFSET)
             + np.cross(gyro, np.cross(gyro, IMU_OFFSET)) + accel_bias)
    return attitude(np, data.qpos), gyro, accel


class SimulatedImuNoise:
    """Independent, repeatable measurement errors for the replay IMU."""

    def __init__(self, standard_deviations, seed):
        values = tuple(map(float, standard_deviations))
        self.seed = index(seed)
        if self.seed < 0 or not all(isfinite(value) and value >= 0. for value in values):
            raise ValueError("IMU noise needs finite, nonnegative standard deviations and seed")
        self.tilt_sd, self.gyro_sd, self.accel_sd = values
        self.rng = np.random.default_rng(self.seed) if any(values) else None

    def apply(self, tilt, gyro, accel):
        if self.rng is None:
            return tilt, gyro, accel
        noise = self.rng.standard_normal(8)
        return (tilt+radians(self.tilt_sd)*noise[:2], gyro+self.gyro_sd*noise[2:5],
                accel+self.accel_sd*noise[5:])

    def report(self):
        return {"tilt_sd_deg": self.tilt_sd, "gyro_sd_rad_s": self.gyro_sd,
                "accel_sd_mps2": self.accel_sd, "seed": self.seed}


@dataclass(frozen=True)
class RestImuCalibration:
    accel_bias: np.ndarray
    gyro_bias: np.ndarray
    peak_gyro: float | None


def calibrate_rest_imu(accel_bias, dt, tire_segments, *, gyro_bias=(0., 0., 0.)):
    """Estimate sensor offsets while the stock robot rests on the floor."""
    accel_bias = np.asarray(accel_bias, dtype=float)
    gyro_bias = np.asarray(gyro_bias, dtype=float)
    model = mujoco.MjModel.from_xml_string(*stock_model(dt=dt, tire_segments=tire_segments))
    data = mujoco.MjData(model)
    mujoco.mj_forward(model, data)
    chassis = model.body("chassis").id
    steps = round(SHIELD_DT/dt)
    first_sample = round(6. / SHIELD_DT)
    accel_samples = []
    gyro_samples = []
    max_gyro = 0.
    for tick in range(round(40. / SHIELD_DT)):
        mujoco.mj_step(model, data, steps)
        if tick >= first_sample:
            # Averaging every shield tick avoids aliasing periodic resting
            # contact accelerations into the synthetic accelerometer bias.
            mujoco.mj_forward(model, data)
            gyro = data.qvel[3:6]
            body_from_world = data.xmat[chassis].reshape(3, 3).T
            # Ideal tilt subtracts the same gravity projection used by simulated_imu.
            accel_samples.append(
                body_from_world @ data.qacc[:3] + np.cross(data.qacc[3:6], IMU_OFFSET)
                + np.cross(gyro, np.cross(gyro, IMU_OFFSET)) + accel_bias
            )
            if tick % IMU_TICKS == 0:
                reading = gyro + gyro_bias
                gyro_samples.append(reading)
                max_gyro = max(max_gyro, float(np.linalg.norm(reading)))
    return RestImuCalibration(np.mean(accel_samples, axis=0), np.mean(gyro_samples, axis=0), max_gyro)


class TravelEstimate:
    """Track relative heading and fit planar velocity from IMU and encoder data."""

    def __init__(self, fit):
        self.coefficients = np.asarray(fit["coeff"])
        self.feature_scale = np.asarray(fit["scale"])
        self.heading = 0.
        self.yaw_rate = None
        self.gyro = None
        self.filtered_accel = np.zeros((3, 2))
        self.velocity = np.zeros(2)
        self.position = np.zeros(2)

    def update_imu(self, tilt, gyro, accel):
        roll, pitch = tilt
        _, gy, gz = gyro
        yaw_rate = (gy*np.sin(roll) + gz*np.cos(roll)) / np.cos(pitch)
        if self.yaw_rate is not None:
            self.heading += .5 * IMU_DT * (self.yaw_rate + yaw_rate)
        orientation = Rotation.from_euler("ZYX", (self.heading, -pitch, roll))
        gyro_accel = np.zeros(3) if self.gyro is None else (gyro - self.gyro) / IMU_DT
        axle_accel = accel - np.cross(gyro_accel, IMU_OFFSET)
        axle_accel -= np.cross(gyro, np.cross(gyro, IMU_OFFSET))
        ground_accel = orientation.apply(axle_accel) + GRAVITY
        self.filtered_accel = ACCEL_DECAY*self.filtered_accel + IMU_DT*ground_accel[:2]
        self.yaw_rate, self.gyro = yaw_rate, gyro
        self.tilt, self.accel = tilt, accel

    def update_velocity(self, wheel_rates):
        heading_cos, heading_sin = np.cos(self.heading), np.sin(self.heading)
        frame = np.array(((heading_cos, -heading_sin), (heading_sin, heading_cos)))
        roll, pitch = self.tilt
        mean = float(wheel_rates.mean())
        features = np.r_[1., wheel_rates, self.gyro, roll, pitch, roll*mean, pitch*mean,
                         self.accel[:2], (self.filtered_accel@frame).ravel()]
        velocity = frame @ (features/self.feature_scale @ self.coefficients)
        self.position += .5*WRITE_DT*(velocity + self.velocity)
        self.velocity = .70*self.velocity + .30*velocity


class TravelCommand:
    """Convert estimated travel and the requested route into a duty correction."""

    def __init__(self, motion, legs, heading):
        self.motion = motion
        self.harmonics = np.asarray(motion["harmonics"])
        self.legs = legs
        self.first_heading = heading
        self.first_axis = np.array((np.cos(heading), np.sin(heading)))
        self.second_axis = np.array((-self.first_axis[1], self.first_axis[0]))
        self.destination = self.first_axis * legs[0]
        if len(legs) == 2:
            self.destination += self.second_axis * legs[1]
        self.turn_s = None
        self.brake_s = None

    def correction(self, estimate, pitch_target, time_s):
        position = estimate.position
        motion = self.motion
        initial_distance = self.first_axis @ position
        turning_route = len(self.legs) == 2
        if turning_route and self.turn_s is None and initial_distance >= self.legs[0]:
            self.turn_s = time_s
        heading = self.first_heading
        remaining = self.legs[0] - initial_distance
        if self.turn_s is not None:
            heading += min(1., (time_s - self.turn_s)/1.4) * np.pi/2
            position = position - self.legs[0]*self.first_axis
            remaining = self.legs[1] - self.second_axis@position

        forward = np.array((np.cos(heading), np.sin(heading)))
        cross = np.array((-forward[1], forward[0]))
        axial_speed = float(forward @ estimate.velocity)
        lateral_speed = float(cross @ estimate.velocity)
        lateral_offset = cross @ position
        last_leg = self.turn_s is not None or not turning_route
        brake_threshold = motion["brake_distance_m"] + max(0., axial_speed)*.5
        if last_leg and self.brake_s is None and remaining <= brake_threshold:
            self.brake_s = time_s
        if self.brake_s is None:
            speed_scale = np.clip(motion["drive_level"] + motion["speed_gain"]*(.072-axial_speed), .15, 1.3)
            steering = np.clip(1.6*lateral_offset + .75*lateral_speed, -.35, .35)
        else:
            reference_speed = np.clip(.38*remaining, -.04, .04)
            lateral_error = -.55*lateral_offset - 1.4*lateral_speed
            speed_scale = np.clip(motion["brake_gain"]*(reference_speed-axial_speed), -.95, .72)
            speed_scale *= min(1., (time_s-self.brake_s)/.4)
            steering = np.clip(-motion["brake_steering_gain"]*lateral_error, -.40, .40)
        phase = estimate.heading - (heading - steering)
        basis = np.array((np.cos(phase), np.sin(phase), np.cos(2*phase), np.sin(2*phase)))
        scale = motion["duty_scale"] * speed_scale
        scale *= max(0., min(1., (time_s-motion["delay_s"])/motion["ramp_s"]))
        roll, pitch = estimate.tilt
        gx, gy, _ = estimate.gyro
        risk = np.rad2deg(abs(roll+.13*gx) + .42*abs(pitch-pitch_target-.13*gy))
        guard = motion["tilt_guard_deg"]
        scale *= np.clip((guard-risk)/max(.4, .55*guard), 0., 1.)
        return scale * (self.harmonics @ basis)


def replay(checkpoint, route, duration, *, tilt=(0., 0.), heading_deg=0., accel_bias=None, trace=None):
    """Replay a route using sensed feedback and log sphere truth for scoring."""
    trial = Trial(Ball(**checkpoint["ball"]))
    if checkpoint["duty_cap"] != trial.plant.duty_limit:
        raise ValueError("checkpoint duty cap does not match the stock replay model")
    balance = checkpoint["balance"]
    weights = np.asarray(balance["weights"])
    if balance["features"] != list(FEATURE_NAMES) or weights.shape != (2, len(FEATURE_NAMES)):
        raise ValueError("checkpoint uses a different balance policy")
    bias = np.asarray(checkpoint["imu_bias_mps2"] if accel_bias is None else accel_bias)
    trial.reset(roll_deg=tilt[0], pitch_deg=tilt[1])
    estimate = TravelEstimate(checkpoint["velocity"])
    command = TravelCommand(checkpoint["motion"], route, np.deg2rad(heading_deg))
    data, model, drive = trial.data, trial.model, trial.drive
    pitch_target = float(imu_attitude_at_rest(trial)[1])
    encoder = np.rint(np.rad2deg(data.qpos[trial.wheel_angles]))
    sphere_start = data.xpos[trial.sphere, :2].copy()
    sphere_dof = int(model.joint("sphere_free").dofadr[0])
    force = np.zeros(6)
    count = still_ticks = 0
    xy = np.zeros(2)
    speed = 0.
    corner = stopped_s = reached_s = None
    loss = "window_complete"
    path = []
    for tick in range(round(duration / SHIELD_DT)):
        if tick % IMU_TICKS == 0:
            estimate.update_imu(*simulated_imu(data, bias))
        if tick % TICKS_PER_WRITE == 0:
            previous_encoder = encoder
            features, encoder = observation(
                np, data.qpos, data.qvel, trial.wheel_angles, encoder, pitch_target)
            estimate.update_velocity(np.deg2rad(encoder - previous_encoder)/WRITE_DT)
            correction = command.correction(estimate, pitch_target, tick*SHIELD_DT)
            if corner is None and command.turn_s is not None:
                corner = (data.xpos[trial.sphere, :2] - sphere_start).tolist()
            common, differential = weights @ features + correction
            drive.command((common-differential, common+differential), data.qpos[trial.wheel_angles])
        data.ctrl[:] = drive.advance(data.qvel[trial.wheel_rates])
        mujoco.mj_step(model, data, trial.physics_per_tick)
        mujoco.mj_forward(model, data)
        support = support_signature(trial, force)
        supported = support >= 0 and support & 3 == 3
        displacement = data.xpos[trial.sphere, :2] - sphere_start
        if trace is not None and (tick % 20 == 0 or not supported):
            trace.write(json.dumps({"time_s": (tick+1)*SHIELD_DT, "qpos": data.qpos.tolist(),
                                    "sphere_xy_m": displacement.tolist(), "support": support}) + "\n")
        if not supported:
            loss = "chassis_contact" if support < 0 else "driven_tire_liftoff"
            break
        xy = displacement
        speed = float(np.linalg.norm(data.qvel[sphere_dof:sphere_dof+2]))
        count += 1
        elapsed = count*SHIELD_DT
        if tick % 100 == 0:
            path.append((elapsed, *xy.tolist()))
        progress = command.first_axis@xy if len(route) == 1 else np.linalg.norm(xy)
        if reached_s is None and progress >= 1.:
            reached_s = elapsed
        at_stop = np.linalg.norm(command.destination - xy) < .13 and speed < .025
        still_ticks = still_ticks+1 if at_stop else 0
        if stopped_s is None and still_ticks*SHIELD_DT >= 2.:
            stopped_s = elapsed
    turn_angle = None
    if corner is not None:
        initial_leg = np.asarray(corner)
        final_leg = xy - initial_leg
        lengths = np.linalg.norm(initial_leg)*np.linalg.norm(final_leg)
        if lengths > 0.:
            turn_angle = float(np.rad2deg(np.arccos(np.clip(initial_leg@final_leg/lengths, -1., 1.))))
    return {"mujoco": mujoco.__version__, "ball": checkpoint["ball"], "duty_cap": drive.duty_limit,
            "tilt_deg": list(tilt), "command_heading_deg": heading_deg, "imu_bias_mps2": bias.tolist(),
            "hold_s": count*SHIELD_DT, "duration_s": duration, "termination": loss,
            "target_xy_m": command.destination.tolist(), "endpoint_xy_m": xy.tolist(),
            "endpoint_estimate_m": estimate.position.tolist(), "endpoint_speed_mps": speed,
            "reached_1m_s": reached_s, "turn_s": command.turn_s, "turn_xy_m": corner,
            "net_path_turn_deg": turn_angle,
            "braking_s": command.brake_s, "two_seconds_near_stop_s": stopped_s,
            "terminal_still_s": still_ticks*SHIELD_DT, "path_txy": path}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("demo", choices=("stop", "corner"))
    parser.add_argument("--out", type=Path, required=True, help="directory for replay.json")
    parser.add_argument("--trace", action="store_true", help="record poses at 50 Hz")
    parser.add_argument("--tilt", type=float, nargs=2, default=(0., 0.), metavar=("ROLL", "PITCH"))
    parser.add_argument("--heading", type=float, default=0., help="first leg heading in degrees")
    parser.add_argument("--imu-bias", type=float, nargs=3, metavar=("X", "Y", "Z"))
    args = parser.parse_args()
    angles_and_bias = (*args.tilt, args.heading, *(args.imu_bias or ()))
    if not all(map(isfinite, angles_and_bias)):
        parser.error("tilt, heading and accelerometer bias must be finite")
    checkpoint = json.loads(CHECKPOINT.read_text())
    demo = checkpoint["demos"][args.demo]
    args.out.mkdir(parents=True, exist_ok=False)
    options = dict(tilt=args.tilt, heading_deg=args.heading, accel_bias=args.imu_bias)
    if args.trace:
        with (args.out/"trace.jsonl").open("w") as trace:
            report = replay(checkpoint, demo["leg_lengths_m"], demo["duration_s"], trace=trace, **options)
    else:
        report = replay(checkpoint, demo["leg_lengths_m"], demo["duration_s"], **options)
    write_report(args.out/"replay.json", report)
    print(json.dumps({key: value for key, value in report.items() if key != "path_txy"}))


if __name__ == "__main__":
    main()
