"""Replay stock IMU and encoder feedback on the inflatable sphere."""

import argparse
from collections import deque
from contextlib import nullcontext
from dataclasses import asdict
import json
import math
from pathlib import Path

import mujoco
import numpy as np
from scipy.spatial.transform import Rotation

from sim.mujoco.ball_balance import Ball, SHIELD_DT, SUPPORTS, Trial, WRITE_DT
from sim.mujoco.ball_capture import MovingRelease
from sim.mujoco.ball_controls import support_signature
from sim.mujoco.ball_learning import TICKS_PER_WRITE, attitude, write_report
from sim.mujoco.ball_navigation import IMU_DT, IMU_OFFSET, IMU_TICKS, simulated_imu


CHECKPOINT = (Path(__file__).resolve().parents[2] /
              "docs/evidence/2026-12-17/stock-inflatable-stationary-policy.json")
RECOVERY_CHECKPOINT = CHECKPOINT.with_name("stock-inflatable-recovery-policy.json")
REFINED_CHECKPOINT = CHECKPOINT.with_name("stock-inflatable-refined-stationary-policy.json")
LARGE_CHECKPOINT = CHECKPOINT.with_name("stock-inflatable-large-stationary-policy.json")
ROLL_CHECKPOINT = CHECKPOINT.with_name("stock-inflatable-refined-roll-policy.json")
UP = np.array((0., 0., 1.))
PUSH_START_S = 1.6
PUSH_DURATION_S = .1


class StationaryFeedback:
    """Estimate sphere motion using wheel contact geometry and sampled acceleration."""

    def __init__(self, trial, checkpoint):
        model = trial.model
        reference = mujoco.MjData(model)
        reference.qpos[:] = checkpoint["equilibrium_qpos"]
        mujoco.mj_forward(model, reference)
        self.orientation = Rotation.from_quat(reference.qpos[3:7], scalar_first=True)
        center = reference.qpos[trial.ball_qpos:trial.ball_qpos+3]
        self.reference_arm = reference.qpos[:3] - center
        self.arm = self.orientation.inv().apply(self.reference_arm)
        contacts = {}
        for contact in reference.contact:
            first, second = map(int, contact.geom)
            if trial.ball_geom in (first, second):
                contacts[second if first == trial.ball_geom else first] = contact.pos.copy()
        spin_rows = []
        wheel_rows = np.zeros((6, 2))
        for wheel, (geom, joint) in enumerate(zip(trial.supports[:2], trial.wheels, strict=True)):
            contact = contacts[geom]
            contact_arm = self.orientation.inv().apply(contact - center)
            spin_rows.append(np.cross(np.eye(3), contact_arm).T)
            axle_arm = contact - reference.xanchor[joint.id]
            wheel_rows[3*wheel:3*wheel+3, wheel] = self.orientation.inv().apply(
                np.cross(reference.xaxis[joint.id], axle_arm))
        self.wheel_to_spin = np.linalg.pinv(np.vstack(spin_rows)) @ wheel_rows
        self.radius = trial.ball.radius
        self.gravity = model.opt.gravity.copy()
        self.nv = model.nv
        self.sphere_rate = int(model.joint("sphere_free").dofadr[0])
        self.wheel_rates = self.nv + np.array(trial.wheel_rates)
        self.gain = np.asarray(checkpoint["duty_gain"])
        self.delay = max(trial.drive.delay)
        self.yaw_gain = checkpoint["yaw_gain"]
        self.alpha = np.exp(-TICKS_PER_WRITE*SHIELD_DT/checkpoint["velocity_filter_s"])
        self.residual_gain = None
        if "recovery" in checkpoint:
            recovery = checkpoint["recovery"]
            self.alpha = np.exp(-WRITE_DT/recovery["velocity_filter_s"])
            self.yaw_gain = recovery["yaw_gain"]
            self.velocity_gain = recovery["velocity_gain"]
            self.position_gain = recovery["position_gain"]
            self.residual_gain = np.asarray(recovery["duty_gain"])
            _, self.reference_pitch = attitude(np, reference.qpos)
        self.encoders = deque(maxlen=checkpoint["encoder_window_writes"] + 1)
        self.state = np.zeros(2*self.nv + 2 + 2*self.delay)
        self.heading = 0.
        self.velocity = np.zeros(3)
        self.position = np.zeros(3)
        self.last_accel = None
        self.last_gyro = None
        self.last_ball_velocity = None

    def sample(self, tilt, gyro, accel):
        self.last_tilt = tilt
        roll, pitch = tilt
        _, gy, gz = gyro
        self.heading += IMU_DT*(gy*np.sin(roll) + gz*np.cos(roll))/np.cos(pitch)
        self.rotation = Rotation.from_euler("ZYX", (self.heading, -pitch, roll))
        angular_accel = np.zeros(3) if self.last_gyro is None else (gyro - self.last_gyro)/IMU_DT
        linear = accel - np.cross(angular_accel, IMU_OFFSET) - np.cross(gyro, np.cross(gyro, IMU_OFFSET))
        world_accel = self.rotation.apply(linear) + self.gravity
        if self.last_accel is not None:
            self.velocity += .5*IMU_DT*(world_accel + self.last_accel)
        self.last_accel = world_accel
        self.last_gyro = gyro

    def _measure_wheel_rate(self, encoder_degrees):
        self.encoders.append(np.deg2rad(encoder_degrees))
        span = len(self.encoders) - 1
        return (self.encoders[-1] - self.encoders[0])/(WRITE_DT*span) if span else np.zeros(2)

    def command(self, encoder_degrees, voltage, command_history, tick):
        wheel_rate = self._measure_wheel_rate(encoder_degrees)
        arm = self.rotation.apply(self.arm)
        spin = self.rotation.apply(self.last_gyro + self.wheel_to_spin @ wheel_rate)
        angular_velocity = np.cross(self.rotation.apply(self.last_gyro), arm)
        self.velocity = self.alpha*self.velocity + (1.-self.alpha)*(
            self.radius*np.cross(spin, UP) + angular_velocity)
        ball_velocity = self.velocity - angular_velocity
        if self.last_ball_velocity is not None:
            self.position += .5*WRITE_DT*(ball_velocity + self.last_ball_velocity)
        self.last_ball_velocity = ball_velocity

        n, s = self.nv, self.sphere_rate
        self.state[:3] = arm - self.reference_arm + self.position
        self.state[3:6] = (self.orientation.inv()*self.rotation).as_rotvec()
        self.state[s:s+3] = self.position
        self.state[n:n+3] = self.velocity
        self.state[n+3:n+6] = self.last_gyro
        self.state[self.wheel_rates] = wheel_rate
        self.state[n+s:n+s+3] = ball_velocity
        self.state[n+s+3:n+s+6] = spin
        self.state[2*n:2*n+2] = voltage
        self.state[2*n+2:] = command_history[(tick + np.arange(-self.delay, 0)) % len(command_history)].ravel()
        self.state[[5, n+5]] *= self.yaw_gain
        if self.residual_gain is not None:
            self.state[:3] += (self.position_gain-1.)*self.position
            self.state[s:s+3] = self.position_gain*self.position
            self.state[n:n+3] *= self.velocity_gain
            self.state[n+s:n+s+3] *= self.velocity_gain
            roll, pitch = self.last_tilt
            features = np.r_[10.*roll, 10.*(pitch-self.reference_pitch), self.last_gyro, self.heading]
            return -(self.gain @ self.state) + self.residual_gain @ features
        return -(self.gain @ self.state)


class RollRecovery(StationaryFeedback):
    """Turn a tilted release into pitch motion, then restore balance and heading."""

    def __init__(self, trial, checkpoint):
        recovery = checkpoint["recovery"]
        calibration = dict(checkpoint)
        calibration.pop("recovery")
        calibration["yaw_gain"] = 1.
        self.capture = checkpoint["roll_recovery"]
        calibration["velocity_filter_s"] = self.capture["velocity_filter_s"]
        super().__init__(trial, calibration)
        self.correction = np.asarray(recovery["duty_gain"])
        self.pitch_target = attitude(np, checkpoint["equilibrium_qpos"])[1]
        self.release_roll = None
        self.turning = False
        self.reference_heading = 0.

    def command(self, encoder_degrees, voltage, command_history, tick):
        roll, pitch = self.last_tilt
        if self.release_roll is None:
            self.release_roll = roll
            self.turning = abs(roll) > np.deg2rad(1.75)
        direction = np.sign(self.release_roll)
        self.turning = (self.turning and tick*SHIELD_DT < self.capture["turn_limit_s"] and
                        roll*direction > np.deg2rad(self.capture["turn_exit_roll_deg"]))

        upright = abs(roll) < np.deg2rad(1.2) and abs(pitch-self.pitch_target) < np.deg2rad(5.)
        if abs(self.release_roll) > np.deg2rad(1.75) and (self.turning or not upright):
            self.reference_heading += .55*(self.heading-self.reference_heading)
        else:
            self.reference_heading -= np.clip(self.reference_heading, -.40*WRITE_DT, .40*WRITE_DT)

        super().command(encoder_degrees, voltage, command_history, tick)
        frame = Rotation.from_euler("z", -self.reference_heading)
        orientation = frame*self.rotation
        position = self.capture["position_gain"]*frame.apply(self.position)
        velocity_gain = self.capture["velocity_gain"]
        n, s = self.nv, self.sphere_rate
        state = self.state
        state[:3] = orientation.apply(self.arm)-self.reference_arm+position
        state[3:6] = (self.orientation.inv()*orientation).as_rotvec()
        state[4] *= self.capture["pitch_gain"]
        state[5] *= self.capture["yaw_gain"]
        state[s:s+3] = position
        state[n:n+3] = velocity_gain*frame.apply(self.velocity)
        state[n+4] *= self.capture["pitch_rate_gain"]
        state[n+5] *= self.capture["yaw_rate_gain"]
        state[n+s:n+s+3] = velocity_gain*frame.apply(self.last_ball_velocity)
        state[n+s+3:n+s+6] = frame.apply(state[n+s+3:n+s+6])

        features = np.r_[10.*roll, 10.*(pitch-self.pitch_target), self.last_gyro,
                         self.heading-self.reference_heading]
        balance = -(self.gain @ state) + self.correction @ features
        if self.turning:
            return (self.capture["turn_common_mix"]*np.mean(balance) +
                    self.capture["turn_duty"]*direction*np.array((-1., 1.)))
        return balance


def replay(checkpoint, duration, *, dt=.001, motor_off=False, tilt=(0., 0.), bias=(0., 0., 0.),
           push=(0., 0., 0., 0.), inward_roll_rate=0., yaw_rate=0., trace=None,
           push_target="chassis", push_start_s=PUSH_START_S, push_duration_s=PUSH_DURATION_S,
           additional_pushes=(), controller_factory=None, quiet_yaw_rate_deg_s=math.inf,
           imu_noise=(0., 0., 0.), noise_seed=0):
    """Replay the fixed calibration. Simulator truth is used to measure the result."""
    ball = Ball(**checkpoint["ball"])
    trial = (MovingRelease(ball, inward_roll_rate, yaw_rate, dt=dt)
             if inward_roll_rate or yaw_rate else Trial(ball, dt))
    data, model, drive = trial.data, trial.model, trial.drive
    trial.reset(roll_deg=tilt[0], pitch_deg=tilt[1])
    controller_type = RollRecovery if "roll_recovery" in checkpoint else StationaryFeedback
    controller = None if motor_off else (controller_factory or controller_type)(trial, checkpoint)
    push_body = {"chassis": trial.chassis, "sphere": trial.sphere}[push_target]
    quiet_yaw_rate = math.radians(quiet_yaw_rate_deg_s)
    if checkpoint["duty_cap"] != drive.duty_limit:
        raise ValueError("checkpoint duty cap differs from the stock replay model")
    bias = np.asarray(bias)
    if not all(math.isfinite(value) and value >= 0. for value in imu_noise):
        raise ValueError("IMU noise standard deviations must be finite and nonnegative")
    tilt_sd, gyro_sd, accel_sd = imu_noise
    imu_rng = np.random.default_rng(noise_seed) if any(imu_noise) else None
    pulses = ((push_start_s, push_duration_s, push), *additional_pushes)
    wrenches = [
        (start, width, np.array((fx, fy, 0., tx, ty, 0.)))
        for start, width, (fx, fy, tx, ty) in pulses
    ]
    start = data.qpos[trial.ball_qpos:trial.ball_qpos+2].copy()
    target_tilt = np.asarray(attitude(np, checkpoint["equilibrium_qpos"]))
    sphere_rate = int(model.joint("sphere_free").dofadr[0])
    force = np.zeros(6)
    normal_loads = np.zeros(len(SUPPORTS)) if trace is not None else None
    count = 0
    drift = peak_tilt = peak_yaw = quiet = peak_duty = heading = 0.
    reason = "window_complete"
    for tick in range(round(duration / SHIELD_DT)):
        applied = data.xfrc_applied[push_body]
        applied[:] = 0.
        for pulse_start, width, wrench in wrenches:
            phase = (tick*SHIELD_DT-pulse_start)/width
            if 0. < phase < 1.:
                applied += wrench*np.sin(np.pi*phase)**2
        if controller is not None and tick % IMU_TICKS == 0:
            measured_tilt, gyro, accel = simulated_imu(data, bias)
            if imu_rng is not None:
                noise = imu_rng.standard_normal(8)
                measured_tilt = measured_tilt+math.radians(tilt_sd)*noise[:2]
                gyro = gyro+gyro_sd*noise[2:5]
                accel = accel+accel_sd*noise[5:]
            controller.sample(measured_tilt, gyro, accel)
        if tick % TICKS_PER_WRITE == 0:
            angles = data.qpos[trial.wheel_angles]
            request = np.zeros(2) if controller is None else controller.command(
                np.rint(np.rad2deg(angles)), drive.voltage, drive.commands, drive.tick_ms)
            drive.command(request, angles)
        data.ctrl[:] = drive.advance(data.qvel[trial.wheel_rates])
        peak_duty = max(peak_duty, float(np.max(np.abs(drive.duty))))
        mujoco.mj_step(model, data, trial.physics_per_tick)
        mujoco.mj_forward(model, data)
        mask = support_signature(trial, force, normal_loads=normal_loads)
        supported = mask >= 0 and mask & 3 == 3
        if trace is not None and (tick % TICKS_PER_WRITE == 0 or not supported):
            trace.write(json.dumps({"time_s": (tick+1)*SHIELD_DT, "qpos": data.qpos.tolist(),
                                    "duty": drive.duty.tolist(), "support": mask,
                                    "normal_load_n": dict(zip(SUPPORTS, normal_loads.tolist(), strict=True)),
                                    "body_gyro_rad_s": data.qvel[3:6].tolist(),
                                    "wheel_torque_nm": drive.torque.tolist()}) + "\n")
        if not supported:
            reason = "chassis_contact" if mask < 0 else "driven_tire_liftoff"
            break
        count += 1
        heading = math.degrees(math.atan2(data.xmat[trial.chassis, 3], data.xmat[trial.chassis, 0]))
        lean = math.degrees(np.linalg.norm(np.asarray(attitude(np, data.qpos))-target_tilt))
        speed = float(np.linalg.norm(data.qvel[sphere_rate:sphere_rate+2]))
        drift = max(drift, float(np.linalg.norm(data.qpos[trial.ball_qpos:trial.ball_qpos+2]-start)))
        peak_tilt = max(peak_tilt, lean)
        peak_yaw = max(peak_yaw, abs(heading))
        calm = speed < .010 and abs(heading) < 5. and lean < .6 and abs(data.qvel[5]) < quiet_yaw_rate
        quiet = quiet+SHIELD_DT if calm else 0.
    if motor_off:
        controller_name = "off"
    elif "roll_recovery" in checkpoint:
        controller_name = "learned_roll_recovery"
    elif "recovery" in checkpoint:
        controller_name = "learned_recovery"
    else:
        controller_name = "complementary_imu_encoder"
    return {
        "mujoco": mujoco.__version__,
        "ball": asdict(trial.ball),
        "physics_step_s": dt,
        "controller": controller_name,
        "duration_s": duration,
        "start_tilt_deg": tilt,
        "initial_inward_roll_rate_deg_s": inward_roll_rate,
        "initial_yaw_rate_deg_s": yaw_rate,
        "accelerometer_bias_mps2": np.asarray(bias).tolist(),
        "imu_noise": {"tilt_sd_deg": tilt_sd, "gyro_sd_rad_s": gyro_sd,
                      "accel_sd_mps2": accel_sd, "seed": noise_seed},
        "push_force_xy_n": push[:2],
        "push_torque_xy_nm": push[2:],
        "push_target": push_target,
        "push_start_s": push_start_s,
        "push_duration_s": push_duration_s,
        "additional_pushes": [
            {"start_s": pulse_start, "duration_s": width, "force_xy_n": force[:2], "torque_xy_nm": force[2:]}
            for pulse_start, width, force in pulses[1:]
        ],
        "hold_s": count*SHIELD_DT,
        "reason": reason,
        "max_drift_m": drift,
        "peak_tilt_departure_deg": peak_tilt,
        "peak_abs_heading_deg": peak_yaw,
        "final_heading_deg": heading,
        "terminal_quiet_s": quiet,
        "max_applied_duty": peak_duty,
    }


def main():
    profiles = {"standard": CHECKPOINT, "refined": REFINED_CHECKPOINT, "large": LARGE_CHECKPOINT}
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out", type=Path, required=True)
    parser.add_argument("--seconds", type=float, default=60.)
    parser.add_argument("--dt", type=float, choices=(.001, .0005, .00025), default=.001)
    parser.add_argument("--profile", choices=profiles, default="standard",
                        help="select the standard, refined, or 600 mm MuJoCo calibration")
    controllers = parser.add_mutually_exclusive_group()
    controllers.add_argument("--motor-off", action="store_true")
    controllers.add_argument("--recovery", action="store_true", help="use the learned small-push correction")
    controllers.add_argument("--roll-recovery", action="store_true",
                             help="use the learned turning recovery from a tilted release")
    parser.add_argument("--trace", action="store_true")
    parser.add_argument("--tilt", type=float, nargs=2, default=(0., 0.), metavar=("ROLL", "PITCH"))
    parser.add_argument("--inward-rate", type=float, default=0., help="initial roll rate toward level, in degrees per second")
    parser.add_argument("--yaw-rate", type=float, default=0., help="initial yaw rate, in degrees per second")
    parser.add_argument("--accel-bias", type=float, nargs=3, default=(0., 0., 0.), metavar=("X", "Y", "Z"))
    parser.add_argument("--push", type=float, nargs=4, default=(0., 0., 0., 0.),
                        metavar=("FORCE_X", "FORCE_Y", "TORQUE_X", "TORQUE_Y"))
    args = parser.parse_args()
    if not all(math.isfinite(x) for x in (args.seconds, *args.tilt, *args.accel_bias, *args.push)) or args.seconds < SHIELD_DT:
        parser.error("use finite inputs and a duration of at least one physics tick")
    if not all(map(math.isfinite, (args.inward_rate, args.yaw_rate))) or args.inward_rate < 0.:
        parser.error("use finite initial rates and a nonnegative inward roll rate")
    if args.roll_recovery and args.profile == "standard":
        parser.error("--roll-recovery requires --profile refined or --profile large")
    args.out.mkdir(parents=True, exist_ok=False)
    checkpoint = json.loads(profiles[args.profile].read_text())
    if args.roll_recovery:
        checkpoint["roll_recovery"] = json.loads(ROLL_CHECKPOINT.read_text())["capture"]
    elif not args.recovery:
        checkpoint.pop("recovery", None)
    elif args.profile == "standard":
        checkpoint["recovery"] = json.loads(RECOVERY_CHECKPOINT.read_text())
    with (args.out/"trace.jsonl").open("w") if args.trace else nullcontext() as trace:
        result = replay(checkpoint, args.seconds, dt=args.dt, motor_off=args.motor_off, tilt=args.tilt,
                        bias=args.accel_bias, push=args.push, inward_roll_rate=args.inward_rate,
                        yaw_rate=args.yaw_rate, trace=trace)
    write_report(args.out/"replay.json", result)
    print(json.dumps(result, indent=2))


if __name__ == "__main__":
    main()
