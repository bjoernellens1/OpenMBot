"""Replay learned balance and pitch recovery from specified ball release states."""

import argparse
import json
from dataclasses import asdict
from math import isfinite
from pathlib import Path

import mujoco
import numpy as np

from sim.mujoco.ball_balance import Ball, SHIELD_DT, Trial, WRITE_DT
from sim.mujoco.ball_learning import FEATURE_NAMES, TICKS_PER_WRITE, native_replay, write_report
from sim.mujoco.ball_navigation import CHECKPOINT as NAVIGATION_CHECKPOINT


PITCH_CHECKPOINT = (Path(__file__).resolve().parents[2] /
                    "docs/evidence/2026-12-17/stock-ball-pitch-recovery.json")


class MovingRelease(Trial):
    """Match the robot and sphere velocities at a tilted simulation release."""

    def __init__(self, ball, inward_roll_rate, yaw_rate, *, dt=.001):
        self.inward_roll_rate = np.deg2rad(inward_roll_rate)
        self.yaw_rate = np.deg2rad(yaw_rate)
        super().__init__(ball, dt)

    def reset(self, *, roll_deg=0., pitch_deg=0.):
        super().reset(roll_deg=roll_deg, pitch_deg=pitch_deg)
        roll_rate = -np.sign(roll_deg) * self.inward_roll_rate
        if not (roll_rate or self.yaw_rate):
            return
        data, model = self.data, self.model
        robot_dof = int(model.joint("floating_base").dofadr[0])
        sphere_dof = int(model.joint("sphere_free").dofadr[0])
        robot_rotation = data.xmat[self.chassis].reshape(3, 3)
        sphere_rotation = data.xmat[self.sphere].reshape(3, 3)
        omega = robot_rotation[:, 0]*roll_rate + np.array((0., 0., self.yaw_rate))
        sphere_omega = omega*np.array((1., 1., .25))
        sphere_velocity = self.ball.radius*np.cross(sphere_omega, (0., 0., 1.))
        robot_offset = data.xpos[self.chassis] - data.xpos[self.sphere]
        data.qvel[robot_dof:robot_dof+3] = sphere_velocity + np.cross(omega, robot_offset)
        data.qvel[robot_dof+3:robot_dof+6] = robot_rotation.T @ omega
        data.qvel[sphere_dof:sphere_dof+3] = sphere_velocity
        data.qvel[sphere_dof+3:sphere_dof+6] = sphere_rotation.T @ sphere_omega
        mujoco.mj_forward(model, data)


class PitchRecovery:
    """Recover negative pitch, then damp the remaining coupled pitch and roll."""

    def __init__(self, checkpoint):
        self.knots = np.asarray(checkpoint["pulse_knot_s"])
        self.pulse = np.asarray(checkpoint["common_differential_pulse"])
        self.gains = np.asarray(checkpoint["common_differential_feedback"])
        settling = checkpoint.get("common_differential_settling")
        self.settling_gains = None if settling is None else np.asarray(settling)
        self.active = False
        self.settling_started_s = None

    def __call__(self, features, tick):
        pitch_error = features[2]
        if tick == 0:
            self.active = pitch_error < -.60
            self.settling_started_s = None
        if not self.active:
            return np.zeros(2)
        time_s = tick*SHIELD_DT
        sample_time = (tick // TICKS_PER_WRITE)*WRITE_DT
        pulse = np.array([np.interp(sample_time, self.knots, channel, right=0.)
                          for channel in self.pulse.T])
        gate = np.clip((abs(pitch_error)-.18)/.48, 0., 1.)
        correction_features = np.array((-pitch_error, features[4], features[6]))
        fade = np.clip((2.8-time_s)/.40, 0., 1.)
        correction = fade*(pulse + gate*(self.gains @ correction_features))
        if self.settling_gains is None:
            return correction
        if self.settling_started_s is None and abs(pitch_error) < .43:
            self.settling_started_s = time_s
        if self.settling_started_s is not None:
            age = time_s - self.settling_started_s
            blend = np.clip(age/.20, 0., 1.) * np.clip((3.-age)/.45, 0., 1.)
            settling_features = np.r_[features[[2, 4, 6, 1, 5, 3, 7]], features[1]*pitch_error]
            correction += blend*(self.settling_gains @ settling_features[:self.settling_gains.shape[1]])
        return correction


def replay_capture(*, angle, duration, controller, inward_roll_rate=0., yaw_rate=0., trace=None):
    navigation = json.loads(NAVIGATION_CHECKPOINT.read_text())
    balance = navigation["balance"]
    weights = np.asarray(balance["weights"])
    if balance["features"] != list(FEATURE_NAMES) or weights.shape != (2, len(FEATURE_NAMES)):
        raise ValueError("checkpoint uses a different balance policy")
    trial = MovingRelease(Ball(**navigation["ball"]), inward_roll_rate, yaw_rate)
    if navigation["duty_cap"] != trial.plant.duty_limit:
        raise ValueError("checkpoint duty cap does not match the stock replay model")
    offset = None
    if controller == "off":
        weights = np.zeros_like(weights)
    elif controller == "pitch":
        offset = PitchRecovery(json.loads(PITCH_CHECKPOINT.read_text()))
    elif controller != "balance":
        raise ValueError(f"unknown capture controller {controller!r}")
    result = native_replay(trial, weights, angle, duration, feedback_offset=offset, trace=trace)
    return {"mujoco": mujoco.__version__, "ball": asdict(trial.ball), "duty_cap": trial.drive.duty_limit,
            "controller": controller, "duration_s": duration, "inward_roll_rate_deg_s": inward_roll_rate,
            "initial_yaw_rate_deg_s": yaw_rate, **result}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--controller", choices=("balance", "pitch", "off"), default="balance")
    parser.add_argument("--roll", type=float, default=0., help="initial roll in degrees")
    parser.add_argument("--pitch", type=float, default=0., help="initial pitch offset in degrees")
    parser.add_argument("--inward-rate", type=float, default=0., help="initial roll rate toward level, in degrees per second")
    parser.add_argument("--yaw-rate", type=float, default=0., help="initial yaw rate in degrees per second")
    parser.add_argument("--seconds", type=float, default=30.)
    parser.add_argument("--trace", action="store_true", help="record poses, duties and support at 50 Hz")
    parser.add_argument("--out", type=Path, required=True)
    args = parser.parse_args()
    if not all(map(isfinite, (args.roll, args.pitch, args.inward_rate, args.yaw_rate, args.seconds))):
        parser.error("release settings must be finite")
    if args.seconds <= 0. or args.inward_rate < 0.:
        parser.error("use positive replay seconds and a nonnegative inward roll rate")
    options = dict(angle=(args.roll, args.pitch), duration=args.seconds, controller=args.controller,
                   inward_roll_rate=args.inward_rate, yaw_rate=args.yaw_rate)
    args.out.mkdir(parents=True, exist_ok=False)
    if args.trace:
        with (args.out/"trace.jsonl").open("w") as trace:
            result = replay_capture(trace=trace, **options)
    else:
        result = replay_capture(**options)
    write_report(args.out/"replay.json", result)
    print(json.dumps(result))


if __name__ == "__main__":
    main()
