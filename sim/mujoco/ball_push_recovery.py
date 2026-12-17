"""Replay balance recovery after lateral pushes on the 600 mm ball."""

import argparse
from contextlib import nullcontext
import json
import math
from pathlib import Path

import numpy as np

from sim.mujoco.ball_balance import SHIELD_DT, WRITE_DT
from sim.mujoco.ball_course import COURSE_CHECKPOINT, CourseFeedback
from sim.mujoco.ball_learning import write_report
from sim.mujoco.ball_stationary import LARGE_CHECKPOINT, ROLL_CHECKPOINT, RollRecovery, replay


RETURN_WINDOW_S = 4.
RETURN_SPEED_MPS = .012


class PushRecovery:
    """Turn into a sideways lean and drive the sphere toward its original position."""

    def __init__(self, trial, checkpoint, *, repeat=True):
        self.capture = RollRecovery(trial, checkpoint)
        self.capture.capture = dict(self.capture.capture)
        self.first_turn_limit = self.capture.capture["turn_limit_s"]
        self.stop = CourseFeedback(trial, json.loads(COURSE_CHECKPOINT.read_text()), course=None)
        self.repeat = repeat
        self.start_s = None
        self.handoff_s = None
        self.starts = []
        self.handoffs = []
        self.initial_anchor = None
        self.handoff_anchor = None
        self.handoff_heading = 0.
        self.heading_trim = 0.
        self.return_enabled = False
        self.return_blend = 0.

    def sample(self, tilt, gyro, accel):
        self.capture.sample(tilt, gyro, accel)
        self.stop.sample(tilt, gyro, accel)

    def command(self, encoder, voltage, command_history, tick):
        elapsed = tick*SHIELD_DT
        roll, pitch = self.capture.last_tilt
        gx, gy, gz = self.capture.last_gyro
        roll_rate = gx - (gy*np.sin(roll)+gz*np.cos(roll))*np.tan(pitch)
        # Rearm after the return motion so its own lean cannot trigger a new turn.
        can_repeat = (self.repeat and self.handoff_s is not None and
                      elapsed-self.handoff_s > RETURN_WINDOW_S+.5)
        if self.start_s is None or can_repeat:
            min_roll, trigger = (.40, .9) if can_repeat else (.52, 1.2)
            if (abs(roll) >= np.deg2rad(min_roll) and roll*roll_rate > 0. and
                    abs(roll+.18*roll_rate) >= np.deg2rad(trigger)):
                self._start_turn(elapsed, roll, .55 if can_repeat else self.first_turn_limit)

        speed = blend = 0.
        if self.handoff_s is not None:
            speed, blend = self._update_stop_reference(elapsed)
        stop = self.stop.command_stopped(encoder, voltage, command_history, tick,
                                         return_speed=speed, tracking_blend=blend)
        if self.initial_anchor is None:
            self.initial_anchor = self.stop.stop_anchor.copy()

        catch = self.capture.command(encoder, voltage, command_history, tick)
        if self.start_s is None:
            return catch
        if (self.handoff_s is None and not self.capture.turning and elapsed-self.start_s >= .60 and
                abs(roll) < np.deg2rad(1.) and abs(pitch-self.capture.pitch_target) < np.deg2rad(2.6) and
                np.linalg.norm(self.capture.last_gyro) < .42 and np.linalg.norm(self.stop.velocity) < .045):
            self.handoff_s = elapsed
            self.handoffs.append(elapsed)
            self.handoff_heading = self.stop.heading
            self.handoff_anchor = self.stop.position.copy()
            self.return_enabled = False
            self.return_blend = 0.
        if self.handoff_s is None:
            return catch
        blend = np.clip((elapsed-self.handoff_s)/.75, 0., 1.)
        return (1.-blend)*catch+blend*stop

    def _start_turn(self, elapsed, roll, turn_limit):
        self.start_s = elapsed
        self.starts.append(elapsed)
        self.handoff_s = None
        self.capture.release_roll = np.copysign(max(abs(roll), np.deg2rad(1.76)), roll)
        self.capture.turning = True
        self.capture.capture["turn_limit_s"] = elapsed+turn_limit

    def _update_stop_reference(self, elapsed):
        age = elapsed-self.handoff_s
        error = self.initial_anchor-self.stop.position
        along = np.dot(error[:2], (np.cos(self.stop.heading), np.sin(self.stop.heading)))
        # The recovery heading already points back toward the anchor in this case.
        if self.repeat and age < 1.6 and abs(error[1]) >= .025 and along > .006:
            self.return_enabled = True
        dwell = RETURN_WINDOW_S if self.return_enabled else 0.
        heading_age = max(0., age-dwell)
        if (heading_age > 1. and abs(self.stop.last_tilt[0]) < np.deg2rad(1.) and
                np.linalg.norm(self.stop.last_gyro) < .35):
            self.heading_trim = np.clip(self.heading_trim-.20*WRITE_DT*self.stop.heading, -.145, .145)
        self.stop.path_heading = self.handoff_heading*np.exp(-heading_age/3.)+self.heading_trim
        self.stop.stop_anchor = self.initial_anchor+(self.handoff_anchor-self.initial_anchor)*np.exp(-age/1.6)
        drive_window = np.clip((age-.9)/1.2, 0., 1.)*np.clip(dwell-age, 0., 1.)
        safe_to_roll = abs(self.stop.last_tilt[0]) < np.deg2rad(1.3) and abs(self.stop.last_gyro[0]) < .30
        target_blend = drive_window if safe_to_roll else 0.
        self.return_blend += np.clip(target_blend-self.return_blend, -.16, .045)
        speed = self.return_blend*RETURN_SPEED_MPS*np.clip((along-.003)/.028, 0., 1.)
        return speed, .80*self.return_blend


def replay_push(*, force_xy, duration, push_at, push_duration=.15, dt=.001, baseline=False,
                single_recovery=False, additional_pushes=(), ball_properties=None,
                accel_bias=(0., 0., 0.), trace=None, imu_noise=(0., 0., 0.), noise_seed=0):
    """Run the same freely rolling sphere and pulse sequence with either controller."""
    checkpoint = json.loads(LARGE_CHECKPOINT.read_text())
    checkpoint["ball"].update(ball_properties or {})
    checkpoint["roll_recovery"] = json.loads(ROLL_CHECKPOINT.read_text())["capture"]
    recovery = None

    def create(trial, policy):
        nonlocal recovery
        recovery = PushRecovery(trial, policy, repeat=not single_recovery)
        return recovery

    later_pushes = [(start, width, (*force, 0., 0.)) for start, width, force in additional_pushes]
    report = replay(checkpoint, duration, dt=dt, bias=accel_bias, push=(*force_xy, 0., 0.),
                    additional_pushes=later_pushes, trace=trace,
                    push_target="sphere", push_start_s=push_at, push_duration_s=push_duration,
                    controller_factory=None if baseline else create, quiet_yaw_rate_deg_s=4.,
                    imu_noise=imu_noise, noise_seed=noise_seed)
    if recovery is not None:
        report.update(controller="lateral_push_recovery",
                      recovery_start_s=recovery.starts[0] if recovery.starts else None,
                      stop_handoff_s=recovery.handoffs[0] if recovery.handoffs else None,
                      recovery_starts_s=recovery.starts, stop_handoffs_s=recovery.handoffs)
    return report


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--force", type=float, required=True, help="signed lateral force in newtons")
    parser.add_argument("--push-at", type=float, default=3., help="push start in seconds")
    parser.add_argument("--push-duration", type=float, default=.15, help="pulse duration in seconds")
    parser.add_argument("--push-again", type=float, nargs=4, action="append", default=[],
                        metavar=("START", "DURATION", "FX", "FY"),
                        help="additional pulse time, duration and horizontal force in newtons")
    parser.add_argument("--seconds", type=float, default=32.)
    parser.add_argument("--dt", type=float, choices=(.001, .0005, .00025), default=.001)
    parser.add_argument("--imu-noise", type=float, nargs=3, default=(0., 0., 0.),
                        metavar=("TILT_SD_DEG", "GYRO_SD_RAD_S", "ACCEL_SD_MPS2"),
                        help="independent Gaussian noise per simulated IMU sample")
    parser.add_argument("--noise-seed", type=int, default=0)
    controllers = parser.add_mutually_exclusive_group()
    controllers.add_argument("--baseline", action="store_true", help="use the original roll controller")
    controllers.add_argument("--single-recovery", action="store_true",
                             help="use the previous one-push recovery controller")
    parser.add_argument("--trace", action="store_true")
    parser.add_argument("--out", type=Path, required=True)
    args = parser.parse_args()
    if not all(map(math.isfinite, (args.force, args.push_at, args.push_duration, args.seconds))):
        parser.error("use finite force and time values")
    if args.push_at < 0. or args.push_duration <= 0. or args.seconds < SHIELD_DT:
        parser.error("use a nonnegative push start and positive durations")
    if args.noise_seed < 0 or not all(math.isfinite(value) and value >= 0. for value in args.imu_noise):
        parser.error("use a nonnegative noise seed and finite nonnegative noise standard deviations")
    for start, duration, fx, fy in args.push_again:
        if not all(map(math.isfinite, (start, duration, fx, fy))) or start < 0. or duration <= 0.:
            parser.error("each additional pulse needs finite values, a nonnegative start and positive duration")

    args.out.mkdir(parents=True, exist_ok=False)
    with (args.out/"trace.jsonl").open("w") if args.trace else nullcontext() as trace:
        report = replay_push(force_xy=(0., args.force), duration=args.seconds, push_at=args.push_at,
                             push_duration=args.push_duration, dt=args.dt, baseline=args.baseline,
                             single_recovery=args.single_recovery, trace=trace,
                             imu_noise=args.imu_noise, noise_seed=args.noise_seed,
                             additional_pushes=[(start, width, (fx, fy)) for start, width, fx, fy in args.push_again])
    write_report(args.out/"replay.json", report)
    print(json.dumps(report, indent=2))


if __name__ == "__main__":
    main()
