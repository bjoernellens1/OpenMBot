"""Replay balance recovery after a lateral push on the 600 mm ball."""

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


class PushRecovery:
    """Use a short recovery turn, then return to the original stopped pose."""

    def __init__(self, trial, checkpoint):
        self.capture = RollRecovery(trial, checkpoint)
        self.capture.capture = dict(self.capture.capture)
        self.stop = CourseFeedback(trial, json.loads(COURSE_CHECKPOINT.read_text()), course=None)
        self.start_s = None
        self.handoff_s = None
        self.initial_anchor = None
        self.handoff_anchor = None
        self.handoff_heading = 0.
        self.heading_trim = 0.

    def sample(self, tilt, gyro, accel):
        self.capture.sample(tilt, gyro, accel)
        self.stop.sample(tilt, gyro, accel)

    def command(self, encoder, voltage, command_history, tick):
        elapsed = tick*SHIELD_DT
        if self.handoff_s is not None:
            self._update_stop_reference(elapsed)
        stop = self.stop.command_stopped(encoder, voltage, command_history, tick)
        if self.initial_anchor is None:
            self.initial_anchor = self.stop.stop_anchor.copy()

        roll, pitch = self.capture.last_tilt
        gx, gy, gz = self.capture.last_gyro
        roll_rate = gx - (gy*np.sin(roll)+gz*np.cos(roll))*np.tan(pitch)
        if self.start_s is None and (abs(roll) >= np.deg2rad(.52) and roll*roll_rate > 0. and
                                     abs(roll+.18*roll_rate) >= np.deg2rad(1.2)):
            self.start_s = elapsed
            self.capture.release_roll = np.copysign(max(abs(roll), np.deg2rad(1.76)), roll)
            self.capture.turning = True
            self.capture.capture["turn_limit_s"] += elapsed

        catch = self.capture.command(encoder, voltage, command_history, tick)
        if self.start_s is None:
            return catch
        if (self.handoff_s is None and not self.capture.turning and elapsed-self.start_s >= .60 and
                abs(roll) < np.deg2rad(1.) and abs(pitch-self.capture.pitch_target) < np.deg2rad(2.6) and
                np.linalg.norm(self.capture.last_gyro) < .42 and np.linalg.norm(self.stop.velocity) < .045):
            self.handoff_s = elapsed
            self.handoff_heading = self.stop.heading
            self.handoff_anchor = self.stop.position.copy()
        if self.handoff_s is None:
            return catch
        blend = np.clip((elapsed-self.handoff_s)/.75, 0., 1.)
        return (1.-blend)*catch+blend*stop

    def _update_stop_reference(self, elapsed):
        age = elapsed-self.handoff_s
        if (age > 1. and abs(self.stop.last_tilt[0]) < np.deg2rad(1.) and
                np.linalg.norm(self.stop.last_gyro) < .35):
            self.heading_trim = np.clip(self.heading_trim-.20*WRITE_DT*self.stop.heading, -.145, .145)
        self.stop.path_heading = self.handoff_heading*np.exp(-age/3.)+self.heading_trim
        self.stop.stop_anchor = self.initial_anchor+(self.handoff_anchor-self.initial_anchor)*np.exp(-age/1.6)


def replay_push(*, force_xy, duration, push_at, push_duration=.15, dt=.001, baseline=False,
                ball_properties=None, accel_bias=(0., 0., 0.), trace=None):
    """Run the same plant and lateral sphere push with either controller."""
    checkpoint = json.loads(LARGE_CHECKPOINT.read_text())
    checkpoint["ball"].update(ball_properties or {})
    checkpoint["roll_recovery"] = json.loads(ROLL_CHECKPOINT.read_text())["capture"]
    recovery = None

    def create(trial, policy):
        nonlocal recovery
        recovery = PushRecovery(trial, policy)
        return recovery

    report = replay(checkpoint, duration, dt=dt, bias=accel_bias, push=(*force_xy, 0., 0.), trace=trace,
                    push_target="sphere", push_start_s=push_at, push_duration_s=push_duration,
                    controller_factory=None if baseline else create, quiet_yaw_rate_deg_s=4.)
    if recovery is not None:
        report.update(controller="lateral_push_recovery", recovery_start_s=recovery.start_s,
                      stop_handoff_s=recovery.handoff_s)
    return report


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--force", type=float, required=True, help="signed lateral force in newtons")
    parser.add_argument("--push-at", type=float, default=3., help="push start in seconds")
    parser.add_argument("--push-duration", type=float, default=.15, help="pulse duration in seconds")
    parser.add_argument("--seconds", type=float, default=32.)
    parser.add_argument("--dt", type=float, choices=(.001, .0005, .00025), default=.001)
    parser.add_argument("--baseline", action="store_true", help="use the original roll controller")
    parser.add_argument("--trace", action="store_true")
    parser.add_argument("--out", type=Path, required=True)
    args = parser.parse_args()
    if not all(map(math.isfinite, (args.force, args.push_at, args.push_duration, args.seconds))):
        parser.error("use finite force and time values")
    if args.push_at < 0. or args.push_duration <= 0. or args.seconds < SHIELD_DT:
        parser.error("use a nonnegative push start and positive durations")

    args.out.mkdir(parents=True, exist_ok=False)
    with (args.out/"trace.jsonl").open("w") if args.trace else nullcontext() as trace:
        report = replay_push(force_xy=(0., args.force), duration=args.seconds, push_at=args.push_at,
                             push_duration=args.push_duration, dt=args.dt, baseline=args.baseline, trace=trace)
    write_report(args.out/"replay.json", report)
    print(json.dumps(report, indent=2))


if __name__ == "__main__":
    main()
