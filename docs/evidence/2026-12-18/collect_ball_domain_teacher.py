"""Collect commanded motor duty from native stop feedback across materials."""

import argparse
from concurrent.futures import ProcessPoolExecutor, as_completed
import json
from pathlib import Path
import numpy as np
from replay_trained_ball_stop import CHECKPOINT_PATH, run
from sim.mujoco import ball_course as course
from sim.mujoco.ball_balance import Ball
from sim.mujoco.ball_controls import imu_attitude_at_rest
from sim.mujoco.ball_learning import _anchor_observation, observation


class Stationary:
    pause_windows = ()
    turn_count = 0
    turn_deg = 0.0
    brake_s = 0.0
    stop_s = 0.0
    path_m = 0.0

    def reference(self, elapsed):
        return 0.0, 0.0


def collect(task):
    split, case, angle, duration, tire_segments = task
    data = []
    source = course.replay
    weights = json.loads(CHECKPOINT_PATH.read_text())
    config = dict(
        weights["configuration"],
        early_filter=weights["early_filter"],
        fast=weights["fast_profiles"]["fast-roll-yaw"],
        tuned=next(
            p for p in weights["tuned_candidates"] if p["name"] == "combined-center"
        ),
    )
    positions = np.array([0.14, -0.095])
    if angle > 0:
        positions = -positions
    pushes = [(1.0, 0.13, *positions)]
    if duration >= 8.0:
        pushes.append((duration * 0.60, 0.15, *(-0.75 * positions)))

    def trace_teacher(route, checkpoint, **kwargs):
        base = course.CourseFeedback
        checkpoint = dict(checkpoint, tire_segments=tire_segments)

        class MeasuredCommands(base):
            def command_on_course(self, encoder, drive, elapsed):
                if not hasattr(self, "student_origin"):
                    self.student_origin = np.asarray(encoder).copy()
                    self.student_last_encoder = self.student_origin.copy()
                    self.student_pitch = float(imu_attitude_at_rest(self.trial)[1])
                    self.student_heading = self.student_previous_rate = 0.0
                state = self.trial.data
                features, next_encoder = observation(
                    np,
                    state.qpos,
                    state.qvel,
                    self.trial.wheel_angles,
                    self.student_last_encoder,
                    self.student_pitch,
                )
                features, self.student_heading, self.student_previous_rate = (
                    _anchor_observation(
                        np,
                        features,
                        state.qpos,
                        state.qvel,
                        next_encoder,
                        self.student_origin,
                        self.student_heading,
                        self.student_previous_rate,
                    )
                )
                self.student_last_encoder = next_encoder
                command = super().command_on_course(encoder, drive, elapsed)
                bounded = np.clip(command, -drive.duty_limit, drive.duty_limit)
                data.append(
                    (
                        features.copy(),
                        np.array((bounded.mean(), 0.5 * (bounded[1] - bounded[0]))),
                    )
                )
                return command

        course.CourseFeedback = MeasuredCommands
        try:
            return source(
                route,
                checkpoint,
                **kwargs,
                tilt=(angle, 0.0),
                sphere_pushes=pushes,
            )
        finally:
            course.CourseFeedback = base

    course.replay = trace_teacher
    try:
        report = run(
            weights["lateral_velocity"],
            weights["lateral_velocity_gain"],
            90.0,
            0.001,
            case["noise_seed"],
            True,
            "fast-roll-yaw",
            config,
            0,
            route=Stationary(),
            hold_seconds=duration,
            ball_properties=case["ball"],
            motor_scale=1.0,
            yaw_peak_guard=True,
            learned_wheel_rate=True,
            wheel_rate_common_fraction=0.25,
            encoder_recentering=True,
        )
    finally:
        course.replay = source
    f, u = zip(*data, strict=True)
    return (
        dict(
            case=case["case"],
            split=split,
            angle=angle,
            sphere_pushes=pushes,
            report=report,
        ),
        np.asarray(f),
        np.asarray(u),
    )


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--domain", type=Path, required=True)
    parser.add_argument("--out", type=Path, required=True)
    parser.add_argument("--workers", type=int, default=10)
    parser.add_argument("--hold-seconds", type=float, default=3.0)
    parser.add_argument("--tire-segments", type=int, default=Ball.tire_segments)
    args = parser.parse_args()
    if args.workers < 1:
        parser.error("Use at least one worker.")
    if not np.isfinite(args.hold_seconds) or args.hold_seconds <= 0.0:
        parser.error("Use a finite positive hold duration.")
    if args.tire_segments < Ball.tire_segments:
        parser.error(f"Use at least {Ball.tire_segments} tyre collision segments.")
    args.out.mkdir(parents=True)
    samples = json.loads(args.domain.read_text())
    jobs = [
        (split, c, angle, args.hold_seconds, args.tire_segments)
        for split in ("training", "holdout")
        for c in samples[split]
        for angle in (0.0, -0.55, 0.55)
    ]
    rows = []
    with ProcessPoolExecutor(max_workers=args.workers) as pool:
        for fut in as_completed([pool.submit(collect, job) for job in jobs]):
            row, features, targets = fut.result()
            rows.append((row, features, targets))
            print(
                row["split"],
                row["case"],
                row["angle"],
                row["report"]["reason"],
                flush=True,
            )
    for split in ("training", "holdout"):
        group = sorted(
            ((r, x, y) for r, x, y in rows if r["split"] == split),
            key=lambda row: (row[0]["case"], row[0]["angle"]),
        )
        np.savez_compressed(
            args.out / f"{split}-stock-feedback.npz",
            features=np.concatenate([x for r, x, y in group]),
            targets=np.concatenate([y for r, x, y in group]),
            episode_lengths=np.asarray([len(x) for r, x, y in group], dtype=np.int32),
        )
    (args.out / "teacher-collection.json").write_text(
        json.dumps([r for r, x, y in rows], indent=2) + chr(10)
    )
