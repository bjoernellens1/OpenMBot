"""Screen turning recovery with simultaneous pitch authority on loaded oval balls."""

import argparse
from concurrent.futures import ProcessPoolExecutor
from dataclasses import replace
from itertools import product
import json
from pathlib import Path

import numpy as np

from sim.mujoco import ball_course
from sim.mujoco.ball_balance import SHIELD_DT, Trial
from sim.mujoco.ball_controls import loaded_equilibrium
from sim.mujoco.ball_learning import write_report
from sim.mujoco.ball_push_recovery import PushRecovery
from sim.mujoco.ball_stationary import LARGE_CHECKPOINT, ROLL_CHECKPOINT
from train_ball_yaw_forecast import Stationary


# Each turn keeps the same 23% cap for both motors. More common duty
# preserves some pitch authority during the sideways capture.
PROFILES = {
    "original": (None, None, None, False),
    "upright_handoff": (None, None, None, True),
    "turn_with_pitch": (0.17, 0.50, 0.55, True),
    "short_turn_with_pitch": (0.20, 0.35, 0.50, True),
    "slow_turn_with_pitch": (0.14, 0.62, 0.85, True),
    "pitch_reserve": (0.19, 0.50, 0.80, True),
}


class ReleaseRecovery(PushRecovery):
    def __init__(self, trial, checkpoint, *, upright_handoff):
        super().__init__(trial, checkpoint)
        self.upright_handoff = upright_handoff
        self.upright_since = None

    def command(self, encoder, voltage, command_history, tick):
        duty = super().command(encoder, voltage, command_history, tick)
        if not self.upright_handoff or self.start_s is not None:
            return duty
        elapsed = tick * SHIELD_DT
        roll, pitch = self.capture.last_tilt
        calm = (
            abs(roll) < np.deg2rad(0.65)
            and abs(pitch - self.capture.pitch_target) < np.deg2rad(2.1)
            and np.linalg.norm(self.capture.last_gyro) < 0.24
            and np.linalg.norm(self.stop.velocity) < 0.045
        )
        self.upright_since = (
            (elapsed if self.upright_since is None else self.upright_since)
            if calm
            else None
        )
        if self.upright_since is not None and elapsed - self.upright_since >= 0.45:
            self.start_s = elapsed
            self._handoff(elapsed)
        return duty


def run_trial(job):
    name, case, phase, speed, lean, duration, tread, trace_path = job
    physics = dict(case["ball"], axis_scale=case["axis_scale"])
    rng = np.random.default_rng(case["push_seed"])
    angle = rng.uniform(-np.pi, np.pi)
    pulse = (8.0, 0.15, 0.17 * np.cos(angle), 0.17 * np.sin(angle))
    course_checkpoint = json.loads(ball_course.COURSE_CHECKPOINT.read_bytes())
    course_checkpoint["tire_segments"] = tread
    controllers = []
    duty, turn_s, mix, handoff = PROFILES[name]

    class Controller:
        def __init__(self, trial, checkpoint, course):
            reference = Trial(
                replace(trial.ball, axis_scale=None), trial.model.opt.timestep
            )
            profile = json.loads(LARGE_CHECKPOINT.read_bytes())
            profile["equilibrium_qpos"] = loaded_equilibrium(reference)
            capture = json.loads(ROLL_CHECKPOINT.read_bytes())["capture"]
            if duty is not None:
                capture.update(turn_duty=duty, turn_limit_s=turn_s, turn_common_mix=mix)
            profile["roll_recovery"] = capture
            self.recovery = ReleaseRecovery(reference, profile, upright_handoff=handoff)
            self.sphere_rate = self.recovery.stop.sphere_rate
            self.path_position = np.zeros(3)
            self.path_heading = 0.0
            controllers.append(self.recovery)

        def sample(self, tilt, gyro, accel):
            self.recovery.sample(tilt, gyro, accel)

        def command_on_course(self, encoder, drive, elapsed):
            return self.recovery.command(
                encoder, drive.voltage, drive.commands, drive.tick_ms
            )

    kwargs = dict(
        dt=0.0005,
        ball_properties=physics,
        preload=True,
        ball_velocity_xy=speed,
        ball_phase_deg=phase,
        tilt=lean,
        stop_window_s=duration,
        sphere_pushes=(pulse,),
        imu_noise=(0.03, 0.003, 0.012),
        noise_seed=case["noise_seed"],
    )
    old = ball_course.CourseFeedback
    ball_course.CourseFeedback = Controller
    try:
        if trace_path is None:
            report = ball_course.replay(Stationary(), course_checkpoint, **kwargs)
        else:
            with trace_path.open("w") as trace:
                report = ball_course.replay(
                    Stationary(), course_checkpoint, trace=trace, **kwargs
                )
    finally:
        ball_course.CourseFeedback = old
    controller = controllers[0]
    return dict(
        name=name,
        case=case["case"],
        release_velocity_xy_mps=speed,
        recovery_starts_s=controller.starts,
        handoffs_s=controller.handoffs,
        **{
            k: report[k]
            for k in (
                "reason",
                "hold_s",
                "heading_deg",
                "stop_drift_m",
                "terminal_quiet_s",
                "max_applied_duty",
                "floor_slip_rms_mps",
            )
        },
    )


def rank(rows, duration):
    full = [row for row in rows if row["reason"] == "window_complete"]
    quiet = [
        row
        for row in full
        if row["terminal_quiet_s"] >= duration / 3.0 and row["stop_drift_m"] < 0.05
    ]
    return [
        len(quiet),
        len(full),
        float(np.median([r["hold_s"] for r in rows])),
        -float(np.median([abs(r["heading_deg"]) for r in rows])),
        -float(np.median([r["stop_drift_m"] for r in rows])),
    ]


def make_jobs(cases, profiles, duration, tread):
    for name, case in product(profiles, cases):
        for phase, speed, lean in zip(
            case["phase_deg"],
            case["ball_velocity_xy_mps"],
            case["lean_deg"],
            strict=True,
        ):
            yield name, case, phase, speed, lean, duration, tread, None


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--training", type=Path, required=True)
    parser.add_argument("--holdout", type=Path, required=True)
    parser.add_argument("--out", type=Path, required=True)
    parser.add_argument("--workers", type=int, default=10)
    args = parser.parse_args()
    args.out.mkdir(parents=True, exist_ok=False)
    training = json.loads(args.training.read_bytes())["cases"]
    heldout = json.loads(args.holdout.read_bytes())["cases"]
    # Training jobs use frozen independent noise and push directions.
    rng = np.random.default_rng(550723)
    for case in training:
        case["noise_seed"], case["push_seed"] = map(int, rng.integers(0, 2**31, 2))
    trace_dir = args.out / "holdout-traces"
    trace_dir.mkdir()
    with ProcessPoolExecutor(max_workers=args.workers) as pool:
        rows = list(pool.map(run_trial, make_jobs(training, PROFILES, 10.0, 192)))
        scores = {
            name: rank([r for r in rows if r["name"] == name], 10.0)
            for name in PROFILES
        }
        selected = max(scores, key=scores.get)
        print(json.dumps(dict(selected=selected, training_scores=scores)), flush=True)
        jobs = []
        contenders = tuple(dict.fromkeys(("original", selected)))
        for name, case, moving in product(contenders, heldout, (False, True)):
            speed = case["velocity_xy"] if moving else (0.0, 0.0)
            kind = "rolling" if moving else "rest"
            trace = trace_dir / f"{name}-{case['case']}-{kind}.jsonl"
            jobs.append(
                (name, case, case["phase_deg"], speed, (0.44, -0.33), 30.0, 768, trace)
            )
        held = list(pool.map(run_trial, jobs))
    summary = {
        name: rank([r for r in held if r["name"] == name], 30.0) for name in contenders
    }
    baseline_rolling = {
        row["case"]: row
        for row in held
        if row["name"] == "original" and any(row["release_velocity_xy_mps"])
    }
    matched = [
        row
        for row in held
        if row["name"] == selected
        and any(row["release_velocity_xy_mps"])
        and row["reason"] == "window_complete"
        and baseline_rolling[row["case"]]["reason"] == "window_complete"
    ]
    result = dict(
        training_rank=scores,
        selected=selected,
        baseline="original",
        heldout_summary=summary,
        native_training=rows,
        native_holdout=held,
    )
    if selected != "original" and matched:
        improved = max(
            matched,
            key=lambda row: (
                abs(baseline_rolling[row["case"]]["heading_deg"])
                - abs(row["heading_deg"])
            ),
        )
        result["capture_witness"] = improved["case"]
    write_report(args.out / "native.json", result)
    print(json.dumps(summary), flush=True)


if __name__ == "__main__":
    main()
