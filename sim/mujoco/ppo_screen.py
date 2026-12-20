"""Run the registered stock mBot2 CPU PPO screen and checkpoint replays."""
import argparse
from dataclasses import asdict
import gzip
import json
import multiprocessing
from pathlib import Path
from statistics import median

import gymnasium as gym
import mujoco
import numpy as np
from stable_baselines3 import PPO
from stable_baselines3.common.vec_env import SubprocVecEnv
import torch

from sim.mujoco.drive import MotorPlant
from sim.mujoco.flip_env import STEPS_PER_ACTION
from sim.mujoco.locomotion import (
    FEEDBACK, OBSERVATION_SIZE, FeedbackReplay, Locomotion, generate_capture_corpus,
)

WORKERS = 8
BATCH_STEPS = 2_000
SEEDS = (261, 262, 263)
EVALUATION_SEED = 72411
HORIZON = 300
CHECKPOINTS = (40_000, 80_000, 120_000, 150_000, 200_000)
PROFILES = {
    "modeled_full_duty": (MotorPlant(), "raw"),
    "measured_range_23_percent_duty": (MotorPlant(duty_limit=.23), "raw"),
    "bench_45rpm_25_percent_duty": (MotorPlant(), "velocity"),
}
# Fixed-size per-write rows, preserving every 1 kHz contact sample. Only the
# first "ticks" samples are valid, since a termination can cut a write short.
TRACE_DTYPE = np.dtype([
    ("episode", "<u4"), ("write", "<u2"), ("request", "<f4", (2,)),
    ("ticks", "u1"), ("contacts", "u1", (STEPS_PER_ACTION,)),
])


class TrainingEnv(gym.Env):
    def __init__(self, corpus, folder, worker):
        self.sim = Locomotion(horizon=HORIZON)
        self.corpus = corpus
        self.capture_probability = 1.
        self.action_space = gym.spaces.Box(-1., 1., shape=(2,), dtype=np.float32)
        self.observation_space = gym.spaces.Box(-np.inf, np.inf, shape=(OBSERVATION_SIZE,), dtype=np.float32)
        self.trace = gzip.open(folder / f"worker-{worker}-trace.bin.gz", "wb", compresslevel=1)
        self.summaries = (folder / f"worker-{worker}-episodes.jsonl").open("w", buffering=1)
        self.rows = np.zeros(512, dtype=TRACE_DTYPE)
        self.index = 0
        self.episode = -1
        self.done = True

    def _finish(self, reason):
        self.summaries.write(json.dumps({
            "episode": self.episode,
            "capture_index": self.capture_index,
            "capture_probability": self.capture_probability_at_reset,
            "writes": self.sim.writes,
            "return": self.episode_return,
            **self.sim.info(),
            "end_reason": reason,
        }) + "\n")
        self.done = True

    def reset(self, *, seed=None, options=None):
        super().reset(seed=seed)
        if not self.done:
            self._finish("curriculum_transition")
        self.episode += 1
        self.done = False
        self.episode_return = 0.
        self.capture_probability_at_reset = self.capture_probability
        capture = self.np_random.random() < self.capture_probability
        self.capture_index = int(self.np_random.integers(len(self.corpus))) if capture else None
        snapshot = self.corpus[self.capture_index] if capture else None
        return self.sim.reset(rng=self.np_random, snapshot=snapshot)

    def step(self, action):
        observation, reward, terminated, truncated, info = self.sim.step(action)
        self.rows[self.index] = (
            self.episode, self.sim.writes, self.sim.previous_action,
            self.sim.ticks_this_write, self.sim.contact_bits,
        )
        self.index += 1
        if self.index == len(self.rows):
            self.trace.write(self.rows.tobytes())
            self.index = 0
        self.episode_return += reward
        if terminated or truncated:
            self._finish(info["end_reason"])
        return observation, reward, terminated, truncated, info

    def close(self):
        if not self.done:
            self._finish("training_budget")
        self.trace.write(self.rows[:self.index].tobytes())
        self.trace.close()
        self.summaries.close()


def evaluate(chooser, folder, captures, profile):
    """Fixed ten upright / ten replay-capture trials with independent replay traces."""
    plant, mode = PROFILES[profile]
    env = Locomotion(plant, horizon=HORIZON, mode=mode)
    results = []
    folder.mkdir(parents=True, exist_ok=True)
    for start in ("upright", "capture"):
        for trial in range(10):
            snapshot = None if start == "upright" else captures[trial]
            rng = np.random.default_rng(EVALUATION_SEED + trial)
            observation, _ = env.reset(rng=rng, snapshot=snapshot)
            policy = chooser()
            path = folder / f"{start}-{trial:02d}.jsonl.gz"
            with gzip.open(path, "wt", compresslevel=1) as file:
                initial = env.snapshot()
                file.write(json.dumps({
                    "start": start, "trial": trial, "profile": profile,
                    "initial_physics": initial.physics.tolist(),
                    "initial_drive": {key: value.tolist() if isinstance(value, np.ndarray) else value
                                      for key, value in initial.drive.items()},
                }) + "\n")
                def trace(row):
                    file.write(json.dumps(row, separators=(",", ":")) + "\n")
                while True:
                    observation, _, terminated, truncated, info = env.step(
                        policy(env, observation), trace,
                    )
                    if terminated or truncated:
                        break
            results.append({"start": start, "trial": trial, **info})
    report = {
        "profile": profile, "plant": asdict(plant), "motor_mode": mode, "trials": results,
        "upright_5s": sum(r["start"] == "upright" and r["longest_support_s"] >= 5. for r in results),
    }
    for start in ("upright", "capture"):
        values = [r["longest_support_s"] for r in results if r["start"] == start]
        report[f"{start}_median_s"] = median(values)
        report[f"{start}_best_s"] = max(values)
    write_json(folder / "summary.json", report)
    return report


def save_corpus(path, captures):
    with gzip.open(path, "wt", compresslevel=1) as file:
        for index, capture in enumerate(captures):
            data = asdict(capture)
            data["index"] = index
            def encode(value):
                if isinstance(value, np.ndarray):
                    return value.tolist()
                raise TypeError(f"Cannot encode snapshot value: {type(value)}")
            file.write(json.dumps(data, default=encode, separators=(",", ":")) + "\n")


def write_json(path, value):
    path.write_text(json.dumps(value, indent=2) + "\n")


def replay_model(model, folder, captures, profile="modeled_full_duty"):
    return evaluate(
        lambda: lambda env, obs: model.predict(obs, deterministic=True)[0],
        folder, captures, profile,
    )


def train(seed, out, captures, checkpoints=CHECKPOINTS, *, resume=None):
    out.mkdir(parents=True, exist_ok=True)
    # A separate train-only trajectory ensemble per seed and a common held-out ensemble.
    env = Locomotion(horizon=HORIZON)
    corpus = [] if resume else generate_capture_corpus(env, seed=seed, count=64)
    if corpus:
        save_corpus(out / "train-captures.jsonl.gz", corpus)
    write_json(out / "trace-schema.json", {
        "dtype": TRACE_DTYPE.descr, "physics_dt_s": .001, "motor_dt_s": .02,
        "contact_bits": {"left_tire": 1, "right_tire": 2, "caster": 4, "chassis": 8},
        "valid_contact_samples": "Each row stores the first 'ticks' contact masks.",
    })

    def worker(index):
        return lambda: TrainingEnv(corpus, out, index)

    method = "fork" if "fork" in multiprocessing.get_all_start_methods() else "spawn"
    vec = SubprocVecEnv([worker(index) for index in range(WORKERS)], start_method=method)
    history = []
    try:
        if resume:
            model = PPO.load(resume, env=vec, device="cpu")
        else:
            model = PPO(
                "MlpPolicy", vec, device="cpu", seed=seed, n_steps=BATCH_STEPS // WORKERS,
                batch_size=100, policy_kwargs={"net_arch": [32, 32]},
            )
        previous_phase = None
        for finish in ((0,) if resume is None else ()) + tuple(checkpoints):
            current = model.num_timesteps
            phase = 1. if current < 80_000 else .5 if current < 150_000 else 0.
            if phase != previous_phase:
                vec.set_attr("capture_probability", phase)
                if previous_phase is not None:
                    # At both registered stage boundaries, start the next rollout with
                    # the newly registered reset distribution on every worker.
                    model._last_obs = None
                previous_phase = phase
            if finish > current:
                budget = finish - current
                if budget % BATCH_STEPS:
                    raise ValueError(f"{budget} transitions do not divide into exact PPO batches")
                model.learn(total_timesteps=budget, reset_num_timesteps=False)
            checkpoint = out / f"checkpoint-{finish:07d}"
            checkpoint.mkdir(exist_ok=True)
            model.save(checkpoint / "ppo.zip")
            report = replay_model(model, checkpoint / "modeled_full_duty", captures)
            history.append({
                "steps": model.num_timesteps,
                **{key: value for key, value in report.items()
                   if key.startswith(("upright_", "capture_"))},
            })
            print(json.dumps({"seed": seed, **history[-1]}), flush=True)
            write_json(out / "checkpoints.json", history)

        for profile in PROFILES:
            if profile != "modeled_full_duty":
                replay_model(model, out / profile, captures, profile)
    finally:
        vec.close()
    return history


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out", type=Path, required=True)
    parser.add_argument("--seeds", nargs="+", type=int, default=SEEDS,
                        help="Override the registered seeds for an explicitly separate run.")
    parser.add_argument("--feedback-only", action="store_true")
    parser.add_argument("--skip-feedback", action="store_true",
                        help="Use when the same feedback replays run alongside training.")
    parser.add_argument("--smoke", action="store_true",
                        help="Exercise one PPO rollout. Results do not count toward the screen.")
    args = parser.parse_args()
    args.out.mkdir(parents=True, exist_ok=True)
    torch.set_num_threads(1)
    torch.set_num_interop_threads(1)
    captures = generate_capture_corpus(
        Locomotion(), seed=EVALUATION_SEED, count=10, per_replay=1, max_start_duty=.23,
    )
    save_corpus(args.out / "evaluation-captures.jsonl.gz", captures)
    write_json(args.out / "configuration.json", {
        "seeds": args.seeds, "workers": WORKERS, "network": [32, 32], "horizon_actions": HORIZON,
        "mujoco": mujoco.__version__, "torch": torch.__version__, "feedback": asdict(FEEDBACK),
        "checkpoints": CHECKPOINTS, "smoke": args.smoke,
    })
    if not args.skip_feedback:
        for profile in PROFILES:
            evaluate(lambda: lambda env, obs, replay=FeedbackReplay(): replay(env),
                     args.out / "feedback" / profile, captures, profile)
    if args.feedback_only:
        return
    seed_reports = {}
    seeds = args.seeds[:1] if args.smoke else args.seeds
    checkpoints = (BATCH_STEPS,) if args.smoke else CHECKPOINTS
    for seed in seeds:
        seed_reports[seed] = train(seed, args.out / f"seed-{seed}", captures, checkpoints)
        write_json(args.out / "progress.json", seed_reports)
    improving = [
        seed for seed, reports in seed_reports.items()
        if reports[-1]["capture_median_s"] >= 1.
        and reports[-1]["capture_median_s"] > reports[0]["capture_median_s"]
        and any(reports[-1]["capture_median_s"] > r["capture_median_s"] for r in reports[1:-1])
    ]
    milestone = [
        seed for seed, reports in seed_reports.items() if reports[-1]["upright_5s"] >= 8
    ]
    extension = len(improving) >= 2 and not args.smoke
    screen = {
        "seed_reports": seed_reports, "extension_gate_seeds": improving,
        "extension_gate_passed": extension, "extended_to_2m": False,
        "upright_milestone_seeds": milestone,
        "sustained_balance": len(milestone) >= 2 and not args.smoke,
    }
    write_json(args.out / "screen.json", screen)
    if extension:
        # Keep the qualified upright-only final reset regime on the extension.
        extension_reports = {}
        for seed in seeds:
            prior = args.out / f"seed-{seed}" / "checkpoint-0200000" / "ppo.zip"
            extension_reports[seed] = train(
                seed, args.out / f"extension-{seed}", captures,
                (400_000, 800_000, 1_200_000, 1_600_000, 2_000_000), resume=prior,
            )
        screen["extended_to_2m"] = True
        screen["extension_reports"] = extension_reports
        write_json(args.out / "screen.json", screen)


if __name__ == "__main__":
    main()
