"""Train a feedback wheelie policy on the unchanged stock MuJoCo model."""
import argparse
import csv
from dataclasses import asdict, dataclass
import gzip
import json
import math
from pathlib import Path

import mujoco
import numpy as np

from sim.mujoco.flip_env import ACTION_DT, PHYSICS_DT, FlipEnv, MotorPlant


@dataclass(frozen=True)
class BalancePolicy:
    reverse_s: float
    reverse_duty: float
    launch_duty: float
    catch_deg: float
    target_deg: float
    feedforward: float
    pitch_gain: float
    rate_gain: float
    speed_gain: float


# Positive nose-up pitch and rate, positive forward speed.
LOW = np.array([0., .2, .5, 3., 6., .05, 0., 0., -.5])
HIGH = np.array([.65, 1., 1., 16., 18., .65, 12., .20, 1.8])
SEED_POLICY = np.array([.40, 1., 1., 8., 10., .22, 4., .06, 1.2])


class WheelieTrial(FlipEnv):
    """Use ground contact for scoring and stock observations for control."""

    def __init__(self, plant, horizon, **kwargs):
        super().__init__(plant, horizon, **kwargs)
        self.tires = {self.model.geom(side + "_tread").id for side in ("left", "right")}
        self.supports = self.tires | {self.model.geom("caster_contact").id}

    def reset(self):
        self.target = 0.
        self.wheel_only = self.in_band = self.strike = False
        self.longest = self.best_in_band = self.wheel_run = self.band_run = self.strikes = 0
        return super().reset()

    def _observe_flip(self):
        super()._observe_flip()
        contacts = set()
        for contact in self.data.contact:
            if contact.efc_address < 0:
                continue
            if contact.geom1 == self.floor_id:
                contacts.add(contact.geom2)
            elif contact.geom2 == self.floor_id:
                contacts.add(contact.geom1)
        old_strike = self.strike
        self.strike = bool(contacts - self.supports)
        self.strikes += self.strike and not old_strike
        up = self.data.xmat[self.body_id]
        pitch = math.atan2(up[6], up[8])
        self.wheel_only = contacts == self.tires and pitch >= math.radians(3.)
        self.in_band = self.wheel_only and abs(pitch - self.target) <= math.radians(3.)
        self.wheel_run = self.wheel_run + 1 if self.wheel_only else 0
        self.band_run = self.band_run + 1 if self.in_band else 0
        self.longest = max(self.longest, self.wheel_run)
        self.best_in_band = max(self.best_in_band, self.band_run)


def _observe(obs):
    return math.atan2(obs[0], obs[2]), -float(obs[4]), float(obs[6])


def episode(env, policy, rng, noise, trace_writer, index, generation, candidate):
    obs, _ = env.reset()
    env.target = math.radians(policy.target_deg)
    threshold = math.radians(policy.catch_deg)
    caught = False
    feedback_pitch_noise, feedback_rate_noise, feedback_speed_noise = noise
    for step in range(env.horizon):
        time_s = step * ACTION_DT
        pitch, rate, speed = _observe(obs)
        if rng is not None:
            pitch += rng.normal(0., feedback_pitch_noise)
            rate += rng.normal(0., feedback_rate_noise)
            speed += rng.normal(0., feedback_speed_noise)
        if time_s < policy.reverse_s:
            duty = -policy.reverse_duty
            phase = "reverse"
        elif not caught and pitch < threshold:
            duty = policy.launch_duty
            phase = "launch"
        else:
            caught = True
            duty = (policy.feedforward + policy.pitch_gain * (env.target - pitch)
                    - policy.rate_gain * rate + policy.speed_gain * speed)
            phase = "balance"
        limit = env.plant.duty_limit if env.drive.mode == "raw" else 1.0
        duty = max(-limit, min(limit, duty))
        obs, _, terminated, truncated, info = env.step((duty, duty))
        truth_pitch, truth_rate, truth_speed = _observe(obs)
        if trace_writer is not None:
            trace_writer.writerow({
                "episode": index, "generation": generation, "candidate": candidate,
                "time_s": round(info["time_s"], 4), "phase": phase,
                "pitch_deg": round(math.degrees(truth_pitch), 5),
                "pitch_rate_rad_s": round(truth_rate, 6), "body_speed_mps": round(truth_speed, 6),
                "requested_duty": round(duty, 6) if env.drive.mode == "raw" else "",
                "requested_rpm": round(duty*env.drive.encoder_limit_rpm, 6) if env.drive.mode == "velocity" else "", "applied_duty_l": round(env.duty[0], 6),
                "applied_duty_r": round(env.duty[1], 6),
                "x_m": round(float(env.data.qpos[0]), 6), "z_m": round(float(env.data.qpos[2]), 6),
                "wheel_only": int(env.wheel_only), "within_3_deg": int(env.in_band),
                "chassis_contact": int(env.strike),
            })
        if terminated or truncated:
            break
    two_wheels = env.longest * PHYSICS_DT
    in_band = env.best_in_band * PHYSICS_DT
    return {
        "episode": index, "generation": generation, "candidate": candidate, **asdict(policy),
        "return": two_wheels + .6*in_band - .04*env.strikes,
        "two_wheels_s": two_wheels, "in_band_s": in_band, "chassis_contacts": env.strikes,
        "peak_tilt_deg": info["peak_tilt_deg"], "displacement_m": info["displacement_m"],
        "inverted": info["inverted"], "roof_landed": info["roof_landed"],
    }


TRACE_FIELDS = (
    "episode", "generation", "candidate", "time_s", "phase", "pitch_deg", "pitch_rate_rad_s",
    "body_speed_mps", "requested_duty", "requested_rpm", "applied_duty_l", "applied_duty_r", "x_m", "z_m",
    "wheel_only", "within_3_deg", "chassis_contact",
)


def search(out, seed, generations, population, horizon, duty_limit, mode="raw", friction=.86):
    rng = np.random.default_rng(seed)
    mean = (SEED_POLICY - LOW)/(HIGH - LOW)
    spread = np.full_like(mean, .32)
    plant = MotorPlant(duty_limit=duty_limit)
    env = WheelieTrial(plant, horizon, mode=mode)
    for name in ("left_tread", "right_tread"):
        env.model.geom(name).friction[0] = friction
    best = None
    iterations = []
    results = []
    clean = (0., 0., 0.)
    with gzip.open(out/"trace.csv.gz", "wt", newline="") as file:
        trace = csv.DictWriter(file, TRACE_FIELDS)
        trace.writeheader()
        for generation in range(1, generations + 1):
            proposals = np.clip(rng.normal(mean, spread, (population, mean.size)), 0., 1.)
            proposals[0] = mean if best is None else best[1]
            proposals[-3:] = rng.random((3, mean.size))
            batch = []
            for candidate, proposal in enumerate(proposals):
                parameters = LOW + proposal*(HIGH - LOW)
                policy = BalancePolicy(*map(float, parameters))
                result = episode(env, policy, None, clean, trace, len(results), generation, candidate)
                batch.append((result, proposal))
                results.append(result)
            batch.sort(key=lambda pair: pair[0]["return"], reverse=True)
            if best is None or batch[0][0]["return"] > best[0]["return"]:
                best = batch[0]
            elite = np.array([pair[1] for pair in batch[:max(2, population//4)]])
            mean = .25*mean + .75*elite.mean(axis=0)
            spread = np.maximum(.09, .25*spread + .75*elite.std(axis=0))
            iterations.append({"generation": generation, "best": best[0]})
            print(json.dumps(iterations[-1]), flush=True)
        policy = BalancePolicy(*(best[0][name] for name in BalancePolicy.__dataclass_fields__))
        held_out = []
        # Identical flat world and plant with perturbations on sensed pitch, rate and speed.
        noise = (math.radians(.4), .04, .01)
        for test_seed in range(6):
            held_out.append(episode(env, policy, np.random.default_rng(9001+test_seed),
                                    noise, trace, len(results)+len(held_out), 0, test_seed))
    with (out/"episodes.csv").open("w", newline="") as file:
        table = csv.DictWriter(file, list(results[0]))
        table.writeheader()
        table.writerows(results+held_out)
    with (out/"best-replay.csv").open("w", newline="") as file:
        writer = csv.DictWriter(file, TRACE_FIELDS)
        writer.writeheader()
        replay = episode(env, policy, None, clean, writer, best[0]["episode"], best[0]["generation"],
                         best[0]["candidate"])
        if replay != best[0]:
            raise RuntimeError("The chosen policy did not replay deterministically")
    report = {
        "seed": seed, "mujoco_version": mujoco.__version__, "plant": asdict(plant), "horizon": horizon,
        "mode": mode, "tread_friction": friction, "robot_geometry": "step-refined",
        "training_episodes": len(results), "initial_policy": results[0], "best_policy": best[0],
        "longest_contact_free": max(results, key=lambda row: row["two_wheels_s"] if not row["chassis_contacts"] else -1.),
        "held_out_sensor_noise": {"pitch_rad": noise[0], "pitch_rate_rad_s": noise[1], "speed_mps": noise[2]},
        "held_out": held_out, "learning_curve": iterations,
    }
    (out/"summary.json").write_text(json.dumps(report,indent=2)+"\n")
    return report


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out", type=Path, required=True)
    parser.add_argument("--seed", type=int, default=2027)
    parser.add_argument("--generations", type=int, default=10)
    parser.add_argument("--population", type=int, default=24)
    parser.add_argument("--horizon", type=int, default=115)
    parser.add_argument("--duty-limit", type=float, default=1.)
    parser.add_argument("--motor-mode", choices=("raw", "velocity"), default="raw")
    parser.add_argument("--tread-friction", type=float, default=.86)
    args = parser.parse_args()
    if not math.isfinite(args.tread_friction) or args.tread_friction <= 0:
        parser.error("Tread friction must be positive and finite")
    if args.generations < 1 or args.population < 8:
        parser.error("Use at least one generation and eight candidates")
    args.out.mkdir(parents=True, exist_ok=True)
    search(args.out, args.seed, args.generations, args.population, args.horizon, args.duty_limit, args.motor_mode, args.tread_friction)


if __name__ == "__main__":
    main()
