"""Cross-entropy policy search for the flat motor-only MuJoCo flip."""
import argparse
import csv
from dataclasses import asdict
import json
from pathlib import Path

import mujoco
import numpy as np

from sim.mujoco.flip_env import FlipEnv, MotorPlant


def rollout(env, knots, trace=False):
    """Treat the time-indexed duty knots as one episodic policy."""
    env.reset()
    score = 0.0
    history = []
    for step in range(env.horizon):
        stage = min(step * len(knots) // env.horizon, len(knots) - 1)
        action = knots[stage]
        _, reward, terminated, truncated, info = env.step(action)
        score += reward
        if trace:
            history.append({
                "time_s": info["time_s"], "up_z": info["up_z"],
                "x_m": float(env.data.qpos[0]), "y_m": float(env.data.qpos[1]),
                "axle_z_m": float(env.data.qpos[2]),
                **dict(zip(("qw", "qx", "qy", "qz"), env.data.qpos[3:7].tolist())),
                "left_request": float(action[0]), "right_request": float(action[1]),
                "left_duty": info["applied_duty"][0], "right_duty": info["applied_duty"][1],
                "left_torque_nm": info["torque_nm"][0], "right_torque_nm": info["torque_nm"][1],
            })
        if terminated or truncated:
            break
    return score, info, history


def optimize(env, *, seed, generations, population, knot_count):
    rng = np.random.default_rng(seed)
    mean = np.zeros((knot_count, 2))
    spread = np.full_like(mean, .68)
    best = None
    best_tilt = None
    iterations = []
    for generation in range(generations):
        proposals = np.clip(rng.normal(mean, spread, (population, *mean.shape)), -1, 1)
        if best is not None:
            proposals[0] = best[2]
        else:
            proposals[:5] = 0
            proposals[1] = 1
            proposals[2] = -1
            proposals[3, :knot_count//2] = -1
            proposals[3, knot_count//2:] = 1
            proposals[4, :knot_count//2] = (-1, 1)
            proposals[4, knot_count//2:] = (1, -1)
        ranked = sorted(((*rollout(env, policy)[:2], policy) for policy in proposals),
                        key=lambda candidate: candidate[0], reverse=True)
        if best is None or ranked[0][0] > best[0]:
            best = ranked[0]
        highest = max(ranked, key=lambda candidate: candidate[1]["peak_tilt_deg"])
        if best_tilt is None or highest[1]["peak_tilt_deg"] > best_tilt[1]["peak_tilt_deg"]:
            best_tilt = highest
        elite = np.array([item[2] for item in ranked[:max(2, population//4)]])
        mean = .25*mean+.75*elite.mean(axis=0)
        spread = np.maximum(.12, .25*spread+.75*elite.std(axis=0))
        iterations.append({
            "generation": generation+1, "best_return": best[0],
            "peak_tilt_deg": best[1]["peak_tilt_deg"], "inverted": bool(best[1]["inverted"]),
            "max_tilt_any_policy_deg": best_tilt[1]["peak_tilt_deg"],
            "population_inversions": sum(item[1]["inverted"] for item in ranked),
            "population_roof_landings": sum(item[1]["roof_landed"] for item in ranked),
        })
        print(json.dumps(iterations[-1]), flush=True)
        if best[1]["roof_landed"]:
            break
    return best[2], best_tilt[2], iterations


def write_rollout(out, history):
    with out.open("w", newline="") as stream:
        writer = csv.DictWriter(stream, list(history[0]))
        writer.writeheader()
        writer.writerows(history)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out", type=Path, required=True, help="directory for the trained policy and replay")
    parser.add_argument("--seed", type=int, default=42)
    parser.add_argument("--generations", type=int, default=8)
    parser.add_argument("--population", type=int, default=24)
    parser.add_argument("--knots", type=int, default=16)
    parser.add_argument("--horizon", type=int, default=180, help="maximum 20 ms actions per episode")
    parser.add_argument("--duty-limit", type=float, default=1.0)
    parser.add_argument("--coast-damping", type=float, default=MotorPlant().coast_damping)
    parser.add_argument("--replay", type=Path, help="replay an exact saved policy instead of training")
    args = parser.parse_args()
    args.out.mkdir(parents=True, exist_ok=True)
    if args.replay:
        report = json.loads(args.replay.read_bytes())
        env = FlipEnv(MotorPlant(**report["plant"]), horizon=report["horizon"])
        knots = np.asarray(report["duty_knots"])
        history = []
        seed = report["seed"]
    else:
        if args.generations < 1 or args.population < 5 or not 2 <= args.knots <= args.horizon:
            parser.error("search needs at least 1 generation, 5 candidates and 2–horizon knots")
        env = FlipEnv(MotorPlant(duty_limit=args.duty_limit, coast_damping=args.coast_damping),
                      horizon=args.horizon)
        seed = args.seed
        knots, highest_tilt_knots, history = optimize(
            env, seed=seed, generations=args.generations, population=args.population, knot_count=args.knots)
    reward, last, trace = rollout(env, knots, trace=True)
    result = {
        "mujoco_version": mujoco.__version__, "robot_geometry": "step-refined",
        "seed": seed, "horizon": env.horizon, "plant": asdict(env.plant),
        "duty_knots": knots.tolist(), "history": history, "return": reward, "final": last,
    }
    (args.out/"policy.json").write_text(json.dumps(result, indent=2)+"\n")
    write_rollout(args.out/"replay.csv", trace)
    if not args.replay and not np.array_equal(knots, highest_tilt_knots):
        tilt_reward, tilt_final, tilt_trace = rollout(env, highest_tilt_knots, trace=True)
        tilt_result = {**result, "duty_knots": highest_tilt_knots.tolist(),
                       "return": tilt_reward, "final": tilt_final}
        (args.out/"highest-tilt-policy.json").write_text(json.dumps(tilt_result, indent=2)+"\n")
        write_rollout(args.out/"highest-tilt-replay.csv", tilt_trace)
    print(json.dumps(last))


if __name__ == "__main__":
    main()
