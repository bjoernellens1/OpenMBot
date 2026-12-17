"""Screen periodic two-motor duty on the flat stock MuJoCo model."""
import argparse
from dataclasses import asdict, dataclass
import gzip
import json
import math
from pathlib import Path

import mujoco
import numpy as np

from sim.mujoco.flip_env import ACTION_DT, PHYSICS_DT
from sim.mujoco.locomotion import BOTH_TIRES


PERIODS_S = (0.32, 0.64, 1.28)
KNOTS = 8
BATCHES = 8
POPULATION = 10
REPLAY_CYCLES = 10
SEEDS = (261, 2027, 9001)
LIMITS = {
    "lateral_m": .02,
    "heading_deg": 3.,
    "pitch_deg": 2.,
    "roll_deg": 2.,
    "body_speed_mps": .05,
    "body_rate_rad_s": .2,
    "wheel_speed_rpm": 5.,
    "duty": .02,
}


@dataclass
class CycleState:
    xy: np.ndarray
    heading: float
    pitch: float
    roll: float
    twist: np.ndarray
    wheel_rpm: np.ndarray
    duty: np.ndarray
    target: np.ndarray
    pending: np.ndarray
    voltage: np.ndarray


def cycle_state(env):
    """Measure relative motion in the chassis frame and preserve pending delay samples."""
    body = env.model.body("chassis").id
    data = env.data
    rotation = data.xmat[body].reshape(3, 3)
    dof = env.model.joint("floating_base").dofadr[0]
    # The free joint stores world linear velocity and local angular velocity.
    twist = np.r_[data.qvel[dof+3:dof+6], rotation.T @ data.qvel[dof:dof+3]]
    rates = [env.model.joint(f"{side}_hinge").dofadr[0] for side in ("left", "right")]
    drive = env.drive
    pending = np.concatenate([
        drive.commands[(drive.tick_ms + np.arange(-delay, 0)) % len(drive.commands), side]
        for side, delay in enumerate(drive.delay)
    ])
    return CycleState(
        data.xpos[body, :2].copy(),
        math.atan2(rotation[1, 0], rotation[0, 0]),
        math.atan2(rotation[2, 0], math.hypot(rotation[0, 0], rotation[1, 0])),
        math.atan2(rotation[2, 1], rotation[2, 2]),
        twist,
        data.qvel[rates] * (60. / math.tau),
        drive.duty.copy(), drive.target.copy(), pending, drive.voltage.copy(),
    )


def closure(before, after):
    """Return absolute per-cycle changes, with free displacement along start heading."""
    dx, dy = after.xy - before.xy
    forward = dx * math.cos(before.heading) + dy * math.sin(before.heading)
    lateral = -dx * math.sin(before.heading) + dy * math.cos(before.heading)
    duty = float(np.max(np.abs(np.concatenate((
        after.duty - before.duty,
        after.target - before.target,
        after.pending - before.pending,
    )))))
    errors = {
        "lateral_m": abs(float(lateral)),
        "heading_deg": abs(math.degrees(math.remainder(after.heading - before.heading, math.tau))),
        "pitch_deg": abs(math.degrees(math.remainder(after.pitch - before.pitch, math.tau))),
        "roll_deg": abs(math.degrees(math.remainder(after.roll - before.roll, math.tau))),
        "body_speed_mps": float(np.linalg.norm(after.twist[3:] - before.twist[3:])),
        "body_rate_rad_s": float(np.linalg.norm(after.twist[:3] - before.twist[:3])),
        "wheel_speed_rpm": float(np.max(np.abs(after.wheel_rpm - before.wheel_rpm))),
        "duty": duty,
    }
    return {
        "errors": errors,
        "forward_m": float(forward),
        "voltage_fraction_delta": float(np.max(np.abs(after.voltage - before.voltage))),
        "violations": [key for key, limit in LIMITS.items() if errors[key] > limit],
        "relative_error": max(value / LIMITS[key] for key, value in errors.items()),
    }


def commands(knots, actions_per_cycle):
    """Sample a wrapped linear interpolant on the 50 Hz write clock."""
    phase = np.arange(actions_per_cycle) * (KNOTS / actions_per_cycle)
    low = phase.astype(int)
    fraction = (phase - low)[:, None]
    return (1. - fraction) * knots[low] + fraction * knots[(low + 1) % KNOTS]


def run_cycle(env, actions, trace):
    before = cycle_state(env)
    start_s = float(env.data.time)
    longest = current = 0
    interruption = None
    ticks = 0

    def observe(row):
        nonlocal ticks, current, longest, interruption
        ticks += 1
        if row["contact_mask"] == BOTH_TIRES:
            current += 1
            longest = max(longest, current)
        else:
            current = 0
            if interruption is None:
                interruption = {"tick": ticks, "contact_mask": row["contact_mask"]}
        trace(row)

    for action in actions:
        _, _, _, truncated, info = env.step(action, trace=observe, stop_on_failure=False)
        if truncated:
            break
    run_s = float(env.data.time) - start_s
    period_s = len(actions) * ACTION_DT
    full_cycle = math.isclose(run_s, period_s, abs_tol=1e-8)
    support = full_cycle and interruption is None
    result = closure(before, cycle_state(env))
    reasons = list(result["violations"])
    if not full_cycle:
        reasons.append("incomplete_cycle")
    if not support:
        reasons.append("two_tire_support_interrupted")
    return {
        **result,
        "full_cycle": full_cycle,
        "duration_s": run_s,
        "longest_support_s": longest * PHYSICS_DT,
        "ending_support_s": current * PHYSICS_DT,
        "first_support_interruption": interruption,
        "uninterrupted_support": support,
        "first_replay_safety_event": info["end_reason"],
        "failure_reasons": reasons,
        "passed": not reasons,
    }


def ranked(result):
    first = result["cycle"]
    return first["passed"], first["longest_support_s"], -first["relative_error"]


def search(output, feedback=None):
    from sim.mujoco.balance_search import BalancePolicy
    from sim.mujoco.locomotion import FEEDBACK, Locomotion, generate_capture_corpus

    policy = FEEDBACK
    if feedback is not None:
        row = json.loads(feedback.read_text())["best_policy"]
        policy = BalancePolicy(**{key: row[key] for key in BalancePolicy.__dataclass_fields__})
    max_horizon = round(REPLAY_CYCLES * max(PERIODS_S) / ACTION_DT) + 1
    env = Locomotion(horizon=max_horizon)
    corpus = generate_capture_corpus(env, policy=policy, seed=261, count=24)
    if not corpus:
        raise RuntimeError("The feedback replays provided no complete two-tire snapshots")

    output.mkdir(parents=True, exist_ok=False)
    (output / "captures.json").write_text(json.dumps(
        [asdict(state) for state in corpus],
        default=lambda array: array.tolist(), allow_nan=False,
    ) + "\n")
    candidates = []
    with gzip.open(output / "physics-trace.jsonl.gz", "wt", compresslevel=3) as ticks:
        def trace_for(stage, candidate, cycle=1):
            def write(row):
                record = {"stage": stage, "candidate": candidate, "cycle": cycle, **row}
                ticks.write(json.dumps(record, separators=(",", ":"), allow_nan=False) + "\n")
            return write

        for seed in SEEDS:
            rng = np.random.default_rng(seed)
            for period_s in PERIODS_S:
                actions_per_cycle = round(period_s / ACTION_DT)
                # Search captures as well as duty profiles. Keep a proposal on the current
                # winner's capture while fresh proposals explore other replay states.
                mean = np.zeros((KNOTS, 2))
                spread = np.full((KNOTS, 2), .55)
                leader = None
                for batch in range(BATCHES):
                    proposals = np.clip(rng.normal(mean, spread, (POPULATION, KNOTS, 2)), -1., 1.)
                    captures = rng.integers(len(corpus), size=POPULATION)
                    proposals[-2:] = rng.uniform(-1., 1., (2, KNOTS, 2))
                    if leader is not None:
                        proposals[0] = np.clip(
                            rng.normal(leader["knots"], .5 * spread), -1., 1.,
                        )
                        captures[:POPULATION // 2] = leader["capture"]
                    results = []
                    for knots, capture in zip(proposals, captures, strict=True):
                        index = len(candidates)
                        env.reset(snapshot=corpus[capture])
                        cycle = run_cycle(env, commands(knots, actions_per_cycle), trace_for("screen", index))
                        result = {
                            "candidate": index, "seed": seed, "period_s": period_s,
                            "capture": int(capture), "batch": batch, "knots": knots.tolist(),
                            "cycle": cycle,
                        }
                        candidates.append(result)
                        results.append(result)
                    results.sort(key=ranked, reverse=True)
                    if leader is None or ranked(results[0]) > ranked(leader):
                        leader = results[0]
                    elite = np.array([row["knots"] for row in results[:3]])
                    mean = .25 * mean + .75 * elite.mean(axis=0)
                    spread = np.maximum(.09, .25 * spread + .75 * elite.std(axis=0))
                print(json.dumps({"seed": seed, "period_s": period_s, "best": leader}), flush=True)

        qualification = []
        # Replay distinct trajectories even if clipping produced duplicate proposals.
        seen = set()
        for result in sorted(candidates, key=ranked, reverse=True):
            signature = (result["period_s"], result["capture"], tuple(np.ravel(result["knots"])))
            if signature in seen:
                continue
            seen.add(signature)
            period_s = result["period_s"]
            actions = commands(np.array(result["knots"]), round(period_s / ACTION_DT))
            env.reset(snapshot=corpus[result["capture"]])
            cycles = []
            for cycle in range(1, REPLAY_CYCLES + 1):
                cycles.append(run_cycle(
                    env, actions, trace_for("qualification", result["candidate"], cycle),
                ))
            qualification.append({
                "candidate": result["candidate"], "cycles": cycles,
                "passed": all(cycle["passed"] for cycle in cycles),
            })
            if len(qualification) == 5:
                break

    report = {
        "seeds": SEEDS, "periods_s": PERIODS_S, "knots_per_motor": KNOTS,
        "candidates_per_seed_period": BATCHES * POPULATION,
        "capture_count": len(corpus), "closure_limits": LIMITS,
        "feedback_source": "registered detailed feedback policy" if feedback is None else str(feedback),
        "feedback_policy": asdict(policy),
        "motor_plant": asdict(env.drive.plant),
        "mujoco_version": mujoco.__version__,
        "physics_step_s": PHYSICS_DT, "motor_write_interval_s": ACTION_DT,
        "candidates": candidates, "qualification": qualification,
        "passed": any(result["passed"] for result in qualification),
    }
    (output / "summary.json").write_text(json.dumps(report, indent=2, allow_nan=False) + "\n")
    return report


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out", type=Path, required=True)
    parser.add_argument("--feedback", type=Path, help="Recorded feedback search summary used for captures")
    args = parser.parse_args()
    search(args.out, args.feedback)


if __name__ == "__main__":
    main()
