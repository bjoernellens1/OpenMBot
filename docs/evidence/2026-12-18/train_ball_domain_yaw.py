"""Fit stopped yaw feedback across the registered ball material profiles."""

import argparse
from concurrent.futures import ProcessPoolExecutor, as_completed
import json
from pathlib import Path

import replay_trained_ball_stop
from train_ball_domain_randomization import rank, replay, save_ledger

PROFILES = {
    "existing": {"lookahead_s": 0.025, "onset_rad_s": 0.053, "gain": 0.32},
    "early-gentle": {"lookahead_s": 0.034, "onset_rad_s": 0.046, "gain": 0.24},
    "short-lead": {"lookahead_s": 0.012, "onset_rad_s": 0.047, "gain": 0.42},
}


def replay_yaw(task):
    case, candidate, directory = task
    current = replay_trained_ball_stop.YawPeakGuard
    variant = type("MaterialYawGuard", (current,), PROFILES[candidate])
    replay_trained_ball_stop.YawPeakGuard = variant
    try:
        return replay((case, candidate, -0.16, directory))
    finally:
        replay_trained_ball_stop.YawPeakGuard = current


def evaluate(cases, profiles, directory, workers):
    directory.mkdir()
    tasks = [(case, candidate, directory) for case in cases for candidate in profiles]
    with ProcessPoolExecutor(max_workers=workers) as pool:
        rows = []
        for job in as_completed([pool.submit(replay_yaw, task) for task in tasks]):
            row = job.result()
            print(
                directory.name,
                row["case"],
                row["candidate"],
                row["report"]["reason"],
                row["quiet_s"],
                flush=True,
            )
            rows.append(row)
    return rank(rows, profiles)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--domain", type=Path, required=True)
    parser.add_argument("--out", type=Path, required=True)
    parser.add_argument("--workers", type=int, default=10)
    args = parser.parse_args()
    if args.workers < 1:
        parser.error("Use at least one worker.")
    manifest = json.loads(args.domain.read_text())
    args.out.mkdir(parents=True)
    ledger = args.out / "yaw-profile-search.json"
    result = {
        "profiles": PROFILES,
        "material_seed": manifest["seed"],
        "holdout_seed": manifest["holdout_seed"],
        "encoder_recentering_gain_per_m": -0.16,
    }
    save_ledger(ledger, result)
    fitted = evaluate(
        manifest["training"], PROFILES, args.out / "training", args.workers
    )
    winner = fitted[0]["candidate"]
    result["training_ranking"] = fitted
    result["selected_on_training"] = winner
    save_ledger(ledger, result)
    comparisons = dict.fromkeys(("existing", winner))
    result["heldout_ranking"] = evaluate(
        manifest["holdout"], comparisons, args.out / "holdout", args.workers
    )
    save_ledger(ledger, result)


if __name__ == "__main__":
    main()
