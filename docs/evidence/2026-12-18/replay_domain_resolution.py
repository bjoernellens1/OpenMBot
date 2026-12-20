"""Cross-check native course transfer on a fresh material, noise and push seed."""

import argparse
from concurrent.futures import ProcessPoolExecutor
from itertools import product
import json
from pathlib import Path

from train_ball_domain_randomization import replay, sample_cases
from sim.mujoco import ball_course


RESOLUTIONS = ((384, 0.001), (768, 0.0005))


def scenario(task):
    case, (segments, dt), out = task
    candidate = f"mesh-{segments}-step-{dt}"
    original_replay = ball_course.replay

    def resolution(course, checkpoint, **arguments):
        arguments["dt"] = dt
        return original_replay(
            course, dict(checkpoint, tire_segments=segments), **arguments
        )

    ball_course.replay = resolution
    try:
        return replay((case, candidate, -0.16, out))
    finally:
        ball_course.replay = original_replay


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out", type=Path, required=True)
    parser.add_argument("--seed", type=int, default=728451)
    parser.add_argument("--workers", type=int, default=12)
    args = parser.parse_args()
    args.out.mkdir(parents=True, exist_ok=False)
    cases = sample_cases(args.seed, holdout=True)
    for case in cases:
        case["course"] = dict(
            turns=2, pause_seconds=20.0, pause_every=1, hold_seconds=45.0
        )
    with ProcessPoolExecutor(max_workers=args.workers) as pool:
        rows = list(pool.map(scenario, product(cases, RESOLUTIONS, (args.out,))))
    (args.out / "fresh-resolution-course.json").write_text(
        json.dumps(dict(seed=args.seed, cases=cases, rows=rows), indent=2) + "\n"
    )


if __name__ == "__main__":
    main()
