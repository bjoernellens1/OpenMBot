"""Replay passive impact detection on the published physical contact recordings."""

import argparse
from dataclasses import asdict
import json
from pathlib import Path
import sys

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from openmbot.impact import ImpactDetector  # noqa: E402


RECORDINGS = Path(__file__).resolve().parents[1] / "docs/evidence/2026-12-16"
TRIALS = {
    "front": ("contact", 16384),
    "front-oblique": ("contact", 16384),
    "rear": ("contact", 16384),
    "rear-turning-8g": ("contact", 4096),
    "rest": ("clear", 16384),
    "braking-arc-8g": ("clear", 4096),
    "brake-forward-8g": ("clear", 4096),
    "brake-reverse-8g": ("clear", 4096),
    "approach-aborted": ("clear", 16384),
    "pivot-at-wall": ("inconclusive", 16384),
}


def capture_rows(path):
    import numpy as np

    with np.load(path, allow_pickle=False) as capture:
        return capture["ring"]


def update_detector(detector, row):
    return detector.update(int(row["t_us"]), row["a"], up=row["up"],
                           flags=int(row["flags"]), wheel_mm_s=int(row["wheel_v"]))


def replay_recordings(directory):
    trials = []
    for name, (label, scale) in TRIALS.items():
        detector = ImpactDetector(scale)
        events = []
        for row in capture_rows(directory / (name + ".npz")):
            event = update_detector(detector, row)
            if event is not None:
                events.append(asdict(event))
        trials.append({"trial": name, "label": label, "events": events})

    with (directory / "contact-acoustic.json").open() as source:
        audio = json.load(source)
    return {
        "trials": trials,
        "missed_trials": [row["trial"] for row in trials if row["label"] == "contact" and not row["events"]],
        "clear_trials_with_events": [row["trial"] for row in trials if row["label"] == "clear" and row["events"]],
        "extra_events_in_contact_trials": sum(max(0, len(row["events"]) - 1)
                                              for row in trials if row["label"] == "contact"),
        "webcam_audio": {
            "sample_rate_hz": audio["sample_rate_hz"],
            "contact_minus_brake_peak_db": audio["contact_minus_brake_peak_db"],
            "aligned_with_imu": False,
        },
    }


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--recordings", type=Path, default=RECORDINGS)
    args = parser.parse_args()
    try:
        report = replay_recordings(args.recordings)
    except ImportError as error:
        parser.exit(2, f"NumPy is required to read the published NPZ recordings: {error}\n")
    print(json.dumps(report, indent=2))
    return bool(report["missed_trials"] or report["clear_trials_with_events"]
                or report["extra_events_in_contact_trials"])


if __name__ == "__main__":
    raise SystemExit(main())
