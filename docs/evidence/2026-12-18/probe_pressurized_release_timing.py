"""Measure motor-pulse timing effects after a matched full-robot shell release."""

import argparse
from concurrent.futures import ProcessPoolExecutor
from itertools import product
import json
from pathlib import Path

from release_pressurized_ball import DAMPING_S, ReleaseRig

ONSETS_S = (0.04, 0.10, 0.16, 0.22, 0.28, 0.34)
PULSE_S = 0.10
DUTY = 0.16


def signed_effect(reference, damped, coast_reference, coast_damped, field):
    return (reference[field] - coast_reference[field]) - (
        damped[field] - coast_damped[field]
    )


def sweep(dt):
    rig = ReleaseRig(dt, 2)
    state = rig.prepare()
    coast = {rate: rig.release(state, rate, False, None) for rate in (0.0, DAMPING_S)}
    rows = {onset: {} for onset in ONSETS_S}
    for onset, rate in product(ONSETS_S, (0.0, DAMPING_S)):
        rows[onset][rate] = rig.release(
            state,
            rate,
            True,
            None,
            pulse=(onset, onset + PULSE_S, DUTY),
        )
    for onset, values in rows.items():
        ref, damped = values[0.0], values[DAMPING_S]
        power = signed_effect(
            ref,
            damped,
            coast[0.0],
            coast[DAMPING_S],
            "shell_positive_work_after_release_j",
        )
        shift = (
            ref["chassis_displacement_xyz_m"][0]
            - coast[0.0]["chassis_displacement_xyz_m"][0]
        ) - (
            damped["chassis_displacement_xyz_m"][0]
            - coast[DAMPING_S]["chassis_displacement_xyz_m"][0]
        )
        values["difference_in_differences_shell_positive_work_j"] = power
        values["difference_in_differences_chassis_x_m"] = shift
        print(
            f"dt {dt:g} onset {onset:.2f}  shell {power * 1000:+.3f} mJ x {shift * 1000:+.3f} mm",
            flush=True,
        )
    return dict(dt_s=dt, coast=coast, arms=rows)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out", type=Path, required=True)
    args = parser.parse_args()
    args.out.parent.mkdir(parents=True, exist_ok=True)
    with ProcessPoolExecutor(max_workers=2) as pool:
        rows = list(pool.map(sweep, (0.0005, 0.00025)))
    args.out.write_text(
        json.dumps(
            dict(
                onsets_after_release_s=ONSETS_S,
                pulse_s=PULSE_S,
                duty=DUTY,
                results=rows,
            ),
            indent=2,
        )
        + "\n"
    )


if __name__ == "__main__":
    main()
