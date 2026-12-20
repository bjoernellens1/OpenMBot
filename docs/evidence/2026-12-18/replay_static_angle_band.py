"""Replay a recorded native angle-band case with the research launch profile."""
from __future__ import annotations

import argparse
import json
import math
from pathlib import Path

import numpy as np

from sim.mujoco.ball_balance import SHIELD_DT
from sim.mujoco.ball_push_recovery import STATIC_ROLL_CHECKPOINT, StaticRollRecovery
from sim.mujoco.ball_stationary import LARGE_CHECKPOINT, ROLL_CHECKPOINT, replay


EVIDENCE = Path(__file__).with_name("stock-inflatable-angle-conditioned-launch.json")
NEUTRAL_TRANSFORM = np.array((1., 1., 0., 0., 0., 0., 0., 1., 0., 0., 0., 1., 1., 1.))


def launch_profile(parameters, side):
    launch = json.loads(STATIC_ROLL_CHECKPOINT.read_text())
    profile = launch["negative" if side < 0 else "positive"]
    (
        stretch, brake_stretch, common_early, common_middle, common_late,
        diff_early, diff_middle, brake_scale, end_offset, roll_trim, turn_offset,
        speed_scale, decay_scale, lead_scale,
    ) = parameters
    knots = np.asarray(launch["knots_s"]) * stretch
    knots[4:] = knots[3] + brake_stretch * (knots[4:] - knots[3])
    launch["knots_s"] = knots.tolist()
    common_offset = [common_early] * 3 + [common_middle] * 2 + [common_late] * 2 + [0.]
    common = np.asarray(profile["common_duty"]) + common_offset
    differential = np.asarray(profile["differential_duty"]) + ([diff_early] * 3 + [diff_middle] * 2 + [0.] * 3)
    differential[5] *= brake_scale
    profile["common_duty"] = np.clip(common, -.23, .23).tolist()
    profile["differential_duty"] = np.clip(differential, -.23, .23).tolist()
    profile["end_s"] = float(np.clip(profile["end_s"] * stretch + end_offset, .35, 1.16))
    profile["roll_rate_gain"] += roll_trim
    profile["handoff_speed_mps"] = float(np.clip(profile["handoff_speed_mps"] * speed_scale, .005, .10))
    profile["anchor_decay_s"] *= decay_scale
    profile["velocity_lead_s"] *= lead_scale
    return launch, turn_offset


class AngleConditionedLaunch(StaticRollRecovery):
    """Schedule the motor pulse from measured initial lean and gate the stop handoff."""

    def __init__(self, trial, checkpoint, parameters):
        super().__init__(trial, checkpoint, json.loads(STATIC_ROLL_CHECKPOINT.read_text()), repeat=True)
        self.parameters = np.asarray(parameters)
        self.scheduled = False
        self.minimum_age = float(parameters[18])
        self.ready_needed = round(float(parameters[17]) / .02)
        self.speed_limit = float(parameters[16])
        self.preview = float(parameters[19])
        self.ready_count = 0
        self.last_velocity = None
        self.filtered_accel = np.zeros(2)
        self.filtered_speed = 0.

    def command(self, encoder, voltage, command_history, tick):
        if not self.scheduled:
            measured_roll = math.degrees(self.capture.last_tilt[0])
            slope, center = self.parameters[14:16]
            blend = float(np.clip(.72 + slope * (abs(measured_roll) - center) / .17, .03, 1.))
            scheduled = NEUTRAL_TRANSFORM + blend * (self.parameters[:14] - NEUTRAL_TRANSFORM)
            self.launch, turn_offset = launch_profile(scheduled, np.sign(measured_roll))
            default_limit = self.capture.capture["turn_limit_s"]
            self.first_turn_limit = float(np.clip(default_limit + turn_offset, .22, .93))
            self.scheduled = True
        if self.handoff_s is None:
            velocity = self.stop.velocity[:2].copy()
            if self.last_velocity is not None:
                self.filtered_accel = .68 * self.filtered_accel + .32 * (velocity - self.last_velocity) / .02
            self.last_velocity = velocity
            self.filtered_speed = float(np.linalg.norm(velocity + self.preview * self.filtered_accel))
            elapsed = tick * SHIELD_DT
            if (self.start_s is not None and not self.capture.turning and
                    elapsed - self.start_s >= self.minimum_age and self.filtered_speed <= self.speed_limit):
                self.ready_count += 1
            else:
                self.ready_count = 0
        return super().command(encoder, voltage, command_history, tick)

    def _handoff(self, elapsed):
        if (self.start_s is not None and elapsed - self.start_s >= self.minimum_age and
                self.ready_count >= self.ready_needed and self.filtered_speed <= self.speed_limit):
            return super()._handoff(elapsed)


def run(case, parameters):
    checkpoint = json.loads(LARGE_CHECKPOINT.read_text())
    checkpoint["ball"].update(case["properties"])
    checkpoint["roll_recovery"] = json.loads(ROLL_CHECKPOINT.read_text())["capture"]

    def controller(trial, config):
        if parameters is None:
            return StaticRollRecovery(trial, config, json.loads(STATIC_ROLL_CHECKPOINT.read_text()), repeat=True)
        return AngleConditionedLaunch(trial, config, parameters)

    return replay(checkpoint, 30., dt=case["dt"], tilt=(case["angle_deg"], 0.),
                  quiet_yaw_rate_deg_s=4., imu_noise=case["noise"], noise_seed=case["seed"],
                  controller_factory=controller)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--case", type=int, default=0, help="zero-based index in the recorded cases")
    parser.add_argument("--noisy", action="store_true", help="use the seeded-noise case list")
    options = parser.parse_args()
    evidence = json.loads(EVIDENCE.read_text())["angle_conditioned_launch"]["independent_confirmation"]
    cases = evidence["noisy_cases" if options.noisy else "clean_cases"]
    if not 0 <= options.case < len(cases):
        parser.error(f"--case must be between 0 and {len(cases) - 1}")
    case = cases[options.case]
    params = next(row["parameters"] for row in evidence["profiles"] if row["id"] == case["candidate"])
    result = run(case, params)
    measures = ("reason", "hold_s", "terminal_quiet_s", "max_drift_m", "max_applied_duty")
    print(json.dumps({key: result[key] for key in measures}, indent=2))


if __name__ == "__main__":
    main()
