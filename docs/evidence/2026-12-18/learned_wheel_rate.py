"""Experimental wheel-rate correction using only stock-sensor history."""

from collections import deque
import json
from pathlib import Path

import numpy as np

CHECKPOINT = Path(__file__).with_name("stock-inflatable-wheel-rate-checkpoint.json")
WINDOW = 19
RATE_SCALE = 0.18


def history_features(rows):
    ordered = rows[::-1, :]
    current = ordered[0, :]
    degrees = current[None, :2] - ordered[[1, 2, 3, 5, 8, 12, 16, 18], :2]
    rate = ordered[[0, 1, 2, 4, 7, 12, 18], 2:4]
    motor = ordered[[0, 1, 2, 4, 7, 12, 18], 4:10]
    imu = ordered[[0, 1, 3, 7, 12, 18], 10:15]
    return np.concatenate([values.ravel() for values in (degrees, rate, motor, imu)])


class LearnedWheelRate:
    """Apply the selected estimator during a settled hold."""

    def __init__(self, common_fraction=1.0):
        profile = json.loads(CHECKPOINT.read_text())["profile"]
        self.common_fraction = common_fraction
        self.center = np.asarray(profile["center"], dtype=np.float32)
        self.scale = np.asarray(profile["scale"], dtype=np.float32)
        self.linear = np.asarray(profile["linear"], dtype=np.float32)
        self.bias = np.asarray(profile["bias"], dtype=np.float32)
        self.hidden, self.hidden_bias, self.output = (
            np.asarray(value, dtype=np.float32) for value in profile["extra"]
        )
        self.history = deque(maxlen=WINDOW)
        self.anchor = None

    def apply(self, controller, encoder_degrees, raw_rate):
        if controller.last_gyro is None:
            return raw_rate

        drive = controller.trial.drive
        sensors = np.r_[
            encoder_degrees,
            raw_rate,
            drive.duty,
            drive.voltage,
            drive.target,
            controller.last_gyro,
            controller.last_tilt,
        ].astype(np.float32)
        self.history.append(sensors)
        elapsed = drive.tick_ms * 0.001
        if controller.stop_anchor is None:
            self.anchor = None
            return raw_rate
        if self.anchor is None:
            self.anchor = elapsed
        age = elapsed - self.anchor
        if age < 0.55 or len(self.history) < WINDOW:
            return raw_rate

        x = np.clip(
            (history_features(np.asarray(self.history)) - self.center) / self.scale,
            -8.0,
            8.0,
        )
        residual = x @ self.linear + self.bias
        residual += np.tanh(x @ self.hidden + self.hidden_bias) @ self.output
        corrected = raw_rate + np.clip(residual, -2.0, 2.0) * RATE_SCALE
        roll, pitch = controller.last_tilt
        gx, gy, gz = controller.last_gyro
        roll_rate = gx - (gy * np.sin(roll) + gz * np.cos(roll)) * np.tan(pitch)
        projected = max(abs(roll), abs(roll + 0.09 * roll_rate))
        gate = float(
            np.clip((np.deg2rad(0.80) - projected) / np.deg2rad(0.35), 0.0, 1.0)
        )
        fade = min(1.0, (age - 0.55) / 0.50)
        estimated_rate = raw_rate + 0.68 * controller.confidence * gate * fade * (
            corrected - raw_rate
        )
        if self.common_fraction == 1.0:
            return estimated_rate

        # The mean affects fore-aft balance. Retain the yaw correction while
        # reducing the estimator's effect on braking and in-place drift.
        correction = estimated_rate - raw_rate
        differential = 0.5 * (correction[0] - correction[1])
        common = 0.5 * self.common_fraction * (correction[0] + correction[1])
        return raw_rate + np.array((common + differential, common - differential))
