"""Replay the research stop checkpoint using native MuJoCo and sampled stock sensors.

From the OpenMBot repository root, with the MuJoCo environment activated:

    PYTHONPATH=. python docs/evidence/2026-12-18/replay_trained_ball_stop.py \
        --turn left --dt .001 --noise-seed 576644 --out /tmp/ball-stop-replay

For a longer randomized route on the 600 mm ball:

    PYTHONPATH=. python docs/evidence/2026-12-18/replay_trained_ball_stop.py \
        --controller fast-roll-yaw --diameter 600 --mass 1.45 --dt .0005 \
        --turns 24 --route-seed 714223 --pause-every 4 --pause-seconds 20 \
        --hold-seconds 180 --noise-seed 714229 --out /tmp/ball-stop-endurance

Add --yaw-peak-guard --learned-wheel-rate to replay the experimental
wheel-rate controller using only the stock sensor interface.
Use --wheel-rate-common-fraction 0.25 for the low-drift configuration.
Use --encoder-recentering to test a bounded symmetric duty correction
based on the unmodified wheel encoders.

The checkpoint applies during pauses and during the final hold. Simulator pose
and velocity are retained by native MuJoCo for scoring. The optional
--diagnostic-teacher flag also uses simulator velocity for action labels.
That diagnostic cannot run on stock sensors alone.
"""

import argparse
from collections import deque
from contextlib import nullcontext
from copy import copy
import json
import math
from pathlib import Path

import numpy as np

from encoder_recentering import DUTY_LIMIT as ENCODER_RECENTER_DUTY
from encoder_recentering import GAIN_PER_M as ENCODER_RECENTER_GAIN
from encoder_recentering import EncoderRecentering
from learned_wheel_rate import LearnedWheelRate
from replay_randomized_ball_course import RandomizedCourse, RandomizedPausedCourse
from sim.mujoco import ball_course as course
from sim.mujoco.ball_balance import SHIELD_DT
from sim.mujoco.ball_compliance import INFLATABLE
from sim.mujoco.ball_navigation import IMU_OFFSET
from sim.mujoco.ball_stationary import WRITE_DT

CHECKPOINT_PATH = Path(__file__).with_name(
    "stock-inflatable-stop-replay-checkpoint.json"
)
NOISE = (0.03, 0.003, 0.012)
STD = np.array([np.deg2rad(0.03)] * 2 + [0.003] * 3 + [0.012] * 3)
CONSTANT = np.array((0.0, -0.08, 0.0, 0.0, 0.0, 0.0, 0.0, 9.81))
BINS = ((1, 2), (2, 4), (4, 8), (8, 16), (16, 32), (32, 48), (48, 72), (72, 100))
MASKS = {"lateral": (1.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0, 0.0)}
LATERAL = np.asarray((0, 2, 6))
WIDTH = 160
EDGES = np.array((0, 1, 2, 4, 8, 16, 30, 54, 94, 160))
OFFSET = IMU_OFFSET
DT = ACC_DT = 0.005
SPEED_SCALE = 0.0008
AGES = (2, 4, 8, 16, 24, 40, 64, 100, 150)
RATE_SCALE = np.array((0.02, 0.08, 0.08))
AXES = np.array(((1.0, 1.0), (1.0, -1.0)))


def features(samples, duty, n):
    current = samples[0]
    past = [(samples[lo:hi].mean(axis=0) - current) / STD for lo, hi in BINS[:n]]
    return np.concatenate(((current - CONSTANT) / STD, *past, duty / 0.05))


class Denoiser:
    def __init__(self, p, mask):
        self.depth = p["n"]
        self.history = deque(maxlen=BINS[self.depth - 1][1])
        self.weights = np.asarray(p["weights"])
        self.center = np.asarray(p["center"])
        self.norm = np.asarray(p["norm"])
        self.bias = np.asarray(p["bias"])
        self.neural = tuple(map(np.asarray, p.get("neural", ())))
        self.mask = np.asarray(MASKS[mask])

    def sample(self, tilt, gyro, accel, duty):
        measured = np.r_[tilt, gyro, accel]
        self.history.appendleft(measured)
        if len(self.history) < self.history.maxlen:
            return tilt, gyro, accel
        x = (
            features(np.asarray(self.history), duty, self.depth) - self.center
        ) / self.norm
        delta = x @ self.weights + self.bias
        if self.neural:
            w, b, z = self.neural
            delta += np.tanh(x @ w + b) @ z
        signal = measured + np.clip(delta, -4.5, 4.5) * STD * self.mask
        return signal[:2], signal[2:5], signal[5:]


def matrix(hist, n, mode):
    """The final row is the latest stock observation. No future samples are used."""
    signal = hist[:, :, :8]
    duty = hist[:, :, 8:10]
    encoder = hist[:, :, 10:12]
    voltage = hist[:, :, 12:14]
    recent = signal[:, -1, :]
    tilt, pitch = signal[:, :, 0], signal[:, :, 1]
    gx, gy, gz = signal[:, :, 2], signal[:, :, 3], signal[:, :, 4]
    gravity = 9.81 * np.sin(tilt) * np.cos(pitch)
    rotational_rate = gz * OFFSET[0] - gx * OFFSET[2]
    roll_rate = gx - (gy * np.sin(tilt) + gz * np.cos(tilt)) * np.tan(pitch)
    roll_integral = np.cumsum(DT * 0.5 * (roll_rate[:, 1:] + roll_rate[:, :-1]), axis=1)
    roll_integral = np.column_stack((np.zeros(len(hist)), roll_integral))
    transported = (
        tilt + roll_integral[:, -1, None] - roll_integral - tilt[:, -1, None]
    ) / STD[0]
    a_residual = (signal[:, :, 6] - gravity) / STD[6]
    drift_rot = (rotational_rate[:, -1, None] - rotational_rate) / STD[6]
    ts = np.arange(WIDTH - 1, 0, -1) * DT
    # Mean residual body acceleration over the interval after subtracting the
    # measured change of IMU-lever velocity. The newest sample is not shifted.
    trapezoid = DT * 0.5 * (a_residual[:, 1:] + a_residual[:, :-1])
    integrated = np.cumsum(trapezoid[:, ::-1], axis=1)[:, ::-1]
    mean_accel = np.column_stack(
        ((integrated - drift_rot[:, :-1]) / ts, a_residual[:, -1])
    )
    constant = mode == "dc"
    parts = []
    for lo, hi in zip(EDGES[1 : n + 1], EDGES[2 : n + 2], strict=True):
        interior = slice(WIDTH - hi, WIDTH - lo)
        mean_signals = (signal[:, interior, :].mean(axis=1) - recent) / STD
        lateral = (
            transported[:, interior].mean(axis=1),
            mean_accel[:, interior].mean(axis=1),
        )
        if constant:
            parts.append(mean_signals)
            # Subtract the current specific force in the same frame so this
            # branch vanishes on constant measurements as well.
            parts.append(np.column_stack((lateral[0], lateral[1] - a_residual[:, -1])))
            continue

        def relative(rows):
            return rows[:, interior, :].mean(axis=1) - rows[:, -1, :]

        parts.append(mean_signals)
        parts.append(
            np.column_stack(
                (
                    lateral[0],
                    lateral[1],
                    relative(duty) * 20.0,
                    relative(encoder) * 0.25,
                    relative(voltage) * 20.0,
                )
            )
        )
    if not constant:
        parts.append(
            np.column_stack(
                (
                    recent / STD,
                    np.diff(duty[:, -1, :], axis=1) * 30.0,
                    np.diff(voltage[:, -1, :], axis=1) * 30.0,
                )
            )
        )
    return np.column_stack(parts)


def motion_features(sensors, state, mode):
    """Use only the IMU and motor history up to and including the write."""
    x = matrix(sensors, 7, mode)
    tilt, pitch = sensors[:, :, 0], sensors[:, :, 1]
    gyro = sensors[:, :, 2:5]
    accel = sensors[:, :, 5:8]
    gx, gy, gz = np.moveaxis(gyro, -1, 0)
    yaw_rate = (gy * np.sin(tilt) + gz * np.cos(tilt)) / np.cos(pitch)
    yaw_total = np.cumsum(0.5 * ACC_DT * (yaw_rate[:, :-1] + yaw_rate[:, 1:]), axis=1)
    yaw = np.column_stack((np.zeros(len(sensors)), yaw_total))
    yaw -= yaw[:, -1, None].copy()
    sy, cy = np.sin(yaw), np.cos(yaw)
    sr, cr = np.sin(tilt), np.cos(tilt)
    sp, cp = np.sin(pitch), np.cos(pitch)
    lateral = np.stack(
        (sy * cp, cy * cr - sy * sp * sr, -cy * sr - sy * sp * cr), axis=2
    )
    a = np.sum(lateral * accel, axis=2)
    lever = np.sum(lateral * np.cross(gyro, IMU_OFFSET), axis=2)
    integrated = np.cumsum(0.5 * ACC_DT * (a[:, :-1] + a[:, 1:]), axis=1)
    integrated = np.column_stack((np.zeros(len(sensors)), integrated))
    change = integrated[:, -1, None] - integrated[:, -1 - np.asarray(AGES)]
    correction = lever[:, -1, None] - lever[:, -1 - np.asarray(AGES)]
    v = state[:, 0:2] / SPEED_SCALE
    rates = state[:, 2:5] / np.array((0.02, 0.08, 0.08))
    orientations = state[:, 5:7] / np.array((0.003, 0.030))
    return np.column_stack(
        (x, v, rates, orientations, (change - correction) / SPEED_SCALE)
    )


class LearnedVelocity:
    def __init__(self, profile, strength, ball_share=0.0):
        self.profile = profile
        self.strength = strength
        self.ball_share = ball_share
        self.center = np.asarray(profile["center"])
        self.norm = np.asarray(profile["norm"])
        self.gain = np.asarray(profile["coeff"])
        self.bias = np.asarray(profile["bias"])
        self.neural = tuple(map(np.asarray, profile.get("neural", ())))
        self.raw = deque(maxlen=WIDTH)
        self.delta = np.zeros(3)
        self.pending = np.zeros(3)

    def store(self, imu, duty, angles, voltage):
        self.raw.append(np.concatenate((*imu, duty, angles, voltage)))

    def correct(self, c, elapsed, enabled=1.0):
        shadow = c.velocity - self.delta
        c.velocity[:] = shadow
        self.pending.fill(0.0)
        if len(self.raw) < self.raw.maxlen or enabled == 0.0:
            return
        lateral = np.array((-math.sin(c.heading), math.cos(c.heading), 0.0))
        prior = float(lateral @ shadow)
        ball_prior = (
            0.0
            if c.last_ball_velocity is None
            else float(lateral @ (c.last_ball_velocity - self.delta))
        )
        state = np.r_[prior, ball_prior, c.last_gyro, c.last_tilt]
        feature = motion_features(
            np.asarray(self.raw)[None, :, :], state[None, :], self.profile["mode"]
        )[0]
        x = (feature - self.center) / self.norm
        out = x @ self.gain + self.bias
        if self.neural:
            w, b, z = self.neural
            out += np.tanh(x @ w + b) @ z
        roll, pitch = c.last_tilt
        gx, gy, gz = c.last_gyro
        roll_rate = gx - (gy * math.sin(roll) + gz * math.cos(roll)) * math.tan(pitch)
        projected = max(abs(roll), abs(roll + 0.09 * roll_rate))
        available = float(
            np.clip((math.radians(0.78) - projected) / math.radians(0.42), 0.0, 1.0)
        )
        ramp = float(np.clip((elapsed - 0.04) / 0.5, 0.0, 1.0))
        correction = float(
            np.clip(
                ((1.0 - self.ball_share) * out[0] + self.ball_share * out[1])
                * SPEED_SCALE,
                -0.005,
                0.005,
            )
        )
        self.pending[:] = (
            lateral * correction * available * ramp * self.strength * enabled
        )
        c.velocity += self.pending

    def committed(self, c):
        # The stock observer multiplies its old velocity by alpha at each write.
        self.delta[:] = c.alpha * self.pending


class Estimate:
    def __init__(self, p, mix, adaptive=False):
        self.mode = p["mode"]
        self.n = p["n"]
        self.center = np.asarray(p["center"])
        self.norm = np.asarray(p["norm"])
        self.bias = np.asarray(p["bias"])
        self.weights = np.asarray(p["weights"])
        self.neural = tuple(map(np.asarray, p.get("neural", ())))
        self.ring = deque(maxlen=WIDTH)
        self.mix = np.asarray(mix)
        self.adaptive = adaptive
        self.prev_roll_rate = None
        self.variance = 0.0

    def update(self, tilt, gyro, accel, duty, angles, voltage, enabled=True):
        measured = np.r_[tilt, gyro, accel]
        ramp = 1.0
        if self.adaptive:
            roll, pitch = tilt
            gx, gy, gz = gyro
            rate = gx - (gy * math.sin(roll) + gz * math.cos(roll)) * math.tan(pitch)
            if self.prev_roll_rate is not None:
                last_roll, last_rate = self.prev_roll_rate
                error = roll - last_roll - 0.0025 * (rate + last_rate)
                self.variance += 0.05 * (error**2 - self.variance)
            self.prev_roll_rate = (roll, rate)
            ramp = float(
                np.clip((math.sqrt(self.variance) - 0.00024) / 0.00034, 0.0, 1.0)
            )
        self.ring.append(np.r_[measured, duty, angles, voltage])
        if not enabled or len(self.ring) < self.ring.maxlen or ramp == 0.0:
            return tilt, gyro, accel
        raw = matrix(np.asarray(self.ring)[None, :, :], self.n, self.mode)[0]
        x = (raw - self.center) / self.norm
        delta = x @ self.weights + self.bias
        if self.neural:
            w, b, z = self.neural
            delta += np.tanh(x @ w + b) @ z
        measured[LATERAL] += np.clip(delta, -4.5, 4.5) * STD[LATERAL] * self.mix * ramp
        return measured[:2], measured[2:5], measured[5:]


class Trim:
    def __init__(self, profile, amplitude, mean_cap, turn_cap):
        self.kernel = np.asarray(profile["coeff"])
        self.samples = deque(maxlen=self.kernel.shape[-1])
        self.cap = np.array((mean_cap, turn_cap))
        self.amplitude = amplitude

    def apply(self, request, gyro, tilt, age, enabled=1.0):
        self.samples.appendleft(np.asarray(gyro) / RATE_SCALE)
        if len(self.samples) < self.samples.maxlen:
            return request
        roll, pitch = tilt
        gx, gy, gz = gyro
        rate = gx - (gy * math.sin(roll) + gz * math.cos(roll)) * math.tan(pitch)
        projected = max(abs(roll), abs(roll + 0.09 * rate))
        blend = float(
            np.clip((math.radians(0.65) - projected) / math.radians(0.35), 0.0, 1.0)
        )
        ramp = float(np.clip((age - 0.05) / 0.55, 0.0, 1.0))
        u = np.einsum("ast,ts->a", self.kernel, np.asarray(self.samples))
        addition = (
            np.clip(self.amplitude * u, -self.cap, self.cap) * blend * ramp * enabled
        )
        return request + addition @ AXES


class FastTrim:
    def __init__(self, profile):
        self.coefficients = np.asarray(profile["coeff"])
        self.samples = deque(maxlen=self.coefficients.shape[-1])
        self.cap = np.asarray(profile["cap"])
        self.strength = profile["strength"]
        self.neutral = profile["neutral"]
        self.min_yaw = profile["min_yaw"]

    def store(self, gyro):
        self.samples.appendleft(np.asarray(gyro) / RATE_SCALE)

    def apply(self, target, gyro, tilt, age, enabled=1.0):
        if age < 0.60 or len(self.samples) < self.samples.maxlen or enabled == 0.0:
            return target
        roll, pitch = tilt
        gx, gy, gz = gyro
        rate = gx - (gy * math.sin(roll) + gz * math.cos(roll)) * math.tan(pitch)
        projected = max(abs(roll), abs(roll + 0.09 * rate))
        margin = float(
            np.clip(
                (math.radians(self.neutral) - projected) / math.radians(0.34), 0.0, 1.0
            )
        )
        if margin <= 0.0:
            return target
        history = np.asarray(self.samples)
        # The short RMS gate can leave this correction inactive during a quiet interval.
        intensity = float(np.sqrt(np.mean(history[:8, 2] ** 2))) * RATE_SCALE[2]
        yaw_factor = (
            float(np.clip((intensity - self.min_yaw) / 0.027, 0.0, 1.0))
            if self.min_yaw
            else 1.0
        )
        out = np.einsum("ast,ts->a", self.coefficients, history) * self.strength
        out = np.clip(out, -self.cap, self.cap) * enabled * margin * yaw_factor
        return target + out @ AXES


class Confidence:
    """Track rapid tilt innovation to preserve quiet noise-free measurements."""

    def __init__(self):
        self.var = 0.0
        self.last = None

    def update(self, tilt, gyro):
        roll, pitch = tilt
        gx, gy, gz = gyro
        rate = gx - (gy * math.sin(roll) + gz * math.cos(roll)) * math.tan(pitch)
        if self.last is not None:
            old_roll, old_rate = self.last
            error = roll - old_roll - 0.0025 * (rate + old_rate)
            self.var += 0.05 * (error**2 - self.var)
        self.last = (roll, rate)
        return float(np.clip((math.sqrt(self.var) - 0.00024) / 0.00034, 0.0, 1.0))


class YawPeakGuard:
    """Apply a bounded differential correction to rising yaw during holds."""

    lookahead_s = 0.025
    onset_rad_s = 0.053
    gain = 0.32

    def __init__(self):
        self.rate = None
        self.acceleration = 0.0
        self.correction = 0.0

    def sample(self, yaw_rate):
        previous = yaw_rate if self.rate is None else self.rate
        self.rate = previous + 0.38 * (yaw_rate - previous)
        self.acceleration += 0.35 * ((self.rate - previous) / DT - self.acceleration)

    def forecast(self, target, tilt, gyro):
        return self.rate + self.lookahead_s * self.acceleration

    def apply(self, target, tilt, gyro, holding):
        if not holding or self.rate is None:
            self.correction = 0.0
            return target

        forecast = self.forecast(target, tilt, gyro)
        bump = 0.0
        if (
            abs(self.rate) > 0.025
            and forecast * self.rate > 0.0
            and abs(forecast) > self.onset_rad_s
        ):
            roll, pitch = tilt
            gx, gy, gz = gyro
            roll_rate = gx - (gy * np.sin(roll) + gz * np.cos(roll)) * np.tan(pitch)
            lean = abs(roll + 0.09 * roll_rate)
            authority = float(
                np.clip((np.deg2rad(0.74) - lean) / np.deg2rad(0.35), 0.0, 1.0)
            )
            excess = forecast - np.copysign(self.onset_rad_s, forecast)
            bump = float(np.clip(self.gain * excess, -0.014, 0.014)) * authority
        self.correction = 0.25 * self.correction + 0.75 * bump
        return target + self.correction * AXES[1]


def oracle_motor_duty(controller, raw_duty, delta, limit):
    """Apply half of the ideal motor *change*, preserving the live observer state."""
    shadow = copy(controller)
    shadow.state = controller.state.copy()
    original_request = shadow._stop_command()
    entered = controller.alpha * delta
    shadow.velocity = controller.velocity + entered
    shadow.last_ball_velocity = controller.last_ball_velocity + entered
    shadow.position = controller.position + 0.5 * WRITE_DT * entered
    correction = 0.5 * ((shadow._stop_command() - original_request) @ AXES)
    bounded_teacher = np.clip(raw_duty + correction @ AXES, -limit, limit)
    bounded_original = np.clip(raw_duty, -limit, limit)
    bounded_components = 0.5 * ((bounded_teacher - bounded_original) @ AXES)
    return raw_duty + 0.5 * (bounded_components @ AXES)


def run(
    params,
    gain,
    angle,
    dt,
    seed,
    noisy,
    mode,
    config,
    turns,
    first_pause_only=False,
    diagnostic_teacher=False,
    *,
    route=None,
    hold_seconds=30.0,
    ball_properties=None,
    motor_scale=1.0,
    yaw_peak_guard=False,
    yaw_guard_factory=None,
    learned_wheel_rate=False,
    wheel_rate_common_fraction=1.0,
    encoder_recentering=False,
    trace=None,
):
    base = course.CourseFeedback
    if route is None:
        route = course.PausedCourse(course.AlternatingCourse(turns, angle), 10.0)
    spans = [(s, e) for s, e, _ in route.pause_windows] + [
        (route.stop_s, route.stop_s + (hold_seconds + 0.01))
    ]
    checkpoint = json.loads(course.COURSE_CHECKPOINT.read_text())

    class EstimatedCourse(base):
        def __init__(self, trial, *args, **kwargs):
            super().__init__(trial, *args, **kwargs)
            self.trial = trial
            self.preprocessor = Denoiser(config["early_filter"], "lateral")
            self.gate = Confidence()
            self.velocity_estimator = LearnedVelocity(params, gain)
            self.confidence = 0.0
            self.fast_trim = FastTrim(config["fast"]) if "fast" in config else None
            self.yaw_peak_guard = (
                yaw_guard_factory(trial)
                if yaw_guard_factory
                else (YawPeakGuard() if yaw_peak_guard else None)
            )
            self.wheel_estimator = (
                LearnedWheelRate(wheel_rate_common_fraction)
                if learned_wheel_rate
                else None
            )
            self.encoder_recentering = (
                EncoderRecentering() if encoder_recentering else None
            )
            self.original_brake = self.brake_gains.copy()
            self.tuned = config.get("tuned", {})
            self.tuned_brake = self.tuned.get("brake", {})
            if "imu_profile" in config:
                self.enhanced = Estimate(config["imu_profile"], (1.0, 1.0, 1.0))
            else:
                self.enhanced = None
            if "trim_profile" in config:
                self.trim = Trim(config["trim_profile"], *config["trim_settings"])
            else:
                self.trim = None

        def _measure_wheel_rate(self, encoder_degrees):
            raw_rate = super()._measure_wheel_rate(encoder_degrees)
            estimator = getattr(self, "wheel_estimator", None)
            if estimator is None:
                return raw_rate
            return estimator.apply(self, encoder_degrees, raw_rate)

        def sample(self, tilt, gyro, accel):
            guard = getattr(self, "yaw_peak_guard", None)
            if guard is not None:
                guard.sample(gyro[2])
            t = self.trial.drive.tick_ms * SHIELD_DT
            self.confidence = self.gate.update(tilt, gyro)
            hold = any(s <= t < e for s, e in spans)
            raw = (tilt, gyro, accel)
            if hold and self.confidence > 0.0:
                other = self.preprocessor.sample(*raw, self.trial.drive.duty)
                selected = tuple(
                    np.asarray(x) + self.confidence * (np.asarray(y) - np.asarray(x))
                    for x, y in zip(raw, other, strict=True)
                )
            else:
                self.preprocessor.history.appendleft(np.concatenate(raw))
                selected = raw
            drive = self.trial.drive
            d = self.trial.data
            enc = np.rint(np.rad2deg(d.qpos[self.trial.wheel_angles]))
            self.velocity_estimator.store(raw, drive.duty, enc, drive.voltage)
            if self.enhanced is not None:
                refined = self.enhanced.update(*raw, drive.duty, enc, drive.voltage)
                if hold and self.confidence > 0.0:
                    combined = np.concatenate(selected)
                    delta = np.concatenate(refined) - combined
                    combined[[0, 2]] += (
                        config["imu_mix"] * self.confidence * delta[[0, 2]]
                    )
                    selected = (combined[:2], combined[2:5], combined[5:])
            if self.fast_trim is not None:
                self.fast_trim.store(selected[1])
            return super().sample(*selected)

        def command_on_course(self, encoder, drive, elapsed):
            window = next(
                (
                    (j, elapsed - s)
                    for j, (s, e) in enumerate(spans)
                    if s <= elapsed < e
                ),
                None,
            )
            age = None if window is None else window[1]
            if self.tuned:
                mix = self.confidence * (
                    min(1.0, age / 0.60) if age is not None else 0.0
                )
                for key, value in self.tuned_brake.items():
                    original = self.original_brake[key]
                    self.brake_gains[key] = original + mix * (value - original)
                self.velocity_estimator.strength = gain * (
                    1.0 + mix * (self.tuned["velocity_scale"] - 1.0)
                )
                if self.trim is not None:
                    self.trim.amplitude = config["trim_settings"][0] * (
                        1.0 + mix * (self.tuned["trim_scale"] - 1.0)
                    )
            if age is not None and age >= WIDTH * 0.005:
                self.velocity_estimator.correct(self, age, enabled=self.confidence)
            else:
                self.velocity_estimator.correct(self, 0.0, enabled=0.0)
            delta = None
            if diagnostic_teacher and age is not None and age >= 0.80:
                lateral = np.array(
                    (-math.sin(self.heading), math.cos(self.heading), 0.0)
                )
                delta = ((self.trial.data.qvel[:3] - self.velocity) @ lateral) * lateral
            raw = super().command_on_course(encoder, drive, elapsed)
            self.velocity_estimator.committed(self)
            if self.trim is not None:
                raw = self.trim.apply(
                    raw,
                    self.last_gyro,
                    self.last_tilt,
                    age or 0.0,
                    enabled=self.confidence if age is not None else 0.0,
                )
            if self.fast_trim is not None:
                raw = self.fast_trim.apply(
                    raw,
                    self.last_gyro,
                    self.last_tilt,
                    age or 0.0,
                    enabled=self.confidence if age is not None else 0.0,
                )
            if delta is not None:
                raw = oracle_motor_duty(self, raw, delta, drive.duty_limit)
            guard = getattr(self, "yaw_peak_guard", None)
            if guard is not None:
                raw = guard.apply(
                    raw, self.last_tilt, self.last_gyro, self.stop_anchor is not None
                )
            recentering = getattr(self, "encoder_recentering", None)
            if recentering is not None:
                raw = recentering.apply(raw, encoder, self, drive.tick_ms)
            return raw

    course.CourseFeedback = EstimatedCourse if mode != "baseline" else base
    try:
        report = course.replay(
            route,
            checkpoint,
            dt=dt,
            stop_window_s=spans[0][1] + 0.05 - route.stop_s
            if first_pause_only
            else hold_seconds,
            imu_noise=NOISE if noisy else (0.0, 0.0, 0.0),
            noise_seed=seed,
            ball_properties=ball_properties,
            motor_scale=motor_scale,
            trace=trace,
        )
    finally:
        course.CourseFeedback = base
    return report


def main():
    options = argparse.ArgumentParser(description=__doc__)
    options.add_argument("--turn", choices=("left", "right"), default="left")
    options.add_argument("--turns", type=int, default=3)
    options.add_argument("--dt", type=float, choices=(0.001, 0.0005), default=0.001)
    options.add_argument("--route-seed", type=int, help="use a seeded randomized route")
    options.add_argument(
        "--pause-every",
        type=int,
        default=1,
        help="stop after this many randomized turns",
    )
    options.add_argument("--pause-seconds", type=float, default=10.0)
    options.add_argument("--hold-seconds", type=float, default=30.0)
    options.add_argument(
        "--diameter",
        type=int,
        default=INFLATABLE.diameter_mm,
        help="ball diameter in mm",
    )
    options.add_argument(
        "--mass", type=float, default=INFLATABLE.mass_kg, help="ball mass in kg"
    )
    options.add_argument("--noise-seed", type=int, default=576644)
    options.add_argument(
        "--contact-time-s", type=float, default=INFLATABLE.contact_time_s
    )
    options.add_argument(
        "--contact-damping-ratio", type=float, default=INFLATABLE.contact_damping_ratio
    )
    options.add_argument("--motor-scale", type=float, default=1.0)
    options.add_argument("--clean", action="store_true")
    options.add_argument(
        "--trace",
        action="store_true",
        help="save the trajectory at motor write timestamps",
    )
    options.add_argument(
        "--first-pause-only",
        action="store_true",
        help="end this diagnostic after the first pause",
    )
    options.add_argument(
        "--controller",
        choices=(
            "fit-1-19",
            "combined-center",
            "fuse-shape",
            "baseline",
            "fast-yaw",
            "fast-roll-yaw",
        ),
        default="fit-1-19",
    )
    options.add_argument(
        "--diagnostic-teacher",
        action="store_true",
        help="apply half the motor correction computed from simulator lateral velocity",
    )
    options.add_argument(
        "--yaw-peak-guard",
        action="store_true",
        help="apply the experimental stock-gyro peak correction during stopped holds",
    )
    options.add_argument(
        "--learned-wheel-rate",
        action="store_true",
        help="apply the experimental wheel-rate estimate during settled holds",
    )
    options.add_argument(
        "--wheel-rate-common-fraction",
        type=float,
        help="retain this fraction of the learned mean wheel-rate correction",
    )
    options.add_argument(
        "--encoder-recentering",
        action="store_true",
        help="use a bounded encoder-position correction during stopped holds",
    )
    options.add_argument("--out", type=Path, required=True)
    args = options.parse_args()
    if args.turns < 2:
        options.error("replay requires at least two turns")
    if args.pause_every < 1:
        options.error("pause frequency must be positive")
    if (
        any(
            not math.isfinite(value) or value <= 0.0
            for value in (
                args.pause_seconds,
                args.hold_seconds,
                args.mass,
                args.contact_time_s,
                args.contact_damping_ratio,
                args.motor_scale,
            )
        )
        or args.diameter <= 0
    ):
        options.error(
            "durations, ball properties and motor scale must be finite and positive"
        )
    if args.route_seed is not None and args.route_seed < 0:
        options.error("route seed must be nonnegative")
    if (
        args.route_seed is not None
        and args.first_pause_only
        and args.pause_every >= args.turns
    ):
        options.error("first-pause diagnostic requires an intermediate pause")
    if args.diagnostic_teacher and args.controller == "baseline":
        options.error(
            "the motor teacher diagnostic requires a stopped-feedback checkpoint"
        )
    if args.yaw_peak_guard and args.controller == "baseline":
        options.error(
            "the experimental yaw guard requires a stopped-feedback checkpoint"
        )
    if args.learned_wheel_rate and args.controller == "baseline":
        options.error(
            "the experimental wheel estimator requires a stopped-feedback checkpoint"
        )
    if args.encoder_recentering and args.controller == "baseline":
        options.error(
            "experimental encoder recentering requires a stopped-feedback checkpoint"
        )
    common_fraction = args.wheel_rate_common_fraction
    if common_fraction is None:
        common_fraction = 1.0
    elif not args.learned_wheel_rate or not 0 <= common_fraction <= 1:
        options.error(
            "--wheel-rate-common-fraction must be between zero and one and requires "
            "--learned-wheel-rate"
        )
    weights = json.loads(CHECKPOINT_PATH.read_text())
    config = dict(weights["configuration"], early_filter=weights["early_filter"])
    fast = weights.get("fast_profiles", {}).get(args.controller)
    tuning_name = "combined-center" if fast is not None else args.controller
    tuning = next(
        (x for x in weights["tuned_candidates"] if x["name"] == tuning_name), None
    )
    if fast is not None:
        config = dict(config, fast=fast)
    if tuning is not None:
        config = dict(config, tuned=tuning)
    angle = 90.0 if args.turn == "left" else -90.0
    if args.route_seed is None:
        route = course.PausedCourse(
            course.AlternatingCourse(args.turns, angle), args.pause_seconds
        )
    else:
        commands = RandomizedCourse(args.route_seed, args.turns)
        route = RandomizedPausedCourse(commands, args.pause_seconds, args.pause_every)
    args.out.mkdir(parents=True, exist_ok=False)
    trace_file = (args.out / "trace.jsonl").open("w") if args.trace else nullcontext()
    with trace_file as trace:
        report = run(
            weights["lateral_velocity"],
            weights["lateral_velocity_gain"],
            angle,
            args.dt,
            args.noise_seed,
            not args.clean,
            args.controller,
            config,
            args.turns,
            args.first_pause_only,
            args.diagnostic_teacher,
            route=route,
            hold_seconds=args.hold_seconds,
            ball_properties=dict(
                diameter_mm=args.diameter,
                mass_kg=args.mass,
                contact_time_s=args.contact_time_s,
                contact_damping_ratio=args.contact_damping_ratio,
            ),
            motor_scale=args.motor_scale,
            yaw_peak_guard=args.yaw_peak_guard,
            learned_wheel_rate=args.learned_wheel_rate,
            wheel_rate_common_fraction=common_fraction,
            encoder_recentering=args.encoder_recentering,
            trace=trace,
        )
    if args.route_seed is not None:
        report.update(
            route_seed=args.route_seed,
            segments=commands.turns,
            segment_speed_mps=commands.speeds,
        )
    if args.first_pause_only:
        report["scope"] = "first_pause_diagnostic"
    if args.yaw_peak_guard:
        report["yaw_peak_guard"] = "peak-early"
    if args.learned_wheel_rate:
        report["learned_wheel_rate"] = "wheel-smooth-free"
        report["wheel_rate_common_fraction"] = common_fraction
    if args.encoder_recentering:
        report["encoder_recentering"] = {
            "gain_per_m": ENCODER_RECENTER_GAIN,
            "duty_adjustment_cap": ENCODER_RECENTER_DUTY,
        }
    if args.diagnostic_teacher:
        report["diagnostic_motor_teacher"] = {
            "action_gain": 0.5,
            "requires_simulator_lateral_velocity": True,
        }
    course.write_report(args.out / "course.json", report)
    print(json.dumps(report, indent=2))


if __name__ == "__main__":
    main()
