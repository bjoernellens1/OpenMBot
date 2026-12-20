"""Sensor-driven body command shaping for the Gazebo controller bench."""

from dataclasses import dataclass, fields
import json
import math
from pathlib import Path

from openmbot.model.mbot2_spec import WHEEL_RADIUS_M, WHEEL_TRACK_M


def clamp(value, lo, hi):
    return min(max(value, lo), hi)


@dataclass(frozen=True)
class DriveTuning:
    acceleration: float = 1.8      # m/s²
    deceleration: float = 2.8      # m/s² during a change of direction
    jerk: float = 12.0            # m/s³
    lateral_acceleration: float = 1.35
    yaw_acceleration: float = 24.0
    yaw_gain: float = 0.32
    heading_gain: float = 1.3
    slip_acceleration: float = 2.1
    feedback: bool = True
    adaptive_grip: bool = False
    grip_reduction: float = 0.78
    traction_fp32: bool = False
    traction_fp32_direct: bool = False

    def __post_init__(self):
        flags = {"feedback", "adaptive_grip", "traction_fp32", "traction_fp32_direct"}
        if any(type(getattr(self, flag)) is not bool for flag in flags):
            raise ValueError("boolean tuning flags must be bool")
        if (self.adaptive_grip or self.traction_fp32) and not self.feedback:
            raise ValueError("adaptive grip / traction_fp32 requires sensor feedback")
        bounded = flags | {"grip_reduction"}
        values = (getattr(self, field.name) for field in fields(self) if field.name not in bounded)
        if any(not math.isfinite(value) or value <= 0.0 for value in values):
            raise ValueError("drive tuning values must be finite and positive")
        if not 0.0 <= self.grip_reduction <= 1.0:
            raise ValueError("grip reduction must be in [0, 1]")


def load_profile(setting):
    if setting == "direct":
        return None
    if setting == "profile":
        return DriveTuning(feedback=False)
    if setting == "compensated":
        return DriveTuning()
    if setting == "adaptive-grip":
        return DriveTuning(acceleration=2.6, yaw_acceleration=50.0, yaw_gain=0.58, adaptive_grip=True)
    if setting == "traction-fp32":
        return DriveTuning(acceleration=2.6, yaw_acceleration=50.0, yaw_gain=0.58, traction_fp32=True)
    if setting == "traction-fp32-direct":
        return DriveTuning(acceleration=2.6, yaw_acceleration=50.0, yaw_gain=0.58,
                           traction_fp32=True, traction_fp32_direct=True)
    return DriveTuning(**json.loads(Path(setting).read_text()))


class DriveController:
    """Bounded profile and feedback; inputs are timestamped Gazebo sensor samples."""

    period_s = 0.020

    def __init__(self, tuning, *, turn=None):
        self.tuning = tuning
        self.turn = turn
        self.last = None
        self.linear = self.acceleration = self.yaw = 0.0
        self.pitch = 0.0
        self.pitch_ready = False
        self.wheel_t = None
        self.wheel_speed = self.wheel_acceleration = 0.0
        self.slip = 0.0
        self.body_acceleration = 0.0
        self.grip_cap = tuning.acceleration
        self.heading_error = 0.0
        self.fp32_tracker = None
        if tuning.traction_fp32:
            from firmware.core.traction_fp32 import TractionStateTracker
            self.fp32_tracker = TractionStateTracker(track_m=WHEEL_TRACK_M)

    def update(self, now, linear, yaw_rate, imu, wheels, sonar):
        immediate_stop = linear == yaw_rate == 0.0 and (self.linear != 0.0 or self.yaw != 0.0)
        if self.last is not None and now - self.last < self.period_s - 1e-8 and not immediate_stop:
            return None
        dt = self.period_s if self.last is None else min(now - self.last, 0.05)
        self.last = now
        tuning = self.tuning
        tip = 0.0
        traction_residual = 0.0
        range_limited = False

        if tuning.feedback:
            if imu is None or wheels is None or now - imu[0] > 0.065 or now - wheels[0] > 0.085:
                self.linear = self.acceleration = self.yaw = 0.0
                self.wheel_t = None
                self.pitch_ready = False
                self.heading_error = 0.0
                if self.turn is not None:
                    self.turn.reset()
                if self.fp32_tracker is not None:
                    self.fp32_tracker.reset()
                self.body_acceleration = 0.0
                # A stale stream cannot justify accelerating the next burst.
                if tuning.adaptive_grip:
                    self.grip_cap = min(self.grip_cap, 0.85)
                    self.slip = 0.0
                return 0.0, 0.0, {"stale": True}
            accel, gyro = imu[1]
            wheel_t, pair = wheels
            left, right = (wheel[1] * WHEEL_RADIUS_M for wheel in pair)
            wheel_speed = (left + right) * 0.5
            if self.wheel_t is None:
                self.wheel_t, self.wheel_speed = wheel_t, wheel_speed
                self.wheel_acceleration = 0.0
            elif wheel_t > self.wheel_t:
                elapsed = wheel_t - self.wheel_t
                measured = (wheel_speed - self.wheel_speed) / elapsed
                self.wheel_acceleration += elapsed / (0.055 + elapsed) * (measured - self.wheel_acceleration)
                self.wheel_t, self.wheel_speed = wheel_t, wheel_speed

            # FLU IMU, with positive nose-up pitch opposite to the body +Y gyro.
            measured_pitch = math.atan2(accel[0], math.hypot(accel[1], accel[2]))
            if not self.pitch_ready:
                self.pitch = measured_pitch
                self.pitch_ready = True
            self.pitch -= gyro[1] * dt
            if abs(self.wheel_acceleration) < 0.45 and abs(math.hypot(*accel) - 9.81) < 0.6:
                self.pitch += dt / (0.36 + dt) * (measured_pitch - self.pitch)
            forward_accel = accel[0] - 9.81 * math.sin(self.pitch)
            if self.fp32_tracker is not None:
                # Zero-shot MuJoCo-distilled TC4_tiny_6h (320 B) traction modulator on real Gazebo IMU+encoders
                v_mod, w_mod, sv, sw, _ = self.fp32_tracker.step(
                    linear, yaw_rate, left, right,
                    forward_accel, accel[1], gyro[2],
                    imu_hf_vib=0.0, mic_hf_ratio=0.0, dt=dt,
                )
                if tuning.traction_fp32_direct:
                    self.linear = 0.0 if linear == 0.0 else v_mod
                    self.yaw = 0.0 if yaw_rate == 0.0 else w_mod
                    return self.linear, self.yaw, {
                        "scale_v": sv, "scale_w": sw, "pitch_rad": self.pitch,
                        "wheel_accel_m_s2": self.wheel_acceleration,
                        "body_accel_m_s2": forward_accel,
                    }
                linear, yaw_rate = v_mod, w_mod
            yaw_error = yaw_rate - gyro[2]
            turn_slip = abs((right - left) / WHEEL_TRACK_M - gyro[2])
            self.body_acceleration += dt / (0.055 + dt) * (forward_accel - self.body_acceleration)
            if tuning.adaptive_grip:
                # The acceleration signals use comparable bandwidth. Only
                # excess tread acceleration in the requested direction lowers
                # the budget. A hard stop has its own separate path.
                traction_residual = math.copysign(1.0, linear) * (self.wheel_acceleration - self.body_acceleration)
                demand = max((traction_residual - 0.85) / 2.0, (turn_slip - 0.70) / 1.65)
            else:
                traction_residual = self.wheel_acceleration - forward_accel
                demand = max(abs(traction_residual) / tuning.slip_acceleration, turn_slip / 1.65) - 1.0
            # A large yaw residual during a requested spin is not evidence
            # for reducing the straight-line acceleration budget.
            slip_target = clamp(demand, 0.0, 1.0) if abs(linear) >= 0.08 else 0.0
            response = 0.055 if slip_target > self.slip else 0.25
            self.slip += dt / (response + dt) * (slip_target - self.slip)
            tip = clamp((abs(self.pitch) + abs(gyro[1]) * 0.085 - 0.16) / 0.25, 0.0, 1.0)
            if tuning.adaptive_grip:
                min_cap = min(0.65, tuning.acceleration)
                target_cap = max(min_cap, tuning.acceleration * (1.0 - tuning.grip_reduction * self.slip)
                                 * (1.0 - 0.78 * tip))
                if target_cap < self.grip_cap:
                    self.grip_cap += dt / (0.08 + dt) * (target_cap - self.grip_cap)
                else:
                    self.grip_cap = min(target_cap, self.grip_cap + 0.90 * dt)
            linear *= 1.0 - 0.32 * self.slip - 0.48 * tip
            if self.turn is not None:
                yaw_rate = self.turn.update(now, linear, yaw_rate, dt, imu, wheel_speed)
            elif yaw_rate == 0.0 and abs(linear) >= 0.08:
                self.heading_error = clamp(self.heading_error + gyro[2] * dt, -0.45, 0.45)
                yaw_rate = clamp(tuning.yaw_gain * yaw_error - tuning.heading_gain * self.heading_error,
                                 -0.65, 0.65)
            else:
                self.heading_error = 0.0
                if yaw_rate != 0.0:
                    yaw_rate = clamp(yaw_rate + clamp(tuning.yaw_gain * yaw_error, -0.5, 0.5), -4.0, 4.0)
            if linear > 0.0 and sonar is not None and now - sonar[0] <= 0.13 and sonar[1] is not None:
                if abs(self.pitch) < 0.19 and abs(gyro[2]) < 0.65 and abs(yaw_rate) < 0.65:
                    cap = math.sqrt(2.0 * 1.05 * max(0.0, sonar[1] - 0.17))
                    range_limited = linear > cap
                    linear = min(linear, cap)
                    if cap == 0.0:
                        self.linear = self.acceleration = 0.0

        # A corner reduces the forward speed budget before the two wheel
        # setpoints are mixed. A zero command still reaches the shield directly.
        if yaw_rate:
            linear = clamp(linear, -tuning.lateral_acceleration / abs(yaw_rate),
                           tuning.lateral_acceleration / abs(yaw_rate))
        forward_limit = (self.grip_cap if tuning.adaptive_grip else
                         tuning.acceleration * (1.0 - 0.45 * max(self.slip, tip)))
        if linear == yaw_rate == 0.0:
            self.linear = self.acceleration = self.yaw = 0.0
        else:
            decelerating = self.linear * linear < 0.0 or abs(linear) < abs(self.linear)
            limit = tuning.deceleration if decelerating else forward_limit
            error = linear - self.linear
            desired = clamp(error / dt, -limit, limit)
            self.acceleration += clamp(desired - self.acceleration, -tuning.jerk * dt, tuning.jerk * dt)
            step = self.acceleration * dt
            if step * error > 0.0 and abs(step) >= abs(error):
                self.linear, self.acceleration = linear, 0.0
            else:
                self.linear += step
            self.yaw += clamp(yaw_rate - self.yaw, -tuning.yaw_acceleration * dt, tuning.yaw_acceleration * dt)
        return self.linear, self.yaw, {
            "slip": self.slip, "tip": tip, "pitch_rad": self.pitch, "range_limited": range_limited,
            "profile_accel_m_s2": self.acceleration, "wheel_accel_m_s2": self.wheel_acceleration,
            "body_accel_m_s2": self.body_acceleration, "traction_residual_m_s2": traction_residual,
            "acceleration_cap_m_s2": forward_limit,
        }
