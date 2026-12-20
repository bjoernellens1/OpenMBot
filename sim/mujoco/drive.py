"""50 Hz motor interface above a 1 kHz shield and geared DC plant model."""
from dataclasses import dataclass
import math

import numpy as np


@dataclass(frozen=True)
class MotorPlant:
    """Stand calibration below 23% duty and explicit assumptions beyond it."""

    low_duty_rpm: tuple = (216.01, 224.21)  # Fit to first 20 packets of the lifted-wheel PWM trace.
    voltage_lag_s: tuple = (.02401, .01645)
    delay_ms: tuple = (0, 10)
    free_speed_rpm: float = 350.0           # Nameplate, not a loaded speed measurement.
    stall_torque_nm: float = .145          # Prior used by the Gazebo motor model.
    brake_torque_nm: float = .115
    coast_damping: float = .002            # Under-resolved in stand measurements.
    duty_limit: float = 1.0

    def __post_init__(self):
        if any(len(x) != 2 for x in (self.low_duty_rpm, self.voltage_lag_s, self.delay_ms)):
            raise ValueError("Both wheels need separate speed gains, lag and delay")
        positive = (*self.low_duty_rpm, *self.voltage_lag_s,
                    self.free_speed_rpm, self.stall_torque_nm, self.brake_torque_nm)
        if not all(math.isfinite(x) and x > 0 for x in positive):
            raise ValueError("Motor speeds, torques and lag must be positive and finite")
        if any(not isinstance(x, int) or not 0 <= x < 20 for x in self.delay_ms):
            raise ValueError("Delay must be a whole number of milliseconds from 0 to 19")
        if not math.isfinite(self.coast_damping) or self.coast_damping < 0 or not 0 < self.duty_limit <= 1:
            raise ValueError("Motor damping must be nonnegative and duty must be in (0, 1]")


class ShieldDrive:
    """Raw-duty or the bench velocity controller with encoder quantization and expiry."""

    def __init__(self, plant, mode="raw"):
        if mode not in ("raw", "velocity"):
            raise ValueError("Motor mode must be raw or velocity")
        self.plant = plant
        self.mode = mode
        self.encoder_limit_rpm = 45.
        self.duty_limit = min(.25, plant.duty_limit) if mode == "velocity" else plant.duty_limit
        self.free_speed = plant.free_speed_rpm * math.tau / 60
        self.low_fraction = np.asarray(plant.low_duty_rpm) / plant.free_speed_rpm
        self.high_fraction = (1. - .23*self.low_fraction) / .77
        self.lag = -np.expm1(-.001/np.array(plant.voltage_lag_s))
        self.delay = np.asarray(plant.delay_ms)
        self.reset((0., 0.))

    def reset(self, angle):
        self.target = np.zeros(2)
        self.duty = np.zeros(2)
        self.torque = np.zeros(2)
        self.voltage = np.zeros(2)
        self.trim = np.zeros(2)
        self.last_target = np.zeros(2)
        self.last_encoder = np.rint(np.rad2deg(angle))
        self.encoder_time = self.tick_ms = self.last_write_ms = 0
        self.brake_until = 0
        self.commands = np.zeros((20, 2))

    def command(self, action, angle):
        self.last_write_ms = self.tick_ms
        if self.mode == "raw":
            self.target[:] = np.clip(action, -self.duty_limit, self.duty_limit)
            return
        rpm = np.asarray(action) * self.encoder_limit_rpm
        enc = np.rint(np.rad2deg(angle))
        if self.tick_ms <= self.encoder_time:
            return
        dt = (self.tick_ms-self.encoder_time)*.001
        rate = np.deg2rad(enc-self.last_encoder)/dt
        self.last_encoder = enc
        self.encoder_time = self.tick_ms
        rpm[np.abs(rpm) <= .25] = 0.0
        if not np.any(rpm):
            if np.any(self.last_target):
                self.brake_until = self.tick_ms + 120
            self.target.fill(0)
            self.trim.fill(0)
            self.last_target.fill(0)
            return
        self.brake_until = 0
        target = rpm * math.tau/60
        cross_zero = (target != self.last_target) & (target*self.last_target <= 0)
        self.trim[cross_zero] = 0
        self.last_target[:] = target
        error = target-rate
        # Same feedforward, reversal trim reset and conditional integral as raw_motor.c.
        base = rate/27.75 + (.0055/.145)*error
        ki = np.where(target == 0., 3., 1.) * (.012/.145)
        trim = np.clip(self.trim + ki*error*dt, -.25, .25)
        raw = base + trim
        allow = ((np.abs(raw) <= self.duty_limit) | ((raw > self.duty_limit) & (error < 0))
                 | ((raw < -self.duty_limit) & (error > 0)))
        self.trim[allow] = trim[allow]
        self.target[:] = np.clip(base+self.trim, -self.duty_limit, self.duty_limit)

    def advance(self, rate):
        if self.tick_ms-self.last_write_ms >= 150:
            self.target.fill(0)
            self.commands.fill(0)
            self.duty.fill(0)
        index = self.tick_ms % len(self.commands)
        self.commands[index] = self.target
        requested = self.commands[(index-self.delay) % len(self.commands), (0,1)]
        self.duty += np.clip(requested-self.duty, -.05, .05)
        fraction = np.abs(self.duty)
        normalized = (self.low_fraction*np.minimum(fraction, .23)
                      + self.high_fraction*np.maximum(fraction-.23, 0.))
        self.voltage += self.lag*(np.copysign(normalized, self.duty)-self.voltage)
        torque = self.plant.stall_torque_nm * (self.voltage-rate/self.free_speed)
        limit = np.where(torque*rate < 0., self.plant.brake_torque_nm, self.plant.stall_torque_nm)
        self.torque[:] = np.clip(torque, -limit, limit)
        coasting = self.duty == 0
        if self.tick_ms >= self.brake_until:
            self.voltage[coasting] = 0
            self.torque[coasting] = np.clip(-self.plant.coast_damping*rate[coasting],
                                            -self.plant.brake_torque_nm, self.plant.brake_torque_nm)
        self.tick_ms += 1
        return self.torque
