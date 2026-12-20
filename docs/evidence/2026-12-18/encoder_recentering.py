"""Experimental bound on forward drift while stopping on the sphere."""

import math

import numpy as np

from openmbot.model import mbot2_spec as spec
from sim.mujoco.ball_balance import SHIELD_DT, WRITE_DT

GAIN_PER_M = -0.16
DUTY_LIMIT = 0.009
INTEGRAL_TIME_S = 15.0
ALPHA = math.exp(-WRITE_DT / 0.8)


class EncoderRecentering:
    """Derive a slow symmetric trim from stock encoder displacement."""

    def __init__(self):
        self.encoder_origin = None
        self.position = 0.0
        self.integral = 0.0
        self.stop_tick = 0

    def apply(self, target, encoder_degrees, controller, tick):
        if controller.stop_anchor is None:
            self.encoder_origin = None
            return target

        measured = float(np.mean(encoder_degrees))
        if self.encoder_origin is None:
            self.encoder_origin = measured
            self.position = 0.0
            self.integral = 0.0
            self.stop_tick = tick

        displacement = -spec.WHEEL_RADIUS_M * math.radians(
            measured - self.encoder_origin
        )
        self.position += (1.0 - ALPHA) * (displacement - self.position)
        age = (tick - self.stop_tick) * SHIELD_DT
        if age < 1.0:
            return target

        roll, pitch = controller.last_tilt
        gx, gy, gz = controller.last_gyro
        roll_rate = gx - (gy * math.sin(roll) + gz * math.cos(roll)) * math.tan(pitch)
        predicted_roll = max(abs(roll), abs(roll + 0.09 * roll_rate))
        roll_gate = min(
            1.0,
            max(0.0, (math.radians(0.8) - predicted_roll) / math.radians(0.35)),
        )
        heading_error = abs(controller.heading - controller.path_heading)
        heading_gate = min(
            1.0, max(0.0, (math.radians(7.0) - heading_error) / math.radians(3.0))
        )
        settle = min(1.0, (age - 1.0) / 1.5)
        integrated = self.integral + WRITE_DT * self.position * roll_gate * heading_gate
        integral_limit = INTEGRAL_TIME_S * DUTY_LIMIT / abs(GAIN_PER_M)
        self.integral = float(np.clip(integrated, -integral_limit, integral_limit))
        correction = GAIN_PER_M * (self.position + self.integral / INTEGRAL_TIME_S)
        bounded = float(np.clip(correction, -DUTY_LIMIT, DUTY_LIMIT))
        return target + bounded * roll_gate * heading_gate * settle
