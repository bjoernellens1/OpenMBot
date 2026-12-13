import math
import struct
import unittest

from openmbot.sim import Robot
from scripts.virtual_wheel_projection import WheelProjection


class WheelProjectionTests(unittest.TestCase):
    def test_motion_starts_and_stops_at_observed_changes(self):
        projection = WheelProjection()
        idle = projection.observe(0, 100.0)
        self.assertEqual((idle.x_m, idle.left_wheel_rad_s, idle.right_wheel_rad_s), (0, 0, 0))

        started = projection.observe(10, 100.25)
        self.assertEqual(started.x_m, 0.0)
        self.assertAlmostEqual(started.left_wheel_rad_s, 10 / 3)
        self.assertEqual(started.left_wheel_rad_s, started.right_wheel_rad_s)
        self.assertAlmostEqual(projection.observe(10, 100.50).x_m, 0.025)

        stopped = projection.observe(0, 100.75)
        self.assertEqual((stopped.left_wheel_rad_s, stopped.right_wheel_rad_s), (0, 0))
        self.assertAlmostEqual(stopped.x_m, 0.05)
        self.assertAlmostEqual(stopped.left_encoder_rad, 5 / 3)
        self.assertEqual(stopped.left_encoder_rad, stopped.right_encoder_rad)
        idle = projection.observe(0, 101.5)
        self.assertEqual(idle.x_m, stopped.x_m)
        self.assertEqual(idle.left_encoder_rad, stopped.left_encoder_rad)
        self.assertEqual(idle.right_encoder_rad, stopped.right_encoder_rad)
        self.assertEqual(projection.read(), idle)

    def test_signed_setpoints_update_the_shared_robot_until_zero(self):
        def word(linear, angular):
            return int.from_bytes(struct.pack("<hh", linear, angular), "little")

        model = Robot()
        projection = WheelProjection(model)
        turn = projection.observe_setpoint(word(0, -1500), 100.0)
        self.assertEqual((turn.left_wheel_rad_s, turn.right_wheel_rad_s), (3.0, -3.0))
        reversed_wheels = projection.observe_setpoint(word(-100, 0), 100.125)
        self.assertAlmostEqual(reversed_wheels.left_encoder_rad, 0.375)
        self.assertAlmostEqual(reversed_wheels.right_encoder_rad, -0.375)
        self.assertAlmostEqual(reversed_wheels.left_wheel_rad_s, -10 / 3)
        self.assertAlmostEqual(reversed_wheels.right_wheel_rad_s, -10 / 3)

        stopped = projection.observe_setpoint(0, 100.25)
        later = projection.observe_setpoint(0, 100.5)
        self.assertEqual((later.left_wheel_rad_s, later.right_wheel_rad_s), (0.0, 0.0))
        self.assertEqual(later.left_encoder_rad, stopped.left_encoder_rad)
        self.assertEqual(later.right_encoder_rad, stopped.right_encoder_rad)
        self.assertEqual(model.read(), later)

        for invalid in (-1, 0x100000000, False):
            with self.subTest(invalid=invalid), self.assertRaises(ValueError):
                projection.observe_setpoint(invalid, 100.75)
        self.assertEqual(model.read(), later)

    def test_observation_window_cannot_outlast_model_guard(self):
        projection = WheelProjection()
        projection.observe(1, 100.0)
        active = projection.observe(1, 110.0)
        self.assertAlmostEqual(active.x_m, 1.0)
        self.assertGreater(active.left_wheel_rad_s, 0)
        self.assertGreater(active.right_wheel_rad_s, 0)
        self.assertFalse(active.collided)

        for generation, time_s in ((-1, 110.0), (1, math.nan), (1, 109.9), (0, 110.01)):
            with self.subTest(generation=generation, time_s=time_s):
                with self.assertRaises(ValueError):
                    projection.observe(generation, time_s)
                self.assertEqual(projection.read(), active)


if __name__ == "__main__":
    unittest.main()
