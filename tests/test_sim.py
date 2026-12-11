import math
import unittest

from openmbot import Robot


class RobotTests(unittest.TestCase):
    def test_move_read_stop(self):
        with Robot.connect("sim") as robot:
            self.assertEqual(robot.read().range_m, 2.0)
            robot.drive(0.1, 0.0, 2.0)
            frame = robot.read()
            self.assertAlmostEqual(frame.x_m, 0.2)
            self.assertAlmostEqual(frame.range_m, 1.8)
            self.assertEqual(frame.time_s, 2.0)
            self.assertEqual((frame.linear_mps, frame.angular_rps), (0.0, 0.0))

    def test_turn_and_missing_range(self):
        robot = Robot.connect()
        robot.drive(0.0, math.pi, 1.0)
        self.assertAlmostEqual(abs(robot.read().yaw_rad), math.pi)
        self.assertIsNone(robot.read().range_m)

    def test_arc(self):
        robot = Robot.connect()
        robot.drive(0.1, math.pi / 2, 1.0)
        self.assertAlmostEqual(robot.read().x_m, 0.2 / math.pi)
        self.assertAlmostEqual(robot.read().y_m, 0.2 / math.pi)

    def test_invalid_motion(self):
        robot = Robot.connect()
        for args in [(float("nan"), 0, 1), (0, float("inf"), 1), (0, 0, -1)]:
            with self.assertRaises(ValueError):
                robot.drive(*args)
        self.assertEqual(robot.read().time_s, 0)

    def test_no_silent_hardware_fallback(self):
        with self.assertRaises(NotImplementedError):
            Robot.connect("stock")
