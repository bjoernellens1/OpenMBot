import math
import unittest

from openmbot import Robot, SensorSample
from openmbot.sim import Room


class RobotTests(unittest.TestCase):
    def test_shared_sensor_sample_uses_simulation_clock(self):
        robot = Robot.connect()
        robot.drive(0.12, 0.0, duration_s=0.25)
        snapshot = robot.read()
        self.assertEqual(robot.read_sensors(), SensorSample(
            snapshot.left_encoder_rad, snapshot.right_encoder_rad,
            snapshot.range_m, 0.25, "simulation",
        ))
        robot.drive(0.0, math.pi, duration_s=1.0)
        self.assertIsNone(robot.read_sensors().range_m)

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

    def test_virtual_clock_drives_wheels_and_expires_before_end_of_step(self):
        robot = Robot.connect()
        robot.command_velocity(0.12, 1.0, 0.75)
        robot.advance(0.25)
        active = robot.read()
        self.assertAlmostEqual(active.left_encoder_rad, 0.5)
        self.assertAlmostEqual(active.right_encoder_rad, 1.5)
        self.assertAlmostEqual(active.left_wheel_rad_s, 2.0)
        self.assertAlmostEqual(active.right_wheel_rad_s, 6.0)
        self.assertEqual(active.angular_rps, 1.0)
        self.assertAlmostEqual(active.lateral_accel_mps2, 0.12)

        robot.advance(1.0)
        expired = robot.read()
        self.assertEqual(expired.time_s, 1.25)
        self.assertAlmostEqual(expired.yaw_rad, 0.75)
        self.assertAlmostEqual(expired.left_encoder_rad, 1.5)
        self.assertAlmostEqual(expired.right_encoder_rad, 4.5)
        self.assertEqual((expired.left_wheel_rad_s, expired.right_wheel_rad_s), (0.0, 0.0))
        self.assertEqual(expired.lateral_accel_mps2, 0.0)

    def test_explicit_stop_leaves_pose_and_encoders_unchanged(self):
        robot = Robot.connect()
        robot.command_velocity(-0.15, 0.0, 5.0)
        robot.advance(0.25)
        before = robot.read()
        robot.stop()
        robot.advance(1.0)
        after = robot.read()
        self.assertAlmostEqual(before.left_encoder_rad, -1.25)
        self.assertEqual(
            (after.left_encoder_rad, after.right_encoder_rad),
            (before.left_encoder_rad, before.right_encoder_rad),
        )
        self.assertEqual(after.x_m, before.x_m)
        self.assertEqual(after.time_s, 1.25)

    def test_large_step_and_partitioned_steps_integrate_the_same_arc(self):
        continuous, segmented = Robot.connect(), Robot.connect()
        for robot in (continuous, segmented):
            robot.command_velocity(0.15, -1.25, 1.0)
        continuous.advance(1.25)
        for _ in range(5):
            segmented.advance(0.25)
        a, b = continuous.read(), segmented.read()
        for field in ("x_m", "y_m", "yaw_rad", "left_encoder_rad", "right_encoder_rad"):
            self.assertAlmostEqual(getattr(a, field), getattr(b, field))
        self.assertEqual((a.time_s, a.angular_rps), (b.time_s, b.angular_rps))

    def test_beam_returns_an_off_axis_wall(self):
        robot = Robot.connect(room=Room(max_y_m=0.25))
        expected = 0.25 / math.sin(math.radians(15))
        self.assertAlmostEqual(robot.read().range_m, expected)
        self.assertEqual(Robot.connect().read().range_m, 2.0)

    def test_first_wall_contact_stops_a_full_circle_on_either_turn(self):
        for angular_rps in (-1.0, 1.0):
            with self.subTest(angular_rps=angular_rps):
                robot = Robot.connect(room=Room(max_x_m=0.30))
                robot.drive(0.5, angular_rps, math.tau)
                frame = robot.read()
                self.assertTrue(frame.collided)
                self.assertAlmostEqual(frame.x_m, 0.22)
                self.assertAlmostEqual(abs(frame.yaw_rad), math.asin(0.22 / 0.5))
                self.assertEqual(frame.time_s, math.tau)
                self.assertEqual(frame.linear_mps, 0.0)

    def test_straight_step_stops_when_it_ends_exactly_at_wall(self):
        robot = Robot.connect()
        robot.command_velocity(0.5, 0.0, 10.0)
        robot.advance(3.84)
        contact = robot.read()
        self.assertTrue(contact.collided)
        self.assertEqual(contact.x_m, 1.92)
        self.assertEqual((contact.left_wheel_rad_s, contact.right_wheel_rad_s), (0.0, 0.0))

    def test_large_straight_step_matches_partitioned_steps_at_wall(self):
        continuous, segmented = Robot.connect(), Robot.connect()
        duration = 1e16
        for robot in (continuous, segmented):
            robot.command_velocity(0.5, 0.0, duration)
        continuous.advance(duration)
        segmented.advance(2.0)
        segmented.advance(duration - 2.0)
        for contact in (continuous.read(), segmented.read()):
            self.assertTrue(contact.collided)
            self.assertEqual(contact.time_s, duration)
            self.assertEqual(contact.x_m, 1.92)
            self.assertAlmostEqual(contact.left_encoder_rad, 64.0)
            self.assertAlmostEqual(contact.right_encoder_rad, 64.0)

    def test_straight_step_can_back_away_from_contact(self):
        robot = Robot.connect()
        robot.command_velocity(1.0, 0.0, 100.0)
        robot.advance(10.0)
        contact = robot.read()
        self.assertTrue(contact.collided)
        self.assertAlmostEqual(contact.x_m, 1.92)
        self.assertAlmostEqual(contact.left_encoder_rad, 1.92 / 0.03)
        robot.advance(10.0)
        self.assertEqual(robot.read().x_m, contact.x_m)
        robot.drive(-1.0, 0.0, 1.0)
        self.assertFalse(robot.read().collided)
        self.assertAlmostEqual(robot.read().x_m, 0.92)

    def test_straight_contact_uses_heading_after_a_turn(self):
        robot = Robot.connect(room=Room(max_y_m=0.33))
        robot.drive(0.0, math.pi / 2, 1.0)
        robot.command_velocity(0.5, 0.0, 10.0)
        robot.advance(0.5)
        contact = robot.read()
        self.assertTrue(contact.collided)
        self.assertAlmostEqual(contact.x_m, 0.0)
        self.assertEqual(contact.y_m, 0.25)
        self.assertEqual((contact.left_wheel_rad_s, contact.right_wheel_rad_s), (0.0, 0.0))

    def test_tangential_arc_contact_stops_at_step_boundary_and_within_step(self):
        for steps, duration in ((1, math.pi / 2), (16, math.pi / 2), (1, math.pi)):
            with self.subTest(steps=steps, duration=duration):
                robot = Robot.connect(room=Room(max_x_m=0.33))
                robot.command_velocity(0.25, 1.0, 10.0)
                for _ in range(steps):
                    robot.advance(duration / steps)
                contact = robot.read()
                self.assertTrue(contact.collided)
                self.assertAlmostEqual(contact.x_m, 0.25)
                self.assertAlmostEqual(contact.y_m, 0.25)
                self.assertAlmostEqual(contact.yaw_rad, math.pi / 2)
                self.assertAlmostEqual(contact.left_encoder_rad, 19.0 / 3.0 * math.pi / 2)
                self.assertAlmostEqual(contact.right_encoder_rad, 31.0 / 3.0 * math.pi / 2)
                self.assertEqual((contact.left_wheel_rad_s, contact.right_wheel_rad_s), (0.0, 0.0))

                robot.drive(0.0, 1.0, 0.25)
                rotated = robot.read()
                self.assertFalse(rotated.collided)
                self.assertEqual((rotated.x_m, rotated.y_m), (contact.x_m, contact.y_m))
                self.assertAlmostEqual(rotated.yaw_rad, contact.yaw_rad + 0.25)

                robot.drive(0.25, 1.0, 0.5)
                clear = robot.read()
                self.assertFalse(clear.collided)
                self.assertLess(clear.x_m, contact.x_m)

    def test_invalid_steps_and_rooms_fail_without_changing_active_command(self):
        for kwargs in ({"min_x_m": 0}, {"max_y_m": math.inf}):
            with self.subTest(kwargs=kwargs), self.assertRaises(ValueError):
                Room(**kwargs)
        robot = Robot.connect()
        robot.command_velocity(0.1, 0.0, 1.0)
        initial = robot.read()
        for duration in (-0.1, math.nan, math.inf):
            with self.subTest(duration=duration), self.assertRaises(ValueError):
                robot.advance(duration)
        with self.assertRaises(ValueError):
            robot.command_velocity(1e308, 0.0, 1.0)
        self.assertEqual(robot.read(), initial)
