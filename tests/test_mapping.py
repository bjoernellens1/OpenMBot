"""Known-motion and geometry witnesses for the portable mapping core."""

from dataclasses import replace
import math
import unittest

from openmbot.mapping import Calibration, Mapper, Observation, Pose
from openmbot.sim import Robot, Room


class OdometryTests(unittest.TestCase):
    def assertPoseAlmostEqual(self, pose, x, y, yaw):
        self.assertAlmostEqual(pose.x_m, x)
        self.assertAlmostEqual(pose.y_m, y)
        self.assertAlmostEqual(pose.yaw_rad, yaw)

    def test_straight_distance_uses_encoder_deltas_and_no_true_pose(self):
        robot = Robot.connect()
        robot.drive(0.2, 0.0, 0.5)
        mapper = Mapper()
        initial = replace(robot.read(), x_m=800.0, y_m=-600.0, yaw_rad=math.pi)
        self.assertEqual(mapper.update(Observation.from_snapshot(initial)), Pose(0.0, 0.0, 0.0))
        robot.drive(0.2, 0.0, 1.0)
        final = replace(robot.read(), x_m=-700.0, y_m=400.0, yaw_rad=-math.pi / 2)
        self.assertPoseAlmostEqual(mapper.update(Observation.from_snapshot(final)), 0.2, 0.0, 0.0)

    def test_constant_curvature_arc_works_at_finite_command_expiry(self):
        for duration in (1.0, 100.0):
            with self.subTest(duration=duration):
                robot = Robot.connect()
                mapper = Mapper()
                mapper.update(Observation.from_snapshot(robot.read()))
                robot.drive(math.pi / (4 * duration), math.pi / (2 * duration), duration)
                snapshot = robot.read()
                self.assertEqual(snapshot.angular_rps, 0.0)
                self.assertPoseAlmostEqual(
                    mapper.update(Observation.from_snapshot(snapshot)), 0.5, 0.5, math.pi / 2,
                )

    def test_start_then_stop_and_paused_step_use_encoder_turn(self):
        robot = Robot.connect()
        mapper = Mapper()
        mapper.update(Observation.from_snapshot(robot.read()))
        robot.command_velocity(0.2, 1.0, 0.75)
        robot.advance(0.5)
        self.assertPoseAlmostEqual(
            mapper.update(Observation.from_snapshot(robot.read())),
            0.2 * math.sin(0.5), 0.2 * (1 - math.cos(0.5)), 0.5,
        )
        robot.advance(0.5)
        stopped = mapper.update(Observation.from_snapshot(robot.read()))
        self.assertPoseAlmostEqual(
            stopped, 0.2 * math.sin(0.75), 0.2 * (1 - math.cos(0.75)), 0.75,
        )
        robot.advance(0.5)
        self.assertEqual(mapper.update(Observation.from_snapshot(robot.read())), stopped)

    def test_calibrated_steady_gyro_fuses_with_encoder_turn(self):
        calibration = Calibration(
            wheel_radius_m=0.1, wheel_track_m=0.5,
            left_encoder_scale=0.5, right_encoder_scale=2.0,
            gyro_scale=2.0, gyro_bias_rps=0.1, gyro_weight=0.5,
        )
        mapper = Mapper(calibration=calibration)
        mapper.update(Observation(1.0, 5.0, 9.0, 0.5, None))
        pose = mapper.update(Observation(2.0, 6.0, 11.0, 0.5, None))
        # Calibrated wheels traveled 0.05 and 0.4 m, suggesting 0.7 rad.
        # Calibrated gyro reports 0.8 rad/s. An even blend turns 0.75 rad.
        radius = 0.225 / 0.75
        self.assertPoseAlmostEqual(
            pose, radius * math.sin(0.75), radius * (1 - math.cos(0.75)), 0.75,
        )

    def test_stationary_samples_preserve_the_heading_exactly(self):
        mapper = Mapper()
        mapper.update(Observation(0.0, 0.0, 0.0, 0.0, None))
        pose = mapper.update(Observation(1.0, 0.0, 0.2000008, 0.0, None))
        self.assertEqual(mapper.update(Observation(2.0, 0.0, 0.2000008, 0.0, None)), pose)

    def test_missing_gyro_falls_back_to_encoders_and_wraps_yaw(self):
        robot = Robot.connect()
        mapper = Mapper()
        mapper.update(Observation.from_snapshot(robot.read()))
        robot.drive(0.0, -3 * math.pi / 2, 1.0)
        observation = replace(Observation.from_snapshot(robot.read()), yaw_rate_rps=None)
        self.assertPoseAlmostEqual(mapper.update(observation), 0.0, 0.0, math.pi / 2)

    def test_repeated_or_older_sample_cannot_change_map_or_encoder_baseline(self):
        mapper = Mapper()
        mapper.update(Observation(1.0, 5.0, 5.0, None, 2.0))
        initial = mapper.grid.data()
        for time_s in (1.0, 0.5):
            with self.subTest(time_s=time_s), self.assertRaisesRegex(ValueError, "increase"):
                mapper.update(Observation(time_s, 30.0, 30.0, None, 1.0))
        self.assertEqual(mapper.grid.data(), initial)
        self.assertEqual(mapper.update(Observation(2.0, 6.0, 6.0, None, None)), Pose(0.03, 0.0, 0.0))


class OccupancyTests(unittest.TestCase):
    def setUp(self):
        self.mapper = Mapper(width=60, height=40, resolution_m=0.1, origin_x_m=-3, origin_y_m=-2)

    def at(self, x, y):
        grid = self.mapper.grid
        col = math.floor((x - grid.origin_x_m) / grid.resolution_m)
        row = math.floor((y - grid.origin_y_m) / grid.resolution_m)
        return grid.data()[row * grid.width + col]

    def test_known_room_front_and_left_wall_returns(self):
        robot = Robot.connect(room=Room(min_x_m=-4, max_x_m=2, min_y_m=-2, max_y_m=1))
        initial = Observation.from_snapshot(robot.read())
        self.assertAlmostEqual(initial.range_m, 2.0)
        self.mapper.update(initial)
        self.assertLess(self.at(1.05, 0.05), 50)
        self.assertGreater(self.at(1.95, 0.05), 50)
        self.assertGreater(self.at(2.05, 0.25), 50)
        self.assertEqual(self.at(2.25, 0.05), -1)
        self.assertEqual(self.at(1.05, 0.45), -1)
        self.assertEqual(self.at(-0.25, 0.05), -1)

        robot.drive(0.0, math.pi / 2, 1.0)
        turned = Observation.from_snapshot(robot.read())
        self.assertAlmostEqual(turned.range_m, 1.0)
        self.mapper.update(turned)
        self.assertLess(self.at(0.05, 0.55), 50)
        self.assertGreater(self.at(0.05, 1.05), 50)
        self.assertEqual(self.at(0.05, 1.25), -1)
        self.assertGreater(self.at(1.95, 0.05), 50)

    def test_missing_echo_and_beyond_calibrated_limit_leave_grid_unchanged(self):
        robot = Robot.connect()
        self.mapper.update(Observation.from_snapshot(robot.read()))
        grid = self.mapper.grid.data()
        robot.drive(0.0, math.pi, 1.0)
        miss = Observation.from_snapshot(robot.read())
        self.assertIsNone(miss.range_m)
        self.assertAlmostEqual(self.mapper.update(miss).yaw_rad, math.pi)
        self.assertEqual(self.mapper.grid.data(), grid)
        self.mapper.update(replace(miss, time_s=2.0, range_m=3.1))
        self.assertEqual(self.mapper.grid.data(), grid)

    def test_range_calibration_changes_hit_arc_and_configurable_beam(self):
        self.mapper = Mapper(
            width=60, height=40, resolution_m=0.1, origin_x_m=-3, origin_y_m=-2,
            calibration=Calibration(
                sonar_max_range_m=1.5, sonar_beam_width_rad=math.pi / 12,
                sonar_range_scale=0.5, sonar_range_bias_m=0.5,
            ),
        )
        self.mapper.update(Observation(0.0, 0.0, 0.0, None, 2.0))
        self.assertLess(self.at(1.05, 0.05), 50)
        self.assertGreater(self.at(1.45, 0.05), 50)
        self.assertEqual(self.at(1.05, 0.25), -1)
        self.assertEqual(self.at(1.95, 0.05), -1)

    def test_repeated_observations_can_clear_a_prior_hit(self):
        self.mapper.update(Observation(0.0, 0.0, 0.0, None, 1.0))
        self.assertGreater(self.at(1.05, 0.05), 50)
        for t in range(1, 25):
            self.mapper.update(Observation(float(t), 0.0, 0.0, None, 2.0))
        self.assertIn(self.at(1.05, 0.05), range(50))
        self.assertIn(self.at(2.05, 0.05), range(51, 101))
        self.assertEqual(self.at(2.95, 0.05), -1)


class MappingValidationTests(unittest.TestCase):
    def test_rejects_nonfinite_observations_and_unusable_calibration(self):
        valid = Observation(0.0, 0.0, 0.0, 0.0, 1.0)
        for bad in (
            {"time_s": math.nan}, {"left_encoder_rad": math.inf},
            {"yaw_rate_rps": math.nan}, {"range_m": -1.0},
        ):
            with self.subTest(bad=bad), self.assertRaises(ValueError):
                replace(valid, **bad)
        for bad in (
            {"wheel_track_m": 0.0}, {"sonar_beam_width_rad": math.tau}, {"gyro_weight": 1.1},
        ):
            with self.subTest(bad=bad), self.assertRaises(ValueError):
                Calibration(**bad)
        with self.assertRaises(ValueError):
            Mapper(resolution_m=0.0)


if __name__ == "__main__":
    unittest.main()
