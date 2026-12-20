from sim.gazebo.drive_control import DriveController, DriveTuning


def samples(t, yaw=0.0):
    return (t, ((0.0, 0.0, 9.81), (0.0, 0.0, yaw))), (t, ((0.0, 0.0), (0.0, 0.0)))


def test_profile_limits_the_step_and_passes_through_a_stop():
    drive = DriveController(DriveTuning(feedback=False))
    first = drive.update(1.0, 0.85, 0.0, None, None, None)
    assert 0.0 < first[0] <= drive.tuning.jerk * drive.period_s ** 2 + 1e-12
    assert drive.update(1.006, 0.85, 0.0, None, None, None) is None
    assert drive.update(1.008, 0.0, 0.0, None, None, None)[:2] == (0.0, 0.0)


def test_sonar_caps_approach_and_stale_imu_holds_command():
    drive = DriveController(DriveTuning())
    imu, wheels = samples(1.0)
    reduced = drive.update(1.0, 0.6, 0.0, imu, wheels, (1.0, 0.16))
    assert reduced[:2] == (0.0, 0.0) and reduced[2]["range_limited"]
    assert drive.update(1.12, 0.6, 0.0, imu, wheels, (1.0, 0.16)) == (0.0, 0.0, {"stale": True})
    imu, wheels = samples(1.16)
    clear = drive.update(1.16, 0.6, 0.0, imu, wheels, (1.0, 0.16))
    assert clear[0] > 0.0 and not clear[2]["range_limited"]


def test_adaptive_cap_drops_on_wheelspin_and_recovers_with_agreement():
    for direction in (-1, 1):
        drive = DriveController(DriveTuning(acceleration=2.6, adaptive_grip=True))
        speed = 0.0
        for step in range(50):
            t = step * drive.period_s
            if 1 <= step < 16:
                speed += direction * 0.95
            imu, _ = samples(t)
            wheels = (t, ((0.0, speed), (0.0, speed)))
            result = drive.update(t, direction * 0.85, 0.0, imu, wheels, None)
            if step == 15:
                slipping = result[2]
            if step == 16:
                assert result[2]["acceleration_cap_m_s2"] <= slipping["acceleration_cap_m_s2"]
        assert slipping["traction_residual_m_s2"] > 0.85
        assert slipping["acceleration_cap_m_s2"] < drive.tuning.acceleration - 0.15
        assert result[2]["acceleration_cap_m_s2"] > slipping["acceleration_cap_m_s2"] + 0.20
