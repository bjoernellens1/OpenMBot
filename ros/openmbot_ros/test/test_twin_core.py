"""Hardware-free checks of the robot backend logic: python -m pytest ros/openmbot_ros/test"""

import math
from pathlib import Path
import sys

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "openmbot_ros"))

from twin_core import HALF_TRACK_M, LinkSupervisor, flu_attitude, open_backend, MotionGovernor, WHEEL_RADIUS_M, DiffDriveOdometry  # noqa: E402


class FakeRobot:
    def __init__(self, refuse=0):
        self.calls, self.refuse = [], refuse

    def arm(self):
        self.calls.append(("arm",))

    def command_velocity(self, v, w, t):
        self.calls.append(("drive", v, w, t))
        if self.refuse:
            self.refuse -= 1
            raise RuntimeError("refused")

    def stop(self):
        self.calls.append(("stop",))


def test_straight():
    odom = DiffDriveOdometry()
    odom.update(0.0, 0.0, 0.0)
    odom.update(10.0, 10.0, 1.0)
    assert math.isclose(odom.x, 10 * WHEEL_RADIUS_M) and odom.y == 0 and odom.yaw == 0
    assert math.isclose(odom.linear, 10 * WHEEL_RADIUS_M)


def test_arc_and_spin():
    odom = DiffDriveOdometry()
    odom.update(0, 0, 0)
    odom.update(-1.0, 1.0, 1.0)  # spin in place
    assert math.isclose(odom.yaw, 2 * WHEEL_RADIUS_M / (2 * HALF_TRACK_M))
    assert odom.x == odom.y == 0.0 or math.isclose(math.hypot(odom.x, odom.y), 0, abs_tol=1e-12)
    arc = DiffDriveOdometry()
    arc.update(0, 0, 0)
    for i in range(1, 1001):  # constant-curvature arc
        arc.update(i * 0.001 * 4.0, i * 0.001 * 8.0, i * 0.001)
    radius = HALF_TRACK_M * 3  # (vr+vl)/(vr-vl)*half_track
    angle = WHEEL_RADIUS_M * 4.0 / (2 * HALF_TRACK_M)  # r*(wr-wl)/(2h) over 1 s
    assert math.isclose(arc.yaw, angle, rel_tol=1e-6)
    assert math.isclose(arc.x, radius * math.sin(angle), rel_tol=1e-3)
    assert math.isclose(arc.y, radius * (1 - math.cos(angle)), rel_tol=1e-3)


def test_arm_clamp_renew_timeout():
    robot = FakeRobot()
    gov = MotionGovernor(robot)
    gov.command(5.0, -9.0, 0.0)
    gov.command(0.1, 0.0, 0.1)
    assert robot.calls == [("arm",), ("drive", 0.85, -4.0, 0.3), ("drive", 0.1, 0.0, 0.3)]
    gov.tick(0.3)
    assert robot.calls[-1][0] == "drive"
    gov.tick(0.41)
    assert robot.calls[-1] == ("stop",)
    gov.tick(5.0)
    assert robot.calls.count(("stop",)) == 1


def test_zero_command_stops():
    robot = FakeRobot()
    gov = MotionGovernor(robot)
    gov.command(0.2, 0, 0)
    gov.command(0, 0, 0.1)
    assert robot.calls[-1] == ("stop",)


def test_refusal_rearms_once_on_next_command():
    robot = FakeRobot(refuse=1)
    gov = MotionGovernor(robot)
    gov.command(0.2, 0, 0)  # refused
    gov.command(0.2, 0, 0.1)  # re-arm then succeed
    assert [c[0] for c in robot.calls] == ["arm", "drive", "arm", "drive"]


def test_link_supervisor_backoff_and_log_once():
    link = LinkSupervisor(backoff_s=1.0)
    assert link.connected and not link.attempt_due(0.0)
    assert link.lost(10.0) is True
    assert link.lost(10.05) is False  # same outage
    assert not link.attempt_due(10.9)
    assert link.attempt_due(11.0)
    assert link.attempt_failed(11.0) is True
    assert not link.attempt_due(11.5) and link.attempt_due(12.0)
    assert link.attempt_failed(12.0) is False  # logged once per outage
    link.restored()
    assert link.connected
    assert link.lost(20.0) is True and link.attempt_failed(21.0) is True  # new outage logs again


def test_odometry_relatch_keeps_pose_and_skips_jump():
    odom = DiffDriveOdometry()
    odom.update(0.0, 0.0, 0.0)
    odom.update(1.0, 1.0, 1.0)
    x = odom.x
    odom.relatch()
    odom.update(50.0, 50.0, 5.0)
    assert odom.x == x


def test_open_backend_defaults_to_the_protocol_port_and_forwards_the_protocol(monkeypatch):
    seen = []
    monkeypatch.setattr("openmbot.robot_factory.connect_robot",
                        lambda host, protocol, **kw: seen.append((host, protocol, kw)) or "robot")
    assert open_backend("mavlink", "10.0.0.2", 0, "/k", 3.0, False) == "robot"
    assert seen[-1] == ("10.0.0.2", "mavlink", {"key": "/k", "timeout_s": 3.0, "port": None, "allow_motion": False})
    open_backend("link", "10.0.0.2", 7448, "/k", 1.0, True)
    assert seen[-1][1] == "link" and seen[-1][2]["port"] == 7448 and seen[-1][2]["allow_motion"] is True


def test_flu_attitude_is_a_unit_quaternion_with_yaw_counter_clockwise():
    assert flu_attitude({"tilt": None, "imu_yaw": None}) is None
    x, y, z, w = flu_attitude({"tilt": (0.0, 0.0), "imu_yaw": math.pi / 2})
    assert (x, y) == (0.0, 0.0) and math.isclose(z, math.sin(math.pi / 4)) and math.isclose(w, math.cos(math.pi / 4))
    q = flu_attitude({"tilt": (0.1, 0.2), "imu_yaw": -0.3})
    assert math.isclose(sum(v * v for v in q), 1.0)
    assert flu_attitude({"tilt": (0.0, 0.2), "imu_yaw": 0.0})[1] < 0  # FRD nose-up pitch becomes FLU -y
