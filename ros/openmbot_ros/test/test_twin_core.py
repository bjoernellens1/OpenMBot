"""Hardware-free checks of the robot backend logic: python -m pytest ros/openmbot_ros/test"""

import math
from pathlib import Path
import sys

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "openmbot_ros"))

from twin_core import HALF_TRACK_M, MotionGovernor, WHEEL_RADIUS_M, DiffDriveOdometry  # noqa: E402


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
