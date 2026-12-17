"""ROS-free logic for the physical-robot digital twin backend."""

import math

from openmbot.model.mbot2_spec import HALF_TRACK_M, WHEEL_RADIUS_M  # noqa: F401 - single source

COMMAND_LIFETIME_S = 0.3
MAX_LINEAR_MPS = 0.85  # openmbot._motion_wire.MAX_LINEAR_MM_S / 1000
MAX_ANGULAR_RPS = 4.0


def _clamp(value, limit):
    return max(-limit, min(limit, value))


def _wrap(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


def open_backend(protocol, host, port, key, timeout_s, allow_motion):
    """Connect the physical robot with the `protocol` parameter: "mavlink" (default) or "link"; port 0 = default."""
    from openmbot.robot_factory import connect_robot
    return connect_robot(host, protocol, key=key, timeout_s=timeout_s, port=port or None,
                         allow_motion=allow_motion)


def flu_attitude(telemetry):
    """(x, y, z, w) quaternion in ROS FLU from a MavlinkTelemetry snapshot, or None without ATTITUDE.

    The snapshot holds roll/pitch in MAVLink FRD (pitch up positive) and the IMU yaw already counter-clockwise;
    FRD to FLU flips the y axis, so pitch changes sign and roll and yaw keep theirs.
    """
    tilt, yaw = telemetry.get("tilt"), telemetry.get("imu_yaw")
    if tilt is None or yaw is None:
        return None
    roll, pitch = tilt[0], -tilt[1]
    cr, sr = math.cos(roll / 2), math.sin(roll / 2)
    cp, sp = math.cos(pitch / 2), math.sin(pitch / 2)
    cy, sy = math.cos(yaw / 2), math.sin(yaw / 2)
    return (sr * cp * cy - cr * sp * sy, cr * sp * cy + sr * cp * sy,
            cr * cp * sy - sr * sp * cy, cr * cp * cy + sr * sp * sy)


class DiffDriveOdometry:
    """Integrate planar pose from forward-positive wheel angles (radians)."""

    def __init__(self, radius_m=WHEEL_RADIUS_M, half_track_m=HALF_TRACK_M):
        self._radius = radius_m
        self._half_track = half_track_m
        self.x = self.y = self.yaw = 0.0
        self.linear = self.angular = 0.0
        self._last = None
        self._last_t = None

    def relatch(self):
        """Drop the encoder baseline (after a reconnect); the pose is kept."""
        self._last = self._last_t = None
        self.linear = self.angular = 0.0

    def update(self, left_rad, right_rad, t_s):
        """Advance the pose; the first call only latches the encoder baseline."""
        if self._last is not None:
            dl = (left_rad - self._last[0]) * self._radius
            dr = (right_rad - self._last[1]) * self._radius
            distance = (dl + dr) / 2
            dyaw = (dr - dl) / (2 * self._half_track)
            mid = self.yaw + dyaw / 2
            self.x += distance * math.cos(mid)
            self.y += distance * math.sin(mid)
            self.yaw = _wrap(self.yaw + dyaw)
            dt = t_s - self._last_t
            if dt > 0:
                self.linear, self.angular = distance / dt, dyaw / dt
        self._last = (left_rad, right_rad)
        self._last_t = t_s
        return self.x, self.y, self.yaw


class MotionGovernor:
    """Arm, renew, clamp and expire velocity commands for an allow_motion session."""

    def __init__(self, robot, lifetime_s=COMMAND_LIFETIME_S):
        self._robot = robot
        self._lifetime = lifetime_s
        self._armed = False
        self._moving = False
        self._last_command_t = None

    def command(self, linear_mps, angular_rps, now_s):
        if not (math.isfinite(linear_mps) and math.isfinite(angular_rps)):
            return
        linear = _clamp(linear_mps, MAX_LINEAR_MPS)
        angular = _clamp(angular_rps, MAX_ANGULAR_RPS)
        self._last_command_t = now_s
        if linear == angular == 0.0:
            self.stop()
            return
        try:
            if not self._armed:
                self._robot.arm()
                self._armed = True
            self._robot.command_velocity(linear, angular, self._lifetime)
            self._moving = True
        except RuntimeError:
            # Refusal: the next command arms again.
            self._armed = False
            self._moving = False

    def tick(self, now_s):
        if (
            self._moving and self._last_command_t is not None
            and now_s - self._last_command_t > self._lifetime
        ):
            self.stop()

    def stop(self):
        self._moving = False
        try:
            self._robot.stop()
        except RuntimeError:
            pass
        self._armed = False


class LinkSupervisor:
    """Connection state and fixed back-off for a single-client link (steady-clock seconds)."""

    def __init__(self, backoff_s=1.0):
        self._backoff = backoff_s
        self.connected = True
        self._next_attempt = 0.0
        self._announced = False

    def lost(self, now_s):
        """Record a link failure; returns True only for the first failure of an outage."""
        first = self.connected
        if first:
            self.connected = False
            self._next_attempt = now_s + self._backoff
        return first

    def attempt_due(self, now_s):
        return not self.connected and now_s >= self._next_attempt

    def attempt_failed(self, now_s):
        """Schedule the next attempt; returns True only for the first failure (log once)."""
        self._next_attempt = now_s + self._backoff
        first = not self._announced
        self._announced = True
        return first

    def restored(self):
        self.connected = True
        self._announced = False
