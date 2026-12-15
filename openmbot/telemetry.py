"""Pure helpers for the browser teleop telemetry stream (no I/O).

Only fields a backend really provides are filled; everything else is None. On the Link the robot
provides encoders (stamped), range and battery percent. Attitude, IMU yaw, the device pose estimate,
battery voltage, quad colour, motion stop reason and what the robot presents (LED frame, eyes, screen
redraw counter, sound events) arrive over MAVLink (openmbot/mavlink_telemetry.py); without a MAVLink
stream, or on firmware that predates a message, the real backend reports those fields as None.
"""

import math

NO_ECHO_M = 300.0  # ultrasonic "no echo" sentinel (MAVLink DISTANCE_SENSOR max, metres)
TELEMETRY_KEYS = (
    "t_dev_us", "t_host_us", "pose", "pose_source", "roll", "pitch", "yaw_imu", "yaw_odom",
    "wheel", "range_m", "range_t_us", "colors", "battery_v", "battery_percent", "rtt_ms",
    "led", "screen", "arena", "mode", "link", "yaw_gyro", "stop_reason", "sound", "eyes",
)


def range_to_m(value):
    """Sensor range to metres; None for no echo (300.0 sentinel, <= 0, non-finite or missing)."""
    if value is None:
        return None
    try:
        value = float(value)
    except (TypeError, ValueError):
        return None
    if not math.isfinite(value) or value <= 0.0 or value >= NO_ECHO_M:
        return None
    return value


def tilt_from_accel(ax, ay, az):
    """(roll, pitch) in rad from a body-frame accelerometer (x forward, y left, z up), as the
    firmware does: roll = atan2(ay, az), pitch = atan2(-ax, hypot(ay, az))."""
    return math.atan2(ay, az), math.atan2(-ax, math.hypot(ay, az))


class TiltFilter:
    """First-order low-pass over (roll, pitch)."""

    def __init__(self, alpha=0.3):
        self.alpha, self.roll, self.pitch = alpha, None, None

    def update(self, roll, pitch):
        if self.roll is None:
            self.roll, self.pitch = roll, pitch
        else:
            self.roll += self.alpha * (roll - self.roll)
            self.pitch += self.alpha * (pitch - self.pitch)
        return self.roll, self.pitch


def wrap_pi(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


class WheelOdometry:
    """Host-side differential odometry from forward-positive wheel angles (rad)."""

    def __init__(self, wheel_radius_m, wheel_track_m):
        self.radius, self.track = wheel_radius_m, wheel_track_m
        self.reset()

    def reset(self):
        self.x = self.y = self.yaw = 0.0
        self._last = None
        self._last_t = None
        self.left_rad_s = self.right_rad_s = None

    def update(self, left_rad, right_rad, t_s):
        """Integrate one encoder sample taken at t_s; returns (x, y, yaw)."""
        if left_rad is None or right_rad is None:
            return self.x, self.y, self.yaw
        if self._last is not None:
            dl, dr = left_rad - self._last[0], right_rad - self._last[1]
            distance = (dl + dr) * self.radius / 2.0
            dyaw = (dr - dl) * self.radius / self.track
            self.x += distance * math.cos(self.yaw + dyaw / 2.0)
            self.y += distance * math.sin(self.yaw + dyaw / 2.0)
            self.yaw = wrap_pi(self.yaw + dyaw)
            dt = t_s - self._last_t
            if dt >= 0.02:
                self.left_rad_s, self.right_rad_s = dl / dt, dr / dt
        if self._last is None or t_s - self._last_t >= 0.02:
            self._last_t = t_s
        self._last = (left_rad, right_rad)
        return self.x, self.y, self.yaw
