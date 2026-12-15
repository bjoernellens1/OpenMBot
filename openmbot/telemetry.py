"""Pure helpers for the browser teleop telemetry stream (no I/O).

Only fields a backend really provides are filled; everything else is None. On the Link the robot
provides encoders (stamped), range and battery percent. Attitude, IMU yaw, the device pose estimate,
battery voltage, quad colour, motion stop reason and what the robot presents (LED frame, eyes, screen
redraw counter, sound events) arrive over MAVLink (openmbot/mavlink_telemetry.py); without a MAVLink
stream, or on firmware that predates a message, the real backend reports those fields as None.
"""

import math
from collections import deque

NO_ECHO_M = 300.0  # ultrasonic "no echo" sentinel (MAVLink DISTANCE_SENSOR max, metres)
TELEMETRY_KEYS = (
    "t_dev_us", "t_host_us", "pose", "pose_source", "roll", "pitch", "yaw_imu", "yaw_odom",
    "wheel", "range_m", "range_t_us", "colors", "battery_v", "battery_percent", "rtt_ms",
    "led", "screen", "arena", "mode", "link", "yaw_gyro", "stop_reason", "sound", "eyes",
    "pose_quality", "on_stand", "stream",
)
G_MPS2 = 9.80665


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


IMU_WEIGHT = 0.95


class YawUnwrapper:
    """Continuous angle from wrapped or already growing samples (display uses wrap_pi of it)."""

    def __init__(self):
        self.value = self._last = None

    def update(self, angle):
        if angle is None or not math.isfinite(angle):
            return self.value
        if self.value is None:
            self.value = angle
        else:
            self.value += wrap_pi(angle - self._last)
        self._last = angle
        return self.value


class WheelOdometry:
    """Host-side differential odometry from forward-positive wheel angles (rad)."""

    def __init__(self, wheel_radius_m, wheel_track_m):
        self.radius, self.track = wheel_radius_m, wheel_track_m
        self.reset()

    def reset(self):
        self.x = self.y = self.yaw = 0.0
        self._last = None
        self._last_t = None
        self._last_imu = None
        self.left_rad_s = self.right_rad_s = None

    def update(self, left_rad, right_rad, t_s, imu_yaw=None):
        """Integrate one encoder sample taken at t_s; returns (x, y, yaw).

        imu_yaw (continuous, counter-clockwise rad) blends the gyro heading change into the wheel yaw
        step: the wheels carry the translation, the gyro the turning (IMU_WEIGHT), as the firmware fusion.
        """
        if left_rad is None or right_rad is None:
            return self.x, self.y, self.yaw
        if self._last is not None:
            dl, dr = left_rad - self._last[0], right_rad - self._last[1]
            distance = (dl + dr) * self.radius / 2.0
            dyaw = (dr - dl) * self.radius / self.track
            if imu_yaw is not None and self._last_imu is not None:
                dyaw = IMU_WEIGHT * (imu_yaw - self._last_imu) + (1.0 - IMU_WEIGHT) * dyaw
            self.x += distance * math.cos(self.yaw + dyaw / 2.0)
            self.y += distance * math.sin(self.yaw + dyaw / 2.0)
            self.yaw = wrap_pi(self.yaw + dyaw)
            dt = t_s - self._last_t
            if dt >= 0.02:
                self.left_rad_s, self.right_rad_s = dl / dt, dr / dt
        if self._last is None or t_s - self._last_t >= 0.02:
            self._last_t = t_s
        self._last = (left_rad, right_rad)
        self._last_imu = imu_yaw
        return self.x, self.y, self.yaw


def _pose_delta(a, b):
    """(distance, |yaw change|) between two (x, y, yaw) poses."""
    return math.hypot(b[0] - a[0], b[1] - a[1]), abs(wrap_pi(b[2] - a[2]))


def _align(source, target):
    """Rigid transform (dx, dy, dyaw, cos, sin) taking pose `source` onto pose `target`."""
    dyaw = wrap_pi(target[2] - source[2])
    c, s = math.cos(dyaw), math.sin(dyaw)
    return (target[0] - (c * source[0] - s * source[1]), target[1] - (s * source[0] + c * source[1]), dyaw, c, s)


def _apply(transform, pose):
    dx, dy, dyaw, c, s = transform
    return (dx + c * pose[0] - s * pose[1], dy + s * pose[0] + c * pose[1], wrap_pi(pose[2] + dyaw))


class PoseSelector:
    """Per sample choice between the robot's own pose estimate and host wheel odometry fused with the IMU yaw.

    The device estimate is distrusted when the wheels travelled or turned over the last WINDOW_S while it
    stayed (nearly) where it was, or when it is missing; the output then follows the host source. Each switch
    re-aligns the new source onto the last output so the pose never jumps. hold=True (robot on a stand)
    freezes the output; the sources keep being tracked and are re-aligned on release.
    Quality: "ok" (device estimate), "device-stuck" / "device-missing" (host fallback), "no-data".
    """

    WINDOW_S = 1.5
    MIN_WHEEL_M, MIN_WHEEL_RAD = 0.04, 0.3
    STUCK_RATIO, STUCK_RAD = 0.2, 0.03

    def __init__(self):
        self.reset()

    def reset(self):
        self.source = None
        self.quality = "no-data"
        self._out = None
        self._transform = None
        self._events = deque()      # (t, wheel_m, wheel_rad, device_m, device_rad)
        self._last_dev = self._last_wheel = None
        self._using_device = None
        self._was_held = False

    def _stuck(self, t, device, wheel):
        wm = wr = dm = dr = 0.0
        if self._last_wheel is not None:
            wm, wr = _pose_delta(self._last_wheel, wheel)
        if device is not None and self._last_dev is not None:
            dm, dr = _pose_delta(self._last_dev, device)
        self._last_wheel = wheel
        self._last_dev = device
        self._events.append((t, wm, wr, dm, dr))
        while self._events and t - self._events[0][0] > self.WINDOW_S:
            self._events.popleft()
        sums = [sum(e[k] for e in self._events) for k in (1, 2, 3, 4)]
        wheel_m, wheel_rad, dev_m, dev_rad = sums
        if wheel_m >= self.MIN_WHEEL_M and dev_m < self.STUCK_RATIO * wheel_m:
            return True
        return wheel_rad >= self.MIN_WHEEL_RAD and dev_rad < self.STUCK_RAD

    def update(self, t, device, wheel, fused=None, hold=False):
        """t seconds; device / wheel / fused are (x, y, yaw) or None. Returns (pose or None, source, quality)."""
        if wheel is None and device is None:
            return self._out, self.source, "no-data"
        stuck = False if wheel is None else self._stuck(t, device, wheel)
        use_device = device is not None and not stuck
        if use_device:
            source, pose, quality = "device-estimate", device, "ok"
        else:
            host = fused if fused is not None else wheel
            if host is None:
                return self._out, self.source, "no-data"
            source = "host-odometry+imu" if fused is not None else "wheel-odometry"
            pose, quality = host, "device-missing" if device is None else "device-stuck"
        if hold and self._out is not None:
            self._was_held = True
            return self._out, self.source, self.quality
        if source != self.source or self._was_held or self._transform is None:
            self._transform = _align(pose, self._out) if self._out is not None else (0.0, 0.0, 0.0, 1.0, 0.0)
            self._was_held = False
        self._out = _apply(self._transform, pose)
        self.source, self.quality = source, quality
        return self._out, source, quality


def lift_evidence(wheel_w, gyro_z, wheel_a=None, accel_x=None):
    """One sample of 'wheels turn but the body does not' evidence: True lifted, False on the ground, None unknown.

    wheel_w: yaw rate implied by the wheel differential (rad/s); gyro_z: measured yaw rate (rad/s, same sign
    convention); wheel_a: wheel-implied longitudinal acceleration (m/s^2); accel_x: measured longitudinal
    acceleration (m/s^2). Thresholds follow the firmware slip rule (estimation.c: 0.3 rad/s + 25 %).
    """
    if wheel_w is not None and gyro_z is not None and abs(wheel_w) >= LIFT_MIN_W_RPS:
        return abs(wheel_w - gyro_z) > LIFT_SLIP_ABS_RPS + LIFT_SLIP_REL * abs(gyro_z)
    if wheel_a is not None and accel_x is not None and abs(wheel_a) >= LIFT_MIN_A_MPS2:
        return abs(accel_x) < LIFT_ACCEL_RATIO * abs(wheel_a)
    return None


LIFT_MIN_W_RPS = 0.6
LIFT_SLIP_ABS_RPS = 0.3
LIFT_SLIP_REL = 0.25
LIFT_MIN_A_MPS2 = 0.5
LIFT_ACCEL_RATIO = 0.25
LIFT_ON_S, LIFT_OFF_S = 0.5, 0.5


class LiftDetector:
    """Debounced lift_evidence: lifted after LIFT_ON_S of contradicting evidence, cleared after LIFT_OFF_S of
    consistent evidence (driving on the ground). No evidence (wheels still) keeps the state."""

    def __init__(self):
        self.lifted = False
        self._on = self._off = 0.0
        self._t = None
        self._speeds = deque()

    def reset(self):
        self.__init__()

    def update(self, t, left_rad_s, right_rad_s, gyro_z, accel_x_g, radius, track):
        dt = 0.0 if self._t is None else min(max(t - self._t, 0.0), 0.2)
        self._t = t
        wheel_w = wheel_a = None
        if left_rad_s is not None and right_rad_s is not None:
            wheel_w = (right_rad_s - left_rad_s) * radius / track
            v = (left_rad_s + right_rad_s) * radius / 2.0
            self._speeds.append((t, v))
            while self._speeds and t - self._speeds[0][0] > 0.35:
                self._speeds.popleft()
            if t - self._speeds[0][0] >= 0.25:
                wheel_a = (v - self._speeds[0][1]) / (t - self._speeds[0][0])
        accel_x = None if accel_x_g is None else accel_x_g * G_MPS2
        evidence = lift_evidence(wheel_w, gyro_z, wheel_a, accel_x)
        if evidence is True:
            self._on, self._off = self._on + dt, 0.0
        elif evidence is False:
            self._off, self._on = self._off + dt, 0.0
        if not self.lifted and self._on >= LIFT_ON_S:
            self.lifted = True
        elif self.lifted and self._off >= LIFT_OFF_S:
            self.lifted = False
        return self.lifted
