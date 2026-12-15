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
    "t_dev_us", "pose_t_us", "t_host_us", "pose", "pose_source", "roll", "pitch", "yaw_imu", "yaw_imu_odom", "yaw_odom",
    "wheel", "range_m", "range_t_us", "colors", "colors_raw", "color_source", "battery_v", "battery_percent", "rtt_ms",
    "led", "screen", "arena", "mode", "link", "yaw_gyro", "stop_reason", "sound", "eyes",
    "pose_quality", "on_stand", "stream", "slam",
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

    def __init__(self, wheel_radius_m, wheel_track_m, *, left_scale=1.0, right_scale=1.0,
                 gyro_weight=IMU_WEIGHT, gyro_scale=1.0, gyro_bias_rps=0.0):
        self.radius, self.track = wheel_radius_m, wheel_track_m
        self.left_scale, self.right_scale = left_scale, right_scale
        self.gyro_weight, self.gyro_scale, self.gyro_bias_rps = gyro_weight, gyro_scale, gyro_bias_rps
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
        if self._last_t is not None and t_s <= self._last_t:
            if t_s < self._last_t - 1.0:  # an encoder clock restarted; keep world pose but rebase the input
                self._last = self._last_t = self._last_imu = None
                self.left_rad_s = self.right_rad_s = None
            else:
                return self.x, self.y, self.yaw
        if self._last is not None:
            dl, dr = left_rad - self._last[0], right_rad - self._last[1]
            dt = t_s - self._last_t
            left, right = dl * self.left_scale, dr * self.right_scale
            distance = (left + right) * self.radius / 2.0
            dyaw = (right - left) * self.radius / self.track
            if imu_yaw is not None and self._last_imu is not None:
                gyro_step = (imu_yaw - self._last_imu - self.gyro_bias_rps * dt) * self.gyro_scale
                weight = self.gyro_weight
                if weight and abs(dyaw - gyro_step) > LIFT_SLIP_ABS_RPS * dt + LIFT_SLIP_REL * abs(gyro_step):
                    weight = 1.0   # yaw under rotational slip comes from the body gyro
                dyaw += weight * (gyro_step - dyaw)
            self.x += distance * math.cos(self.yaw + dyaw / 2.0)
            self.y += distance * math.sin(self.yaw + dyaw / 2.0)
            self.yaw = wrap_pi(self.yaw + dyaw)
            if dt >= 0.02:
                self.left_rad_s, self.right_rad_s = dl / dt, dr / dt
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
    Quality: "ok" (device estimate), "device-stuck" / "device-missing" / "device-jump" (host fallback),
    "wheel-slip" (pose held), "no-data".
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
        self._host_reason = None
        self._was_held = False
        self._device_sample = None
        self._device_plausible = True
        self._check_device_yaw = True

    @property
    def heading_offset(self):
        return 0.0 if self._transform is None else self._transform[2]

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

    def _accept_device(self, device, stamp_us, check_yaw):
        if self._device_sample is not None:
            last_us, last = self._device_sample
            dt = (stamp_us - last_us) / 1e6
            if -1.0 <= dt < 0:
                return False
            if dt == 0:
                return self._device_plausible and device == last
            distance, yaw = _pose_delta(last, device)
            # Allow noise and speeds above the commanded limits. Reject frame swaps from older firmware,
            # which may alternate between raw and gyro-fused x/y/yaw when the gyro briefly goes stale.
            self._device_plausible = dt > 0 and distance <= 0.03 + 1.2 * dt and (not (check_yaw and self._check_device_yaw) or yaw <= 0.12 + 6.0 * dt)
        self._device_sample = stamp_us, device
        self._check_device_yaw = check_yaw
        return self._device_plausible

    def update(self, t, device, wheel, fused=None, hold=False, *, device_stamp_us=None, prefer_host=False, check_yaw=True):
        """t seconds; device / wheel / fused are (x, y, yaw) or None. Returns (pose or None, source, quality)."""
        if (device is not None and device_stamp_us is not None and self._device_sample is not None
                and device_stamp_us < self._device_sample[0] - 1_000_000):
            # A reboot opens a fresh device pose stream. Re-align it to the last good display pose.
            previous = self._out
            self.reset()
            self._out = previous
        jumped = device is not None and device_stamp_us is not None and not self._accept_device(device, device_stamp_us, check_yaw)
        if jumped:
            self._host_reason = "device-jump"
        if hold and self._out is not None:
            self._was_held = True
            if wheel is not None:
                self._stuck(t, None if jumped else device, wheel)
            return self._out, self.source, "wheel-slip"
        if jumped:
            device = None
        if wheel is None and device is None:
            return self._out, self.source, "device-jump" if jumped else "no-data"
        stuck = False if wheel is None else self._stuck(t, device, wheel)
        if stuck and device is not None and self._host_reason is None:
            self._host_reason = "device-stuck"
        # A device that swaps between two pose frames may look good for a frame or two in either.
        # Keep the continuous host track for the session once the device estimate fails.
        use_device = device is not None and (wheel is None or not (self._host_reason or prefer_host))
        if use_device:
            source, pose, quality = "device-estimate", device, "ok"
        else:
            host = fused if fused is not None else wheel
            if host is None:
                return self._out, self.source, "no-data"
            source = "host-odometry+imu" if fused is not None else "wheel-odometry"
            pose = host
            quality = self._host_reason or ("ok" if prefer_host else "device-missing")
        if source != self.source or self._was_held or self._transform is None:
            self._transform = _align(pose, self._out) if self._out is not None else (0.0, 0.0, 0.0, 1.0, 0.0)
            self._was_held = False
        self._out = _apply(self._transform, pose)
        self.source, self.quality = source, quality
        return self._out, source, quality


class HandlingPreview:
    """Short, rest-to-rest IMU travel for visualization, independent of odometry."""

    MAX_BURST_S = 1.3
    MAX_HEIGHT_M = 0.65
    MAX_LATERAL_M = 0.35
    QUIET_G = 0.025
    START_G = 0.05

    def __init__(self):
        self.reset()

    def reset(self):
        self.position = self.velocity = self.previous = (0.0, 0.0, 0.0)
        self.origin = self.position
        self.elapsed = self.quiet = 0.0
        self.baseline = (0.0, 0.0, 1.0)
        self.last = None
        self.moving = False

    def _abort(self):
        if self.moving:
            self.position = self.origin
        self.velocity = self.previous = (0.0, 0.0, 0.0)
        self.quiet = 0.0
        self.moving = False

    def _display(self):
        x, y, z = self.position
        return (x, y, z) if z > 0 else (0.0, 0.0, 0.0)

    def update(self, stamp_us, acceleration_g, q, gyro_rps, *, wheels_quiet):
        if not wheels_quiet:
            self.reset()
            return self.position
        if stamp_us == self.last:
            return self._display()
        dt = (stamp_us - self.last) / 1e6 if self.last is not None else 0
        if dt < 0 or dt > 0.15:
            self.reset()
        self.last = stamp_us
        w, x, y, z = q
        ax, ay, az = acceleration_g
        # Rotate the accelerometer into world FLU using v + 2*qv x (qv x v + qw*v).
        cx, cy, cz = y * az - z * ay + w * ax, z * ax - x * az + w * ay, x * ay - y * ax + w * az
        world = (ax + 2 * (y * cz - z * cy), ay + 2 * (z * cx - x * cz), az + 2 * (x * cy - y * cx))
        if dt <= 0 or dt > 0.15 or gyro_rps > 0.8 or math.hypot(*world[:2]) > 0.35 or abs(world[2] - 1) > 0.7:
            # Rapid rotations can accelerate an off-centre IMU. Hold settled
            # travel and drop the integration across an unreliable burst.
            self._abort()
            return self._display()
        residual = tuple(value - bias for value, bias in zip(world, self.baseline))
        quiet_acceleration = math.hypot(*residual) < self.QUIET_G
        airborne = self.position[2] > 0.02
        if not self.moving:
            if quiet_acceleration:
                self.quiet += dt
                self.baseline = tuple(bias + dt * error for bias, error in zip(self.baseline, residual))
            elif self.quiet >= 0.14 and (residual[2] >= self.START_G or
                                         (airborne and math.hypot(*residual) >= self.START_G)):
                self.moving = True
                self.origin, self.elapsed, self.quiet = self.position, 0.0, 0.0
            else:
                self.quiet = 0.0
        acceleration = tuple(value * 9.80665 for value in residual)
        if self.moving:
            velocity = tuple(v + 0.5 * (before + after) * dt
                             for v, before, after in zip(self.velocity, self.previous, acceleration))
            self.position = tuple(p + 0.5 * (before + after) * dt
                                  for p, before, after in zip(self.position, self.velocity, velocity))
            self.velocity, self.elapsed = velocity, self.elapsed + dt
            self.quiet = self.quiet + dt if quiet_acceleration else 0.0
            if self.quiet >= 0.12:
                # Endpoint is at rest. Remove displacement from a linear velocity drift.
                self.position = tuple(p - 0.5 * v * self.elapsed for p, v in zip(self.position, velocity))
                self.velocity, self.moving = (0.0, 0.0, 0.0), False
                if self.position[2] < 0.02:
                    self.position = self.velocity
            dx, dy, height = self.position
            if self.elapsed > self.MAX_BURST_S or not -0.07 <= height <= self.MAX_HEIGHT_M or math.hypot(dx, dy) > self.MAX_LATERAL_M:
                self.position = self.origin
                self._abort()
        self.previous = acceleration
        return self._display()


def lift_evidence(wheel_w, gyro_z, wheel_a=None, accel_x=None):
    """One sample of 'wheels turn but the body does not' evidence: True lifted, False on the ground, None unknown.

    wheel_w: yaw rate implied by the wheel differential (rad/s); gyro_z: measured yaw rate (rad/s, same sign
    convention); wheel_a: wheel-implied longitudinal acceleration (m/s^2); accel_x: measured longitudinal
    acceleration (m/s^2). Thresholds follow the firmware slip rule (estimation.c: 0.3 rad/s + 25 %).
    """
    if wheel_w is not None and gyro_z is not None and abs(wheel_w) >= LIFT_MIN_W_RPS:
        slip = abs(wheel_w - gyro_z) > LIFT_SLIP_ABS_RPS + LIFT_SLIP_REL * abs(gyro_z)
        if slip and abs(gyro_z) >= 0.25:
            return False   # the chassis is turning with reduced grip; do not treat it as stationary
        return slip
    if wheel_a is not None and accel_x is not None and abs(wheel_a) >= LIFT_MIN_A_MPS2:
        return abs(accel_x) < LIFT_ACCEL_RATIO * abs(wheel_a)
    return None


LIFT_MIN_W_RPS = 0.6
LIFT_SLIP_ABS_RPS = 0.3
LIFT_SLIP_REL = 0.25
LIFT_MIN_A_MPS2 = 0.5
LIFT_ACCEL_RATIO = 0.25
LIFT_ON_S, LIFT_OFF_S = 0.5, 0.5
LIFT_RANGE_WINDOW_S = 0.6
LIFT_RANGE_ON_S = 0.25  # the independently stamped echo window already supplies persistence


class LiftDetector:
    """Debounced lift_evidence: lifted after LIFT_ON_S of contradicting evidence, cleared after LIFT_OFF_S of
    consistent evidence (driving on the ground). No evidence (wheels still) keeps the state."""

    def __init__(self):
        self.lifted = False
        self._on = self._off = 0.0
        self._t = None
        self._speeds = deque()
        self._echoes = deque()

    def reset(self):
        self.__init__()

    def _range_evidence(self, speed, wheel_w, accel_x, near_echo):
        if near_echo is None:
            self._echoes.clear()
            return None
        stamp, distance, yaw = near_echo
        echoes = self._echoes
        if echoes and stamp < echoes[-1][0]:
            echoes.clear()
        if not echoes or stamp > echoes[-1][0]:
            echoes.append(near_echo)
        while echoes and stamp - echoes[0][0] > LIFT_RANGE_WINDOW_S:
            echoes.popleft()
        # A near, fixed reflector constrains forward travel when the chassis heading is steady.
        # Require separate echo samples and a quiet, gravity-compensated IMU.
        if (speed is None or abs(speed) < 0.08 or abs(wheel_w) >= LIFT_MIN_W_RPS
                or stamp - echoes[0][0] < 0.25
                or any(abs(wrap_pi(yaw - echo[2])) > 0.06 for echo in echoes)):
            return None
        if (distance - echoes[0][1]) * speed < 0 and abs(distance - echoes[0][1]) > 0.03:
            return False
        ranges = [echo[1] for echo in echoes]
        if max(ranges) <= 0.25 and max(ranges) - min(ranges) <= 0.015 and accel_x is not None and abs(accel_x) < 0.35:
            return True
        return None

    def update(self, t, left_rad_s, right_rad_s, gyro_z, accel_x_g, radius, track,
               *, pitch=None, near_echo=None):
        dt = 0.0 if self._t is None else min(max(t - self._t, 0.0), 0.2)
        self._t = t
        wheel_w = wheel_a = v = None
        if left_rad_s is not None and right_rad_s is not None:
            wheel_w = (right_rad_s - left_rad_s) * radius / track
            v = (left_rad_s + right_rad_s) * radius / 2.0
            self._speeds.append((t, v))
            while self._speeds and t - self._speeds[0][0] > 0.35:
                self._speeds.popleft()
            if t - self._speeds[0][0] >= 0.25:
                wheel_a = (v - self._speeds[0][1]) / (t - self._speeds[0][0])
        accel_x = None if accel_x_g is None else (accel_x_g + (math.sin(pitch) if pitch is not None else 0)) * G_MPS2
        evidence = lift_evidence(wheel_w, gyro_z, wheel_a, accel_x)
        range_evidence = self._range_evidence(v, wheel_w, accel_x if pitch is not None else None, near_echo)
        if range_evidence is not None:
            evidence = range_evidence
        if evidence is True:
            self._on, self._off = self._on + dt, 0.0
        elif evidence is False:
            self._off, self._on = self._off + dt, 0.0
        on_s = LIFT_RANGE_ON_S if range_evidence is True else LIFT_ON_S
        if not self.lifted and self._on >= on_s:
            self.lifted = True
        elif self.lifted and self._off >= LIFT_OFF_S:
            self.lifted = False
        return self.lifted
