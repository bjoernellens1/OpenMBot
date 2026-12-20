# OpenMBot One-Wheel Dynamic Balance & Surfing FP32 policy (MicroPython + CPython compatible, zero NumPy).
# Bit-accurate Python mirror of firmware/core/onewheel_fp32.h (80 params = 320 B .rodata).
#
# Bounded wheel duty commands:
#   u_left  = tanh(out[0]) in [-1.0, 1.0]
#   u_right = tanh(out[1]) in [-1.0, 1.0]
# Uses strictly stock 200 Hz IMU + 50 Hz wheel encoders (zero privileged ground truth).

import math

ONEWHEEL_IN = 10
ONEWHEEL_HID = 6
ONEWHEEL_OUT = 2
ONEWHEEL_PARAMS = 80
ONEWHEEL_BYTES = 320
_G_MPS2 = 9.80665


def _clamp(v, lo, hi):
    if v < lo:
        return lo
    if v > hi:
        return hi
    return v


class OneWheelFP32:
    """Bit-accurate Python mirror of firmware/core/onewheel_fp32.h (80 params / 320 B)."""

    W1 = (
        1.323134, 0.272668, -0.276028, -0.652277, 0.471069, 0.627196, -0.466831, -0.785366,
        -1.382766, 0.684085, -1.002482, -0.885020, 0.386411, -0.706641, -0.329086, -0.454879,
        0.406963, 0.455694, 0.405083, -0.362726, 2.731495, 2.189141, 0.008199, 1.261976,
        -0.720991, 0.298302, -0.953164, -0.207970, 1.146157, -0.030112, -2.156706, -1.355438,
        0.419178, -0.844132, 0.002868, 0.215168, 0.464879, 0.017088, -0.381921, -0.123372,
        -1.338845, 0.759589, 0.772364, -0.113361, 0.332465, -0.055173, -0.757738, 0.861934,
        -1.104733, 0.829022, 1.235309, 0.735783, 0.288612, -0.249682, 0.121233, 0.499285,
        -0.762417, 0.618509, 0.095186, -0.273923,
    )
    B1 = (
        0.234959, 0.589933, -1.796229, 1.690502, 0.626754, -0.315142,
    )
    W2 = (
        -0.508490, 0.540540, -0.332016, 0.092223, -0.911612, 0.696748, 0.730582, -0.116809,
        1.098419, -0.626835, -0.532805, -0.282871,
    )
    B2 = (
        0.053226, -0.659975,
    )

    @classmethod
    def act(cls, feats):
        """Return bounded (u_left, u_right) in [-1.0, 1.0] from 10 causal IMU+encoder features."""
        hid = [0.0] * ONEWHEEL_HID
        w1 = cls.W1
        b1 = cls.B1
        for h in range(ONEWHEEL_HID):
            acc = b1[h]
            base = h * ONEWHEEL_IN
            for i in range(ONEWHEEL_IN):
                acc += w1[base + i] * feats[i]
            hid[h] = math.tanh(_clamp(acc, -12.0, 12.0))
        w2 = cls.W2
        b2 = cls.B2
        out0 = b2[0]
        out1 = b2[1]
        for h in range(ONEWHEEL_HID):
            out0 += w2[h] * hid[h]
            out1 += w2[ONEWHEEL_HID + h] * hid[h]
        ul = math.tanh(_clamp(out0, -12.0, 12.0))
        ur = math.tanh(_clamp(out1, -12.0, 12.0))
        return _clamp(ul, -1.0, 1.0), _clamp(ur, -1.0, 1.0)


class OneWheelStateTracker:
    """Zero-heap causal 10-feature builder & complementary attitude filter for 50 Hz runtime control."""

    __slots__ = ("roll_est", "pitch_est", "prev_ur", "launched", "settled_s")

    def __init__(self):
        self.reset()

    def reset(self):
        self.roll_est = 0.0
        self.pitch_est = 0.0
        self.prev_ur = 0.0
        self.launched = False
        self.settled_s = 0.0

    def update_imu(self, ax, ay, az, gx, gy, dt=0.005):
        """Update 200 Hz gyro-dominant accel-gated complementary roll/pitch estimate."""
        dt = _clamp(float(dt), 1e-4, 0.05)
        r_pred = self.roll_est + gx * dt
        p_pred = self.pitch_est - gy * dt
        a_norm = math.sqrt(ax * ax + ay * ay + az * az)
        if abs(a_norm - _G_MPS2) < 2.2:
            r_acc = math.atan2(ay, az)
            p_acc = math.atan2(ax, math.hypot(ay, az))
            self.roll_est = 0.985 * r_pred + 0.015 * r_acc
            self.pitch_est = 0.985 * p_pred + 0.015 * p_acc
        else:
            self.roll_est = r_pred
            self.pitch_est = p_pred
        self.roll_est = _clamp(self.roll_est, -3.14, 3.14)
        self.pitch_est = _clamp(self.pitch_est, -1.55, 1.55)

    def step(self, wx, wy, wz, a_imu_y, a_imu_z, v_l, v_r, dt=0.02):
        """Build 10 causal features and return (u_left, u_right, feats)."""
        feats = (
            _clamp(self.roll_est / 1.0, -1.5, 1.5),
            _clamp(wx / 6.0, -1.5, 1.5),
            _clamp(self.pitch_est / 0.8, -1.5, 1.5),
            _clamp(wy / 6.0, -1.5, 1.5),
            _clamp(wz / 8.0, -1.5, 1.5),
            _clamp(a_imu_y / 12.0, -1.5, 1.5),
            _clamp(a_imu_z / 12.0, -1.5, 1.5),
            _clamp(v_r / 1.2, -1.5, 1.5),
            _clamp((v_l - v_r) / 1.2, -1.5, 1.5),
            _clamp(self.prev_ur, -1.0, 1.0),
        )
        if not self.launched and (self.roll_est > math.radians(6.5) or wx > 1.6):
            self.launched = True
        if self.launched:
            if abs(self.roll_est) < math.radians(4.5) and abs(wx) < 0.9:
                self.settled_s += _clamp(float(dt), 1e-3, 0.1)
            else:
                self.settled_s = 0.0
        if self.launched and self.settled_s >= 0.14:
            ul, ur = 0.0, 0.0
        else:
            ul, ur = OneWheelFP32.act(feats)
        self.prev_ur = ur
        return ul, ur, feats
