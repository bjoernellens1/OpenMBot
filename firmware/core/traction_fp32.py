# OpenMBot Anti-Slip / Traction-Control FP32 policy (MicroPython + CPython compatible, zero NumPy).
# Bit-accurate Python mirror of firmware/core/traction_fp32.h (TC4_tiny_6h: 10 -> 6 -> 2, 80 params = 320 B .rodata).
#
# Non-bypassable modulation:
#   scale_v = 0.18 + 0.82 * sigmoid(dv) in [0.18, 1.0]
#   scale_w = 0.25 + 0.75 * sigmoid(dw) in [0.25, 1.0]
#   v_out = v_req * scale_v, w_out = w_req * scale_w
# Can NEVER amplify above requested (v_req, w_req) or bypass deterministic safety shields.

import math

TRACTION_IN = 10
TRACTION_HID = 6
TRACTION_OUT = 2
TRACTION_PARAMS = 80
TRACTION_BYTES = 320
TRACTION_MIN_SV = 0.18
TRACTION_MIN_SW = 0.25


def _clamp(v, lo, hi):
    if v < lo:
        return lo
    if v > hi:
        return hi
    return v


class TractionControlFP32:
    """Bit-accurate Python mirror of firmware/core/traction_fp32.h (TC4_tiny_6h, 80 params / 320 B)."""

    W1 = (
        0.023061, 0.454779, 0.558772, -1.851449, 0.125463, -4.588258, -2.724378, -0.376837,
        -0.181443, 0.714590, -0.252589, 0.045769, 0.319810, 1.331644, -0.160050, 5.202705,
        2.247238, -0.372126, -0.335650, -1.068315, 0.590442, -0.642648, -2.929037, -0.478182,
        -0.349067, -2.623328, -1.064216, 0.759808, 0.122956, 0.653039, -0.191821, -0.196117,
        1.525635, 2.251464, 2.773820, -0.340823, -0.135199, 0.527236, 0.586004, -0.487986,
        0.001113, -0.282406, -1.331696, -2.122536, -1.098314, -6.070269, 1.686025, 0.747841,
        -0.111287, -1.098509, 1.217655, 0.917400, -0.407512, 2.373993, 0.776440, 3.309999,
        -1.058993, -0.016332, 0.386680, -2.194898,
    )
    B1 = (0.996671, -0.860811, 0.334394, -0.308785, 0.856399, 0.031711)
    W2 = (
        0.300523, -0.373521, 1.085010, -0.503407, -1.452975, -1.526812,
        0.941093, -0.863202, 0.314836, -0.759189, -0.899787, 0.236652,
    )
    B2 = (-0.065441, 0.559021)

    @classmethod
    def scales(cls, feats):
        """Return (scale_v in [0.18, 1.0], scale_w in [0.25, 1.0]) from 10 causal traction features."""
        hid = [0.0] * TRACTION_HID
        w1 = cls.W1
        b1 = cls.B1
        for h in range(TRACTION_HID):
            acc = b1[h]
            base = h * TRACTION_IN
            for i in range(TRACTION_IN):
                acc += w1[base + i] * feats[i]
            hid[h] = math.tanh(_clamp(acc, -12.0, 12.0))
        w2 = cls.W2
        b2 = cls.B2
        out0 = b2[0]
        out1 = b2[1]
        for h in range(TRACTION_HID):
            out0 += w2[h] * hid[h]
            out1 += w2[TRACTION_HID + h] * hid[h]
        dv = _clamp(out0, -12.0, 12.0)
        dw = _clamp(out1, -12.0, 12.0)
        sv = TRACTION_MIN_SV + (1.0 - TRACTION_MIN_SV) / (1.0 + math.exp(-dv))
        sw = TRACTION_MIN_SW + (1.0 - TRACTION_MIN_SW) / (1.0 + math.exp(-dw))
        return _clamp(sv, TRACTION_MIN_SV, 1.0), _clamp(sw, TRACTION_MIN_SW, 1.0)

    @classmethod
    def modulate(cls, feats, v_req, w_req):
        """Non-bypassable traction modulator: returns (v_req * scale_v, w_req * scale_w)."""
        sv, sw = cls.scales(feats)
        return v_req * sv, w_req * sw


class TractionStateTracker:
    """Zero-heap causal 10-feature builder & stateful modulator for 50 Hz runtime control loops."""

    __slots__ = ("track_m", "v_wheel_prev", "a_wheel_ema", "v_imu_fused", "v_prev_cmd", "prev_scale_v")

    def __init__(self, track_m=0.114):
        self.track_m = float(track_m)
        self.reset()

    def reset(self):
        self.v_wheel_prev = 0.0
        self.a_wheel_ema = 0.0
        self.v_imu_fused = 0.0
        self.v_prev_cmd = 0.0
        self.prev_scale_v = 1.0

    def step(self, v_req, w_req, v_l, v_r, a_imu_x, a_imu_y, gyro_z,
             imu_hf_vib=0.0, mic_hf_ratio=0.0, dt=0.02):
        """Build the 10 causal features and return (v_out, w_out, scale_v, scale_w, feats)."""
        dt = _clamp(float(dt), 1e-3, 0.1)
        v_wheel_enc = 0.5 * (v_l + v_r)
        w_enc_z = (v_r - v_l) / self.track_m
        a_wheel_raw = (v_wheel_enc - self.v_wheel_prev) / dt
        self.v_wheel_prev = v_wheel_enc
        self.a_wheel_ema = 0.55 * a_wheel_raw + 0.45 * self.a_wheel_ema

        if abs(v_wheel_enc) < 0.015 and abs(self.v_prev_cmd) < 0.02:
            self.v_imu_fused *= 0.65
        else:
            self.v_imu_fused = 0.90 * (self.v_imu_fused + a_imu_x * dt) + 0.10 * v_wheel_enc
        v_slip_est = v_wheel_enc - self.v_imu_fused

        a_req_x = (v_req - self.v_prev_cmd) / dt
        yaw_slip = w_enc_z - gyro_z
        wheel_asym = abs(v_l - v_r) - abs(w_req * self.track_m)

        feats = (
            _clamp(v_req / 0.45, -1.0, 1.0),
            _clamp(a_req_x / 3.0, -1.0, 1.0),
            _clamp((self.a_wheel_ema - a_imu_x) / 3.0, -1.0, 1.0),
            _clamp(v_slip_est / 0.25, -1.0, 1.0),
            _clamp(yaw_slip / 2.0, -1.0, 1.0),
            _clamp(wheel_asym / 0.25, -1.0, 1.0),
            _clamp(abs(a_imu_y) / 3.0, 0.0, 1.0),
            _clamp(imu_hf_vib / 0.35, 0.0, 1.0),
            _clamp(mic_hf_ratio, 0.0, 1.0),
            _clamp(self.prev_scale_v, TRACTION_MIN_SV, 1.0),
        )
        sv, sw = TractionControlFP32.scales(feats)
        v_out = v_req * sv
        w_out = w_req * sw
        self.prev_scale_v = sv
        self.v_prev_cmd = v_out
        return v_out, w_out, sv, sw, feats
