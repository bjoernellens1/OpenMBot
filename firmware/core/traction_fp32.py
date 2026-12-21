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
        0.141221, 0.410933, 0.721495, -1.813387, 0.145199, -4.614857, -2.657419, -0.383881,
        -0.195311, 0.626624, -0.271612, 0.073618, 0.245305, 1.382432, -0.109190, 5.110922,
        2.284168, -0.314732, -0.313991, -1.075968, 0.597927, -0.638613, -2.891486, -0.513400,
        -0.290053, -2.663280, -0.992960, 0.728255, 0.191466, 0.665432, -0.194131, -0.216195,
        1.505044, 2.152358, 2.715491, -0.261079, -0.217440, 0.504287, 0.536740, -0.451057,
        0.006295, -0.236627, -1.350680, -2.096159, -0.982709, -6.132212, 1.611192, 0.579044,
        -0.154157, -1.070432, 1.163362, 1.022280, -0.403271, 2.289458, 0.726781, 3.371166,
        -1.042270, -0.078315, 0.372689, -2.289009,
    )
    B1 = (1.011126, -0.894548, 0.324282, -0.336537, 0.848637, 0.112085)
    W2 = (
        0.290636, -0.377300, 1.034292, -0.538218, -1.489257, -1.542606, 0.830825, -0.875167,
        0.173571, -0.746113, -0.810089, 0.242275,
    )
    B2 = (-0.093561, 0.538311)

    @classmethod
    def scales(cls, feats):
        """Return (scale_v in [0.18, 1.0], scale_w in [0.25, 1.0]) from 10 causal traction features. Fails closed on NaN/Inf."""
        for i in range(TRACTION_IN):
            if not math.isfinite(feats[i]):
                return TRACTION_MIN_SV, TRACTION_MIN_SW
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
        """Non-bypassable traction modulator: returns (v_req * scale_v, w_req * scale_w). Fails closed on NaN/Inf."""
        if not (math.isfinite(v_req) and math.isfinite(w_req)):
            return 0.0, 0.0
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
        if not all(math.isfinite(x) for x in (v_req, w_req, v_l, v_r, a_imu_x, a_imu_y, gyro_z, imu_hf_vib, mic_hf_ratio, dt)):
            return 0.0, 0.0, TRACTION_MIN_SV, TRACTION_MIN_SW, (0.0,) * TRACTION_IN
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
