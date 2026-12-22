# OpenMBot Grip-Aware Controlled Wheelies & Ground Acrobatics FP32 Policy
# (MicroPython + CPython compatible, zero NumPy).
# Bit-accurate Python mirror of firmware/core/wheelie_fp32.h.
#
# Reuses TractionStateTracker from firmware/core/traction_fp32.py for causal slip/IMU/encoder
# features combined with causal complementary-filtered chassis pitch and pitch rate.
#
# Two compact modes inside <= 512 B total .rodata (0 B static internal DRAM):
#   - WHEELIE_MODE_STOCK (0):     10 -> 4 -> 2 (54 params = 216 B .rodata)
#       Dynamic hovering wheelie, 10/15/20 mm curb-hop, and controlled 180 deg drift J-turn.
#   - WHEELIE_MODE_BALLASTED (1): 10 -> 5 -> 2 (67 params = 268 B .rodata)
#       Continuous multi-second inverted-pendulum two-wheel balance + commanded driving/turning.
#
# Strictly bounded motor duty outputs: u_v, u_w, u_l, u_r in [-1.0, 1.0].

import math

from firmware.core.traction_fp32 import TractionStateTracker

WHEELIE_IN = 10
WHEELIE_OUT = 2
WHEELIE_MODE_STOCK = 0
WHEELIE_MODE_BALLASTED = 1
WHEELIE_MODE_BIG_WHEELS = 2
WHEELIE_BIG_WHEEL_EQ_PITCH_RAD = 0.982132

WHEELIE_STOCK_HID = 4
WHEELIE_BAL_HID = 5
WHEELIE_STOCK_PARAMS = 54
WHEELIE_BAL_PARAMS = 67
WHEELIE_TOTAL_PARAMS = 121
WHEELIE_TOTAL_BYTES = 484
WHEELIE_BIG_HID = 5
WHEELIE_BIG_PARAMS = 67
WHEELIE_BIG_BYTES = 268
WHEELIE_ALL_BYTES = 752

_GRAV = 9.80665


def _clamp(v, lo, hi):
    if v < lo:
        return lo
    if v > hi:
        return hi
    return v


def _tanh(x):
    return math.tanh(_clamp(x, -12.0, 12.0))


class WheeliePolicyFP32:
    """Bit-accurate Python mirror of firmware/core/wheelie_fp32.h (<= 512 B .rodata)."""

    # --- BEGIN AUTO-GENERATED WEIGHTS ---
    STOCK_HID = 4
    STOCK_W1 = (
        2.641135, 1.445146, -1.194441, -0.151233, -0.185086, -0.067787, -0.226767, 0.109165,
        0.467577, 0.602952, 1.462630, -0.053184, -0.892868, 0.610777, -0.007881, 0.656211,
        0.003910, 0.085412, 0.121602, -3.424435, 1.347704, 1.914198, -0.542344, -1.127776,
        -0.014482, -0.200893, -0.062282, -0.186163, -0.073853, -0.221978, 0.722594, 1.234868,
        -0.338096, 0.788790, -0.001849, -0.218474, 0.026102, -0.178518, -0.032220, -0.290665,
    )
    STOCK_B1 = (0.585440, 1.688218, -0.204906, -0.183593)
    STOCK_W2 = (1.170105, -1.456770, -1.305165, -0.302977, -0.028931, 0.076224, 0.964624, -1.261325)
    STOCK_B2 = (0.566250, -0.095761)

    BAL_HID = 5
    BAL_W1 = (
        0.981812, 0.685229, -0.450459, 1.003454, -0.166056, -0.397970, -0.075737, -0.202258,
        0.071856, -1.281300, 0.752023, -2.924433, -0.013904, -0.512068, -0.719096, -0.282191,
        -0.158973, -0.177932, -1.128069, 0.649290, 0.201582, 0.751110, -1.403340, -0.219629,
        -1.251879, -0.673812, -0.164935, -0.971758, -0.797173, -1.058998, -1.768479, -1.326683,
        0.492406, 0.713033, 0.077499, 0.233943, 0.009260, -0.166301, 0.112737, 1.086145,
        0.108780, 1.858555, 0.135030, 0.772996, 0.763798, 0.210928, 0.276349, 0.571733,
        0.938205, -0.534086,
    )
    BAL_B1 = (-0.193673, -0.643496, 0.613174, -0.003747, 0.897822)
    BAL_W2 = (
        -1.375124, 1.912058, -1.946700, 1.810845, -1.533839, -0.526661, -0.316582, 0.284909,
        -0.473654, -0.292519,
    )
    BAL_B2 = (0.296919, -0.088969)

    BIG_HID = 5
    BIG_W1 = (
        1.454144, 1.146477, -0.347090, 1.168502, 0.748823, -0.867358, -0.225161, 0.189459,
        0.822126, -0.629486, 0.281488, -3.098352, 0.362459, -0.383250, -1.255568, 0.090904,
        -0.797946, -0.337798, -0.328601, 0.035153, 0.673594, 1.749511, -1.950329, -0.327800,
        -1.210133, -0.031834, -0.519956, -1.445102, -0.788732, -0.854586, -1.602852, -1.119034,
        0.498190, 0.288413, -0.336180, 0.033348, -0.630319, -0.336150, -0.413582, 1.604709,
        0.369127, 1.642433, -0.386369, 0.924580, 0.581939, -0.254024, 0.199118, 1.134081,
        1.076046, -0.515645,
    )
    BIG_B1 = (
        -0.514919, -0.617986, 0.734075, 0.146661, 0.872254,
    )
    BIG_W2 = (
        -1.871879, 1.984378, -1.233996, 1.727636, -1.164940, -1.376705, -0.233097, 0.165558,
        -1.423251, -0.375206,
    )
    BIG_B2 = (0.311812, 0.273646)
    # --- END AUTO-GENERATED WEIGHTS ---

    @classmethod
    def _forward(cls, x, nh, w1, b1, w2, b2):
        if nh <= 0:
            o0 = b1[0]
            o1 = b1[1]
            for i in range(WHEELIE_IN):
                xi = x[i]
                o0 += w1[i] * xi
                o1 += w1[WHEELIE_IN + i] * xi
            return _tanh(o0), _tanh(o1)
        hid = [0.0] * nh
        for h in range(nh):
            acc = b1[h]
            base = h * WHEELIE_IN
            for i in range(WHEELIE_IN):
                acc += w1[base + i] * x[i]
            hid[h] = _tanh(acc)
        o0 = b2[0]
        o1 = b2[1]
        for h in range(nh):
            hh = hid[h]
            o0 += w2[h] * hh
            o1 += w2[nh + h] * hh
        return _tanh(o0), _tanh(o1)

    @classmethod
    def step(cls, mode, feats):
        """Return strictly bounded linear & yaw motor duties (u_v, u_w) in [-1.0, 1.0]."""
        if mode == WHEELIE_MODE_BIG_WHEELS:
            return cls._forward(
                feats, cls.BIG_HID, cls.BIG_W1, cls.BIG_B1, cls.BIG_W2, cls.BIG_B2
            )
        if mode == WHEELIE_MODE_BALLASTED:
            return cls._forward(
                feats, cls.BAL_HID, cls.BAL_W1, cls.BAL_B1, cls.BAL_W2, cls.BAL_B2
            )
        return cls._forward(
            feats, cls.STOCK_HID, cls.STOCK_W1, cls.STOCK_B1, cls.STOCK_W2, cls.STOCK_B2
        )

    @classmethod
    def wheel_duties(cls, mode, feats):
        """Return strictly bounded (u_left, u_right) motor duties in [-1.0, 1.0]."""
        u_v, u_w = cls.step(mode, feats)
        return _clamp(u_v - u_w, -1.0, 1.0), _clamp(u_v + u_w, -1.0, 1.0)


class WheelieStateTracker:
    """Zero-heap causal 10-feature builder reusing TractionStateTracker + IMU complementary pitch.

    Feature order (10 floats, zero privileged ground truth):
      0: pitch_rad    (causal complementary-filtered chassis pitch / 0.55, positive = nose up)
      1: pitch_rate   (200 Hz IMU -gyro_y / 6.0, positive = pitching nose up)
      2: v_wheel      (50 Hz encoder linear speed / 1.0)
      3: w_yaw        ((gyro_z - w_req) / 6.0; equals gyro_z/6 when w_req == 0)
      4: a_mismatch   (TractionStateTracker: (a_wheel_ema - a_lin_x) / 3.0)
      5: v_slip_est   (TractionStateTracker: v_slip_est / 0.25)
      6: yaw_slip     (TractionStateTracker: yaw_slip / 2.0)
      7: imu_hf_vib   (TractionStateTracker: imu_hf_vib / 0.35)
      8: prev_v       (previous linear duty command u_v in [-1, 1])
      9: target_pitch (commanded target pitch / 0.55; negative encodes J-turn brake/flick)
    """

    __slots__ = (
        "traction",
        "pitch_est",
        "pitch_offset_rad",
        "yaw_est",
        "x_odo",
        "v_wheel_lpf",
        "prev_v",
        "gyro_bias_x",
        "gyro_bias_y",
        "gyro_bias_z",
        "_gyro_cal_sum_x",
        "_gyro_cal_sum_y",
        "_gyro_cal_sum_z",
        "_gyro_cal_n",
    )

    def __init__(self, track_m=0.114, pitch_offset_rad=0.0):
        self.pitch_offset_rad = float(pitch_offset_rad)
        self.traction = TractionStateTracker(track_m=track_m)
        self.reset()

    def reset(self):
        self.traction.reset()
        self.pitch_est = 0.0
        self.yaw_est = 0.0
        self.x_odo = 0.0
        self.v_wheel_lpf = 0.0
        self.prev_v = 0.0
        self.gyro_bias_x = 0.0
        self.gyro_bias_y = 0.0
        self.gyro_bias_z = 0.0
        self._gyro_cal_sum_x = 0.0
        self._gyro_cal_sum_y = 0.0
        self._gyro_cal_sum_z = 0.0
        self._gyro_cal_n = 0

    def calibrate_rest_gyro(self, gx, gy, gz, max_abs_rps=0.5):
        """Accumulate one causal stationary gyro sample (rad/s) and update rest bias."""
        gx, gy, gz = float(gx), float(gy), float(gz)
        if any(math.isnan(v) or math.isinf(v) or abs(v) > max_abs_rps for v in (gx, gy, gz)):
            return False
        self._gyro_cal_sum_x += gx
        self._gyro_cal_sum_y += gy
        self._gyro_cal_sum_z += gz
        self._gyro_cal_n += 1
        inv = 1.0 / self._gyro_cal_n
        self.gyro_bias_x = self._gyro_cal_sum_x * inv
        self.gyro_bias_y = self._gyro_cal_sum_y * inv
        self.gyro_bias_z = self._gyro_cal_sum_z * inv
        return True

    def remove_gyro_bias(self, gx, gy, gz):
        """Return bias-compensated (gx, gy, gz) using causal startup rest calibration."""
        return (
            gx - self.gyro_bias_x,
            gy - self.gyro_bias_y,
            gz - self.gyro_bias_z,
        )

    def update_imu_200hz(self, sf_x, sf_z, pitch_rate, gyro_z, dt=0.005):
        """Causal 200 Hz IMU attitude update with encoder-accel-compensated gravity tilt."""
        dt = _clamp(float(dt), 1e-4, 0.05)
        self.pitch_est = _clamp(self.pitch_est + pitch_rate * dt, -1.5, 1.5)
        self.yaw_est = math.atan2(
            math.sin(self.yaw_est + gyro_z * dt),
            math.cos(self.yaw_est + gyro_z * dt),
        )
        # Subtract causal encoder linear acceleration before computing gravity angle
        # so hard forward acceleration during wheelies does not bias pitch_est!
        a_x_grav = sf_x - _clamp(self.traction.a_wheel_ema, -4.5, 4.5)
        if sf_z > 2.0:
            p_acc = math.atan2(a_x_grav, sf_z)
            # Tighter accel weight under strong slip/dynamic motion, stronger when calm
            dyn_err = abs(math.hypot(a_x_grav, sf_z) - _GRAV)
            alpha_acc = 0.015 if dyn_err < 1.2 else 0.003
            self.pitch_est = _clamp(
                (1.0 - alpha_acc) * self.pitch_est + alpha_acc * p_acc, -1.5, 1.5
            )

    def build_features(
        self,
        v_l,
        v_r,
        sf_x,
        sf_y,
        pitch_rate,
        gyro_z,
        imu_hf_vib,
        target_pitch,
        w_req=0.0,
        v_req_hint=0.0,
        dt=0.02,
    ):
        """Run one 50 Hz causal feature update using TractionStateTracker and return 10 features."""
        dt = _clamp(float(dt), 1e-3, 0.1)
        v_wheel = 0.5 * (v_l + v_r)
        self.x_odo += v_wheel * dt
        self.v_wheel_lpf = 0.30 * v_wheel + 0.70 * self.v_wheel_lpf

        # Gravity-compensate specific force using causal pitch_est before feeding TractionStateTracker
        a_lin_x = sf_x - _GRAV * math.sin(self.pitch_est)
        _, _, _, _, tr_feats = self.traction.step(
            v_req=v_req_hint,
            w_req=w_req,
            v_l=v_l,
            v_r=v_r,
            a_imu_x=a_lin_x,
            a_imu_y=sf_y,
            gyro_z=gyro_z,
            imu_hf_vib=imu_hf_vib,
            mic_hf_ratio=0.0,
            dt=dt,
        )
        feats = (
            _clamp((self.pitch_est - self.pitch_offset_rad) / 0.55, -1.0, 1.0),
            _clamp(pitch_rate / 6.0, -1.0, 1.0),
            _clamp(v_wheel / 1.0, -1.0, 1.0),
            _clamp((gyro_z - w_req) / 6.0, -1.0, 1.0),
            tr_feats[2],  # a_mismatch
            tr_feats[3],  # v_slip_est
            tr_feats[4],  # yaw_slip
            tr_feats[7],  # imu_hf_vib
            _clamp(self.prev_v, -1.0, 1.0),
            _clamp((target_pitch - self.pitch_offset_rad) / 0.55, -1.0, 1.0),
        )
        return feats

    def step(
        self,
        mode,
        v_l,
        v_r,
        sf_x,
        sf_y,
        pitch_rate,
        gyro_z,
        imu_hf_vib,
        target_pitch,
        w_req=0.0,
        v_req_hint=0.0,
        dt=0.02,
    ):
        """Compute causal features and execute WheeliePolicyFP32; return (u_l, u_r, u_v, u_w, feats)."""
        feats = self.build_features(
            v_l=v_l,
            v_r=v_r,
            sf_x=sf_x,
            sf_y=sf_y,
            pitch_rate=pitch_rate,
            gyro_z=gyro_z,
            imu_hf_vib=imu_hf_vib,
            target_pitch=target_pitch,
            w_req=w_req,
            v_req_hint=v_req_hint,
            dt=dt,
        )
        u_v, u_w = WheeliePolicyFP32.step(mode, feats)
        self.prev_v = u_v
        u_l = _clamp(u_v - u_w, -1.0, 1.0)
        u_r = _clamp(u_v + u_w, -1.0, 1.0)
        return u_l, u_r, u_v, u_w, feats
