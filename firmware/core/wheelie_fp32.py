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
WHEELIE_MODE1_204_EQ_PITCH_RAD = 1.240344
WHEELIE_MODE1_220_EQ_PITCH_RAD = 1.274299
WHEELIE_BIG_WHEEL_V_SCALE = 2.0
WHEELIE_BIG_WHEEL_PITCH_SCALE = 1.0

WHEELIE_TRANS_CASTER_DRIVE = 0
WHEELIE_TRANS_POPUP = 1
WHEELIE_TRANS_BALANCING = 2
WHEELIE_TRANS_SOFT_LAND = 3

WHEELIE_STOCK_HID = 4
WHEELIE_BAL_HID = 5
WHEELIE_STOCK_PARAMS = 54
WHEELIE_BAL_PARAMS = 67
WHEELIE_TOTAL_PARAMS = 121
WHEELIE_TOTAL_BYTES = 484
WHEELIE_BIG_HID = 8
WHEELIE_BIG_PARAMS = 106
WHEELIE_BIG_BYTES = 424
WHEELIE_ALL_BYTES = 908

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

    BIG_HID = 8
    BIG_W1 = (
        2.655114, 1.573772, -1.076860, 1.157755, 0.155008, -0.616780, -0.196011, 0.380884,
        1.004366, -1.597491, 0.457595, -2.654798, 1.116626, -0.547187, -1.091389, 0.196150,
        -0.724735, -0.442152, -0.554506, 0.452201, 1.038383, 2.011007, -3.782358, -0.750832,
        -1.118258, 0.538725, -0.563886, -1.244297, -1.255875, -2.149262, -2.779468, -1.622933,
        0.588488, 1.123642, -0.148539, 0.265982, -0.140389, 0.165230, -0.733499, 2.376177,
        0.431337, 1.773188, -1.468705, 0.985383, 0.053666, 0.101590, 0.383140, 1.040881,
        1.123663, -1.191511, 0.578556, 0.545576, -0.866000, 0.084730, 0.430308, -0.068296,
        0.158130, -0.015587, 0.271619, -0.699323, 0.001701, 0.050484, 0.362653, -0.944149,
        -0.149505, 0.265093, 0.808203, 0.208112, -0.029655, -0.028725, -0.542273, -0.405121,
        0.431025, -0.064331, -0.243395, -0.292820, -0.112566, 0.273417, -0.307242, 0.434033,
    )
    BIG_B1 = (
        -0.754456, -0.232301, 0.628379, 0.056841, 0.830408, 0.278918, 0.001798, -0.108252,
    )
    BIG_W2 = (
        -1.756861, 2.447560, -1.385743, 1.596220, -1.541373, -0.208264, 0.146490, 0.162067,
        -1.677195, 0.282062, -0.195120, -1.611810, -0.389354, 0.087130, 0.029649, 0.134503,
    )
    BIG_B2 = (-0.132578, 0.121991)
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
        "v_scale",
        "pitch_scale",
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

    def __init__(self, track_m=0.114, pitch_offset_rad=0.0, v_scale=1.0, pitch_scale=0.55):
        self.pitch_offset_rad = float(pitch_offset_rad)
        self.v_scale = float(v_scale)
        self.pitch_scale = float(pitch_scale)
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
            _clamp((self.pitch_est - self.pitch_offset_rad) / self.pitch_scale, -1.0, 1.0),
            _clamp(pitch_rate / 6.0, -1.0, 1.0),
            _clamp(v_wheel / self.v_scale, -1.0, 1.0),
            _clamp((gyro_z - w_req) / 6.0, -1.0, 1.0),
            tr_feats[2],  # a_mismatch
            tr_feats[3],  # v_slip_est
            tr_feats[4],  # yaw_slip
            tr_feats[7],  # imu_hf_vib
            _clamp(self.prev_v, -1.0, 1.0),
            _clamp((target_pitch - self.pitch_offset_rad) / self.pitch_scale, -1.0, 1.0),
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


def wheelie_world_yaw_rate(gx_rps, gz_rps, pitch_rad):
    """Bit-accurate mirror of C99 wheelie_world_yaw_rate(gx, gz, pitch_rad)."""
    return float(gx_rps) * math.sin(float(pitch_rad)) + float(gz_rps) * math.cos(float(pitch_rad))


class WheelieBigWheelOuter:
    """Bit-accurate MicroPython/CPython mirror of C99 WheelieBigWheelOuterState."""

    __slots__ = ("eq_pitch_rad", "v_ref", "v_int", "standup_done")

    def __init__(self, eq_pitch_rad=WHEELIE_BIG_WHEEL_EQ_PITCH_RAD, standup_done=True):
        self.eq_pitch_rad = float(eq_pitch_rad)
        self.v_ref = 0.0
        self.v_int = 0.0
        self.standup_done = bool(standup_done)

    def reset(self, standup_done=True):
        self.v_ref = 0.0
        self.v_int = 0.0
        self.standup_done = bool(standup_done)

    def step(self, v_cmd, w_cmd, v_lpf, pitch_est, dt=0.02):
        """Return (target_pitch_rad, w_req_rps, v_ref_mps)."""
        if not self.standup_done:
            if pitch_est > self.eq_pitch_rad - 0.31415927:
                self.standup_done = True
                self.v_int = 0.0
                self.v_ref = _clamp(v_lpf, -1.0, 1.0)
            else:
                return self.eq_pitch_rad + 0.20943951, 0.0, 0.0

        dv_max = 2.0 * dt
        self.v_ref += _clamp(v_cmd - self.v_ref, -dv_max, dv_max)

        v_err = self.v_ref - v_lpf
        p_rel = pitch_est - self.eq_pitch_rad
        v_abs = abs(v_lpf)
        if -0.78 < p_rel < 0.55 and v_abs < 1.30:
            self.v_int = _clamp(self.v_int + 0.34 * v_err * dt, -0.42, 0.62)
        else:
            self.v_int *= 0.90

        excess_hr = (v_abs - 1.20) if v_abs > 1.20 else 0.0
        headroom = _clamp(1.0 - excess_hr / 0.65, 0.0, 1.0)
        fwd_cap = (0.72 * headroom) if v_lpf >= 0.0 else 0.72
        rev_cap = (0.50 * headroom) if v_lpf <= 0.0 else 0.50
        excess_pb = (v_abs - 1.38) if v_abs > 1.38 else 0.0
        pushback = 0.45 * excess_pb * (1.0 if v_lpf >= 0.0 else -1.0)

        pitch_trim = _clamp(0.28 * v_err + self.v_int - pushback, -rev_cap, fwd_cap)
        target_pitch = self.eq_pitch_rad - pitch_trim

        v_floor = v_abs if v_abs > 0.35 else 0.35
        w_roll = 3.0 / v_floor
        w_cap = w_roll if w_roll < 3.2 else 3.2
        w_req = _clamp(w_cmd, -w_cap, w_cap)
        return target_pitch, w_req, self.v_ref


class WheelieTransitionController:
    """Bit-accurate MicroPython/CPython mirror of C99 WheelieTransitionState."""

    __slots__ = (
        "state",
        "eq_pitch_rad",
        "land_pitch_rad",
        "v_free_mps",
        "grav_ff",
        "pitch_ref",
        "pre_brake_s",
        "settle_s",
        "blend_s",
        "last_uv",
        "outer",
    )

    def __init__(
        self,
        eq_pitch_rad=WHEELIE_MODE1_204_EQ_PITCH_RAD,
        land_pitch_rad=0.0,
        v_free_mps=3.74,
        grav_ff=0.42,
        initial_state=WHEELIE_TRANS_CASTER_DRIVE,
    ):
        self.state = int(initial_state)
        self.eq_pitch_rad = float(eq_pitch_rad)
        self.land_pitch_rad = float(land_pitch_rad)
        self.v_free_mps = float(v_free_mps) if v_free_mps > 1.0 else 1.0
        self.grav_ff = float(grav_ff)
        self.pitch_ref = self.eq_pitch_rad if self.state == WHEELIE_TRANS_BALANCING else self.land_pitch_rad
        self.pre_brake_s = 0.0
        self.settle_s = 0.0
        self.blend_s = 0.0
        self.last_uv = 0.0
        self.outer = WheelieBigWheelOuter(
            eq_pitch_rad=self.eq_pitch_rad,
            standup_done=(self.state == WHEELIE_TRANS_BALANCING),
        )

    def request_balance(self, pitch_est):
        if self.state in (WHEELIE_TRANS_CASTER_DRIVE, WHEELIE_TRANS_SOFT_LAND):
            self.state = WHEELIE_TRANS_POPUP
            self.pitch_ref = float(pitch_est)
            self.pre_brake_s = 0.0
            self.settle_s = 0.0

    def request_land(self, pitch_est):
        if self.state in (WHEELIE_TRANS_BALANCING, WHEELIE_TRANS_POPUP):
            self.state = WHEELIE_TRANS_SOFT_LAND
            self.pitch_ref = float(pitch_est)
            arc = self.eq_pitch_rad - self.land_pitch_rad
            self.pre_brake_s = 1.90 if arc > 1.55 else 0.0
            self.settle_s = 0.0

    def step_cmd(self, v_cmd, w_cmd, v_wheel, v_lpf, pitch_est, pitch_rate, w_yaw_world, dt=0.02):
        """Bit-accurate mirror of C99 wheelie_transition_step().

        Returns `(use_mlp, target_pitch, w_req, v_ref, u_l, u_r)`.
        """
        if self.state == WHEELIE_TRANS_BALANCING:
            tp, wr, vr = self.outer.step(v_cmd, w_cmd, v_lpf, pitch_est, dt=dt)
            return True, tp, wr, vr, 0.0, 0.0

        if self.state == WHEELIE_TRANS_SOFT_LAND:
            if self.pre_brake_s > 0.0:
                self.pre_brake_s = (self.pre_brake_s - dt) if self.pre_brake_s > dt else 0.0
                self.pitch_ref = float(pitch_est)
                if v_lpf <= -0.75:
                    self.pre_brake_s = 0.0
                tp, wr, vr = self.outer.step(-1.00, 0.0, v_lpf, pitch_est, dt=dt)
                return True, tp, wr, vr, 0.0, 0.0

            arc = self.eq_pitch_rad - self.land_pitch_rad
            cruise_rate = -2.05 if arc > 1.55 else -1.25
            flare_band = 0.34
            rem = self.pitch_ref - self.land_pitch_rad
            if rem > flare_band:
                rate_ref = cruise_rate
            elif rem > 0.0:
                frac = _clamp(rem / flare_band, 0.0, 1.0)
                rate_ref = -(0.14 + (abs(cruise_rate) - 0.14) * frac)
            else:
                rate_ref = -0.06
            cand = self.pitch_ref + rate_ref * dt
            tether = pitch_est + 0.10
            capped = cand if cand < tether else tether
            floor_p = self.land_pitch_rad - 0.05
            self.pitch_ref = capped if capped > floor_p else floor_p

            u_grav = self.grav_ff * math.sin(_clamp(self.eq_pitch_rad - pitch_est, -1.55, 1.55))
            u_bemf = _clamp(v_wheel / self.v_free_mps, -0.82, 0.82)
            u_fb = 2.10 * (self.pitch_ref - pitch_est) + 0.52 * (rate_ref - pitch_rate)
            u_v = _clamp(u_grav + u_bemf + u_fb, -0.75, 0.98)
            u_w = _clamp(0.18 * (w_cmd - w_yaw_world), -0.35, 0.35)

            tol = 0.045 if arc > 1.55 else 0.018
            if pitch_est <= self.land_pitch_rad + tol and abs(pitch_rate) < 0.45:
                self.settle_s += dt
                if self.settle_s >= 0.06:
                    self.state = WHEELIE_TRANS_CASTER_DRIVE
                    self.blend_s = 0.12
                    self.last_uv = _clamp(u_v, -0.30, 0.30)
            else:
                self.settle_s = 0.0
            if self.state == WHEELIE_TRANS_SOFT_LAND:
                self.last_uv = u_v
            return False, 0.0, 0.0, 0.0, _clamp(u_v - u_w, -1.0, 1.0), _clamp(u_v + u_w, -1.0, 1.0)

        if self.state == WHEELIE_TRANS_POPUP:
            if self.land_pitch_rad < -0.20:
                tp = self.eq_pitch_rad + 0.20943951
                if pitch_est >= self.eq_pitch_rad - 0.31415927:
                    self.state = WHEELIE_TRANS_BALANCING
                    self.outer.standup_done = True
                    self.outer.v_int = 0.0
                    self.outer.v_ref = _clamp(v_lpf, -0.8, 0.8)
                return True, tp, 0.0, 0.0, 0.0, 0.0

            rem = self.eq_pitch_rad - self.pitch_ref
            decel_band = 0.30
            if rem > decel_band:
                rate_ref = 2.10
            elif rem > 0.0:
                frac = _clamp(rem / decel_band, 0.0, 1.0)
                rate_ref = 0.35 + (2.10 - 0.35) * frac
            else:
                rate_ref = 0.0
            cand = self.pitch_ref + rate_ref * dt
            tether = pitch_est - 0.14
            raised = cand if cand > tether else tether
            self.pitch_ref = raised if raised < self.eq_pitch_rad else self.eq_pitch_rad

            u_grav = self.grav_ff * math.sin(_clamp(self.eq_pitch_rad - pitch_est, -1.55, 1.55))
            u_bemf = _clamp(v_wheel / self.v_free_mps, -0.80, 0.80)
            u_fb = 2.10 * (self.pitch_ref - pitch_est) + 0.38 * (rate_ref - pitch_rate)
            u_v = _clamp(u_grav + u_bemf + u_fb, -0.70, 0.98)
            u_w = _clamp(0.16 * (w_cmd - w_yaw_world), -0.35, 0.35)

            if pitch_est >= self.eq_pitch_rad - 0.18 and pitch_rate < 1.8:
                self.state = WHEELIE_TRANS_BALANCING
                self.outer.standup_done = True
                self.outer.v_int = 0.0
                self.outer.v_ref = _clamp(v_lpf, -0.8, 0.8)
            self.last_uv = u_v
            return False, 0.0, 0.0, 0.0, _clamp(u_v - u_w, -1.0, 1.0), _clamp(u_v + u_w, -1.0, 1.0)

        # WHEELIE_TRANS_CASTER_DRIVE
        if self.land_pitch_rad < -0.20 and abs(v_cmd) < 0.05 and abs(w_cmd) < 0.05:
            self.blend_s = 0.0
            self.last_uv = 0.0
            return False, 0.0, 0.0, 0.0, 0.0, 0.0

        u_drive = _clamp(v_cmd / self.v_free_mps + 0.35 * (v_cmd - v_wheel), -0.40, 0.40)
        if self.blend_s > 0.0:
            alpha = _clamp(self.blend_s / 0.12, 0.0, 1.0)
            u_v = alpha * self.last_uv + (1.0 - alpha) * u_drive
            self.blend_s = (self.blend_s - dt) if self.blend_s > dt else 0.0
        else:
            u_v = u_drive
        u_w = _clamp(0.18 * w_cmd + 0.14 * (w_cmd - w_yaw_world), -0.55, 0.55)
        self.last_uv = u_v
        return False, 0.0, 0.0, 0.0, _clamp(u_v - u_w, -1.0, 1.0), _clamp(u_v + u_w, -1.0, 1.0)
