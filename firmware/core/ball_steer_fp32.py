# OpenMBot Tier 1 Sensor-Fused Ball Balancing & Steering FP32 Residual Policy
# + Selectable Rank-2 LoRA Hardware Adapters (stock_axle, pom25_ball, small_250).
# MicroPython + CPython compatible (zero NumPy).
# Bit-accurate Python mirror of firmware/core/ball_steer_fp32.h.
#
# Base M3: 230 FP32 params (920 B .rodata); 3 Rank-2 LoRA adapters: 3 x 70 = 210 params (840 B .rodata).
# Total .rodata: 1,760 B (1.72 KiB), 0 B static internal DRAM.
#
# Simulation-only qualification; does not authorize physical motor actuation.

import math

from firmware.core.traction_fp32 import TractionStateTracker

BALL_STEER_IN = 16
BALL_STEER_HID = 12
BALL_STEER_OUT = 2
BALL_STEER_PARAMS = 230
BALL_STEER_BYTES = 920
BALL_STEER_LORA_RANK = 2
BALL_STEER_LORA_PARAMS = 70
BALL_STEER_LORA_BYTES = 280
BALL_STEER_TOTAL_BYTES = 1760
BALL_STEER_DUTY_CAP = 0.23
BALL_STEER_RES_CAP = 0.14
WHEEL_RADIUS_M = 0.03225
WHEEL_TRACK_M = 0.114

BALL_STEER_ADAPTER_BASE = 0
BALL_STEER_ADAPTER_STOCK_AXLE = 1
BALL_STEER_ADAPTER_POM25 = 2
BALL_STEER_ADAPTER_SMALL_250 = 3
BALL_STEER_ADAPTER_COUNT = 4

BALL_STEER_ADAPTER_NAMES = {
    "base": BALL_STEER_ADAPTER_BASE,
    "legacy_ball": BALL_STEER_ADAPTER_BASE,
    "stock": BALL_STEER_ADAPTER_BASE,
    "stock_axle": BALL_STEER_ADAPTER_STOCK_AXLE,
    "stock_fixed_roller": BALL_STEER_ADAPTER_STOCK_AXLE,
    "pom25": BALL_STEER_ADAPTER_POM25,
    "pom25_ball": BALL_STEER_ADAPTER_POM25,
    "small_250": BALL_STEER_ADAPTER_SMALL_250,
    "250mm": BALL_STEER_ADAPTER_SMALL_250,
}


def resolve_ball_steer_adapter(adapter):
    """Resolve integer adapter ID or hardware profile name; return -1 if unknown."""
    if isinstance(adapter, bool):
        return -1
    if isinstance(adapter, int):
        return adapter if 0 <= adapter < BALL_STEER_ADAPTER_COUNT else -1
    if isinstance(adapter, str):
        return BALL_STEER_ADAPTER_NAMES.get(adapter.strip().lower(), -1)
    return -1


def _clamp(v, lo, hi):
    if v < lo:
        return lo
    if v > hi:
        return hi
    return v


def _isfinite(v):
    return not (math.isnan(v) or math.isinf(v))


def calibrate_rest_gyro(samples, max_abs_rps=0.5):
    """Causal startup rest gyro-bias estimator (zero NumPy, zero ground truth)."""
    sx = 0.0
    sy = 0.0
    sz = 0.0
    n = 0
    for sample in samples:
        if len(sample) < 3:
            continue
        gx, gy, gz = float(sample[0]), float(sample[1]), float(sample[2])
        if not (_isfinite(gx) and _isfinite(gy) and _isfinite(gz)):
            continue
        if abs(gx) > max_abs_rps or abs(gy) > max_abs_rps or abs(gz) > max_abs_rps:
            continue
        sx += gx
        sy += gy
        sz += gz
        n += 1
    if n <= 0:
        return 0.0, 0.0, 0.0, 0
    inv = 1.0 / n
    return sx * inv, sy * inv, sz * inv, n


class BallSteerFP32:
    """Bit-accurate Python mirror of firmware/core/ball_steer_fp32.h (base + 3 selectable LoRA adapters)."""

    W1 = (
        0.001351, 0.114210, -0.036511, -0.041643, 0.084343, 0.074023, 0.005841, 0.041631,
        -0.021244, 0.049390, 0.064052, -0.013012, 0.047802, -0.048863, 0.016374, -0.014335,
        0.019892, 0.018330, 0.127548, -0.073791, 0.059077, -0.059143, 0.060773, -0.010283,
        -0.112048, 0.049130, 0.078899, 0.012422, -0.065304, -0.006449, -0.013881, 0.137073,
        0.200810, 0.201086, -0.070942, -0.048357, -0.105236, -0.096646, 0.204886, -0.020591,
        0.139893, 0.131010, 0.092443, -0.130317, 0.105046, -0.014334, 0.085312, -0.017596,
        0.178286, 0.125398, 0.158025, 0.164303, -0.106331, -0.297872, 0.123171, 0.289748,
        -0.220700, -0.178183, -0.077678, -0.010736, 0.095219, -0.262630, -0.008107, 0.240901,
        -0.027876, 0.157378, 0.145654, 0.032928, -0.277464, 0.103141, -0.027245, 0.020629,
        0.121081, -0.212667, -0.022378, -0.216610, -0.104350, 0.070753, -0.058248, -0.114908,
        0.311104, -0.023841, -0.155902, 0.241949, 0.065897, 0.069084, -0.041224, 0.035129,
        0.029293, -0.134822, 0.106026, -0.105228, 0.291603, 0.076965, -0.177170, -0.015716,
        -0.032942, -0.169801, -0.176039, -0.074719, -0.191996, -0.031358, 0.033068, 0.218415,
        -0.297011, -0.059383, 0.285220, -0.049780, 0.001461, -0.014614, -0.110225, -0.233083,
        -0.052332, -0.014278, -0.203954, -0.209303, 0.081948, -0.002247, -0.140304, -0.109915,
        -0.185288, -0.325756, -0.210385, -0.138088, -0.151523, 0.132293, -0.018309, 0.023456,
        0.032843, 0.002555, 0.098349, -0.041704, 0.127269, -0.305837, -0.039798, -0.337185,
        0.238597, 0.118709, 0.047988, 0.213449, 0.144557, 0.186650, 0.242665, -0.125525,
        -0.172495, -0.099708, -0.029735, 0.164352, 0.148881, 0.071029, 0.197607, 0.015401,
        -0.090551, 0.292435, 0.361580, 0.069940, -0.028415, -0.299580, -0.244749, 0.099361,
        0.226352, -0.073177, -0.195608, -0.370785, 0.034912, -0.075173, 0.095023, -0.028188,
        0.003311, -0.168459, -0.066030, 0.184368, -0.138783, -0.152614, -0.050627, -0.153205,
        -0.037025, 0.087267, 0.029607, 0.037036, -0.235060, -0.076788, 0.243079, -0.114447,
        -0.106248, -0.072634, 0.236187, -0.188679, -0.090696, 0.064238, -0.026455, 0.271358,
    )
    B1 = (
        -0.129475, -0.026968, -0.067002, -0.050668, -0.062174, 0.023994, -0.108498, -0.140209,
        -0.036194, -0.019621, -0.038600, -0.141303,
    )
    W2 = (
        4.521745, 0.056029, -0.002266, -0.046012, 0.032689, 0.107101, 0.063838, -0.009865,
        0.030931, 0.033681, -0.006045, -0.064086, 0.025829, 4.551972, -0.053279, 0.022565,
        -0.049901, -0.042846, -0.064691, 0.027297, -0.069648, 0.080239, -0.035059, -0.015897,
    )
    B2 = (
        -0.082005, -0.010751,
    )

    # Rank-2 hardware LoRA adapters: id -> (A1[32], B1[24], dB1[12], dB2[2])
    LORA_ADAPTERS = {
        1: (  # stock_axle
            (
                0.068041, 0.027248, 0.627289, 0.118697, -0.476004, 0.219722, 0.286817, -0.296569,
                -0.253933, 0.368642, 0.102982, -0.274550, 0.098691, -0.577089, 0.000055, -0.036775,
                -0.720143, 0.183710, -0.187274, -0.236084, -0.273989, -0.400218, -0.251307, 0.082192,
                -0.257569, -0.308029, -0.667411, 0.603614, -0.133599, -0.062807, -0.095350, -0.311506,
            ),
            (
                1.012019, -0.020737, -0.022107, 1.048746, -0.041360, 0.197612, -0.064148, -0.071251,
                -0.194147, -0.064455, 0.230073, -0.003572, -0.214499, 0.007070, -0.157859, -0.060887,
                0.182357, 0.070905, -0.000165, 0.156672, 0.174946, 0.124023, 0.065863, -0.081356,
            ),
            (
                0.062636, 0.119594, -0.065116, 0.123951, 0.094791, 0.107822, 0.044345, 0.033790,
                0.144138, 0.115875, -0.052531, -0.152376,
            ),
            (0.019047, 0.131968),
        ),
        2: (  # pom25_ball
            (
                0.129513, 0.721775, -0.223424, -0.065045, 0.056798, 0.191623, -0.309707, -0.165498,
                -0.170418, 0.305804, -0.270867, 0.044187, -0.103389, 0.084929, 0.136945, -0.078838,
                0.708676, 0.128417, -0.565880, 0.357427, -0.498634, -0.039073, -0.122843, 0.270441,
                -0.069420, -0.338325, 0.317707, 0.611285, -0.007607, 0.235284, -0.327318, 0.137073,
            ),
            (
                1.079083, 0.020655, -0.046202, 0.937153, -0.126867, -0.033527, 0.028304, 0.145265,
                -0.210655, 0.378936, 0.148347, -0.051990, -0.069283, -0.110593, 0.174548, 0.207383,
                -0.261204, -0.134238, -0.050836, -0.205940, -0.098825, -0.101723, -0.243377, -0.009323,
            ),
            (
                0.070219, -0.151514, 0.167691, -0.119739, 0.090304, 0.075529, -0.063292, 0.083402,
                0.111968, 0.178454, -0.112644, 0.097393,
            ),
            (0.040570, -0.028257),
        ),
        3: (  # small_250
            (
                0.280325, 0.046632, 0.196396, 0.005428, -0.184414, -0.035752, 0.322947, -0.078816,
                0.086590, -0.057905, 0.206450, 0.177662, 0.028970, 0.280006, -0.323128, -0.026011,
                0.079336, -0.148384, -0.076275, -0.086486, -0.042606, 0.254140, -0.082626, -0.087528,
                0.015666, -0.030341, 0.070761, -0.176668, 0.067365, -0.185466, -0.159391, 0.095361,
            ),
            (
                0.978255, -0.022223, 0.055336, 1.018082, 0.007407, -0.017367, -0.146321, 0.066187,
                0.073418, 0.140394, -0.015344, -0.051763, 0.091935, 0.057885, 0.009434, -0.079389,
                -0.074431, -0.223330, -0.027460, 0.011657, -0.065435, 0.166711, -0.003405, -0.043987,
            ),
            (
                0.025208, -0.020476, -0.062408, 0.084050, -0.013072, -0.021045, 0.055607, 0.009920,
                -0.066192, -0.086206, 0.060978, 0.061499,
            ),
            (-0.000926, 0.003593),
        ),
    }

    @classmethod
    def residual(cls, feats, common_base, diff_base, duty_cap=BALL_STEER_DUTY_CAP, adapter=BALL_STEER_ADAPTER_BASE):
        """Return (left_duty, right_duty, ok). Fail-closed to (0.0, 0.0, False) on NaN/Inf or bad adapter."""
        ad_id = resolve_ball_steer_adapter(adapter)
        if ad_id < 0:
            return 0.0, 0.0, False
        if len(feats) != BALL_STEER_IN:
            return 0.0, 0.0, False
        if not (_isfinite(common_base) and _isfinite(diff_base) and _isfinite(duty_cap)):
            return 0.0, 0.0, False
        for i in range(BALL_STEER_IN):
            if not _isfinite(feats[i]):
                return 0.0, 0.0, False

        ad = cls.LORA_ADAPTERS.get(ad_id)
        z0 = 0.0
        z1 = 0.0
        if ad is not None:
            a1 = ad[0]
            for i in range(BALL_STEER_IN):
                z0 += a1[i] * feats[i]
                z1 += a1[BALL_STEER_IN + i] * feats[i]

        cap = _clamp(duty_cap, 0.0, BALL_STEER_DUTY_CAP)
        hid = [0.0] * BALL_STEER_HID
        w1 = cls.W1
        b1 = cls.B1
        b1_l = ad[1] if ad is not None else None
        db1 = ad[2] if ad is not None else None
        for h in range(BALL_STEER_HID):
            acc = b1[h]
            base = h * BALL_STEER_IN
            for i in range(BALL_STEER_IN):
                acc += w1[base + i] * feats[i]
            if ad is not None:
                acc += db1[h] + b1_l[2 * h] * z0 + b1_l[2 * h + 1] * z1
            hid[h] = math.tanh(_clamp(acc, -12.0, 12.0))

        w2 = cls.W2
        b2 = cls.B2
        out0 = b2[0] + (ad[3][0] if ad is not None else 0.0)
        out1 = b2[1] + (ad[3][1] if ad is not None else 0.0)
        for h in range(BALL_STEER_HID):
            out0 += w2[h] * hid[h]
            out1 += w2[BALL_STEER_HID + h] * hid[h]

        dc = BALL_STEER_RES_CAP * math.tanh(_clamp(out0, -12.0, 12.0))
        dd = BALL_STEER_RES_CAP * math.tanh(_clamp(out1, -12.0, 12.0))
        common = _clamp(common_base + dc, -cap, cap)
        diff = _clamp(diff_base + dd, -cap, cap)
        left = _clamp(common - diff, -cap, cap)
        right = _clamp(common + diff, -cap, cap)
        return left, right, True


class BallSteerTier1Fusion:
    """Zero-NumPy causal 50 Hz hierarchical ball-balancing + steering controller with selectable LoRA adapter."""

    __slots__ = (
        "pitch_ref",
        "adapter",
        "tracker",
        "prev_common",
        "prev_diff",
        "az_prev",
        "gyro_bias_x",
        "gyro_bias_y",
        "gyro_bias_z",
        "_gyro_cal_sum_x",
        "_gyro_cal_sum_y",
        "_gyro_cal_sum_z",
        "_gyro_cal_n",
    )

    def __init__(self, pitch_ref=0.042, adapter=BALL_STEER_ADAPTER_BASE):
        self.pitch_ref = float(pitch_ref)
        self.adapter = BALL_STEER_ADAPTER_BASE
        self.set_adapter(adapter)
        self.tracker = TractionStateTracker(track_m=WHEEL_TRACK_M)
        self.reset(pitch_ref)

    def set_adapter(self, adapter):
        """Select active hardware LoRA adapter by ID or profile name (fail-safe: returns bool)."""
        ad_id = resolve_ball_steer_adapter(adapter)
        if ad_id < 0:
            return False
        self.adapter = ad_id
        return True

    def reset(self, pitch_ref=None):
        if pitch_ref is not None:
            self.pitch_ref = float(pitch_ref)
        self.tracker.reset()
        self.prev_common = 0.0
        self.prev_diff = 0.0
        self.az_prev = 0.0
        self.gyro_bias_x = 0.0
        self.gyro_bias_y = 0.0
        self.gyro_bias_z = 0.0
        self._gyro_cal_sum_x = 0.0
        self._gyro_cal_sum_y = 0.0
        self._gyro_cal_sum_z = 0.0
        self._gyro_cal_n = 0

    def calibrate_rest_gyro(self, gx, gy, gz, max_abs_rps=0.5):
        """Accumulate one causal stationary gyro sample (rad/s) and update rest bias."""
        gx = float(gx)
        gy = float(gy)
        gz = float(gz)
        if not (_isfinite(gx) and _isfinite(gy) and _isfinite(gz)):
            return False
        if abs(gx) > max_abs_rps or abs(gy) > max_abs_rps or abs(gz) > max_abs_rps:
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

    def set_gyro_bias(self, bx, by, bz):
        """Set causal rest gyro bias explicitly (fail-safe: ignores non-finite values)."""
        bx, by, bz = float(bx), float(by), float(bz)
        if not (_isfinite(bx) and _isfinite(by) and _isfinite(bz)):
            return False
        self.gyro_bias_x = bx
        self.gyro_bias_y = by
        self.gyro_bias_z = bz
        return True

    def remove_gyro_bias(self, gx, gy, gz):
        """Return bias-compensated (gx, gy, gz) using causal startup rest calibration."""
        return (
            gx - self.gyro_bias_x,
            gy - self.gyro_bias_y,
            gz - self.gyro_bias_z,
        )

    def step(
        self,
        roll,
        pitch,
        gx,
        gy,
        gz,
        wl_rad_s,
        wr_rad_s,
        a_imu_x,
        a_imu_y,
        az_centered,
        az_hf_vib,
        quad_drop_front,
        quad_lr_asym,
        v_des_x,
        w_des_z,
        dt=0.02,
    ):
        """Compute bounded (left_duty, right_duty, ok, feats) from strictly stock onboard sensors."""
        gx = gx - self.gyro_bias_x
        gy = gy - self.gyro_bias_y
        gz = gz - self.gyro_bias_z
        wm = 0.5 * (wl_rad_s + wr_rad_s)
        wd = 0.5 * (wr_rad_s - wl_rad_s)
        v_l = wl_rad_s * WHEEL_RADIUS_M
        v_r = wr_rad_s * WHEEL_RADIUS_M
        v_est_fwd = -wm * WHEEL_RADIUS_M
        d_az = az_centered - self.az_prev
        self.az_prev = az_centered

        _, _, _, _, tr_feats = self.tracker.step(
            v_req=-v_des_x,
            w_req=w_des_z,
            v_l=v_l,
            v_r=v_r,
            a_imu_x=a_imu_x,
            a_imu_y=a_imu_y,
            gyro_z=gz,
            imu_hf_vib=az_hf_vib,
            mic_hf_ratio=0.0,
            dt=dt,
        )

        # Inner 50 Hz balance stabilizer + tilt-guarded classical steering base
        c_bal = 7.4 * (pitch - self.pitch_ref) + 1.28 * (-gy) + 0.022 * wm - 0.006 * az_centered - 0.003 * d_az
        d_bal = 5.2 * roll + 0.88 * gx - 0.048 * gz
        risk_deg = math.degrees(abs(roll + 0.12 * gx) + 0.65 * abs(pitch - self.pitch_ref - 0.12 * gy))
        guard = _clamp((8.5 - risk_deg) / 4.8, 0.0, 1.0)
        wm_des = -v_des_x / WHEEL_RADIUS_M
        c_steer = guard * _clamp(-0.022 * wm_des, -0.070, 0.070)
        d_steer = guard * _clamp(-0.044 * w_des_z, -0.042, 0.042)
        c_base = _clamp(c_bal + c_steer, -BALL_STEER_DUTY_CAP, BALL_STEER_DUTY_CAP)
        d_base = _clamp(d_bal + d_steer, -BALL_STEER_DUTY_CAP, BALL_STEER_DUTY_CAP)

        lag_res_c = _clamp((self.prev_common - wm * 0.035) / BALL_STEER_DUTY_CAP, -1.0, 1.0)
        lag_res_d = _clamp((self.prev_diff - wd * 0.040) / BALL_STEER_DUTY_CAP, -1.0, 1.0)
        feats = (
            _clamp(roll / 0.18, -1.0, 1.0),
            _clamp((pitch - self.pitch_ref) / 0.18, -1.0, 1.0),
            _clamp(gx / 1.5, -1.0, 1.0),
            _clamp(-gy / 1.5, -1.0, 1.0),
            _clamp(gz / 1.5, -1.0, 1.0),
            _clamp(wm / 10.0, -1.0, 1.0),
            _clamp((v_des_x - v_est_fwd) / 0.16, -1.0, 1.0),
            _clamp((w_des_z - gz) / 0.60, -1.0, 1.0),
            tr_feats[2],
            tr_feats[3],
            tr_feats[4],
            _clamp(az_centered / 4.0, -1.0, 1.0),
            _clamp(quad_drop_front, -1.0, 1.0),
            _clamp(quad_lr_asym, -1.0, 1.0),
            lag_res_c,
            lag_res_d,
        )
        left, right, ok = BallSteerFP32.residual(
            feats, c_base, d_base, BALL_STEER_DUTY_CAP, adapter=self.adapter
        )
        if ok:
            self.prev_common = 0.5 * (left + right)
            self.prev_diff = 0.5 * (right - left)
        else:
            self.prev_common = 0.0
            self.prev_diff = 0.0
        return left, right, ok, feats
