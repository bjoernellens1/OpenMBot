# OpenMBot Amphibious Pond-Crossing Ball-Paddle FP32 policy (MicroPython + CPython, zero NumPy).
# Bit-accurate Python mirror of firmware/core/ball_pond_fp32.h
# Architecture: 12 -> 8 -> 2 + 2x12 residual linear (146 params = 584 B .rodata, 0 B DRAM).
# Fail-closed on NaN/Inf; strictly clamped to <= 0.23 stock bench duty cap.

import math

BALL_POND_IN = 12
BALL_POND_HID = 8
BALL_POND_OUT = 2
BALL_POND_PARAMS = 146
BALL_POND_BYTES = 584
BALL_POND_DUTY_CAP = 0.23


def _clamp(v, lo, hi):
    if v < lo:
        return lo
    if v > hi:
        return hi
    return v


class BallPondFP32:
    """Bit-accurate Python mirror of firmware/core/ball_pond_fp32.h (146 params / 584 B)."""

    W1 = (
        0.000014, -0.000004, 0.000005, -0.000007, -0.000008, 0.000012, 0.000004, -0.000000,
        0.000008, 0.000003, -0.000000, 0.000013, 0.000018, -0.000006, 0.000001, -0.000007,
        -0.000008, 0.000008, 0.000015, -0.000004, 0.000010, 0.000002, -0.000006, 0.000018,
        0.000000, -0.000000, 0.000000, -0.000000, -0.000000, 0.000000, 0.000000, 0.000000,
        0.000000, -0.000000, 0.000000, 0.000000, 0.000810, -0.000729, 0.000271, -0.000358,
        -0.000569, 0.000391, 0.000246, 0.000775, 0.000944, -0.000227, 0.000498, -0.000181,
        0.000003, -0.000000, 0.000001, -0.000001, -0.000001, 0.000002, 0.000001, -0.000000,
        0.000002, 0.000001, 0.000000, 0.000001, 0.000013, -0.000003, -0.000001, -0.000007,
        -0.000006, 0.000005, 0.000006, -0.000004, 0.000001, 0.000005, -0.000002, 0.000012,
        0.002172, -0.000243, 0.000323, -0.000857, -0.001676, 0.000952, 0.000611, 0.000242,
        0.001037, 0.000574, 0.000301, 0.000719, 0.000000, -0.000000, 0.000000, -0.000000,
        -0.000000, 0.000000, 0.000000, 0.000000, 0.000000, 0.000000, -0.000000, 0.000000,
    )
    B1 = (
        0.000036, 0.000019, 0.000000, 0.001981, 0.000003, 0.000012, 0.002881, 0.000000,
    )
    W2 = (
        -0.000012, 0.000001, 0.000000, 0.000338, -0.000003, -0.000000, -0.000289, -0.000000,
        0.000019, -0.000001, 0.000000, -0.000308, 0.000000, 0.000000, 0.000728, -0.000000,
    )
    B2 = (
        -0.002621, 0.001650,
    )
    WLIN = (
        -2.142751, 6.328116, 0.891438, -16.216101, -5.278404, 0.947798, 0.859096, -0.380834,
        -0.229659, 0.132477, 0.000950, -0.459574, -2.037663, -6.198848, -0.875931, 15.874100,
        -5.070397, -0.924992, 0.811708, 0.359365, -0.194376, -0.096829, -0.000108, -0.429705,
    )

    @classmethod
    def step(cls, feats, duty_cap=BALL_POND_DUTY_CAP):
        """Return (duty_l, duty_r) strictly within [-cap, +cap], fail-closed to (0.0, 0.0) on NaN/Inf."""
        cap = _clamp(float(duty_cap), 0.0, BALL_POND_DUTY_CAP)
        for i in range(BALL_POND_IN):
            if not math.isfinite(feats[i]):
                return 0.0, 0.0
        hid = [0.0] * BALL_POND_HID
        w1 = cls.W1
        b1 = cls.B1
        for h in range(BALL_POND_HID):
            acc = b1[h]
            base = h * BALL_POND_IN
            for i in range(BALL_POND_IN):
                acc += w1[base + i] * feats[i]
            hid[h] = math.tanh(_clamp(acc, -12.0, 12.0))
        w2 = cls.W2
        b2 = cls.B2
        wlin = cls.WLIN
        out = [0.0, 0.0]
        for o in range(BALL_POND_OUT):
            acc = b2[o]
            base_h = o * BALL_POND_HID
            for h in range(BALL_POND_HID):
                acc += w2[base_h + h] * hid[h]
            base_i = o * BALL_POND_IN
            for i in range(BALL_POND_IN):
                acc += wlin[base_i + i] * feats[i]
            if not math.isfinite(acc):
                return 0.0, 0.0
            out[o] = _clamp(acc, -cap, cap)
        return out[0], out[1]
