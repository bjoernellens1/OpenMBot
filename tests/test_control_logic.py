"""Control logic (firmware/core/control_logic.c, control_params.c): speed estimate, feedforward, loops, limits,
safety. The firmware sources are compiled unchanged for the host (tests/control_host.c)."""
import math
import random

import pytest

from openmbot.control_sim import FirmwareController

RPM = 9.549296585513720
DT = 0.01


def legacy_rpm(v, w, r=0.0325, half=0.056):
    left, right = (v - w * half) / r * RPM, (v + w * half) / r * RPM
    peak = max(abs(left), abs(right))
    if peak > 250:
        left, right = left * 250 / peak, right * 250 / peak
    return left, right


def settle(c, ticks, vt, wt, **kw):
    out = None
    for _ in range(ticks):
        out = c.step(vt, wt, **kw)
    return out


def test_mode_zero_is_the_legacy_conversion_exactly():
    c = FirmwareController({"CTL_MODE": 0})
    for v, w in ((0.12, 0.0), (-0.3, 0.4), (0.0, 1.5), (0.85, 4.0), (0.5, -2.0)):
        out = c.step(v, w)
        left, right = legacy_rpm(v, w)
        assert out["left_rpm"] == pytest.approx(left, rel=1e-5, abs=1e-4)
        assert out["right_rpm"] == pytest.approx(right, rel=1e-5, abs=1e-4)


def test_feedforward_compensates_the_per_wheel_gain_and_calibration():
    c = FirmwareController({"CTL_MODE": 2, "CTL_GAIN_L": 0.9, "CTL_GAIN_R": 0.855, "CTL_RADIUS_M": 0.0319,
                            "CTL_HTRACK_M": 0.053})
    out = c.step(0.12, 0.0)
    want = 0.12 / 0.0319 * RPM
    assert out["left_rpm"] * 0.9 == pytest.approx(want, rel=1e-5)
    assert out["right_rpm"] * 0.855 == pytest.approx(want, rel=1e-5)
    out = c.step(0.0, 1.0)  # in-place turn: wheel speeds +-w*half
    assert out["right_rpm"] * 0.855 == pytest.approx(0.053 / 0.0319 * RPM, rel=1e-5)
    assert out["left_rpm"] * 0.9 == pytest.approx(-0.053 / 0.0319 * RPM, rel=1e-5)


def test_minimum_speed_is_commanded_instead_of_a_dead_zone():
    c = FirmwareController({"CTL_MODE": 2, "CTL_GAIN_L": 1.0, "CTL_GAIN_R": 1.0, "CTL_RPM_MIN": 5.0,
                            "CTL_RADIUS_M": 0.0325})
    out = c.step(0.02, 0.0)      # 5.9 rpm wanted -> above the minimum: untouched
    assert out["left_rpm"] == pytest.approx(0.02 / 0.0325 * RPM, rel=1e-5)
    out = c.step(0.01, 0.0)      # 2.9 rpm wanted -> lifted to the minimum
    assert out["left_rpm"] == pytest.approx(5.0)
    out = c.step(-0.01, 0.0)
    assert out["left_rpm"] == pytest.approx(-5.0)


def make_samples(rate_dps, seconds, period=0.02, jitter=0.002, seed=1, start_deg=0.0):
    rng = random.Random(seed)
    out, t = [], 0.0
    while t < seconds:
        stamp = t + rng.uniform(-jitter, jitter)
        out.append((stamp, int(math.floor(start_deg + rate_dps * stamp))))
        t += period
    return out


def test_wheel_speed_fit_beats_the_two_sample_difference():
    rate = 215.0  # 0.12 m/s at 32.5 mm
    c = FirmwareController({"CTL_FIT_N": 5})
    samples = make_samples(rate, 3.0, period=0.02, jitter=0.002)
    fits, diffs = [], []
    previous = None
    for stamp, deg in samples:
        c.push(0, stamp, deg)
        c.push(1, stamp, deg)
        out = c.step(0.0, 0.0, active=False)
        if stamp > 0.5:
            fits.append(out["v_left"] / (math.pi / 180 * c.get("CTL_RADIUS_M")))
            if previous:
                diffs.append((deg - previous[1]) / (stamp - previous[0]))
        previous = (stamp, deg)
    mean = sum(fits) / len(fits)
    assert mean == pytest.approx(rate, rel=0.01)
    sd_fit = (sum((f - mean) ** 2 for f in fits) / len(fits)) ** 0.5 / rate
    sd_diff = (sum((d - rate) ** 2 for d in diffs) / len(diffs)) ** 0.5 / rate
    assert sd_fit < 0.05 and sd_diff > 3 * sd_fit   # the 20 ms two-sample derivative jitters by tens of percent


def test_wheel_speed_survives_the_32_bit_wrap_and_ignores_stale_samples():
    c = FirmwareController({"CTL_FIT_N": 4})
    base = 2 ** 31 - 15   # wire value crosses +2^31 -> wraps negative (modulo 2^32 shield angle)
    for k in range(8):
        deg = base + 10 * k
        c.push(0, 0.02 * k, ((deg + 2 ** 31) % 2 ** 32) - 2 ** 31)
        c.push(1, 0.02 * k, ((deg + 2 ** 31) % 2 ** 32) - 2 ** 31)
    assert c.lib.ch_push(0, int(0.14e6), 0) == 0     # older than the newest: ignored
    assert c.lib.ch_push(0, int(0.10e6), 0) == 0     # an older one too
    out = c.step(0.0, 0.0, active=False)
    assert out["v_left"] == pytest.approx(500 * math.pi / 180 * c.get("CTL_RADIUS_M"), rel=1e-3)


def test_inactive_resets_everything_and_outputs_zero():
    c = FirmwareController({})
    settle(c, 100, 0.3, 0.5, w_meas=0.5, yaw=0.0)
    out = c.step(0.3, 0.5, active=False)
    assert out["left_rpm"] == out["right_rpm"] == 0.0 and out["v_prof"] == out["w_prof"] == 0.0
    assert c.step(0.3, 0.5)["v_prof"] < 0.01   # a new drive starts from rest again, not from the old profile


def test_non_finite_requests_produce_no_motion():
    c = FirmwareController({})
    for v, w in ((float("nan"), 0.0), (0.1, float("inf")), (float("inf"), float("nan"))):
        out = c.step(v, w)
        assert out["left_rpm"] == 0.0 and out["right_rpm"] == 0.0
    out = c.step(0.1, 0.0, w_meas=float("nan"), yaw=float("nan"))   # a bad gyro disables the loop, not the drive
    assert math.isfinite(out["left_rpm"]) and math.isfinite(out["right_rpm"])


def test_outputs_never_exceed_the_limits_under_any_input():
    rng = random.Random(11)
    c = FirmwareController({"CTL_MODE": 63, "CTL_KI_V": 5.0, "CTL_KP_V": 2.0, "CTL_KP_W": 3.0, "CTL_KI_W": 10.0,
                            "CTL_KH": 8.0, "CTL_SLOPE_K": 2.0, "CTL_W_CORR_MAX": 2.0, "CTL_V_CORR_MAX": 0.2})
    for tick in range(5000):
        if tick % 100 == 0:
            vt, wt = rng.uniform(-3, 3), rng.uniform(-9, 9)
        out = c.step(vt, wt, w_meas=rng.uniform(-8, 8), yaw=rng.uniform(-9, 9), v_meas=rng.uniform(-2, 2), v_valid=True,
                     pitch=rng.uniform(-1.2, 1.2), roll=rng.uniform(-1.2, 1.2), att_valid=True)
        assert abs(out["left_rpm"]) <= 250.0001 and abs(out["right_rpm"]) <= 250.0001
        assert abs(out["v_out"]) <= 0.85 + 1e-6 and abs(out["w_out"]) <= 4.0 + 1e-6
        assert abs(out["w_corr"]) <= 2.0 + 1e-6 and abs(out["v_corr"]) <= 0.2 + 1e-6


def test_rpm_clamp_keeps_the_wheel_ratio():
    c = FirmwareController({"CTL_MODE": 0})
    out = c.step(0.85, 4.0)
    assert out["limited"]
    ratio = out["left_rpm"] / out["right_rpm"]
    left, right = legacy_rpm(0.85, 4.0)
    assert ratio == pytest.approx(left / right, rel=1e-5) and max(abs(out["left_rpm"]), abs(out["right_rpm"])) == pytest.approx(250)


def test_yaw_loop_corrects_toward_the_gyro_and_cannot_wind_up():
    c = FirmwareController({"CTL_MODE": 1 | 2 | 4, "CTL_W_CORR_MAX": 0.5})
    # The robot turns slower than commanded by 0.2 rad/s: the correction must push the command up.
    yaw = 0.0
    for _ in range(300):
        out = c.step(0.0, 1.0, w_meas=0.8, yaw=yaw)
        yaw += 0.8 * DT
    assert 0.1 < out["w_corr"] <= 0.5 + 1e-6
    # Blocked robot: the gyro reads zero for 30 s. The correction saturates and never exceeds its bound.
    peak, iw_peak = 0.0, 0.0
    for _ in range(3000):
        out = c.step(0.0, 1.0, w_meas=0.0, yaw=yaw)
        peak, iw_peak = max(peak, abs(out["w_corr"])), max(iw_peak, abs(out["iw"]))
    assert peak <= 0.5 + 1e-6 and iw_peak <= 0.5 + 1e-6
    # Released: the robot follows the command and the stored heading lead (<= 0.35 rad) drains away.
    w_meas = 0.0
    for _ in range(300):
        w_meas += (out["w_out"] - w_meas) * 0.2
        yaw += w_meas * DT
        out = c.step(0.0, 1.0, w_meas=w_meas, yaw=yaw)
    assert abs(out["w_corr"]) < 0.15


def test_loops_fade_out_when_the_stuck_or_slip_flag_is_set():
    c = FirmwareController({"CTL_MODE": 1 | 2 | 4 | 8})
    for _ in range(300):
        out = c.step(0.2, 0.0, w_meas=0.05, yaw=0.0, v_meas=0.15, v_valid=True)
    assert abs(out["w_corr"]) > 0.05 and abs(out["v_corr"]) > 0.01
    last_w, last_v = out["w_corr"], out["v_corr"]
    for tick in range(100):
        out = c.step(0.2, 0.0, w_meas=0.05, yaw=0.0, v_meas=0.15, v_valid=True, inhibit=True)
        assert abs(out["w_corr"] - last_w) <= 8.0 * DT + 1e-6        # slewed, never a step
        assert abs(out["v_corr"] - last_v) <= 8.0 * DT + 1e-6
        last_w, last_v = out["w_corr"], out["v_corr"]
    assert out["w_corr"] == 0.0 and out["v_corr"] == 0.0


def test_straight_line_hold_without_a_valid_gyro_is_open_loop():
    c = FirmwareController({"CTL_MODE": 1 | 2 | 4})
    out = settle(c, 200, 0.2, 0.0, w_valid=False, w_meas=0.5, yaw=3.0)
    assert out["w_corr"] == 0.0


def test_tip_protection_tightens_the_limits_with_pitch_and_roll():
    def peak_decel(pitch, roll=0.0):
        c = FirmwareController({"CTL_MODE": 1 | 32, "CTL_A_LIN": 2.0, "CTL_A_LIN_DEC": 2.0, "CTL_J_LIN": 60.0})
        prev = settle(c, 300, 0.6, 0.0, pitch=pitch, roll=roll, att_valid=True)["v_prof"]
        worst = 0.0
        for _ in range(200):
            v = c.step(0.1, 0.0, pitch=pitch, roll=roll, att_valid=True)["v_prof"]
            worst = max(worst, (prev - v) / DT)
            prev = v
        return worst
    flat, tilted, steep, rolled = peak_decel(0.0), peak_decel(0.26), peak_decel(0.5), peak_decel(0.0, 0.2)
    assert flat == pytest.approx(2.0, rel=0.05)
    assert tilted < 0.9 * flat and steep < tilted        # tighter with the pitch
    assert steep == pytest.approx(2.0 * 0.3, rel=0.1)    # bottoms out at tip_min_scale
    assert rolled < 0.9 * flat                           # roll tightens it as well
    c = FirmwareController({"CTL_MODE": 1 | 32})
    out = settle(c, 600, 0.0, 4.0, pitch=0.5, att_valid=True)
    assert out["w_prof"] == pytest.approx(4.0 * 0.3, rel=0.01)      # yaw rate ceiling follows the tip scale
    out = settle(c, 600, 0.0, 4.0, att_valid=False)
    assert out["w_prof"] == pytest.approx(4.0, rel=0.01)           # unknown attitude: no protection, no slope term


def test_slope_feedforward_adds_speed_uphill_in_either_direction():
    c = FirmwareController({"CTL_MODE": 1 | 2 | 16, "CTL_SLOPE_K": 0.25})
    flat = settle(c, 200, 0.12, 0.0, pitch=0.0, att_valid=True)["v_out"]
    up = settle(c, 200, 0.12, 0.0, pitch=math.radians(7), att_valid=True)["v_out"]
    assert up - flat == pytest.approx(0.25 * math.sin(math.radians(7)), rel=1e-3)
    c.reset()
    flat = settle(c, 200, -0.12, 0.0, pitch=0.0, att_valid=True)["v_out"]
    up = settle(c, 200, -0.12, 0.0, pitch=math.radians(-7), att_valid=True)["v_out"]   # reversing up the slope
    assert up - flat == pytest.approx(-0.25 * math.sin(math.radians(7)), rel=1e-3)
    c.reset()
    assert settle(c, 200, 0.12, 0.0, pitch=0.1, att_valid=False)["v_out"] == pytest.approx(0.12, rel=1e-4)


def test_parameter_table_validates_every_write():
    c = FirmwareController({})
    assert not c.lib.ch_param_set(b"CTL_GAIN_L", 5.0)            # out of range
    assert not c.lib.ch_param_set(b"CTL_GAIN_L", float("nan"))
    assert not c.lib.ch_param_set(b"CTL_NOPE", 1.0)
    assert not c.lib.ch_param_set(b"CTL_V_L", 1.0)               # live values are read-only
    before = c.get("CTL_GAIN_L")
    assert before == pytest.approx(0.9)
    assert not c.lib.ch_param_set(b"CTL_TIP_P_SOFT", 0.9)        # soft above hard: cross-field rule
    assert c.get("CTL_TIP_P_SOFT") == pytest.approx(0.17)
    assert c.lib.ch_param_set(b"CTL_GAIN_L", 0.91) and c.get("CTL_GAIN_L") == pytest.approx(0.91)
    assert c.get("CTL_V_L") == 0.0                                # live values are readable
