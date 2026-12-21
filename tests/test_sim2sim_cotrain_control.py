"""Host-CI-safe unit tests for Gazebo Raw-Duty Mode, Causal Rest Gyro-Zero, and Dual-Engine Control Co-Training.

Strictly CI-safe: ZERO top-level `mujoco` or `sim.*` imports!
Every test touching `sim.*` or `mujoco` gates via `pytest.importorskip(...)` so the
installed-wheel GitHub Actions CI sandbox (without `sim/` or `mujoco`) passes cleanly.
"""
from __future__ import annotations

import ctypes
import math
from pathlib import Path
import re
import shutil
import subprocess

import pytest

from firmware.core.ball_steer_fp32 import (
    BALL_STEER_BYTES,
    BALL_STEER_DUTY_CAP,
    BALL_STEER_IN,
    BALL_STEER_PARAMS,
    BallSteerFP32,
    BallSteerTier1Fusion,
    calibrate_rest_gyro,
)
from firmware.core.wheelie_fp32 import (
    WHEELIE_IN,
    WHEELIE_MODE_BALLASTED,
    WHEELIE_MODE_STOCK,
    WHEELIE_TOTAL_BYTES,
    WHEELIE_TOTAL_PARAMS,
    WheeliePolicyFP32,
    WheelieStateTracker,
)

ROOT = Path(__file__).resolve().parent.parent
MOTOR_CC = ROOT / "sim" / "gazebo" / "motor.cc"
BALL_STEER_H = ROOT / "firmware" / "core" / "ball_steer_fp32.h"
WHEELIE_H = ROOT / "firmware" / "core" / "wheelie_fp32.h"


def test_causal_rest_gyro_calibration_helper_and_fail_safe():
    # Synthetic Gazebo-like resting gyro stream with +0.0065 rad/s X-bias + small zero-mean jitter
    samples = [
        (0.0065 + 0.0004 * math.sin(i), -0.0002 + 0.0003 * math.cos(i), 0.0001)
        for i in range(40)
    ]
    # Inject bad/non-finite and high-rate motion outliers that must be rejected causally
    noisy = samples + [
        (float("nan"), 0.0, 0.0),
        (0.0, float("inf"), 0.0),
        (1.2, 0.0, 0.0),  # motion outlier > max_abs_rps=0.5
        (0.0,),  # malformed short tuple
    ]
    bx, by, bz, n = calibrate_rest_gyro(noisy)
    assert n == 40
    assert abs(bx - 0.0065) < 2e-4
    assert abs(by - (-0.0002)) < 2e-4
    assert abs(bz - 0.0001) < 1e-6

    # Empty / all-bad input fails safely to zero bias
    bx0, by0, bz0, n0 = calibrate_rest_gyro([(float("nan"), 0.0, 0.0), (2.0, 0.0, 0.0)])
    assert (bx0, by0, bz0, n0) == (0.0, 0.0, 0.0, 0)


def test_ball_steer_and_wheelie_tracker_causal_gyro_zero():
    fusion = BallSteerTier1Fusion(pitch_ref=0.042)
    # Default uncalibrated bias is strictly 0.0 (100% backwards-compatible)
    assert (fusion.gyro_bias_x, fusion.gyro_bias_y, fusion.gyro_bias_z) == (0.0, 0.0, 0.0)
    assert fusion.remove_gyro_bias(0.0065, 0.0, 0.0) == (0.0065, 0.0, 0.0)

    for _ in range(30):
        assert fusion.calibrate_rest_gyro(0.0065, -0.0010, 0.0005) is True
    assert fusion.calibrate_rest_gyro(float("nan"), 0.0, 0.0) is False
    assert fusion.calibrate_rest_gyro(0.9, 0.0, 0.0) is False
    assert fusion.set_gyro_bias(float("inf"), 0.0, 0.0) is False

    gx_c, gy_c, gz_c = fusion.remove_gyro_bias(0.0065, -0.0010, 0.0005)
    assert abs(gx_c) < 1e-9 and abs(gy_c) < 1e-9 and abs(gz_c) < 1e-9

    # Verify step() automatically removes calibrated gyro bias and produces bounded outputs
    l_cal, r_cal, ok_cal, feats_cal = fusion.step(
        roll=0.0, pitch=0.042, gx=0.0065, gy=-0.0010, gz=0.0005,
        wl_rad_s=0.0, wr_rad_s=0.0, a_imu_x=0.0, a_imu_y=0.0,
        az_centered=0.0, az_hf_vib=0.0, quad_drop_front=0.0, quad_lr_asym=0.0,
        v_des_x=0.0, w_des_z=0.0, dt=0.02,
    )
    fusion_zero = BallSteerTier1Fusion(pitch_ref=0.042)
    l_ref, r_ref, ok_ref, feats_ref = fusion_zero.step(
        roll=0.0, pitch=0.042, gx=0.0, gy=0.0, gz=0.0,
        wl_rad_s=0.0, wr_rad_s=0.0, a_imu_x=0.0, a_imu_y=0.0,
        az_centered=0.0, az_hf_vib=0.0, quad_drop_front=0.0, quad_lr_asym=0.0,
        v_des_x=0.0, w_des_z=0.0, dt=0.02,
    )
    assert ok_cal is True and ok_ref is True
    assert abs(l_cal - l_ref) < 1e-12 and abs(r_cal - r_ref) < 1e-12
    assert all(abs(a - b) < 1e-12 for a, b in zip(feats_cal, feats_ref))
    assert -BALL_STEER_DUTY_CAP <= l_cal <= BALL_STEER_DUTY_CAP
    assert -BALL_STEER_DUTY_CAP <= r_cal <= BALL_STEER_DUTY_CAP

    # WheelieStateTracker causal gyro calibration
    wt = WheelieStateTracker()
    assert (wt.gyro_bias_x, wt.gyro_bias_y, wt.gyro_bias_z) == (0.0, 0.0, 0.0)
    for _ in range(25):
        assert wt.calibrate_rest_gyro(0.0065, 0.0012, -0.0008) is True
    assert wt.calibrate_rest_gyro(float("nan"), 0.0, 0.0) is False
    wgx, wgy, wgz = wt.remove_gyro_bias(0.0065, 0.0012, -0.0008)
    assert abs(wgx) < 1e-9 and abs(wgy) < 1e-9 and abs(wgz) < 1e-9


def test_motor_cc_cmd_duty_contract_backwards_compatible():
    if not MOTOR_CC.exists():
        pytest.skip("sim/gazebo/motor.cc not present in installed-wheel CI sandbox")
    src = MOTOR_CC.read_text(encoding="utf-8")
    # Retains cmd_rad_s and adds optional cmd_duty clamped to [-1.0, 1.0]
    assert '"/cmd_rad_s"' in src
    assert '"/cmd_duty"' in src
    assert "std::clamp(msg.data(), -1.0, 1.0)" in src
    # Preserves exact command cadence, safety expiry, torque LPF, passive shorted-motor damping, zero integral windup
    assert "kCommandPeriod = 0.020" in src
    assert "kCommandExpiry = 0.150" in src
    assert "-dt / 0.014" in src
    assert "-0.008 * (*speed)[0]" in src
    assert "else if (dutyMode)" in src
    assert "integral = 0;" in src
    assert "target * driveLimit - (driveLimit / kFreeSpeed) * speed" in src


def test_promoted_control_headers_budget_c99_parity_and_fail_closed(tmp_path):
    # Verify budgets & zero static internal DRAM
    assert BALL_STEER_BYTES == BALL_STEER_PARAMS * 4 == 920
    assert WHEELIE_TOTAL_BYTES == WHEELIE_TOTAL_PARAMS * 4 <= 512

    for hdr in (BALL_STEER_H, WHEELIE_H):
        txt = hdr.read_text(encoding="utf-8")
        mutable_statics = re.findall(r"^\s*static\s+(?!const\b|inline\b)", txt, re.M)
        assert not mutable_statics, f"Mutable static DRAM found in {hdr.name}: {mutable_statics}"

    if shutil.which("gcc") is None:
        pytest.skip("gcc not installed")

    # Compile BOTH headers together under strict C99 warning-clean flags
    wrap_c = tmp_path / "cotrain_parity.c"
    wrap_so = tmp_path / "libcotrain_parity.so"
    wrap_c.write_text(
        f'#include "{BALL_STEER_H}"\n'
        f'#include "{WHEELIE_H}"\n'
        "int eval_ball(const float x[BALL_STEER_FP32_IN], float cb, float db, float cap, float *lo, float *ro) {\n"
        "    return ball_steer_fp32_residual(x, cb, db, cap, lo, ro) ? 1 : 0;\n"
        "}\n"
        "void eval_wheelie(int mode, const float x[WHEELIE_FP32_IN], float *ul, float *ur) {\n"
        "    wheelie_fp32_wheel_duties(mode, x, ul, ur);\n"
        "}\n",
        encoding="utf-8",
    )
    subprocess.run(
        [
            "gcc", "-std=c99", "-O2", "-shared", "-fPIC",
            "-Wall", "-Wextra", "-Werror", "-Wshadow", "-Wconversion",
            "-Wdouble-promotion", "-Wvla",
            str(wrap_c), "-o", str(wrap_so), "-lm",
        ],
        check=True,
    )
    lib = ctypes.CDLL(str(wrap_so))
    lib.eval_ball.argtypes = [
        ctypes.POINTER(ctypes.c_float), ctypes.c_float, ctypes.c_float,
        ctypes.c_float, ctypes.POINTER(ctypes.c_float), ctypes.POINTER(ctypes.c_float),
    ]
    lib.eval_ball.restype = ctypes.c_int
    lib.eval_wheelie.argtypes = [
        ctypes.c_int, ctypes.POINTER(ctypes.c_float),
        ctypes.POINTER(ctypes.c_float), ctypes.POINTER(ctypes.c_float),
    ]

    # Bit-accurate C99 vs Python parity (< 1e-5) for promoted ball_steer_fp32
    ball_cases = [
        (tuple(0.05 * (i - 7) for i in range(BALL_STEER_IN)), 0.08, -0.05, 0.23),
        (tuple(math.sin(0.7 * i) for i in range(BALL_STEER_IN)), -0.14, 0.11, 0.23),
        (tuple(-0.6 if i % 3 == 0 else 0.4 for i in range(BALL_STEER_IN)), 0.19, 0.09, 0.18),
    ]
    for feats, cb, db, cap in ball_cases:
        arr = (ctypes.c_float * BALL_STEER_IN)(*feats)
        lo, ro = ctypes.c_float(), ctypes.c_float()
        ok_c = lib.eval_ball(arr, cb, db, cap, ctypes.byref(lo), ctypes.byref(ro))
        pl, pr, ok_py = BallSteerFP32.residual(feats, cb, db, cap)
        assert ok_c == 1 and ok_py is True
        assert abs(lo.value - pl) < 1e-5
        assert abs(ro.value - pr) < 1e-5

    # Fail-closed check on NaN/Inf
    inf_arr = (ctypes.c_float * BALL_STEER_IN)(*([0.0] * (BALL_STEER_IN - 1)), float("inf"))
    lo, ro = ctypes.c_float(0.2), ctypes.c_float(-0.2)
    assert lib.eval_ball(inf_arr, 0.05, -0.05, 0.23, ctypes.byref(lo), ctypes.byref(ro)) == 0
    assert lo.value == 0.0 and ro.value == 0.0

    # Bit-accurate C99 vs Python parity (< 1e-5) for wheelie_fp32 (both modes)
    wh_feats = (0.35, -0.12, 0.42, -0.08, 0.11, 0.09, -0.05, 0.18, 0.55, 0.50)
    warr = (ctypes.c_float * WHEELIE_IN)(*wh_feats)
    for mode in (WHEELIE_MODE_STOCK, WHEELIE_MODE_BALLASTED):
        ul, ur = ctypes.c_float(), ctypes.c_float()
        lib.eval_wheelie(mode, warr, ctypes.byref(ul), ctypes.byref(ur))
        pul, pur = WheeliePolicyFP32.wheel_duties(mode, wh_feats)
        assert abs(ul.value - pul) < 1e-5
        assert abs(ur.value - pur) < 1e-5


def test_cotrain_scoring_and_gazebo_harness_optional():
    mod = pytest.importorskip("sim.gazebo.cotrain_control")
    # Sanity-check deterministic Gazebo scoring helpers (no Podman required)
    s_good = mod.score_gz_wheelie_episode("gz_stock_dynamic_wheelie", {
        "band_hover_s": 0.32, "hover_s": 0.40, "rear_slams": 0, "rear_contact_ms": 0.0,
        "max_pitch_deg": 18.0, "yaw_net_deg": 1.5, "peak_slip_m_s": 0.65, "slip_p95_m_s": 0.30,
    })
    s_slam = mod.score_gz_wheelie_episode("gz_stock_dynamic_wheelie", {
        "band_hover_s": 0.32, "hover_s": 0.40, "rear_slams": 1, "rear_contact_ms": 40.0,
        "max_pitch_deg": 23.0, "yaw_net_deg": 1.5, "peak_slip_m_s": 1.10, "slip_p95_m_s": 0.70,
    })
    assert s_good > s_slam

    b_full = mod.score_gz_ball_episode("gz_ball_hold", {
        "surv_s": 6.0, "duration_s": 6.0, "survived_full": True,
        "v_mae_m_s": 0.04, "yaw_mae_deg": 8.0, "ball_disp_m": 0.10, "cmd_sat_pct": 1.0,
    })
    b_fall = mod.score_gz_ball_episode("gz_ball_hold", {
        "surv_s": 2.0, "duration_s": 6.0, "survived_full": False,
        "v_mae_m_s": 0.12, "yaw_mae_deg": 35.0, "ball_disp_m": 0.35, "cmd_sat_pct": 65.0,
    })
    assert b_full > b_fall + 35.0


def test_mujoco_gazebo_dr_branches_optional():
    pytest.importorskip("mujoco")
    from dataclasses import replace
    from sim.gazebo.cotrain_control import current_ball_steer_net, current_wheelie_nets
    from sim.mujoco.ball_steer_fusion import build_course_suites, run_ball_steer_episode
    from sim.mujoco.wheelie_acrobatics_train import build_wheelie_suites, run_wheelie_episode

    stock_nd, _ = current_wheelie_nets()
    train_wh, _ = build_wheelie_suites()
    ep_pid = replace(train_wh[0], duration_s=0.8, free_speed_rpm=265.0, motor_mode="pid")
    res_wh, _ = run_wheelie_episode(ep_pid, "mlp", stock_nd)
    assert math.isfinite(res_wh["score"])

    ball_nd = current_ball_steer_net()
    train_bs, _ = build_course_suites(base_seed=151)
    c_dr = replace(
        train_bs[0],
        duration_s=1.0,
        lag_s=0.025,
        free_speed_rpm=265.0,
        gyro_bias_scale=2.0,
        use_causal_crown_proxy=True,
        stiff_contact=True,
        low_lag=True,
    )
    res_bs = run_ball_steer_episode(c_dr, "BS3_fp32_tier1_fused", ball_nd)
    assert math.isfinite(res_bs["score"])
    assert res_bs["surv_frac"] > 0.25
