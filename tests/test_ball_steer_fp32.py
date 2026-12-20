"""Tests for Tier 1 Sensor-Fused Ball Balancing & Steering FP32 policy (host-CI safe, zero top-level MuJoCo)."""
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
    BALL_STEER_HID,
    BALL_STEER_IN,
    BALL_STEER_OUT,
    BALL_STEER_PARAMS,
    BallSteerFP32,
    BallSteerTier1Fusion,
)

ROOT = Path(__file__).resolve().parent.parent
BALL_STEER_H = ROOT / "firmware" / "core" / "ball_steer_fp32.h"


def test_ball_steer_fp32_header_rodata_size_and_zero_dram():
    txt = BALL_STEER_H.read_text(encoding="utf-8")
    m_in = re.search(r"#define\s+BALL_STEER_FP32_IN\s+(\d+)", txt)
    m_hid = re.search(r"#define\s+BALL_STEER_FP32_HID\s+(\d+)", txt)
    m_out = re.search(r"#define\s+BALL_STEER_FP32_OUT\s+(\d+)", txt)
    m_p = re.search(r"#define\s+BALL_STEER_FP32_PARAMS\s+(\d+)", txt)
    m_b = re.search(r"#define\s+BALL_STEER_FP32_BYTES\s+(\d+)", txt)
    assert all(m is not None for m in (m_in, m_hid, m_out, m_p, m_b))

    n_in = int(m_in.group(1))
    n_hid = int(m_hid.group(1))
    n_out = int(m_out.group(1))
    params = int(m_p.group(1))
    nbytes = int(m_b.group(1))

    assert n_in == BALL_STEER_IN
    assert n_hid == BALL_STEER_HID
    assert n_out == BALL_STEER_OUT == 2
    assert params == BALL_STEER_PARAMS == n_in * n_hid + n_hid + n_hid * n_out + n_out
    assert nbytes == BALL_STEER_BYTES == params * 4
    assert nbytes <= 2048  # <= 2 KiB .rodata flash budget
    assert "static const float BALL_STEER_FP32_W1" in txt
    assert "static const float BALL_STEER_FP32_B1" in txt
    assert "static const float BALL_STEER_FP32_W2" in txt
    assert "static const float BALL_STEER_FP32_B2" in txt
    # Zero mutable static internal DRAM arrays in header
    mutable_statics = re.findall(r"^\s*static\s+(?!const\b|inline\b)", txt, re.M)
    assert not mutable_statics


def test_ball_steer_fp32_bounded_outputs_and_fail_closed():
    extreme_inputs = [
        (0.0,) * BALL_STEER_IN,
        (1.0,) * BALL_STEER_IN,
        (-1.0,) * BALL_STEER_IN,
        (10.0,) * BALL_STEER_IN,
        (-10.0,) * BALL_STEER_IN,
        tuple((-1.0 if i % 2 else 1.0) * 0.85 for i in range(BALL_STEER_IN)),
    ]
    for feats in extreme_inputs:
        for cb, db in ((0.0, 0.0), (0.20, -0.15), (-0.23, 0.23), (0.50, -0.50)):
            left, right, ok = BallSteerFP32.residual(feats, cb, db, BALL_STEER_DUTY_CAP)
            assert ok is True
            assert math.isfinite(left) and math.isfinite(right)
            assert -BALL_STEER_DUTY_CAP - 1e-9 <= left <= BALL_STEER_DUTY_CAP + 1e-9
            assert -BALL_STEER_DUTY_CAP - 1e-9 <= right <= BALL_STEER_DUTY_CAP + 1e-9

        # Duty cap above stock 0.23 is strictly clamped to 0.23; lower cap is respected
        l_hi, r_hi, ok_hi = BallSteerFP32.residual(feats, 0.22, 0.22, 0.99)
        assert ok_hi is True
        assert abs(l_hi) <= BALL_STEER_DUTY_CAP + 1e-9 and abs(r_hi) <= BALL_STEER_DUTY_CAP + 1e-9
        l_lo, r_lo, ok_lo = BallSteerFP32.residual(feats, 0.22, 0.22, 0.10)
        assert ok_lo is True
        assert abs(l_lo) <= 0.10 + 1e-9 and abs(r_lo) <= 0.10 + 1e-9

    # Fail-closed on NaN, Inf, or bad feature length
    bad_nan = (float("nan"),) + (0.0,) * (BALL_STEER_IN - 1)
    bad_inf = (0.0,) * (BALL_STEER_IN - 1) + (float("inf"),)
    for feats, cb, db, cap in (
        (bad_nan, 0.05, 0.05, 0.23),
        (bad_inf, 0.05, 0.05, 0.23),
        ((0.0,) * BALL_STEER_IN, float("nan"), 0.0, 0.23),
        ((0.0,) * BALL_STEER_IN, 0.0, float("-inf"), 0.23),
        ((0.0,) * BALL_STEER_IN, 0.0, 0.0, float("nan")),
        ((0.0,) * (BALL_STEER_IN - 1), 0.0, 0.0, 0.23),
    ):
        left, right, ok = BallSteerFP32.residual(feats, cb, db, cap)
        assert ok is False
        assert left == 0.0 and right == 0.0


def test_ball_steer_tier1_fusion_stateful_controller_sanity():
    ctrl = BallSteerTier1Fusion(pitch_ref=0.042)
    for k in range(25):
        left, right, ok, feats = ctrl.step(
            roll=0.02 * math.sin(0.2 * k),
            pitch=0.042 + 0.015 * math.cos(0.2 * k),
            gx=0.08 * math.cos(0.2 * k),
            gy=-0.06 * math.sin(0.2 * k),
            gz=0.15,
            wl_rad_s=-2.5,
            wr_rad_s=-2.8,
            a_imu_x=0.12,
            a_imu_y=-0.05,
            az_centered=0.35 * math.sin(0.5 * k),
            az_hf_vib=0.12,
            quad_drop_front=0.15,
            quad_lr_asym=-0.08,
            v_des_x=0.10,
            w_des_z=0.25,
            dt=0.02,
        )
        assert ok is True
        assert len(feats) == BALL_STEER_IN
        assert all(math.isfinite(f) and -1.01 <= f <= 1.01 for f in feats)
        assert -BALL_STEER_DUTY_CAP <= left <= BALL_STEER_DUTY_CAP
        assert -BALL_STEER_DUTY_CAP <= right <= BALL_STEER_DUTY_CAP


def test_ball_steer_fp32_c99_strict_compile_parity_and_speed(tmp_path):
    if shutil.which("gcc") is None:
        pytest.skip("gcc not installed")
    src = tmp_path / "ball_steer_wrap.c"
    so = tmp_path / "libball_steer_wrap.so"
    src.write_text(
        f'#include "{BALL_STEER_H}"\n'
        '#include <time.h>\n'
        'int run_res(const float x[BALL_STEER_FP32_IN], float cb, float db, float cap, float *lo, float *ro) {\n'
        '    return ball_steer_fp32_residual(x, cb, db, cap, lo, ro) ? 1 : 0;\n'
        '}\n'
        'double bench_ns(int iters) {\n'
        '    float x[BALL_STEER_FP32_IN] = {0};\n'
        '    for (int i = 0; i < BALL_STEER_FP32_IN; ++i) x[i] = 0.05f * (float)(i - 7);\n'
        '    float lo = 0.0f, ro = 0.0f, sink = 0.0f;\n'
        '    struct timespec t0, t1;\n'
        '    clock_gettime(CLOCK_MONOTONIC, &t0);\n'
        '    for (int i = 0; i < iters; ++i) {\n'
        '        x[0] = (float)((i & 15) - 8) * 0.05f;\n'
        '        (void)ball_steer_fp32_residual(x, 0.04f, -0.02f, 0.23f, &lo, &ro);\n'
        '        sink += lo + ro;\n'
        '    }\n'
        '    clock_gettime(CLOCK_MONOTONIC, &t1);\n'
        '    if (sink > 1e30f) return -1.0;\n'
        '    return ((double)(t1.tv_sec - t0.tv_sec) * 1e9 + (double)(t1.tv_nsec - t0.tv_nsec)) / (double)iters;\n'
        '}\n',
        encoding="utf-8",
    )
    subprocess.run(
        [
            "gcc", "-std=c99", "-O2", "-shared", "-fPIC",
            "-D_POSIX_C_SOURCE=199309L",
            "-Wall", "-Wextra", "-Werror", "-Wshadow", "-Wconversion",
            "-Wdouble-promotion", "-Wvla",
            str(src), "-o", str(so), "-lm",
        ],
        check=True,
    )
    lib = ctypes.CDLL(str(so))
    lib.run_res.argtypes = [
        ctypes.POINTER(ctypes.c_float),
        ctypes.c_float,
        ctypes.c_float,
        ctypes.c_float,
        ctypes.POINTER(ctypes.c_float),
        ctypes.POINTER(ctypes.c_float),
    ]
    lib.run_res.restype = ctypes.c_int
    lib.bench_ns.argtypes = [ctypes.c_int]
    lib.bench_ns.restype = ctypes.c_double

    cases = [
        (tuple(0.0 for _ in range(BALL_STEER_IN)), 0.0, 0.0, 0.23),
        (tuple(0.08 * ((i % 7) - 3) for i in range(BALL_STEER_IN)), 0.06, -0.04, 0.23),
        (tuple((-1.0 if i % 2 else 1.0) * 0.45 for i in range(BALL_STEER_IN)), -0.10, 0.08, 0.23),
        (tuple(0.95 for _ in range(BALL_STEER_IN)), 0.18, 0.12, 0.23),
        (tuple(-0.75 for _ in range(BALL_STEER_IN)), -0.15, -0.10, 0.15),
    ]
    for feats, cb, db, cap in cases:
        arr = (ctypes.c_float * BALL_STEER_IN)(*feats)
        lo, ro = ctypes.c_float(), ctypes.c_float()
        ok_c = lib.run_res(arr, cb, db, cap, ctypes.byref(lo), ctypes.byref(ro))
        pl, pr, ok_py = BallSteerFP32.residual(feats, cb, db, cap)
        assert ok_c == 1 and ok_py is True
        assert math.isfinite(lo.value) and math.isfinite(ro.value)
        assert abs(lo.value - pl) < 1e-5
        assert abs(ro.value - pr) < 1e-5

    # Verify C99 fail-closed NaN check
    nan_arr = (ctypes.c_float * BALL_STEER_IN)(float("nan"), *([0.0] * (BALL_STEER_IN - 1)))
    lo, ro = ctypes.c_float(1.0), ctypes.c_float(1.0)
    assert lib.run_res(nan_arr, 0.05, 0.05, 0.23, ctypes.byref(lo), ctypes.byref(ro)) == 0
    assert lo.value == 0.0 and ro.value == 0.0

    ns = lib.bench_ns(20000)
    assert 0.0 < ns < 5000.0


def test_ball_steer_mujoco_smoke_optional():
    pytest.importorskip("mujoco")
    from dataclasses import replace
    from sim.mujoco.ball_steer_fusion import build_course_suites, run_ball_steer_episode

    _, held = build_course_suites(base_seed=151)
    course = replace(held[0], duration_s=1.2)
    net_dict = {
        "n_in": BALL_STEER_IN,
        "n_hid": BALL_STEER_HID,
        "params": list(BallSteerFP32.W1) + list(BallSteerFP32.B1) + list(BallSteerFP32.W2) + list(BallSteerFP32.B2),
    }
    row = run_ball_steer_episode(course, "BS3_fp32_tier1_fused", net_dict)
    assert math.isfinite(row["score"])
    assert row["surv_frac"] > 0.25
    assert row["max_tilt_deg"] >= 0.0
