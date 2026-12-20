"""Tests for Grip-Aware Controlled Wheelies & Ground Acrobatics FP32 Policy.

Strictly CI-safe: zero top-level mujoco or sim.mujoco imports.
The MuJoCo closed-loop smoke test gates on pytest.importorskip("mujoco") inside the test body.
"""
from __future__ import annotations

import ctypes
import math
from pathlib import Path
import re
import shutil
import subprocess

import pytest

from firmware.core.traction_fp32 import TractionStateTracker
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
WHEELIE_H = ROOT / "firmware" / "core" / "wheelie_fp32.h"


def test_wheelie_fp32_header_rodata_budget_and_zero_dram():
    txt = WHEELIE_H.read_text(encoding="utf-8")
    m_p = re.search(r"#define\s+WHEELIE_FP32_TOTAL_PARAMS\s+(\d+)", txt)
    m_b = re.search(r"#define\s+WHEELIE_FP32_TOTAL_BYTES\s+(\d+)", txt)
    assert m_p is not None and m_b is not None
    params = int(m_p.group(1))
    nbytes = int(m_b.group(1))
    assert params == WHEELIE_TOTAL_PARAMS
    assert nbytes == WHEELIE_TOTAL_BYTES == params * 4
    assert nbytes <= 512, f".rodata budget exceeded: {nbytes} B > 512 B"
    for sym in (
        "static const float WHEELIE_STOCK_W1",
        "static const float WHEELIE_STOCK_B1",
        "static const float WHEELIE_STOCK_W2",
        "static const float WHEELIE_STOCK_B2",
        "static const float WHEELIE_BAL_W1",
        "static const float WHEELIE_BAL_B1",
        "static const float WHEELIE_BAL_W2",
        "static const float WHEELIE_BAL_B2",
    ):
        assert sym in txt
    # Zero mutable static internal DRAM arrays in header
    mutable_statics = re.findall(r"^\s*static\s+(?!const\b|inline\b)", txt, re.M)
    assert not mutable_statics


def test_wheelie_fp32_bounded_motor_commands_and_tracker_reuse():
    extreme_inputs = [
        (0.0,) * WHEELIE_IN,
        (1.0,) * WHEELIE_IN,
        (-1.0,) * WHEELIE_IN,
        (1e4, -1e4, 1e3, -1e3, 1e3, 1e3, -1e3, 1e3, 1.0, 1e4),
        (-1e4, 1e4, -1e3, 1e3, -1e3, -1e3, 1e3, 0.0, -1.0, -1e4),
        (0.30, 0.15, 0.45, -0.10, 0.05, 0.04, 0.02, 0.12, 0.65, 0.52),
    ]
    for mode in (WHEELIE_MODE_STOCK, WHEELIE_MODE_BALLASTED):
        for feats in extreme_inputs:
            uv, uw = WheeliePolicyFP32.step(mode, feats)
            ul, ur = WheeliePolicyFP32.wheel_duties(mode, feats)
            for v in (uv, uw, ul, ur):
                assert math.isfinite(v)
                assert -1.0 <= v <= 1.0

    # Verify WheelieStateTracker cleanly reuses TractionStateTracker with zero NumPy
    tracker = WheelieStateTracker()
    assert isinstance(tracker.traction, TractionStateTracker)
    for _ in range(10):
        tracker.update_imu_200hz(sf_x=3.35, sf_z=9.21, pitch_rate=0.5, gyro_z=0.1, dt=0.005)
    ul, ur, uv, uw, feats = tracker.step(
        mode=WHEELIE_MODE_STOCK,
        v_l=0.35,
        v_r=0.36,
        sf_x=3.35,
        sf_y=0.05,
        pitch_rate=0.5,
        gyro_z=0.1,
        imu_hf_vib=0.06,
        target_pitch=math.radians(16.5),
        w_req=0.0,
        v_req_hint=0.80,
        dt=0.02,
    )
    assert len(feats) == WHEELIE_IN
    assert all(math.isfinite(x) and -1.0 <= x <= 1.0 for x in feats)
    assert all(math.isfinite(v) and -1.0 <= v <= 1.0 for v in (ul, ur, uv, uw))
    assert tracker.pitch_est > 0.0


def test_wheelie_fp32_c99_strict_compile_parity_and_speed(tmp_path):
    if shutil.which("gcc") is None:
        pytest.skip("gcc not installed")
    src = tmp_path / "wheelie_wrap.c"
    so = tmp_path / "libwheelie_wrap.so"
    src.write_text(
        f'#include "{WHEELIE_H}"\n'
        "#include <time.h>\n"
        "void run_step(int mode, const float x[10], float *uv, float *uw, float *ul, float *ur) {\n"
        "    wheelie_fp32_step(mode, x, uv, uw);\n"
        "    wheelie_fp32_wheel_duties(mode, x, ul, ur);\n"
        "}\n"
        "double bench_ns(int mode, int iters) {\n"
        "    float x[10] = {0.50f, 0.12f, 0.35f, -0.08f, 0.15f, 0.10f, 0.05f, 0.22f, 0.60f, 0.55f};\n"
        "    float ul = 0.0f, ur = 0.0f, sink = 0.0f;\n"
        "    struct timespec t0, t1;\n"
        "    clock_gettime(CLOCK_MONOTONIC, &t0);\n"
        "    for (int i = 0; i < iters; ++i) {\n"
        "        x[0] = (float)(i & 15) * 0.05f;\n"
        "        wheelie_fp32_wheel_duties(mode, x, &ul, &ur);\n"
        "        sink += ul + ur;\n"
        "    }\n"
        "    clock_gettime(CLOCK_MONOTONIC, &t1);\n"
        "    if (sink > 1e30f) return -1.0;\n"
        "    return ((double)(t1.tv_sec - t0.tv_sec) * 1e9 + (double)(t1.tv_nsec - t0.tv_nsec)) / (double)iters;\n"
        "}\n",
        encoding="utf-8",
    )
    subprocess.run(
        [
            "gcc", "-O2", "-shared", "-fPIC",
            "-Wall", "-Wextra", "-Werror", "-Wshadow", "-Wconversion",
            "-Wdouble-promotion", "-Wvla",
            str(src), "-o", str(so), "-lm",
        ],
        check=True,
    )
    lib = ctypes.CDLL(str(so))
    lib.run_step.argtypes = [
        ctypes.c_int,
        ctypes.POINTER(ctypes.c_float),
        ctypes.POINTER(ctypes.c_float),
        ctypes.POINTER(ctypes.c_float),
        ctypes.POINTER(ctypes.c_float),
        ctypes.POINTER(ctypes.c_float),
    ]
    lib.bench_ns.argtypes = [ctypes.c_int, ctypes.c_int]
    lib.bench_ns.restype = ctypes.c_double

    cases = [
        (0.00, 0.00, 0.00, 0.00, 0.00, 0.00, 0.00, 0.00, 0.00, 0.52),
        (0.50, 0.15, 0.45, -0.05, 0.10, 0.08, 0.04, 0.25, 0.72, 0.55),
        (0.62, -0.25, 0.18, 0.12, -0.08, 0.05, -0.06, 0.18, -0.20, 0.65),
        (0.10, 0.05, 0.70, -0.75, 0.35, 0.40, 0.50, 0.65, -0.55, -0.45),
        (-0.05, -0.10, -0.35, 0.40, -0.20, -0.15, -0.25, 0.10, -0.75, -0.38),
    ]
    for mode in (WHEELIE_MODE_STOCK, WHEELIE_MODE_BALLASTED):
        for feats in cases:
            arr = (ctypes.c_float * WHEELIE_IN)(*feats)
            uv, uw, ul, ur = ctypes.c_float(), ctypes.c_float(), ctypes.c_float(), ctypes.c_float()
            lib.run_step(mode, arr, ctypes.byref(uv), ctypes.byref(uw), ctypes.byref(ul), ctypes.byref(ur))
            puv, puw = WheeliePolicyFP32.step(mode, feats)
            pul, pur = WheeliePolicyFP32.wheel_duties(mode, feats)
            assert abs(uv.value - puv) < 1e-5
            assert abs(uw.value - puw) < 1e-5
            assert abs(ul.value - pul) < 1e-5
            assert abs(ur.value - pur) < 1e-5
            assert -1.0 <= ul.value <= 1.0 and -1.0 <= ur.value <= 1.0

        ns = lib.bench_ns(mode, 20000)
        assert 0.0 < ns < 5000.0


def test_wheelie_fp32_mujoco_smoke():
    pytest.importorskip("mujoco")
    from sim.mujoco.wheelie_acrobatics_train import build_wheelie_suites, run_wheelie_episode

    _, held_eps = build_wheelie_suites()
    stock_nd = {
        "n_hid": WheeliePolicyFP32.STOCK_HID,
        "params": list(WheeliePolicyFP32.STOCK_W1)
        + list(WheeliePolicyFP32.STOCK_B1)
        + list(WheeliePolicyFP32.STOCK_W2)
        + list(WheeliePolicyFP32.STOCK_B2),
    }
    bal_nd = {
        "n_hid": WheeliePolicyFP32.BAL_HID,
        "params": list(WheeliePolicyFP32.BAL_W1)
        + list(WheeliePolicyFP32.BAL_B1)
        + list(WheeliePolicyFP32.BAL_W2)
        + list(WheeliePolicyFP32.BAL_B2),
    }

    # 1. Stock dynamic wheelie smoke: pops caster > 3 mm without slamming rear bracket
    ep_dw = next(e for e in held_eps if e.kind == "stock_dynamic_wheelie" and e.mu > 0.65)
    res_dw, _ = run_wheelie_episode(ep_dw, "mlp", stock_nd)
    assert res_dw["max_caster_clear_mm"] > 3.0
    assert res_dw["hover_s"] > 0.25
    assert res_dw["rear_slams"] == 0

    # 2. Ballasted sustained wheelie smoke: holds multi-second two-wheel balance
    ep_bal = next(e for e in held_eps if e.kind == "ballasted_sustained_wheelie" and e.mu > 0.70)
    res_bal, _ = run_wheelie_episode(ep_bal, "mlp", bal_nd)
    assert res_bal["balance_pct"] > 80.0
    assert res_bal["rear_slams"] == 0
