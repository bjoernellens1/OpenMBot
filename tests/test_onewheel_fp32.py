"""Tests for Workstream H: distilled C99 FP32 one-wheel dynamic balance & surfing policy.

CI-safe: zero top-level mujoco or sim.mujoco imports (MuJoCo smoke test gated via pytest.importorskip).
"""
from __future__ import annotations

import ctypes
import math
from pathlib import Path
import re
import shutil
import subprocess

import pytest

from firmware.core.onewheel_fp32 import (
    ONEWHEEL_BYTES,
    ONEWHEEL_HID,
    ONEWHEEL_IN,
    ONEWHEEL_OUT,
    ONEWHEEL_PARAMS,
    OneWheelFP32,
    OneWheelStateTracker,
)

ROOT = Path(__file__).resolve().parent.parent
ONEWHEEL_H = ROOT / "firmware" / "core" / "onewheel_fp32.h"


def test_onewheel_fp32_header_rodata_size_and_zero_dram():
    txt = ONEWHEEL_H.read_text(encoding="utf-8")
    m_in = re.search(r"#define\s+ONEWHEEL_FP32_IN\s+(\d+)", txt)
    m_hid = re.search(r"#define\s+ONEWHEEL_FP32_HID\s+(\d+)", txt)
    m_out = re.search(r"#define\s+ONEWHEEL_FP32_OUT\s+(\d+)", txt)
    m_p = re.search(r"#define\s+ONEWHEEL_FP32_PARAMS\s+(\d+)", txt)
    m_b = re.search(r"#define\s+ONEWHEEL_FP32_BYTES\s+(\d+)", txt)
    assert all(m is not None for m in (m_in, m_hid, m_out, m_p, m_b))

    n_in = int(m_in.group(1))
    n_hid = int(m_hid.group(1))
    n_out = int(m_out.group(1))
    params = int(m_p.group(1))
    nbytes = int(m_b.group(1))

    assert n_in == ONEWHEEL_IN == 10
    assert n_hid == ONEWHEEL_HID
    assert n_out == ONEWHEEL_OUT == 2
    assert params == ONEWHEEL_PARAMS == (n_in * n_hid + n_hid + n_hid * n_out + n_out)
    assert nbytes == ONEWHEEL_BYTES == params * 4
    assert nbytes <= 512

    assert "static const float ONEWHEEL_FP32_W1" in txt
    assert "static const float ONEWHEEL_FP32_B1" in txt
    assert "static const float ONEWHEEL_FP32_W2" in txt
    assert "static const float ONEWHEEL_FP32_B2" in txt

    # Zero mutable static internal DRAM arrays in header
    mutable_statics = re.findall(r"^\s*static\s+(?!const\b|inline\b)", txt, re.M)
    assert not mutable_statics


def test_onewheel_fp32_bounds_and_state_tracker():
    extreme_inputs = [
        (0.0,) * 10,
        (1.5,) * 10,
        (-1.5,) * 10,
        (10.0, 10.0, 10.0, 10.0, 10.0, 10.0, 10.0, 10.0, 10.0, 1.0),
        (-10.0, -10.0, -10.0, -10.0, -10.0, -10.0, -10.0, -10.0, -10.0, -1.0),
        (0.95, 0.45, -0.10, 0.15, -0.25, 0.65, 0.55, -0.80, 0.30, 0.20),
        (0.45, -0.35, 0.10, -0.10, 0.20, 0.35, 0.72, -0.90, -0.15, -0.40),
    ]
    for feats in extreme_inputs:
        ul, ur = OneWheelFP32.act(feats)
        assert math.isfinite(ul) and math.isfinite(ur)
        assert -1.0 <= ul <= 1.0
        assert -1.0 <= ur <= 1.0

    # Causal state tracker: flat rest -> tilted 1-wheel launch -> clean upright settle
    tr = OneWheelStateTracker()
    for _ in range(10):
        tr.update_imu(0.0, 0.0, 9.80665, 0.0, 0.0, dt=0.005)
    assert abs(tr.roll_est) < 0.02
    assert not tr.launched

    # Simulate roll-up into 1-wheel balance (~38 deg)
    for _ in range(40):
        tr.update_imu(0.0, 9.80665 * math.sin(0.66), 9.80665 * math.cos(0.66), 3.3, 0.0, dt=0.005)
    ul, ur, feats = tr.step(wx=1.5, wy=0.1, wz=-1.2, a_imu_y=5.8, a_imu_z=7.7, v_l=-0.4, v_r=-0.95, dt=0.02)
    assert tr.launched
    assert len(feats) == 10
    assert -1.0 <= ul <= 1.0 and -1.0 <= ur <= 1.0

    # Simulate clean upright landing settle for > 0.14 s -> zeros motor duty cleanly
    tr.roll_est = 0.01
    tr.pitch_est = 0.0
    for _ in range(10):
        ul, ur, _ = tr.step(wx=0.05, wy=0.0, wz=0.0, a_imu_y=0.0, a_imu_z=9.8, v_l=0.0, v_r=0.0, dt=0.02)
    assert ul == 0.0 and ur == 0.0


def test_onewheel_fp32_c99_strict_compile_parity_and_speed(tmp_path):
    if shutil.which("gcc") is None:
        pytest.skip("gcc not installed")
    src = tmp_path / "onewheel_wrap.c"
    so = tmp_path / "libonewheel_wrap.so"
    src.write_text(
        f'#define _POSIX_C_SOURCE 199309L\n'
        f'#include "{ONEWHEEL_H}"\n'
        '#include <time.h>\n'
        'void run_act(const float x[10], float *ul, float *ur) {\n'
        '    onewheel_fp32_act(x, ul, ur);\n'
        '}\n'
        'double bench_ns(int iters) {\n'
        '    float x[10] = {0.72f, 0.25f, -0.12f, 0.08f, -0.30f, 0.55f, 0.65f, -0.82f, 0.22f, 0.15f};\n'
        '    float ul = 0.0f, ur = 0.0f, sink = 0.0f;\n'
        '    struct timespec t0, t1;\n'
        '    clock_gettime(CLOCK_MONOTONIC, &t0);\n'
        '    for (int i = 0; i < iters; ++i) {\n'
        '        x[0] = 0.35f + (float)(i & 15) * 0.04f;\n'
        '        onewheel_fp32_act(x, &ul, &ur);\n'
        '        sink += ul + ur;\n'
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
            "-Wall", "-Wextra", "-Werror", "-Wshadow", "-Wconversion",
            "-Wdouble-promotion", "-Wvla",
            str(src), "-o", str(so), "-lm",
        ],
        check=True,
    )
    lib = ctypes.CDLL(str(so))
    lib.run_act.argtypes = [
        ctypes.POINTER(ctypes.c_float),
        ctypes.POINTER(ctypes.c_float),
        ctypes.POINTER(ctypes.c_float),
    ]
    lib.bench_ns.argtypes = [ctypes.c_int]
    lib.bench_ns.restype = ctypes.c_double

    cases = [
        (0.00, 0.00, 0.00, 0.00, 0.00, 0.00, 0.82, 0.00, 0.00, 0.00),
        (0.55, 0.40, -0.15, 0.10, -0.35, 0.45, 0.68, -0.90, 0.10, -0.50),
        (0.88, 0.50, -0.05, -0.12, -0.45, 0.65, 0.52, -0.85, 0.25, 0.35),
        (0.42, -0.45, 0.12, 0.05, 0.15, 0.32, 0.76, -0.60, -0.20, 0.60),
        (1.10, 0.60, -0.20, 0.25, -0.10, 0.75, 0.30, -0.50, 0.40, 0.90),
    ]
    for feats in cases:
        arr = (ctypes.c_float * 10)(*feats)
        ul, ur = ctypes.c_float(), ctypes.c_float()
        lib.run_act(arr, ctypes.byref(ul), ctypes.byref(ur))
        pul, pur = OneWheelFP32.act(feats)
        assert math.isfinite(ul.value) and math.isfinite(ur.value)
        assert -1.0 <= ul.value <= 1.0 and -1.0 <= ur.value <= 1.0
        assert abs(ul.value - pul) < 1e-5
        assert abs(ur.value - pur) < 1e-5

    ns = lib.bench_ns(20000)
    assert 0.0 < ns < 5000.0


def test_onewheel_mujoco_smoke():
    pytest.importorskip("mujoco")
    from sim.mujoco.onewheel_acrobatics import build_onewheel_suites, run_onewheel_episode

    _, held_eps = build_onewheel_suites()
    nd = {
        "n_hid": ONEWHEEL_HID,
        "params": list(OneWheelFP32.W1) + list(OneWheelFP32.B1) + list(OneWheelFP32.W2) + list(OneWheelFP32.B2),
    }

    # 1. Flat floor J-flick cannot roll stock mBot2 onto 1 wheel (rollover a_y = 1.221g > mu)
    flat_ep = next(e for e in held_eps if e.kind == "flat_floor_jflick")
    r_flat, _ = run_onewheel_episode(flat_ep, "mlp", nd)
    assert r_flat["max_1wheel_s"] == 0.0
    assert r_flat["upright_landed"] is True
    assert r_flat["turtle_flip"] is False

    # 2. Held-out wedge launch pops cleanly onto 1 wheel and lands upright without turtle flip
    wedge_ep = next(e for e in held_eps if e.kind == "wedge_launch_stock")
    r_wedge, _ = run_onewheel_episode(wedge_ep, "mlp", nd)
    assert r_wedge["max_1wheel_s"] > 0.08
    assert r_wedge["peak_roll_deg"] > 18.0
    assert r_wedge["turtle_flip"] is False
    assert r_wedge["upright_landed"] is True
