"""Tests for Workstream F: End-to-End Autonomous Ball-Ferry FP32 policy & 5-phase mission."""
from __future__ import annotations

import ctypes
import math
from pathlib import Path
import re
import shutil
import subprocess
import sys

import pytest

from firmware.core.ball_ferry_fp32 import (
    BALL_FERRY_BYTES,
    BALL_FERRY_DUTY_CAP,
    BALL_FERRY_HID,
    BALL_FERRY_IN,
    BALL_FERRY_OUT,
    BALL_FERRY_PARAMS,
    BallFerryPolicyFP32,
)

ROOT = Path(__file__).resolve().parent.parent
FERRY_H = ROOT / "firmware" / "core" / "ball_ferry_fp32.h"
FERRY_DOC = ROOT / "docs" / "BALL-FERRY.md"


def test_ball_ferry_fp32_header_rodata_size_and_zero_dram():
    txt = FERRY_H.read_text(encoding="utf-8")
    m_p = re.search(r"#define\s+BALL_FERRY_FP32_PARAMS\s+(\d+)", txt)
    m_b = re.search(r"#define\s+BALL_FERRY_FP32_BYTES\s+(\d+)", txt)
    assert m_p is not None and m_b is not None
    params = int(m_p.group(1))
    nbytes = int(m_b.group(1))
    assert params == BALL_FERRY_PARAMS == 116
    assert nbytes == BALL_FERRY_BYTES == params * 4
    assert nbytes <= 1024
    assert BALL_FERRY_IN == 12
    assert BALL_FERRY_HID == 6
    assert BALL_FERRY_OUT == 2
    for sym in (
        "static const float BALL_FERRY_FP32_WLIN",
        "static const float BALL_FERRY_FP32_W1",
        "static const float BALL_FERRY_FP32_B1",
        "static const float BALL_FERRY_FP32_W2",
        "static const float BALL_FERRY_FP32_B2",
    ):
        assert sym in txt
    # Zero mutable static internal DRAM arrays in header
    mutable_statics = re.findall(r"^\s*static\s+(?!const\b|inline\b)", txt, re.M)
    assert not mutable_statics


def test_ball_ferry_fp32_python_bounds_and_fail_closed():
    # Extreme finite inputs must stay strictly within [-BALL_FERRY_DUTY_CAP, +BALL_FERRY_DUTY_CAP]
    extreme_inputs = [
        (0.0,) * 12,
        (2.0,) * 12,
        (-2.0,) * 12,
        (1.5, -1.2, 0.8, -0.9, 0.4, -0.6, 0.99, -1.0, 0.5, -0.8, 0.9, 1.2),
        (-1.8, 1.4, -0.7, 1.1, -0.5, 0.7, -0.95, 1.1, -0.4, 0.77, -1.2, -0.9),
    ]
    for feats in extreme_inputs:
        dl, dr = BallFerryPolicyFP32.step(feats)
        assert math.isfinite(dl) and math.isfinite(dr)
        assert -BALL_FERRY_DUTY_CAP <= dl <= BALL_FERRY_DUTY_CAP
        assert -BALL_FERRY_DUTY_CAP <= dr <= BALL_FERRY_DUTY_CAP

    # Non-finite inputs must fail closed to (0.0, 0.0)
    for bad in (float("nan"), float("inf"), float("-inf")):
        feats = [0.1] * 12
        feats[5] = bad
        assert BallFerryPolicyFP32.step(feats) == (0.0, 0.0)

    # Feature builder matches 12-tuple contract and stays bounded
    f = BallFerryPolicyFP32.build_features(0.15, -0.8, 0.05, 0.3, -0.2, 0.1, -20.0, -12.0, -14.0, 0.5, 10.2)
    assert len(f) == 12
    assert all(math.isfinite(v) and -2.0 <= v <= 2.0 for v in f)


def test_ball_ferry_fp32_c99_strict_compile_parity_and_speed(tmp_path):
    if sys.platform == "win32" or shutil.which("gcc") is None:
        pytest.skip("POSIX gcc required for shared-library C99 parity test")
    src = tmp_path / "ball_ferry_wrap.c"
    so = tmp_path / "libball_ferry_wrap.so"
    src.write_text(
        f'#include "{FERRY_H}"\n'
        '#include <time.h>\n'
        'void run_step(const float x[12], float *dl, float *dr) {\n'
        '    ball_ferry_fp32_step(x, dl, dr);\n'
        '}\n'
        'double bench_ns(int iters) {\n'
        '    float x[12] = {0.25f, -0.30f, 0.12f, -0.18f, 0.05f, -0.08f, -0.60f, -0.75f, 0.04f, -0.09f, 0.14f, 0.08f};\n'
        '    float dl = 0.0f, dr = 0.0f, sink = 0.0f;\n'
        '    struct timespec t0, t1;\n'
        '    clock_gettime(CLOCK_MONOTONIC, &t0);\n'
        '    for (int i = 0; i < iters; ++i) {\n'
        '        x[0] = (float)((i & 31) - 16) * 0.05f;\n'
        '        ball_ferry_fp32_step(x, &dl, &dr);\n'
        '        sink += dl + dr;\n'
        '    }\n'
        '    clock_gettime(CLOCK_MONOTONIC, &t1);\n'
        '    if (sink > 1e30f) return -1.0;\n'
        '    return ((double)(t1.tv_sec - t0.tv_sec) * 1e9 + (double)(t1.tv_nsec - t0.tv_nsec)) / (double)iters;\n'
        '}\n',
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
        ctypes.POINTER(ctypes.c_float),
        ctypes.POINTER(ctypes.c_float),
        ctypes.POINTER(ctypes.c_float),
    ]
    lib.bench_ns.argtypes = [ctypes.c_int]
    lib.bench_ns.restype = ctypes.c_double

    cases = [
        (0.0,) * 12,
        (0.25, -0.30, 0.12, -0.18, 0.05, -0.08, -0.60, -0.75, 0.04, -0.09, 0.14, 0.08),
        (-0.45, 0.55, -0.22, 0.40, -0.15, 0.25, 0.40, -0.50, -0.10, 0.11, -0.20, -0.35),
        (1.10, 0.80, 0.35, -0.60, 0.30, -0.45, -0.95, -0.90, 0.22, -0.31, 0.54, 0.65),
        (-1.40, -0.90, -0.40, 0.70, -0.35, 0.50, 0.85, 0.60, -0.30, -0.24, 0.42, -0.55),
    ]
    for feats in cases:
        arr = (ctypes.c_float * 12)(*feats)
        dl, dr = ctypes.c_float(), ctypes.c_float()
        lib.run_step(arr, ctypes.byref(dl), ctypes.byref(dr))
        pdl, pdr = BallFerryPolicyFP32.step(feats)
        assert math.isfinite(dl.value) and math.isfinite(dr.value)
        assert abs(dl.value - pdl) < 1e-5
        assert abs(dr.value - pdr) < 1e-5

    # Verify fail-closed on NaN in C99
    nan_arr = (ctypes.c_float * 12)(0.0, 0.0, float("nan"), 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0)
    dl, dr = ctypes.c_float(1.0), ctypes.c_float(1.0)
    lib.run_step(nan_arr, ctypes.byref(dl), ctypes.byref(dr))
    assert dl.value == 0.0 and dr.value == 0.0

    ns = lib.bench_ns(20000)
    assert 0.0 < ns < 5000.0


def test_ball_ferry_doc_present():
    assert FERRY_DOC.is_file()
    txt = FERRY_DOC.read_text(encoding="utf-8")
    assert "solo_ground" in txt
    assert "dt = 0.001" in txt


def test_ball_ferry_mujoco_smoke_solo_impassable_and_full_mission():
    pytest.importorskip("mujoco")
    bf = pytest.importorskip("sim.mujoco.ball_ferry")

    theta = bf.load_theta_from_firmware_py()
    held = bf.default_heldout_scenarios()

    # 1. Solo-robot baseline must fail to cross the obstacle + trench corridor
    solo_res = bf.run_solo_ground(held[0])
    assert solo_res.solo_ground is True
    assert solo_res.full_mission is False
    assert solo_res.traversed is False

    # 2. Full 5-phase autonomous ball-ferry mission succeeds end-to-end with onboard sensors only
    passed = None
    for sc in held[:4]:
        res = bf.run_ferry_trial(sc, theta, noisy_sensors=True)
        if res.full_mission:
            passed = res
            break
    assert passed is not None, "Expected at least one of the first 4 held-out trials to complete the full 5-phase mission"
    assert passed.mounted is True
    assert passed.traversed is True
    assert passed.dismounted is True
    assert passed.final_phase == "DONE"
    assert passed.final_chassis_x_m >= 2.55
