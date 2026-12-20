"""Tests for Tier 1 #5: distilled C99 FP32 sonar outlier / floor-echo / multipath confidence filter."""
from __future__ import annotations

import ctypes
import math
from pathlib import Path
import shutil
import subprocess

import pytest

from firmware.core.hybrid_map import AdaptiveHybridMap, CELL_HAZARD, CELL_OCC, HybridMapConfig, SonarFilterFP32

ROOT = Path(__file__).resolve().parent.parent
SONAR_H = ROOT / "firmware" / "core" / "sonar_filter_fp32.h"


def test_sonar_filter_header_rodata_and_size():
    txt = SONAR_H.read_text(encoding="utf-8")
    assert "#define SONAR_FP32_PARAMS  97" in txt
    assert "#define SONAR_FP32_BYTES   388" in txt
    assert "static const float SONAR_FP32_W1" in txt
    assert "static const float SONAR_FP32_W2" in txt


def test_sonar_filter_physics_separation():
    # 1. Clean cruising wall echo (kinematically consistent: dr = -v*dt) -> high confidence
    p_wall = SonarFilterFP32.valid_prob(
        r_m=1.188, r_prev_m=1.200, r_prev2_m=1.212,
        v_fwd_mps=0.24, dt_s=0.05, pitch_rad=0.0, roll_rad=0.0, dpitch_rps=0.0, dyaw_rps=0.0,
    )
    assert p_wall > 0.90

    # 2. Hard-brake nose-dip floor echo (pitch = -0.025 rad, dpitch = -0.55 rps, sudden short range) -> rejected!
    p_floor = SonarFilterFP32.valid_prob(
        r_m=0.58, r_prev_m=1.42, r_prev2_m=1.44,
        v_fwd_mps=0.22, dt_s=0.05, pitch_rad=-0.025, roll_rad=0.0, dpitch_rps=-0.55, dyaw_rps=0.0,
    )
    assert p_floor < 0.35

    # 3. Oblique-wall specular multipath spike while driving straight -> rejected!
    p_mp = SonarFilterFP32.valid_prob(
        r_m=2.35, r_prev_m=1.12, r_prev2_m=1.13,
        v_fwd_mps=0.20, dt_s=0.05, pitch_rad=0.0, roll_rad=0.0, dpitch_rps=0.0, dyaw_rps=0.02,
    )
    assert p_mp < 0.35

    # 4. Real doorway step transition while sweeping/turning (dyaw = 1.0 rps, level pitch) -> KEPT!
    p_door = SonarFilterFP32.valid_prob(
        r_m=2.05, r_prev_m=0.95, r_prev2_m=0.96,
        v_fwd_mps=0.0, dt_s=0.05, pitch_rad=0.0, roll_rad=0.0, dpitch_rps=0.0, dyaw_rps=1.05,
    )
    assert p_door > 0.65


def test_hybrid_map_rejects_brake_floor_echo_and_keeps_hazard_immunity():
    hm = AdaptiveHybridMap(HybridMapConfig(mode="hybrid", enable_sonar_fp32=True))
    # Mark cliff hazard ahead
    hm.observe_hazard_edge(0.0, 0.0, 0.0)
    hx, hy = hm.world_to_coarse(0.08, 0.0)
    assert hm.get_coarse(hx, hy) == CELL_HAZARD

    # Two clean wall hits at 1.40 m, then a hard-brake nose-dip floor echo at 0.55 m
    hm.observe_sonar(0.0, 0.0, 0.0, 1.42, v_fwd=0.25, dt_s=0.05)
    hm.observe_sonar(0.012, 0.0, 0.0, 1.40, v_fwd=0.25, dt_s=0.05)
    hm.observe_sonar(0.024, 0.0, 0.0, 0.55, pitch_rad=-0.026, pitch_rate=-0.60, v_fwd=0.20, dt_s=0.05)
    assert hm.sonar_outliers_rejected >= 1
    # Phantom cell at 0.55 m must NOT be marked occupied!
    px, py = hm.world_to_coarse(0.024 + 0.07 + 0.55, 0.0)
    assert hm.get_coarse(px, py) != CELL_OCC
    # Hazard immunity untouched
    assert hm.get_coarse(hx, hy) == CELL_HAZARD


def test_sonar_filter_c99_strict_compile_parity_and_speed(tmp_path):
    if shutil.which("gcc") is None:
        pytest.skip("gcc not installed")
    src = tmp_path / "sonar_wrap.c"
    so = tmp_path / "libsonar_wrap.so"
    src.write_text(
        f'#include "{SONAR_H}"\n'
        '#include <time.h>\n'
        'float eval_prob(float r, float rp, float rp2, float vf, float dt, float p, float ro, float dp, float dy) {\n'
        '    return sonar_fp32_valid_prob(r, rp, rp2, vf, dt, p, ro, dp, dy);\n'
        '}\n'
        'double bench_ns(int iters) {\n'
        '    float sink = 0.0f;\n'
        '    struct timespec t0, t1;\n'
        '    clock_gettime(CLOCK_MONOTONIC, &t0);\n'
        '    for (int i = 0; i < iters; ++i) {\n'
        '        float r = 0.8f + (float)(i & 15) * 0.05f;\n'
        '        sink += sonar_fp32_valid_prob(r, 1.2f, 1.21f, 0.22f, 0.05f, -0.01f, 0.0f, -0.2f, 0.1f);\n'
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
    lib.eval_prob.argtypes = [ctypes.c_float] * 9
    lib.eval_prob.restype = ctypes.c_float
    lib.bench_ns.argtypes = [ctypes.c_int]
    lib.bench_ns.restype = ctypes.c_double

    cases = [
        (1.188, 1.200, 1.212, 0.24, 0.05, 0.0, 0.0, 0.0, 0.0),
        (0.58, 1.42, 1.44, 0.22, 0.05, -0.025, 0.0, -0.55, 0.0),
        (2.35, 1.12, 1.13, 0.20, 0.05, 0.0, 0.0, 0.0, 0.02),
        (2.05, 0.95, 0.96, 0.0, 0.05, 0.0, 0.0, 0.0, 1.05),
    ]
    for args in cases:
        pc = lib.eval_prob(*args)
        pp = SonarFilterFP32.valid_prob(*args)
        assert math.isfinite(pc) and 0.0 <= pc <= 1.0
        assert abs(pc - pp) < 1e-5

    ns = lib.bench_ns(20000)
    assert 0.0 < ns < 5000.0
