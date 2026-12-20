"""Tests for Tier 1 #4: distilled lag-aware FP32 tracking & braking residual controller."""
from __future__ import annotations

import ctypes
import math
from pathlib import Path
import shutil
import subprocess

import pytest

from openmbot.nav.control import ControlLimits, LagAwareTrackFP32, WaypointController

ROOT = Path(__file__).resolve().parent.parent
TRACK_H = ROOT / "firmware" / "core" / "track_fp32.h"


def test_track_fp32_header_rodata_and_size():
    txt = TRACK_H.read_text(encoding="utf-8")
    assert "#define TRACK_FP32_PARAMS 106" in txt
    assert "#define TRACK_FP32_BYTES  424" in txt
    assert "static const float TRACK_FP32_W1" in txt
    assert "static const float TRACK_FP32_W2" in txt


def test_track_fp32_bounds_and_deterministic_braking_guard():
    lim = ControlLimits(v_max=0.34, w_max=1.65, stop_margin=0.10, command_latency_s=0.20)
    ctl = WaypointController(lim, use_fp32_residual=True)
    path = [(0.0, 0.0), (0.6, 0.2), (1.2, 0.0)]
    v, w, done = ctl.command(0.05, (0.0, 0.0, 0.0), path, front_range=1.5, measured_twist=(0.0, 0.0))
    assert not done
    assert 0.0 <= v <= lim.v_max
    assert -lim.w_max <= w <= lim.w_max

    # Non-bypassable deterministic sonar stop-margin guard still clamps v to 0 at wall
    ctl.reset()
    v_stop, _, _ = ctl.command(0.05, (0.0, 0.0, 0.0), path, front_range=0.08, measured_twist=(0.25, 0.0))
    assert v_stop == 0.0


def test_track_fp32_c99_compile_parity_and_speed(tmp_path):
    if shutil.which("gcc") is None:
        pytest.skip("gcc not installed")
    src = tmp_path / "track_wrap.c"
    so = tmp_path / "libtrack_wrap.so"
    src.write_text(
        f'#include "{TRACK_H}"\n'
        '#include <time.h>\n'
        'void run_res(const float x[10], float vb, float wb, float vm, float wm, float *vo, float *wo) {\n'
        '    track_fp32_residual(x, vb, wb, vm, wm, vo, wo);\n'
        '}\n'
        'double bench_ns(int iters) {\n'
        '    float x[10] = {0.5f, 0.2f, 0.98f, -0.3f, 0.12f, 0.7f, 0.1f, 0.15f, -0.05f, 0.8f};\n'
        '    float vo = 0.0f, wo = 0.0f, sink = 0.0f;\n'
        '    struct timespec t0, t1;\n'
        '    clock_gettime(CLOCK_MONOTONIC, &t0);\n'
        '    for (int i = 0; i < iters; ++i) {\n'
        '        x[4] = (float)(i & 15) * 0.05f - 0.4f;\n'
        '        track_fp32_residual(x, 0.25f, 0.30f, 0.34f, 1.65f, &vo, &wo);\n'
        '        sink += vo + wo;\n'
        '    }\n'
        '    clock_gettime(CLOCK_MONOTONIC, &t1);\n'
        '    if (sink > 1e30f) return -1.0;\n'
        '    return ((double)(t1.tv_sec - t0.tv_sec) * 1e9 + (double)(t1.tv_nsec - t0.tv_nsec)) / (double)iters;\n'
        '}\n',
        encoding="utf-8",
    )
    subprocess.run(
        ["gcc", "-O2", "-shared", "-fPIC", "-Wall", "-Wextra", "-Werror", str(src), "-o", str(so), "-lm"],
        check=True,
    )
    lib = ctypes.CDLL(str(so))
    lib.run_res.argtypes = [
        ctypes.POINTER(ctypes.c_float),
        ctypes.c_float, ctypes.c_float, ctypes.c_float, ctypes.c_float,
        ctypes.POINTER(ctypes.c_float), ctypes.POINTER(ctypes.c_float),
    ]
    lib.bench_ns.argtypes = [ctypes.c_int]
    lib.bench_ns.restype = ctypes.c_double

    cases = [
        ([0.8, 0.15, 0.988, -0.25, 0.10, 0.65, 0.12, 0.18, -0.06, 0.95], 0.28, 0.30),
        ([0.2, -0.45, 0.893, -0.60, -0.22, 0.50, -0.40, -0.10, 0.25, 0.35], 0.18, -0.90),
        ([0.05, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.25], 0.05, 0.0),
    ]
    for feats, vb, wb in cases:
        arr = (ctypes.c_float * 10)(*feats)
        vo, wo = ctypes.c_float(), ctypes.c_float()
        lib.run_res(arr, vb, wb, 0.34, 1.65, ctypes.byref(vo), ctypes.byref(wo))
        pv, pw = LagAwareTrackFP32.residual(feats, vb, wb, 0.34, 1.65)
        assert math.isfinite(vo.value) and math.isfinite(wo.value)
        assert abs(vo.value - pv) < 1e-5
        assert abs(wo.value - pw) < 1e-5

    ns = lib.bench_ns(20000)
    assert 0.0 < ns < 5000.0
