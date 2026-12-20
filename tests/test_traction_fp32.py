"""Tests for Tier 1 #7: distilled C99 FP32 anti-slip / traction-control policy (IMU + encoders + mic HF)."""
from __future__ import annotations

import ctypes
import math
from pathlib import Path
import re
import shutil
import subprocess

import pytest

from firmware.core.traction_fp32 import (
    TRACTION_BYTES,
    TRACTION_MIN_SV,
    TRACTION_MIN_SW,
    TRACTION_PARAMS,
    TractionControlFP32,
    TractionStateTracker,
)
from openmbot.nav.control import ControlLimits, WaypointController

ROOT = Path(__file__).resolve().parent.parent
TRACTION_H = ROOT / "firmware" / "core" / "traction_fp32.h"


def test_traction_fp32_header_rodata_size_and_zero_dram():
    txt = TRACTION_H.read_text(encoding="utf-8")
    m_p = re.search(r"#define\s+TRACTION_FP32_PARAMS\s+(\d+)", txt)
    m_b = re.search(r"#define\s+TRACTION_FP32_BYTES\s+(\d+)", txt)
    assert m_p is not None and m_b is not None
    params = int(m_p.group(1))
    nbytes = int(m_b.group(1))
    assert params == TRACTION_PARAMS == 80
    assert nbytes == TRACTION_BYTES == params * 4
    assert nbytes <= 480
    assert "static const float TRACTION_FP32_W1" in txt
    assert "static const float TRACTION_FP32_B1" in txt
    assert "static const float TRACTION_FP32_W2" in txt
    assert "static const float TRACTION_FP32_B2" in txt
    # Zero mutable static internal DRAM arrays in header
    mutable_statics = re.findall(r"^\s*static\s+(?!const\b|inline\b)", txt, re.M)
    assert not mutable_statics


def test_traction_fp32_non_bypassable_bounds_and_waypoint_hook():
    extreme_inputs = [
        (0.0,) * 10,
        (1.0,) * 10,
        (-1.0,) * 10,
        (10.0, 10.0, 10.0, 10.0, 10.0, 10.0, 10.0, 10.0, 10.0, 1.0),
        (-10.0, -10.0, -10.0, -10.0, -10.0, -10.0, 0.0, 0.0, 0.0, 0.18),
        (0.95, 0.65, 0.65, 0.60, 0.35, 0.30, 0.25, 0.85, 0.82, 0.85),
    ]
    for feats in extreme_inputs:
        sv, sw = TractionControlFP32.scales(feats)
        assert math.isfinite(sv) and math.isfinite(sw)
        assert TRACTION_MIN_SV <= sv <= 1.0
        assert TRACTION_MIN_SW <= sw <= 1.0
        for vr, wr in ((0.40, 1.20), (-0.30, -1.50), (0.0, 0.0)):
            vo, wo = TractionControlFP32.modulate(feats, vr, wr)
            assert abs(vo) <= abs(vr) + 1e-12
            assert abs(wo) <= abs(wr) + 1e-12
            assert vo * vr >= -1e-12
            assert wo * wr >= -1e-12

    # Optional WaypointController hook preserves deterministic braking guard and never amplifies
    lim = ControlLimits(v_max=0.34, w_max=1.65, stop_margin=0.10, command_latency_s=0.20)
    ctl_base = WaypointController(lim)
    ctl_tcs = WaypointController(lim, traction_fp32=TractionControlFP32)
    path = [(0.0, 0.0), (1.0, 0.15)]
    slip_feats = (0.95, 0.65, 0.65, 0.60, 0.35, 0.30, 0.25, 0.85, 0.82, 0.85)
    vb, wb, _ = ctl_base.command(0.05, (0.0, 0.0, 0.0), path, front_range=1.5)
    vt, wt, _ = ctl_tcs.command(0.05, (0.0, 0.0, 0.0), path, front_range=1.5, traction_feats=slip_feats)
    assert 0.0 <= vt <= vb + 1e-9
    assert abs(wt) <= abs(wb) + 1e-9

    # Non-bypassable sonar stop-margin guard still forces v == 0 at obstacle
    ctl_tcs.reset()
    v_stop, _, _ = ctl_tcs.command(0.05, (0.0, 0.0, 0.0), path, front_range=0.08, traction_feats=(0.9, 0.5, 0, 0, 0, 0, 0, 0.1, 0.1, 1.0))
    assert v_stop == 0.0


def test_traction_fp32_physical_response_sanity():
    # 1. Clean high-grip acceleration -> keeps scale_v > 0.85 (no lazy crawling!)
    clean_accel = (0.90, 0.60, 0.02, 0.01, 0.0, 0.0, 0.05, 0.12, 0.15, 0.95)
    sv_clean, sw_clean = TractionControlFP32.scales(clean_accel)
    assert sv_clean > 0.85
    assert sw_clean > 0.85

    # 2. Severe wheel slip + accel mismatch + IMU HF vib + mic HF chatter -> drops scale_v < 0.55
    severe_slip = (0.95, 0.65, 0.65, 0.60, 0.35, 0.30, 0.25, 0.85, 0.82, 0.85)
    sv_slip, _ = TractionControlFP32.scales(severe_slip)
    assert sv_slip < 0.55

    # 3. Pure loud ambient mic high-freq noise with zero mechanical slip -> NO false throttle cut!
    pure_ambient_mic = (0.85, 0.10, 0.0, 0.0, 0.0, 0.0, 0.05, 0.10, 0.92, 0.95)
    sv_amb, _ = TractionControlFP32.scales(pure_ambient_mic)
    assert sv_amb > 0.85

    # 4. Stateful causal tracker sanity: physically consistent clean accel ramp vs sudden slick spin-out
    tr = TractionStateTracker()
    v_phys = 0.0
    for _ in range(10):
        v_phys += 1.5 * 0.02  # 1.5 m/s^2 clean high-grip ramp matching a_imu_x
        vo_ok, _, sv_ok, _, _ = tr.step(
            v_req=0.36, w_req=0.0, v_l=v_phys, v_r=v_phys,
            a_imu_x=1.5, a_imu_y=0.02, gyro_z=0.0, imu_hf_vib=0.04, mic_hf_ratio=0.14, dt=0.02,
        )
    assert sv_ok > 0.85 and vo_ok <= 0.36
    # Sudden split-mu wheelspin: left wheel spins ahead while chassis stops accelerating + HF vib & mic chatter spike
    vo_sl, _, sv_sl, _, _ = tr.step(
        v_req=0.42, w_req=0.0, v_l=v_phys + 0.16, v_r=v_phys,
        a_imu_x=0.1, a_imu_y=0.8, gyro_z=-0.5, imu_hf_vib=0.30, mic_hf_ratio=0.85, dt=0.02,
    )
    assert sv_sl < 0.55 and vo_sl < 0.42 * 0.55


def test_traction_fp32_c99_strict_compile_parity_and_speed(tmp_path):
    if shutil.which("gcc") is None:
        pytest.skip("gcc not installed")
    src = tmp_path / "traction_wrap.c"
    so = tmp_path / "libtraction_wrap.so"
    src.write_text(
        f'#include "{TRACTION_H}"\n'
        '#include <time.h>\n'
        'void run_mod(const float x[10], float vr, float wr, float *sv, float *sw, float *vo, float *wo) {\n'
        '    traction_fp32_scales(x, sv, sw);\n'
        '    traction_fp32_modulate(x, vr, wr, vo, wo);\n'
        '}\n'
        'double bench_ns(int iters) {\n'
        '    float x[10] = {0.9f, 0.5f, 0.35f, 0.30f, 0.20f, 0.18f, 0.15f, 0.60f, 0.72f, 0.85f};\n'
        '    float vo = 0.0f, wo = 0.0f, sink = 0.0f;\n'
        '    struct timespec t0, t1;\n'
        '    clock_gettime(CLOCK_MONOTONIC, &t0);\n'
        '    for (int i = 0; i < iters; ++i) {\n'
        '        x[3] = (float)(i & 15) * 0.06f;\n'
        '        traction_fp32_modulate(x, 0.40f, 0.60f, &vo, &wo);\n'
        '        sink += vo + wo;\n'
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
    lib.run_mod.argtypes = [
        ctypes.POINTER(ctypes.c_float),
        ctypes.c_float, ctypes.c_float,
        ctypes.POINTER(ctypes.c_float), ctypes.POINTER(ctypes.c_float),
        ctypes.POINTER(ctypes.c_float), ctypes.POINTER(ctypes.c_float),
    ]
    lib.bench_ns.argtypes = [ctypes.c_int]
    lib.bench_ns.restype = ctypes.c_double

    cases = [
        ((0.90, 0.60, 0.02, 0.01, 0.00, 0.00, 0.05, 0.12, 0.15, 0.95), 0.40, 0.20),
        ((0.95, 0.65, 0.65, 0.60, 0.35, 0.30, 0.25, 0.85, 0.82, 0.85), 0.42, -1.10),
        ((0.85, 0.10, 0.00, 0.00, 0.00, 0.00, 0.05, 0.10, 0.92, 0.95), 0.38, 0.00),
        ((0.95, 0.50, 0.45, 0.40, 0.55, 0.55, 0.20, 0.75, 0.78, 0.90), 0.44, 0.80),
        ((-0.50, -0.30, -0.25, -0.20, -0.40, 0.10, 0.15, 0.45, 0.55, 0.60), -0.25, -0.75),
    ]
    for feats, vr, wr in cases:
        arr = (ctypes.c_float * 10)(*feats)
        sv, sw, vo, wo = ctypes.c_float(), ctypes.c_float(), ctypes.c_float(), ctypes.c_float()
        lib.run_mod(arr, vr, wr, ctypes.byref(sv), ctypes.byref(sw), ctypes.byref(vo), ctypes.byref(wo))
        psv, psw = TractionControlFP32.scales(feats)
        pvo, pwo = TractionControlFP32.modulate(feats, vr, wr)
        assert math.isfinite(sv.value) and math.isfinite(sw.value)
        assert abs(sv.value - psv) < 1e-5
        assert abs(sw.value - psw) < 1e-5
        assert abs(vo.value - pvo) < 1e-5
        assert abs(wo.value - pwo) < 1e-5

    ns = lib.bench_ns(20000)
    assert 0.0 < ns < 5000.0
