"""CI-safe tests for Ball Terrain Acrobatics FP32 policy (BA1_acro_fp32) and 3D MuJoCo arenas.

Strict CI-safety: NO top-level `mujoco` or `sim.mujoco` imports; MuJoCo smoke test is
gated inside the test function with `pytest.importorskip("mujoco")`.
"""
from __future__ import annotations

import ctypes
import math
from pathlib import Path
import re
import shutil
import subprocess

import pytest

from firmware.core.ball_acro_fp32 import (
    BALL_ACRO_BYTES,
    BALL_ACRO_DUTY_CAP,
    BALL_ACRO_HID,
    BALL_ACRO_IN,
    BALL_ACRO_OUT,
    BALL_ACRO_PARAMS,
    BallAcroFP32,
)

ROOT = Path(__file__).resolve().parent.parent
ACRO_H = ROOT / "firmware" / "core" / "ball_acro_fp32.h"


def test_ball_acro_fp32_header_rodata_and_zero_dram():
    txt = ACRO_H.read_text(encoding="utf-8")
    m_in = re.search(r"#define\s+BALL_ACRO_FP32_IN\s+(\d+)", txt)
    m_hid = re.search(r"#define\s+BALL_ACRO_FP32_HID\s+(\d+)", txt)
    m_out = re.search(r"#define\s+BALL_ACRO_FP32_OUT\s+(\d+)", txt)
    m_p = re.search(r"#define\s+BALL_ACRO_FP32_PARAMS\s+(\d+)", txt)
    m_b = re.search(r"#define\s+BALL_ACRO_FP32_BYTES\s+(\d+)", txt)
    assert all(m is not None for m in (m_in, m_hid, m_out, m_p, m_b))
    assert int(m_in.group(1)) == BALL_ACRO_IN == 18
    assert int(m_hid.group(1)) == BALL_ACRO_HID == 12
    assert int(m_out.group(1)) == BALL_ACRO_OUT == 2
    params = int(m_p.group(1))
    nbytes = int(m_b.group(1))
    assert params == BALL_ACRO_PARAMS == 290
    assert nbytes == BALL_ACRO_BYTES == params * 4
    assert nbytes <= 1536, f".rodata budget exceeded: {nbytes} B > 1536 B"

    for sym in (
        "static const float BALL_ACRO_FP32_WLIN",
        "static const float BALL_ACRO_FP32_W1",
        "static const float BALL_ACRO_FP32_B1",
        "static const float BALL_ACRO_FP32_W2",
        "static const float BALL_ACRO_FP32_B2",
    ):
        assert sym in txt

    # Zero mutable static internal DRAM arrays in header
    mutable_statics = re.findall(r"^\s*static\s+(?!const\b|inline\b)", txt, re.M)
    assert not mutable_statics, f"Unexpected mutable static DRAM symbols: {mutable_statics}"


def test_ball_acro_fp32_bounds_and_python_sanity():
    cap = BALL_ACRO_DUTY_CAP
    cases = [
        (0.0,) * BALL_ACRO_IN,
        (1.0,) * BALL_ACRO_IN,
        (-1.0,) * BALL_ACRO_IN,
        (10.0,) * BALL_ACRO_IN,
        (-10.0,) * BALL_ACRO_IN,
        (0.25, -0.35, 0.15, -0.20, 0.10, 0.40, -0.15, 0.22, 0.45, -0.10,
         0.55, 0.40, -0.12, 0.0, 0.35, 0.25, -0.15, 0.11),
        (-0.18, 0.28, -0.22, 0.31, 0.65, -0.50, 0.10, -0.30, 0.05, 0.40,
         0.0, 0.0, 0.0, 0.80, 0.10, -0.12, 0.42, -0.01),
    ]
    for feats in cases:
        common, diff = BallAcroFP32.infer(feats)
        dl, dr = BallAcroFP32.wheel_duties(feats)
        assert all(math.isfinite(v) for v in (common, diff, dl, dr))
        assert -cap <= common <= cap
        assert -cap <= diff <= cap
        assert -cap <= dl <= cap
        assert -cap <= dr <= cap


def test_ball_acro_fp32_c99_strict_compile_parity_and_speed(tmp_path):
    if shutil.which("gcc") is None:
        pytest.skip("gcc not installed")
    src = tmp_path / "ball_acro_wrap.c"
    so = tmp_path / "libball_acro_wrap.so"
    src.write_text(
        f'#include "{ACRO_H}"\n'
        '#include <time.h>\n'
        'void run_infer(const float x[18], float *c, float *d, float *dl, float *dr) {\n'
        '    ball_acro_fp32_infer(x, c, d);\n'
        '    ball_acro_fp32_wheel_duties(x, dl, dr);\n'
        '}\n'
        'double bench_ns(int iters) {\n'
        '    float x[18] = {\n'
        '        0.12f, -0.24f, 0.08f, -0.15f, 0.05f, 0.30f,\n'
        '        -0.10f, 0.18f, 0.42f, -0.06f, 0.48f, 0.35f,\n'
        '        -0.09f, 0.00f, 0.28f, 0.22f, -0.11f, 0.05f\n'
        '    };\n'
        '    float dl = 0.0f, dr = 0.0f, sink = 0.0f;\n'
        '    struct timespec t0, t1;\n'
        '    clock_gettime(CLOCK_MONOTONIC, &t0);\n'
        '    for (int i = 0; i < iters; ++i) {\n'
        '        x[1] = -0.30f + (float)(i & 15) * 0.04f;\n'
        '        ball_acro_fp32_wheel_duties(x, &dl, &dr);\n'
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
    lib.run_infer.argtypes = [
        ctypes.POINTER(ctypes.c_float),
        ctypes.POINTER(ctypes.c_float),
        ctypes.POINTER(ctypes.c_float),
        ctypes.POINTER(ctypes.c_float),
        ctypes.POINTER(ctypes.c_float),
    ]
    lib.bench_ns.argtypes = [ctypes.c_int]
    lib.bench_ns.restype = ctypes.c_double

    cases = [
        (0.0,) * 18,
        (0.15, -0.22, 0.10, -0.14, 0.06, 0.25, -0.12, 0.19, 0.38, -0.05,
         0.45, 0.30, -0.08, 0.00, 0.22, 0.18, -0.10, 0.06),
        (-0.25, 0.30, -0.35, 0.40, -0.20, 0.80, 0.25, -0.30, 0.60, 0.15,
         -0.50, -0.20, 0.35, 0.00, 0.70, -0.35, 0.25, -0.15),
        (0.08, 0.05, 0.12, -0.05, 0.75, 0.02, 0.01, -0.04, 0.02, 0.55,
         0.00, 0.00, 0.00, 0.80, 0.05, 0.04, 0.35, 0.00),
        (0.60, -0.55, 0.50, -0.45, -0.40, -0.75, -0.45, 0.50, -0.30, -0.40,
         0.85, 0.70, -0.60, -0.80, 0.90, 0.65, -0.55, -0.18),
    ]
    for feats in cases:
        arr = (ctypes.c_float * 18)(*feats)
        c, d, dl, dr = ctypes.c_float(), ctypes.c_float(), ctypes.c_float(), ctypes.c_float()
        lib.run_infer(arr, ctypes.byref(c), ctypes.byref(d), ctypes.byref(dl), ctypes.byref(dr))
        pc, pd = BallAcroFP32.infer(feats)
        pdl, pdr = BallAcroFP32.wheel_duties(feats)
        assert abs(c.value - pc) < 1e-5
        assert abs(d.value - pd) < 1e-5
        assert abs(dl.value - pdl) < 1e-5
        assert abs(dr.value - pdr) < 1e-5

    ns = lib.bench_ns(20000)
    assert 0.0 < ns < 5000.0, f"Inference latency {ns:.1f} ns exceeded 5000 ns budget"


def test_ball_acrobatics_mujoco_smoke_tilted_plane_bar_and_stairs():
    pytest.importorskip("mujoco")
    import numpy as np

    from sim.mujoco.ball_acrobatics import (
        AcroEpisode,
        BallAcroMLP,
        run_acrobatics_episode,
    )

    vec = np.concatenate([
        np.asarray(BallAcroFP32.W_LIN, dtype=np.float64),
        np.asarray(BallAcroFP32.W1, dtype=np.float64),
        np.asarray(BallAcroFP32.B1, dtype=np.float64),
        np.asarray(BallAcroFP32.W2, dtype=np.float64),
        np.asarray(BallAcroFP32.B2, dtype=np.float64),
    ])
    pol = BallAcroMLP(vec)

    # 1. Tilted plane (3 deg ramp climb) smoke + frame_callback hook verification
    frames = []
    ep_ramp = AcroEpisode("smoke_ramp_3deg", "smoke", "ramp_climb", 3.0, lag_s=0.13, duration_s=2.5, seed=8101)
    r_ramp = run_acrobatics_episode(
        ep_ramp, pol, frame_callback=lambda m, d, st, t, info: frames.append(t) if st % 100 == 0 else None,
    )
    assert r_ramp["hold_s"] >= 2.0
    assert r_ramp["end_x_m"] > 0.20
    assert len(frames) >= 10

    # 2. Physical obstacle bar (10 mm) smoke
    ep_bar = AcroEpisode("smoke_bar_10mm", "smoke", "obstacle_bar", 10.0, lag_s=0.13, duration_s=3.5, seed=8102)
    r_bar = run_acrobatics_episode(ep_bar, pol)
    assert r_bar["hold_s"] >= 2.0
    assert r_bar["max_x_m"] > 0.35

    # 3. Normal residential staircase (170 mm x 280 mm) smoke on 480 mm gym ball
    ep_stair = AcroEpisode(
        "smoke_stairs_down_480", "smoke", "staircase_down", 4.0, ball_mm=480, lag_s=0.14, duration_s=2.0, seed=8103,
    )
    r_stair = run_acrobatics_episode(ep_stair, pol)
    assert math.isfinite(r_stair["score"])
    assert r_stair["hold_s"] >= 1.5
