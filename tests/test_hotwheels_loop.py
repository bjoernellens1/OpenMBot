"""Tests for Workstream 3: Hot Wheels-Style 360-deg Tunnel Loop FP32 Policy.

CI-safe: every test that imports `mujoco` or `sim.*` calls `pytest.importorskip(...)`
inside the test body so installed-wheel CI sandboxes without `mujoco`/`sim/` pass cleanly.
"""
from __future__ import annotations

import importlib.util
import math
from pathlib import Path
import random
import re
import shutil
import subprocess
import sys

import pytest

ROOT = Path(__file__).resolve().parent.parent
LOOP_H = ROOT / "firmware/core/loop_fp32.h"
LOOP_PY = ROOT / "firmware/core/loop_fp32.py"


def _load_loop_py():
    spec = importlib.util.spec_from_file_location("loop_fp32_mod", LOOP_PY)
    assert spec is not None and spec.loader is not None
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


def test_loop_fp32_rodata_and_zero_dram_budget():
    text = LOOP_H.read_text(encoding="utf-8")
    m_bytes = re.search(r"#define\s+LOOP_FP32_BYTES\s+(\d+)", text)
    m_params = re.search(r"#define\s+LOOP_FP32_PARAMS\s+(\d+)", text)
    assert m_bytes and m_params
    n_bytes = int(m_bytes.group(1))
    n_params = int(m_params.group(1))
    assert n_params == 100
    assert n_bytes == 400
    assert n_bytes <= 512

    # Ensure every static array in loop_fp32.h is `static const float` (0 B static internal DRAM)
    for line in text.splitlines():
        s = line.strip()
        if s.startswith("static ") and "[" in s and not s.startswith("static inline"):
            assert s.startswith("static const float "), f"Non-const static array in loop_fp32.h: {s}"

    # Pure-Python mirror must contain zero numpy imports
    py_text = LOOP_PY.read_text(encoding="utf-8")
    assert "numpy" not in py_text


def test_loop_fp32_python_fail_closed_and_parity_symmetry():
    mod = _load_loop_py()
    Policy = mod.LoopPolicyFP32

    # Fail-closed on NaN, +Inf, -Inf across every single feature index 0..9
    base = [0.1, -0.2, 0.05, 0.15, 0.3, 0.5, 0.866, 0.4, -0.1, 0.25]
    for bad in (float("nan"), float("inf"), float("-inf")):
        for idx in range(mod.LOOP_FP32_IN):
            vec = list(base)
            vec[idx] = bad
            dl, dr = Policy.step(vec)
            assert dl == 0.0 and dr == 0.0

    # Left-right equivariant parity symmetry: negating odd features (0,1,2,3,8) swaps (dl, dr)
    rng = random.Random(12345)
    for _ in range(64):
        x = [rng.uniform(-1.5, 1.5) for _ in range(mod.LOOP_FP32_IN)]
        xm = list(x)
        for oi in (0, 1, 2, 3, 8):
            xm[oi] = -xm[oi]
        dl, dr = Policy.step(x)
        ml, mr = Policy.step(xm)
        assert abs(dl - mr) < 1e-5
        assert abs(dr - ml) < 1e-5
        assert -1.0 <= dl <= 1.0
        assert -1.0 <= dr <= 1.0


def test_loop_fp32_c99_strict_compile_parity_latency_and_fail_closed(tmp_path):
    gcc = shutil.which("gcc")
    if gcc is None:
        pytest.skip("gcc not installed on host")

    mod = _load_loop_py()
    Policy = mod.LoopPolicyFP32

    harness_c = tmp_path / "test_loop_harness.c"
    harness_bin = tmp_path / "test_loop_harness"
    harness_c.write_text(
        f"""
#define _POSIX_C_SOURCE 199309L
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <time.h>
#include "{LOOP_H.as_posix()}"

int main(void) {{
    /* 1. Fail-closed NaN / +Inf / -Inf check on every feature index */
    const float bads[3] = {{ NAN, INFINITY, -INFINITY }};
    for (int b = 0; b < 3; ++b) {{
        for (int idx = 0; idx < LOOP_FP32_IN; ++idx) {{
            float x[LOOP_FP32_IN] = {{ 0.1f, -0.2f, 0.05f, 0.15f, 0.3f, 0.5f, 0.866f, 0.4f, -0.1f, 0.25f }};
            x[idx] = bads[b];
            float dl = 1.0f, dr = 1.0f;
            loop_fp32_step(x, &dl, &dr);
            if (dl != 0.0f || dr != 0.0f) {{
                fprintf(stderr, "FAIL_CLOSED_ERR b=%d idx=%d dl=%f dr=%f\\n", b, idx, (double)dl, (double)dr);
                return 2;
            }}
        }}
    }}

    /* 2. Stream test vectors from stdin for exact C99 vs Python parity */
    float x[LOOP_FP32_IN];
    while (scanf("%f %f %f %f %f %f %f %f %f %f",
                 &x[0], &x[1], &x[2], &x[3], &x[4],
                 &x[5], &x[6], &x[7], &x[8], &x[9]) == LOOP_FP32_IN) {{
        float dl = 0.0f, dr = 0.0f;
        loop_fp32_step(x, &dl, &dr);
        printf("%.8f %.8f\\n", (double)dl, (double)dr);
    }}

    /* 3. Latency benchmark (100,000 steps) */
    const int N = 100000;
    float bx[LOOP_FP32_IN] = {{ 0.25f, -0.4f, 0.12f, -0.3f, 0.8f, 0.6f, 0.8f, 1.5f, 0.05f, 0.35f }};
    volatile float sink = 0.0f;
    struct timespec t0, t1;
    clock_gettime(CLOCK_MONOTONIC, &t0);
    for (int k = 0; k < N; ++k) {{
        bx[0] = (float)(k & 63) * 0.02f - 0.6f;
        float dl = 0.0f, dr = 0.0f;
        loop_fp32_step(bx, &dl, &dr);
        sink += dl + dr;
    }}
    clock_gettime(CLOCK_MONOTONIC, &t1);
    double ns = ((double)(t1.tv_sec - t0.tv_sec) * 1e9 + (double)(t1.tv_nsec - t0.tv_nsec)) / (double)N;
    fprintf(stderr, "LATENCY_NS=%.1f sink=%.2f\\n", ns, (double)sink);
    return 0;
}}
""",
        encoding="utf-8",
    )

    compile_cmd = [
        gcc, "-std=c99", "-O2",
        "-Wall", "-Wextra", "-Werror", "-Wshadow", "-Wconversion", "-Wdouble-promotion", "-Wvla",
        str(harness_c), "-o", str(harness_bin), "-lm",
    ]
    res_c = subprocess.run(compile_cmd, capture_output=True, text=True, check=False)
    assert res_c.returncode == 0, f"Strict C99 compile failed:\n{res_c.stderr}"

    rng = random.Random(2026)
    vecs = [[rng.uniform(-2.2, 2.2) for _ in range(mod.LOOP_FP32_IN)] for _ in range(256)]
    stdin_txt = "\n".join(" ".join(f"{v:.6f}" for v in row) for row in vecs) + "\n"
    res_r = subprocess.run([str(harness_bin)], input=stdin_txt, capture_output=True, text=True, check=True)

    lines = [ln.strip() for ln in res_r.stdout.splitlines() if ln.strip()]
    assert len(lines) == len(vecs)
    max_diff = 0.0
    for row, ln in zip(vecs, lines):
        cdl, cdr = (float(tok) for tok in ln.split())
        pdl, pdr = Policy.step(row)
        max_diff = max(max_diff, abs(cdl - pdl), abs(cdr - pdr))
    assert max_diff < 1e-5, f"C99 vs Python parity exceeded 1e-5: {max_diff}"

    m_lat = re.search(r"LATENCY_NS=([0-9.]+)", res_r.stderr)
    assert m_lat is not None
    lat_ns = float(m_lat.group(1))
    assert lat_ns < 5000.0, f"C99 latency too high: {lat_ns:.1f} ns >= 5000 ns"


def test_analytical_loop_physics_frontier():
    hw = pytest.importorskip("sim.mujoco.hotwheels_loop")
    for r in (0.28, 0.34, 0.38, 0.44):
        info = hw.analytical_loop_physics(r)
        assert info["min_clearance_mm"] > 0.0
        assert info["v_top_min_mps"] > info["v_free_stock_mps"]
        assert info["flat_floor_possible_stock"] is False
        assert info["min_speed_mult_apex"] > 1.2
        assert 40.0 < info["endo_angle_deg"] < 41.5
        assert 0.30 < info["stock_bearing_drag_ns_per_m"] < 0.40


def test_mujoco_regime_a_flat_floor_impossible_and_regime_b_l2_completes():
    pytest.importorskip("mujoco")
    hw = pytest.importorskip("sim.mujoco.hotwheels_loop")
    mod = _load_loop_py()
    import numpy as np

    # Regime A: stock 1.0x flat-floor loop must fail
    ep_flat = hw.LoopEpisodeSpec(
        episode_id="smoke_flat", split="smoke", seed=99,
        radius_m=0.34, h_drop_m=0.0, mu=0.80, mu_asym=0.0, wall_mu=0.25,
        y_off_m=0.0, yaw_deg=0.0, lag_s=0.10, dt=0.001, flat_floor_mode=True, speed_mult=1.0,
    )
    res_flat = hw.run_episode(ep_flat, "boost_open", None, max_time_s=6.0)
    assert res_flat["completed"] is False
    assert res_flat["inverted_apex"] is False

    # Regime B: exported L2_loop_fp32 weights must complete a full 360-deg upside-down loop cleanly upright!
    p = mod.LoopPolicyFP32
    params = np.array(list(p.WLIN) + list(p.W1) + list(p.B1) + list(p.W2) + list(p.B2), dtype=np.float32)
    _, held_out, _ = hw.make_episode_suite()
    res_ok = hw.run_episode(held_out[4], "L2_loop_fp32", params)
    assert res_ok["inverted_apex"] is True
    assert res_ok["completed"] is True
    assert res_ok["exit_upright"] is True
    assert res_ok["mean_apex_g_load"] > 0.05
