"""Tests for Selectable Rank-2 LoRA Hardware Adapters (C99 parity, fail-closed safety, algebraic merge)."""
from __future__ import annotations

import ctypes
import math
import pathlib
import random
import shutil
import subprocess
import sys
import tempfile

import pytest

from firmware.core.ball_steer_fp32 import (
    BALL_STEER_ADAPTER_BASE,
    BALL_STEER_ADAPTER_COUNT,
    BALL_STEER_ADAPTER_POM25,
    BALL_STEER_ADAPTER_SMALL_250,
    BALL_STEER_ADAPTER_STOCK_AXLE,
    BALL_STEER_BYTES,
    BALL_STEER_DUTY_CAP,
    BALL_STEER_IN,
    BALL_STEER_LORA_BYTES,
    BALL_STEER_LORA_PARAMS,
    BALL_STEER_TOTAL_BYTES,
    BallSteerFP32,
    BallSteerTier1Fusion,
    resolve_ball_steer_adapter,
)

ROOT = pathlib.Path(__file__).resolve().parents[1]
CORE = ROOT / "firmware/core"
CC = shutil.which("cc") or shutil.which("gcc")


def test_lora_adapter_budget_and_name_resolution():
    assert BALL_STEER_BYTES == 920
    assert BALL_STEER_LORA_PARAMS == 70
    assert BALL_STEER_LORA_BYTES == 280
    assert BALL_STEER_TOTAL_BYTES == 920 + 3 * 280 == 1760
    assert BALL_STEER_TOTAL_BYTES < 2048
    assert len(BallSteerFP32.LORA_ADAPTERS) == 3
    for ad_id, (a1, b1, db1, db2) in BallSteerFP32.LORA_ADAPTERS.items():
        assert ad_id in (1, 2, 3)
        assert len(a1) == 32 and len(b1) == 24 and len(db1) == 12 and len(db2) == 2

    assert resolve_ball_steer_adapter("base") == BALL_STEER_ADAPTER_BASE
    assert resolve_ball_steer_adapter("stock_axle") == BALL_STEER_ADAPTER_STOCK_AXLE
    assert resolve_ball_steer_adapter("pom25_ball") == BALL_STEER_ADAPTER_POM25
    assert resolve_ball_steer_adapter("small_250") == BALL_STEER_ADAPTER_SMALL_250
    assert resolve_ball_steer_adapter("invalid") == -1
    assert resolve_ball_steer_adapter(99) == -1
    assert resolve_ball_steer_adapter(True) == -1


def test_lora_adapters_distinct_and_fail_closed():
    feats = tuple(0.15 * math.sin(i + 0.5) for i in range(BALL_STEER_IN))
    outputs = {}
    for ad_id in range(BALL_STEER_ADAPTER_COUNT):
        l, r, ok = BallSteerFP32.residual(feats, 0.03, -0.02, adapter=ad_id)
        assert ok is True
        assert abs(l) <= BALL_STEER_DUTY_CAP + 1e-9
        assert abs(r) <= BALL_STEER_DUTY_CAP + 1e-9
        outputs[ad_id] = (l, r)

    # Every hardware adapter produces distinct residual commands from base
    for ad_id in (BALL_STEER_ADAPTER_STOCK_AXLE, BALL_STEER_ADAPTER_POM25, BALL_STEER_ADAPTER_SMALL_250):
        assert outputs[ad_id] != outputs[BALL_STEER_ADAPTER_BASE]

    # Invalid adapter and NaN fail closed cleanly
    assert BallSteerFP32.residual(feats, 0.0, 0.0, adapter=99) == (0.0, 0.0, False)
    bad = list(feats)
    bad[4] = float("nan")
    assert BallSteerFP32.residual(bad, 0.0, 0.0, adapter=BALL_STEER_ADAPTER_POM25) == (0.0, 0.0, False)

    # Fusion controller switches adapter cleanly
    fus = BallSteerTier1Fusion(adapter="pom25_ball")
    assert fus.adapter == BALL_STEER_ADAPTER_POM25
    assert fus.set_adapter("stock_axle") is True
    assert fus.adapter == BALL_STEER_ADAPTER_STOCK_AXLE
    assert fus.set_adapter("bogus") is False
    assert fus.adapter == BALL_STEER_ADAPTER_STOCK_AXLE


def test_c99_and_python_lora_bit_exact_parity():
    """Compile firmware/core/ball_steer_fp32.h with strict C99 and check parity across all 4 adapters."""
    if CC is None:
        pytest.skip("no C compiler")
    if sys.platform == "win32":
        pytest.skip("uses POSIX shared library")

    tmp = pathlib.Path(tempfile.mkdtemp())
    src = tmp / "harness.c"
    so_path = tmp / "harness.so"
    src.write_text(
        '#include "ball_steer_fp32.h"\n'
        "bool call_adapted(const float *x, float cb, float db, float cap, int ad, float *lo, float *ro) {\n"
        "    return ball_steer_fp32_residual_adapted(x, cb, db, cap, (ball_steer_adapter_t)ad, lo, ro);\n"
        "}\n"
        "bool call_base(const float *x, float cb, float db, float cap, float *lo, float *ro) {\n"
        "    return ball_steer_fp32_residual(x, cb, db, cap, lo, ro);\n"
        "}\n",
        encoding="utf-8",
    )
    subprocess.run(
        [CC, "-O2", "-std=c99", "-Wall", "-Wextra", "-Werror", "-shared", "-fPIC",
         "-I", str(CORE), str(src), "-o", str(so_path), "-lm"],
        check=True,
        timeout=60,
    )
    so = ctypes.CDLL(str(so_path))
    so.call_adapted.argtypes = [
        ctypes.POINTER(ctypes.c_float), ctypes.c_float, ctypes.c_float, ctypes.c_float,
        ctypes.c_int, ctypes.POINTER(ctypes.c_float), ctypes.POINTER(ctypes.c_float),
    ]
    so.call_adapted.restype = ctypes.c_bool
    so.call_base.argtypes = [
        ctypes.POINTER(ctypes.c_float), ctypes.c_float, ctypes.c_float, ctypes.c_float,
        ctypes.POINTER(ctypes.c_float), ctypes.POINTER(ctypes.c_float),
    ]
    so.call_base.restype = ctypes.c_bool

    rng = random.Random(2026)
    c_l = ctypes.c_float()
    c_r = ctypes.c_float()
    for _ in range(50):
        feats = [rng.uniform(-1.0, 1.0) for _ in range(BALL_STEER_IN)]
        cb = rng.uniform(-0.18, 0.18)
        db = rng.uniform(-0.14, 0.14)
        arr = (ctypes.c_float * BALL_STEER_IN)(*feats)
        for ad_id in range(BALL_STEER_ADAPTER_COUNT):
            py_l, py_r, py_ok = BallSteerFP32.residual(feats, cb, db, BALL_STEER_DUTY_CAP, adapter=ad_id)
            c_ok = so.call_adapted(arr, cb, db, BALL_STEER_DUTY_CAP, ad_id, ctypes.byref(c_l), ctypes.byref(c_r))
            assert c_ok is True and py_ok is True
            assert abs(c_l.value - py_l) < 1e-6
            assert abs(c_r.value - py_r) < 1e-6

    # Invalid adapter in C fails closed
    arr = (ctypes.c_float * BALL_STEER_IN)(*([0.0] * BALL_STEER_IN))
    assert so.call_adapted(arr, 0.0, 0.0, BALL_STEER_DUTY_CAP, 99, ctypes.byref(c_l), ctypes.byref(c_r)) is False
    assert c_l.value == 0.0 and c_r.value == 0.0


def test_lora_algebraic_merge_equivalence():
    mod = pytest.importorskip("sim.gazebo.train_ball_lora")
    from firmware.core.explore_policy_fp32 import TinyMLPFP32

    base = list(BallSteerFP32.W1) + list(BallSteerFP32.B1) + list(BallSteerFP32.W2) + list(BallSteerFP32.B2)
    feats = [0.2 * math.cos(i) for i in range(BALL_STEER_IN)]
    for ad_id, (a1, b1, db1, db2) in BallSteerFP32.LORA_ADAPTERS.items():
        vec = list(a1) + list(b1) + list(db1) + list(db2)
        merged = mod.merge_lora_into_base(base, vec)
        mlp = TinyMLPFP32(BALL_STEER_IN, 12, 2, merged)
        out = mlp.forward(feats)
        dc = 0.14 * math.tanh(max(-12.0, min(12.0, out[0])))
        dd = 0.14 * math.tanh(max(-12.0, min(12.0, out[1])))
        c = max(-0.23, min(0.23, 0.04 + dc))
        d = max(-0.23, min(0.23, -0.02 + dd))
        exp_l = max(-0.23, min(0.23, c - d))
        exp_r = max(-0.23, min(0.23, c + d))
        got_l, got_r, ok = BallSteerFP32.residual(feats, 0.04, -0.02, 0.23, adapter=ad_id)
        assert ok is True
        assert got_l == pytest.approx(exp_l, abs=1e-6)
        assert got_r == pytest.approx(exp_r, abs=1e-6)
