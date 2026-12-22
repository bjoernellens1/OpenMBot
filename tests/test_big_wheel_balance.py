"""Tests for 204 mm / 220 mm PETG+TPU Big-Wheel Inverted-Pendulum Balancing (`WHEELIE_MODE_BIG_WHEELS`)."""
from __future__ import annotations

import ctypes
import math
from pathlib import Path
import random
import shutil
import subprocess
import sys
import tempfile

import pytest

from firmware.core.wheelie_fp32 import (
    WHEELIE_ALL_BYTES,
    WHEELIE_BIG_BYTES,
    WHEELIE_BIG_PARAMS,
    WHEELIE_BIG_WHEEL_EQ_PITCH_RAD,
    WHEELIE_IN,
    WHEELIE_MODE_BALLASTED,
    WHEELIE_MODE_BIG_WHEELS,
    WHEELIE_MODE_STOCK,
    WheeliePolicyFP32,
    WheelieStateTracker,
)
from openmbot.model.big_wheel_physics import (
    BIG_WHEEL_SPECS,
    big_wheel_chassis_props,
    big_wheel_eq_pitch_rad,
    big_wheel_links,
    big_wheel_standup_margin,
)

ROOT = Path(__file__).resolve().parents[1]
CORE = ROOT / "firmware/core"
CC = shutil.which("cc") or shutil.which("gcc")


def test_big_wheel_cad_physics_and_standup_margin():
    ch = big_wheel_chassis_props()
    assert 0.44 < ch.mass_kg < 0.47
    eq_deg = math.degrees(big_wheel_eq_pitch_rad())
    assert 55.0 < eq_deg < 58.0
    assert abs(big_wheel_eq_pitch_rad() - WHEELIE_BIG_WHEEL_EQ_PITCH_RAD) < 1e-4

    for name, expected_od in (("big_204", 204.0), ("big_220", 220.0)):
        ws = BIG_WHEEL_SPECS[name]
        assert ws.diameter_mm == pytest.approx(expected_od)
        assert ws.track_m == pytest.approx(0.128)
        links = big_wheel_links(name)
        assert set(links.keys()) == {"base_link", "left_wheel", "right_wheel"}
        assert links["left_wheel"].mass_kg == pytest.approx(ws.wheel_mass_kg)
        # Stock 2 x 0.145 N*m motors have > 2.0x torque margin to stand up off TPU nose-skid
        assert big_wheel_standup_margin(name) > 2.0


def test_big_wheel_mode_budget_and_c99_parity():
    assert WHEELIE_BIG_PARAMS == 67
    assert WHEELIE_BIG_BYTES == 268
    assert WHEELIE_ALL_BYTES == 752
    assert WHEELIE_ALL_BYTES < 1024

    # Tracker with big-wheel equilibrium offset centers pitch_est cleanly around +56.3 deg
    tr = WheelieStateTracker(track_m=0.128, pitch_offset_rad=WHEELIE_BIG_WHEEL_EQ_PITCH_RAD)
    tr.pitch_est = WHEELIE_BIG_WHEEL_EQ_PITCH_RAD
    feats = tr.build_features(0.0, 0.0, 8.16, 0.0, 0.0, 0.0, 0.0, WHEELIE_BIG_WHEEL_EQ_PITCH_RAD)
    assert abs(feats[0]) < 1e-6 and abs(feats[9]) < 1e-6

    if CC is None or sys.platform == "win32":
        pytest.skip("requires POSIX C compiler")

    tmp = Path(tempfile.mkdtemp())
    src = tmp / "harness.c"
    so_path = tmp / "harness.so"
    src.write_text(
        '#include "wheelie_fp32.h"\n'
        "void call_step(int mode, const float *x, float *uv, float *uw) {\n"
        "    wheelie_fp32_step(mode, x, uv, uw);\n"
        "}\n"
        "void call_duties(int mode, const float *x, float *ul, float *ur) {\n"
        "    wheelie_fp32_wheel_duties(mode, x, ul, ur);\n"
        "}\n",
        encoding="utf-8",
    )
    subprocess.run(
        [CC, "-O2", "-std=c99", "-Wall", "-Wextra", "-Werror", "-Wshadow", "-Wconversion",
         "-Wdouble-promotion", "-Wvla", "-shared", "-fPIC", "-I", str(CORE), str(src), "-o", str(so_path), "-lm"],
        check=True,
        timeout=60,
    )
    so = ctypes.CDLL(str(so_path))
    for fn in (so.call_step, so.call_duties):
        fn.argtypes = [ctypes.c_int, ctypes.POINTER(ctypes.c_float), ctypes.POINTER(ctypes.c_float), ctypes.POINTER(ctypes.c_float)]

    rng = random.Random(2026)
    c0, c1 = ctypes.c_float(), ctypes.c_float()
    for _ in range(60):
        x = [rng.uniform(-1.0, 1.0) for _ in range(WHEELIE_IN)]
        arr = (ctypes.c_float * WHEELIE_IN)(*x)
        for mode in (WHEELIE_MODE_STOCK, WHEELIE_MODE_BALLASTED, WHEELIE_MODE_BIG_WHEELS):
            py_uv, py_uw = WheeliePolicyFP32.step(mode, x)
            so.call_step(mode, arr, ctypes.byref(c0), ctypes.byref(c1))
            assert abs(c0.value - py_uv) < 1e-6
            assert abs(c1.value - py_uw) < 1e-6
            py_ul, py_ur = WheeliePolicyFP32.wheel_duties(mode, x)
            so.call_duties(mode, arr, ctypes.byref(c0), ctypes.byref(c1))
            assert abs(c0.value - py_ul) < 1e-6
            assert abs(c1.value - py_ur) < 1e-6


def test_big_wheel_mujoco_and_gazebo_sdf_smoke():
    pytest.importorskip("mujoco")
    mod = pytest.importorskip("sim.gazebo.train_big_wheel_balance")
    p67 = (
        list(WheeliePolicyFP32.BIG_W1)
        + list(WheeliePolicyFP32.BIG_B1)
        + list(WheeliePolicyFP32.BIG_W2)
        + list(WheeliePolicyFP32.BIG_B2)
    )
    for wp in ("big_204", "big_220"):
        res = mod.run_big_wheel_episode(mod.BigWheelEpisode(f"sm_{wp}", "smoke", wp, "bw_hold_push", duration_s=3.0), p67)
        assert res["surv_pct"] == pytest.approx(100.0)
        assert res["upright_pct"] >= 85.0
        sdf = Path(tempfile.mkdtemp()) / f"{wp}.sdf"
        tree = mod.build_big_wheel_gazebo_sdf(sdf, wheel_profile=wp)
        assert tree.getroot().find(".//collision[@name='tpu_nose_skid']") is not None
        assert tree.getroot().find(".//link[@name='caster_link']") is None
