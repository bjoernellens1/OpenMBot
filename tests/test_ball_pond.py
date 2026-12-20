"""Tests for Workstream G: Amphibious Pond Crossing hydrodynamics and distilled FP32 policy.

CI-safe: NO top-level ``mujoco`` or ``sim.mujoco`` imports. MuJoCo smoke tests are gated
via ``pytest.importorskip("mujoco")`` inside the test body.
"""
from __future__ import annotations

import ctypes
import math
from pathlib import Path
import random
import re
import shutil
import subprocess

import pytest

from firmware.core.ball_pond_fp32 import (
    BALL_POND_BYTES,
    BALL_POND_DUTY_CAP,
    BALL_POND_HID,
    BALL_POND_IN,
    BALL_POND_OUT,
    BALL_POND_PARAMS,
    BallPondFP32,
)

ROOT = Path(__file__).resolve().parent.parent
POND_H = ROOT / "firmware" / "core" / "ball_pond_fp32.h"


def test_archimedes_spherical_cap_buoyancy_and_heave():
    """Verify exact Archimedes spherical-cap volume, equilibrium draft, and heave frequency."""
    pond = pytest.importorskip("sim.mujoco.ball_pond_amphibious")
    BALL_MASS_NOMINAL_KG = pond.BALL_MASS_NOMINAL_KG
    BALL_RADIUS_NOMINAL_M = pond.BALL_RADIUS_NOMINAL_M
    GRAVITY_M_S2 = pond.GRAVITY_M_S2
    ROBOT_MASS_KG = pond.ROBOT_MASS_KG
    WATER_DENSITY_KG_M3 = pond.WATER_DENSITY_KG_M3
    HydroParams = pond.HydroParams
    ball_hydrodynamics = pond.ball_hydrodynamics
    chassis_hydrodynamics = pond.chassis_hydrodynamics
    equilibrium_draft = pond.equilibrium_draft
    heave_natural_frequency_hz = pond.heave_natural_frequency_hz
    spherical_cap_areas = pond.spherical_cap_areas
    spherical_cap_volume = pond.spherical_cap_volume

    R = BALL_RADIUS_NOMINAL_M
    # Boundary conditions: above water -> 0, hemisphere -> 2/3 pi R^3, full sphere -> 4/3 pi R^3
    assert spherical_cap_volume(0.0, R) == 0.0
    assert spherical_cap_volume(-0.05, R) == 0.0
    assert math.isclose(spherical_cap_volume(R, R), (2.0 / 3.0) * math.pi * R**3, rel_tol=1e-12)
    assert math.isclose(spherical_cap_volume(2.0 * R, R), (4.0 / 3.0) * math.pi * R**3, rel_tol=1e-12)
    assert math.isclose(spherical_cap_volume(3.0 * R, R), (4.0 / 3.0) * math.pi * R**3, rel_tol=1e-12)

    # Surface/waterplane/frontal areas at key submersion depths
    assert spherical_cap_areas(0.0, R) == (0.0, 0.0, 0.0)
    a_wet_hemi, a_wp_hemi, a_front_hemi = spherical_cap_areas(R, R)
    assert math.isclose(a_wet_hemi, 2.0 * math.pi * R**2, rel_tol=1e-12)
    assert math.isclose(a_wp_hemi, math.pi * R**2, rel_tol=1e-12)
    assert math.isclose(a_front_hemi, 0.5 * math.pi * R**2, rel_tol=1e-12)

    # Exact Archimedes equilibrium draft: rho_w * g * V_sub(h_eq) == m * g
    h_unloaded = equilibrium_draft(BALL_MASS_NOMINAL_KG, R)
    h_loaded = equilibrium_draft(BALL_MASS_NOMINAL_KG + ROBOT_MASS_KG, R)
    assert 0.035 < h_unloaded < 0.045
    assert 0.045 < h_loaded < 0.055
    assert h_loaded > h_unloaded
    assert math.isclose(
        WATER_DENSITY_KG_M3 * spherical_cap_volume(h_unloaded, R),
        BALL_MASS_NOMINAL_KG,
        rel_tol=1e-9,
    )
    assert math.isclose(
        WATER_DENSITY_KG_M3 * spherical_cap_volume(h_loaded, R),
        BALL_MASS_NOMINAL_KG + ROBOT_MASS_KG,
        rel_tol=1e-9,
    )

    # Floating heave natural frequency lies in realistic 2.5-3.2 Hz band
    f_unloaded = heave_natural_frequency_hz(BALL_MASS_NOMINAL_KG, R)
    f_loaded = heave_natural_frequency_hz(BALL_MASS_NOMINAL_KG + ROBOT_MASS_KG, R)
    assert 2.5 <= f_loaded <= 3.2
    assert 2.5 <= f_unloaded <= 3.2
    assert f_loaded < f_unloaded

    # Zero buoyancy when ball is above water surface or outside pond basin
    hydro = HydroParams(c_rib=0.22)
    f_air, tau_air, diag_air = ball_hydrodynamics(
        (0.75, 0.0, hydro.z_water + R + 0.02),
        (0.2, 0.0, -0.3),
        (0.0, 2.0, 0.0),
        (0.0, 0.0, 0.0),
        R,
        hydro,
    )
    assert f_air == (0.0, 0.0, 0.0) and tau_air == (0.0, 0.0, 0.0) and diag_air["h_m"] == 0.0

    # At equilibrium loaded depth and rest, Fz == (m_ball + m_robot) * g
    f_eq, tau_eq, diag_eq = ball_hydrodynamics(
        (0.75, 0.0, hydro.z_water + R - h_loaded),
        (0.0, 0.0, 0.0),
        (0.0, 0.0, 0.0),
        (0.0, 0.0, 0.0),
        R,
        hydro,
    )
    assert math.isclose(f_eq[2], (BALL_MASS_NOMINAL_KG + ROBOT_MASS_KG) * GRAVITY_M_S2, rel_tol=1e-6)
    assert tau_eq == (0.0, 0.0, 0.0)
    assert math.isclose(diag_eq["h_m"], h_loaded, rel_tol=1e-9)

    # Stock mBot2 chassis sinks underwater when submerged (buoyancy < robot weight)
    f_ch, _, wet_ch, sub_ch = chassis_hydrodynamics(
        (0.75, 0.0, hydro.z_water - 0.10),
        (0.0, 0.0, 0.0),
        (0.0, 0.0, 0.0),
        hydro,
    )
    assert wet_ch is True and sub_ch > 0.05
    assert 0.0 < f_ch[2] < ROBOT_MASS_KG * GRAVITY_M_S2


def test_hydrodynamic_propulsion_passivity_and_rib_monotonicity():
    """Verify Newton-3rd-law paddle torque is strictly energy-dissipative (F_prop . v_surf <= 0)
    and ribbed PVC produces strictly greater forward thrust than smooth PVC at identical spin.
    """
    pond = pytest.importorskip("sim.mujoco.ball_pond_amphibious")
    BALL_RADIUS_NOMINAL_M = pond.BALL_RADIUS_NOMINAL_M
    HydroParams = pond.HydroParams
    ball_hydrodynamics = pond.ball_hydrodynamics

    R = BALL_RADIUS_NOMINAL_M
    rng = random.Random(2026)
    for c_rib in (0.06, 0.14, 0.22, 0.30):
        hydro = HydroParams(c_rib=c_rib, v_current_x=rng.uniform(-0.04, 0.04))
        for _ in range(50):
            h = rng.uniform(0.01, 1.5 * R)
            pos = (rng.uniform(0.25, 1.25), rng.uniform(-0.2, 0.2), hydro.z_water + R - h)
            vel = (rng.uniform(-0.4, 0.4), rng.uniform(-0.2, 0.2), rng.uniform(-0.4, 0.4))
            omega = (rng.uniform(-3.0, 3.0), rng.uniform(-4.0, 4.0), rng.uniform(-2.0, 2.0))
            f, tau, diag = ball_hydrodynamics(pos, vel, omega, (0.0, 0.0, 0.0), R, hydro)
            # Strict passivity: F_prop . v_surf <= 0 everywhere
            assert diag["prop_power_w"] <= 1e-12
            # Total non-buoyant hydrodynamic power (drag + paddle shear + reaction torque) <= 0
            v_rel_x = vel[0] - hydro.v_current_x
            v_rel_y = vel[1] - hydro.v_current_y
            p_hydro_dissip = (
                f[0] * v_rel_x
                + f[1] * v_rel_y
                + (f[2] - diag["f_buoy_n"]) * vel[2]
                + tau[0] * omega[0]
                + tau[1] * omega[1]
                + tau[2] * omega[2]
            )
            assert p_hydro_dissip <= 1e-12
            assert all(math.isfinite(c) for c in f + tau)

    # Positive spin wy > 0 pushes bottom surface backward (v_surf_x < 0) -> positive forward thrust Fx > 0,
    # and ribbed PVC (C_rib=0.22) generates strictly higher thrust than smooth PVC (C_rib=0.06).
    h_test = 0.0486
    pos_test = (0.75, 0.0, 0.35 + R - h_test)
    f_smooth, tau_smooth, d_smooth = ball_hydrodynamics(
        pos_test, (0.02, 0.0, 0.0), (0.0, 1.0, 0.0), (0.0, 0.0, 0.0), R, HydroParams(c_rib=0.06)
    )
    f_ribbed, tau_ribbed, d_ribbed = ball_hydrodynamics(
        pos_test, (0.02, 0.0, 0.0), (0.0, 1.0, 0.0), (0.0, 0.0, 0.0), R, HydroParams(c_rib=0.22)
    )
    assert d_smooth["f_prop_x_n"] > 0.0
    assert d_ribbed["f_prop_x_n"] > d_smooth["f_prop_x_n"]
    assert tau_ribbed[1] < tau_smooth[1] < 0.0  # Reaction torque opposes positive spin wy > 0


def test_ball_pond_fp32_rodata_zero_dram_and_fail_closed():
    """Verify <= 1 KiB .rodata, 0 B static internal DRAM, duty cap <= 0.23, and NaN/Inf fail-closed."""
    txt = POND_H.read_text(encoding="utf-8")
    m_p = re.search(r"#define\s+BALL_POND_FP32_PARAMS\s+(\d+)", txt)
    m_b = re.search(r"#define\s+BALL_POND_FP32_BYTES\s+(\d+)", txt)
    assert m_p is not None and m_b is not None
    params = int(m_p.group(1))
    nbytes = int(m_b.group(1))
    expected_params = BALL_POND_HID * BALL_POND_IN + BALL_POND_HID + BALL_POND_OUT * BALL_POND_HID + BALL_POND_OUT + BALL_POND_OUT * BALL_POND_IN
    assert params == BALL_POND_PARAMS == expected_params == 146
    assert nbytes == BALL_POND_BYTES == params * 4 == 584
    assert nbytes <= 1024

    for sym in ("BALL_POND_FP32_W1", "BALL_POND_FP32_B1", "BALL_POND_FP32_W2", "BALL_POND_FP32_B2", "BALL_POND_FP32_WLIN"):
        assert f"static const float {sym}" in txt

    # Zero mutable static internal DRAM arrays in header
    mutable_statics = re.findall(r"^\s*static\s+(?!const\b|inline\b)", txt, re.M)
    assert not mutable_statics

    # Fail-closed on NaN/Inf and strict <= 0.23 cap even if caller passes higher cap
    for bad in (float("nan"), float("inf"), float("-inf")):
        feats = [0.0] * BALL_POND_IN
        feats[3] = bad
        assert BallPondFP32.step(feats, 0.23) == (0.0, 0.0)

    for extreme in ((2.5,) * BALL_POND_IN, (-2.5,) * BALL_POND_IN):
        dl, dr = BallPondFP32.step(extreme, 0.99)
        assert math.isfinite(dl) and math.isfinite(dr)
        assert abs(dl) <= BALL_POND_DUTY_CAP + 1e-12
        assert abs(dr) <= BALL_POND_DUTY_CAP + 1e-12


def test_ball_pond_fp32_c99_strict_compile_parity_and_latency(tmp_path):
    """Compile firmware/core/ball_pond_fp32.h under strict C99 flags, verify parity < 1e-5 and latency < 5000 ns."""
    if shutil.which("gcc") is None:
        pytest.skip("gcc not installed")
    src = tmp_path / "pond_wrap.c"
    so = tmp_path / "libpond_wrap.so"
    src.write_text(
        f'#include "{POND_H}"\n'
        "#include <time.h>\n"
        "int run_step(const float x[BALL_POND_FP32_IN], float cap, float *dl, float *dr) {\n"
        "    return ball_pond_fp32_step(x, cap, dl, dr) ? 1 : 0;\n"
        "}\n"
        "double bench_ns(int iters) {\n"
        "    float x[BALL_POND_FP32_IN] = {0.2f, -0.1f, 0.05f, 0.1f, -0.2f, 0.02f, 0.3f, -0.1f, 0.1f, 0.0f, 0.05f, -0.6f};\n"
        "    float dl = 0.0f, dr = 0.0f, sink = 0.0f;\n"
        "    struct timespec t0, t1;\n"
        "    clock_gettime(CLOCK_MONOTONIC, &t0);\n"
        "    for (int i = 0; i < iters; ++i) {\n"
        "        x[0] = (float)((i & 15) - 8) * 0.08f;\n"
        "        ball_pond_fp32_step(x, 0.23f, &dl, &dr);\n"
        "        sink += dl + dr;\n"
        "    }\n"
        "    clock_gettime(CLOCK_MONOTONIC, &t1);\n"
        "    if (sink > 1e30f) return -1.0;\n"
        "    return ((double)(t1.tv_sec - t0.tv_sec) * 1e9 + (double)(t1.tv_nsec - t0.tv_nsec)) / (double)iters;\n"
        "}\n",
        encoding="utf-8",
    )
    subprocess.run(
        [
            "gcc", "-O2", "-std=c99", "-D_POSIX_C_SOURCE=199309L", "-shared", "-fPIC",
            "-Wall", "-Wextra", "-Werror", "-Wshadow", "-Wconversion",
            "-Wdouble-promotion", "-Wvla",
            str(src), "-o", str(so), "-lm",
        ],
        check=True,
    )
    lib = ctypes.CDLL(str(so))
    lib.run_step.argtypes = [
        ctypes.POINTER(ctypes.c_float),
        ctypes.c_float,
        ctypes.POINTER(ctypes.c_float),
        ctypes.POINTER(ctypes.c_float),
    ]
    lib.run_step.restype = ctypes.c_int
    lib.bench_ns.argtypes = [ctypes.c_int]
    lib.bench_ns.restype = ctypes.c_double

    rng = random.Random(99)
    cases = [
        (0.0,) * BALL_POND_IN,
        (0.25, -0.15, 0.08, -0.12, 0.30, -0.05, 0.40, -0.10, 0.15, -0.04, 0.12, -0.60),
        (-0.80, 0.50, -0.20, 0.45, -0.35, 0.18, -0.90, 0.25, -0.30, 0.10, -0.40, -0.35),
    ] + [tuple(rng.uniform(-1.5, 1.5) for _ in range(BALL_POND_IN)) for _ in range(15)]

    for feats in cases:
        arr = (ctypes.c_float * BALL_POND_IN)(*feats)
        dl, dr = ctypes.c_float(), ctypes.c_float()
        ok = lib.run_step(arr, 0.23, ctypes.byref(dl), ctypes.byref(dr))
        assert ok == 1
        pdl, pdr = BallPondFP32.step(feats, 0.23)
        assert abs(dl.value - pdl) < 1e-5
        assert abs(dr.value - pdr) < 1e-5

    # NaN fails closed in C99 too
    nan_arr = (ctypes.c_float * BALL_POND_IN)(float("nan"), *([0.0] * (BALL_POND_IN - 1)))
    dl, dr = ctypes.c_float(0.1), ctypes.c_float(0.1)
    assert lib.run_step(nan_arr, 0.23, ctypes.byref(dl), ctypes.byref(dr)) == 0
    assert dl.value == 0.0 and dr.value == 0.0

    ns = lib.bench_ns(20000)
    assert 0.0 < ns < 5000.0


def test_mujoco_pond_crossing_and_solo_sink_smoke():
    """MuJoCo smoke test (skipped on CI hosts without mujoco):
    verify P2_pond_fp32 crosses nominal pond dry while P0_solo_ground sinks.
    """
    pytest.importorskip("mujoco")
    pond = pytest.importorskip("sim.mujoco.ball_pond_amphibious")
    PondTrialConfig = pond.PondTrialConfig
    run_pond_trial = pond.run_pond_trial

    # Solo stock mBot2 drives into the 0.35 m deep pond and sinks
    res_p0 = run_pond_trial(
        PondTrialConfig("smoke_p0", seed=5001, with_ball=False, max_duration_s=5.0),
        "P0_solo_ground",
    )
    assert res_p0["goal_reached"] is False
    assert res_p0["chassis_wet"] is True
    assert res_p0["max_chassis_submersion_m"] > 0.10

    # Distilled 584 B FP32 amphibious controller crosses the 1.50 m pond dry and reaches Bank B goal
    res_p2 = run_pond_trial(
        PondTrialConfig("smoke_p2", seed=5002, c_rib=0.22, v_current_x=0.0, max_duration_s=45.0),
        "P2_pond_fp32",
    )
    assert res_p2["goal_reached"] is True
    assert res_p2["dry_electronics"] is True
    assert res_p2["prop_energy_violations"] == 0
    assert res_p2["max_abs_roll_deg"] < 2.0
