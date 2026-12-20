"""Unit tests for P0 passive ball system identification and calibration profiles."""

import math
import numpy as np
import pytest

pytest.importorskip("mujoco")
pytest.importorskip("scipy")

from scipy.integrate import solve_ivp

from sim.mujoco.ball_profiles import BallCalibrationProfile, provisional_profiles
from sim.mujoco.ball_sysid import (
    GRAVITY_MPS2,
    PassiveCapture,
    compare_passive_traces,
    fit_nonlinear_spring_damper,
    identify_asphericity,
    identify_coupling_ratio,
    identify_ringdown,
    identify_rolling_decay,
    load_csv_capture,
    load_openmbot_ring_npz,
    update_profile_from_ringdown,
)


def _synthetic_ringdown(fn_hz=8.0, zeta=0.08, fs=200.0, duration_s=1.5, amp=0.008):
    t = np.arange(0.0, duration_s, 1.0 / fs)
    wn = 2.0 * math.pi * fn_hz
    wd = wn * math.sqrt(1.0 - zeta**2)
    z = amp * np.exp(-zeta * wn * t) * np.cos(wd * t)
    return PassiveCapture(t, z, "disp_z_m", fs, 0, "synthetic")


def test_ringdown_recovers_frequency_damping_and_stiffness():
    cap = _synthetic_ringdown(fn_hz=8.0, zeta=0.085, fs=240.0)
    res = identify_ringdown(cap, robot_mass_kg=0.502, ball_mass_kg=1.45, shell_participation=0.0)
    assert res.natural_freq_hz == pytest.approx(8.0, rel=0.015)
    assert res.damping_ratio == pytest.approx(0.085, abs=0.008)
    expected_k = 0.502 * (2.0 * math.pi * 8.0) ** 2
    assert res.effective_stiffness_n_m == pytest.approx(expected_k, rel=0.03)
    assert res.stiffness_mass_band_n_m[0] < res.stiffness_mass_band_n_m[1]


def test_nonlinear_spring_damper_fit_recovers_duffing_parameters():
    mass = 0.502
    k1_true, k3_true, c_true = 1200.0, 5.0e6, 5.5
    weight = mass * GRAVITY_MPS2

    def rhs(_t, y):
        d, v = y
        fn = max(0.0, k1_true * d + k3_true * (d**3) + c_true * v) if d > 0.0 else 0.0
        return [v, (weight - fn) / mass]

    t = np.linspace(0.0, 0.8, 161)
    sol = solve_ivp(rhs, (0.0, 0.8), [0.014, 0.0], t_eval=t, rtol=1e-8, atol=1e-10)
    static_d = np.array([0.004, 0.008, 0.012])
    static_f = k1_true * static_d + k3_true * (static_d**3)

    fit = fit_nonlinear_spring_damper(
        t, sol.y[0], mass_kg=mass, static_loads_n=static_f, static_indents_m=static_d
    )
    assert fit.k1_n_m == pytest.approx(k1_true, rel=0.03)
    assert fit.k3_n_m3 == pytest.approx(k3_true, rel=0.08)
    assert fit.c_ns_m == pytest.approx(c_true, rel=0.03)
    assert fit.rmse_m < 1e-4
    assert fit.solref_negative[0] < 0.0 and fit.solref_negative[1] < 0.0


def test_openmbot_ring_npz_loader_handles_jitter_and_gaps(tmp_path):
    dt_us = np.full(140, 11000, dtype=np.uint64)  # ~90.9 Hz like physical capture
    dt_us[50] = 45000  # deliberate acquisition gap
    t_us = np.concatenate(([0], np.cumsum(dt_us)))
    t_s = t_us * 1e-6
    wn = 2.0 * math.pi * 6.5
    az_mps2 = GRAVITY_MPS2 + 1.8 * np.exp(-0.07 * wn * t_s) * np.cos(wn * t_s)

    dtype = np.dtype([
        ("t_us", "<u8"), ("a", "<i2", (3,)), ("g", "<i2", (3,)),
        ("up", "<i2", (3,)), ("flags", "<u2"), ("wheel_v", "<i2"),
    ])
    ring = np.zeros(len(t_us), dtype=dtype)
    ring["t_us"] = t_us
    ring["a"][:, 2] = np.rint(az_mps2 * (16384.0 / GRAVITY_MPS2)).astype(np.int16)
    npz_path = tmp_path / "ringdown.npz"
    np.savez(npz_path, ring=ring)

    cap = load_openmbot_ring_npz(npz_path, channel="az")
    assert cap.gap_count == 1
    assert cap.sample_rate_hz == pytest.approx(1e6 / 11000.0, rel=0.02)
    rd = identify_ringdown(cap)
    assert rd.natural_freq_hz == pytest.approx(6.5, rel=0.05)


def test_csv_loader_and_auxiliary_identifiers(tmp_path):
    cap = _synthetic_ringdown(fn_hz=5.0, zeta=0.06, fs=120.0)
    csv_path = tmp_path / "video.csv"
    px_per_m = 2000.0
    lines = ["time_s,y_px"] + [f"{t:.6f},{-z * px_per_m:.4f}" for t, z in zip(cap.time_s, cap.signal)]
    csv_path.write_text("\n".join(lines) + "\n")

    loaded = load_csv_capture(csv_path, value_col="y_px", px_per_m=px_per_m)
    rd = identify_ringdown(loaded)
    assert rd.natural_freq_hz == pytest.approx(5.0, rel=0.02)

    asp = identify_asphericity({"polar": 594.0, "eq_x": 603.0, "eq_y": 601.0})
    assert asp["provenance"] == "measured"
    assert asp["ellipticity_ratio"] == pytest.approx(9.0 / 599.333, rel=0.01)

    coup = identify_coupling_ratio(0.008, 0.0024)
    assert coup["coupling_ratio"] == pytest.approx(0.30)

    roll = identify_rolling_decay(initial_speed_mps=0.5, stopping_distance_m=1.2)
    assert roll["rolling_resistance_coeff"] == pytest.approx(0.5**2 / (2 * GRAVITY_MPS2 * 1.2))


def test_calibration_profile_roundtrip_and_passive_gate(tmp_path):
    profiles = provisional_profiles()
    assert set(profiles) == {"soft", "nominal", "firm"}
    assert profiles["soft"].k1_floor_n_m.value < profiles["nominal"].k1_floor_n_m.value
    assert profiles["nominal"].k1_floor_n_m.value < profiles["firm"].k1_floor_n_m.value
    assert profiles["nominal"].k1_floor_n_m.provenance == "assumed"

    cap_real = _synthetic_ringdown(fn_hz=7.5, zeta=0.09, fs=200.0)
    cap_sim_good = _synthetic_ringdown(fn_hz=7.8, zeta=0.10, fs=200.0)
    cap_sim_bad = _synthetic_ringdown(fn_hz=14.0, zeta=0.35, fs=200.0)

    assert compare_passive_traces(cap_real, cap_sim_good)["gate_passed"]
    assert not compare_passive_traces(cap_real, cap_sim_bad)["gate_passed"]

    rd = identify_ringdown(cap_real)
    fitted = update_profile_from_ringdown(profiles["nominal"], rd, static_indent_m=0.005)
    assert fitted.k1_floor_n_m.provenance == "fitted"
    assert fitted.modal.provenance == "fitted"
    assert fitted.floor_solref[0] < 0.0 and fitted.floor_solref[1] < 0.0

    out = tmp_path / "profile.json"
    fitted.save(out)
    reloaded = BallCalibrationProfile.load(out)
    assert reloaded == fitted
