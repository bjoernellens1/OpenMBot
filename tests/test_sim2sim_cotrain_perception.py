"""Cross-engine (MuJoCo + Gazebo Harmonic/DART) perception & estimator co-training tests.

Host-CI safe: every test that imports `mujoco` or `sim.*` is strictly guarded with
`pytest.importorskip(...)` so installed-wheel CI sandboxes pass cleanly.
"""
from __future__ import annotations

import ctypes
import math
from pathlib import Path
import re
import shutil
import subprocess

import pytest

from firmware.core.sonar_filter_fp32 import (
    SONAR_FP32_BYTES,
    SONAR_FP32_PARAMS,
    SonarFilterFP32,
)
from firmware.core.stuck_fp32 import (
    STUCK_FP32_BYTES,
    STUCK_FP32_IN,
    STUCK_FP32_OUT,
    STUCK_FP32_PARAMS,
    StuckClassifierFP32,
)
from firmware.core.traction_fp32 import (
    TRACTION_BYTES,
    TRACTION_MIN_SV,
    TRACTION_MIN_SW,
    TRACTION_PARAMS,
    TractionControlFP32,
    TractionStateTracker,
)

ROOT = Path(__file__).resolve().parent.parent
CORE = ROOT / "firmware" / "core"
CC = shutil.which("gcc") or shutil.which("cc")


def test_all_three_headers_rodata_budgets_and_zero_static_dram():
    specs = [
        ("stuck_fp32.h", "STUCK_FP32_BYTES", 1192, STUCK_FP32_BYTES, STUCK_FP32_PARAMS),
        ("traction_fp32.h", "TRACTION_FP32_BYTES", 320, TRACTION_BYTES, TRACTION_PARAMS),
        ("sonar_filter_fp32.h", "SONAR_FP32_BYTES", 388, SONAR_FP32_BYTES, SONAR_FP32_PARAMS),
    ]
    for fname, macro, max_bytes, py_bytes, py_params in specs:
        txt = (CORE / fname).read_text(encoding="utf-8")
        m = re.search(rf"#define\s+{macro}\s+(\d+)", txt)
        assert m is not None, fname
        c_bytes = int(m.group(1))
        assert c_bytes == py_bytes == py_params * 4
        assert c_bytes <= max_bytes, (fname, c_bytes, max_bytes)
        assert "static const float " in txt, fname
        assert "malloc" not in txt and "calloc" not in txt and "free(" not in txt, fname
        mutable_statics = re.findall(r"^\s*static\s+(?!const\b|inline\b)", txt, re.M)
        assert not mutable_statics, (fname, mutable_statics)


def test_python_mirrors_fail_closed_on_nan_and_inf():
    for bad in (float("nan"), float("inf"), float("-inf")):
        # 1. StuckClassifierFP32 fails closed to STUCK = (0, 0, 1, 0)
        x_st = [0.2] * STUCK_FP32_IN
        x_st[4] = bad
        p_st = StuckClassifierFP32.eval(x_st)
        assert p_st == (0.0, 0.0, 1.0, 0.0)
        assert all(math.isfinite(v) for v in p_st)

        # 2. TractionControlFP32 fails closed to min scales / zero modulation
        x_tc = [0.2] * 10
        x_tc[3] = bad
        sv, sw = TractionControlFP32.scales(x_tc)
        assert sv == TRACTION_MIN_SV and sw == TRACTION_MIN_SW
        vo, wo = TractionControlFP32.modulate((0.2,) * 10, bad, 0.5)
        assert vo == 0.0 and wo == 0.0
        tr = TractionStateTracker()
        v_o, w_o, sv_t, sw_t, _ = tr.step(0.3, 0.0, bad, 0.1, 0.0, 0.0, 0.0)
        assert v_o == 0.0 and w_o == 0.0 and sv_t == TRACTION_MIN_SV and sw_t == TRACTION_MIN_SW

        # 3. SonarFilterFP32 fails closed to 0.0 (reject corrupted range)
        assert SonarFilterFP32.valid_prob(bad, 1.0, 1.0, 0.2, 0.05) == 0.0
        assert SonarFilterFP32.valid_prob(1.0, 1.0, 1.0, 0.2, bad) == 0.0
        assert SonarFilterFP32.valid_prob(1.0, 1.0, 1.0, 0.2, -0.05) == 0.0


@pytest.mark.skipif(CC is None, reason="needs a host C compiler")
def test_strict_c99_compile_parity_and_fail_closed_all_three(tmp_path):
    src = tmp_path / "all_three_wrap.c"
    so = tmp_path / "liball_three.so"
    src.write_text(
        '#include "stuck_fp32.h"\n'
        '#include "traction_fp32.h"\n'
        '#include "sonar_filter_fp32.h"\n'
        'void c_stuck(const float x[STUCK_FP32_IN], float out[STUCK_FP32_OUT]) {\n'
        '    stuck_fp32_eval(x, out);\n'
        '}\n'
        'void c_traction(const float x[TRACTION_FP32_IN], float vr, float wr,\n'
        '                float *sv, float *sw, float *vo, float *wo) {\n'
        '    traction_fp32_scales(x, sv, sw);\n'
        '    traction_fp32_modulate(x, vr, wr, vo, wo);\n'
        '}\n'
        'float c_sonar(float r, float rp, float rp2, float vf, float dt,\n'
        '              float p, float ro, float dp, float dy) {\n'
        '    return sonar_fp32_valid_prob(r, rp, rp2, vf, dt, p, ro, dp, dy);\n'
        '}\n',
        encoding="utf-8",
    )
    subprocess.run(
        [
            CC, "-std=c99", "-O2", "-shared", "-fPIC",
            "-Wall", "-Wextra", "-Werror", "-Wshadow", "-Wconversion",
            "-Wdouble-promotion", "-Wvla",
            f"-I{CORE}", str(src), "-o", str(so), "-lm",
        ],
        check=True,
    )
    lib = ctypes.CDLL(str(so))
    lib.c_stuck.argtypes = [ctypes.POINTER(ctypes.c_float), ctypes.POINTER(ctypes.c_float)]
    lib.c_traction.argtypes = [
        ctypes.POINTER(ctypes.c_float), ctypes.c_float, ctypes.c_float,
        ctypes.POINTER(ctypes.c_float), ctypes.POINTER(ctypes.c_float),
        ctypes.POINTER(ctypes.c_float), ctypes.POINTER(ctypes.c_float),
    ]
    lib.c_sonar.argtypes = [ctypes.c_float] * 9
    lib.c_sonar.restype = ctypes.c_float

    # Parity on stuck_fp32
    stuck_cases = [
        (0.70, 0.0, 0.0, 0.0, 0.8, 0.8, 0.65, 1.0, 0.02, 0.02, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0),
        (0.28, 0.03, 0.0, 0.18, 1.0, 0.75, 0.83, 1.39, 0.07, 0.06, 0.0, 0.75, 0.0, 0.0, 0.0, 0.60),
        (0.70, 0.0, 0.0, 0.0, 0.8, 0.8, 0.01, 0.02, 0.01, 0.85, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0),
        (1.00, 0.0, 0.0, 0.0, 1.0, 1.0, 0.00, 0.00, 0.00, 0.00, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0),
    ]
    for vec in stuck_cases:
        cin = (ctypes.c_float * STUCK_FP32_IN)(*vec)
        cout = (ctypes.c_float * STUCK_FP32_OUT)()
        lib.c_stuck(cin, cout)
        p_py = StuckClassifierFP32.eval(vec)
        for i in range(STUCK_FP32_OUT):
            assert abs(float(cout[i]) - p_py[i]) < 1e-5

    # NaN/Inf fail-closed in C99
    for bad in (float("nan"), float("inf"), float("-inf")):
        cin = (ctypes.c_float * STUCK_FP32_IN)(bad, *([0.1] * 15))
        cout = (ctypes.c_float * STUCK_FP32_OUT)()
        lib.c_stuck(cin, cout)
        assert [float(cout[i]) for i in range(4)] == [0.0, 0.0, 1.0, 0.0]

        tin = (ctypes.c_float * 10)(0.5, bad, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.9)
        sv, sw, vo, wo = ctypes.c_float(), ctypes.c_float(), ctypes.c_float(), ctypes.c_float()
        lib.c_traction(tin, 0.4, 0.2, ctypes.byref(sv), ctypes.byref(sw), ctypes.byref(vo), ctypes.byref(wo))
        assert abs(sv.value - TRACTION_MIN_SV) < 1e-6 and abs(sw.value - TRACTION_MIN_SW) < 1e-6

        lib.c_traction((ctypes.c_float * 10)(*([0.2] * 10)), bad, 0.2,
                       ctypes.byref(sv), ctypes.byref(sw), ctypes.byref(vo), ctypes.byref(wo))
        assert vo.value == 0.0 and wo.value == 0.0

        assert lib.c_sonar(bad, 1.0, 1.0, 0.2, 0.05, 0.0, 0.0, 0.0, 0.0) == 0.0

    # Parity on traction_fp32 (including zero-HF Gazebo modality dropout)
    tc_cases = [
        ((0.90, 0.60, 0.02, 0.01, 0.0, 0.0, 0.05, 0.0, 0.0, 0.95), 0.45, 0.0),
        ((0.95, 0.60, 0.65, 0.60, 0.35, 0.30, 0.25, 0.0, 0.0, 0.85), 0.45, 0.4),
        ((0.95, 0.65, 0.65, 0.60, 0.35, 0.30, 0.25, 0.85, 0.82, 0.85), 0.42, -1.0),
    ]
    for vec, vr, wr in tc_cases:
        tin = (ctypes.c_float * 10)(*vec)
        sv, sw, vo, wo = ctypes.c_float(), ctypes.c_float(), ctypes.c_float(), ctypes.c_float()
        lib.c_traction(tin, vr, wr, ctypes.byref(sv), ctypes.byref(sw), ctypes.byref(vo), ctypes.byref(wo))
        psv, psw = TractionControlFP32.scales(vec)
        pvo, pwo = TractionControlFP32.modulate(vec, vr, wr)
        assert abs(sv.value - psv) < 1e-5 and abs(sw.value - psw) < 1e-5
        assert abs(vo.value - pvo) < 1e-5 and abs(wo.value - pwo) < 1e-5

    # Parity on sonar_filter_fp32
    snr_cases = [
        (1.188, 1.200, 1.212, 0.24, 0.05, 0.0, 0.0, 0.0, 0.0),
        (0.58, 1.42, 1.44, 0.22, 0.05, -0.025, 0.0, -0.55, 0.0),
        (2.35, 1.12, 1.13, 0.20, 0.05, 0.0, 0.0, 0.0, 0.02),
        (2.05, 0.95, 0.96, 0.0, 0.05, 0.0, 0.0, 0.0, 1.05),
    ]
    for args in snr_cases:
        pc = lib.c_sonar(*args)
        pp = SonarFilterFP32.valid_prob(*args)
        assert abs(pc - pp) < 1e-5


@pytest.mark.skipif(CC is None, reason="needs a host C compiler")
def test_stuck_logic_smooth_flat_floor_no_false_lift_but_real_stand_lifts(tmp_path):
    """Smooth flat-floor cruise (confirmed launch accel + quiet cruise) must NOT trigger STUCK_LIFTED,
    while a robot spinning on a stand (no launch accel) MUST still trigger STUCK_LIFTED."""
    so = tmp_path / "stuck_guard.so"
    subprocess.run(
        [CC, "-O2", "-Wall", "-Wextra", "-Werror", "-shared", "-fPIC",
         f"-I{CORE}", str(ROOT / "tests/stuck_host.c"), str(CORE / "stuck_logic.c"), "-o", str(so), "-lm"],
        check=True,
    )
    lib = ctypes.CDLL(str(so))
    lib.st_step.argtypes = (
        [ctypes.c_float] * 3 + [ctypes.c_int, ctypes.c_float, ctypes.c_int, ctypes.c_int]
        + [ctypes.c_float] * 3 + [ctypes.c_int, ctypes.c_float]
    )
    lib.st_step.restype = ctypes.c_int

    # Case 1: Smooth flat floor (0.5 s rest -> 0.5 s real accel to 0.5 m/s -> 2.0 s silent flat cruise)
    lib.st_reset()
    states_flat = []
    dt = 0.02
    v = 0.0
    for k in range(150):
        if k < 25:
            a_mps2 = 0.0
        elif k < 50:
            a_mps2 = 1.0
            v += a_mps2 * dt
        else:
            a_mps2 = 0.0
        d = v * dt
        st = lib.st_step(dt, d, d, 1, 0.0, 0, 1, a_mps2 / 9.80665, 0.0, 1.0, 0, 0.0)
        states_flat.append(st)
    assert 3 not in states_flat, "Smooth flat floor cruise falsely triggered STUCK_LIFTED!"

    # Case 2: Level stand (0.5 s rest -> 2.0 s wheel spin at 0.3 m/s with ZERO body accel)
    lib.st_reset()
    states_stand = []
    for k in range(125):
        v = 0.0 if k < 25 else min(0.30, (k - 25) * 0.03)
        d = v * dt
        st = lib.st_step(dt, d, d, 1, 0.0, 0, 1, 0.0, 0.0, 1.0, 0, 0.0)
        states_stand.append(st)
    assert 3 in states_stand, "Real stand spin failed to trigger STUCK_LIFTED!"


def test_harvest_schema_and_disjoint_splits_smoke():
    hr = pytest.importorskip("sim.gazebo.harvest_recordings")
    assert not (set(hr.TRAIN_SEEDS) & set(hr.HELD_OUT_SEEDS))
    for s in (42, 200, 201):
        assert s in hr.HELD_OUT_SEEDS and s not in hr.TRAIN_SEEDS

    # Specular GT raycast hits perpendicular wall and rejects 45-deg oblique wall
    wall_perp = [{"x": 1.0, "y": 0.0, "w": 0.1, "d": 2.0, "yaw": 0.0}]
    d_perp = hr.gt_sonar_specular(wall_perp, 0.0, 0.0, 0.0)
    assert d_perp is not None and 0.80 < d_perp < 0.95

    wall_oblique = [{"x": 1.0, "y": 0.0, "w": 0.1, "d": 2.0, "yaw": 0.785}]
    assert hr.gt_sonar_specular(wall_oblique, 0.0, 0.0, 0.0) is None

    # Feature extractor produces finite 16-feature rows
    rows = [
        {"dt": 0.02, "dl": 0.005, "dr": 0.005, "gyro_ok": True, "gyro": 0.0,
         "slip": False, "accel_ok": True, "ax": 0.0, "ay": 0.0, "az": 1.0,
         "sonar_new": False, "sonar": None}
        for _ in range(10)
    ]
    fx = hr.extract_stuck_logic_features(rows)
    assert fx.shape == (10, 16)
    assert all(math.isfinite(float(v)) for v in fx.ravel())


def test_mujoco_gazebo_dr_traction_and_sonar_smoke():
    pytest.importorskip("mujoco")
    tc = pytest.importorskip("sim.mujoco.traction_control_train")
    sf = pytest.importorskip("sim.mujoco.sonar_filter_train")

    dr_eps = tc.build_gazebo_dr_train_suite()
    assert len(dr_eps) == 15
    assert all(ep.gazebo_motor_dr and ep.drop_hf_mic for ep in dr_eps)
    assert all(265.0 <= ep.free_rpm <= 350.0 for ep in dr_eps)

    short_ep = tc.replace(dr_eps[0], duration_s=0.4)
    nd = {
        "n_hid": 6,
        "params": list(TractionControlFP32.W1) + list(TractionControlFP32.B1)
                  + list(TractionControlFP32.W2) + list(TractionControlFP32.B2),
    }
    res, _ = tc.run_traction_episode(short_ep, "mlp", nd)
    assert math.isfinite(res["score"]) and res["dist_m"] >= 0.0

    sample_rows = [
        {"y": 1, "r_meas": 1.0, "r_true": 1.01, "is_clean_wall": 1, "is_doorway_step": 0, "sub_kind": "gazebo_clean"},
        {"y": 0, "r_meas": 2.0, "r_true": 1.00, "is_clean_wall": 0, "is_doorway_step": 0, "sub_kind": "multipath"},
    ]
    import numpy as np
    sc = sf.score_gazebo_sonar(sample_rows, np.array([1, 0], dtype=np.int32))
    assert sc["f1_outlier"] == 1.0 and sc["phantom_rate"] == 0.0 and abs(sc["mae_m"] - 0.01) < 1e-6
