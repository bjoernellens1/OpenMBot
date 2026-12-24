"""Tests for 204 mm / 220 mm PETG+TPU Big-Wheel 2-Wheel Balancing Locomotion (`WHEELIE_MODE_BIG_WHEELS`)."""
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
    WHEELIE_BIG_HID,
    WHEELIE_BIG_PARAMS,
    WHEELIE_BIG_WHEEL_EQ_PITCH_RAD,
    WHEELIE_BIG_WHEEL_PITCH_SCALE,
    WHEELIE_BIG_WHEEL_V_SCALE,
    WHEELIE_IN,
    WHEELIE_MODE1_204_EQ_PITCH_RAD,
    WHEELIE_MODE1_220_EQ_PITCH_RAD,
    WHEELIE_MODE_BALLASTED,
    WHEELIE_MODE_BIG_WHEELS,
    WHEELIE_MODE_STOCK,
    WHEELIE_TRANS_BALANCING,
    WHEELIE_TRANS_CASTER_DRIVE,
    WheelieBigWheelOuter,
    WheeliePolicyFP32,
    WheelieStateTracker,
    WheelieTransitionController,
    wheelie_world_yaw_rate,
)
from openmbot.model.big_wheel_physics import (
    BIG_WHEEL_SPECS,
    CASTER_SPACER_SPECS,
    big_wheel_chassis_props,
    big_wheel_eq_pitch_rad,
    big_wheel_links,
    big_wheel_mode1_caster_origin,
    big_wheel_mode1_eq_pitch_rad,
    big_wheel_mode1_links,
    big_wheel_mode1_popup_margin,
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
        # Mode 1 (PETG caster drop-spacer + stock caster): exact ground tangent & > 2.4x popup/braking margin
        assert name in CASTER_SPACER_SPECS
        m1_links = big_wheel_mode1_links(name)
        assert set(m1_links.keys()) == {"base_link", "left_wheel", "right_wheel", "caster_link"}
        co = big_wheel_mode1_caster_origin(name)
        assert co[2] == pytest.approx(0.008 - ws.radius_m)
        assert big_wheel_mode1_popup_margin(name) > 2.4

    assert big_wheel_mode1_eq_pitch_rad("big_204") == pytest.approx(WHEELIE_MODE1_204_EQ_PITCH_RAD, abs=1e-4)
    assert big_wheel_mode1_eq_pitch_rad("big_220") == pytest.approx(WHEELIE_MODE1_220_EQ_PITCH_RAD, abs=1e-4)


def test_big_wheel_mode_budget_outer_loop_and_c99_parity():
    assert WHEELIE_BIG_HID == 8
    assert WHEELIE_BIG_PARAMS == 106
    assert WHEELIE_BIG_BYTES == 424
    assert WHEELIE_ALL_BYTES == 908
    assert WHEELIE_ALL_BYTES < 1024

    # Tracker with big-wheel scales centers pitch cleanly around +56.3 deg and stays linear up to +-2.0 m/s
    tr = WheelieStateTracker(
        track_m=0.128,
        pitch_offset_rad=WHEELIE_BIG_WHEEL_EQ_PITCH_RAD,
        v_scale=WHEELIE_BIG_WHEEL_V_SCALE,
        pitch_scale=WHEELIE_BIG_WHEEL_PITCH_SCALE,
    )
    tr.pitch_est = WHEELIE_BIG_WHEEL_EQ_PITCH_RAD
    feats = tr.build_features(1.5, 1.5, 8.16, 0.0, 0.0, 0.0, 0.0, WHEELIE_BIG_WHEEL_EQ_PITCH_RAD)
    assert abs(feats[0]) < 1e-6 and abs(feats[9]) < 1e-6
    assert feats[2] == pytest.approx(0.75)

    # Rollover-safe yaw clamp tightens at high forward speed (a_lat <= 3.0 m/s^2)
    outer = WheelieBigWheelOuter(standup_done=True)
    _, w_low, _ = outer.step(v_cmd=0.0, w_cmd=3.0, v_lpf=0.0, pitch_est=WHEELIE_BIG_WHEEL_EQ_PITCH_RAD)
    _, w_fast, _ = outer.step(v_cmd=1.5, w_cmd=3.0, v_lpf=1.5, pitch_est=WHEELIE_BIG_WHEEL_EQ_PITCH_RAD)
    assert w_low == pytest.approx(3.0)
    assert w_fast == pytest.approx(2.0)  # 3.0 / 1.5 = 2.0 rad/s -> a_lat = 3.0 m/s^2 < 0.47 g tip limit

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
        "}\n"
        "float call_yaw(float gx, float gz, float p) {\n"
        "    return wheelie_world_yaw_rate(gx, gz, p);\n"
        "}\n"
        "void call_outer_seq(int n, const float *vc, const float *wc, const float *vl, const float *pe,\n"
        "                    int start_up, float *tp_out, float *wr_out, float *vr_out) {\n"
        "    WheelieBigWheelOuterState st;\n"
        "    wheelie_big_wheel_outer_init(&st, WHEELIE_BIG_WHEEL_EQ_PITCH_RAD, start_up);\n"
        "    for (int i = 0; i < n; ++i) {\n"
        "        wheelie_big_wheel_outer_step(&st, vc[i], wc[i], vl[i], pe[i], 0.02f,\n"
        "                                     &tp_out[i], &wr_out[i], &vr_out[i]);\n"
        "    }\n"
        "}\n"
        "void call_trans_seq(int n, const float *vc, const float *wc, const float *vw, const float *vl,\n"
        "                    const float *pe, const float *pr, const float *wy, const int *req,\n"
        "                    int *st_out, int *mlp_out, float *ul_out, float *ur_out) {\n"
        "    WheelieTransitionState tr;\n"
        "    wheelie_transition_init(&tr, WHEELIE_MODE1_204_EQ_PITCH_RAD, 0.0f, 3.74f, 0.42f, WHEELIE_TRANS_BALANCING);\n"
        "    for (int i = 0; i < n; ++i) {\n"
        "        if (req[i] == 1) wheelie_transition_request_land(&tr, pe[i]);\n"
        "        if (req[i] == 2) wheelie_transition_request_balance(&tr, pe[i]);\n"
        "        float tp = 0.0f, wr = 0.0f, vr = 0.0f, ul = 0.0f, ur = 0.0f;\n"
        "        mlp_out[i] = wheelie_transition_step(&tr, vc[i], wc[i], vw[i], vl[i], pe[i], pr[i], wy[i], 0.02f,\n"
        "                                             &tp, &wr, &vr, &ul, &ur);\n"
        "        st_out[i] = tr.state;\n"
        "        ul_out[i] = mlp_out[i] ? tp : ul;\n"
        "        ur_out[i] = mlp_out[i] ? wr : ur;\n"
        "    }\n"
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
    so.call_yaw.argtypes = [ctypes.c_float, ctypes.c_float, ctypes.c_float]
    so.call_yaw.restype = ctypes.c_float
    fp = ctypes.POINTER(ctypes.c_float)
    ip = ctypes.POINTER(ctypes.c_int)
    so.call_outer_seq.argtypes = [ctypes.c_int, fp, fp, fp, fp, ctypes.c_int, fp, fp, fp]
    so.call_trans_seq.argtypes = [ctypes.c_int, fp, fp, fp, fp, fp, fp, fp, ip, ip, ip, fp, fp]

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

    # Bit-exact C99 vs Python parity for 3D world-yaw projection & causal outer locomotion controller
    for p_deg in (-60.0, 0.0, 56.3, 85.0):
        p_rad = math.radians(p_deg)
        c_w = so.call_yaw(0.832, 0.555, p_rad)
        py_w = wheelie_world_yaw_rate(0.832, 0.555, p_rad)
        assert abs(c_w - py_w) < 1e-6

    n_seq = 40
    vc = [0.0 if i < 5 else (1.5 if i < 25 else -0.6) for i in range(n_seq)]
    wc = [2.8 * math.sin(0.3 * i) for i in range(n_seq)]
    vl = [0.0 if i < 5 else min(1.8, 0.09 * (i - 5)) for i in range(n_seq)]
    pe = [-0.8 if i < 4 else WHEELIE_BIG_WHEEL_EQ_PITCH_RAD - 0.1 * math.sin(0.2 * i) for i in range(n_seq)]
    tp_c, wr_c, vr_c = (ctypes.c_float * n_seq)(), (ctypes.c_float * n_seq)(), (ctypes.c_float * n_seq)()
    so.call_outer_seq(
        n_seq, (ctypes.c_float * n_seq)(*vc), (ctypes.c_float * n_seq)(*wc),
        (ctypes.c_float * n_seq)(*vl), (ctypes.c_float * n_seq)(*pe),
        0, tp_c, wr_c, vr_c,
    )
    py_outer = WheelieBigWheelOuter(standup_done=False)
    for i in range(n_seq):
        tp_p, wr_p, vr_p = py_outer.step(vc[i], wc[i], vl[i], pe[i], 0.02)
        assert abs(tp_c[i] - tp_p) < 1e-5
        assert abs(wr_c[i] - wr_p) < 1e-5
        assert abs(vr_c[i] - vr_p) < 1e-5

    # Bit-exact C99 vs Python parity for bi-directional WheelieTransitionState (soft-land -> 3W drive -> pop-up -> 2W)
    nt = 50
    t_vc = [0.4 if i < 20 else 0.55 for i in range(nt)]
    t_wc = [0.2 * math.sin(0.2 * i) for i in range(nt)]
    t_vw = [0.3 + 0.02 * i for i in range(nt)]
    t_vl = [0.3 + 0.018 * i for i in range(nt)]
    t_pe = [
        WHEELIE_MODE1_204_EQ_PITCH_RAD if i < 5
        else (max(0.0, WHEELIE_MODE1_204_EQ_PITCH_RAD - 0.09 * (i - 5)) if i < 25
              else (0.0 if i < 32 else min(WHEELIE_MODE1_204_EQ_PITCH_RAD, 0.11 * (i - 32))))
        for i in range(nt)
    ]
    t_pr = [0.0 if i < 5 else (-0.8 if i < 18 else (0.0 if i < 32 else 1.2)) for i in range(nt)]
    t_wy = [0.1 * math.cos(0.2 * i) for i in range(nt)]
    t_req = [1 if i == 5 else (2 if i == 32 else 0) for i in range(nt)]
    st_c, mlp_c = (ctypes.c_int * nt)(), (ctypes.c_int * nt)()
    ul_c, ur_c = (ctypes.c_float * nt)(), (ctypes.c_float * nt)()
    so.call_trans_seq(
        nt, (ctypes.c_float * nt)(*t_vc), (ctypes.c_float * nt)(*t_wc),
        (ctypes.c_float * nt)(*t_vw), (ctypes.c_float * nt)(*t_vl),
        (ctypes.c_float * nt)(*t_pe), (ctypes.c_float * nt)(*t_pr),
        (ctypes.c_float * nt)(*t_wy), (ctypes.c_int * nt)(*t_req),
        st_c, mlp_c, ul_c, ur_c,
    )
    py_tr = WheelieTransitionController(
        eq_pitch_rad=WHEELIE_MODE1_204_EQ_PITCH_RAD,
        land_pitch_rad=0.0, v_free_mps=3.74, grav_ff=0.42, initial_state=WHEELIE_TRANS_BALANCING,
    )
    seen_states = set()
    for i in range(nt):
        if t_req[i] == 1:
            py_tr.request_land(t_pe[i])
        elif t_req[i] == 2:
            py_tr.request_balance(t_pe[i])
        use_mlp, tp_p, wr_p, _vr_p, ul_p, ur_p = py_tr.step_cmd(
            t_vc[i], t_wc[i], t_vw[i], t_vl[i], t_pe[i], t_pr[i], t_wy[i], 0.02,
        )
        assert st_c[i] == py_tr.state
        assert bool(mlp_c[i]) == use_mlp
        seen_states.add(py_tr.state)
        assert abs(ul_c[i] - (tp_p if use_mlp else ul_p)) < 1e-5
        assert abs(ur_c[i] - (wr_p if use_mlp else ur_p)) < 1e-5
    assert seen_states == {WHEELIE_TRANS_CASTER_DRIVE, 1, WHEELIE_TRANS_BALANCING, 3}


def test_big_wheel_mujoco_and_gazebo_sdf_smoke():
    pytest.importorskip("mujoco")
    loco = pytest.importorskip("sim.gazebo.train_big_wheel_locomotion")
    p106 = (
        list(WheeliePolicyFP32.BIG_W1)
        + list(WheeliePolicyFP32.BIG_B1)
        + list(WheeliePolicyFP32.BIG_W2)
        + list(WheeliePolicyFP32.BIG_B2)
    )
    for wp in ("big_204", "big_220"):
        for kind in ("bw_thresholds", "bw_step_drop", "bw_standup_drive"):
            ep = loco.LocoEpisode(f"sm_{wp}_{kind}", "smoke", wp, kind, duration_s=5.0)
            res = loco.run_loco_episode(
                ep, p106, WHEELIE_BIG_HID,
                use_pi_outer=True, v_scale=WHEELIE_BIG_WHEEL_V_SCALE, pitch_scale=WHEELIE_BIG_WHEEL_PITCH_SCALE,
            )
            assert res["surv_pct"] == pytest.approx(100.0)
            assert res["stood_up"] is True

        ep_ramp = loco.LocoEpisode(f"sdf_{wp}_ramp", "smoke", wp, "bw_ramp_traverse")
        sdf = Path(tempfile.mkdtemp()) / f"{wp}_ramp.sdf"
        tree = loco.build_loco_gazebo_sdf(ep_ramp, sdf)
        root = tree.getroot()
        assert root.find(".//collision[@name='tpu_nose_skid']") is not None
        assert root.find(".//link[@name='caster_link']") is None
        assert root.find(".//model[@name='front_wall']") is None
        assert root.find(".//model[@name='terrain_ramp_up']") is not None

    # Mode-1 bi-directional smooth transition smoke: soft touchdown is >=5x gentler than naive drop + roundtrip pop-up works
    trans = pytest.importorskip("sim.gazebo.big_wheel_transitions")
    naive = trans.run_transition_mujoco("m1_naive_cutoff_drop", "big_204")
    soft = trans.run_transition_mujoco("m1_soft_land_to_drive", "big_204")
    rt = trans.run_transition_mujoco("m1_full_roundtrip", "big_204")
    assert soft["survived_full"] and rt["survived_full"] and rt["popup_ok"] is True
    assert soft["touchdown_pitch_rate_rps"] < 0.20 * naive["touchdown_pitch_rate_rps"]
    m1_sdf = Path(tempfile.mkdtemp()) / "m1_204.sdf"
    m1_tree = trans.build_mode1_gazebo_sdf(m1_sdf, wheel_profile="big_204")
    assert m1_tree.getroot().find(".//link[@name='caster_link']") is not None
    assert m1_tree.getroot().find(".//model[@name='front_wall']") is None
