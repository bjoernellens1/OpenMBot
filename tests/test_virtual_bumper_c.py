"""Pure host C99 tests for firmware/core/virtual_bumper_logic.h + impact_h0_fp32.c +
impact_h0_weights_default.h and firmware ESP-IDF wiring invariants.

Uses ONLY Python standard library + pytest + host C compiler (-O2 -std=c99 -Wall -Wextra -Werror):
zero ESP-IDF, MuJoCo, or NumPy dependencies so it runs live in GitHub Actions Linux Host tests CI.
"""
from __future__ import annotations

import ctypes
import math
import os
import pathlib
import shutil
import subprocess
import sys
import tempfile

import pytest

ROOT = pathlib.Path(__file__).resolve().parents[1]
CORE = ROOT / "firmware" / "core"
CC = shutil.which("cc") or shutil.which("gcc")

DT_S = 0.005
DT_US = 5000
MASS_KG = 0.50212303
COM_M = (0.020556685, -1.7235548e-5, 0.014440273)
IMU_LEVER_M = (-0.046556685, -0.0019827645, 0.036239727)
INV_INERTIA = (
    (1473.8983, -38.620298, -33.884853),
    (-38.620298, 1032.7654, 1.2743833),
    (-33.884853, 1.2743833, 829.86317),
)
GRAVITY_MPS2 = 9.80665

EVENT_RING = 8
POST_WAIT_SAMPLES = 9
COOLDOWN_SAMPLES = 130
REFRACTORY_SAMPLES = 70

HYP_STATIONARY_OBSTACLE = 0
HYP_MOVING_EXTERNAL_OBJECT = 1
HYP_SUSTAINED_EXTERNAL_PUSH = 2
SLAM_NONE = 0
SLAM_INFLATE_UNCERTAINTY = 1
SLAM_UPDATE_MAP_AND_UNCERTAINTY = 2
SECTOR_FRONT = 0
SECTOR_NONE = 255
HEIGHT_NONE = 0


class ImpactH0Sample(ctypes.Structure):
    _fields_ = [
        ("accel_imu", ctypes.c_float * 3),
        ("gyro", ctypes.c_float * 3),
        ("up", ctypes.c_float * 3),
        ("cmd_v_mps", ctypes.c_float),
        ("cmd_w_rads", ctypes.c_float),
        ("wheel_v_mps", ctypes.c_float),
        ("wheel_w_rads", ctypes.c_float),
        ("acoustic_bands", ctypes.c_float * 4),
        ("imu_valid", ctypes.c_uint8),
        ("encoder_valid", ctypes.c_uint8),
        ("mic_valid", ctypes.c_uint8),
        ("map_valid", ctypes.c_uint8),
    ]


class VirtualBumperEvent(ctypes.Structure):
    _fields_ = [
        ("time_us", ctypes.c_uint64),
        ("seq", ctypes.c_uint32),
        ("bumper_zone", ctypes.c_uint8),
        ("height_band", ctypes.c_uint8),
        ("slam_action", ctypes.c_uint8),
        ("top_hypothesis", ctypes.c_uint8),
        ("trigger_reason", ctypes.c_uint8),
        ("pad", ctypes.c_uint8 * 3),
        ("confidence", ctypes.c_float),
        ("contact_xyz_m", ctypes.c_float * 3),
        ("contact_normal_xy", ctypes.c_float * 2),
        ("impulse_6d", ctypes.c_float * 6),
    ]


class VirtualBumperStats(ctypes.Structure):
    _fields_ = [
        ("seq", ctypes.c_uint32),
        ("samples", ctypes.c_uint32),
        ("triggers", ctypes.c_uint32),
        ("events", ctypes.c_uint32),
        ("static_hits", ctypes.c_uint32),
        ("external_hits", ctypes.c_uint32),
        ("ignored", ctypes.c_uint32),
        ("ring_count", ctypes.c_uint8),
        ("pending_active", ctypes.c_uint8),
        ("pending_countdown", ctypes.c_uint16),
        ("cooldown_remaining", ctypes.c_uint16),
        ("refractory_remaining", ctypes.c_uint16),
    ]


HOST_SHIM_C = """
#include <stdlib.h>
#include "virtual_bumper_logic.h"
#include "impact_h0_weights_default.h"

typedef struct {
    uint32_t seq;
    uint32_t samples;
    uint32_t triggers;
    uint32_t events;
    uint32_t static_hits;
    uint32_t external_hits;
    uint32_t ignored;
    uint8_t ring_count;
    uint8_t pending_active;
    uint16_t pending_countdown;
    uint16_t cooldown_remaining;
    uint16_t refractory_remaining;
} vb_host_stats_t;

void *vb_host_new(void) {
    virtual_bumper_state_t *st = (virtual_bumper_state_t *)calloc(1u, sizeof(virtual_bumper_state_t));
    if (st != NULL) {
        virtual_bumper_init(st, &IMPACT_H04_DEFAULT_MODEL);
    }
    return st;
}

void vb_host_free(void *ptr) {
    free(ptr);
}

void vb_host_reset(void *ptr) {
    virtual_bumper_init((virtual_bumper_state_t *)ptr, &IMPACT_H04_DEFAULT_MODEL);
}

size_t vb_host_state_bytes(void) {
    return sizeof(virtual_bumper_state_t);
}

bool vb_host_step(void *ptr, uint64_t time_us, const impact_h0_sample_t *s, virtual_bumper_event_t *ev) {
    return virtual_bumper_step((virtual_bumper_state_t *)ptr, time_us, s, ev);
}

void vb_host_stats(const void *ptr, vb_host_stats_t *out) {
    const virtual_bumper_state_t *st = (const virtual_bumper_state_t *)ptr;
    out->seq = st->seq;
    out->samples = st->samples;
    out->triggers = st->triggers;
    out->events = st->events;
    out->static_hits = st->static_hits;
    out->external_hits = st->external_hits;
    out->ignored = st->ignored;
    out->ring_count = st->ring_count;
    out->pending_active = st->pending_active;
    out->pending_countdown = st->pending_countdown;
    out->cooldown_remaining = st->cooldown_remaining;
    out->refractory_remaining = st->refractory_remaining;
}

bool vb_host_latest(const void *ptr, virtual_bumper_event_t *out) {
    return virtual_bumper_latest((const virtual_bumper_state_t *)ptr, out);
}

bool vb_host_ring_get(const void *ptr, uint8_t age_index, virtual_bumper_event_t *out) {
    return virtual_bumper_ring_get((const virtual_bumper_state_t *)ptr, age_index, out);
}
"""


@pytest.fixture(scope="module")
def vb_lib():
    if CC is None:
        pytest.skip("no host C compiler")
    if sys.platform == "win32":
        pytest.skip("uses POSIX shared library host harness")
    tmp = pathlib.Path(tempfile.mkdtemp(prefix="vb_host_"))
    shim = tmp / "vb_shim.c"
    so = tmp / "vb_host.so"
    shim.write_text(HOST_SHIM_C, encoding="utf-8")
    subprocess.run(
        [
            CC, "-O2", "-std=c99", "-Wall", "-Wextra", "-Werror",
            "-shared", "-fPIC", "-I", str(CORE),
            str(CORE / "impact_h0_fp32.c"),
            str(shim),
            "-o", str(so), "-lm",
        ],
        check=True,
        timeout=60,
    )
    dll = ctypes.CDLL(str(so))
    dll.vb_host_new.restype = ctypes.c_void_p
    dll.vb_host_free.argtypes = [ctypes.c_void_p]
    dll.vb_host_reset.argtypes = [ctypes.c_void_p]
    dll.vb_host_state_bytes.restype = ctypes.c_size_t
    dll.vb_host_step.argtypes = [
        ctypes.c_void_p,
        ctypes.c_uint64,
        ctypes.POINTER(ImpactH0Sample),
        ctypes.POINTER(VirtualBumperEvent),
    ]
    dll.vb_host_step.restype = ctypes.c_bool
    dll.vb_host_stats.argtypes = [ctypes.c_void_p, ctypes.POINTER(VirtualBumperStats)]
    dll.vb_host_latest.argtypes = [ctypes.c_void_p, ctypes.POINTER(VirtualBumperEvent)]
    dll.vb_host_latest.restype = ctypes.c_bool
    dll.vb_host_ring_get.argtypes = [ctypes.c_void_p, ctypes.c_uint8, ctypes.POINTER(VirtualBumperEvent)]
    dll.vb_host_ring_get.restype = ctypes.c_bool
    return dll


def _cross3(a, b):
    return (
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    )


def _mat3_vec(m, v):
    return (
        m[0][0] * v[0] + m[0][1] * v[1] + m[0][2] * v[2],
        m[1][0] * v[0] + m[1][1] * v[1] + m[1][2] * v[2],
        m[2][0] * v[0] + m[2][1] * v[1] + m[2][2] * v[2],
    )


def _sample(accel=(0.0, 0.0, GRAVITY_MPS2), gyro=(0.0, 0.0, 0.0), cmd_v=0.0, wheel_v=0.0, mic_valid=0):
    return ImpactH0Sample(
        (ctypes.c_float * 3)(*accel),
        (ctypes.c_float * 3)(*gyro),
        (ctypes.c_float * 3)(0.0, 0.0, 1.0),
        float(cmd_v),
        0.0,
        float(wheel_v),
        float(gyro[2]),
        (ctypes.c_float * 4)(0.0, 0.0, 0.0, 0.0),
        1,
        1,
        int(mic_valid),
        0,
    )


def _synth_pulse_samples(
    *,
    contact_pt_m,
    force_body_n,
    n_pre=18,
    pulse_len=4,
    n_post=18,
    v_pre=0.0,
    cmd_v=0.0,
    mic_valid=0,
):
    total = n_pre + pulse_len + n_post
    r_rel = (contact_pt_m[0] - COM_M[0], contact_pt_m[1] - COM_M[1], contact_pt_m[2] - COM_M[2])
    alpha_pk = _mat3_vec(INV_INERTIA, _cross3(r_rel, force_body_n))
    a_com_pk = (force_body_n[0] / MASS_KG, force_body_n[1] / MASS_KG, force_body_n[2] / MASS_KG)

    env = [0.0] * total
    for k in range(n_pre, n_pre + pulse_len):
        if pulse_len <= 6:
            env[k] = math.sin(math.pi * (k - n_pre + 0.5) / pulse_len)
        else:
            env[k] = 1.0

    omega = [(0.0, 0.0, 0.0) for _ in range(total)]
    for k in range(1, total):
        em = 0.5 * (env[k - 1] + env[k])
        omega[k] = tuple(omega[k - 1][i] + alpha_pk[i] * em * DT_S for i in range(3))

    out = []
    v_cur = v_pre
    for k in range(total):
        if k == 0:
            alp = tuple((omega[1][i] - omega[0][i]) / DT_S for i in range(3))
        elif k == total - 1:
            alp = tuple((omega[k][i] - omega[k - 1][i]) / DT_S for i in range(3))
        else:
            alp = tuple((omega[k + 1][i] - omega[k - 1][i]) / (2.0 * DT_S) for i in range(3))
        e = env[k]
        a_com = (a_com_pk[0] * e, a_com_pk[1] * e, a_com_pk[2] * e)
        tang = _cross3(alp, IMU_LEVER_M)
        cent = _cross3(omega[k], _cross3(omega[k], IMU_LEVER_M))
        a_imu = (
            a_com[0] + tang[0] + cent[0],
            a_com[1] + tang[1] + cent[1],
            a_com[2] + GRAVITY_MPS2 + tang[2] + cent[2],
        )
        if k > 0 and e > 0.0:
            v_cur += a_com[0] * DT_S
        out.append(_sample(accel=a_imu, gyro=omega[k], cmd_v=cmd_v, wheel_v=v_cur, mic_valid=mic_valid))
    return out


def test_causal_45ms_post_trigger_countdown_and_static_hit(vb_lib):
    st = vb_lib.vb_host_new()
    try:
        samples = _synth_pulse_samples(
            contact_pt_m=(0.108, 0.0, 0.016),
            force_body_n=(-22.0, 0.0, 0.0),
            n_pre=18,
            pulse_len=4,
            n_post=18,
            v_pre=0.45,
            cmd_v=0.45,
            mic_valid=0,
        )
        trigger_tick = None
        event_tick = None
        ev = VirtualBumperEvent()
        stats = VirtualBumperStats()

        for k, s in enumerate(samples):
            t_us = (k + 1) * DT_US
            fired = vb_lib.vb_host_step(st, t_us, ctypes.byref(s), ctypes.byref(ev))
            vb_lib.vb_host_stats(st, ctypes.byref(stats))
            if trigger_tick is None and stats.triggers == 1:
                trigger_tick = k
                assert not fired, "must NOT emit on the trigger tick itself"
                assert stats.pending_active == 1
                assert stats.pending_countdown == POST_WAIT_SAMPLES
            if fired:
                event_tick = k
                break

        assert trigger_tick is not None
        assert event_tick is not None
        assert event_tick - trigger_tick == POST_WAIT_SAMPLES  # exact 45 ms @ 200 Hz causal wait
        assert stats.events == 1
        assert stats.static_hits == 1
        assert ev.seq == 1
        assert ev.time_us == (event_tick + 1) * DT_US
        assert ev.top_hypothesis == HYP_STATIONARY_OBSTACLE
        assert ev.slam_action == SLAM_UPDATE_MAP_AND_UNCERTAINTY
        assert ev.bumper_zone == SECTOR_FRONT
        assert ev.height_band != HEIGHT_NONE
        assert math.hypot(ev.contact_normal_xy[0], ev.contact_normal_xy[1]) == pytest.approx(1.0, abs=1e-4)
        assert ev.contact_normal_xy[0] > 0.5
        assert ev.confidence >= 0.5
    finally:
        vb_lib.vb_host_free(st)


def test_silent_sustained_push_and_hard_braking_rejection(vb_lib):
    st = vb_lib.vb_host_new()
    try:
        # 1. Silent sustained rear push (mic_valid=0, below impulsive accel threshold 3.2 m/s^2)
        push_samples = _synth_pulse_samples(
            contact_pt_m=(-0.068, 0.0, 0.016),
            force_body_n=(2.4 * MASS_KG, 0.0, 0.0),
            n_pre=10,
            pulse_len=24,
            n_post=16,
            v_pre=0.0,
            cmd_v=0.0,
            mic_valid=0,
        )
        ev = VirtualBumperEvent()
        fired_any = False
        for k, s in enumerate(push_samples):
            if vb_lib.vb_host_step(st, (k + 1) * DT_US, ctypes.byref(s), ctypes.byref(ev)):
                fired_any = True
                break
        stats = VirtualBumperStats()
        vb_lib.vb_host_stats(st, ctypes.byref(stats))
        assert fired_any
        assert stats.events == 1
        assert stats.external_hits == 1
        assert ev.top_hypothesis == HYP_SUSTAINED_EXTERNAL_PUSH
        assert ev.slam_action == SLAM_INFLATE_UNCERTAINTY
        assert ev.bumper_zone != SECTOR_NONE

        # 2. Hard braking negative maneuver -> zero false bumper events
        vb_lib.vb_host_reset(st)
        v = 0.45
        fired_brake = False
        for k in range(60):
            cv = 0.45 if k < 14 else 0.0
            a_x = max(-5.0, (cv - v) / 0.085) if k >= 14 else 0.0
            if k >= 14:
                v = max(0.0, v + a_x * DT_S)
            s = _sample(accel=(a_x, 0.0, GRAVITY_MPS2), gyro=(0.0, 0.0, 0.0), cmd_v=cv, wheel_v=v, mic_valid=0)
            if vb_lib.vb_host_step(st, (k + 1) * DT_US, ctypes.byref(s), ctypes.byref(ev)):
                fired_brake = True
        vb_lib.vb_host_stats(st, ctypes.byref(stats))
        assert not fired_brake
        assert stats.events == 0
    finally:
        vb_lib.vb_host_free(st)


def test_refractory_debounce_and_8_event_ring_wraparound(vb_lib):
    st = vb_lib.vb_host_new()
    try:
        hit_seq = _synth_pulse_samples(
            contact_pt_m=(0.108, 0.0, 0.016),
            force_body_n=(-22.0, 0.0, 0.0),
            n_pre=10,
            pulse_len=4,
            n_post=14,
            v_pre=0.45,
            cmd_v=0.45,
            mic_valid=0,
        )
        quiet = _sample(cmd_v=0.45, wheel_v=0.45, mic_valid=0)
        ev = VirtualBumperEvent()
        stats = VirtualBumperStats()
        tick = 0

        # Trigger first event
        first_fired = False
        for s in hit_seq:
            tick += 1
            if vb_lib.vb_host_step(st, tick * DT_US, ctypes.byref(s), ctypes.byref(ev)):
                first_fired = True
        assert first_fired
        vb_lib.vb_host_stats(st, ctypes.byref(stats))
        assert stats.events == 1

        # Immediate second shock inside refractory/cooldown window MUST be debounced
        debounced_fired = False
        for s in hit_seq:
            tick += 1
            if vb_lib.vb_host_step(st, tick * DT_US, ctypes.byref(s), ctypes.byref(ev)):
                debounced_fired = True
        assert not debounced_fired
        vb_lib.vb_host_stats(st, ctypes.byref(stats))
        assert stats.events == 1

        # Push 9 more well-spaced collisions (total 10 events > 8-slot ring)
        for _ in range(9):
            for _ in range(COOLDOWN_SAMPLES + 10):
                tick += 1
                vb_lib.vb_host_step(st, tick * DT_US, ctypes.byref(quiet), ctypes.byref(ev))
            fired = False
            for s in hit_seq:
                tick += 1
                if vb_lib.vb_host_step(st, tick * DT_US, ctypes.byref(s), ctypes.byref(ev)):
                    fired = True
            assert fired

        vb_lib.vb_host_stats(st, ctypes.byref(stats))
        assert stats.events == 10
        assert stats.seq == 10
        assert stats.ring_count == EVENT_RING

        latest = VirtualBumperEvent()
        assert vb_lib.vb_host_latest(st, ctypes.byref(latest))
        assert latest.seq == 10

        oldest = VirtualBumperEvent()
        assert vb_lib.vb_host_ring_get(st, EVENT_RING - 1, ctypes.byref(oldest))
        assert oldest.seq == 3  # events 1 and 2 overwritten cleanly by wraparound
        assert not vb_lib.vb_host_ring_get(st, EVENT_RING, ctypes.byref(oldest))
    finally:
        vb_lib.vb_host_free(st)


def test_nan_fail_closed_safety(vb_lib):
    st = vb_lib.vb_host_new()
    try:
        hit_seq = _synth_pulse_samples(
            contact_pt_m=(0.108, 0.0, 0.016),
            force_body_n=(-22.0, 0.0, 0.0),
            n_pre=10,
            pulse_len=4,
            n_post=14,
            v_pre=0.45,
            cmd_v=0.45,
            mic_valid=0,
        )
        ev = VirtualBumperEvent()
        stats = VirtualBumperStats()
        # Feed up to trigger, then inject NaN before 45 ms countdown finishes
        for k in range(13):
            vb_lib.vb_host_step(st, (k + 1) * DT_US, ctypes.byref(hit_seq[k]), ctypes.byref(ev))
        bad = _sample(accel=(float("nan"), 0.0, GRAVITY_MPS2))
        assert not vb_lib.vb_host_step(st, 14 * DT_US, ctypes.byref(bad), ctypes.byref(ev))
        vb_lib.vb_host_stats(st, ctypes.byref(stats))
        assert stats.pending_active == 0
        assert stats.events == 0
        assert stats.ignored >= 1

        # Subsequent ticks with faulted ring stay fail-closed
        for k in range(14, len(hit_seq)):
            assert not vb_lib.vb_host_step(st, (k + 1) * DT_US, ctypes.byref(hit_seq[k]), ctypes.byref(ev))
        vb_lib.vb_host_stats(st, ctypes.byref(stats))
        assert stats.events == 0
    finally:
        vb_lib.vb_host_free(st)


def test_esp_idf_psram_allocation_and_opt_in_cmake_invariants(tmp_path):
    vb_c = (CORE / "virtual_bumper.c").read_text(encoding="utf-8")
    assert "MALLOC_CAP_SPIRAM" in vb_c
    assert "heap_caps_calloc" in vb_c
    assert "openmbot_event_postf" in vb_c
    assert "openmbot_virtual_bumper_obj" in vb_c
    # No heap allocation inside the tick step function
    step_body = vb_c.split("openmbot_virtual_bumper_step(", 1)[1].split("read_virtual_bumper(", 1)[0]
    assert "malloc" not in step_body and "calloc" not in step_body

    est_c = (CORE / "estimation.c").read_text(encoding="utf-8")
    assert "#if OPENMBOT_IMPACT_H0" in est_c
    assert "openmbot_virtual_bumper_step(" in est_c
    assert ".mic_valid = 0u" in est_c

    nc_c = (CORE / "native_core.c").read_text(encoding="utf-8")
    assert "#if OPENMBOT_IMPACT_H0" in nc_c
    assert "openmbot_virtual_bumper_start();" in nc_c
    assert "MP_QSTR_virtual_bumper" in nc_c

    cmake = shutil.which("cmake")
    if cmake is None:
        return

    def configure(extra_env):
        work = tmp_path / ("vb_" + ("_".join(f"{k}_{v}" for k, v in sorted(extra_env.items())) or "def"))
        work.mkdir(exist_ok=True)
        (work / "CMakeLists.txt").write_text(
            "cmake_minimum_required(VERSION 3.16)\n"
            "project(t C)\n"
            "add_library(usermod INTERFACE)\n"
            f"include({CORE / 'micropython.cmake'})\n"
            "get_target_property(S usermod_openmbot_core INTERFACE_SOURCES)\n"
            'file(WRITE ${CMAKE_BINARY_DIR}/out.txt "${S}\\n")\n',
            encoding="utf-8",
        )
        env = dict(os.environ)
        env.pop("OPENMBOT_IMPACT_H0", None)
        env.update({"OPENMBOT_MOTION": "1", "OPENMBOT_LINK_TCP": "1"})
        env.update(extra_env)
        subprocess.run([cmake, "-S", str(work), "-B", str(work / "b")], env=env, check=True, capture_output=True, text=True, timeout=60)
        return (work / "b" / "out.txt").read_text(encoding="utf-8")

    # Option A: default firmware build unchanged; OPENMBOT_IMPACT_H0=1 adds virtual_bumper.c + impact_h0_fp32.c
    assert "virtual_bumper.c" not in configure({})
    opt_in = configure({"OPENMBOT_IMPACT_H0": "1"})
    assert "impact_h0_fp32.c" in opt_in and "virtual_bumper.c" in opt_in
