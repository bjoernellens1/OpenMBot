"""Host tests for IMU high-rate ODR/DLPF/ring policy (imu_rate.h), sonar/mBuild low-latency
publishing, and mic/audio integer DSP + 10 ms streaming acoustic features."""
import ctypes
import math
import os
import pathlib
import re
import shutil
import subprocess
import sys

import pytest

ROOT = pathlib.Path(__file__).resolve().parents[1]
CORE = ROOT / "firmware/core"
DRIVERS = CORE / "drivers"


class ImuSample(ctypes.Structure):
    _fields_ = [
        ("stamp_us", ctypes.c_int64),
        ("ax", ctypes.c_int16),
        ("ay", ctypes.c_int16),
        ("az", ctypes.c_int16),
        ("gx", ctypes.c_int16),
        ("gy", ctypes.c_int16),
        ("gz", ctypes.c_int16),
    ]


class MicFeatures(ctypes.Structure):
    _fields_ = [
        ("rms", ctypes.c_uint16),
        ("peak", ctypes.c_uint16),
        ("hf", ctypes.c_uint16),
        ("band", ctypes.c_uint16 * 4),
        ("seq", ctypes.c_uint32),
        ("stamp_us", ctypes.c_int64),
    ]


@pytest.fixture(scope="module")
def imu_lib(tmp_path_factory):
    cc = shutil.which("cc") or shutil.which("gcc")
    if not cc or sys.platform == "win32":
        pytest.skip("needs a POSIX host C compiler")
    tmp = tmp_path_factory.mktemp("imurate")
    (tmp / "shim.c").write_text(
        '#include "imu_rate.h"\n'
        "static imu_sample_ring_t g_ring;\n"
        "int r_valid(int hz) { return imu_rate_valid(hz); }\n"
        "int r_snap(int hz) { return imu_rate_snap_hz(hz); }\n"
        "int r_eff(int hz, unsigned bp) { return imu_rate_effective_hz(hz, (uint8_t)bp); }\n"
        "int r_div(int hz) { return imu_rate_to_smplrt_div((uint16_t)hz); }\n"
        "int r_dlpf(int hz) { return imu_rate_to_dlpf((uint16_t)hz); }\n"
        "int r_period_ns(int hz) { return imu_rate_to_period_ns((uint16_t)hz); }\n"
        "float r_nominal(int hz) { return imu_rate_nominal_hz((uint16_t)hz); }\n"
        "unsigned r_poll(int hz, unsigned bp) { return imu_rate_poll_ms((uint16_t)hz, (uint8_t)bp); }\n"
        "unsigned r_bringup(int hz) { return imu_rate_bringup_wait_ms((uint16_t)hz); }\n"
        "unsigned r_head(int hz) { return imu_rate_head_wait_ms((uint16_t)hz); }\n"
        "unsigned r_burst(unsigned n, int hz) { return imu_rate_burst_wait_ms(n, (uint16_t)hz); }\n"
        "void ring_reset(void) { imu_sample_ring_init(&g_ring); }\n"
        "void ring_push(const openmbot_imu_sample_t *s) { imu_sample_ring_push(&g_ring, s); }\n"
        "unsigned ring_drain(uint32_t *cur, openmbot_imu_sample_t *out, unsigned max_n) {\n"
        "  return (unsigned)imu_sample_ring_drain(&g_ring, cur, out, max_n); }\n"
        "unsigned ring_seq(void) { return g_ring.seq; }\n"
    )
    so = tmp / "imu_rate.so"
    subprocess.run(
        [cc, "-O2", "-shared", "-fPIC", "-std=c99", "-Wall", "-Wextra", "-Werror",
         "-I", str(DRIVERS), "-o", str(so), str(tmp / "shim.c")],
        check=True,
    )
    dll = ctypes.CDLL(str(so))
    dll.r_nominal.restype = ctypes.c_float
    for fn in ("r_poll", "r_bringup", "r_head", "r_burst", "ring_drain", "ring_seq"):
        getattr(dll, fn).restype = ctypes.c_uint
    dll.ring_push.argtypes = [ctypes.POINTER(ImuSample)]
    dll.ring_drain.argtypes = [ctypes.POINTER(ctypes.c_uint32), ctypes.POINTER(ImuSample), ctypes.c_uint]
    return dll


@pytest.fixture(scope="module")
def mic_lib(tmp_path_factory):
    cc = shutil.which("cc") or shutil.which("gcc")
    if not cc or sys.platform == "win32":
        pytest.skip("needs a POSIX host C compiler")
    tmp = tmp_path_factory.mktemp("micfeat")
    (tmp / "shim.c").write_text(
        '#include "audio_synth.h"\n'
        "static audio_mic_feat_state_t g_feat;\n"
        "void f_init(void) { audio_mic_feat_init(&g_feat); }\n"
        "void f_push(const int16_t *s, uint32_t n, int64_t ts) { audio_mic_feat_push(&g_feat, s, n, ts); }\n"
        "void f_get(audio_mic_features_t *out) { *out = g_feat.latest; }\n"
    )
    so = tmp / "mic_feat.so"
    subprocess.run(
        [cc, "-O2", "-shared", "-fPIC", "-std=c11", "-Wall", "-Wextra", "-Werror",
         "-I", str(DRIVERS), str(tmp / "shim.c"), str(DRIVERS / "audio_synth.c"), "-lm", "-o", str(so)],
        check=True,
    )
    dll = ctypes.CDLL(str(so))
    dll.f_push.argtypes = [ctypes.POINTER(ctypes.c_int16), ctypes.c_uint32, ctypes.c_int64]
    dll.f_get.argtypes = [ctypes.POINTER(MicFeatures)]
    return dll


def test_imu_rate_validation_and_burst_capping(imu_lib):
    for hz in (200, 250, 333, 500, 1000):
        assert imu_lib.r_valid(hz) == 1
        assert imu_lib.r_snap(hz) == hz
    for bad in (0, 100, 400, 800, 2000):
        assert imu_lib.r_valid(bad) == 0

    # Byte-wise fallback ALWAYS caps to 200 Hz so 400 kHz I2C never saturates.
    for req in (200, 250, 333, 500, 1000):
        assert imu_lib.r_eff(req, 0) == 200

    # Validated bursts progressively unlock higher ODRs.
    assert imu_lib.r_eff(1000, 1) == 333
    assert imu_lib.r_eff(1000, 2) == 500
    assert imu_lib.r_eff(500, 2) == 500
    assert imu_lib.r_eff(1000, 4) == 1000
    assert imu_lib.r_eff(500, 4) == 500
    assert imu_lib.r_eff(200, 4) == 200


def test_imu_rate_registers_dlpf_and_overflow_safe_waits(imu_lib):
    expected = [
        (200, 4, 3, 5_000_000, 200.0),
        (250, 3, 2, 4_000_000, 250.0),
        (333, 2, 2, 3_000_000, 1000.0 / 3.0),
        (500, 1, 1, 2_000_000, 500.0),
        (1000, 0, 1, 1_000_000, 1000.0),
    ]
    for hz, div, dlpf, period_ns, nom in expected:
        assert imu_lib.r_div(hz) == div
        assert imu_lib.r_dlpf(hz) == dlpf
        assert imu_lib.r_period_ns(hz) == period_ns
        assert abs(imu_lib.r_nominal(hz) - nom) < 0.05
        # Bring-up wait produces <= 1008 bytes (never overflows 1024-byte FIFO).
        wait_ms = imu_lib.r_bringup(hz)
        fifo_bytes = (wait_ms * nom / 1000.0) * 14.0
        assert 14.0 * 4 <= fifo_bytes < 900.0, (hz, wait_ms, fifo_bytes)
        assert imu_lib.r_head(hz) >= 10
        for rung in (1, 2, 4):
            bw = imu_lib.r_burst(rung, hz)
            b_bytes = (bw * nom / 1000.0) * 14.0
            assert b_bytes >= 2 * rung * 14.0
            assert b_bytes < 950.0

    # Poll intervals: 20 ms byte-wise, 10 ms burst (200..500 Hz), 8 ms at 1000 Hz.
    assert imu_lib.r_poll(200, 0) == 20
    assert imu_lib.r_poll(200, 4) == 10
    assert imu_lib.r_poll(500, 4) == 10
    assert imu_lib.r_poll(1000, 4) == 8


def test_imu_sample_ring_order_wrap_and_overrun(imu_lib):
    imu_lib.ring_reset()
    for i in range(10):
        s = ImuSample(1000 * i, i, -i, 2048 + i, i * 2, i * 3, i * 4)
        imu_lib.ring_push(ctypes.byref(s))
    assert imu_lib.ring_seq() == 10

    cur = ctypes.c_uint32(0)
    out = (ImuSample * 16)()
    n = imu_lib.ring_drain(ctypes.byref(cur), out, 6)
    assert n == 6 and cur.value == 6
    assert [out[i].ax for i in range(n)] == [0, 1, 2, 3, 4, 5]
    n2 = imu_lib.ring_drain(ctypes.byref(cur), out, 16)
    assert n2 == 4 and cur.value == 10
    assert [out[i].stamp_us for i in range(n2)] == [6000, 7000, 8000, 9000]
    assert imu_lib.ring_drain(ctypes.byref(cur), out, 16) == 0

    # Push 100 more samples (> 64 capacity): drain skips cleanly to oldest 64 retained.
    for i in range(10, 110):
        s = ImuSample(1000 * i, i, 0, 2048, 0, 0, 0)
        imu_lib.ring_push(ctypes.byref(s))
    big = (ImuSample * 64)()
    n3 = imu_lib.ring_drain(ctypes.byref(cur), big, 64)
    assert n3 == 64 and cur.value == 110
    assert big[0].ax == 46 and big[63].ax == 109


def test_mic_streaming_features_dc_reject_bands_and_impulse(mic_lib):
    mic_lib.f_init()
    n = 160
    # 1. Constant DC offset settles out -> near-zero AC RMS and peak.
    dc_block = (ctypes.c_int16 * n)(*([5000] * n))
    for k in range(12):
        mic_lib.f_push(dc_block, n, 10_000 * (k + 1))
    f_dc = MicFeatures()
    mic_lib.f_get(ctypes.byref(f_dc))
    assert f_dc.seq == 12 and f_dc.stamp_us == 120_000
    assert f_dc.rms == 0 and f_dc.peak < 50

    # 2. Low-frequency 120 Hz sine puts energy mainly in low bands (b0/b1 > b3).
    mic_lib.f_init()
    low = (ctypes.c_int16 * n)(*[int(8000 * math.sin(2 * math.pi * 120 * i / 16000)) for i in range(n)])
    for k in range(4):
        mic_lib.f_push(low, n, 10_000 * (k + 1))
    f_low = MicFeatures()
    mic_lib.f_get(ctypes.byref(f_low))
    assert f_low.rms > 4000
    assert f_low.band[0] + f_low.band[1] > 4 * f_low.band[3]

    # 3. High-frequency 5 kHz burst puts strong energy in high band (b3) and hf transient metric.
    mic_lib.f_init()
    hi = (ctypes.c_int16 * n)(*[int(8000 * math.sin(2 * math.pi * 5000 * i / 16000)) for i in range(n)])
    mic_lib.f_push(hi, n, 50_000)
    f_hi = MicFeatures()
    mic_lib.f_get(ctypes.byref(f_hi))
    assert f_hi.rms > 4500 and f_hi.peak > 7000
    assert f_hi.hf > 6000
    assert f_hi.band[3] > f_hi.band[0] * 4


def test_cmake_imu_odr_validation(tmp_path):
    cmake = shutil.which("cmake")
    if not cmake:
        pytest.skip("cmake not installed")

    def configure(extra_env):
        work = tmp_path / f"cfg_{len(list(tmp_path.iterdir()))}"
        work.mkdir()
        (work / "CMakeLists.txt").write_text(
            "cmake_minimum_required(VERSION 3.16)\n"
            "project(odr_check LANGUAGES NONE)\n"
            "add_library(usermod INTERFACE)\n"
            f'include("{CORE.as_posix()}/micropython.cmake")\n'
            "get_target_property(defs usermod_openmbot_core INTERFACE_COMPILE_DEFINITIONS)\n"
            'file(WRITE "${CMAKE_BINARY_DIR}/out.txt" "${defs}\\n")\n',
            encoding="utf-8",
        )
        env = dict(os.environ)
        for k in ("OPENMBOT_IMU_ODR_HZ", "OPENMBOT_IMU_ACCEL_FS_G", "OPENMBOT_IMPACT_H0", "OPENMBOT_BALL_POLICY", "OPENMBOT_SLAM"):
            env.pop(k, None)
        env.update({"OPENMBOT_MOTION": "1", "OPENMBOT_LINK_TCP": "1"})
        env.update(extra_env)
        subprocess.run([cmake, "-S", str(work), "-B", str(work / "b")], env=env, check=True, capture_output=True, text=True)
        return (work / "b" / "out.txt").read_text(encoding="utf-8")

    assert "OPENMBOT_IMU_ODR_HZ" not in configure({})
    for valid in ("200", "250", "333", "500", "1000"):
        assert f"OPENMBOT_IMU_ODR_HZ={valid}" in configure({"OPENMBOT_IMU_ODR_HZ": valid})
    for bad in ("100", "400", "800", "fast"):
        with pytest.raises(subprocess.CalledProcessError):
            configure({"OPENMBOT_IMU_ODR_HZ": bad})


def test_driver_perf_wiring_and_guards():
    imu_c = (DRIVERS / "imu.c").read_text()
    assert "imu_rate_effective_hz(" in imu_c and "imu_sample_ring_push_batch(" in imu_c
    assert "IMU_WOM_POLL_US" in imu_c and "openmbot_imu_drain(" in imu_c

    mbuild_c = (DRIVERS / "mbuild.c").read_text()
    assert "BUS_PUBLISH_INTERVAL_US" in mbuild_c

    audio_c = (DRIVERS / "audio.c").read_text()
    assert "audio_mic_feat_push(" in audio_c and "openmbot_audio_mic_features(" in audio_c
    assert "rate == AUDIO_RATE" in audio_c

    audio_synth_c = (DRIVERS / "audio_synth.c").read_text()
    assert "attack_step" in audio_synth_c and "audio_mic_feat_push(" in audio_synth_c
    # No per-sample float in audio_mic_feat_push
    body = audio_synth_c[audio_synth_c.index("void audio_mic_feat_push("):]
    assert not re.search(r"\b(float|double|sinf?|cosf?|sqrtf?)\b", body)

    core_c = (CORE / "native_core.c").read_text()
    for sym in ("MP_QSTR_imu_rate", "MP_QSTR_imu_samples", "MP_QSTR_mic_features"):
        assert sym in core_c
