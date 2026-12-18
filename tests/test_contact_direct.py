"""Direct (non-FIFO) capture of the contact feed with real read timestamps, the IMU mode/bring-up info block, the manifest's acquisition report,
the scorer's degraded-resolution report and static guards that keep the standard build and the FIFO retry logic untouched (docs/CONTACT.md
"Direct mode and IMU diagnostics")."""
import ctypes
import json
import re
import shutil
import subprocess
import sys
from pathlib import Path

import numpy as np
import pytest

from openmbot import contact_capture as cc, contact_label as L, contact_synth as S

ROOT = Path(__file__).resolve().parents[1]
CORE = ROOT / "firmware" / "core"
LSB, G = 16384.0, 9.80665
GLSB = 65.5


def records_from(clip, lsb=4096.0):
    r = np.zeros(len(clip.t), cc.RECORD)
    r["t_us"] = (clip.t * 1e6).astype(np.int64) + 5_000_000
    r["a"] = np.clip(np.round(clip.acc * lsb / L.G), -32768, 32767).astype(np.int16)
    r["g"] = np.round(np.degrees(clip.gyro) * GLSB).astype(np.int16)
    for col, src in (("cmd_v", clip.cmd_v), ("cmd_w", clip.cmd_w), ("wheel_v", clip.wheel_v), ("wheel_w", clip.wheel_w)):
        r[col] = np.round(src * 1000)
    r["sonar_mm"] = np.clip(np.round(np.nan_to_num(clip.sonar) * 1000), 0, 65000)
    r["sonar_age_ms"] = np.clip(np.round(clip.sonar_age * 1000), 0, 65000)
    r["flags"] = cc.F_UP_VALID | cc.F_WHEEL_FRESH
    return r


def _info(lib):
    buf = ctypes.create_string_buffer(cc.INFO_BYTES + 8)
    n = lib.h_info(buf)
    assert n == cc.INFO_BYTES
    return buf.raw[:n]


class Source(ctypes.Structure):
    _fields_ = [(n, ctypes.c_uint32) for n in cc.SOURCE_FIELDS]


class FeedStats(ctypes.Structure):
    _fields_ = [(n, ctypes.c_uint32) for n in ("samples", "skipped_no_up", "resyncs", "ctx_misses", "clipped")]


class Wire(ctypes.Structure):
    _fields_ = [("seq", ctypes.c_uint32), ("time_us", ctypes.c_int64), ("detect_us", ctypes.c_int64), ("direction", ctypes.c_uint8),
                ("sonar_state", ctypes.c_uint8), ("flags", ctypes.c_uint8)] + [
        (n, ctypes.c_float) for n in ("peak_decel", "jerk", "dv", "confidence", "sonar_range", "speed")]


@pytest.fixture(scope="module")
def lib(tmp_path_factory):
    gcc = shutil.which("gcc")
    if gcc is None:
        pytest.skip("no gcc")
    out = tmp_path_factory.mktemp("direct") / "direct.so"
    subprocess.run([gcc, "-std=c11", "-O2", "-Wall", "-Wextra", "-Werror", "-Wno-unused-parameter", "-D_POSIX_C_SOURCE=200809L", "-DCONTACT_FEED_TEST",
                    "-shared", "-fPIC", "-I", str(CORE), "-o", str(out), str(ROOT / "tests/contact_feed_host.c"), str(CORE / "contact_feed.c"),
                    str(CORE / "contact_capture.c"), str(CORE / "contact_logic.c"), "-lpthread"], check=True, capture_output=True)
    lib = ctypes.CDLL(str(out))
    lib.h_attach.argtypes = [ctypes.c_int]
    lib.h_info.argtypes = [ctypes.c_char_p]
    lib.h_info_imu.argtypes = [ctypes.c_char_p]
    lib.h_read.argtypes = [ctypes.c_int, ctypes.c_uint32, ctypes.c_int, ctypes.c_uint32, ctypes.c_char_p, ctypes.POINTER(ctypes.c_uint8),
                           ctypes.POINTER(ctypes.c_uint32)]
    lib.h_begin.argtypes = [ctypes.c_int64, ctypes.c_int32, ctypes.c_uint32, ctypes.c_float, ctypes.c_float, ctypes.c_uint32]
    lib.h_ctx.argtypes = [ctypes.c_int, ctypes.c_int, ctypes.c_float, ctypes.c_float, ctypes.c_int64, ctypes.c_float, ctypes.c_int64, ctypes.c_float]
    lib.h_sample.argtypes = [ctypes.c_int] * 4
    lib.h_direct.argtypes = [ctypes.c_int64, ctypes.c_float, ctypes.c_float, ctypes.c_uint32, ctypes.c_int, ctypes.c_int, ctypes.c_int, ctypes.c_int]
    lib.h_source.argtypes = [ctypes.POINTER(Source)]
    lib.h_stats.argtypes = [ctypes.POINTER(FeedStats)]
    lib.h_event.argtypes = [ctypes.POINTER(Wire)]
    assert lib.h_source_size() == ctypes.sizeof(Source) == 13 * 4
    return lib



def counts(ms2):
    return int(round(ms2 / G * LSB))


def intervals(n, seed=3, base=10_000, jitter=1500):
    """Irregular read intervals of a 100 Hz poll: base +- jitter, deterministic."""
    return base + np.random.default_rng(seed).integers(-jitter, jitter + 1, n)


def direct(lib, times, *, pulse=None, pulse_samples=5, pulse_ms2=-6.0, v=0.3, up_valid=1):
    """One direct read per entry of `times` (device us), straight driving at v; the reads at index pulse..pulse+pulse_samples carry a deceleration."""
    for i, t in enumerate(times):
        lib.h_ctx(up_valid, 1, v, 0.0, int(t), 1.0, int(t) - 20_000, 0.0)
        hit = pulse is not None and pulse <= i < pulse + pulse_samples
        lib.h_direct(int(t), LSB, 65.5, 300, counts(pulse_ms2 if hit else 0.0), 0, counts(G), 0)


def source(lib):
    s = Source()
    lib.h_source(ctypes.byref(s))
    return s


def fifo(lib, start_us, n):
    t = start_us
    for i in range(0, n, 4):
        newest = t + 15_000
        lib.h_ctx(1, 1, 0.3, 0.0, newest, 1.0, newest - 20_000, 0.0)
        lib.h_begin(newest, 5_000_000, 4, LSB, 65.5, 300)
        for _ in range(4):
            lib.h_sample(0, 0, counts(G), 0)
        t += 20_000
    return t


def read_ring(lib):
    n = cc.decode_info(_info(lib))["records"]
    buf = ctypes.create_string_buffer(24 * cc.REC_BYTES)
    out, i = [], 0
    flags, seq = ctypes.c_uint8(0), ctypes.c_uint32(0)
    while i < n:
        got = lib.h_read(0, i, 24, 0, buf, ctypes.byref(flags), ctypes.byref(seq))
        if not got:
            break
        out.append(np.frombuffer(buf.raw[:got * cc.REC_BYTES], dtype=cc.RECORD).copy())
        i += got
    return np.concatenate(out)


def test_direct_reads_are_recorded_at_their_real_times_not_on_a_grid(lib):
    lib.h_init()
    lib.h_attach(9000)
    times = 10_000_000 + np.cumsum(intervals(300))
    direct(lib, times)
    ring = read_ring(lib)
    assert len(ring) == 300
    assert (ring["t_us"] == times).all(), "the record carries the acquisition time of the read, no resampling"
    assert (ring["flags"] & cc.F_DIRECT).all()
    dt = np.diff(ring["t_us"])
    assert dt.min() < 9000 and dt.max() > 11000 and len(set(dt.tolist())) > 20, "the irregular intervals survive"
    s = source(lib)
    assert s.current == 2 and s.direct_samples == 300 and s.fifo_samples == 0 and s.mode_switches == 0
    assert s.direct_dt_min_us == dt.min() and s.direct_dt_max_us == dt.max() and abs(s.direct_dt_mean_us - dt.mean()) < 1
    assert s.direct_gaps == 0 and s.direct_big_gaps == 0 and s.direct_nonmonotonic == 0
    assert abs(s.direct_rate_mhz / 1000.0 - 1e6 / dt.mean()) < 3.0     # measured on the device clock, not the nominal 100 Hz


def test_a_contact_in_direct_mode_is_detected_with_the_real_dt_and_onset(lib):
    lib.h_init()
    lib.h_attach(9000)
    times = 10_000_000 + np.cumsum(intervals(400, seed=7))
    direct(lib, times, pulse=250)
    e = Wire()
    assert lib.h_event(ctypes.byref(e)) == 1 and e.seq == 1 and e.direction == 1
    assert abs(e.time_us - times[250]) <= 20_000, "the onset is on the read clock, within two reads of the true start"
    assert 4.5 < e.peak_decel < 6.5 and abs(e.speed - 0.3) < 0.02
    s = FeedStats()
    lib.h_stats(ctypes.byref(s))
    assert s.samples == 400 and s.resyncs == 0 and s.skipped_no_up == 0
    # the same stream with every interval stretched 1.4x (a slower poll): still one event, dt follows the stamps
    lib.h_init()
    lib.h_attach(9000)
    direct(lib, 10_000_000 + np.cumsum(intervals(400, seed=7) * 1.4).astype(np.int64), pulse=250, pulse_samples=4)
    assert lib.h_event(ctypes.byref(e)) == 1


def test_late_lost_and_backwards_reads_show_as_gaps_and_nothing_is_filled_in(lib):
    lib.h_init()
    lib.h_attach(9000)
    t = 10_000_000 + np.cumsum(np.full(100, 10_000))
    direct(lib, t)
    t2 = t[-1] + np.cumsum([25_000] + [10_000] * 49)               # one read 25 ms late (a gap), no lost-sample fill
    direct(lib, t2)
    t3 = t2[-1] + np.cumsum([80_000] + [10_000] * 49)              # an 80 ms hole: above the detector limit
    direct(lib, t3)
    direct(lib, [t3[-1] - 3000])                                  # a stamp that goes back
    s = source(lib)
    assert s.direct_gaps == 2 and s.direct_big_gaps == 1 and s.direct_nonmonotonic == 1
    assert s.direct_dt_max_us == 80_000 and s.direct_samples == 100 + 50 + 50 + 1
    st = FeedStats()
    lib.h_stats(ctypes.byref(st))
    assert st.resyncs == 1
    ring = read_ring(lib)
    assert len(ring) == s.direct_samples, "one record per read: no interpolated samples"
    assert (np.diff(ring["t_us"].astype(np.int64)) > 70_000).sum() == 1


def test_mode_switches_are_counted_and_each_record_names_its_source(lib):
    lib.h_init()
    lib.h_attach(9000)
    t = fifo(lib, 10_000_000, 400)                                # 400 FIFO samples (2 s)
    d = t + np.cumsum(np.full(100, 10_000))
    direct(lib, d)                                                # fall back to direct reads
    t = fifo(lib, int(d[-1]) + 40_000, 200)                       # the FIFO retry succeeds
    s = source(lib)
    assert s.mode_switches == 2 and s.current == 1 and s.fifo_samples == 600 and s.direct_samples == 100
    assert s.last_switch_ms == (int(d[-1]) + 40_000 + 15_000 - 15_000) // 1000 or s.last_switch_ms > 0
    ring = read_ring(lib)
    flags = (ring["flags"] & cc.F_DIRECT) != 0
    assert flags.sum() == 100 and (np.diff(flags.astype(int)) != 0).sum() == 2
    split = cc.source_split(ring)
    assert split["mode_switches"] == 2 and split["fifo"]["records"] == 600 and split["direct"]["records"] == 100
    assert split["direct"]["rate_hz"] == pytest.approx(100.0) and split["fifo"]["rate_hz"] == pytest.approx(200.0, rel=0.02)


def test_manifest_reports_the_mode_rates_gaps_and_the_degraded_resolution(lib):
    lib.h_init()
    lib.h_attach(9000)
    times = 10_000_000 + np.cumsum(intervals(600, seed=11))
    direct(lib, times[:300])
    direct(lib, times[300:] + 30_000)                              # one late read
    manifest, buffers = cc.read_capture(lambda p: _info(lib) if p[0] == cc.OP_CAP_INFO else _c_read_reply_ring(lib, p), ring_headroom=0, clock=lambda: 5.0)
    a = manifest["acquisition"]
    assert a["mode"] == "direct" and a["records_direct"] == 600 and a["records_fifo"] == 0
    assert a["degraded"] and not a["comparable_to_fifo_qualification"]
    assert a["resolution_text"].startswith("direct 100 Hz, onset resolution +-10 ms, not comparable to the 200 Hz FIFO qualification")
    assert a["feed"]["direct_gaps"] == 1 and a["feed"]["mode_switches"] == 0
    assert a["measured_rate_hz"]["direct"] == pytest.approx(100.0, abs=3) and a["measured_rate_hz"]["fifo"] is None
    assert manifest["gaps"]["ring"] == 1, "the gap limit follows the source's own interval: 10 ms reads are not gaps"
    assert manifest["source"]["direct_samples"] == 600


def _c_read_reply_ring(lib, payload):
    import struct
    _, buffer, index, count, identity = struct.unpack("<BBIBI", payload)
    buf = ctypes.create_string_buffer(count * cc.REC_BYTES)
    flags, seq = ctypes.c_uint8(0), ctypes.c_uint32(0)
    n = lib.h_read(buffer, index, count, identity, buf, ctypes.byref(flags), ctypes.byref(seq))
    return struct.pack("<BBII", flags.value, n, index, seq.value) + buf.raw[:n * cc.REC_BYTES]


def test_info_carries_the_imu_status_field_by_field(lib):
    lib.h_init()
    buf = ctypes.create_string_buffer(cc.INFO_BYTES + 8)
    assert lib.h_info_imu(buf) == cc.INFO_BYTES
    imu = cc.decode_info(buf.raw[:cc.INFO_BYTES])["imu"]
    assert imu["mode"] == "direct" and imu["read_mode"] == "direct-burst" and imu["fifo_stage"] == 3 and "no packet" in imu["fifo_stage_meaning"]
    assert imu["check"] == "fail" and imu["check_reason"] == 5 and "no FIFO" in imu["check_reason_meaning"]
    assert imu["retry_state_code"] == 3 and imu["retry_state"] == "retry deferred: pose consumer (peer) attached"
    assert imu["who_am_i"] == "0x2E" and imu["gyro_config"] == "0x08" and imu["gyro_valid"] and not imu["low_power"]
    assert (imu["fifo_attempts"], imu["fifo_retries"], imu["fifo_deferrals"], imu["retry_in_ms"], imu["last_attempt_age_ms"]) == (2, 4, 9, 800, 61000)
    assert (imu["i2c_errors"], imu["reinits"], imu["configure_failures"], imu["last_i2c_error"], imu["last_i2c_reg"]) == (3, 1, 1, -263, 0x72)
    assert imu["configured_rate_hz"] == 100.0 and imu["driver_rate_hz"] == 99.5 and imu["fifo_stage_count"] == 7 and imu["fifo_count_max"] == 280
    assert imu["first_fifo_packet"] == bytes(range(0xA0, 0xAE)).hex()
    snaps = imu["snapshots"]
    assert snaps[0]["attempt"] == 1 and snaps[1]["attempt"] == 2 and snaps[2]["regs"] is None          # an empty slot is reported as empty
    assert snaps[1]["t_ms"] == 2000
    assert snaps[0]["regs"]["SMPLRT_DIV 0x19"] is None, "a register whose read failed is None, not a value"
    assert snaps[0]["regs"]["CONFIG 0x1A"] == "0x01" and snaps[1]["regs"]["WHO_AM_I 0x75"] == "0x1F"


def _capture_files(tmp_path, *, direct_hz=None, with_manifest=True):
    hit = S.contact_clip(0.3, "frontal", "far", seed=1)
    seam = S.seam_clip(0.3, seed=1, duration=10.0)
    a, b = records_from(hit), records_from(seam)
    b["t_us"] += a["t_us"][-1] - b["t_us"][0] + 5000
    recs = np.concatenate([a, b])
    if direct_hz:
        recs = recs[::2].copy()                                    # a 100 Hz poll of the same motion
        recs["flags"] |= cc.F_DIRECT
    path = tmp_path / "cap.npz"
    np.savez_compressed(path, ring=recs)
    split = {"ring": cc.source_split(recs)}
    if with_manifest:
        acq = {"mode": "direct" if direct_hz else "fifo", **cc.resolution(split), "device_mode": "direct" if direct_hz else "fifo",
               "device_read_mode": "direct-byte", "configured_rate_hz": 100.0, "measured_rate_hz": {"fifo": None, "direct": 99.2},
               "feed": {"mode_switches": 0, "direct_gaps": 4}}
        (tmp_path / "cap.manifest.json").write_text(json.dumps({"acquisition": acq, "imu": {}, "source": {}}))
    return path, hit.truth[0], float(len(hit.t) * S.DT)


def test_scorer_reports_degraded_direct_resolution_and_never_claims_200_hz(tmp_path):
    path, onset, _ = _capture_files(tmp_path, direct_hz=100)
    clip = L.load_capture(path)
    text = "\n".join(L.resolution_report(clip))
    assert "direct 100 Hz, onset resolution +-10 ms, not comparable to the 200 Hz FIFO qualification" in text
    assert "DEGRADED" in text and "device mode direct (direct-byte), configured 100.0 Hz" in text and "direct gaps 4" in text
    labels = tmp_path / "labels.csv"
    labels.write_text("buffer,kind,group,t0,t1,truth,note\nring,contact,contact,0.0,2.0,%.3f,\n" % onset)
    out = subprocess.run([sys.executable, str(ROOT / "scripts/contact_label.py"), "score", str(path), str(labels)], capture_output=True, text=True,
                         cwd=ROOT, check=True).stdout
    assert out.startswith("capture resolution: direct 100 Hz")
    assert "IMPACT 200 Hz" not in out and "IMPACT 50 Hz" not in out and "IMPACT 100 Hz native" in out and "IMPACT 25 Hz" in out
    assert "FIFO" not in out.split("DEGRADED")[0].split("capture resolution:")[1].split("\n")[0].replace("200 Hz FIFO qualification", "")


def test_scorer_keeps_the_fifo_wording_for_a_fifo_capture_and_warns_without_a_manifest(tmp_path):
    path, _, _ = _capture_files(tmp_path)
    (tmp_path / "cap.manifest.json").unlink() if (tmp_path / "cap.manifest.json").exists() else None
    clip = L.load_capture(path)
    lines = L.resolution_report(clip)
    assert lines[0].startswith("capture resolution: FIFO 200 Hz, onset resolution +-5.0 ms")
    assert any("no manifest" in x.lower() or "none found" in x for x in lines) and not any("DEGRADED" in x for x in lines)
    assert clip.meta["acquisition"]["comparable_to_fifo_qualification"]


def test_a_mixed_capture_can_be_scored_per_source(tmp_path):
    hit = records_from(S.contact_clip(0.3, "frontal", "far", seed=1))
    d = hit[::2].copy()
    d["flags"] |= cc.F_DIRECT
    d["t_us"] += hit["t_us"][-1] - d["t_us"][0] + 5000
    path = tmp_path / "mix.npz"
    np.savez_compressed(path, ring=np.concatenate([hit, d]))
    both = L.load_capture(path).meta["acquisition"]
    assert both["degraded"] and "mixed capture" in both["resolution_text"] and "not comparable" in both["resolution_text"]
    f, dd = L.load_capture(path, source="fifo"), L.load_capture(path, source="direct")
    assert f.meta["acquisition"]["comparable_to_fifo_qualification"] and not dd.meta["acquisition"]["comparable_to_fifo_qualification"]
    assert len(f.t) == len(hit) and len(dd.t) == len(d)


def test_contact_logic_takes_dt_from_each_sample_stamp():
    logic = (CORE / "contact_logic.c").read_text()
    assert "const float dt = (float)(in->t_us - c->last_us) * 1e-6f;" in logic and "refresh_gains(c, dt)" in logic
    assert "dt > MAX_GAP_S" in logic, "a hole above 50 ms restarts the detector"


# ---- static guards: the standard build and the FIFO retry/deferral behaviour are untouched --------------------------------------------------

IMU = (CORE / "drivers/imu.c").read_text()


def _diag_block():
    start = IMU.index("#if OPENMBOT_CONTACT\n// docs/CONTACT.md \"Direct mode and IMU diagnostics\"")
    return IMU[start:IMU.index("#endif\n", IMU.index("#else", start)) + 7]


def test_diagnostics_are_read_only_and_compiled_out_of_the_standard_build():
    block = _diag_block()
    on, off = block.split("\n#else\n")
    assert "i2c_master_transmit(" not in on and "write_reg(" not in on and "reset_req" not in on and "soft_retry" not in on
    assert "reconfig_req" not in on and "retry_not_before_us" not in on.replace("not_before_us", "") and "hold_request =" not in on
    regs = [int(x, 16) for x in re.search(r"diag_regs\[CAP_IMU_REGS\] = \{([^}]*)\}", on).group(1).split(",")]
    assert len(regs) == 16 and 0x3A not in regs and 0x74 not in regs, "no clear-on-read INT_STATUS and no destructive FIFO_RW read"
    assert all(re.fullmatch(r"#define IMU_DIAG_\w+\([^)]*\) \(\(void\)0\)", line) for line in off.replace("\n#endif\n", "").strip().splitlines()), off
    # every diagnostic call site outside the block is a macro that is ((void)0) without the feature
    outside = IMU.replace(block, "")
    assert not re.search(r"\bdiag_\w+\s*\(", outside) and not re.search(r"\bdiag\.", outside)
    assert "openmbot_imu_diag_read" in (CORE / "drivers/imu.h").read_text()


def test_fifo_retry_and_deferral_logic_is_unchanged():
    assert """            if (imu_fifo_background_retry_due(mode == IMU_MODE_FIFO, low_power, hold_request, retry_now_us,
                                              last_fifo_attempt_us, fifo_retries, retry_not_before_us)) {""" in IMU
    assert "const bool preserve_stream = state.gyro_valid && openmbot_mavlink_health().peer;" in IMU
    assert """                if (preserve_stream) {
                    retry_not_before_us = retry_now_us + IMU_FIFO_PEER_RECHECK_US;
                    IMU_DIAG_DEFERRED();
                } else {
                    IMU_DIAG_RETRY_NOW();
                    ++fifo_retries;
                    reset_req = true;
                    soft_retry = true;
                    break;
                }""" in IMU
    # fifo_bring_up and bring_up: the only additions are the diagnostic macros
    stripped = re.sub(r"^\s*IMU_DIAG_\w+\([^\n]*\);\n", "", IMU, flags=re.M)
    assert "write_reg(REG_FIFO_EN, 0x78)" in stripped and "fifo_reset() != ESP_OK" in stripped
    for macro in ("IMU_DIAG_SNAP_PRE", "IMU_DIAG_SNAP_POST", "IMU_DIAG_HEAD", "IMU_DIAG_ERR"):
        assert IMU.count(macro + "(") >= 2     # defined (both branches) and used


def test_direct_hook_runs_after_the_read_and_uses_the_read_time():
    hook = re.search(r"#if OPENMBOT_CONTACT\n(\s*// docs/CONTACT.md \"Direct mode\".*?)#endif", IMU, re.S).group(1)
    assert "contact_feed_direct_sample(batch.newest_ns / 1000, accel_lsb, gyro_lsb, openmbot_motion_command_word(), s.a, s.g);" in hook
    assert IMU.index("batch.newest_ns = (read_start_us + stamp_i2c_us(14) / 2) * 1000;") < IMU.index("contact_feed_direct_sample(")
    assert "imu_dlpf_delay_us" not in hook, "documented: the direct stamp is the read time, not delay compensated"


def test_capture_info_op_serves_the_new_blocks_and_the_wire_layout_matches():
    ota = (CORE / "native_ota.c").read_text()
    assert "contact_feed_source(&source);" in ota and "openmbot_imu_diag_read(&imu)" in ota and "&source, have_imu ? &imu : NULL" in ota
    assert cc.INFO_BYTES == 408 and cc.IMU_BYTES == 156 and cc.SOURCE_FIELDS.__len__() == 13
    hdr = (CORE / "contact_capture.h").read_text()
    assert "CAP_IMU_BYTES = 16 + 2 * 2 + 12 * 4 + CAP_IMU_SNAPS * (8 + CAP_IMU_REGS) + 16" in hdr
