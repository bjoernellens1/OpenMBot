"""Raw IMU capture ring (docs/CONTACT.md "Capture"): ring wraparound, frozen windows, drop counting, export gate and framing."""
import ctypes
import re
import shutil
import subprocess
from pathlib import Path

import numpy as np
import pytest

from openmbot import contact_capture as cc

cc.CAP_SLOTS_ = 4

ROOT = Path(__file__).resolve().parents[1]
CORE = ROOT / "firmware" / "core"


class Stats(ctypes.Structure):
    _fields_ = [(n, ctypes.c_uint32) for n in ("records", "capacity", "clipped", "triggers", "trigger_dropped", "slot_overwrites", "marks")]


@pytest.fixture(scope="module")
def lib(tmp_path_factory):
    gcc = shutil.which("gcc")
    if gcc is None:
        pytest.skip("no gcc")
    out = tmp_path_factory.mktemp("cap") / "cap.so"
    subprocess.run([gcc, "-std=c11", "-O2", "-Wall", "-Wextra", "-Werror", "-D_POSIX_C_SOURCE=200809L", "-DCONTACT_FEED_TEST", "-shared", "-fPIC",
                    "-I", str(CORE), "-o", str(out), str(ROOT / "tests/contact_feed_host.c"), str(CORE / "contact_feed.c"),
                    str(CORE / "contact_capture.c"), str(CORE / "contact_logic.c"), "-lpthread"], check=True, capture_output=True)
    lib = ctypes.CDLL(str(out))
    lib.h_attach.argtypes = [ctypes.c_int]
    lib.h_attach_fail.argtypes = [ctypes.c_int]
    lib.h_capture.argtypes = [ctypes.POINTER(Stats)]
    lib.h_read.argtypes = [ctypes.c_int, ctypes.c_uint32, ctypes.c_int, ctypes.c_uint32, ctypes.c_char_p, ctypes.POINTER(ctypes.c_uint8),
                           ctypes.POINTER(ctypes.c_uint32)]
    lib.h_info.argtypes = [ctypes.c_char_p]
    lib.h_begin.argtypes = [ctypes.c_int64, ctypes.c_int32, ctypes.c_uint32, ctypes.c_float, ctypes.c_float, ctypes.c_uint32]
    lib.h_ctx.argtypes = [ctypes.c_int, ctypes.c_int, ctypes.c_float, ctypes.c_float, ctypes.c_int64, ctypes.c_float, ctypes.c_int64, ctypes.c_float]
    lib.h_sample.argtypes = [ctypes.c_int] * 4
    return lib


def feed(lib, first, n, *, pulse_at=None, a0=lambda i: 0, t0=1_000_000):
    """n samples from absolute sample number `first`: 4 per burst, device time t0 + 5000 * i; a decel pulse (a real contact) at `pulse_at`."""
    for i in range(first, first + n, 4):
        newest = t0 + 5000 * (i + 3)
        lib.h_ctx(1, 1, 0.3, 0.0, newest, 1.0, newest - 10_000, 0.0)
        lib.h_begin(newest, 5_000_000, 4, 16384.0, 65.5, 300)
        for k in range(4):
            j = i + k
            hit = pulse_at is not None and pulse_at <= j < pulse_at + 8
            lib.h_sample(-9000 if hit else a0(j), 0, 16384, j % 7)


def read(lib, buffer, index, n, expect=None):
    """(flags, records); for a window `expect` defaults to the identity the info reports now."""
    if expect is None:
        expect = cc.decode_info(_info(lib))["slots"][buffer - 1]["seq"] if 1 <= buffer <= cc.CAP_SLOTS_ else 0
    buf = ctypes.create_string_buffer(n * cc.REC_BYTES)
    flags = ctypes.c_uint8(0)
    seq = ctypes.c_uint32(0)
    got = lib.h_read(buffer, index, n, expect, buf, ctypes.byref(flags), ctypes.byref(seq))
    return flags.value, np.frombuffer(buf.raw[:got * cc.REC_BYTES], dtype=cc.RECORD).copy()


def stats(lib):
    s = Stats()
    lib.h_capture(ctypes.byref(s))
    return s


def test_ring_wraps_and_old_records_report_overwritten(lib):
    lib.h_init()
    lib.h_attach(400)
    feed(lib, 0, 1000)
    s = stats(lib)
    assert s.records == 1000 and s.capacity == 400
    flags, recs = read(lib, 0, 700, 24)
    assert flags == 0 and len(recs) == 24
    assert recs["g"][:, 2].tolist() == [(700 + k) % 7 for k in range(24)]            # the gyro z the feed wrote: raw counts survive the wrap
    assert np.all(np.diff(recs["t_us"]) == 5000)
    assert recs["a"][0, 2] == 16384 and recs["up"][0, 2] == 16384 and recs["cmd_v"][0] == 300 and recs["wheel_v"][0] == 300
    assert recs["sonar_mm"][0] == 1000 and recs["flags"][0] & cc.F_UP_VALID and recs["flags"][0] & cc.F_WHEEL_FRESH
    assert read(lib, 0, 100, 24)[0] == cc.R_OVERWRITTEN
    flags, none = read(lib, 0, 1000, 24)
    assert flags == 0 and len(none) == 0                                                 # nothing at or beyond the head
    flags, tail = read(lib, 0, 990, 24)
    assert len(tail) == 10                                                               # clipped to the head


def test_event_freezes_a_window_around_the_contact(lib):
    lib.h_init()
    lib.h_attach(2000)
    feed(lib, 0, 760, pulse_at=500)                                                      # contact detected ~3 samples into the pulse
    s = stats(lib)
    assert s.triggers == 1 and s.trigger_dropped == 0
    info = cc.decode_info(_info(lib))
    slot = info["slots"][0]
    assert slot["state"] == "ready" and slot["kind"] == "event" and slot["count"] == 400 and slot["trigger_pos"] == 199
    flags, win = read(lib, 1, 0, 24)
    parts = [win]
    for index in range(24, 400, 24):
        parts.append(read(lib, 1, index, 24)[1])
    win = np.concatenate(parts)
    assert len(win) == 400 and np.all(np.diff(win["t_us"]) == 5000)
    assert win["flags"][199] & cc.F_EVENT and win["kind"][199] == 1 and win["flags"][:199].max() & cc.F_EVENT == 0
    assert slot["trigger_index"] == 500 + 2 + 0 or abs(slot["trigger_index"] - 503) <= 4
    # the window is a copy: it survives the ring being overwritten
    feed(lib, 760, 4000)
    again = np.concatenate([read(lib, 1, i, 24)[1] for i in range(0, 400, 24)])
    assert np.array_equal(again, win)


def test_marks_slot_rotation_and_dropped_triggers_are_counted(lib):
    lib.h_init()
    lib.h_attach(2000)
    feed(lib, 0, 300)
    lib.h_mark()
    feed(lib, 300, 8)
    lib.h_mark()                                                                          # still filling: no window of its own
    feed(lib, 308, 500)
    s = stats(lib)
    assert (s.marks, s.triggers, s.trigger_dropped, s.slot_overwrites) == (2, 2, 1, 0)
    info = cc.decode_info(_info(lib))
    assert [x["state"] for x in info["slots"]] == ["ready", "empty", "empty", "empty"] and info["slots"][0]["kind"] == "mark"
    win = np.concatenate([read(lib, 1, i, 24)[1] for i in range(0, 400, 24)])
    assert (win["flags"] & cc.F_MARK).astype(bool).sum() == 2
    t = 700
    for _ in range(5):                                                                    # more marks than slots: the oldest is overwritten
        lib.h_mark()
        feed(lib, t, 420)
        t += 420
    s = stats(lib)
    assert s.slot_overwrites == 2 and s.trigger_dropped == 1


def test_unavailable_buffers_are_reported(lib):
    lib.h_init()
    lib.h_attach(2000)
    feed(lib, 0, 40)
    assert read(lib, 1, 0, 24)[0] == cc.R_UNAVAILABLE and read(lib, 9, 0, 24)[0] == cc.R_UNAVAILABLE
    lib.h_init()                                                                          # nothing attached
    assert read(lib, 0, 0, 24)[0] == cc.R_UNAVAILABLE


def _c_read_reply(lib, payload):
    """What the firmware's OP_CAP_READ handler returns for `payload` (header: flags, n, index, slot identity)."""
    import struct
    op, buffer, index, count, identity = struct.unpack("<BBIBI", payload)
    assert op == cc.OP_CAP_READ and count <= cc.READ_MAX
    buf = ctypes.create_string_buffer(count * cc.REC_BYTES)
    flags = ctypes.c_uint8(0)
    seq = ctypes.c_uint32(0)
    n = lib.h_read(buffer, index, count, identity, buf, ctypes.byref(flags), ctypes.byref(seq))
    return struct.pack("<BBII", flags.value, n, index, seq.value) + buf.raw[:n * cc.REC_BYTES]


def _info(lib):
    buf = ctypes.create_string_buffer(cc.INFO_BYTES + 8)
    n = lib.h_info(buf)
    assert n == cc.INFO_BYTES
    return buf.raw[:n]


def test_batch_reader_round_trip_against_the_c_ring(lib):
    lib.h_init()
    lib.h_attach(2000)
    feed(lib, 0, 800, pulse_at=500)

    def call(payload):
        if payload[0] == cc.OP_CAP_INFO:
            return _info(lib)
        return _c_read_reply(lib, payload)

    manifest, buffers = cc.read_capture(call, ring_headroom=0, clock=lambda: 1000.0)
    assert set(buffers) == {"ring", "slot0"} and len(buffers["slot0"]) == 400
    assert manifest["buffers"]["ring"] == len(buffers["ring"]) > 700 and manifest["sample_rate_hz"] == pytest.approx(200.0)
    assert manifest["image_sha16"] == bytes(range(1, 17)).hex() and manifest["feed_resyncs"] == 0 and manifest["gaps"]["ring"] == 0
    assert manifest["boot_epoch_host_s"] == pytest.approx(1000.0 - 123.456789) and manifest["clipped_samples_in_ring"] == 0
    assert manifest["read_overwritten_chunks"] == 0


def test_direct_capture_preserves_poll_timestamps_and_flags_missed_intervals(lib):
    lib.h_init()
    lib.h_attach(2000)
    stamps = [1_000_000, 1_009_800, 1_020_000, 1_040_000, 1_050_000]
    for stamp in stamps:
        lib.h_begin(stamp, 0, 1, 16384.0, 65.5, 0)
        lib.h_sample(0, 0, 16384, 0)
    lib.h_begin(1_060_000, 5_000_000, 2, 16384.0, 65.5, 0)
    lib.h_sample(0, 0, 16384, 0)
    lib.h_sample(0, 0, 16384, 0)

    def call(payload):
        return _info(lib) if payload[0] == cc.OP_CAP_INFO else _c_read_reply(lib, payload)

    manifest, buffers = cc.read_capture(call, ring_headroom=0)
    assert buffers["ring"]["t_us"].tolist() == stamps + [1_055_000, 1_060_000]
    assert manifest["direct_samples"]["ring"] == 5
    assert manifest["source_switches"]["ring"] == 1
    assert manifest["gaps"]["ring"] == 1
    assert manifest["feed_resyncs"] == 1


def test_decoder_rejects_a_malformed_blob():
    with pytest.raises(cc.CaptureError):
        cc.decode_info(b"\x00" * 10)
    with pytest.raises(cc.CaptureError):
        cc.decode_read(b"\x00\x02\x00\x00\x00\x00\x01\x00\x00\x00" + b"\x00" * 39)
    flags, first, recs, seq = cc.decode_read(b"\x00\x00\x07\x00\x00\x00\x09\x00\x00\x00")
    assert (flags, first, len(recs), seq) == (0, 7, 0, 9)


# -- export gate ---------------------------------------------------------------------------------------------------------------------
def test_export_is_refused_while_armed_or_driving(lib):
    assert lib.h_allowed(0, 0) == 1
    assert lib.h_allowed(1, 0) == 0 and lib.h_allowed(0, 1) == 0 and lib.h_allowed(1, 1) == 0


def _ota_capture_handler():
    text = re.sub(r"//[^\n]*", "", (CORE / "native_ota.c").read_text())
    return text[text.index("static uint8_t handle_capture"):text.index("static uint8_t handle(const uint8_t")]


def test_ota_ops_check_the_gate_before_serving_anything():
    body = _ota_capture_handler()
    gate = body.index("contact_capture_export_allowed(")
    assert body.index("OP_CAP_MARK") < gate                    # a mark is O(1) and allowed any time
    for call in ("contact_capture_info(", "contact_capture_read("):
        assert body.index(call) > gate
    assert "return ST_ARMED" in body[gate:gate + 200]
    mark = body[body.index("OP_CAP_MARK"):gate]
    assert mark.index("length != 1") < mark.index("contact_capture_request_mark()")      # the length is validated before the flag is set
    assert "length != 11" in body and "expect" in body                                   # a window read names the identity it expects
    full = (CORE / "native_ota.c").read_text()
    assert re.search(r"case OP_CAP_READ:.*?ota\.phase == PHASE_IDLE \? handle_capture", full, re.S)
    assert "CAP_READ_MIN_US" in body                           # rate limit
    # nothing of the feature outside the flag in the default build
    code = full
    depth, kept = [], []
    for line in code.splitlines():
        s = line.strip()
        if re.match(r"#\s*if", s):
            depth.append(bool(re.match(r"#\s*if\s+OPENMBOT_CONTACT\b", s)))
        elif re.match(r"#\s*endif", s) and depth:
            depth.pop()
        elif not any(depth) and re.search(r"CAP_|contact", line):
            kept.append(line)
    assert not kept, kept


def test_producer_path_has_no_blocking_call_or_allocation():
    src = re.sub(r"//[^\n]*|/\*.*?\*/", "", (CORE / "contact_capture.c").read_text(), flags=re.S)
    push = src[src.index("void contact_capture_push"):src.index("static void put32")]
    freeze = src[src.index("static void freeze_begin"):src.index("void contact_capture_push")]
    forbidden = r"\b(malloc|calloc|free|heap_caps\w*|printf\w*|ESP_LOG\w*|vTask\w*|xQueue\w*|xSemaphore\w*|portENTER\w*|usleep|memcpy|memmove|memset|esp_timer\w*)\s*\("
    assert not re.search(forbidden, push + freeze)
    assert not re.search(r"\b(while|do)\b", push + freeze) and freeze.count("for (") == 0     # a trigger copies nothing
    assert push.count("for (") == 1 and "CAP_COPY_PER_SAMPLE" in push
    assert sorted(re.findall(r'#include\s+[<"]([^>"]+)[>"]', src)) == ["contact_capture.h", "string.h"]
    assert not re.search(r"\bfor\s*\(", push) or push.count("for (") == 1                          # only the bounded slice copy


# -- review fixes ----------------------------------------------------------------------------------------------------------------------
def test_a_trigger_costs_the_imu_task_a_bounded_slice_not_a_bulk_copy(lib):
    lib.h_init()
    lib.h_attach(2000)
    feed(lib, 0, 300, pulse_at=250)
    feed(lib, 300, 200)
    lib.h_mark()
    feed(lib, 500, 1000)
    info = cc.decode_info(_info(lib))
    t = info["timing"]
    assert 0 < t["copy_max_records"] <= 8                                # CAP_COPY_PER_SAMPLE: 200 pre-trigger records spread over 25 samples
    assert t["trigger_max_ticks"] > 0 and t["trigger_last_ticks"] > 0 and t["push_max_ticks"] >= t["trigger_max_ticks"]
    assert t["tick_hz"] == 1_000_000_000 and info["slots"][0]["state"] == "ready" and info["slots"][1]["state"] == "ready"
    for slot in (1, 2):                                                  # the sliced copy still yields the full, contiguous window
        win = np.concatenate([read(lib, slot, i, 24)[1] for i in range(0, 400, 24)])
        assert len(win) == 400 and np.all(np.diff(win["t_us"]) == 5000)


def test_burst_timing_evidence_is_published(lib):
    lib.h_init()
    lib.h_attach(2000)
    feed(lib, 0, 800)
    t = cc.decode_info(_info(lib))["timing"]
    assert t["bursts"] == 199 and t["burst_dt_min_us"] == t["burst_dt_max_us"] == t["burst_dt_mean_us"] == 20000
    assert t["stamp_err_min_us"] == t["stamp_err_max_us"] == 0 and t["samples"] == 800 and t["resyncs"] == 0


def test_attach_failures_leave_the_capture_cleanly_detached(lib):
    for which, text in ((1, "ring"), (2, "windows"), (3, "capacity")):
        status = lib.h_attach_fail(which)
        assert status == {1: 2, 2: 3, 3: 4}[which]
        feed(lib, 0, 40)                                                 # the producer path is a no-op, no NULL arithmetic
        assert read(lib, 0, 0, 24)[0] == cc.R_UNAVAILABLE
        info = cc.decode_info(_info(lib))
        assert not info["attached"] and text in info["attach_status"]
        with pytest.raises(cc.CaptureError, match=text):
            cc.read_capture(lambda p: _info(lib))


def _window_reply(seq, n, t0_us, index, first=0):
    import struct
    recs = np.zeros(n, cc.RECORD)
    recs["t_us"] = t0_us + np.arange(n) * 5000
    return struct.pack("<BBII", 0, n, first, seq) + recs.tobytes()


def _fake_info(seq, count=40):
    import struct
    head = struct.pack("<BBBBIIIIIIIIIQ16s", 2, 40, 4, 1, 9000, 5000, 200, 200, 0, 1, 0, 0, 0, 1_000_000, bytes(16))
    slots = struct.pack("<BBHIIII", 2, 1, count, seq, 100, 19, 0) + struct.pack("<BBHIIII", 0, 0, 0, 0, 0, 0, 0) * 3
    return head + slots + struct.pack("<IIIIIIIIIiiIII", *([0] * 14))


def test_a_recycled_slot_between_chunks_is_discarded_not_spliced():
    """24 + 16 records: the second chunk comes from a recycled slot (other identity, stamped 10 s later)."""
    replies = iter([_window_reply(7, 24, 1_000_000, 0), _window_reply(8, 16, 11_000_000, 24, first=24)])

    def call(payload):
        return _fake_info(7) if payload[0] == cc.OP_CAP_INFO else next(replies)
    manifest, buffers = cc.read_capture(call, ring=False)
    assert "slot0" not in buffers and manifest["slots_discarded"] == ["slot0"]
    assert manifest["slots_overwritten_during_export"] == 1 and manifest["read_overwritten_chunks"] == 0


def test_a_window_whose_identity_changed_by_the_end_is_discarded():
    replies = iter([_window_reply(7, 24, 1_000_000, 0), _window_reply(7, 16, 1_120_000, 24, first=24)])
    infos = iter([_fake_info(7), _fake_info(9)])                          # the slot was recycled right after the last chunk

    def call(payload):
        return next(infos) if payload[0] == cc.OP_CAP_INFO else next(replies)
    manifest, buffers = cc.read_capture(call, ring=False)
    assert "slot0" not in buffers and manifest["slots_overwritten_during_export"] == 1


def test_same_identity_with_a_timestamp_jump_is_kept_and_flagged_as_a_gap():
    replies = iter([_window_reply(7, 24, 1_000_000, 0), _window_reply(7, 16, 11_000_000, 24, first=24)])
    infos = iter([_fake_info(7), _fake_info(7)])

    def call(payload):
        return next(infos) if payload[0] == cc.OP_CAP_INFO else next(replies)
    manifest, buffers = cc.read_capture(call, ring=False)
    assert len(buffers["slot0"]) == 40 and manifest["gaps"]["slot0"] == 1 and manifest["slots_overwritten_during_export"] == 0


def test_a_slot_recycled_during_a_real_export_is_discarded(lib):
    lib.h_init()
    lib.h_attach(2000)
    feed(lib, 0, 300)
    lib.h_mark()
    feed(lib, 300, 500)
    state = {"reads": 0, "t": 800}

    def call(payload):
        if payload[0] == cc.OP_CAP_INFO:
            return _info(lib)
        reply = _c_read_reply(lib, payload)
        state["reads"] += 1
        if state["reads"] == 3:                                          # the robot keeps running: four more marks recycle every window
            for _ in range(4):
                lib.h_mark()
                feed(lib, state["t"], 420)
                state["t"] += 420
        return reply
    manifest, buffers = cc.read_capture(call, ring=False)
    assert "slot0" not in buffers and manifest["slots_overwritten_during_export"] >= 1
