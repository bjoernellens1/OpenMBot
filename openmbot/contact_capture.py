"""Host side of the raw IMU capture ring (docs/CONTACT.md "Capture"): wire decoding and the batch reader.

The robot (OPENMBOT_CONTACT=1) keeps the last 45 s of raw accelerometer/gyro samples with their device time and the detector's context in a
ring, and freezes [-1 s, +1 s] around every contact event and every host mark in four slots. The authenticated Link/OTA TCP session serves
them only while no motion lease is active (the robot answers "armed" otherwise). `read_capture(call)` takes any callable that sends one
request payload and returns the reply bytes after the status byte (scripts/ota_wifi.Session.call).
"""

import struct
import time

import numpy as np

OP_CAP_INFO, OP_CAP_READ, OP_CAP_MARK = 0x20, 0x21, 0x22
REC_BYTES = 40
READ_MAX = 24
RING_MARGIN = 64
R_OVERWRITTEN, R_UNAVAILABLE = 1, 2
F_UP_VALID, F_WHEEL_FRESH, F_CLIPPED, F_EVENT, F_MARK, F_DIRECT = 1, 2, 4, 8, 16, 32   # F_DIRECT: direct register read, absent = FIFO
KINDS = {0: "none", 1: "event", 2: "mark"}
SLOT_STATES = {0: "empty", 1: "filling", 2: "ready"}

RECORD = np.dtype([("t_us", "<i8"), ("a", "<i2", 3), ("g", "<i2", 3), ("cmd_v", "<i2"), ("cmd_w", "<i2"), ("wheel_v", "<i2"),
                   ("wheel_w", "<i2"), ("sonar_mm", "<u2"), ("sonar_age_ms", "<u2"), ("up", "<i2", 3), ("flags", "u1"), ("kind", "u1")])
assert RECORD.itemsize == REC_BYTES

_INFO_HEAD = struct.Struct("<BBBBIIIIIIIIIQ16s")
_SLOT = struct.Struct("<BBHIIII")
_TIMING = struct.Struct("<IIIIIIIIIiiIII")
TIMING_FIELDS = ("tick_hz", "push_max_ticks", "trigger_last_ticks", "trigger_max_ticks", "copy_max_records", "bursts", "burst_dt_min_us",
                 "burst_dt_max_us", "burst_dt_mean_us", "stamp_err_min_us", "stamp_err_max_us", "stamp_err_abs_mean_us", "samples", "resyncs")
_SOURCE = struct.Struct("<13I")
SOURCE_FIELDS = ("current", "fifo_samples", "direct_samples", "mode_switches", "last_switch_ms", "direct_gaps", "direct_big_gaps",
                 "direct_nonmonotonic", "direct_dt_min_us", "direct_dt_max_us", "direct_dt_mean_us", "direct_rate_mhz", "fifo_rate_mhz")
_IMU8 = struct.Struct("<16B")
_IMU16 = struct.Struct("<HH")
_IMU32 = struct.Struct("<8IiIII")
IMU32_FIELDS = ("fifo_attempts", "fifo_retries", "fifo_deferrals", "retry_in_ms", "last_attempt_age_ms", "i2c_errors", "reinits",
                "configure_failures", "last_i2c_error", "last_i2c_reg", "configured_rate_mhz", "driver_rate_mhz")
_SNAP = struct.Struct("<HHI16s")
IMU_REG_NAMES = ("SMPLRT_DIV 0x19", "CONFIG 0x1A", "GYRO_CONFIG 0x1B", "ACCEL_CONFIG 0x1C", "ACCEL_CONFIG2 0x1D", "GYRO_LP_MODE 0x1E", "FIFO_EN 0x23",
                 "INT_PIN_CFG 0x37", "INT_ENABLE 0x38", "ACCEL_INTEL_CTRL 0x69", "USER_CTRL 0x6A", "PWR_MGMT_1 0x6B", "PWR_MGMT_2 0x6C",
                 "FIFO_COUNT_H 0x72", "FIFO_COUNT_L 0x73", "WHO_AM_I 0x75")
_IMU_HEAD = struct.Struct("<16s")
IMU_BYTES = _IMU8.size + _IMU16.size + _IMU32.size + 3 * _SNAP.size + _IMU_HEAD.size
INFO_BYTES = _INFO_HEAD.size + 4 * _SLOT.size + _TIMING.size + _SOURCE.size + IMU_BYTES
SOURCE_NAMES = {0: "none", 1: "fifo", 2: "direct"}
MODE_NAMES = {0: "none", 1: "fifo", 2: "direct"}
RETRY_STATES = {0: "fifo active, no retry needed", 1: "retry off: low power", 2: "retry off: probe hold", 3: "retry deferred: pose consumer (peer) attached",
                4: "retrying now", 5: "waiting for the retry interval"}
FIFO_STAGES = {0: "FIFO active", 1: "FIFO_EN/USER_CTRL write failed", 2: "FIFO_COUNT read failed", 3: "no packet after the settle time (FIFO_COUNT low)",
               4: "FIFO full right after the reset", 5: "first packet read failed", 6: "first packet not about 1 g in either order"}
CHECK_VERDICTS = {0: "pending", 1: "pass", 2: "fail"}
CHECK_REASONS = {0: "ok", 1: "bad packet", 2: "not continuous", 3: "misaligned count", 4: "I2C error", 5: "no FIFO (driver is not in FIFO mode)"}
NOMINAL_DIRECT_HZ = 100.0
READ_HEADER = 10                       # flags u8, n u8, first index u32, slot identity u32
ATTACH = {0: "capture storage was never attached", 1: "capturing", 2: "no PSRAM for the ring (allocation failed)",
          3: "no PSRAM for the frozen windows (allocation failed)", 4: "ring capacity too small"}


class CaptureError(Exception):
    pass


def decode_info(data: bytes) -> dict:
    if len(data) != INFO_BYTES:
        raise CaptureError(f"capture info is {len(data)} bytes, expected {INFO_BYTES}")
    (version, rec_bytes, slots, attach, capacity, records, pre, post, clipped, triggers, trigger_dropped, slot_overwrites, resyncs,
     now_us, sha) = _INFO_HEAD.unpack_from(data)
    if version != 3 or rec_bytes != REC_BYTES or slots != 4:
        raise CaptureError(f"unsupported capture format {version}/{rec_bytes}/{slots}")
    slot_list = []
    for i in range(slots):
        state, kind, count, seq, trigger_index, trigger_pos, trigger_us_low = _SLOT.unpack_from(data, _INFO_HEAD.size + i * _SLOT.size)
        slot_list.append({"slot": i, "state": SLOT_STATES.get(state, state), "kind": KINDS.get(kind, kind), "count": count, "seq": seq,
                          "trigger_index": trigger_index, "trigger_pos": trigger_pos, "trigger_us_low32": trigger_us_low})
    timing = dict(zip(TIMING_FIELDS, _TIMING.unpack_from(data, _INFO_HEAD.size + 4 * _SLOT.size)))
    off = _INFO_HEAD.size + 4 * _SLOT.size + _TIMING.size
    source = dict(zip(SOURCE_FIELDS, _SOURCE.unpack_from(data, off)))
    off += _SOURCE.size
    imu = decode_imu(data[off:off + IMU_BYTES])
    hz = timing["tick_hz"]
    timing["trigger_max_us"] = timing["trigger_max_ticks"] * 1e6 / hz if hz else None
    timing["trigger_last_us"] = timing["trigger_last_ticks"] * 1e6 / hz if hz else None
    timing["push_max_us"] = timing["push_max_ticks"] * 1e6 / hz if hz else None
    return {"attached": attach == 1, "attach_status": ATTACH.get(attach, f"status {attach}"), "timing": timing, "capacity": capacity, "records": records, "pre": pre, "post": post, "clipped": clipped,
            "triggers": triggers, "trigger_dropped": trigger_dropped, "slot_overwrites": slot_overwrites, "feed_resyncs": resyncs,
            "device_now_us": now_us, "image_sha16": sha.hex(), "slots": slot_list, "source": source, "imu": imu}


def decode_imu(data: bytes) -> dict:
    """The IMU mode / bring-up / retry block of the capture info (drivers/imu.c diag_publish). All register values are raw read-only snapshots."""
    b = _IMU8.unpack_from(data)
    off = _IMU8.size
    stage_count, count_max = _IMU16.unpack_from(data, off)
    off += _IMU16.size
    w = dict(zip(IMU32_FIELDS, _IMU32.unpack_from(data, off)))
    off += _IMU32.size
    snaps = []
    for i in range(3):
        attempt, ok_mask, t_ms, regs = _SNAP.unpack_from(data, off)
        off += _SNAP.size
        snaps.append({"name": ("before_fifo_probe", "after_last_fifo_probe", "after_first_failed_probe")[i], "attempt": attempt, "t_ms": t_ms,
                      "regs": ({n: (f"0x{regs[k]:02X}" if ok_mask >> k & 1 else None) for k, n in enumerate(IMU_REG_NAMES)} if attempt else None)})
    head = _IMU_HEAD.unpack_from(data, off)[0][:14]
    mode, stage, verdict, reason, burst_packets, read_req, gyro_valid, retry, who, gyro_cfg, accel_cfg, low_power, direct_burst, head_valid = b[:14]
    out = {"mode": MODE_NAMES.get(mode, mode), "fifo_stage": stage, "fifo_stage_meaning": FIFO_STAGES.get(stage, stage),
           "check": CHECK_VERDICTS.get(verdict, verdict), "check_reason": reason, "check_reason_meaning": CHECK_REASONS.get(reason, reason),
           "burst_packets": burst_packets, "read_mode_requested": ("auto", "byte", "burst").__getitem__(read_req) if read_req < 3 else read_req,
           "gyro_valid": bool(gyro_valid), "retry_state": RETRY_STATES.get(retry, retry), "retry_state_code": retry, "who_am_i": f"0x{who:02X}",
           "gyro_config": f"0x{gyro_cfg:02X}", "accel_config": f"0x{accel_cfg:02X}", "low_power": bool(low_power),
           "direct_reads_burst": bool(direct_burst), "fifo_stage_count": stage_count, "fifo_count_max": count_max, "snapshots": snaps,
           "first_fifo_packet": head.hex() if head_valid else None, **w}
    out["configured_rate_hz"] = w["configured_rate_mhz"] / 1000.0
    out["driver_rate_hz"] = w["driver_rate_mhz"] / 1000.0
    out["read_mode"] = ("fifo-burst" if burst_packets else "fifo-byte") if mode == 1 else ("direct" + ("-burst" if direct_burst else "-byte") if mode == 2 else "none")
    out["last_i2c_error_hex"] = f"0x{w['last_i2c_error'] & 0xFFFFFFFF:X}" if w["last_i2c_error"] else None
    return out


def decode_read(data: bytes):
    """Reply of OP_CAP_READ -> (flags, first_index, records ndarray, slot identity)."""
    if len(data) < READ_HEADER:
        raise CaptureError("short capture read reply")
    flags, n, first, seq = struct.unpack_from("<BBII", data)
    body = data[READ_HEADER:]
    if len(body) != n * REC_BYTES:
        raise CaptureError(f"capture read: {n} records announced, {len(body)} bytes")
    return flags, first, np.frombuffer(body, dtype=RECORD, count=n).copy(), seq


def read_request(buffer: int, index: int, count: int, identity: int = 0) -> bytes:
    return struct.pack("<BBIBI", OP_CAP_READ, buffer, index, min(count, READ_MAX), identity)


def read_buffer(call, buffer: int, start: int, stop: int, *, stats: dict, identity: int = 0):
    """Records [start, stop) of one buffer (0 = ring, 1..4 = frozen window).

    A ring chunk the writer lapped is skipped and counted. A frozen window is accepted only as a whole: every reply must carry the identity
    (trigger sequence) the export started with, otherwise the window was reused while it was being read; the function returns None then and the
    caller discards the window (nothing from two different windows is ever joined).
    """
    parts = []
    index = start
    while index < stop:
        flags, first, recs, seq = decode_read(call(read_request(buffer, index, min(READ_MAX, stop - index), identity)))
        if buffer != 0 and (seq != identity or flags & R_OVERWRITTEN):
            stats["overwritten_slots"] += 1
            return None
        if flags & R_OVERWRITTEN:
            stats["overwritten_chunks"] += 1
            index += READ_MAX
            continue
        if flags & R_UNAVAILABLE or len(recs) == 0 or first != index:
            if buffer != 0:
                stats["overwritten_slots"] += 1
                return None
            break
        parts.append(recs)
        index += len(recs)
    return np.concatenate(parts) if parts else np.zeros(0, RECORD)


def read_capture(call, *, ring=True, slots=True, ring_headroom=800, clock=time.time):
    """Dump the ring and every ready frozen window. Returns (manifest dict, {"ring": records, "slot0": ...}).

    A window is read between two info requests and kept only if its identity is unchanged at the end and in every chunk."""
    host_s = clock()
    info = decode_info(call(bytes((OP_CAP_INFO,))))
    if not info["attached"]:
        raise CaptureError("the robot cannot capture: " + info["attach_status"])
    stats = {"overwritten_chunks": 0, "overwritten_slots": 0}
    out = {}
    head = info["records"]
    if ring and head:
        start = max(0, head - info["capacity"] + 2 * RING_MARGIN + ring_headroom)   # keep ahead of the writer while we read
        out["ring"] = read_buffer(call, 0, start, head, stats=stats)
        info["ring_first_index"] = start
    discarded = []
    if slots:
        for slot in info["slots"]:
            if slot["state"] != "ready":
                continue
            name = f"slot{slot['slot']}"
            recs = read_buffer(call, slot["slot"] + 1, 0, slot["count"], stats=stats, identity=slot["seq"])
            if recs is not None:                       # the identity must also be unchanged at the end of the export
                after = decode_info(call(bytes((OP_CAP_INFO,))))["slots"][slot["slot"]]
                if after["seq"] != slot["seq"] or after["state"] != "ready":
                    stats["overwritten_slots"] += 1
                    recs = None
            if recs is None:
                discarded.append(name)
            else:
                out[name] = recs
    manifest = dict(info)
    manifest.update({
        "host_read_time_s": host_s,
        # host wall-clock time at which the device clock read 0: align a capture with other logs
        "boot_epoch_host_s": host_s - info["device_now_us"] * 1e-6,
        "sample_rate_hz": _rate(out.get("ring")),                  # median interval of the whole ring; see "acquisition" for the per-source figures
        "clipped_samples_in_ring": int(sum(int(((r["flags"] & F_CLIPPED) != 0).sum()) for r in out.values())),
        "read_overwritten_chunks": stats["overwritten_chunks"],
        "slots_overwritten_during_export": stats["overwritten_slots"],
        "slots_discarded": discarded,
        "buffers": {name: len(r) for name, r in out.items()},
        "gaps": {name: _gaps(r) for name, r in out.items()},
    })
    manifest["acquisition"] = acquisition(info, out)
    return manifest, out


def source_split(recs):
    """Per-source figures of one buffer: records, measured rate (median interval of consecutive same-source records), gaps (an interval above
    1.5 x that source's median, never above a fixed 7.5 ms) and the number of FIFO <-> direct switches inside the buffer."""
    if recs is None or len(recs) == 0:
        return {"fifo": {"records": 0}, "direct": {"records": 0}, "mode_switches": 0}
    direct = (recs["flags"] & F_DIRECT) != 0
    t = recs["t_us"].astype(np.int64)
    out = {}
    for name, sel in (("fifo", ~direct), ("direct", direct)):
        d = {"records": int(sel.sum())}
        same = sel[1:] & sel[:-1]
        dt = np.diff(t)[same]
        dt = dt[dt > 0]
        if len(dt):
            med = float(np.median(dt)) if len(dt) >= 2 else (10000.0 if name == "direct" else 5000.0)   # too few intervals: the nominal period
            d.update({"median_interval_us": med, "interval_max_us": int(dt.max()), "gaps": int((dt > 1.5 * med).sum())})
            if len(dt) >= 2:
                d["rate_hz"] = round(1e6 / med, 2)
        out[name] = d
    out["mode_switches"] = int((direct[1:] != direct[:-1]).sum())
    return out


def acquisition(info, buffers):
    """What resolution this capture really has, from the records' own source flags (authoritative) and the robot's IMU status.

    The records of a direct-mode capture are stamped with the real time of each register read (about every 10 ms with jitter), the FIFO records with
    the burst-reconstructed 200 Hz grid; nothing is resampled. A direct capture is NOT comparable to the 200 Hz FIFO qualification.
    """
    ring = buffers.get("ring")
    pooled = np.concatenate([r for r in buffers.values() if r is not None and len(r)]) if any(len(r) for r in buffers.values()) else None
    split = {name: source_split(r) for name, r in buffers.items()}
    n_direct = int(sum(v["direct"]["records"] for v in split.values()))
    n_fifo = int(sum(v["fifo"]["records"] for v in split.values()))
    imu = info.get("imu", {})
    src = info.get("source", {})
    if n_direct == 0 and n_fifo == 0:
        mode = "none"
    elif n_direct and n_fifo:
        mode = "mixed"
    else:
        mode = "direct" if n_direct else "fifo"
    return {"mode": mode, "records_fifo": n_fifo, "records_direct": n_direct, "per_buffer": split, "device_mode": imu.get("mode"),
            "device_read_mode": imu.get("read_mode"), "configured_rate_hz": imu.get("configured_rate_hz"), "driver_rate_hz": imu.get("driver_rate_hz"),
            "measured_rate_hz": {"fifo": (src.get("fifo_rate_mhz") or 0) / 1000.0 or None, "direct": (src.get("direct_rate_mhz") or 0) / 1000.0 or None},
            "feed": {k: src.get(k) for k in ("current", "mode_switches", "direct_gaps", "direct_big_gaps", "direct_nonmonotonic",
                                             "direct_dt_min_us", "direct_dt_max_us", "direct_dt_mean_us", "last_switch_ms")},
            "stamp_convention": {"fifo": "burst-reconstructed grid, DLPF delay compensated", "direct": "time of the register read (esp_timer), not delay compensated"},
            **resolution(split)}


def resolution(split):
    """Onset resolution of a capture from its per-source rates; the sentence the scorer prints. Pure function of the manifest's per-buffer split."""
    rates = {n: [v[n].get("rate_hz") for v in split.values() if v[n].get("rate_hz")] for n in ("fifo", "direct")}
    direct = float(np.median(rates["direct"])) if rates["direct"] else None
    fifo = float(np.median(rates["fifo"])) if rates["fifo"] else None
    recs = {n: sum(v[n]["records"] for v in split.values()) for n in ("fifo", "direct")}
    if recs["direct"] and not recs["fifo"]:
        half = 1000.0 / direct if direct else None
        text = (f"direct {direct:.0f} Hz, onset resolution +-{half:.0f} ms, not comparable to the 200 Hz FIFO qualification" if direct
                else "direct reads, rate not measurable, not comparable to the 200 Hz FIFO qualification")
        return {"degraded": True, "comparable_to_fifo_qualification": False, "onset_resolution_ms": half, "resolution_text": text}
    if recs["direct"] and recs["fifo"]:
        text = (f"mixed capture: {recs['direct']} direct records ({direct:.0f} Hz) and {recs['fifo']} FIFO records ({fifo:.0f} Hz); score each source separately, "
                "not comparable to the 200 Hz FIFO qualification where direct records are involved" if direct and fifo else
                "mixed direct and FIFO capture; not comparable to the 200 Hz FIFO qualification")
        return {"degraded": True, "comparable_to_fifo_qualification": False, "onset_resolution_ms": 1000.0 / direct if direct else None,
                "resolution_text": text}
    if recs["fifo"]:
        half = 1000.0 / fifo if fifo else None
        return {"degraded": bool(fifo and fifo < 150.0), "comparable_to_fifo_qualification": bool(fifo and fifo >= 150.0),
                "onset_resolution_ms": half, "resolution_text": f"FIFO {fifo:.0f} Hz, onset resolution +-{half:.1f} ms" if fifo else "FIFO, rate not measurable"}
    return {"degraded": True, "comparable_to_fifo_qualification": False, "onset_resolution_ms": None, "resolution_text": "no records"}


def _rate(recs):
    if recs is None or len(recs) < 3:
        return None
    dt = np.diff(recs["t_us"].astype(np.int64))
    dt = dt[(dt > 0) & (dt < 30000)]
    return float(1e6 / np.median(dt)) if len(dt) else None


def _gaps(recs):
    """Intervals above 1.5 x the median interval of their own source (FIFO about 5 ms, direct about 10 ms): samples the chip or the driver lost, or
    reads that were late. A change of source between two records is a mode switch (source_split), not a gap."""
    if len(recs) < 2:
        return 0
    split = source_split(recs)
    return int(split["fifo"].get("gaps", 0) + split["direct"].get("gaps", 0))


def request_mark(call):
    call(bytes((OP_CAP_MARK,)))


def to_jsonl_rows(name, recs):
    for r in recs:
        yield {"buffer": name, "t_us": int(r["t_us"]), "a": [int(x) for x in r["a"]], "g": [int(x) for x in r["g"]],
               "cmd_v_mms": int(r["cmd_v"]), "cmd_w_mrads": int(r["cmd_w"]), "wheel_v_mms": int(r["wheel_v"]), "wheel_w_mrads": int(r["wheel_w"]),
               "sonar_mm": int(r["sonar_mm"]), "sonar_age_ms": int(r["sonar_age_ms"]), "up": [int(x) / 16384.0 for x in r["up"]],
               "flags": int(r["flags"]), "source": "direct" if int(r["flags"]) & F_DIRECT else "fifo", "kind": KINDS.get(int(r["kind"]), int(r["kind"]))}
