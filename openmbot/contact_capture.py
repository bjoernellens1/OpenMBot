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
F_UP_VALID, F_WHEEL_FRESH, F_CLIPPED, F_EVENT, F_MARK = 1, 2, 4, 8, 16
KINDS = {0: "none", 1: "event", 2: "mark"}
SLOT_STATES = {0: "empty", 1: "filling", 2: "ready"}

RECORD = np.dtype([("t_us", "<i8"), ("a", "<i2", 3), ("g", "<i2", 3), ("cmd_v", "<i2"), ("cmd_w", "<i2"), ("wheel_v", "<i2"),
                   ("wheel_w", "<i2"), ("sonar_mm", "<u2"), ("sonar_age_ms", "<u2"), ("up", "<i2", 3), ("flags", "u1"), ("kind", "u1")])
assert RECORD.itemsize == REC_BYTES

_INFO_HEAD = struct.Struct("<BBBBIIIIIIIIIQ16s")
_SLOT = struct.Struct("<BBHIIII")
INFO_BYTES = _INFO_HEAD.size + 4 * _SLOT.size


class CaptureError(Exception):
    pass


def decode_info(data: bytes) -> dict:
    if len(data) != INFO_BYTES:
        raise CaptureError(f"capture info is {len(data)} bytes, expected {INFO_BYTES}")
    (version, rec_bytes, slots, attached, capacity, records, pre, post, clipped, triggers, trigger_dropped, slot_overwrites, resyncs,
     now_us, sha) = _INFO_HEAD.unpack_from(data)
    if version != 1 or rec_bytes != REC_BYTES or slots != 4:
        raise CaptureError(f"unsupported capture format {version}/{rec_bytes}/{slots}")
    slot_list = []
    for i in range(slots):
        state, kind, count, seq, trigger_index, trigger_pos, trigger_us_low = _SLOT.unpack_from(data, _INFO_HEAD.size + i * _SLOT.size)
        slot_list.append({"slot": i, "state": SLOT_STATES.get(state, state), "kind": KINDS.get(kind, kind), "count": count, "seq": seq,
                          "trigger_index": trigger_index, "trigger_pos": trigger_pos, "trigger_us_low32": trigger_us_low})
    return {"attached": bool(attached), "capacity": capacity, "records": records, "pre": pre, "post": post, "clipped": clipped,
            "triggers": triggers, "trigger_dropped": trigger_dropped, "slot_overwrites": slot_overwrites, "feed_resyncs": resyncs,
            "device_now_us": now_us, "image_sha16": sha.hex(), "slots": slot_list}


def decode_read(data: bytes):
    """Reply of OP_CAP_READ -> (flags, first_index, records ndarray)."""
    if len(data) < 6:
        raise CaptureError("short capture read reply")
    flags, n, first = struct.unpack_from("<BBI", data)
    body = data[6:]
    if len(body) != n * REC_BYTES:
        raise CaptureError(f"capture read: {n} records announced, {len(body)} bytes")
    return flags, first, np.frombuffer(body, dtype=RECORD, count=n).copy()


def read_request(buffer: int, index: int, count: int) -> bytes:
    return struct.pack("<BBIB", OP_CAP_READ, buffer, index, min(count, READ_MAX))


def read_buffer(call, buffer: int, start: int, stop: int, *, stats: dict):
    """Records [start, stop) of one buffer (0 = ring, 1..4 = frozen window). A chunk the writer lapped is skipped and counted."""
    parts = []
    index = start
    while index < stop:
        flags, first, recs = decode_read(call(read_request(buffer, index, min(READ_MAX, stop - index))))
        if flags & R_OVERWRITTEN:
            stats["overwritten_chunks"] += 1
            index += READ_MAX
            continue
        if flags & R_UNAVAILABLE or len(recs) == 0:
            break
        parts.append(recs)
        index += len(recs)
    return np.concatenate(parts) if parts else np.zeros(0, RECORD)


def read_capture(call, *, ring=True, slots=True, ring_headroom=800, clock=time.time):
    """Dump the ring and every ready frozen window. Returns (manifest dict, {"ring": records, "slot0": ...})."""
    host_s = clock()
    info = decode_info(call(bytes((OP_CAP_INFO,))))
    if not info["attached"]:
        raise CaptureError("the robot has no capture storage (no PSRAM or not built with OPENMBOT_CONTACT)")
    stats = {"overwritten_chunks": 0}
    out = {}
    head = info["records"]
    if ring and head:
        start = max(0, head - info["capacity"] + 2 * RING_MARGIN + ring_headroom)   # keep ahead of the writer while we read
        out["ring"] = read_buffer(call, 0, start, head, stats=stats)
        info["ring_first_index"] = start
    if slots:
        for slot in info["slots"]:
            if slot["state"] == "ready":
                out[f"slot{slot['slot']}"] = read_buffer(call, slot["slot"] + 1, 0, slot["count"], stats=stats)
    manifest = dict(info)
    manifest.update({
        "host_read_time_s": host_s,
        # host wall-clock time at which the device clock read 0: align a capture with other logs
        "boot_epoch_host_s": host_s - info["device_now_us"] * 1e-6,
        "sample_rate_hz": _rate(out.get("ring")),
        "clipped_samples_in_ring": int(sum(int(((r["flags"] & F_CLIPPED) != 0).sum()) for r in out.values())),
        "read_overwritten_chunks": stats["overwritten_chunks"],
        "buffers": {name: len(r) for name, r in out.items()},
        "gaps": {name: _gaps(r) for name, r in out.items()},
    })
    return manifest, out


def _rate(recs):
    if recs is None or len(recs) < 3:
        return None
    dt = np.diff(recs["t_us"].astype(np.int64))
    dt = dt[(dt > 0) & (dt < 20000)]
    return float(1e6 / np.median(dt)) if len(dt) else None


def _gaps(recs, limit_us=7500):
    """Intervals between consecutive records longer than limit_us: samples the chip or the driver lost (a drop shows here)."""
    if len(recs) < 2:
        return 0
    return int((np.diff(recs["t_us"].astype(np.int64)) > limit_us).sum())


def request_mark(call):
    call(bytes((OP_CAP_MARK,)))


def to_jsonl_rows(name, recs):
    for r in recs:
        yield {"buffer": name, "t_us": int(r["t_us"]), "a": [int(x) for x in r["a"]], "g": [int(x) for x in r["g"]],
               "cmd_v_mms": int(r["cmd_v"]), "cmd_w_mrads": int(r["cmd_w"]), "wheel_v_mms": int(r["wheel_v"]), "wheel_w_mrads": int(r["wheel_w"]),
               "sonar_mm": int(r["sonar_mm"]), "sonar_age_ms": int(r["sonar_age_ms"]), "up": [int(x) / 16384.0 for x in r["up"]],
               "flags": int(r["flags"]), "kind": KINDS.get(int(r["kind"]), int(r["kind"]))}
