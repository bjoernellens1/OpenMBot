"""Synchronized multi-sensor session file (`.omsession`) and its loader (docs/FUSION.md).

One append-only file per recording. It stores what arrived, unprocessed, together with the host receipt
time of every record, plus the host-to-device clock fit, so the loader can put every stream on the one
device time base (`esp_timer` microseconds, docs/TIMING.md) after the fact, with the best clock fit of the
whole session instead of the one known at the time.

    magic  b"OMSESS1\\n"
    record tag u8 | length u32 LE | payload
      1 META     JSON (what/who/how: label, host, protocol, audio format, ...)
      2 MAVLINK  f64 host_s | one MAVLink 2 datagram exactly as received (all robot streams)
      3 EVENT    JSON {"t": host_s, "kind": "label"|"command"|"segment"|"clock"|"note", ...}
      4 AUDIO    f64 host_s | f64 device_us (NaN: unknown) | u32 first sample index | s16le mono PCM
      5 END      JSON (counters); absent when the recorder died, the rest of the file is still valid

`host_s` is the recorder's monotonic clock; the same clock is used by the clock fit, so no wall-clock
assumption is made (the wall time of the start is in META). Records are flushed every second, so a
crash loses at most one second. Writing needs only the standard library; `load_session` needs numpy and,
for the MAVLink records, pymavlink.
"""
from __future__ import annotations

import json
import math
import struct
import threading
import time

MAGIC = b"OMSESS1\n"
META, MAVLINK, EVENT, AUDIO, END = 1, 2, 3, 4, 5
_HEAD = struct.Struct("<BI")
_AUDIO_HEAD = struct.Struct("<ddI")
FORMAT = "openmbot-session/1"


class SessionWriter:
    """Thread-safe appender. Use as a context manager; `close()` writes the END record."""

    def __init__(self, path, meta=None, *, clock=time.monotonic, flush_s=1.0):
        self._f = open(path, "wb")
        self._lock = threading.Lock()
        self._clock = clock
        self._flush_s = flush_s
        self._last_flush = self._start = clock()
        self._audio_samples = 0
        self.counts = {"mavlink": 0, "event": 0, "audio_chunks": 0}
        self._f.write(MAGIC)
        info = {"format": FORMAT, "wall_time": time.time(), "host_start_s": clock(), "audio_rate": 16000}
        info.update(meta or {})
        self._record(META, json.dumps(info).encode())

    def _record(self, tag, payload):
        with self._lock:
            self._f.write(_HEAD.pack(tag, len(payload)) + payload)
            now = self._clock()
            if now - self._last_flush >= self._flush_s:
                self._f.flush()
                self._last_flush = now

    def add_mavlink(self, datagram, host_s):
        self._record(MAVLINK, struct.pack("<d", host_s) + bytes(datagram))
        self.counts["mavlink"] += 1

    def add_event(self, kind, host_s=None, **fields):
        fields.update(kind=kind, t=self._clock() if host_s is None else host_s)
        self._record(EVENT, json.dumps(fields).encode())
        self.counts["event"] += 1

    def add_audio(self, pcm, device_us=None, host_s=None, first_index=None):
        """Append a chunk of s16le mono samples. `device_us` is the device time of its FIRST sample."""
        if len(pcm) % 2:
            raise ValueError("PCM must be whole s16le samples")
        index = self._audio_samples if first_index is None else first_index
        self._record(AUDIO, _AUDIO_HEAD.pack(self._clock() if host_s is None else host_s,
                                             math.nan if device_us is None else float(device_us), index) + bytes(pcm))
        self._audio_samples = max(self._audio_samples, index + len(pcm) // 2)
        self.counts["audio_chunks"] += 1

    def close(self):
        with self._lock:
            if self._f.closed:
                return
            payload = json.dumps(dict(self.counts, duration_s=self._clock() - self._start)).encode()
            self._f.write(_HEAD.pack(END, len(payload)) + payload)
            self._f.close()

    def __enter__(self):
        return self

    def __exit__(self, *_):
        self.close()


def read_records(path):
    """Yield (tag, payload) until the end of the file; a truncated last record is ignored."""
    with open(path, "rb") as f:
        if f.read(len(MAGIC)) != MAGIC:
            raise ValueError("not an openmbot session file")
        while True:
            head = f.read(_HEAD.size)
            if len(head) < _HEAD.size:
                return
            tag, size = _HEAD.unpack(head)
            payload = f.read(size)
            if len(payload) < size:
                return
            yield tag, payload


class _ClockMap:
    """Host monotonic seconds -> device microseconds from the last 'clock' event (docs/TIMING.md fit)."""

    def __init__(self, events):
        fits = [e for e in events if e["kind"] == "clock"]
        self.fit = fits[-1] if fits else None

    def to_device_us(self, host_s):
        if self.fit is None:
            return math.nan
        offset = self.fit["offset_s"] + self.fit.get("drift", 0.0) * (host_s - self.fit["ref_s"])
        return (host_s + offset) * 1e6


def load_session(path):
    """Read a session file into `SessionData` (sensor_features) on the device clock.

    Axes: SCALED_IMU is FRD (the robot's convention); `SessionData` uses the chip frame (x forward,
    y left, z up, so +1 g on z at rest), the one the features assume. Wheel distances are taken as
    forward positive on both wheels (WHEEL_DISTANCE in docs/MAVLINK.md).
    """
    import numpy as np

    from .sensor_features import SessionData

    meta, events, datagrams, chunks, end = {}, [], [], [], None
    for tag, payload in read_records(path):
        if tag == META:
            meta = json.loads(payload)
        elif tag == MAVLINK:
            datagrams.append((struct.unpack_from("<d", payload)[0], payload[8:]))
        elif tag == EVENT:
            events.append(json.loads(payload))
        elif tag == AUDIO:
            host_s, device_us, index = _AUDIO_HEAD.unpack_from(payload)
            chunks.append((host_s, device_us, index, payload[_AUDIO_HEAD.size:]))
        elif tag == END:
            end = json.loads(payload)
    clock = _ClockMap(events)
    data = SessionData(meta=dict(meta, end=end, clock_fit=clock.fit))
    _decode_mavlink(data, datagrams, np)
    _decode_audio(data, chunks, clock, meta, np)
    cmd = [e for e in events if e["kind"] == "command"]
    data.cmd_t_us = np.array([clock.to_device_us(e["t"]) for e in cmd])
    data.cmd_v = np.array([e["v"] for e in cmd], float)
    data.cmd_w = np.array([e["w"] for e in cmd], float)
    data.labels = [(clock.to_device_us(e["t"]), e["text"]) for e in events if e["kind"] == "label"]
    data.meta["segments"] = [(clock.to_device_us(e["t"]), e["name"], e["phase"]) for e in events if e["kind"] == "segment"]
    return data


def _decode_mavlink(data, datagrams, np):
    from pymavlink.dialects.v20 import common

    from . import mavlink_openmbot as private

    common_parser = common.MAVLink(None, 255, 190)
    common_parser.robust_parsing = True
    private_parser = private.MAVLink(None, 255, 190)
    private_parser.robust_parsing = True
    imu, wheels, sonar, colour, battery, odom = [], [], [], [], [], []
    for _, datagram in datagrams:
        try:
            messages = common_parser.parse_buffer(datagram) or []
        except Exception:  # a corrupt datagram never breaks loading
            continue
        for m in messages:
            kind = m.get_type()
            try:
                if kind.startswith("UNKNOWN_") or kind == "BAD_DATA":
                    m = private_parser.decode(m.get_msgbuf())
                    kind = m.get_type()
            except Exception:
                continue
            if kind == "SCALED_IMU":
                imu.append((m.time_boot_ms * 1000.0, m.xacc / 1000, -m.yacc / 1000, -m.zacc / 1000,
                            m.xgyro / 1000, -m.ygyro / 1000, -m.zgyro / 1000))
            elif kind == "WHEEL_DISTANCE" and m.count >= 2:
                wheels.append((float(m.time_usec), m.distance[0], m.distance[1]))
            elif kind == "DISTANCE_SENSOR":
                sonar.append((m.time_boot_ms * 1000.0, m.current_distance / 100.0))
            elif kind == "OPENMBOT_STATE":
                colour.append((m.time_boot_ms * 1000.0, *m.colour, m.flags))
            elif kind == "OPENMBOT_POWER":
                battery.append((m.time_boot_ms * 1000.0, m.battery_mv))
            elif kind == "ODOMETRY":
                odom.append((float(m.time_usec), m.x, m.y, m.vx, m.yawspeed))
    if imu:
        a = np.array(imu)
        data.imu_t_us, data.imu_acc, data.imu_gyro = a[:, 0], a[:, 1:4], a[:, 4:7]
    if wheels:
        a = np.array(wheels)
        data.wheel_t_us, data.wheel_left_m, data.wheel_right_m = a[:, 0], a[:, 1], a[:, 2]
    if sonar:
        a = np.array(sonar)
        data.sonar_t_us, data.sonar_m = a[:, 0], a[:, 1]
    if colour:
        a = np.array(colour)
        valid = (a[:, 5].astype(int) & 4) != 0
        data.colour_t_us, data.colour = a[valid, 0], a[valid, 1:5]
    if battery:
        a = np.array(battery)
        data.battery_t_us, data.battery_mv = a[:, 0], a[:, 1]
    if odom:
        a = np.array(odom)
        data.meta["odometry"] = {"t_us": a[:, 0], "x": a[:, 1], "y": a[:, 2], "v": a[:, 3], "yawspeed": a[:, 4]}


def _decode_audio(data, chunks, clock, meta, np):
    nominal = float(meta.get("audio_rate", 16000))
    data.audio_rate = nominal
    if not chunks:
        return
    total = max(i + len(p) // 2 for _, _, i, p in chunks)
    audio = np.zeros(total, np.int16)
    anchors = []   # (sample index, device us) of each chunk start
    for host_s, device_us, index, pcm in chunks:
        audio[index:index + len(pcm) // 2] = np.frombuffer(pcm, np.int16)
        if math.isnan(device_us):
            # No device stamp: the host receipt time of the END of the chunk, mapped to the device clock, is
            # an upper bound on the last sample's time (network delay unknown, so it is only a fallback).
            device_us = clock.to_device_us(host_s) - len(pcm) // 2 / nominal * 1e6
            data.meta["audio_stamped_by_host"] = True
        if not math.isnan(device_us):
            anchors.append((index, device_us))
    data.audio = audio
    if anchors:
        idx = np.array([a[0] for a in anchors], float)
        us = np.array([a[1] for a in anchors], float)
        rate = nominal
        if len(anchors) >= 3 and idx[-1] - idx[0] > nominal:
            slope = np.polyfit(idx, us, 1)[0]            # device microseconds per sample
            fitted = 1e6 / slope
            if abs(fitted / nominal - 1) < 0.02:
                rate = fitted
        data.audio_rate = rate
        data.audio_t0_us = float(np.median(us - idx * 1e6 / rate))
        covered = np.zeros(total, bool)
        for _, _, index, pcm in chunks:
            covered[index:index + len(pcm) // 2] = True
        data.meta["audio_gap_samples"] = int((~covered).sum())
