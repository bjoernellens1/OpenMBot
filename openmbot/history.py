"""Decoder and export client for the Core history v2 blocks (docs/HISTORY.md).

Pure Python, integers only (struct, zlib, list appends). The block layout is produced by
firmware/core/history_codec.h; tests/test_history.py compiles that header with the host gcc and
checks it against this decoder.
"""

import binascii
import struct
import time
import zlib

MAGIC = b"OMH2"
VERSION = 2
SCHEMA = 1
BLOCK_BYTES = 2048
HEADER_BYTES = 32
TICK_US = 20_000
KEY_SLOTS = 50
FLAG_FLUSHED = 1

_HEADER = struct.Struct("<4sBBHIQHHII")  # magic ver schema flags seq t0 frames payload dropped crc

# Channel bit -> (name, field names). Order is the wire order inside a frame.
CHANNELS = (
    (0x01, "encoder", ("left_deg", "right_deg")),
    (0x02, "imu", ("gx", "gy", "gz", "ax", "ay", "az")),
    (0x04, "sonar", ("mm",)),
    (0x08, "battery", ("mv",)),
    (0x10, "pose", ("wheel_x_mm", "wheel_y_mm", "wheel_yaw_100urad", "v_mm_s", "w_mrad_s",
                    "fused_x_mm", "fused_y_mm", "fused_yaw_100urad", "fused_w_mrad_s", "flags")),
    (0x20, "command", ("left_dec_rpm", "right_dec_rpm")),
    (0x40, "state", ("packed",)),
)
_EXT = 0x80
_POSE = 0x10
_STATE = 0x40
_M32 = 0xFFFFFFFF


class HistoryError(ValueError):
    pass


class Channel:
    """One channel as parallel lists: t_us plus one list per field (sample-and-hold semantics)."""

    def __init__(self, name, fields):
        self.name = name
        self.fields = fields
        self.t_us = []
        self.columns = {field: [] for field in fields}

    def __len__(self):
        return len(self.t_us)

    def rows(self):
        columns = [self.columns[field] for field in self.fields]
        return zip(self.t_us, *columns)


class History:
    def __init__(self):
        self.channels = {name: Channel(name, fields) for _, name, fields in CHANNELS}
        self.blocks = 0
        self.bad_blocks = []      # (offset in the input, reason): rejected before decoding
        self.missing_blocks = []  # (first missing seq, count): sequence gaps between decoded blocks
        self.first_seq = None
        self.last_seq = None
        self.dropped_ticks = 0    # cumulative writer counter of the newest block

    @property
    def span_us(self):
        times = [c.t_us[0] for c in self.channels.values() if c.t_us] + [c.t_us[-1] for c in self.channels.values() if c.t_us]
        return (max(times) - min(times)) if times else 0


def parse_header(block):
    if len(block) != BLOCK_BYTES:
        raise HistoryError("block must be %d bytes" % BLOCK_BYTES)
    magic, version, schema, flags, seq, t0, frames, payload, dropped, crc = _HEADER.unpack_from(block)
    if magic != MAGIC or version != VERSION or schema != SCHEMA:
        raise HistoryError("unsupported block header")
    if payload > BLOCK_BYTES - HEADER_BYTES:
        raise HistoryError("payload length out of range")
    if zlib.crc32(block[HEADER_BYTES:HEADER_BYTES + payload], zlib.crc32(block[:28])) != crc:
        raise HistoryError("block CRC mismatch")
    return {"seq": seq, "t0_us": t0, "frames": frames, "payload": payload, "dropped": dropped, "flags": flags}


def _wrap(value):
    return ((value + 0x80000000) & _M32) - 0x80000000


class _State:
    """Held channel values; survives across consecutive blocks."""

    def __init__(self):
        self.held = {}  # channel bit -> list of ints
        self.continuous = False


def _decode_block(block, header, history, state):
    data = block
    pos = HEADER_BYTES
    end = HEADER_BYTES + header["payload"]
    held = state.held
    channels = history.channels
    emit_all = not state.continuous
    key_slot = key_time = None
    slot = 0

    def uvarint():
        nonlocal pos
        result = 0
        shift = 0
        while True:
            if pos >= end:
                raise HistoryError("truncated varint")
            byte = data[pos]
            pos += 1
            result |= (byte & 0x7F) << shift
            if byte < 0x80:
                return result
            shift += 7

    def emit(bit, name, values, slot_now):
        channel = channels[name]
        channel.t_us.append(key_time + (slot_now - key_slot) * TICK_US)
        for field, value in zip(channel.fields, values):
            channel.columns[field].append(value)

    chan_by_bit = {bit: (name, len(fields)) for bit, name, fields in CHANNELS}
    first = True
    while pos < end:
        mask = data[pos]
        pos += 1
        skip = 0
        key = False
        if mask & _EXT:
            ext = uvarint()
            key = bool(ext & 1)
            skip = ext >> 1
        if first and not key:
            raise HistoryError("block does not start with a keyframe")
        first = False
        if key:
            slot = uvarint()
            if pos + 9 > end:
                raise HistoryError("truncated keyframe")
            key_time = int.from_bytes(data[pos:pos + 8], "little")
            pos += 8
            key_slot = slot
            valid = data[pos]
            pos += 1
            for bit, (name, count) in chan_by_bit.items():
                if not valid & bit:
                    held.pop(bit, None)
                    continue
                if bit == _POSE:
                    pmask = uvarint()
                    values = [0] * count
                    for i in range(count):
                        if pmask >> i & 1:
                            z = uvarint()
                            values[i] = _wrap((z >> 1) ^ -(z & 1))
                elif bit == _STATE:
                    values = [uvarint()]
                else:
                    values = []
                    for _ in range(count):
                        z = uvarint()
                        values.append(_wrap((z >> 1) ^ -(z & 1)))
                if emit_all or held.get(bit) != values:
                    emit(bit, name, values, slot)
                held[bit] = values
            emit_all = False
            continue
        if key_slot is None:
            raise HistoryError("frame before keyframe")
        slot += skip + 1
        for bit, (name, count) in chan_by_bit.items():
            if not mask & bit:
                continue
            old = held.get(bit) or [0] * count  # first value of a channel: the base is zero
            if bit == _POSE:
                pmask = uvarint()
                values = list(old)
                for i in range(count):
                    if pmask >> i & 1:
                        z = uvarint()
                        values[i] = _wrap(old[i] + ((z >> 1) ^ -(z & 1)))
            elif bit == _STATE:
                values = [uvarint()]
            else:
                values = []
                for i in range(count):
                    z = uvarint()
                    values.append(_wrap(old[i] + ((z >> 1) ^ -(z & 1))))
            held[bit] = values
            emit(bit, name, values, slot)
    if pos != end:
        raise HistoryError("payload length mismatch")


def decode(data, *, history=None):
    """Decode concatenated blocks into a History; bad blocks are skipped and reported.

    A block failing the magic/version/CRC check is recorded in `bad_blocks`; a sequence gap
    (dropped or overwritten blocks) is recorded in `missing_blocks`. Because every block starts
    with a keyframe, decoding resumes at the next good block.
    """
    if len(data) % BLOCK_BYTES:
        raise HistoryError("input is not a whole number of %d-byte blocks" % BLOCK_BYTES)
    history = history or History()
    state = _State()
    for offset in range(0, len(data), BLOCK_BYTES):
        block = bytes(data[offset:offset + BLOCK_BYTES])
        try:
            header = parse_header(block)
        except HistoryError as error:
            history.bad_blocks.append((offset, str(error)))
            state.continuous = False
            continue
        if history.last_seq is not None and header["seq"] != history.last_seq + 1:
            if header["seq"] > history.last_seq:
                history.missing_blocks.append((history.last_seq + 1, header["seq"] - history.last_seq - 1))
            state.continuous = False
        try:
            _decode_block(block, header, history, state)
        except HistoryError as error:
            history.bad_blocks.append((offset, str(error)))
            state.continuous = False
            continue
        state.continuous = True
        history.blocks += 1
        if history.first_seq is None:
            history.first_seq = header["seq"]
        history.last_seq = header["seq"]
        history.dropped_ticks = header["dropped"]
    return history


# --- export ---------------------------------------------------------------------------

def to_csv(history, directory, offset_us=0):
    """Write one CSV per channel (`<directory>/<channel>.csv`); returns the paths.

    t_us is device esp_timer time; offset_us is added to every time so the export can be written on
    another clock (host time = device time + offset, e.g. from openmbot.clock_sync, docs/TIMING.md).
    """
    import csv
    import os

    os.makedirs(directory, exist_ok=True)
    paths = []
    for channel in history.channels.values():
        if not len(channel):
            continue
        path = os.path.join(directory, channel.name + ".csv")
        with open(path, "w", newline="") as handle:
            writer = csv.writer(handle)
            writer.writerow(("t_us",) + tuple(channel.fields))
            writer.writerows((row[0] + offset_us,) + tuple(row[1:]) for row in channel.rows())
        paths.append(path)
    return paths


def to_mcap(history, path, offset_us=0):
    """Write an MCAP file (JSON messages, one topic /history/<channel> each). Needs `mcap`.

    offset_us is added to the device times (see to_csv)."""
    import json

    try:
        from mcap.writer import Writer
    except ModuleNotFoundError as error:
        raise ImportError("MCAP export requires: python -m pip install mcap") from error
    with open(path, "wb") as handle:
        writer = Writer(handle)
        writer.start()
        events = []
        for channel in history.channels.values():
            if not len(channel):
                continue
            schema = writer.register_schema(
                name="openmbot.history." + channel.name, encoding="jsonschema",
                data=json.dumps({"type": "object", "properties": {f: {"type": "integer"} for f in channel.fields}}).encode())
            channel_id = writer.register_channel(
                topic="/history/" + channel.name, message_encoding="json", schema_id=schema)
            for row in channel.rows():
                events.append((row[0] + offset_us, channel_id, channel.fields, row[1:]))
        events.sort(key=lambda event: event[0])
        for sequence, (t_us, channel_id, fields, values) in enumerate(events):
            writer.add_message(channel_id=channel_id, log_time=t_us * 1000, publish_time=t_us * 1000,
                               sequence=sequence, data=json.dumps(dict(zip(fields, values))).encode())
        writer.finish()


# --- client ---------------------------------------------------------------------------

_FETCH = (
    "import native_core, binascii\n"
    "c, b = native_core.history_blocks(%d, %d)\n"
    "print(c, binascii.hexlify(b).decode())\n"
)
_STATUS = "import native_core\nprint(native_core.history_status())\n"


def status(run):
    """`run(code) -> stdout text` executes code on the Core (Link maintenance REPL)."""
    text = run(_STATUS).strip()
    return tuple(int(part) if part.lstrip("-").isdigit() else part == "True"
                 for part in text.strip("()").replace(" ", "").split(","))


def fetch_blocks(run, cursor=0, *, flush=True, settle_s=0.1, sleep=time.sleep):
    """Export every block from `cursor`; returns (next_cursor, bytes). flush=True seals the
    open block first so the newest samples are included."""
    chunks = []
    request_flush = 1 if flush else 0
    while True:
        text = run(_FETCH % (cursor, request_flush)).strip().split()
        if len(text) < 1 or len(text) > 2:
            raise HistoryError("unexpected history_blocks reply")
        next_cursor = int(text[0])
        payload = binascii.unhexlify(text[1]) if len(text) == 2 else b""
        if request_flush:
            request_flush = 0
            sleep(settle_s)  # the writer seals at its next 20 ms tick
            if not payload:
                continue
        if not payload:
            return cursor, b"".join(chunks)
        chunks.append(payload)
        cursor = next_cursor
