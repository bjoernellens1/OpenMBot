"""History v2: C encoder (history_codec.h, host gcc) against the Python decoder, plus static guards."""
import ctypes
import os
import pathlib
import random
import re
import shutil

import pytest

from openmbot import history
from scripts import history_bench as bench

ROOT = pathlib.Path(__file__).resolve().parents[1]
FIELDS = {"encoder": (1, 2), "imu": (3, 6), "sonar": (9, 1), "battery": (10, 1), "pose": (11, 10),
          "command": (21, 2), "state": (23, 1)}
BIT = {"encoder": 1, "imu": 2, "sonar": 4, "battery": 8, "pose": 16, "command": 32, "state": 64}
BASE_US = 5_000_000


@pytest.fixture(scope="module")
def lib():
    if os.name == "nt":
        pytest.skip("builds a POSIX shared library (-fPIC .so)")
    if not (shutil.which("cc") or shutil.which("gcc")):
        pytest.skip("no host C compiler")
    return bench.compile_host()


def encode(lib, slots, rows, first_seq=0):
    n = len(slots)
    sa = (ctypes.c_int64 * n)(*slots)
    ra = (ctypes.c_int32 * (n * bench.ROW))(*[v for row in rows for v in row])
    lib.ht_reset(first_seq, 1 << 14)
    lib.ht_run(ctypes.cast(sa, ctypes.c_void_p), ctypes.cast(ra, ctypes.c_void_p), n, BASE_US)
    lib.ht_flush()
    return ctypes.string_at(lib.ht_data(), lib.ht_blocks() * history.BLOCK_BYTES)


def expected(slots, rows):
    """Sample-and-hold truth: a channel sample exists where it was present and changed."""
    out = {name: [] for name in FIELDS}
    held = {}
    for slot, row in zip(slots, rows):
        for name, (start, count) in FIELDS.items():
            if row[0] & BIT[name]:
                values = list(row[start:start + count])
                if name == "state":
                    values = [values[0] & 0xFFFFFFFF]
                if held.get(name) != values:
                    out[name].append((BASE_US + slot * history.TICK_US, values))
                held[name] = values
    return out


def decoded(result):
    return {name: [(t, [result.channels[name].columns[f][i] for f in result.channels[name].fields])
                   for i, t in enumerate(result.channels[name].t_us)] for name in FIELDS}


@pytest.fixture(scope="module")
def stream():
    slots, rows, counts = bench.synthetic((12, 20, 10))
    return slots, rows


def test_round_trip_matches_the_input_exactly(lib, stream):
    slots, rows = stream
    data = encode(lib, slots, rows)
    result = history.decode(data)
    assert result.blocks == len(data) // history.BLOCK_BYTES > 3
    assert not result.bad_blocks and not result.missing_blocks
    assert decoded(result) == expected(slots, rows)


def test_late_ticks_keep_their_slot_time_and_are_counted(lib, stream):
    slots, rows = stream
    rng = random.Random(3)
    kept = [i for i in range(len(slots)) if rng.random() > 0.15]
    s2, r2 = [slots[i] for i in kept], [rows[i] for i in kept]
    result = history.decode(encode(lib, s2, r2))
    assert decoded(result) == expected(s2, r2)
    assert result.dropped_ticks > 0


def test_wrapping_counters_and_extremes(lib):
    values = [2**31 - 1, -2**31, 0, 5, -1, 2**31 - 1]
    rows = []
    for v in values:
        row = [0] * bench.ROW
        row[0] = 1 | 2 | 16
        row[1], row[2] = v, -v if v != -2**31 else v
        row[3:9] = [v >> 16, -(v >> 16), 32767, -32768, 1, 0]
        row[11:21] = [v] * 10
        rows.append(row)
    slots = list(range(len(rows)))
    result = history.decode(encode(lib, slots, rows))
    assert decoded(result) == expected(slots, rows)


def test_keyframes_every_second_and_each_block_starts_with_one(lib, stream):
    slots, rows = stream
    data = encode(lib, slots, rows)
    for offset in range(0, len(data), history.BLOCK_BYTES):
        block = data[offset:offset + history.BLOCK_BYTES]
        header = history.parse_header(block)
        assert block[history.HEADER_BYTES] == 0x80 and block[history.HEADER_BYTES + 1] == 1  # EXT + key bit
        assert header["payload"] <= history.BLOCK_BYTES - history.HEADER_BYTES
        assert not any(block[history.HEADER_BYTES + header["payload"]:])  # zeroed tail


def test_decoding_recovers_at_the_next_keyframe_after_a_dropped_block(lib, stream):
    slots, rows = stream
    data = encode(lib, slots, rows)
    blocks = [data[i:i + history.BLOCK_BYTES] for i in range(0, len(data), history.BLOCK_BYTES)]
    assert len(blocks) > 5
    cut = 3
    damaged = b"".join(blocks[:cut] + blocks[cut + 1:])
    result = history.decode(damaged)
    assert result.missing_blocks == [(cut, 1)]
    assert not result.bad_blocks
    resume_us = history.parse_header(blocks[cut + 1])["t0_us"]
    truth = expected(slots, rows)
    got = decoded(result)
    for name in FIELDS:
        tail = [s for s in got[name] if s[0] > resume_us]
        assert tail == [s for s in truth[name] if s[0] > resume_us], name


def test_a_corrupted_block_is_rejected_by_its_crc_and_the_rest_decodes(lib, stream):
    slots, rows = stream
    data = bytearray(encode(lib, slots, rows))
    flipped = history.BLOCK_BYTES * 2 + history.HEADER_BYTES + 5
    data[flipped] ^= 0x10
    result = history.decode(bytes(data))
    assert [o for o, _ in result.bad_blocks] == [history.BLOCK_BYTES * 2]
    assert "CRC" in result.bad_blocks[0][1]
    assert result.missing_blocks == [(2, 1)]
    header = bytearray(data[:history.BLOCK_BYTES])
    header[0] ^= 1
    with pytest.raises(history.HistoryError):
        history.parse_header(bytes(header))


def test_ring_wrap_keeps_a_decodable_newest_suffix(lib, stream):
    slots, rows = stream
    data = encode(lib, slots, rows, first_seq=4_294_967_000)
    blocks = [data[i:i + history.BLOCK_BYTES] for i in range(0, len(data), history.BLOCK_BYTES)]
    ring = 4  # oldest blocks overwritten: only the last `ring` blocks remain
    kept = b"".join(blocks[-ring:])
    result = history.decode(kept)
    assert result.blocks == ring and not result.bad_blocks
    assert result.first_seq == 4_294_967_000 + len(blocks) - ring
    start_us = history.parse_header(blocks[-ring])["t0_us"]
    truth = expected(slots, rows)
    got = decoded(result)
    for name in FIELDS:
        assert [s for s in got[name] if s[0] > start_us] == [s for s in truth[name] if s[0] > start_us]


def test_compression_and_encode_cost(lib):
    slots, rows, counts = bench.synthetic((30, 30, 15))
    data, _ = bench.run(lib, slots, rows)
    _, ns = bench.run(lib, slots, rows, repeat=5)
    raw = 8 * counts["enc"] + 12 * counts["imu"] + 4 * counts["sonar"] + 4 * counts["batt"] \
        + 40 * counts["pose"] + 8 * counts["cmd"] + counts["state"]
    assert raw / len(data) > 2.0
    assert ns < 5000  # host; the firmware budget is one 20 ms tick


class FakeCore:
    """Stand-in for native_core.history_blocks/status over a list of blocks (4 per call)."""

    def __init__(self, blocks, open_block=None):
        self.blocks, self.open_block, self.flush = blocks, open_block, False

    def __call__(self, code):
        if "history_status" in code:
            return "(2, True, 2048, 512, %d, 0, 1)\n" % len(self.blocks)
        cursor, flush = map(int, re.search(r"history_blocks\((\d+), (\d+)\)", code).groups())
        if flush and self.open_block is not None:
            self.blocks.append(self.open_block)
            self.open_block = None
        first = min(cursor, len(self.blocks))
        chunk = b"".join(self.blocks[first:first + 4])
        return "%d %s\n" % (first + len(self.blocks[first:first + 4]), chunk.hex())


def test_fetch_blocks_streams_until_empty_and_flushes_first(lib, stream):
    slots, rows = stream
    data = encode(lib, slots, rows)
    blocks = [data[i:i + history.BLOCK_BYTES] for i in range(0, len(data), history.BLOCK_BYTES)]
    core = FakeCore(blocks[:-1], blocks[-1])
    cursor, got = history.fetch_blocks(core, 0, sleep=lambda s: None)
    assert got == data and cursor == len(blocks)
    assert history.status(core)[:3] == (2, True, 2048)


def test_csv_export(lib, stream, tmp_path):
    slots, rows = stream
    result = history.decode(encode(lib, slots, rows))
    paths = history.to_csv(result, str(tmp_path))
    assert any(p.endswith("imu.csv") for p in paths)
    lines = (tmp_path / "imu.csv").read_text().splitlines()
    assert lines[0] == "t_us,gx,gy,gz,ax,ay,az" and len(lines) == len(result.channels["imu"]) + 1


def _strip(text):
    text = re.sub(r"/\*.*?\*/", "", text, flags=re.S)
    return re.sub(r"//[^\n]*", "", text)


def _function(text, name):
    start = re.search(r"^(?:static )?[\w\s\*]+\b%s\([^;{]*\)\s*\{" % name, text, re.M)
    depth, i = 0, start.end() - 1
    while True:
        depth += {"{": 1, "}": -1}.get(text[i], 0)
        i += 1
        if depth == 0:
            return text[start.start():i]


FORBIDDEN = re.compile(r"\b(malloc|calloc|realloc|free|heap_caps_\w+|m_new\w*|m_malloc\w*|printf\w*|ESP_LOG\w*|"
                       r"mp_printf|puts|float|double|sqrtf?|sinf?|cosf?|lroundf?|nearbyintf?|vTaskDelay\w*)\b|\d\.\d*f?\b")


def test_writer_hot_path_has_no_allocation_print_or_float():
    codec = _strip((ROOT / "firmware/core/history_codec.h").read_text())
    assert not FORBIDDEN.search(codec), FORBIDDEN.search(codec).group(0)
    writer = _strip((ROOT / "firmware/core/history.c").read_text())
    for name in ("openmbot_history_tick", "emit", "openmbot_history_note_wheels"):
        body = _function(writer, name)
        assert not FORBIDDEN.search(body), (name, FORBIDDEN.search(body).group(0))
    assert "heap_caps_malloc" in _function(writer, "openmbot_history_start")
    assert "MIN_FREE_PSRAM" in _function(writer, "openmbot_history_start")
    assert "lfs" not in writer and "fopen" not in writer and "esp_flash" not in writer  # RAM only


def test_estimation_publishes_integers_for_the_writer():
    estimation = _strip((ROOT / "firmware/core/estimation.h").read_text())
    assert "openmbot_pose_fixed_t openmbot_estimation_pose_fixed" in estimation
    assert "float" not in re.search(r"typedef struct \{\s*bool valid;\s*uint32_t pairs;.*?\} openmbot_pose_fixed_t;", estimation, re.S).group(0)


def test_export_script_decodes_a_saved_dump(lib, stream, tmp_path, capsys):
    from scripts import history_export

    slots, rows = stream
    (tmp_path / "h.omh2").write_bytes(encode(lib, slots, rows))
    assert history_export.main(["--input", str(tmp_path / "h.omh2"), "--out", str(tmp_path / "csv")]) == 0
    assert "0 rejected" in capsys.readouterr().out and (tmp_path / "csv" / "pose.csv").exists()
    with pytest.raises(SystemExit):
        history_export.main(["--host", "robot.local"])
