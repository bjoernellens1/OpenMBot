# Core history v2

A rolling sensor and estimate history kept **in RAM only** (PSRAM ring, never written to flash), in a
compressed format that is cheap to write on the robot and cheap to decode on the host.

- Writer: `firmware/core/history.c` (policy, PSRAM ring, MicroPython API) over `firmware/core/history_codec.h`
  (the encoder; pure integer C, also compiled by the host tests). It runs inside the existing 50 Hz
  `core_record` task: one frame per tick, no allocation, no float, no printf, no flash access.
- Decoder and client: `openmbot/history.py` (pure Python). Export CLI: `scripts/history_export.py`.
- Build: on with the physical image (`OPENMBOT_ESTIMATION`, the default) and the `OPENMBOT_SIM_RECORDING`
  QEMU profile. v1 stays as it is (see "v1" below).

## Channels and rates

All values are int32 (IMU raw counts fit int16). Sample-and-hold: a channel appears only when its value
changed; a missing tick means "unchanged".

| Channel | Source rate | Values (wire order) | Notes |
|---|---|---|---|
| `encoder` | 25 Hz (mBuild poll) | left, right raw degrees | int32 counters, deltas wrap modulo 2^32 |
| `imu` | 50 Hz | gx gy gz ax ay az, raw chip counts | mean of the chip's 200 Hz samples inside the tick (see below) |
| `sonar` | 10 Hz | mm, `-1` = no echo | |
| `battery` | 1 Hz | mV | throttled to one sample per second |
| `pose` | 25 Hz | wheel x y (mm), wheel yaw (0.1 mrad), v (mm/s), w (mrad/s), fused x y (mm), fused yaw (0.1 mrad), fused w (mrad/s), flags | converted to fixed point in the estimator task (`openmbot_estimation_pose_fixed`); flags are the estimator's bits (0 rate valid, 1 gyro fresh, 2 bias valid, 3 slip, 4 stationary) |
| `command` | on change | left, right wheel command in 0.1 rpm | what the acquisition task sends to the shield (0 when no drive request) |
| `state` | on change | packed: bit0 driving, bit1 maintenance, bits2-3 owner, bits4+ stop reason | `motion_stop_t` of `motion.h` |

**IMU rate: 50 Hz, decimated from 200 Hz by averaging.** The chip already low-pass filters (DLPF) before its
200 Hz output; averaging the ~4 samples of a tick (from the cumulative sums `imu.c` keeps) gives a 4:1 decimation
without aliasing and about 6 dB less noise, using one int32 divide per axis. The robot's dynamics (0.3 m/s,
a few rad/s) and the 25 Hz estimator sit far below the 25 Hz Nyquist limit of 50 Hz. IMU deltas dominate the
stored bytes (about 7 of every 8.5 bytes per tick while standing), so 100 Hz would cost about 1.7x the history
length for no estimator benefit. The tick grid and the IMU window are the recorder's 20 ms slots; a late wake-up
averages a longer window (more than 1000 samples: the latest sample is stored).

## Format

Little endian throughout. Time is a 50 Hz **tick grid**: tick `slot` is nominal time `slot * 20000 us`
on the robot's `esp_timer` clock (the recorder's scheduled grid, not the wake-up time, so there is no jitter).

### Block (2048 bytes, the unit of the ring and of export)

| Offset | Size | Field |
|---|---|---|
| 0 | 4 | magic `OMH2` |
| 4 | 1 | version `2` |
| 5 | 1 | schema id `1` (channel set and layouts below) |
| 6 | 2 | flags (bit0: sealed early on an export flush) |
| 8 | 4 | `seq`, block sequence number since boot (consecutive; wraps at 2^32) |
| 12 | 8 | `t0_us`, `esp_timer` time of the block's first (key) tick |
| 20 | 2 | frame count |
| 22 | 2 | payload length (bytes used after the header) |
| 24 | 4 | cumulative ticks the writer never saw (late wake-ups) |
| 28 | 4 | CRC-32 (zlib, `esp_rom_crc32_le`) of bytes 0..27 chained with the payload |
| 32 | payload | frames; the unused tail is zero |

A block is sealed when less than 192 bytes (the worst-case frame) remain, after 10 s, or when an export asks for a flush.
Every block starts with a keyframe, so a block decodes on its own and the ring may drop whole blocks.

### Frame

`mask` (1 byte): bit0..6 = channel present (table order above), bit7 = EXT.
If EXT: a LEB128 varint `ext` follows, `bit0` = keyframe, `ext >> 1` = ticks skipped since the previous stored frame.
The frame's tick is `previous tick + skip + 1`. Then, for each channel present in mask order, its payload:

- `encoder`, `imu`, `sonar`, `battery`, `command`: each value is `zigzag(delta against the previous value)` as a LEB128 varint.
  `zigzag(d) = (d << 1) ^ (d >> 31)`; the delta is int32 wrapping.
- `pose`: a varint bit mask (bit i set = field i changed), then the changed fields as zigzag deltas, in field order.
- `state`: the packed value as an unsigned varint (absolute).

A tick in which no channel changed stores nothing (a robot standing still costs only the IMU).

### Keyframe

`mask = 0x80`, `ext = 1`, then: varint absolute `slot`; `u64` absolute `time_us` of that tick; `u8` valid-channel mask
(channels that have held a value since boot); then each valid channel in order with its values as deltas against zero
(`pose` with its field mask as above, `state` unsigned). A keyframe is written at the start of every block and
whenever 50 ticks (1 s) have passed since the last one. The decoder takes `time_us(tick) = key.time_us + (tick - key.slot) * 20000`.

### Varint

LEB128, 7 bits per byte, low group first, high bit = continuation; int32 values take at most 5 bytes.

## Measured

`python -m scripts.history_bench` encodes a synthetic stream with the real C encoder (host gcc, -O2) and decodes it with
`openmbot/history.py`. The stream: standing still (IMU noise only), driving (0.25 m/s, then arcs, noisier IMU) and
spinning (2 rad/s). "Raw" is the same samples in a naive fixed-width layout at their natural rates
(encoder 8 B, IMU 12 B, sonar 4, battery 4, pose 40, command 8, state 1).

| Scenario (90 s) | Raw | Stored | Ratio | Stored B/s | Ring B/s (whole blocks) | 1 MiB holds | Encode (host) |
|---|---|---|---|---|---|---|---|
| standing still | 165,960 B | 38,305 B | 4.3 | 426 | 478 | 36.6 min | 79 ns/tick |
| driving | 167,473 B | 71,655 B | 2.3 | 796 | 887 | 19.7 min | 144 ns/tick |
| spinning | 165,969 B | 61,678 B | 2.7 | 685 | 774 | 22.6 min | 126 ns/tick |
| mixed 60/60/30 s | 277,537 B | 92,675 B | 3.0 | 618 | 683 | 25.6 min | 113 ns/tick |

"Ring B/s" includes the zeroed tail of each block (about 10 % at these rates). The default 1 MiB ring
(512 blocks) therefore holds roughly 20 to 37 minutes (about 26 minutes mixed), against 82 s for v1 and
for the separate 2048-record estimate history. Real IMU noise sets the floor: the synthetic noise is white
(gyro sigma 3 counts, accel sigma 12 counts standing, 6x while driving); a quieter chip compresses better.
LEB128 was kept over a fixed-width nibble/byte packing: nearly every delta fits one byte (zigzag < 128),
so fixed widths would not shrink the data, and the encoder costs 79 to 144 ns per tick on the host (x86-64),
which is a few microseconds on the 240 MHz LX7 (estimated, not measured on target) against the 20 ms tick.
The seal step adds one 2 KiB CRC and copy about every 3 to 5 s.

## Memory

- Ring: `OPENMBOT_HISTORY_RING_BYTES` (compile-time, default 1 MiB) of PSRAM, allocated once at boot after the v1 ring.
  It shrinks to leave at least 1 MiB of PSRAM free (`heap_caps_get_free_size`); below 16 blocks history is unavailable
  and `history_status()` says so. Image sizes: 2 KiB working block + 2 KiB writer state in internal RAM, and the recorder
  stack grew from 2304 to 4096 bytes.
- Retention is by whole blocks, oldest overwritten first; nothing is persisted across a reset.

## Export

Native API (Link maintenance only, like the v1 export):

- `native_core.history_blocks(cursor, flush=False)` returns `(next_cursor, bytes)`: up to four whole 2048-byte sealed blocks with
  `seq >= cursor` (clamped up to the oldest block still in the ring; the first block's `seq` tells the host what was retired).
  `flush=True` asks the writer to seal the open block at its next tick so the newest samples appear in the following call.
  A block overwritten during the copy fails its CRC on the host.
- `native_core.history_status()` returns `(version, available, block_bytes, ring_blocks, sealed_blocks, dropped_ticks, free_psram_after_alloc)`.

Host:

```
python -m scripts.history_export --usb /dev/ttyUSB0 --out hist/ --raw hist.omh2 --mcap hist.mcap
python -m scripts.history_export --input hist.omh2 --out hist/
```

`--usb` enters Link MAINTENANCE (motion disarmed), runs the calls through the raw REPL (`openmbot/history.py:fetch_blocks`)
and decodes. There is **no Link operation** for the history: Link frames carry 32 bytes and MAINTENANCE is refused over TCP,
so a `--host` export is not offered. A TCP path would need a new streamed Link op (a native_link.c change) and is left out.

`openmbot.history.decode(bytes)` returns per-channel lists (`channels["imu"].t_us`, `.columns["gz"]`), the
rejected blocks (`bad_blocks`, CRC or header failures) and the sequence gaps (`missing_blocks`). Because every block starts with a
keyframe, decoding resumes at the next good block; after a gap the first keyframe restates the held value of every channel.

## v1

`native_recording` (`recording.c`, 50 Hz, 4096 x 64-byte records, 82 s, plus the 32-record fault tail) and
`native_core.odometry_history()` (2048 x 64-byte estimate records) are unchanged; `scripts/core_recording.py`,
`scripts/qemu_core_recording.py` and the QEMU witness still use them. v2 supersedes them for long retention and adds the
IMU and command channels; the fault tail stays a v1 feature. Migration is a host-side choice: switch an analysis script
from `scripts.core_recording.replay` to `openmbot.history.decode`.

## Tests

`tests/test_history.py` compiles `history_codec.h` with the host compiler and checks: C encoder to Python decoder round
trip (including late ticks, int32 wrap and extremes), keyframe recovery after a dropped block, CRC rejection, ring wrap
(oldest blocks gone), the export client against a fake core, CSV export, and static guards (no allocation, print or float
in the writer; no flash access).
