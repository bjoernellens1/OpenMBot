# CyberPi LED bar

Five RGB LEDs, driven natively by `firmware/core/board_io.c` and used from Python through `/led.py`.
The status display (`/status_display.py`) uses the same driver until an application claims the LEDs.

## Python API (`import led`)

| Call | Effect |
|---|---|
| `led.on(r, g, b, id='all')` | colour 0..255 per channel; `id` is `'all'` or 1..5 |
| `led.off(id='all')` | same as `on(0, 0, 0, id)` |
| `led.show('red green blue')` / `led.show([(r, g, b), ...])` | up to 5 colours, the rest black |
| `led.move(step=1)` | rotate the colours; positive moves towards LED 5 |
| `led.set_bri(0..100)` / `led.get_bri()` | global brightness, applied natively before gamma |
| `led.claim()` / `led.release()` | take the LEDs from, or hand them back to, the status display |
| `led.play(name, seconds=None, fps=40)` / `led.stop()` / `led.playing()` | run/stop an animation preset in a background thread |

Names: red, green, blue, yellow, cyan, purple, white, orange, black. Bad input raises `ValueError`
(`OSError` if the image has no native driver). Any write claims the LEDs; `release()` blanks them and
the status display repaints within 100 ms.

### Presets

`led.play(name, seconds=None, fps=40)` claims the LEDs and runs the preset in a background thread
(non-blocking). It ends after `seconds` (default: until stopped) or `led.stop()`, then releases the
LEDs so the status display takes over again; a new `play()` stops the previous one first. `playing()`
returns the running preset name or `None`. Unknown names raise `ValueError`.

| Preset | Look |
|---|---|
| `rainbow` | hue rotating at 0.4 turns/s, offset 0.2 per LED |
| `breathe` | LED 3 only, white breathing 20..220 — the robot's idle display uses this single-LED look |
| `breathe_all` | all five LEDs cyan, breathing together |
| `scanner` | red scanner sweeping across the bar with a soft tail |
| `police` | red (LEDs 1-2) / blue (LEDs 4-5) alternating at 3 Hz, LED 3 off |
| `sunrise` | 8 s ramp dark → red → orange → warm white, then hold |

`led.preset_frame(name, t)` is a pure function returning one frame (15 ints, 0..255) for time `t` in
seconds; the names are also in `led.PRESETS`. The module uses `time.ticks_ms`/`ticks_diff`/`sleep_ms`
on the robot and falls back to `time.monotonic`/`sleep` on CPython.

Native layer (`native_core`): `leds(15 ints, app=False)`, `leds_off(app=False)`, `leds_owner([name])`,
`leds_brightness([percent])`, `lcd_pins(set_mask, clear_mask)`. `leds` returns False when the other
owner holds the LEDs or the bus task is not ready. `health()` adds `board_io_frame_hz`,
`board_io_i2c_errors`, `board_io_max_slot_us`, `board_io_late`.

## Hardware and driver notes

- Two AW9523B expanders on I2C (SCL GPIO18, SDA GPIO19): 0x58 is the constant-current rail (also carries the
  LCD D/C, RESET and backlight on P1_4/5/7), 0x5B carries the LED cathodes, one die channel per pin.
- Hardware dimming (measured on the robot 2026-12-14): putting a 0x5B pin in LED mode (register 0x12 for P0 /
  0x13 for P1; bit = 0 means LED mode) makes it a constant-current sink and the LED brightness is that pin's
  DIM register (0..255): smooth, flicker-free, 256 levels. The old software PWM / bit-plane design is gone.
- The DIM mapping is not linear: channels 0..7 (P0) use 0x24..0x2B, channels 8..11 (P1_0..P1_3) use
  0x20..0x23, channels 12..15 (P1_4..P1_7) use 0x2C..0x2F. Channel map (camera-verified): LED1 R8 G9 B10,
  LED2 R11 G0 B1, LED3 R2 G3 B4, LED4 R5 G6 B7, LED5 R12 G13 B14; channel 15 is unused and never enters LED mode.
- The native task owns the bus (ESP-IDF `i2c_master`, 400 kHz). Python must not open SoftI2C on 18/19; the
  status display falls back to SoftI2C only when `native_core` has no `leds`/`lcd_pins` (QEMU, old images).
- The task waits for a notification, takes the newest published 15 brightness values and writes only the DIM
  registers whose value changed (one 2-byte transaction each). No timer, no bus traffic when idle.
- No lock is shared with the task: `leds()` publishes a brightness table under a spinlock that the task adopts;
  `lcd_pins()` publishes the wanted P1 value and waits (at most 100 ms) until the task has written it, so D/C
  is on the bus before Python starts the SPI transfer.
- 8-bit gamma then brightness: `out = (v*v + 127) // 255`, scaled by `brightness/100`; any non-zero input
  gives at least 1.
- Task: CPU1, priority 4 (below acquisition 5 and control 6), mutex shared with `lcd_pins`. `health()` reports
  `board_io_frame_hz` (DIM update rate), `board_io_i2c_errors`, `board_io_max_slot_us` (longest DIM write
  batch) and `board_io_late` (always 0 now).

## Module lights

`/lights.py` (`firmware/core/lights.py`) drives lights on mBuild modules chained to the shield. Native layer:
`native_core.sonar_eyes(levels, block=1)` and `native_core.color_light(mode, block=1, model=0x6320, rgb=False)`.
Both return True once queued. The acquisition task keeps one pending frame per module (latest wins) and sends it
after any motor frame and between sensor reads; there is no resend and no reply is read.

| API | Frame | Status |
|---|---|---|
| `lights.eyes(0..100 \| 8 levels, block=1)`, `eyes_off()` | `0x630F` command 2 `set_led_bri`, eight 7-bit expanded bytes | Frame bytes match the reference encoder; eye brightness never observed. |
| `lights.color_light(name \| 0..8, block=1, dual=False)`, `color_light_off()` | `0x6320` (or `0x6311`) command 16 `set_light_color`, one raw byte | Frame bytes match the reference encoder; effect never observed. |
| `native_core.color_light(..., rgb=True)` | command 17 `set_rgb_color`, one raw byte | Same; not exposed in `lights.py`. |

Evidence is the owner's private registry and encoder (command ids and argument types) plus the envelope already
used in `mbuild_frames.c`. Golden bytes are in `tests/test_mbuild_light_frames.py`.

Unverified, so treat as experiments:
- Whether any of these lit anything, and which physical eye each of the eight channels is.
- The brightness scale: percent is mapped linearly to raw 0..255.
- The colour mode byte: names map to the stock `mbuild_color_table` (black 0, red 1, orange 2, yellow 3, green 4,
  cyan 5, blue 6, purple 7, white 8). That this table is what the command consumes is a guess; `color_light_off`
  sends mode 0. The command takes one byte, so there is no arbitrary (r, g, b).
- Block numbers. The shield and the ultrasonic poll both use block 1 on this robot, so blocks are not simply chain
  positions; the colour sensor default of 1 follows that and is untested. The private repo's design notes show
  examples at blocks 2 and 3 (not measured), and its `teleop/enumeration.py` probes candidate blocks 2..7 with the
  generic `query_version` (type 0x12) request at that block; `tools/bringup.py` does the same for blocks 0..3.
- `0x6311`'s `set_fill_light_status` / `set_led_rgb` named in some notes belong to the smart camera (`0x631F`), not the
  dual RGB sensor; they are not implemented.
