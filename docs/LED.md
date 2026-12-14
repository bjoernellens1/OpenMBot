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

Names: red, green, blue, yellow, cyan, purple, white, orange, black. Bad input raises `ValueError`
(`OSError` if the image has no native driver). Any write claims the LEDs; `release()` blanks them and
the status display repaints within 100 ms. There is no `play()`: an animation needs a Python loop or
thread, so write one with `time.sleep_ms` and `led.move()`.

Native layer (`native_core`): `leds(15 ints, app=False)`, `leds_off(app=False)`, `leds_owner([name])`,
`leds_brightness([percent])`, `lcd_pins(set_mask, clear_mask)`. `leds` returns False when the other
owner holds the LEDs or the bus task is not ready. `health()` adds `board_io_frame_hz`,
`board_io_i2c_errors`, `board_io_max_slot_us`, `board_io_late`.

## Hardware and driver notes

- Two AW9523B expanders on I2C (SCL GPIO18, SDA GPIO19): 0x58 is the constant-current rail (also carries the
  LCD D/C, RESET and backlight on P1_4/5/7), 0x5B sinks one die channel per pin (low = lit).
- The AW9523B DIM and GCR registers do not dim these LEDs (measured on a CyberPi). Dimming is software PWM
  of the 0x5B outputs. Done from Python at about 125 Hz it flickers visibly, hence the native task.
- The native task owns the bus (ESP-IDF `i2c_master`, 400 kHz). Python must not open SoftI2C on 18/19; the
  status display falls back to SoftI2C only when `native_core` has no `leds`/`lcd_pins` (QEMU, old images).
- PWM: binary code modulation. Four bit planes of 1, 2, 4 and 8 units (unit 125 us) make a 1.875 ms frame
  (about 533 Hz) with 16 duty levels (0..15, 15 = fully on). At most four plane changes per frame, so a late
  write stretches one plane instead of jittering every slot (the first equal-slot design flickered: the
  I2C driver stalled up to 2.2 ms). The FreeRTOS tick is 100 Hz, so a 1 MHz GPTimer is re-armed per plane
  from its own alarm callback (absolute time, clamped and counted when already past). Only the sink register
  whose byte changed is written (P0 0x02, P1 0x03, separate 2-byte transactions; a 3-byte auto-increment write
  did not update P1 on hardware). When all duties are 0 or 15 the timer stops and there is no bus traffic.
- No lock is shared with the task: `leds()` publishes a plane table that the task adopts at a frame boundary;
  `lcd_pins()` publishes the wanted P1 value and waits (at most 100 ms) until the task has written it between
  planes, so D/C is on the bus before Python starts the SPI transfer.
- 8-bit input, brightness scaling, then gamma 2 (`v*v`) to 16 levels (0..15); any non-zero value stays at least level 1.
- Task: CPU0, priority 4 (below acquisition 5 and control 6), mutex shared with `lcd_pins`. Achieved rate and
  worst transaction are in `native_core.health()`; check them on hardware, they are estimates until measured.
