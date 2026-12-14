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
`board_io_i2c_errors`, `board_io_max_slot_us`.

## Hardware and driver notes

- Two AW9523B expanders on I2C (SCL GPIO18, SDA GPIO19): 0x58 is the constant-current rail (also carries the
  LCD D/C, RESET and backlight on P1_4/5/7), 0x5B sinks one die channel per pin (low = lit).
- The AW9523B DIM and GCR registers do not dim these LEDs (measured on a CyberPi). Dimming is software PWM
  of the 0x5B outputs. Done from Python at about 125 Hz it flickers visibly, hence the native task.
- The native task owns the bus (ESP-IDF `i2c_master`, 400 kHz). Python must not open SoftI2C on 18/19; the
  status display falls back to SoftI2C only when `native_core` has no `leds`/`lcd_pins` (QEMU, old images).
- PWM: 16 duty levels (slots), 125 us per slot, so a 2 ms frame (500 Hz) nominal. 32 levels was rejected:
  a 3-byte write (`0x02`, P0, P1 via auto-increment) is about 90 us of bus time at 400 kHz plus driver
  overhead, so 32 slots at 400 Hz (78 us) cannot be met. Slots are paced by a 1 MHz GPTimer alarm because
  the FreeRTOS tick is 100 Hz. The task writes the word of the current slot and only when it changed, so a
  late wake skips slots instead of stretching the frame. When all duties are 0 or 16 the timer stops and
  there is no bus traffic.
- 8-bit input, brightness scaling, then gamma 2 (`v*v`) to 16 levels; any non-zero value stays at least level 1.
- Task: CPU0, priority 4 (below acquisition 5 and control 6), mutex shared with `lcd_pins`. Achieved rate and
  worst transaction are in `native_core.health()`; check them on hardware, they are estimates until measured.
