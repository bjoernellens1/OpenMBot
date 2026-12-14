# Hardware drivers

One driver per device, in `firmware/core/drivers/`. Every driver has an init path, a small C API, health counters in one registry and a uniform MicroPython surface:

```python
import native_core
native_core.drivers()
# {'ultrasonic': {'ok': True, 'block': 3, 'errors': 0, 'rate_hz': 19.9, 'last_ms': 12,
#                 'mode': 'push', 'push_rx': 412, 'fallbacks': 0, 'no_echo': 0}, 'imu': {'ok': True, 'addr': 105, ...}, ...}
```

Every row has `ok`, `block` (mBuild) or `addr` (I2C), `errors`, `rate_hz` (good events per second, 0 when idle for 2 s) and `last_ms` (age of the last good event, `None` = never). Some rows add driver-specific fields. The registry is `drivers.c/h` (`drivers_note_ok`, `drivers_note_error`, `drivers_publish`, `drivers_get`); the acquisition loop and drivers write it, `native_core.drivers()` reads it. `native_core.health()` keeps its existing keys.

Files: `mbuild.c/h` (UART2 bus, enumeration, pipelined request engine), `mbuild_engine.c/h` (pure scheduler and reply matcher), `mbuild_frames.c/h` (frame encoders, pushed-frame parser, sonar decode), `ultrasonic.c/h`, `quad_color.c/h`, `shield_motor.c/h`, `board_io.c/h` (I2C owner, LEDs, LCD pins), `imu.c/h`, `drivers.c/h`. The pure parts (no ESP-IDF calls) build on the host: `tests/test_drivers_push.py`, `tests/test_mbuild_*_frames.py`. Static guards (no allocation or printf in the acquisition loop and driver tick paths): `tests/test_drivers_guard.py`.

## On-chip offload summary

Evidence is the owner's private registry (`makeblock/mbuild/registry.py`, `engine.py`, `codec.py`, read only); the firmware is own code.

| Offload | Status | Evidence |
| --- | --- | --- |
| Ultrasonic pushes readings (report mode, command 127) | implemented, hardware unverified | registry :76-84 `set_report_mode (BYTE, long)`; frame bytes reproduced with the registry encoder |
| Quad colour pushes `get_color` (report mode, command 124) | implemented, hardware unverified | registry :341-359 `set_color_report_mode (BYTE, long)` |
| Shield encoders/battery push | skipped | `0x6707` has no report-mode command in the registry (request list: car_*, servo_*; battery/encoder only as queries). `0x6708` (challenge shield) has `*_report_mode`, not our board |
| Shield motor: setpoint only on change plus keep-alive | implemented | the shield already runs the speed loop (`car_spd_mode_apiece`); resend rate dropped from 20 Hz to change (>= 20 ms apart) plus 75 ms keep-alive under the 150 ms shield expiry (unmeasured) |
| IMU wake-on-motion / motion-detect interrupt | implemented (polled), hardware unverified | WOM comparator armed next to the 200 Hz FIFO and polled through INT_STATUS; the INT pin is not used (see `## imu`) |
| LED hardware DIM only on change | already in place | `docs/LED.md` |

Assumed, not measured: the report-mode BYTE value for "periodic" is `1` (`MBUILD_REPORT_PERIODIC`); the registry gives the type (`BYTE`) but not the values. `native_core.report_mode(name, mode, period_ms)` changes it on hardware without a rebuild. Measured: none of the push offloads has been seen on hardware yet.

Fallback: a push is trusted while one arrived within two periods. Without pushes the driver falls back to request/reply polling (`fallbacks` counter), and re-sends the report-mode frame every 2 s while silent. Block 0 (not enumerated, e.g. QEMU) never enables push mode: behaviour is the previous polling at block 1. Receipt times of pushed frames are the time the acquisition task parsed them (up to one scheduling pass, a few ms, after arrival).

## shield_motor

- Hardware: mBot2 starter shield (mBuild type `0x6707`, block 1), UART2 GPIO15/21 at 921600 baud.
- Protocol: `car_spd_mode_apiece` (command 5, float left/right rpm, long duration, two SHORT) and `car_stop` (command 9); encoders in `mbuild_frames.c`, golden bytes in `tests/test_mbuild_motor_frames.py`. Fire-and-forget, no reply.
- API: `shield_motor_decide(state, request, left, right, stop, now_us)` returns idle / send speed / send stop; `mbuild_write_motor`.
- Health row: `ok` = last write succeeded, `errors` = failed writes, `rate_hz` = frames per second, plus `sent_changed`, `sent_keepalive`.
- On-chip: the shield runs the wheel speed loop and its own expiry (`MOTOR_SHIELD_MS` = 150).

## encoders

- Hardware: shield encoder motors, ports 1/2; the right encoder is mirrored on the physical build.
- Protocol: `encoder_motor_get_positon` (command 0x1a) requested every 20 ms per wheel (50 Hz, one outstanding request per wheel, replies matched by header and port), reply payload port byte plus a seven-bit binary32 degrees value.
- API: `mbuild_poll`, `mbuild_set_polled`, `native_core.encoders()`.
- Health: one row for both wheels (`errors` counts missed replies).
- On-chip: none usable (no report mode on `0x6707`).

## ultrasonic

- Hardware: `m_led_ultrasonic_sensor` (mBuild `0x630F`), block assigned at enumeration (block 3 measured). Eight eye LEDs on the same module.
- Protocol: `get_centimeter` (command 1) reply `F0 blk 63 0F 01 <5 groups of binary32 cm> cs F7`; `set_report_mode` (command 127, `BYTE` mode, `long` period ms) makes the module push the same frame. Eyes: `set_led_bri` (command 2).
- API: `ultrasonic_config_frame`, `ultrasonic_on_frame`, `ultrasonic_push_active`, `ultrasonic_take`; `mbuild_decode_sonar`; `native_core.sonar()`, `sonar_eyes()`, `report_mode('ultrasonic', mode, period_ms)`.
- Health: `mode` (`push` or `poll`), `push_rx`, `fallbacks`, `no_echo`.
- On-chip: periodic push (report mode byte 2, measured on hardware: 1, 3 and 0 do not push; 32 Hz at a 30 ms period) is the default and replaces polling. Without pushes the engine requests `get_centimeter` as fast as the module answers (at most every 25 ms; the reply takes tens of ms: none within 80 ms, one within 250 ms) with a 300 ms timeout and a back-off to 500 ms after misses. A pushing module is not polled.
- Sonar bug: the measured reply `f0 03 63 0f 01 00 00 58 1c 04 6e f7` is decoded correctly at block 3 (header `03 63 0f 01`, polled with that block since enumeration). Its five groups are the binary32 `300.0`, the module's out-of-range value, which the contract reports as `unavailable` with `None` (`tests/test_drivers_push.py::test_measured_block3_reply_decodes_to_no_echo`; the registry decoder gives 300.0 too). Sequence increments because the reply is valid. A real range appears with an object in front (3 cm to 3 m); `drivers()['ultrasonic']['no_echo']` counts out-of-range replies.

## quad_color

- Hardware: `m_quad_color_sensor` (mBuild `0x6320`, block 4 measured), with a light output.
- Protocol: lights `set_light_color` (16) and `set_rgb_color` (17), one `BYTE`; `get_color` (command 6) reply four `BYTE` values; `set_color_report_mode` (124) pushes it.
- API: `quad_color_next_frame`, `quad_color_on_frame`, `quad_color_read`; `native_core.color_light(mode, ...)` (named API, PROVISIONAL until mapped on hardware), `color_light_raw(cmd, value[, block][, model])`, `color_sensor()` -> `(values, receipt_us, sequence, validity)`, `report_mode('quad_color', mode, period_ms)`.
- Camera observations (cmd 16 values 0..7: magenta, green, cyan, cyan, ?, blue, ?, cyan; cmd 17: 0 white, 1 magenta, 2 red, 3 red; never fully off) are not yet a mapping; use `color_light_raw` to explore.
- Health: `mode`, `push_rx`, `poll_rx`, `fallbacks`. The meaning of the four colour bytes is not in the registry; they are exposed raw.
- On-chip: pushes `get_color` every 100 ms (report mode byte 2 as for the ultrasonic, unverified on this module); polls every 100 ms when pushes are absent.

## battery

- Hardware: starter shield pack voltage.
- Protocol: `power_get_battery_voltage` (command 0x71), seven-bit binary32 volts, every second (1 Hz); accepted 2.0 to 5.5 V.
- API: `mbuild_poll`, `native_core.battery()`.
- On-chip: none usable (no report mode on `0x6707`).

## chain

- Hardware: mBuild UART chain behind the shield.
- Protocol: `query_version` on block 0 then `assign_id(2)`, or probe blocks 2..8 after a reset (`docs/LED.md`).
- API: `mbuild_enumerate`, `mbuild_block_for_type`, `native_core.modules()`, `native_core.mbuild_enumerate()`.
- Health: `block` = number of modules found; `errors` counts enumerations that found none. Enumeration re-arms the push configuration of ultrasonic and quad colour.

## leds

- Hardware: AW9523B at 0x58 (LED rail) and 0x5B (LED die sinks) on the CyberPi I2C bus (GPIO18/19).
- Protocol: hardware LED mode with per-channel DIM, written only on change (`docs/LED.md`).
- API: `board_io_leds`, `board_io_leds_off`, `board_io_set_brightness`; `native_core.leds*`.
- Health: `errors` = I2C errors, `rate_hz` = executed frame rate.
- On-chip: the AW9523B current sinks and DIM registers do the dimming.

## lcd_pins

- Hardware: AW9523B 0x58 port 1: D/C bit 4, RESET bit 5, backlight bit 7; the ST7789 is driven by SPI from `status_display.py`.
- API: `board_io_lcd_pins(set, clear)`, `native_core.lcd_pins`.
- Health: `rate_hz` = pin updates, `errors` = writes that did not reach the chip.

## imu

- Hardware: CyberPi IMU at I2C 0x69 (MPU-6050-compatible map) on the board_io bus.
- Protocol: DLPF, 200 Hz sample-rate divider, 14-byte FIFO packets (accel, temp, gyro) drained every 20 ms; direct gyro reads as fallback.
- API: `openmbot_imu_read`; health in `native_core.health()` (`imu_*`).
- On-chip: FIFO, DLPF and sample-rate divider, plus wake-on-motion (WOM) running alongside the FIFO.
- Wake-on-motion (`imu_wom.h`, MPU-6886 semantics, **provisional**: the chip answers WHO_AM_I 0x2E and is an unidentified variant). Thresholds `ACCEL_WOM_X/Y/Z_THR` 0x20..0x22 (LSB = 4 mg per the 6886 datasheet, default 50 mg -> register 13), `ACCEL_INTEL_CTRL` 0x69 = 0xC0 (bit7 enable, bit6 compare with the previous sample), `INT_ENABLE` 0x38 = 0xE0 (bits 5..7 = X/Y/Z), `INT_STATUS` 0x3A bits 5..7. The IMU task reads INT_STATUS (one single-byte read) once per FIFO cycle; the read clears the bits for both pulsed and latched INT pin settings, so `INT_PIN_CFG` is left alone. Events within 200 ms of the last counted one are debounced. A change of `native_core.wom_threshold(mg)` is applied by the task within one cycle.
- WOM API: `native_core.motion_event() -> (count, last_us, axes)` (`last_us` esp_timer us, 0 = none; axes bit0 X, bit1 Y, bit2 Z), `native_core.wom_threshold(mg=None)`, `health()['imu_wom_count']` and `['imu_wom_last_ms_ago']` (None until the first event). `lights.character()` shows `alert` for 1.5 s on an event and resets its sleepy timer. The status display has no idle/sleep state, so it is unchanged. Estimation does not use WOM yet (follow-up: "no WOM for N s" as an extra stationary hint, which needs a threshold tuned against drive vibration first).
- Measured on the robot (2026-12-14, IMU task paused): IMU at 0x69, WHO_AM_I 0x2E; single-byte reads are reliable, 32-byte bursts are garbled; no hardware timestamp or counter register; registers 0x20..0x22 are writable (0x55 read back); `ACCEL_INTEL_CTRL` 0x69 reads 0x00 at reset; `INT_STATUS` at 0x3A. The INT pin does not follow on any free ESP32 GPIO (13, 14, 22, 23, 25, 27, 32..36, 39 tested as inputs). It may go to an AW9523B input; `native_core.expander_inputs() -> (p0_58, p1_58, p0_5b, p1_5b)` reads the input ports 0x00/0x01 of both expanders through the board task without changing any pin configuration, and `scripts/imu_int_probe.py` toggles INT polarity/latch/data-ready while printing them. Whether WOM fires on this chip is verified with the same script (tap self-test).

## bus (UART2 pipeline)

`mbuild_poll` never blocks on one module. Every received byte goes through one stream parser; replies are matched by header (block, type, command, plus the port for encoders) whenever they arrive, so the slow ultrasonic no longer stalls encoders, battery or colour. At most one request per sensor and three on the bus are outstanding (the quad colour poll counts); an expired request counts a miss and is retried on its next slot (ultrasonic backs off, and accepts a reply up to one more timeout late; fast sensors take no late replies and wait one period). The receive ring is never flushed in the steady state (only enumeration and the bring-up probe flush, then forget in-flight requests). Freshness is unchanged: a sample's `receipt_us` is the time its reply was read; samples are current for 2 x the table period in `native_core.c` (encoders 80 ms).

`native_core.drivers()['bus']`: `tx_bps`, `rx_bps` (bytes per second over the last second, tx includes motor and light frames), `outstanding`, `misses`, `late`, `malformed` (frames dropped by the parser), `tx_bytes`, `rx_bytes`, `sonar_max_latency_us`, `encoder_max_latency_us`.

## Hardware checklist

1. `native_core.drivers()` lists nine rows; ultrasonic `block` 3, quad_color `block` 4.
2. Wave a hand 10 to 50 cm in front of the ultrasonic: `sonar()` becomes `fresh` with a distance; with nothing in range it reports `unavailable` and `no_echo` grows.
3. `drivers()['ultrasonic']['mode']` is `push` and `push_rx` grows at about 32 Hz. If it stays `poll` with `fallbacks` growing, try `report_mode('ultrasonic', 2, 30)` (mode byte 2 is the measured periodic mode).
4. Same for `quad_color`; check `color_sensor()` changes over coloured paper.
5. Raised-wheel drive: motion unchanged; `drivers()['shield_motor']['sent_keepalive']` grows while holding a speed, and the wheels do not stutter.
6. Async acquisition: `drivers()['encoders']['rate_hz']` about 100 (two wheels x 50 Hz), `battery` about 1, `ultrasonic` at its natural rate (push 32 Hz, or poll 4 to 16 Hz) while encoders stay at 100; `bus['tx_bps']` and `['rx_bps']` a few kB/s at most, `outstanding` <= 3, `malformed` not growing, `bus['misses']` small. Compare `encoders` rate with the ultrasonic polling (`report_mode('ultrasonic', 0, 30)`) against the old firmware.
7. Map `color_light_raw(16, v)` and `(17, v)` and report which value is off.
