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
| Quad colour pushes `get_color` (report mode, command 124): on change (mode 1) with a 1 s keep-alive, periodic (mode 2) as the fallback | implemented, hardware unverified | registry :341-359 `set_color_report_mode (BYTE, long)`; see `## quad_color` |
| Shield encoders/battery push | skipped (checked again: the battery stays a 1 Hz poll, now sent only in the gaps between encoder requests) | `0x6707` has no report-mode command in the registry (request list: car_*, servo_*; battery/encoder only as queries). `0x6708` (challenge shield) has `*_report_mode`, not our board |
| Shield motor: setpoint only on change plus keep-alive | implemented | the shield already runs the speed loop (`car_spd_mode_apiece`); resend rate dropped from 20 Hz to change (>= 20 ms apart) plus 75 ms keep-alive under the 150 ms shield expiry (unmeasured) |
| IMU wake-on-motion / motion-detect interrupt | implemented (polled), hardware unverified | WOM comparator armed next to the 200 Hz FIFO and polled through INT_STATUS; the INT pin is not used (see `## imu`) |
| LED hardware DIM only on change | already in place | `docs/LED.md` |

Report-mode BYTE values: `2` = periodic push (`MBUILD_REPORT_PERIODIC`, measured on the ultrasonic), `1` = on change (`MBUILD_REPORT_ON_CHANGE`, tried on the ultrasonic without pushes; assumed for the quad colour sensor and demoted to `2` automatically when it fails, see `## quad_color`); the registry gives the type (`BYTE`) but not the values. `native_core.report_mode(name, mode, period_ms)` changes it on hardware without a rebuild. Measured: none of the push offloads has been seen on hardware yet.

Fallback: a push is trusted while one arrived within two periods. Without pushes the driver falls back to request/reply polling (`fallbacks` counter), and re-sends the report-mode frame every 2 s while silent. Block 0 (not enumerated, e.g. QEMU) never enables push mode: behaviour is the previous polling at block 1. Receipt times of pushed frames are the time the acquisition task parsed them (up to one scheduling pass, a few ms, after arrival).

## shield_motor

- Hardware: mBot2 starter shield (mBuild type `0x6707`, block 1), UART2 GPIO15/21 at 921600 baud.
- Protocol: `car_spd_mode_apiece` (command 5, float left/right rpm, long duration, two SHORT) and `car_stop` (command 9); encoders in `mbuild_frames.c`, golden bytes in `tests/test_mbuild_motor_frames.py`. Fire-and-forget, no reply.
- API: `shield_motor_decide(state, request, left, right, stop, now_us)` returns idle / send speed / send stop; `mbuild_write_motor`.
- Health row: `ok` = last write succeeded, `errors` = failed writes, `rate_hz` = frames per second, plus `sent_changed`, `sent_keepalive`.
- On-chip: the shield runs the wheel speed loop and its own expiry (`MOTOR_SHIELD_MS` = 150).

## encoders

- Hardware: shield encoder motors, ports 1/2; the right encoder is mirrored on the physical build.
- Protocol: `encoder_motor_get_positon` (command 0x1a) requested every 20 ms per wheel (50 Hz, one outstanding request per wheel, replies matched by header and port), reply payload port byte plus a seven-bit binary32 degrees value. The command takes one port byte, so both ports cannot share one request frame (no multi-port query is known).
- Schedule (`mbuild_schedule.h`, also the host test's table): encoders are priority slots with a 12 ms reply budget (measured shield round trip 1 to 3 ms) and a late grace to 19 ms; a miss keeps the schedule instead of costing a whole extra period (it used to wait one more period: a 20 ms budget on a 20 ms period turned every slow reply into 40 ms). Two of the four bus places are reserved for the encoders (the old cap of three was filled by a polled sonar, the colour poll and a getter waiting for its 50 ms timeout, which blocked both wheels). The battery (1 Hz), the rotating power getters (about 1 Hz for the set), a polled sonar and the colour poll are low priority: they go out only right after the encoders were served (none in flight, none due within 4 ms), or when 100 ms overdue, so they cannot hold the shield between two encoder requests. The bus accounting lets the light-sleep lock stay for 30 ms after the last request so the 20 ms schedule does not pay a wake-up per request.
- Host measurement (`tests/test_mbuild_schedule.py`, the firmware's engine and table against a simulated shield): 100 Hz with 1 to 3 ms replies, with jitter, a polled sonar and the colour poll; the old schedule falls to about 90 Hz when battery/getter replies take 45 ms. The 60 Hz seen on the robot is therefore not explained by the schedule logic alone: check `health()['encoders']` (below) for the shield's real latency and the send lag.
- API: `mbuild_poll`, `mbuild_set_polled`, `native_core.encoders()`.
- Health: one row for both wheels (`errors` counts missed replies). `native_core.health()['encoders']` (last full second): `rate_hz` (both wheels, target 95 to 100), `left_hz`, `right_hz`, `mean_latency_us` and `max_latency_us` (request to reply), `max_lag_us` (a request sent later than its due time: acquisition task delay), `sent`, `misses`.
- On-chip: none usable (no report mode on `0x6707`).

## ultrasonic

- Hardware: `m_led_ultrasonic_sensor` (mBuild `0x630F`), block assigned at enumeration (block 3 measured). Eight eye LEDs on the same module.
- Protocol: `get_centimeter` (command 1) reply `F0 blk 63 0F 01 <5 groups of binary32 cm> cs F7`; `set_report_mode` (command 127, `BYTE` mode, `long` period ms) makes the module push the same frame. Eyes: `set_led_bri` (command 2).
- API: `ultrasonic_config_frame`, `ultrasonic_on_frame`, `ultrasonic_push_active`, `ultrasonic_take`; `mbuild_decode_sonar`; `native_core.sonar()`, `sonar_eyes()`, `report_mode('ultrasonic', mode, period_ms)`.
- Health: `mode` (`push` or `poll`), `push_rx`, `fallbacks`, `no_echo`.
- On-chip: periodic push (report mode byte 2, measured on hardware: 1, 3 and 0 do not push; 32 Hz at a 30 ms period; short-range <3 m arenas can lower to 20 ms via `report_mode('ultrasonic', 2, 20)`) is the default and replaces polling. Without pushes the engine requests `get_centimeter` as fast as the module answers (at most every 25 ms; the reply takes tens of ms: none within 80 ms, one within 250 ms) with a 300 ms timeout and a back-off to 500 ms after misses. A pushing module is not polled. Pushed frames received inside `mbuild_poll()` are published to the snapshot immediately on the same pass (`< 50 us` latency) and wake the estimator when SLAM is active; `publish_bus()` snapshots are throttled to 10 Hz to reduce CPU0 spinlock overhead.
- Sonar bug: the measured reply `f0 03 63 0f 01 00 00 58 1c 04 6e f7` is decoded correctly at block 3 (header `03 63 0f 01`, polled with that block since enumeration). Its five groups are the binary32 `300.0`, the module's out-of-range value, which the contract reports as `unavailable` with `None` (`tests/test_drivers_push.py::test_measured_block3_reply_decodes_to_no_echo`; the registry decoder gives 300.0 too). Sequence increments because the reply is valid. A real range appears with an object in front (3 cm to 3 m); `drivers()['ultrasonic']['no_echo']` counts out-of-range replies.

## quad_color

- Hardware: `m_quad_color_sensor` (mBuild `0x6320`, block 4 measured), with a light output.
- Protocol: lights `set_light_color` (16) and `set_rgb_color` (17), one `BYTE`; `get_color` (command 6) reply four `BYTE` values; `set_color_report_mode` (124) pushes it.
- API: `quad_color_next_frame`, `quad_color_on_frame`, `quad_color_read`; `native_core.color_light(mode, ...)` (named API, PROVISIONAL until mapped on hardware), `color_light_raw(cmd, value[, block][, model])`, `color_sensor()` -> `(values, receipt_us, sequence, validity)`, `report_mode('quad_color', mode, period_ms)`.
- Camera observations (cmd 16 values 0..7: magenta, green, cyan, cyan, ?, blue, ?, cyan; cmd 17: 0 white, 1 magenta, 2 red, 3 red; never fully off) are not yet a mapping; use `color_light_raw` to explore.
- Health: `mode`, `push_rx`, `poll_rx`, `fallbacks`, `report_mode` (1 on change, 2 periodic, 0 off), `keepalives`, `demotions`. The meaning of the four colour bytes is not in the registry; they are exposed raw.
- On-chip: default report mode is ON CHANGE (byte 1, period 100 ms): no request slot is used while the scene is quiet. The driver adds a keep-alive: with no frame for 1 s it sends one `get_color` query, whose reply refreshes the sample age, so a silent scene and a dead module are told apart. A keep-alive reply that differs from the last sample although no push arrived means the module did not report the change; after two of those the driver switches to periodic push (byte 2, pushes every 100 ms), and with no frames at all for 2 s it re-sends the report mode and polls every 100 ms. Freshness: `color_sensor()` is `fresh` for 2 s in on-change mode (two keep-alive periods) and 1 s otherwise; the pushes are trusted for 2 x the keep-alive. `report_mode('quad_color', 1|2|0, period_ms)` overrides the mode.
- LED brightness is unsupported. In the 2026-12-15 bench test, scaling the three channel values in `set_rgb_color` changed the selected LED colour. The module treated the bytes as a colour or preset selector. The automatic brightness policy has been removed. `native_core.color_light_brightness` raises `NotImplementedError`, `OPENMBOT_HW.periph_actual[11]` reports 255, and the `color` peripheral command accepts only `param3 = 0`. Use the explicit `native_core.color_light` command for colour selection. In the webcam sweep, `set_light_color` mode 0 appeared green, and the LEDs cycled through colours while measuring. No off or dim state was observed for modes 0–7. Deep sleep leaves the quad LED colour alone.

## battery

- Hardware: starter shield pack voltage.
- Protocol: `power_get_battery_voltage` (command 0x71), seven-bit binary32 volts, every second (1 Hz); accepted 2.0 to 5.5 V. The shield `0x6707` has no push for it, so it stays a poll, sent in a gap between encoder requests (low priority, never later than 100 ms past its due time); freshness is unchanged (2 s).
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
- Protocol: DLPF matched to ODR (`imu_rate.h`), configurable 200/250/333/500/1000 Hz sample-rate divider (default target `OPENMBOT_IMU_ODR_HZ = 500` Hz when validated bursts are active, auto-capped to 200 Hz if byte-wise fallback or a runtime burst guard trips so the 400 kHz I2C bus never saturates), 14-byte FIFO packets (accel, temp, gyro) drained every 8–10 ms in burst mode (20 ms byte-wise), 64-sample high-rate ring (`openmbot_imu_drain()` / `native_core.imu_samples()`), WOM `INT_STATUS` polling throttled to 20 Hz in active mode, task on CPU1 priority 4; direct gyro reads as fallback.
- API: `openmbot_imu_read`, `openmbot_imu_drain`, `openmbot_imu_set_rate_hz`; MicroPython `native_core.imu_rate([hz])`, `native_core.imu_samples([cursor[, max_n]])`; health in `native_core.health()` (`imu_*`, and `health()['imu']` including `target_hz`, `active_hz`, `dlpf`, `poll_ms`, `ring_seq`).
- Read path cost: the FIFO is read byte-wise because bursts were garbled on this clone. One single-byte transaction is about 36 bit times plus the driver overhead (roughly 150 to 200 us at 400 kHz), 14 per packet plus two for the FIFO count: about 2 to 3 ms per packet and 40 to 55 % of the shared I2C bus at 196 Hz (the LEDs and the LCD pins share it). One burst of a few packets costs one address phase and 9 bit times per byte, about 0.4 ms per packet. `imu_burst_check.h` validates bursts at every configuration (boot, after a probe hold, after low power): the FIFO is filled and 4 pairs per rung (1, 2, 4 packets) are read, N packets byte-wise then N as one burst; every packet must be sane (accel norm 0.6 to 1.4 g, plausible temperature, gyro unsaturated), the 2N packets must form a continuous stream (accel and gyro steps below 1500 counts, temperature below 100) and the FIFO count afterwards must be whole packets. The largest passing rung is the burst size; none passing keeps byte-wise reads (the old behaviour). In use, three consecutive temperature jumps between packets turn bursts off again (`guard_trips`). The robot must be roughly level and not moving during the check, otherwise it fails safe to byte-wise.
- FIFO is the normal mode; the 100 Hz register polling is the fallback. Bring-up (`fifo_bring_up()` in `imu.c`, decisions in `imu_fifo_policy.h`, host tests `tests/test_imu_fifo_policy.py`) runs in `configure()`, the single entry for boot, probe-hold release, low-power exit, `DEVICE_RESET` and the gyro recovery. The chip keeps its registers across a soft reboot and across `configure()`, including the armed wake-on-motion comparator, so every bring-up now disarms WOM (`INT_ENABLE`, `ACCEL_INTEL_CTRL`) and clears `USER_CTRL` first; WOM is re-armed at the end of `configure()`. A bring-up that ends without FIFO is repeated once after a `DEVICE_RESET`; a driver that still ends in polling mode retries in the background after 10 s, 30 s and then every 120 s (never in low power or under a probe hold). `health()['imu']` adds `fifo` (bool, FIFO mode active), `fifo_count` (FIFO_COUNT high-water in bytes, 1024 = full), `fifo_stage` (0 = FIFO active, else where the last bring-up ended: 1 FIFO_EN/USER_CTRL write, 2 FIFO_COUNT read, 3 no packet after the settle time, 4 FIFO full after the reset, 5 first packet read failed, 6 first packet not about 1 g in either order), `fifo_stage_count` (the count that attempt saw), `fifo_attempts` and `fifo_retries`. `read_us`, `read_us_max` and `guard_trips` were measured but never copied into the published state (they read 0 in every mode); they are published now and cover byte-wise and burst reads alike.
- When a MAVLink peer is active and direct gyro reads are healthy, the driver defers the optional FIFO retry and rechecks once per second. It resumes the retry after the peer expires. Startup configuration and gyro-fault recovery retain their normal retry policy. See [the stationary timing capture](TIMING.md#dashboard-pose-and-transport-profiling).
- I2C load of the IMU (400 kHz, 2.5 us per bit; a single-byte register read is about 36 bits = 90 us on the wire and 150 to 200 us with the driver overhead, i.e. the 175 us used here; a read of N bytes is about 27 + 9 N bits). Per 20 ms cycle at 196 Hz (about 4 packets), plus the FIFO count (2 single-byte reads, the register block is read byte-wise unless `burst_regs` validated) and the WOM `INT_STATUS` read:

  | mode | transactions/s | bus time/s | share of the bus |
  |---|---|---|---|
  | polling, byte-wise registers (what the robot ran: 14 single-byte reads per 100 Hz sample, plus WOM) | about 1500 | about 260 ms | about 26 % (100 Hz only) |
  | FIFO byte-wise, 196 Hz (the pre-burst design) | about 2950 | about 520 ms | about 52 % |
  | FIFO burst of 4 packets (this change) | about 200 | about 100 ms (50 bursts of 56 bytes: 1.5 ms each, plus 150 short reads of 175 us) | about 10 % |

  The LED driver and the LCD pins share the bus; their traffic is event driven and small (a few short writes per change), so the burst mode leaves about 90 % of the bus to them and to the 30 ms encoder/colour polling where the byte-wise FIFO left under half. These are estimates from the bit counts; the measured value to compare is `read_us` (about 400 us per packet or less in burst mode against 2000 to 3000 byte-wise).
- `native_core.imu_read_mode([mode])`: 0 auto (validate), 1 byte-wise, 2 burst without validation (probe); the task reconfigures within about a second. `health()['imu']`: `read_mode` (`byte` or `burst`), `requested`, `burst_packets`, `check` (`pass`/`fail`/`pending`), `check_reason` (0 ok, 1 bad packet, 2 not continuous, 3 misaligned count, 4 I2C error, 5 no FIFO), `check_pairs`, `step_accel`/`step_gyro`/`step_temp` (largest continuity steps seen), `read_us` (average FIFO read cost per 14-byte packet, from `esp_timer`), `read_us_max`, `guard_trips`, `rate_hz`.
- On-chip: FIFO, DLPF and sample-rate divider, plus wake-on-motion (WOM) running alongside the FIFO.
- Wake-on-motion (`imu_wom.h`, MPU-6886 semantics, **provisional**: the chip answers WHO_AM_I 0x2E and is an unidentified variant). Thresholds `ACCEL_WOM_X/Y/Z_THR` 0x20..0x22 (LSB = 4 mg per the 6886 datasheet, default 50 mg -> register 13), `ACCEL_INTEL_CTRL` 0x69 = 0xC0 (bit7 enable, bit6 compare with the previous sample), `INT_ENABLE` 0x38 = 0xE0 (bits 5..7 = X/Y/Z), `INT_STATUS` 0x3A bits 5..7. The IMU task reads INT_STATUS (one single-byte read) once per FIFO cycle; the read clears the bits for both pulsed and latched INT pin settings, so `INT_PIN_CFG` is left alone. Events within 200 ms of the last counted one are debounced. A change of `native_core.wom_threshold(mg)` is applied by the task within one cycle.
- WOM API: `native_core.motion_event() -> (count, last_us, axes)` (`last_us` esp_timer us, 0 = none; axes bit0 X, bit1 Y, bit2 Z), `native_core.wom_threshold(mg=None)`, `health()['imu_wom_count']` and `['imu_wom_last_ms_ago']` (None until the first event). `lights.character()` shows `alert` for 1.5 s on an event and resets its sleepy timer. The status display has no idle/sleep state, so it is unchanged. Estimation does not use WOM yet (follow-up: "no WOM for N s" as an extra stationary hint, which needs a threshold tuned against drive vibration first).
- Measured on the robot (2026-12-14, IMU task paused): IMU at 0x69, WHO_AM_I 0x2E; single-byte reads are reliable, 32-byte bursts are garbled; no hardware timestamp or counter register; registers 0x20..0x22 are writable (0x55 read back); `ACCEL_INTEL_CTRL` 0x69 reads 0x00 at reset; `INT_STATUS` at 0x3A. The INT pin does not follow on any free ESP32 GPIO (13, 14, 22, 23, 25, 27, 32..36, 39 tested as inputs). It may go to an AW9523B input; `native_core.expander_inputs() -> (p0_58, p1_58, p0_5b, p1_5b)` reads the input ports 0x00/0x01 of both expanders through the board task without changing any pin configuration, and `scripts/imu_int_probe.py` toggles INT polarity/latch/data-ready while printing them. Whether WOM fires on this chip is verified with the same script (tap self-test).

## bus (UART2 pipeline)

`mbuild_poll` never blocks on one module. Every received byte goes through one stream parser; replies are matched by header (block, type, command, plus the port for encoders) whenever they arrive, so the slow ultrasonic no longer stalls encoders, battery or colour. At most one request per sensor and four on the bus are outstanding (the quad colour poll counts; two places are reserved for the encoders, see `## encoders`); an expired request counts a miss and is retried on its next slot (ultrasonic backs off, and accepts a reply up to one more timeout late; the encoders accept a reply up to 19 ms after their request and keep their schedule after a miss). The receive ring is never flushed in the steady state (only enumeration and the bring-up probe flush, then forget in-flight requests). Freshness is unchanged: a sample's `receipt_us` is the time its reply was read; samples are current for 2 x the table period in `native_core.c` (encoders 80 ms).

`native_core.drivers()['bus']`: `tx_bps`, `rx_bps` (bytes per second over the last second, tx includes motor and light frames), `outstanding`, `misses`, `late`, `malformed` (frames dropped by the parser), `tx_bytes`, `rx_bytes`, `sonar_max_latency_us`, `encoder_max_latency_us`.

## Hardware checklist

1. `native_core.drivers()` lists nine rows; ultrasonic `block` 3, quad_color `block` 4.
2. Wave a hand 10 to 50 cm in front of the ultrasonic: `sonar()` becomes `fresh` with a distance; with nothing in range it reports `unavailable` and `no_echo` grows.
3. `drivers()['ultrasonic']['mode']` is `push` and `push_rx` grows at about 32 Hz. If it stays `poll` with `fallbacks` growing, try `report_mode('ultrasonic', 2, 30)` (mode byte 2 is the measured periodic mode).
4. Same for `quad_color`; check `color_sensor()` changes over coloured paper.
5. Raised-wheel drive: motion unchanged; `drivers()['shield_motor']['sent_keepalive']` grows while holding a speed, and the wheels do not stutter.
6. Async acquisition: `health()['encoders']['rate_hz']` at least 95 (check `max_latency_us`, `max_lag_us`, `misses` if not), `drivers()['encoders']['rate_hz']` about 100 (two wheels x 50 Hz), `battery` about 1, `ultrasonic` at its natural rate (push 32 Hz, or poll 4 to 16 Hz) while encoders stay at 100; `bus['tx_bps']` and `['rx_bps']` a few kB/s at most, `outstanding` <= 4, `malformed` not growing, `bus['misses']` small. Compare `encoders` rate with the ultrasonic polling (`report_mode('ultrasonic', 0, 30)`) against the old firmware.
7. Map `color_light_raw(16, v)` and `(17, v)` and report which value is off.
8. IMU: `health()['imu']`: `fifo` True, `fifo_stage` 0, `rate_hz` about 196, `check` is `pass` with `burst_packets` 2 or 4 and `read_us` under 600, or `fail` with `read_us` about 2000 to 3000 (then `native_core.imu_read_mode(2)` and `imu_read_mode(1)` compare the two). `rate_hz` stays 196 to 200 and `guard_trips` 0.
9. Quad colour on change: `drivers()['quad_color']` `report_mode` 1, `keepalives` grows about once a second while nothing moves in front of the sensor, `push_rx` grows when it does, `demotions` stays 0 (1 means the module does not push on change and the driver went to periodic).
10. Colour LEDs: observe the sensor while testing explicit `native_core.color_light` modes. Record any mode that changes light output.


## Attitude and 6D pose

The fused estimate (`estimation.c`) is a 6D pose: x, y, z and roll, pitch, yaw. The new code lives in `attitude_logic.c/.h` (pure float32, no allocation, no ESP-IDF) behind one hook in the estimator task; ODOMETRY (x, y, z, full quaternion, body rates, covariance diagonal) and ATTITUDE publish the same state.

**Filter.** Mahony-style complementary filter on a unit quaternion, with gravity predicted in the body frame (chip axes are assumed robot FLU, x forward, y left, z up; SCALED_IMU/ATTITUDE/ODOMETRY are FRD: y, z negated). Per IMU window (at least 4 samples, about 20 ms at 200 Hz) the bias-corrected gyro (z uses the estimator's bias, x/y bias is its own PI state) propagates the quaternion; the accelerometer corrects it with `kp = 0.667 /s` (time constant 1.5 s, 4x for the first 2 s) and `ki = 0.05 /s^2` on the x/y gyro bias (clamped to 3 deg/s; at rest the bias follows the raw gyro). Before the correction the known linear accelerations are removed in the body frame: forward `dv/dt` of the wheel speed (smoothed 50 ms, differentiated, smoothed 80 ms) on x and centripetal `v * w` (wheel speed times the gyro z rate, left positive for a counter-clockwise turn) on y. The accelerometer weight is the product of: `|a|` within 0.05 g of 1 g (zero at 0.15 g), high-frequency accel energy (bumps, vibration) below 0.10 g rms (zero at 0.40 g), the innovation (sine of the angle between the gyro-propagated and the measured gravity) below 0.03 (zero at 0.12; the limits widen up to 6x after 2 s without accepted windows so a real tilt is never locked out), and no jolt (compensated vector jumps 0.6 g or `|a| > 2 g`, then 0.15 s hold). Weight 0 means the gyro carries the tilt. While the wheels are providing a usable fused heading, a correction about world up aligns that heading with the quaternion. It fades out as the body tilts, and the quaternion remains continuous through vertical and upside down.

**Position.** Wheel travel runs along the 3D body x-axis: a step `ds` climbs `ds * up_x` and shortens the horizontal part by `sqrt(1 - up_x^2)` (up_x clamped to 0.9). The planar fused x/y are untouched; the 6D x/y are those plus an accumulated correction that is exactly zero on a level floor (below `|up_x| = 2.4e-4`), so flat driving matches the old odometry bit for bit. z is up in the estimator and sent as `-z` (FRD). Roll/pitch rates and the covariance diagonal (x/y 3 % of path, z 5 %, roll/pitch 1.5 deg with accelerometer weight or 4 deg gyro-only, yaw 2 deg/m) are filled; unknown entries are NaN.

ODOMETRY converts the quaternion from FLU to FRD by negating its y and z vector components. The separate ATTITUDE stream retains its legacy tilt signs and the HUD can display the corresponding Euler angles. Height uses the body x-axis's vertical component, so forward travel on an uphill slope increases z. While the wheels are stale, fresh orientation is still published with the last wheel position.

The dashboard treats the rendered floor as level and uses a separate IMU travel preview for short pickups. It rotates acceleration into the world frame, learns the stationary baseline and integrates bounded rest-to-rest bursts with quiet wheels and little rotation. Upward acceleration starts the preview. Lateral and fore–aft motion are reported while the preview is above the floor. That preview is for display, and it does not feed height or position into localization.

**Host numbers** (`python3 tests/test_attitude.py`, 200 Hz IMU noise 0.02 g / 0.5 deg/s, 12 bumps/s of 0.3-0.8 g and +/-8 deg/s while rolling, stop-and-go 0.5 m/s with 1 m/s^2 and S-turns up to 1.5 rad/s, bias 0.4 / -0.3 deg/s on x/y):

| scenario | raw RMS roll/pitch | raw peak | filtered RMS roll/pitch | filtered peak |
| --- | --- | --- | --- | --- |
| flat tile, bumps, driving | 3.18 / 2.86 deg | 16.7 deg | 0.39 / 0.32 deg | 1.06 deg |
| slow 15 deg tilt and back, bumps | 3.07 / 2.94 deg | 15.9 deg | 0.62 / 0.40 deg | 1.12 deg |
| gyro bias 0.8 deg/s, last 30 s of 120 s | 0.53 / 0.53 deg | 2.0 deg | 0.06 / 0.06 deg | 0.19 deg |
| constant-radius turn (0.4 m/s, 2 rad/s) | 4.66 / 0.50 deg | 6.4 deg | 0.06 / 0.05 deg | 0.15 deg |

Also tested: 12 deg step lift visible (>= 8 deg) within 0.5 s, 25 deg pick-up within 0.5 s, 5 deg ramp up and down (z and horizontal distance within 2 %), a 10 deg threshold (z back to the truth within 1 cm, no x/y error), flat tile z drift under 1 % of the path. Cost: 74 ns per step on the build host; on the ESP32 (single-precision FPU, 4 atan2f/sqrtf class calls) estimated about 3-6 us per step at 50 Hz, not measured on the robot (`tests/attitude_bench.c`). Static guards (`tests/test_attitude.py`): no allocation or ESP-IDF in the logic, straight-line code without loops.
