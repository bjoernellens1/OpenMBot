# OpenMBot Core Power Management — Design Document

Target: CyberPi (ESP32-D0WD, ESP-IDF 5.5.6).
Source of truth for policy logic: `firmware/core/power_policy.h`.
The power manager (`power.c`) samples inputs every 100 ms, calls `power_policy_step()`,
and applies the returned level. This document describes the design behind that policy.

---

## 1. Goals

1. **Lowest power when unused.** The robot powers down as aggressively as is safe
   while it is not being driven, teleoperated, or serviced.
2. **Instantly ready when used.** As soon as any control input, hold, or motion event
   appears, the robot returns to full-speed operation without a perceptible delay.
3. **Always reachable for the host.** Even in the deepest sleep state, the robot
   periodically checks in with the last known host so the host can always reach it.
4. **Never sleep while busy.** The robot must stay fully awake while:
   - armed (a motion owner holds the lease)
   - driving
   - a teleop client is connected (Link TCP session: web/terminal, dashboard)
   - gamepad mode is on
   - maintenance REPL is active over USB
   - an OTA update is in progress
   - a USB Link link is active (frames within the last 3 s)
   - the host has asked the robot to stay awake (`host_keep_awake`)

---

## 2. Power Levels

Four levels, defined in `power_policy.h`:

### ACTIVE (`POWER_ACTIVE = 0`)
Full speed. No automatic sleep is applied. All hard holds keep the robot at this level.
This is the state whenever the robot is armed, driving, teleoperated, in gamepad mode,
under maintenance, performing OTA, or has an active USB link.

### IDLE (`POWER_IDLE = 1`)
ESP-IDF dynamic frequency scaling (80–240 MHz) and automatic light sleep are enabled.
Wi-Fi is kept associated; the ESP32 wakes at DTIM to listen for incoming frames.
Latency to return to full activity is minimal — light-sleep exit is in the microsecond range.

### STANDBY (`POWER_STANDBY = 2`)
Same frequency scaling and light sleep as IDLE, plus sensors are slowed to save power:
- Wheel encoders polled at 5 Hz instead of full rate.
- Ultrasonic sensor switched to on-change reporting only.
- Display dimmed.
- LED set to an idle breathing pattern.

### DEEP (`POWER_DEEP = 3`)
The ESP32 enters chip-level deep sleep. The RTC timer is the primary wake source (see
§4 for why the IMU cannot wake the chip directly). On each timer wake the robot briefly
powers up, performs a host check-in (§5), and either returns to ACTIVE or sleeps again.
RTC memory preserves counters, the wake reason, and the last known pose across sleep.

---

## 3. Transitions and Defaults

All timing defaults come from `power_config_default()` in the header comments:

| Transition | Condition | Default |
|---|---|---|
| ACTIVE → IDLE | No hold or activity input for `idle_after_ms` | 30 s |
| IDLE → STANDBY | No further activity for `standby_after_ms` | 2 min |
| STANDBY → DEEP | No further activity for `deep_after_ms` | 10 min |
| Any → DEEP | No Wi-Fi connection for `deep_no_wifi_after_ms` and no hard hold | 5 min |
| DEEP check-in | RTC timer fires every `checkin_interval_s` | 60 s |
| DEEP check-in (low battery) | Battery < `low_battery_percent` (15 %) | every 600 s (10 min) |

Setting `deep_after_ms` to 0 disables deep sleep entirely.

**Hard holds** (any one true → ACTIVE):
`armed`, `driving`, `teleop_client`, `gamepad_mode`, `maintenance`, `ota_in_progress`,
`usb_link_active`, `host_keep_awake`.

**Soft activity inputs** that reset the idle timer:
- IMU wake-on-motion event within the last 2 s (`motion_detected`).
- MAVLink traffic from a ground station (`mavlink_peer`).
- Wi-Fi connected and link activity observed.

---

## 4. Wake Sources

### Measured hardware fact (probed 2026-12-14)
The IMU's interrupt pin is **not wired** to any ESP32 GPIO or to the AW9523B I/O
expander inputs. IMU motion therefore **cannot** wake the ESP32 from deep sleep directly.

### Consequences for design

**Deep sleep — RTC timer wake.**
Deep sleep uses the ESP32 internal RTC timer as the wake source. On each timer wake the
firmware:
1. Reads the IMU's latched wake-on-motion (WOM) status over I2C. The IMU stays powered
   during deep sleep and keeps its WOM latch set.
2. If motion was detected, the robot stays awake (returns to ACTIVE).
3. If no motion, it performs the host check-in (§5) and sleeps again.

**ULP coprocessor.**
The ESP32 ULP coprocessor cannot reach the IMU because the I2C pins (GPIO18/GPIO19) are
not RTC GPIOs. The ULP is reserved for future RTC-GPIO wake sources (e.g. a physical
button) once one is identified and wired.

**Light sleep (IDLE / STANDBY).**
Light sleep wakes on Wi-Fi DTIM beacons, UART activity, and internal timers. The robot
stays reachable over the network without additional delay. No IMU intervention is needed
at this level.

**USB and light sleep (`uart0_pm.c`, `uart0_pm_logic.c`).**
Automatic light sleep stops the APB clock that clocks UART0 (the CH340 USB Link / REPL). The Link and the
MicroPython REPL drive UART0 through the raw HAL, so they took no power-management lock: TX bytes were cut
mid-character (the host saw garbage after the first characters, then no startup delimiters or HELLO) and bytes
the host sent while the chip slept were lost. The ROM and bootloader output is not affected (the application
and its power manager are not running yet); the garbled capture came from the application's output. The
following keep USB usable (`uart0_pm_hold()`, pure and host-tested):

| Hold (ESP_PM_NO_LIGHT_SLEEP "uart0") | Window |
|---|---|
| after boot | first 30 s (a host that opens the port resets the board and can always connect) |
| after any UART0 RX byte | 30 s, renewed by every byte |
| around every UART0 TX write (`link_uart_write`, the only Link TX path) | write + 50 ms FIFO drain |
| Link MAINTENANCE (raw REPL) | the whole session; REPL stdout only reaches UART0 in maintenance |
| USB Link frame seen (power-state `usb` host_active evidence) | 30 s after the frame |

`esp_sleep_enable_uart_wakeup(UART_NUM_0)` with `uart_set_wakeup_threshold(UART_NUM_0, 3)` wakes the chip on the
first host bytes; those bytes may be lost. The host tools (`LinkClient.open_usb_session`, used by
`NativeRobot.connect_usb`, `scripts/robot_repl.py`, `provision_wifi.py`, `usb_install.py`) therefore send a wake
preamble of four zero delimiters (ignored by the Link decoder), wait for the startup delimiters only as a hint and
retry HELLO four times with 0.25 s doubling backoff, repeating the preamble.

mBuild UART2 push mode (ultrasonic, quad colour; report period below 100 ms) streams frames at any time. The
lock in `mbuild.c` for it (`mbuild_set_push_active`) had no caller; the power task now sets it from the driver
state every 100 ms, so UART2 stays on the APB clock while a fast push is active. Slower pushes (STANDBY sonar 200 ms,
quad colour 100 ms) are not held: a frame landing in light sleep is lost and the drivers fall back to polling.

Power cost: the lock only blocks light sleep inside the windows above (idle robot with no USB host: boot 30 s only,
then none). Not yet measured on the robot; measure with `scripts/power_watch.py` as STANDBY current with the USB
cable plugged but no port open (should equal the previous value) against a port opened and closed once (extra
current for 30 s, then back).

---

## 5. Host Reachability — "Say Hi"

On every deep-sleep wake the robot performs a check-in sequence:

1. **Connect to Wi-Fi** (using stored credentials).
2. **Send a MAVLink HEARTBEAT** with `system_status = MAV_STATE_STANDBY`.
3. **Send a short check-in datagram** to the last known host address.
4. **Listen for ~3 s** for a reply.

**Reply handling:**
- A MAVLink `COMMAND_LONG` containing a "stay awake" command, or a Link `HELLO` frame,
  sets `host_keep_awake = true` and the robot returns to **ACTIVE**.
- No reply within the listen window → the robot sleeps again.

**Host tooling:** `scripts/robot_wake.py` queues a wake request and answers the next
check-in. The worst-case reach time for the host equals the check-in interval (default
60 s, or 600 s when the battery is below 15 %).

---

## 6. Network Loss

- **While ACTIVE with motion:** the existing Link silence watchdog stops the robot after
  250 ms of silence. This behaviour is unchanged by the power policy.
- **Wi-Fi reconnect:** exponential backoff from 1 s to 30 s.
- **After 5 min without Wi-Fi** and no hard hold: the robot enters **DEEP** with periodic
  check-in. This ensures a robot outside Wi-Fi coverage keeps trying to reconnect without
  draining the battery in a failed connection attempt loop.

---

## 7. Safety Rules

1. **Motion disarmed before any sleep below ACTIVE.** When the policy decides to leave
   ACTIVE, the motion controller is disarmed first. This prevents unexpected actuation
   during the transition.
2. **Deep sleep sends motor stop frames and waits for confirmation.** Before entering
   `POWER_DEEP`, the firmware sends explicit motor stop commands and waits for an
   acknowledgement from the motor controller. Only after confirmation does it enter
   deep sleep.
3. **Maintenance and OTA block sleep.** The `maintenance` and `ota_in_progress` hard
   holds prevent any sleep transition.
4. **Pending-verify OTA slot.** If an OTA slot is in the pending-verify state, it must
   be confirmed (or deep sleep is disabled) before deep sleep is allowed. This prevents
   a failed boot from an incomplete or unverified firmware image.

---

## 8. State Survival Across Deep Sleep

| Survives (RTC memory) | Lost (RAM) |
|---|---|
| Wake count (`deep_sleep_count`) | History ring buffer |
| Wake reason / cause | Python interpreter state |
| Last known pose | All transient runtime variables |
| Check-in host address | Cached MAVLink streams |
| Check-in counters | Telemetry buffers |

RTC memory is preserved across deep sleep on the ESP32-D0WD. The firmware initialises
from this state on each wake.

---

## 9. Observability

The `health()` API exposes the following power-related keys:

| Key | Description |
|---|---|
| `power_level` | Current level (0–3) |
| `power_last_change_ms` | Monotonic ms since boot when the level last changed |
| `wake_cause` | ESP32 deep-sleep wake reason code |
| `deep_sleep_count` | Number of deep sleep cycles since boot |
| `checkins` | Number of host check-in attempts |

Additionally, a `power` row appears in the output of `native_core.drivers()`,
exposing the current level, config values, and state for diagnostic and logging use.

---

## Summary

This document describes the four-level power management design for OpenMBot Core on the
CyberPi (ESP32-D0WD, ESP-IDF 5.5.6). The policy — implemented as pure decision logic in
`power_policy.h` — drives the robot through ACTIVE, IDLE (light sleep with dynamic
frequency scaling), STANDBY (slowed sensors), and DEEP (chip deep sleep with RTC timer
wake). Hard holds ensure the robot never sleeps while driving, teleoperating, or being
serviced. Because the IMU interrupt pin is not wired to the ESP32, deep sleep relies on
the RTC timer; on each wake the firmware reads the IMU's latched WOM status over I2C and
performs a MAVLink-based host check-in so the robot is always reachable. Safety rules
(motion disarm, motor stop confirmation, OTA slot verification) guard every sleep
transition. RTC memory preserves essential state across deep sleep, and the `health()`
API and `native_core.drivers()` expose full power observability.

---

## 10. Full reset

Goal: a reset that also resets every hardware peripheral, as close to a power cycle as the hardware allows.
Call: `native_core.system_reset(3)` (USB REPL), `COMMAND_LONG` `MAV_CMD_PREFLIGHT_REBOOT_SHUTDOWN` with param1 = 3
(signed, [MAVLINK.md](MAVLINK.md)); param1 = 1 / `system_reset(1)` stay the plain reboot (disarm, restart). Only while
disarmed; it starts 200 ms later so the `COMMAND_ACK` leaves first. Source: `firmware/core/hw_reset.c`, the order and
the record are the pure `hw_logic.c` (host tests: `tests/test_hw_logic.py`).

| # | Step | What happens | Verified how |
|---|---|---|---|
| 0 | `motors_stop` | motion disarmed; car stop, `encoder_motor_set_speed` 0 on ports 1 and 2 (acquisition task, UART2 owner) | step result only |
| 1 | `mbuild` | UART2 flushed, baud set to 921600 again, enumeration forgotten, `mbuild_enumerate` from scratch | at least one module or a fresh shield reply |
| 2 | `motors_engage` | speed 0 on both ports again, shield motor driver re-initialised | step result only |
| 3 | `imu` | `PWR_MGMT_1 = 0x80`, 100 ms, reconfigure (`PWR_MGMT_2` cleared, 200 Hz FIFO) | IMU delivers samples again |
| 4, 5 | `expander_58`, `expander_5b` | AW9523B software reset (register 0x7F = 0x00), registers rewritten, LCD pin state and LED frame restored | I2C writes acknowledged |
| 6 | `lcd` | RESET pin (0x58 P1_5) low 10 ms, high, 125 ms wait | pin writes acknowledged (the panel itself cannot be read back) |
| 7 | `audio` | I2S speaker and microphone channels deleted | step result only |
| 8 | `mic_adc` | chassis-sense ADC1 unit released and created again, fresh sample | sample valid |
| 9 | `radio` | Bluetooth (gamepad mode) off, Wi-Fi disconnected and stopped | driver return code |
| 10 | `restart` | deep sleep with a 100 ms timer wake; `esp_restart()` if the sleep cannot be armed | boot follows |

Never `encoder_motor_release` (command 21): it left the motors disengaged after the next boot, so the motors only ever
get speed 0 (a test pins this). Every step is attempted even after a failure (best effort); the per-step result
(`ok`, `failed`, `skipped`, `not_run`) is saved in RTC memory right before the restart and survives it. Read it with
`native_core.last_reset()`, `native_core.health()['hw']['last_reset']`, or `OPENMBOT_HW.reset_*` over MAVLink. The wake
of a FULL reset is marked in RTC memory so the power manager does not take the timer wake for a host check-in.

Why deep sleep and not only `esp_restart()`: a software restart resets the CPU and the digital core but leaves the RTC
domain and the RTC-GPIO pad configuration alone; a deep-sleep wake powers down the whole digital domain (CPU, I2C, SPI,
UART, I2S, Wi-Fi/BT MAC), releases every GPIO and boots through the ROM like a power-on, and the power manager already
uses the same path in the field. It is still not a power cycle:

What can and cannot be reset in software:

| Part | Software reset | Remark |
|---|---|---|
| ESP32 digital domain, peripherals, Wi-Fi/BT | yes (deep-sleep wake) | RTC memory is kept on purpose (reset record) |
| IMU (I2C 0x69) | yes (DEVICE_RESET) | the chip stays powered; only its registers reset |
| AW9523B 0x58, 0x5B | yes (0x7F software reset) | LCD pins and LED frame restored |
| ST7789 LCD | yes (RESET pin) | the controller is initialised again after the boot |
| Speaker amplifier, microphone | channels only | no power pin is known; the data pin of the speaker is unidentified |
| Shield MCU, motor drivers, mBuild chain power | no | the shield holds the battery and the mechanical switch; the mBuild protocol has no known reset or power command, so "mBuild reset" is a bus flush plus re-enumeration. Modules keep their block ids until the supply is cut |
| Chassis rail | no | only the switch (and unplugging USB) cuts it |

`scripts/peripheral_probe.py step reset:<step>` runs each step alone with before and after snapshots and
`find-power-switch` searches for an undiscovered software switch (below).

## 11. Shield recovery

Field incident: with USB connected to the CyberPi, toggling the chassis switch left the shield half powered (USB 5 V
back-feeds it): once it answered with a constant battery and constant encoders while motors and mBuild power were off,
once the chassis LEDs were lit but it was silent and enumeration found nothing. Only unplugging USB and cycling the
switch recovered it.

`shield_supervisor.c` (acquisition task, 4 Hz) classifies `shield_state`:

| State | Condition |
|---|---|
| `ok` | a good shield reply within 2.5 s and none of the below (nothing is classified bad in the first 4 s) |
| `silent` | no reply for 2.5 s |
| `answering_but_unpowered` | replies arrive and (the chassis sense says off, or the wheel stall detector fired twice while the battery value stayed constant for 20 s, or the battery value was constant for 20 s while the modules that once answered are gone) |
| `chassis_off` | silent and the chassis sense says off (expected: switch it on; no enumeration retries, no power-cycle claim) |

Chassis-rail sense: `chassis_sense.c` reads one ADC1 pin once a second (16-sample mean, unit created per sample so
`machine.ADC` is not blocked, but a held ADC1 unit makes the sense report errors). The pin is configurable
(`native_core.chassis_sense(pin, threshold_mv, high_is_on, use)`), default GPIO32, threshold 300 mV, high = on.
**It is published but not used by the classifier until `use` is set**: in the 2026-12 probe the single-sample GPIO32 values
were 148 mV (chassis off) and 507 mV (on), but the 16-bit means of both states were equal (about 8700), whereas GPIO33
swung from 0 to 3085 mV. `scripts/peripheral_probe.py snapshot` records the 16-sample means of GPIO32 and GPIO33 in each
physical state; pick the pin and threshold from that, then `chassis_sense(33, 1500, 1, 1)`.

Hardware result (2026-12-15): GPIO33 is **not** a reliable chassis sense. With USB attached it read about 1650 mV
with the chassis off and about 3070 mV with it on, but with the chassis on and USB unplugged it read only about
1700 mV. The firmware therefore ships with `use = false` (the shield classifier ignores the pin; it is still
published as `chassis_mv` for diagnostics). The power-state model decides chassis on/off from module presence:
the mBuild chain (ultrasonic, quad colour) is powered only by the chassis rail, so modules answering means the
chassis is on, and modules gone while the shield still answers (USB back-feed) means it is off. The shield getters
117/118 also misread with the chassis on and USB unplugged (both 0), so they only vote when no module evidence
exists.

Recovery: on `silent` or `answering_but_unpowered` the first attempt is immediate, then enumeration is retried after 1, 2,
5 and 10 s and every 10 s after that (never 60 s). Each attempt flushes UART2, sets 921600 baud, forgets the enumeration
and enumerates again. When the shield returns, speed 0 is sent to both motor ports (never the release command) and the
state clears. If it stays bad for 30 s after at least 4 attempts the shield reports `needs_power_cycle`: the screen
shows UNPLUG / USB, OFF / 10 S, ON (the display and the LEDs stay on in every power level while this holds), MAVLink
sends the CRITICAL `STATUSTEXT` "Power cycle: unplug USB, chassis off 10 s, on" every 10 s and `OPENMBOT_HW.shield_flags`
bit 0 is set; `native_core.shield_state()` returns `instruction`. Read it with `native_core.shield_state()` or
`health()['hw']['shield']`.

### Silent shield after a plain reboot (open, field finding)

With the chassis on and everything working, a plain CyberPi restart (OTA install, `esp_restart`) can leave the shield
silent for minutes (UART2 rx 0 bytes, no `query_version` answer, sonar and colour unpowered); only USB unplugged plus
chassis off/on recovers it. With the chassis off and USB back-feeding, the shield kept answering across reboots. The
cause is not known; the hypothesis is a glitch on the mBuild TX line while the chip resets and boots. UART2 is TX
GPIO15 (a strapping pin: a weak pull-up input during reset and the ROM/bootloader phase, so the line is not driven)
and RX GPIO21, fixed 921600 baud, and `mbuild_init` runs about a second after the reset in the acquisition task. Variants
to try on hardware, all behind probe flags (`scripts/peripheral_probe.py`), none changes the default behaviour:

| Variant | Mechanism | Probe |
|---|---|---|
| `hold` | a shutdown handler (runs inside every `esp_restart()`, including OTA) drives GPIO15 high and latches it with `gpio_hold_en` (and `gpio_deep_sleep_hold_en` before the FULL reset's deep sleep); the next boot releases the hold after setting the level high | `reboot-test --variant hold` |
| `early` | the first line of `app_main` drives GPIO15 high and keeps the line idle for `idle_ms` before UART2 starts | `reboot-test --variant early --idle-ms 500` |
| `both` | both | `reboot-test --variant both` |
| `plain` | flush, baud 921600 again, query blocks 0..3 | `recover --variant 0` |
| baud sweep | 115200, 57600, 9600, 230400, 460800, 1 Mbaud: did the shield fall back to a default baud? bytes per baud are printed | `recover --variant 1` |
| break / long low | TX held low 30 ms / 300 ms through the UART's TXD inversion, then idle | `recover --variant 2` / `3` |
| assign_id | the broadcast a fresh power-on chain answers (`f0 00 10 02 12 f7`) | `recover --variant 4` |
| idle | 500 ms of silence on a high line | `recover --variant 5` |

The options are stored in RTC memory (`native_core.boot_options(hold, early, idle_ms)`), so they survive restarts but
not a power cycle, and `reboot-test` stores them before the session's closing reset reboots the robot, waits, and
snapshots the shield again. From the fourth failed enumeration attempt the firmware itself runs the recovery variants
(idle, break, assign_id, long low, baud sweep, one per attempt) before enumerating. No mBuild reset, wake or
bootloader-exit command is known; none was found in the code or docs.

## 12. Peripheral power

`native_core.peripheral(name, mode=None, value=0, force=False)` and `native_core.peripherals()` (USB REPL / MicroPython),
the `MAV_CMD_USER_2` command (31011, signed) and `OPENMBOT_HW.periph_*` (MAVLink) switch and report every peripheral.
Mode `auto` follows the power manager level, `on` and `off` override it. The state shown is the actual state read back
from the hardware or its owner (`off`, `on`, `reduced`, `unknown`); `peripherals()` also gives the requested mode and the
last want. `health()['hw']['peripherals']` carries the same.

| Peripheral | auto: ACTIVE / IDLE / STANDBY | Mechanism | Read back |
|---|---|---|---|
| `lcd_backlight` | on / on / off | 0x58 P1_7 | pin output register |
| `lcd_panel` | on / on / off | ST7789 SLPOUT / SLPIN, done by `status_display.py` (it owns the SPI) | the display thread reports it, `unknown` without it |
| `leds` | on / on / off | LED frames darkened and further writes shown dark | gate flag |
| `imu` | on / on / on | gyro standby (`PWR_MGMT_2` 0x07, WOM kept) **only** while the estimator is explicitly paused: `peripheral('imu', 'off', force=True)` (command param4 = 1); `on` or `auto` resumes | low-power flag |
| `sonar` | on / on / reduced | report mode periodic 30 ms, 200 ms in standby, off: report off, eyes off, polling stopped | driver mode and period |
| `color` | on / on / off | report mode (the LEDs are not controlled: the module has no off or dim command, docs/DRIVERS.md) | driver mode |
| `audio`, `mic` | on demand / released / released | I2S channels deleted; explicit `off` also refuses to bring them up again | channel state |
| `bluetooth` | follows gamepad mode | gamepad mode off or on (controller off means the radio is Wi-Fi only) | gamepad radio state |
| `wifi` | on / modem sleep / modem sleep | `esp_wifi_set_ps` NONE, MIN (idle) or MAX (standby); explicit `off` stops the radio (USB only, never over the air) | power-save mode |
| `cpu` | automatic DFS | `value` = ceiling 80 / 160 / 240 MHz, applied by the power task | `cpu_mhz` |

Rules: the always-on estimation rule holds (the IMU stays on by default and `off` is refused without `force`); armed or
driving keeps sonar, colour and IMU on unless explicitly off; a shield that needs a power cycle keeps display and LEDs on;
`auto` peripherals come back as soon as the power manager returns to ACTIVE (any hard hold). The previous STANDBY sensor
slow-down in `power.c` moved into this table. The speaker amplifier has no known enable pin (docs/AUDIO.md), so `audio off`
only stops the I2S clocks and data; the quiescent current of the amplifier and of the chassis side is not switchable.

## 13. Hardware probe

`scripts/peripheral_probe.py` (USB, robot disarmed, Link MAINTENANCE; the robot resets after each run):
`snapshot` (shield state, modules, battery mV trend, encoder liveness, IMU WHO_AM_I and gyro noise, GPIO32 and GPIO33
sense means, peripheral states), `step reset:<step>` and `step periph:<name>:<mode>` (before and after snapshot plus
the differences), `find-power-switch` (dry run by default; `--execute` drives every unused GPIO and the unused expander
pin 0x5B P1_7 high then low for 300 ms and reports where the shield or the mBuild modules dropped out) and `plan`
(prints exactly what would be toggled). There is no current sensor; the battery mV trend is the power proxy.

The power-on self-test that checks the shield, battery and chassis state at boot is described in [SELFTEST.md](SELFTEST.md).

## 14. Power state

One authoritative model on the device answers "what is the robot powered by, and is it safe to move". It is derived
in `power_state_logic.c` (pure, host-tested by `tests/test_power_state.py`) and published by `power_state.c`; every
consumer reads that one snapshot. Everything below marked *tentative* is not confirmed on hardware.

### Hardware facts

- There is one USB-C port, on the CyberPi. It powers the CyberPi **and charges the chassis battery**. "USB present"
  therefore means an external supply exists and charging is possible.
- The chassis has a mechanical power switch. Switch off + USB: the shield MCU is back-fed and still answers on mBuild,
  but the motor stage and the mBuild chain (sonar, colour) are unpowered; what they answer is frozen data.
- Chassis-rail sense: ADC1 GPIO33 reads about 3070 mV (raw ~4060) with the chassis on and about 1650 mV (raw 2181) off
  (`chassis_sense.c`, 1 Hz, threshold 2400 mV, GPIO32 is unreliable).

### Signals

| Signal | Source | Used for |
|---|---|---|
| battery voltage | shield (block 1, 0x6707) getter 113 (existing 1 Hz battery slot) | battery mV, %, level, trend |
| 117 (0x75), 118 (0x76) | shield getters, one byte: 0 chassis off, 1 on (A/B2 measurement) | chassis vote |
| 119 (0x77), 120 (0x78) | shield getters, one byte: A (chassis off + USB) = 2, B2 (chassis on + USB) = 1 | charge state, **tentative table** |
| 121 (0x79), 123 (0x7B) | shield getters, logged raw only (121 = 0x30 in both; 123 = 00 02 04 vs 01 01 04) | meaning unknown |
| GPIO33 | `chassis_sense` ADC | chassis vote |
| module presence | mBuild enumeration (`modules_now`) | chassis vote (modules answer = on) |
| USB Link frame age | CRC-valid Link frame on UART0 (`openmbot_link_usb_frame_age_ms`) | computer connected |

The getters are polled by one pipelined engine slot (`MBUILD_ENGINE_SLOTS` 5, `mbuild.c` `POWER_SLOT`): 117, 118, 119,
120, 121, 123 in rotation, one request every 167 ms (the set about once per second), 50 ms timeout, non-blocking, no
allocation, the engine's PM lock covers the transfer like every other UART2 request. The raw reply bytes and receipt
times are kept in `mbuild_power_raw()`. Debug mode closes this slot together with the battery gate.

### Derivation (`ps_step`, 4 Hz)

- **chassis** {on, off, unknown}: each of GPIO33 (threshold and polarity from `chassis_sense`), 117, 118 (fresh within
  5 s) and module presence (only once modules were seen) votes; the majority wins. Votes against the verdict are
  reported as `conflicts` and `chassis_conflict`; a tie is `unknown`.
- **battery**: mV is fresh only when the reply is at most 2.5 s old **and** plausible (2.8..4.6 V). Percent is 3.3..4.2 V
  linear. Level: `critical` below 3.4 V, `low` below 3.6 V (40 mV hysteresis to leave), `full` at 4.15 V or charge
  complete, else `ok`. Trend: mV per minute over up to 8 samples taken every 15 s (valid after 30 s, a gap over 60 s
  drops the window); rising (>= +2 mV/min) confirms charging, falling (<= -2) contradicts it.
- **supply** {usb_charging, usb_full, battery, unknown}: the 119/120 table (`ps_config_t.map119/map120`, default
  *tentative*: 2 = charging, 1 = not charging or charged) is cross-checked with the voltage. Charging is claimed only
  with evidence (a getter says charging and the trend does not fall, or the trend rises); a getter that says "not
  charging" while the cell is above 4.23 V means a charger holds it there (`usb_full`); "not charging" under 4.2 V
  means on battery; running with the chassis off proves USB supplies the CyberPi. Getters that disagree with each other
  or with the trend raise the `PS_CF_CHARGE` conflict and give `unknown`. **Measurements A and B2 were both
  charging according to the user, yet read 2 and 1: the table may be wrong. The state of B2 is therefore reported as
  `on_usb_full` only through the 4.27 V rule and must be re-checked** with `scripts/power_watch.py` (states still to
  record: chassis on with USB unplugged, a battery charging to full, a low battery).
- **usb** {none, power_only, host_active, unknown}: there is no VBUS or D+ sense on the CyberPi. The CH340 USB-serial
  bridge drives UART0; its DTR/RTS lines only go to EN/IO0 through the auto-reset transistors and no GPIO input reads
  them, so a plugged-in computer cannot be seen without traffic. A computer counts as connected (`host_active`) only
  while a valid Link frame arrived on UART0 within 10 s. External supply without such traffic is `power_only`
  ("USB power (charger or idle computer)": a PC with no port open is indistinguishable from a charger). `none` needs
  evidence (supply = battery). No evidence at all is `unknown`. Host tools that hold the port may send a periodic Link
  frame to be seen as `host_active`; that is optional.
- **operating_state**: `shield_fault` (needs power cycle) > `usb_only_chassis_off` > `on_usb_charging` / `on_usb_full` >
  `battery_critical` > `battery_low` > `on_battery` > `unknown`. Low and critical are operating states only without an
  external supply (on a charger the robot is supplied; `battery_level` still reports them).
- **evidence / conflicts** bitmasks name the signals behind and against the verdict (bits in
  `power_state_logic.h`, decoded by `openmbot/power_state.py`); `confidence` is 0..100.

Transitions are announced by STATUSTEXT after the state held 2 s: `power: chassis on, battery 4.21 V`,
`power: charging`, `power: charge complete`, `power: battery low`, `power: battery critical`,
`power: chassis off, USB power`.

### Stale data

With the chassis off encoders, sonar and colour are **unavailable** (never stale-but-fresh): `openmbot_core_sample_current`
returns false for them, `native_core.encoders()/sonar()/color_sensor()` report `unavailable` with no value, the MAVLink
WHEEL_DISTANCE, DISTANCE_SENSOR and colour streams stop. The battery is fresh only when the reply is new and
plausible. With the chassis state unknown the old reply-age rules apply.

### Behaviour

- **Motion**: arming is refused with an explicit reason instead of "wheel stalled": `MOTION_CHASSIS_OFF` (10) and
  `MOTION_BATTERY_CRITICAL` (11) in `motion_stop_t` (visible in the Link status, `native_core.status()['stop_reason']`,
  OPENMBOT_STATE.stop_reason), MAVLink M3 refusal codes `MAVCMD_CHASSIS_OFF` (15) and `MAVCMD_BATTERY_CRITICAL` (16)
  (temporarily rejected, with a `M3 refuse:` STATUSTEXT). A drive or arm stops at once (control task, 10 ms) with
  `MOTION_CHASSIS_OFF` when the chassis goes off. Critical battery refuses arming only while no external supply is proven.
- **Power manager** (decision): charging with the chassis off **allows deep sleep and makes it sooner** (nothing can
  move, the charger works without the MCU): STANDBY -> DEEP after `charge_deep_after_ms` (default 5 min) instead of 10.
  Every hard hold still wins, so a computer talking over USB keeps the robot awake. `BATTERY_CRITICAL` warns (STATUSTEXT
  CRITICAL, red LED blink, screen card) and after `critical_deep_after_ms` (default 30 s) deep sleeps through every hold
  except an OTA write, to protect the cell. The battery percent that drives the low-battery check-in period is the
  model's.
- **Screen / LEDs** (`status_display.py`, map in `docs/status-display.md`): charging bolt next to `BAT %`, `USB` colour
  (grey none, white USB power, green computer), a `CHASSIS OFF` card, a `BAT CRITICAL` card. LEDs: chassis off + charging =
  slow green pulse on LED 3 (4 s), low = amber blink on LED 5, critical (not charging) = whole bar red at 1 Hz.

### Exposure

- `native_core.health()['power_state']` and `native_core.power_state()` (same dict): `operating_state`, `supply`,
  `chassis`, `usb`, `battery_mv`, `battery_percent`, `battery_level`, `trend_mv_min`, `evidence`, `conflicts`,
  `confidence`, `motion_block`, `raw` (`g113_mv`, `g117`..`g121`, `g123_bytes`, each with `_age_ms`, `chassis_mv`,
  `usb_link_age_ms`). C API for firmware readers: `power_state.h` (`openmbot_power_state()`, `openmbot_power_chassis_off()`,
  `openmbot_power_motion_block()`).
- MAVLink: BATTERY_STATUS `charge_state` (CHARGING / OK / LOW / CRITICAL, UNDEFINED without a fresh battery),
  `battery_remaining`, `voltages[0]`; SYS_STATUS sensors BATTERY, PROPULSION and PROXIMITY (present always, healthy only
  while the chassis is powered); `OPENMBOT_POWER` (42220, `firmware/core/mavlink/openmbot.xml`, on change at most 5 Hz,
  1 Hz keep-alive) with the state, evidence and the raw getter bytes.
- Host: `openmbot/power_state.py` decodes it; `MavlinkTelemetry.snapshot()['power']`, `MavlinkRobot.status_flags()['power']`
  (None when older than 3 s), the web top bar pill (battery %, charging bolt, `USB` / `USB+PC`, `CHASSIS OFF` warning).
- `python3 scripts/power_watch.py ROBOT_HOST [--raw] [--log FILE]` prints every change live over Wi-Fi.
