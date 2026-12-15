# Power-on self-test (POST)

On boot the robot checks its devices, twitches each wheel a little, then plays a sound and shows a light state. The
boot run is synchronous in `main.py` right after Link TCP and MAVLink are up (about 2-4 s; it needs no thread, so it
also runs when internal RAM is too short for one). A re-run request (`MAV_CMD_USER_3`) is polled by the display loop
(`selftest.poll()`) and runs in a one-shot thread (stack 8192, 6144, 4096; a failure to create it is reported, not
swallowed). Install `/selftest.py` and `/visibility.py` next to `/main.py` (`firmware/core/main_wifi.py` starts it);
without the file nothing changes. Every stage is visible: `selftest.stage` (start, `<check> n/14`, `done <outcome>`,
`failed <where>`), the POST row of the boot list, an event per warning or failing check, and the exception text of a
failed run (docs/STATUS.md "Visibility").

## Checks (in this order, about 3 s with the motor twitch)

| Check | ok | warn | fail |
|---|---|---|---|
| `cpu` | reset reason normal, free heap >= 30 kB, last reset record finished | panic / watchdog / brown-out reset, unfinished reset record, low heap | |
| `i2c` | both AW9523B expanders (0x58, 0x5B) answer | | no answer |
| `imu` | samples arrive, gyro valid, WHO_AM_I 0x2E, gyro < 3 dps, accel 0.85..1.15 g | other WHO_AM_I, gyro not at rest, accel out of range | no samples, gyro invalid |
| `wifi` | connected (value = last IP octet) | configured but not connected | (skipped without Wi-Fi credentials) |
| `mavlink` | task running | | task missing (skipped when Wi-Fi is down) |
| `shield` | state `ok` | chassis off | silent, answering_but_unpowered, needs_power_cycle |
| `battery` | >= 3.6 V | < 3.6 V, or no reading | < 3.4 V |
| `sonar`, `color` | module present, fresh, plausible (sonar 2 cm..4.5 m) | missing, stale, out of range | |
| `lcd`, `leds` | init done / driver ok | | not ok |
| `motor_left`, `motor_right` | see below | weak movement, net drift, aborted by the monitor | no movement, wrong direction, encoder runaway |
| `audio` | a tone was queued without error | queue refused | |

`audio` cannot hear anything and the speaker data pin is still unconfirmed ([AUDIO.md](AUDIO.md)): a silent beep is
never a failure. Charging flags and the shield power-switch getters (117..120) are tentative and not read yet.
Each check has a result (ok, warn, fail, skipped), a reason code and a value. The outcome is the worst result: fail,
then warn, then ok; skipped checks do not count.

## Motor twitch

Left wheel forward then back, then the right wheel, each as one pulse: 30 mm/s at that wheel only (chassis command
15 mm/s linear, 268 mrad/s angular, the other wheel stands still), 140 ms drive, an explicit stop, 200 ms of
observation, a 150 ms lease as the independent expiry. The encoder change from the start of the pulse until the
end of the observation decides: >= 3 deg in the commanded direction ok, 1..2 deg weak (warn), none fail, 2 deg or
more the wrong way fail (wiring). |forward + back| above 6 deg warns. All numbers are in `selftest_logic.h`; they are
unverified on the robot and expected to need tuning (the shield needs about 130 ms to spin up, so a 140 ms pulse at
30 mm/s may measure only a few degrees).

It runs only when the gate passes: shield `ok` and chassis on, battery >= 3.6 V, IMU working, tilt < 15 deg (the
board z axis is assumed vertical), at rest, fresh encoders, and nobody holds motion. Otherwise both motor checks are
skipped with the reason. It takes the normal motion authority as owner `MOTION_SELFTEST` (arm refuses while any
other owner or maintenance holds it; a MAVLink/Link arm during the 1.4 s is refused the same way) and releases it
after each pulse. The IMU monitors every 10 ms and aborts at |accel| 0.3 g from rest (carried or falling), 60 dps
(one wheel alone turns the body at about 15 dps), the own wheel beyond 40 deg, the other wheel beyond 15 deg, an IMU
older than 100 ms, or a lost lease; remaining pulses are skipped.

When it runs: at a real power-on, or on the first boot after an install (image differs from the one booted last,
RTC memory), once per power session; never on deep-sleep wakes, software resets of the same image or later boots
of the session; plus on demand. The ESP32 reports an EN-pin or USB RTS reset as a power-on, so those count as
power-on when the RTC memory was cleared. Setting: `/selftest.json` `{"motor": "on"|"off", "post": "on"|"off"}`,
written by `selftest.configure(motor="off")`; default on. `post: off` disables the whole boot run.

## Lights, sound, screen

| Phase | LEDs | Sound | Screen |
|---|---|---|---|
| checking | cyan chase | | `SELFTEST`, 14 checks ticked off (`OK`, `WN`, `XX`, `--`, `..`) |
| all ok | green wipe, then all green 1.5 s, then the idle breathing | happy beep beep: 1320 Hz 70 ms, 60 ms gap, 1760 Hz 90 ms; happy eyes | `ALL OK`, `14/14 CHECKS OK` |
| warnings | amber, slow pulse, 6 s | one beep, 988 Hz 180 ms; curious eyes | `WARNING` and up to 3 lines (`SONR MISSING`) |
| failure | red on the failed subsystem's LED (blinking 2 Hz), 10 s | low double tone 330 / 262 Hz; sad eyes | `FAILED`, guidance lines |

LED positions: 1 left wheel, 2 power (shield, battery), 3 board (cpu, i2c, imu, lcd, leds, audio), 4 modules and
radio (wifi, mavlink, sonar, color), 5 right wheel. A shield needing a power cycle shows `UNPLUG USB, / CHASSIS OFF
10S, / THEN ON`. Afterwards the normal status display and idle state continue.

## Results

- `native_core.health()['post']` and `native_selftest.record()`: outcome, trigger, motors, running, seq, counts, per-check result and reason.
- MAVLink: STATUSTEXT `POST ok 14/14` / `POST warn: sonar missing` / `POST fail: ...` (INFO / WARNING / CRITICAL; repeated every 5 s, at most 12 times, until a peer has received it), and `OPENMBOT_POST` (id 42200, ids 42200..42219 reserved, [MAVLINK.md](MAVLINK.md)) on change and every 5 s. Host: `MavlinkTelemetry.snapshot()['post']`.
- Rerun: signed `MAV_CMD_USER_3` (31012), param1 = 0 checks only, 1 includes the motor twitch; refused while a motion owner holds the authority. Python: `selftest.run(demand=True, demand_motors=True)`, `selftest.last()`.
- Power inputs come from one function (`power_view()` in `selftest.c`): the unified power-state model (`openmbot_power_state()`: chassis verdict, fresh plausible battery voltage) plus the shield supervisor state.

Safety: [SECURITY.md](../SECURITY.md) "Power-on self-test". See also [POWER.md](POWER.md), [LED.md](LED.md), [AUDIO.md](AUDIO.md).
