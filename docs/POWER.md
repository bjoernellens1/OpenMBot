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