# DualShock 4 and DualSense teleoperation over Bluetooth Classic

The robot's ESP32 hosts Bluetooth. A PS4 DualShock 4 or PS5 DualSense pairs directly with it for
steering while Wi-Fi, Link TCP and MAVLink keep running. The firmware uses Bluepad32 (Apache-2.0) on BTstack, with the
ESP32 controller exposed through VHCI. MicroPython's own `bluetooth` module stays disabled
(`MICROPY_PY_BLUETOOTH=0`), and the feature is an opt-in build (`OPENMBOT_GAMEPAD=1`).

## Quick start

> **Decision (2026-12-14): use either the gamepad or Wi-Fi teleop, not both at once.** Gamepad mode is
> off by default and Wi-Fi then performs like the Wi-Fi-only image (ping ~18 ms). With gamepad mode on,
> ESP-IDF's Wi-Fi/Bluetooth coexistence puts Wi-Fi into modem sleep, so Wi-Fi round trips spike to
> ~100-380 ms (one or more hotspot DTIM intervals). The DS4 drives directly over Bluetooth and is not
> affected; web/terminal teleop, MAVLink streaming and OTA are meant for gamepad mode off. An access
> point with DTIM 1 would shrink the Wi-Fi penalty.


Install a gamepad build once (see [Build](#build)). For an existing installation, also update
`/status_display.py` from `firmware/core/status_display.py` for the new on-screen indicators.

1. **Pair on the CyberPi.** While disarmed, hold CyberPi **B** for about 1.5 s, then release.
   The LCD shows a 60-second pairing countdown. If Bluetooth was off at boot, the CyberPi
   restarts and opens the pairing window after boot.
2. **Pair the controller.** Hold **Create + PS** (DualSense) or **Share + PS** (DualShock 4)
   until the lightbar flashes. Amber on the lightbar and the middle CyberPi LED indicates a
   connected, disarmed controller. The robot saves the bond.
3. **Choose a limit and arm.** Up/Down on the D-pad selects 25%, 50%, or 100%. Each connection
   starts at 50% in one-stick mode. Hold **L1 + R1 for 1 s** with the sticks centred to arm.
   Both indicators turn green. Press **Circle** or **PS** to stop and disarm.
4. **Reconnect or switch off.** Press **PS** to reconnect a saved controller. If the screen
   shows **BT OFF**, tap CyberPi **B** (or open **HOME → GAMEPAD → BT RADIO** on the on-device menu,
   which prompts for a quick reboot if BT DRAM was released at boot). Hold CyberPi **A** for about
   1.5 s and release (or toggle **GAMEPAD → BT RADIO** off) to switch Bluetooth off while disarmed.
   Bluetooth also switches off automatically after ten minutes with no controller connected
   (`GAMEPAD_IDLE_OFF_MS`) or after five minutes of zero stick/button/trigger activity on a connected
   controller (`GP_IDLE_OFF_MS`, cleanly disconnecting the controller and returning full 2.4 GHz airtime
   to Wi-Fi).

Only one controller is stored. To pair a different controller, first disconnect the old one,
then open a new pairing window. If pairing fails, keep the controller within a few metres and
ensure another host does not connect to it first.

## Controls

| Input | Action |
|---|---|
| L1 + R1 held 1 s, sticks centred | Arm |
| Circle or PS | Stop and disarm |
| D-pad Up / Down | Raise / lower the speed limit |
| D-pad Left | One stick (default). Left stick controls travel and turning |
| D-pad Right | Two sticks. Left stick controls travel, right stick controls turning |
| R2 | Proportional boost within the selected limit |
| Square | Horn |
| Cross | Greeting tone |
| Triangle | Sonar tone. Nearer objects give a higher tone, unavailable readings give a falling tone |

While armed, centre the sticks and release R2 and L1/R1 before changing the limit or layout.
The LCD shows the current layout, limit and arm state. Pairing, connection, arming, disarming
and settings changes have audible cues. The LCD briefly shows the name of a sound effect when
triggered by a face button.

At the 100% setting, the target caps are 400 mm/s and 3.2 rad/s before boost, and 850 mm/s and
4 rad/s with full R2. Turning progressively reduces the travel command by up to 30% to leave
more wheel speed for steering. The existing firmware motor limits still apply. The stick
deadzone is 12% of full deflection. Buttons held during connection or disarm must be released
before a new arm gesture can begin.

## Safety

- The gamepad is a motion owner (`MOTION_GAMEPAD`) in the same authority as Link and Python. It
  never takes ownership while another owner is armed: if arming or the first drive after a pause
  finds another owner, the gamepad disarms and stays disarmed.
- Every report renews a 300 ms lease; the authority's independent expiry stops the wheels if the
  Bluetooth task stalls.
- A disconnect, or an armed controller silent for more than 250 ms, disarms (stop reason
  `link_lost`); the check runs on its own 50 ms timer in the Bluetooth task.
- Stopping (sticks centred) releases the lease; moving again re-arms ownership only if nobody
  else holds it. Circle and PS disarm and require releasing L1+R1 before the next arm.
- Motion starts and stops are still limited by the same stall, encoder-staleness and watchdog
  checks as the other owners.
- Physical motion needs supervision as in [SECURITY.md](../SECURITY.md): test with the wheels
  raised first.

## Software surface

The USB maintenance API remains available for setup and diagnostics. Onboard shortcuts work
without USB. The CyberPi [button definitions](https://github.com/Makeblock-official/CyberPi-Library-for-Arduino/blob/master/lib/cyberpi/src/cyberpi.h)
and [expander implementation](https://github.com/Makeblock-official/CyberPi-Library-for-Arduino/blob/master/lib/cyberpi/src/io/aw9523b.c)
identify A and B on the AW9523B at address 0x58.

- `native_core.gamepad()` returns `None` while no controller is connected, otherwise a dict with
  `mode` (`armed` or `disarmed`), `buttons` (Bluepad32 bit mask: A=1, B=2 (circle), X=4, Y=8,
  L1=16, R1=32), `misc` (bit 0 = PS), `dpad`, sticks `lx ly rx ry` (-512..511, up is negative),
  `l2 r2` (0..1023), `speed_percent`, `steering_sticks` (1 or 2), `cue` (0 none, 1 horn,
  2 greeting, 3 sonar), `lightbar_rgb` and `age_ms` since the latest report.
- `native_core.gamepad_mode(on=None)` returns, or with `on` sets, gamepad mode. Off (the default,
  persisted in NVS `openmbot`/`gpmode`): the BTstack HCI is powered off (`hci_power_control`; the
  ESP VHCI transport then disables the controller) and the coexistence preference is Wi-Fi. With the
  mode off at boot the BTstack task is not started and the Bluetooth DRAM is returned to the heap
  (`esp_bt_controller_mem_release`, docs/MEMORY.md): turning the mode on (or pairing) then only persists it and
  takes effect after the next reboot (`health()['mem']['bt_released']` and `health()['gamepad_reboot_needed']` show the state). On: HCI powered and the radio policy below. Auto-off after
  `GAMEPAD_IDLE_OFF_MS` (10 min) without a connected controller or `GP_IDLE_OFF_MS` (5 min) with a connected controller that has no stick, trigger or button activity.
- `native_core.gamepad_auto_wake(on=None)` queries or enables periodic Bluetooth auto-wake polling
  (persisted in NVS `openmbot`/`gpawake`, default **off** so boot keeps the ~60 KiB BTDM DRAM released).
  When enabled and a controller is bonded, the ESP32 wakes BT HCI for 600 ms of interlaced page scan
  every 5 s (`GP_POLL_WINDOW_MS` / `GP_POLL_INTERVAL_MS`, extending up to 3 s if an incoming ACL
  handshake begins) so pressing **PS** auto-connects in ~1–5 s while keeping Wi-Fi at full ~17 ms speed
  between checks. Polling pauses immediately whenever a Link TCP session, Wi-Fi OTA, maintenance SoftAP,
  non-gamepad motion, or `STANDBY`/`DEEP` power level is active. On hardware, soak-test 100+ cycles
  via `health()['gamepad_poll_cycles']` and `health()['mem']['internal_largest']` before leaving it on
  permanently.
- `native_core.gamepad_pair(on)` turns gamepad mode on, then opens or closes the pairing window (auto-closes after 60 s);
  `native_core.gamepad_pairing()` returns the seconds left, 0 when closed.
- `native_core.health()` adds `gamepad_mode`, `gamepad_powered` (HCI working), `gamepad_connected`, `gamepad_rate_hz` (reports per second) and
  `gamepad_drops` (silent gaps above 250 ms while connected), `gamepad_scan_state` (`pairing`,
  `page_scan` or `off`), `gamepad_pairing_left_s` and `gamepad_radio_changes` (state transitions). `native_core.drivers()` has a
  `gamepad` row with the same rate.

## Build

One command builds the gamepad image (see [BUILD.md](BUILD.md) for requirements: podman or
docker, ~10 GB disk, ~10 min first build):

```sh
scripts/build_gamepad_image.sh                            # prompts for the BTstack licence
scripts/build_gamepad_image.sh --accept-btstack-licence   # non-interactive
```

The script shows the licence notice and refuses to continue unless you accept it. **Licence:**
the build needs Bluepad32 with its BTstack submodule, which is not vendored because BTstack's
BlueKitchen licence allows personal, non-commercial use only — commercial use needs a licence
from BlueKitchen, and the resulting image must not be redistributed commercially (see
[Provenance](PROVENANCE.md)).

The script fetches Bluepad32 at `d49ff7afb30ea29317d913b1fdea4434515cfe6e` with BTstack
(`external/btstack`) at `9edb5d82ea6ec4466a393415d65030929330acdf` into `<work>/gamepad`
(never into the repo), applies `firmware/core/micropython-v1.29.0-gamepad.patch` after the Wi-Fi
patch, and builds with `OPENMBOT_GAMEPAD=1`, `OPENMBOT_BLUEPAD32_DIR=/work/bluepad32` and
`OPENMBOT_GAMEPAD_COMPONENTS=/openmbot/firmware/core/gamepad` (OpenMBot's `btstack_config`,
which overrides the port's) inside the ESP-IDF container. The patch adds
`boards/sdkconfig.openmbot-gamepad` (Classic + LE controller through VHCI, software
Wi-Fi/Bluetooth coexistence, Bluepad32 custom platform, BTstack audio off). It uses a separate
work tree so the standard build is unaffected. Rebuilding after changing the fragment needs the
build directory's `sdkconfig` removed. Install the result over Wi-Fi with
`python scripts/ota_wifi.py <work>/gamepad/build/micropython.bin --host <robot>` or over USB
with `scripts/usb_install.py`.

## Cost and coexistence

Measured on the ESP-IDF 5.5.6 build (not yet on the robot):

- Image: 1,654,144 bytes against 1,268,720 for the Wi-Fi build (+385 KB, +30 %); 1,491,584 bytes
  of the 3 MiB slot remain.
- Internal DRAM: static usage grows by about 93 KB (BT controller and BTstack), which is
  heap that Wi-Fi and lwIP no longer have. OpenMBot's `btstack_config` shrinks BTstack's HCI
  buffers from 24 KB to about 3.5 KB to fit; the stock configuration overflows DRAM by 11 KB.
  PSRAM use is unchanged (BTstack allocates its small pools from the heap).
- Coexistence: Wi-Fi and Bluetooth time-share the radio (`CONFIG_ESP_COEX_SW_COEXIST_ENABLE`).
  The Wi-Fi task and lwIP stay on CPU 1, the Bluetooth controller and the gamepad task on CPU 0
  with the acquisition task (gamepad priority is below it). Expect some Wi-Fi throughput and
  latency loss while a controller streams; Link TCP does not depend on either for safety because
  the motion lease expires independently. Check `native_core.health()` on the robot before relying
  on this: `gamepad_rate_hz` (a DS4 sends tens to a few hundred reports per second) and `gamepad_drops`
  against Wi-Fi traffic.

### Radio policy

With gamepad mode off the Bluetooth host is powered off entirely and `gamepad_scan_state` is `off`;
the table below applies only while the mode is on.

Bluetooth airtime is demand-driven so that Wi-Fi, Link TCP and MAVLink stay fast with Bluetooth
enabled. `apply_radio()` in `drivers/gamepad.c` is the only place that sets it (BTstack's own
gap calls, no Bluepad32 patch; BLE stays off by default):

| State (`gamepad_scan_state`) | When | Bluetooth | Coexistence |
|---|---|---|---|
| `pairing` | `gamepad_pair(True)`, closes after 60 s or when a controller completes pairing | inquiry (and BLE scan if enabled) plus page scan | balance |
| `page_scan` | a controller is bonded but not connected | page scan only, interval 1.28 s, window 11.25 ms (~1 %, standard not interlaced), no inquiry, not discoverable | prefer Wi-Fi |
| `off` | a controller is connected, or nothing is bonded | no scanning, not connectable | **prefer BT** while connected & active/armed; yields to prefer Wi-Fi (if sniffing) or balance after 10 s idle (`GP_ACTIVE_COEX_MS`), and powers BT off after 5 min idle (`GP_IDLE_OFF_MS`) |

The preference is set with `esp_coex_preference_set()` (deprecated in IDF 5.5 in favour of status
bits that only exist for BLE mesh and A2DP, so it is the only knob for this case).
Wi-Fi power save: `main_wifi.py` sets `PM_NONE`; the sdkconfig fragment keeps
`CONFIG_BTDM_CTRL_MODEM_SLEEP=n`. ESP-IDF may still force modem sleep inside the closed Wi-Fi
library while Bluetooth is enabled; that cannot be verified from source, so compare ping with the
controller absent, connected and in the pairing window on the robot. Link TCP keeps
`TCP_NODELAY` (`native_link_tcp.c`) and MAVLink is UDP. Wi-Fi/lwIP stay on CPU 1, the controller
and BTstack on CPU 0.

## Limitations

- One controller, DualShock 4 only qualified (Bluepad32 parses others, but nothing else is
  tested). The stored controller is kept in NVS (BTstack link keys and the Bluepad32 allow-list);
  OTA slot updates keep it, a flash erase does not.
- The runtime behaviour (pairing, reconnect, lease timing, Wi-Fi coexistence, free heap) is not yet
  measured on the robot; only the build and the host logic tests exist.
- The lightbar needs the DS4 output report path; if the controller does not accept it the colour
  stays at its default and driving is unaffected.
- A controller in range that was never paired is refused after connecting (not in the allow-list),
  but a rejected device can still briefly occupy the link.

### Airtime while a controller is connected

With gamepad mode on, Bluetooth is not free even when the link is idle: Wi-Fi measured ping avg 17 ms
with the mode off against 55 ms (up to 94 ms) with Bluetooth powered and no pad, plus refused drive
commands. The following switches reduce what a connected DS4 costs; each is one constant in
`drivers/gamepad_logic.h` (or `native_mavlink.c`) and is pinned by `tests/test_gamepad.py`. All are
unmeasured on the robot.

| Switch | Constant | Default | Effect |
|---|---|---|---|
| DS4 report rate | `GP_DS4_POLL_MS` | 10 (100 Hz) | Output report 0x11 byte 2 is `0xC0 \| interval_ms` (the field Bluepad32 hard-codes to `0xC4`, 4 ms, 250 Hz; Linux `hid-sony` exposes the same field as `bt_poll_interval`, 1..62 ms). Sent with lightbar and rumble flags clear after every lightbar write, because Bluepad32 resets it in each of its own output reports. 0 disables. |
| Sniff mode | `GP_SNIFF_ENABLE`, `GP_SNIFF_MIN/MAX_SLOTS`, `GP_SNIFF_ATTEMPT/TIMEOUT` | on, 10-15 ms, attempt 2, timeout 1 | `gap_sniff_mode_enter()` once the controller is ready (Bluepad32 already allows sniff in the default link policy). At most 15 ms added latency. A refusal leaves the link active; a peer-initiated exit is re-requested up to `GP_SNIFF_MAX_REQUESTS` times. |
| Coexistence | `GP_ACTIVE_COEX_MS`, `GP_COEX_SNIFF_WIFI` | prefer BT while connected & active/armed; yield to Wi-Fi (sniff) or balance after 10 s idle | Keeps PS4/PS5 steering low-latency and prioritized over Wi-Fi while in use, then hands airtime back to Wi-Fi once idle and powers BT off after 5 min idle. Pairing and auto-wake bursts balance. |
| MAVLink profile | `MAV_BT_PROFILE`, `*_BT_US` | wheels and IMU 10 Hz (from 20 and 25 Hz) | Applied while Bluetooth is powered (`openmbot_gamepad_radio_busy()`). Odometry follows encoder pairs. Heartbeat, status and sonar rates stay the same. |
| Link TCP | - | - | Already `TCP_NODELAY`; each record is assembled and sent with one `send`, so a reply is one segment. |

`native_core.health()` shows the result: `gamepad_report_hz` (same value as `gamepad_rate_hz`),
`gamepad_sniff` (bool), `gamepad_coex` (`bt`, `wifi` or `balance`) and `mavlink_rate_profile` (`full` or `bt`).

To measure on hardware (each step with the pad connected and idle, then driving, 60 s, `ping -i 0.2`):

1. Baseline: gamepad mode off (expect ~17 ms); mode on without a pad.
2. Pad connected: record `gamepad_report_hz` before (expect about 250 or more) and after (target about 100),
   `gamepad_sniff`, `gamepad_coex`, `gamepad_drops`, ping avg/max, and Wi-Fi drive ok/refused (50 attempts).
3. Flip one constant at a time (`GP_DS4_POLL_MS` 0 and 16, `GP_SNIFF_ENABLE` 0, `GP_COEX_SNIFF_WIFI` 0,
   `MAV_BT_PROFILE` 0) to see which matters. Check the DS4 stick-to-lease latency by the `gamepad_drops`
   counter and by feel; widen the sniff interval only if drops stay at 0.
4. Verify OTA completes with the pad connected.

Assumptions not verified here: that this DS4 accepts the poll interval field in the BT report 0x11 as
Linux documents, that it accepts sniff (it may reject or leave sniff itself), and that the closed
Wi-Fi/Bluetooth arbiter honours `ESP_COEX_PREFER_WIFI` during a sniff anchor.
