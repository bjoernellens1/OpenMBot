# Apps overview

One page for everything you can run against an OpenMBot robot: the host apps (drive, watch,
update, recover, provision, simulate) and the onboard MicroPython APIs. Each app has a detailed
doc; this page only links to them.

## Quick start

| Task | Command |
| --- | --- |
| Drive with keyboard | `python scripts/teleop.py` (Wi-Fi) or `python scripts/teleop.py --usb /dev/ttyUSB0` |
| Drive in browser / phone / browser gamepad | `python scripts/teleop_web.py`, open `http://127.0.0.1:8080`; for phones: `python scripts/teleop_web.py --listen 0.0.0.0:8080` (prints a tokenised URL) |
| Drive with a PS4 gamepad (no computer) | Pair per [Gamepad](GAMEPAD.md): install the gamepad build, `native_core.gamepad_pair(True)`, Share + PS, then L1 + R1 held 1 s to arm |
| Watch the dashboard in Lichtblick | `python scripts/dashboard.py --host 10.42.0.230` (or `--sim`), then open `ws://localhost:8765` in Lichtblick/Foxglove |
| Watch MAVLink / QGroundControl | `python scripts/mavlink_monitor.py` (UDP 14550), or QGroundControl with a UDP comm link on port 14550 |
| Update firmware over Wi-Fi | `python scripts/ota_wifi.py out/micropython.bin --host 10.42.0.230` |
| Update firmware over USB | `python scripts/usb_install.py --device /dev/ttyUSB0 --image micropython.bin` |
| Power-on self-test | automatic at boot ([Self-test](SELFTEST.md)); rerun with `selftest.run(demand=True)` or signed MAVLink command 31012 |
| Recover a stuck robot | `python scripts/robot_recover.py --host 10.42.0.230` (Link REBOOT) or `--usb /dev/ttyUSB0` (RTS reset) |
| Provision Wi-Fi + Link key | `python scripts/provision_wifi.py --device /dev/ttyUSB0 --ssid MYWIFI --password-file wifi.txt --key-file ~/.config/openmbot/link.key --generate-key` |
| ROS 2 digital twin | `scripts/twin.sh backend:=sim` (or `backend:=robot host:=10.42.0.230`) |

## The apps

### Teleoperation — keyboard (`scripts/teleop.py`)

Terminal hold-to-drive teleop over MAVLink 2 (UDP 14550, default) or, with `--protocol link`, the Link TCP
fallback; `--usb` always uses the Link (USB maintenance path). ros2 `teleop_twist_keyboard` layout
(`u i o / j k l / m , .`) plus arrows; hold several keys to blend forward and turn. Key options:
`--host` (default `10.42.0.230`), `--protocol {mavlink,link}` (default `mavlink`), `--port` (protocol default), `--key` (`~/.config/openmbot/link.key`),
`--log FILE`, `--usb DEVICE`. Safety: hold-to-drive with a 300 ms lease renewed at 20 Hz — if the
program dies or the link drops, the robot stops within about 0.3 s; `k`/Space stop immediately,
Esc/Ctrl-C quit and stop. Speed limits: `q`/`z` both, `w`/`x` linear, `e`/`c` angular (±10 %),
`1`-`9`/`0` pick preset limits 1-10 (level 10 = 0.85 m/s, 4.0 rad/s, firmware clamps wheel rpm
on top), `g` toggles link diagnostics (the battery percent is Link-only; MAVLink shows connection, RTT and
sample age). Needs: UDP 14550 (or TCP 7447 with `--protocol link`) and the 32-byte Link key, from which the
MAVLink signing key is derived ([MAVLink](MAVLINK.md#clients), [Link TCP](LINK-TCP.md), [Teleop](TELEOP.md)).

### Teleoperation — browser / phone / gamepad (`scripts/teleop_web.py`)

A small web server serving a drive page: hold arrows/WASD or the on-screen pad (mouse or touch),
a browser gamepad (left stick drive, right stick turn, RT full speed, B stop, 0.12 deadzone) or a
touch joystick on narrow screens. Options: `--host`, `--port` (7447), `--key`, `--listen`
(default `127.0.0.1:8080`; `0.0.0.0:8080` for phones), `--token` (a random 8-char token is
generated automatically for non-loopback listens), `--fake` (UI only), `--selftest`. Safety: the
page resends the analog command every 50 ms; any gap (hidden tab, closed page, network) stops the
robot within 300 ms, and the robot's own lease stops it if the server dies. Anyone with the URL
and token can drive, so treat a non-loopback listen as trusted LAN only. Needs: TCP 8080 inbound
on the host (`sudo firewall-cmd --zone=nm-shared --add-port=8080/tcp`), TCP 7447 to the robot.
See [Teleop](TELEOP.md).

### Dashboard (`scripts/dashboard.py`)

A standalone Foxglove WebSocket server (no ROS required) streaming `/tf`, `/odom`, `/path`,
`/wheels`, `/range`, `/scene`, `/robot_description`, `/speed`, `/diagnostics` and, over MAVLink, `/imu/attitude`, `/estimate`, `/status` at 20 Hz for
Lichtblick or Foxglove, with saved layouts in `docs/lichtblick/`. Options: `--sim` / `--host`
(one required), `--protocol {mavlink,link}`, `--key`, `--port` (8765), `--record OUT.mcap`, `--model-port` (8766, serves the
URDF for the 3D panel; 0 = off), `--rate` (Hz). Safety: **read-only** — the real-robot session
never arms or drives. It uses MAVLink by default (`--protocol mavlink`, UDP 14550) and then also
publishes `/imu/attitude`, `/estimate` and `/status`; `--protocol link` is the TCP 7447 fallback without them. Needs: TCP 8765 (Foxglove
WebSocket) and TCP 8766 (URDF), UDP 14550 (or TCP 7447) to the robot, and the `foxglove-sdk` pip package. See
[Dashboard](DASHBOARD.md).

### MAVLink monitor (`scripts/mavlink_monitor.py`)

Decodes and prints the robot's MAVLink 2 telemetry (one line per message type per second: rate
and key fields), or replays a `.tlog` offline. Options: `--listen` (default
`udpin:0.0.0.0:14550`), `--seconds`, `--json`, `--log PATH.tlog`, `--log-dir DIR`, `--replay
PATH.tlog`. Read-only: M1 accepts no commands from the robot side beyond TIMESYNC replies. Needs:
UDP 14550 (the robot starts MAVLink after Wi-Fi connects, see `native_core.mavlink_start`). QGroundControl
just listens on the same port. See [MAVLink](MAVLINK.md).

### Wi-Fi OTA (`scripts/ota_wifi.py`)

Streams a MicroPython image into the inactive OTA slot over authenticated TCP 7448, waits for the
reboot and confirms the new slot (confirm-or-rollback stays armed until it does). Usage:
`python scripts/ota_wifi.py IMAGE [--host 10.42.0.230] [--port 7448] [--key ...]`. Safety: LAN
only, PSK-authenticated but **not encrypted** — never expose 7448; the robot must be disarmed (the
update is refused while any owner holds the lease, and motion is blocked during the upload). Needs:
TCP 7448 to the robot, firmware whose `/main.py` calls `native_core.link_tcp_start(7447, key,
7448)`. See [OTA over Wi-Fi](OTA-WIFI.md).

### USB install (`scripts/usb_install.py`)

Fast firmware install over USB into the inactive OTA slot, plus optional LittleFS file copies —
all in one serial session (opening the CH340 port resets the board). Options: `--device`
(required), `--image` (default `micropython.bin`), `--files local=/remote ...`, `--baud`
(230400 / 460800 / 921600; falls back to 115200 on any failure), `--no-confirm` (trial install —
next boot rolls back). Safety: per-chunk crc32 with NAK resend plus a running on-robot sha256
compared before `set_boot`, so a corrupt transfer can never select the new slot; an unconfirmed
candidate rolls back. Needs: USB serial (pySerial, `pip install '.[stock-usb]'`) and motion
disarmed (Link MAINTENANCE). See [OTA over USB](OTA-USB.md).

### Recovery (`scripts/robot_recover.py`)

Reboots a robot stuck in Link maintenance and waits until it answers HELLO again (default 60 s,
`--timeout`). Over Wi-Fi it sends the authenticated Link REBOOT — accepted only while motion is
disarmed; over USB (`--usb DEVICE`) it pulses RTS for a hard reset. Options: `--host`, `--usb`,
`--key`, `--timeout`. See [Link TCP](LINK-TCP.md#recovery-operations).

### Wi-Fi provisioning (`scripts/provision_wifi.py`)

Writes `/wifi.json` (SSID + PSK), the 32-byte `/link.key` and the startup script as `/main.py`
(`--startup`, empty string to skip) over USB maintenance, then resets the robot. Options:
`--device`, `--ssid`, `--password-file`, `--key-file`, `--generate-key` (creates the key file
0600 if absent), `--startup`. Safety: motion must be disarmed (maintenance entry requires it).
Needs: USB serial and the Link key discipline of [Link TCP](LINK-TCP.md).

### ROS 2 digital twin (`scripts/twin.sh`)

Runs the mBot2 twin in a throwaway ROS 2 Jazzy podman container; every argument goes to
`twin.launch.py`: `backend:=sim|robot` (default `sim`), `host:=IP`, `allow_motion:=false`
(default — only set true knowingly), `rviz:=` and `foxglove:=` (the script defaults to
`rviz:=false foxglove:=true`, headless-friendly: open Foxglove at `ws://localhost:8765`).
`ROS_DOMAIN_ID` defaults to 63. The `--host` robot path connects read-only by default; see the
[ROS guide](../ros/README.md#digital-twin).

## Onboard MicroPython APIs

On the robot, after firmware boot:

### `import led` — the five-LED bar

- `led.on(r, g, b, id='all')` / `led.off(id='all')` — set/clear colours on LED 1-5 or all.
- `led.show('red green blue')` or `led.show([(r, g, b), ...])` — up to 5 named/RGB colours.
- `led.move(step=1)` — rotate the shown colours along the bar.
- `led.set_bri(0..100)` / `led.get_bri()` — global brightness.
- `led.claim()` / `led.release()` — take the LEDs from, or hand them back to, the status display.
- `led.play(name, seconds=None, fps=40)` / `led.stop()` / `led.playing()` — run a preset in a
  background thread; presets are `rainbow`, `breathe`, `breathe_all`, `scanner`, `police`,
  `sunrise` (`led.PRESETS`); `led.preset_frame(name, t)` returns one frame as a pure function.

Details: [LED](LED.md).

### `import lights` — module lights (ultrasonic eye ring, quad colour light)

- `lights.eyes(0..100 | 8 levels[, block])` / `lights.eyes_off()` — eye-ring brightness on the
  discovered ultrasonic module.
- `lights.eyes_play(name[, seconds])` / `lights.eyes_stop()` — presets `blink`, `look_left`,
  `look_right`, `breathe`, `scan`.
- `lights.character(on=True)` / `lights.character(False)` — expressive behaviour mode: a 20 Hz
  thread picks an expression (`idle`, `blink`, `happy`, `sleepy`, `curious`, `alert`, `sad`,
  `wink`, ...) from battery, sonar and driving state; `lights.expression_frame(name, t)` is the
  pure per-expression frame function.
- `lights.color_light(name | 0..8[, block, dual=False])` / `lights.color_light_off()` — colour
  light on the quad colour module (mode byte; the mapping is provisional, see LED.md).

Blocks come from `native_core.modules()` — never hard-code them. Details: [LED](LED.md#module-lights).

### `native_core` highlights

- `native_core.odometry()` — wheel-only, gyro-only and fused `(x, y, yaw, v, w)` plus `stationary`.
- `native_core.sonar()` — forward ultrasound range in metres (`None` when no echo).
- `native_core.modules()` — discovered mBuild blocks, e.g. `{'ultrasonic': 3, 'quad_color': 4}`.
- `native_core.drivers()` — per-driver health registry (ok, errors, rate, mode); includes the
  `gamepad` and `bus` rows.
- `native_core.gamepad()` / `native_core.gamepad_pair(on)` — DS4 state (sticks, buttons, armed
  mode) and the Bluetooth pairing window; see [Gamepad](GAMEPAD.md).
- `native_core.battery()` — shield pack voltage in mV.
- `native_core.status()` — motion owner, driving flag, maintenance idle countdown.
- `native_core.health()` — task, IMU, board_io, MAVLink and gamepad counters.
- `native_core.encoders()`, `native_core.color_sensor()`, `native_core.mbuild_enumerate()`,
  `native_core.report_mode(name, mode, period_ms)` — sensor reads and bus control.

Details: [Drivers](DRIVERS.md), [MAVLink](MAVLINK.md#odometry), [Gamepad](GAMEPAD.md).

## Ports and firewall at a glance

| Port | Direction | App |
| --- | --- | --- |
| TCP 7447 | host → robot | Link TCP (fallback `--protocol link`, web teleop, recover, QEMU tools) |
| TCP 7448 | host → robot | Wi-Fi OTA |
| TCP 8080 | LAN → host | browser teleop web server |
| TCP 8765 | viewer → host | dashboard Foxglove WebSocket |
| TCP 8766 | viewer → host | dashboard URDF server |
| UDP 14550 | robot ⇄ host | MAVLink (terminal teleop, dashboard, ROS bridge by default; telemetry) |

## Summary

This page is a single overview of every OpenMBot host app and onboard API. It starts with a quick
start table mapping ten common tasks (keyboard, browser/phone/gamepad and DS4 teleop, dashboard,
MAVLink, Wi-Fi and USB firmware updates, recovery, Wi-Fi provisioning and the ROS 2 twin) to exact
commands, then gives one paragraph per app covering what it does, its real options as implemented
in the scripts, safety properties (300 ms deadman and motion leases for teleop, read-only
`allow_motion=False` for the dashboard, confirm-or-rollback for both OTA paths) and the ports each
app needs. The last section lists the onboard MicroPython surface — `led` presets, `lights` eye and
colour-light APIs and `native_core` highlights — one line each, linking to LED.md, DRIVERS.md,
MAVLINK.md and GAMEPAD.md for the details. All commands and options were taken from the current
scripts and docs; nothing here is speculative.
