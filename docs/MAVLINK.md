# MAVLink 2 stage M1

Stage M1 of the [MAVLink 2 plan](../ROADMAP.md): a native heartbeat and read-only telemetry over Wi-Fi UDP. USB UART0 still carries OpenMBot Link until MAVLink reaches parity. M1 changes no motion or command path.

## Transport

- UDP port 14550 on the robot, started by `firmware/core/main_wifi.py` through `native_core.mavlink_start(14550)` after Wi-Fi connects. It is built together with Link TCP; `OPENMBOT_MAVLINK=0` leaves it out.
- Until a valid MAVLink packet arrives, telemetry goes to the broadcast address 255.255.255.255:14550. Afterwards it goes to the sender of the last valid packet, so a ground station or `mavlink_monitor.py` only has to send one packet (any heartbeat) to receive unicast telemetry.
- MAVLink 2 framing, CRC and the message pack and decode helpers come from the upstream generated library (`firmware/core/third_party/mavlink`, see [provenance](PROVENANCE.md)). No framing is hand-written.
- System id 1, component `MAV_COMP_ID_AUTOPILOT1`.
- One FreeRTOS task on CPU1 at priority 3 (below the control task at 6), 4 KiB static stack, static buffers, no allocation, no locks held across socket calls. It reads state through the existing core snapshot and motion status APIs and sends on a non-blocking socket; a full queue drops that sample.

## Messages sent

| Message | Rate | Content |
| --- | --- | --- |
| HEARTBEAT | 1 Hz | `MAV_TYPE_GROUND_ROVER`, `MAV_AUTOPILOT_GENERIC`; safety-armed flag and `MAV_STATE_ACTIVE` while motion is armed, otherwise `MAV_STATE_STANDBY`; custom mode is the motion owner |
| SYS_STATUS | 1 Hz | `voltage_battery` in mV from the shield sample; `battery_remaining` linear from 3.3 V (0 %) to 4.2 V (100 %); unknown values are reported as invalid |
| BATTERY_STATUS | 1 Hz | cell voltage 0 in mV, remaining percent |
| WHEEL_DISTANCE | 20 Hz | two wheels, distance = encoder angle (rad) x 0.0325 m, `time_usec` = receipt time of the newer sample; sent only while both samples are current |
| ODOMETRY | on each new encoder pair, nominally 50 Hz | primary fused 6D pose. The estimator wakes the MAVLink task after publishing one snapshot. The task handles control and the deadman first, then sends the newest pose in its own datagram before auxiliary telemetry. A packet older than 80 ms is discarded. |
| SCALED_IMU | 25 Hz | onboard IMU, FRD axes; accel mG, gyro mrad/s (z bias-corrected); sent only while the IMU is delivering |
| ATTITUDE | 25 Hz | auxiliary roll/pitch and fused yaw in FRD. Raw accelerometer tilt while the filter has not started |
| DISTANCE_SENSOR | 10 Hz | forward ultrasound, centimetres clamped to 3 to 300; sent only while the sonar sample is current |

| OPENMBOT_STATE (42000) | on change, at most 10 Hz, keep-alive 1 Hz | gyro-only yaw, quad colour sensor raw bytes, last colour-light mode, motion stop reason, driving/armed/maintenance flags (private dialect, below) |
| OPENMBOT_PRESENTATION (42001) | on change, at most 10 Hz, keep-alive 1 Hz | LED frame as last written (5 RGB) plus global brightness, 8 eye levels, quad light, screen redraw counter and tag, sound counter, kind and tone Hz/ms (private dialect, below) |

### Private dialect (OpenMBot, ids 42000..42099)

---

## Host Mirror Recipe

To enable a host mirror for dashboard viewing, start the teleop web server with the MAVLink mirror flag:

```bash
python scripts/teleop_web.py --mavlink-mirror 14650
```

Then launch RViz with the twin backend:

```bash
scripts/twin.sh backend:=robot mirror_port:=14650 rviz:=true foxglove:=false
```

### Notes
- The dashboard retains sole control of the robot; the mirror sends no heartbeat or commands.
- Use a separate port per viewer for multiple dashboards.
- The link is legacy for maintenance/recovery and legacy speech; existing supported behavior is retained.

---


`OPENMBOT_HW` (42150, at most 5 Hz on change, 1 Hz keep-alive, 70 B) carries the hardware layer state: `shield_state` (0 ok, 1 silent, 2 answering_but_unpowered, 3 chassis_off), `shield_flags` (bit0 needs_power_cycle, bit1 chassis sense used, bit2 chassis sense valid, bit3 reset running), `shield_attempts`, `chassis_mv`, the last reset record (`reset_level`, `reset_seq`, `reset_ok_mask`, `reset_failed_mask`, one bit per step in the order of [POWER.md](POWER.md) "Full reset"), `power_level`, `cpu_mhz` and `periph_actual[12]` / `periph_mode[12]` (index = peripheral id above; actual 0 off, 1 on, 2 reduced, 3 unknown; index 11 is not a peripheral: `periph_actual[11]` is the colour-sensor LED brightness, always 255 = unsupported, `periph_mode[11]` 0; the peripheral command with id `color` accepts only `param3` = 0 and refuses any other value, see DRIVERS.md). While the shield needs a power cycle a CRITICAL `STATUSTEXT` "Power cycle: unplug USB, chassis off 10 s, on" repeats every 10 s. The reboot variants and the peripheral command are answered by `native_mavlink.c` (signature check and signed `COMMAND_ACK` as in `native_mavlink_cmd.c`, which stays motion-only).

`firmware/core/mavlink/openmbot.xml` defines the two messages above, OPENMBOT_POWER (42220, the power-state model, docs/POWER.md "Power state") and OPENMBOT_HW (standalone dialect, primitive fields only). The C headers in `firmware/core/mavlink/` and the host module `openmbot/mavlink_openmbot.py` are generated from it with `python -m pymavlink.tools.mavgen --wire-protocol 2.0 --lang C|Python3`; re-generate both together. Values come from native snapshots only: `presentation.c` (a short spinlock copy fed by `native_core.leds/leds_off/sonar_eyes/color_light`, `native_core.present_screen(tag)` from `status_display.py` after each LCD redraw, and the audio tone/PCM/stream entry points), `quad_color_read`, `openmbot_fusion_read` and `openmbot_motion_status`. The send path does no I2C or UART access and no allocation. Both messages are unicast to the peer (never broadcast), sent only when their content changed, at most every 100 ms, and once per second as keep-alive. Size on the wire: 27 B and 57 B, so at most 840 B/s when everything changes continuously and about 84 B/s idle. The quad colour bytes are raw (not yet mapped to colours; the host shows them as grey levels), the stop reason uses the `motion_stop_t` order (0 idle, 1 requested, 2 expired, 3 encoder stale, 4 wheel stalled, 5 session changed, 6 VM reset, 7 maintenance, 8 watchdog failure, 9 link lost, 10 chassis off, 11 battery critical, 12 stuck, 13 lifted, 14 edge guard; `OPENMBOT_STATE.flags` bit5 stuck, bit6 lifted [docs/STUCK.md], bit7 edge guard latch [docs/EDGE.md]), the LED frame is the colour list before the firmware's gamma and brightness stage.

### Host receiver (web teleop)

`openmbot/mavlink_telemetry.py` (needs pymavlink, optional) sends a 1 Hz heartbeat and TIMESYNC request to the robot so it unicasts the streams back, and fills the teleop telemetry: ATTITUDE (roll, pitch, `yaw_imu` = fused yaw, converted to counter-clockwise), ODOMETRY (pose and `yaw_odom`, `pose_source` `device-estimate`; y and yaw are converted from FRD), BATTERY_STATUS (`battery_v`), DISTANCE_SENSOR (range fallback), OPENMBOT_STATE (`yaw_gyro`, colours, `stop_reason`) and OPENMBOT_PRESENTATION (`led`, `eyes`, `sound`; the screen is re-rendered on the host only when the robot's redraw counter changes). A message older than 1.5 s, or one the firmware does not send, leaves its fields `null`. Commands and the deadman stay on the Link.

### ODOMETRY

Built with `OPENMBOT_ESTIMATION` (on by default with `OPENMBOT_MOTION`; `OPENMBOT_ESTIMATION=0` leaves it out). A CPU0 task (`core_est`, priority 4) integrates the encoder samples at the acquisition rate (50 Hz) into a planar wheel-only pose: uncalibrated nominal geometry, wheel radius 32.5 mm, half track 56 mm, right encoder already negated so forward is positive on both. Midpoint integration, 32-bit counter wrap handled modulo 2^32. Rates (v, w) are withheld across gaps longer than 160 ms.

- `frame_id` = `MAV_FRAME_LOCAL_FRD` (x forward, y right, z down), origin at the first encoder pair after boot; `child_frame_id` = `MAV_FRAME_BODY_FRD`. The estimator's left-positive y and counter-clockwise yaw are negated; z = 0, orientation is a yaw-only quaternion.
- Velocity: forward speed in `vx`, `yawspeed` negated to match FRD; other rates are NaN.
- `time_usec` = robot clock (esp_timer) receipt time of the newer encoder sample; `estimator_type` = `MAV_ESTIMATOR_TYPE_NAIVE`; covariances are NaN (unknown); `quality` 0 (unset); `reset_counter` 0.
- Pose and `yawspeed` are the fused estimate while the last pair had gyro data, otherwise wheel-only. `native_core.odometry()` returns all three (`wheel_only`, `gyro_only`, `fused`, each `(x, y, yaw, v, w)`; the latter two are `None` until the gyro contributed) plus an `imu` stats dict and a top-level `stationary` flag.

### IMU, gyro-only and fused estimates

`imu.c` (task `core_imu`, CPU1, priority 3) adds the IMU at I2C 0x69 as a third device on the `board_io` bus (GPIO18/19, 400 kHz, never SoftI2C). The chip preprocesses: DLPF 42 Hz (CONFIG 0x1A = 3), 200 Hz sample rate (SMPLRT_DIV = 4), gyro +/-500 dps, accel+gyro FIFO (FIFO_EN 0x78), drained every 20 ms in 8-sample burst reads (FIFO_COUNT 0x72). Scales are derived from the register read-back. If the FIFO delivers nothing at init, the task falls back to direct 14-byte reads at 100 Hz (`imu_mode` 2 instead of 1). Burst reads are checked against byte-wise reads at init; if they disagree reads are byte-wise. DMP is not used.

- Bias: prior -0.177 dps (this unit's stock offset) until measured. Re-estimated only at true rest: wheels unchanged AND |accel| within 1 g +/- 0.06 with max-min under 0.04 g AND gyro within 3 dps of the bias on all axes, for more than 1 s (first time: mean over the window; afterwards an EMA with 2 s time constant, clamped to 5 dps). This sets `stationary`.
- Gyro-only: yaw integrated from gyro z (`GYRO_Z_SIGN` = +1, counter-clockwise positive, assumed standard right-handed MPU axes, not verified by a rotation test), x/y from the wheel linear distance with gyro yaw.
- Fused: yaw rate = 0.98 gyro + 0.02 wheel; 1.0 gyro while `slip` is set. Slip: wheel and gyro yaw rate differ by more than 0.3 rad/s + 25 % of the gyro rate for 3 consecutive pairs (cleared when it agrees again).
- SCALED_IMU/ATTITUDE assume chip axes are robot x forward, y left, z up (accel Z = +1 g flat) and negate y and z for FRD. Roll/pitch come from the fused 6D estimate (`attitude_logic.c`, docs/DRIVERS.md "Attitude and 6D pose"); ODOMETRY carries the same roll/pitch in its quaternion plus z (FRD, down) and a pose covariance diagonal.
- `native_core.odometry_history()` records are 64 bytes: `<Q5fI4f4f` = time_us, wheel x y yaw v w, flags, gyro-only x y yaw w, fused x y yaw w. Flags: bit0 rate valid, bit1 gyro fresh, bit2 bias valid, bit3 slip, bit4 stationary.

## Messages received

Any valid MAVLink packet makes its sender the destination. TIMESYNC with `tc1 == 0` is answered with `tc1` = robot time in nanoseconds and `ts1` echoed. `COMMAND_LONG` with `MAV_CMD_USER_1` (31010, the OpenMBot stay-awake command, see Check-in) is executed and acknowledged without a signature (it only prevents sleep); the other commands are handled by stage M3 (below). Every other message is ignored.

## Health

`native_core.health()` reports `mavlink_tx`, `mavlink_rx`, `mavlink_peer` (a valid packet has been received) and `mavlink_stack_free` (stack high-water mark, bytes). `native_core.health()` also reports `imu_ok`, `imu_who_am_i`, `imu_mode`, `imu_fifo_overflows`, `imu_fifo_misaligned`, `imu_i2c_errors`, `imu_gyro_config`, `imu_rate_hz`, `imu_odr_hz_est`, `imu_stamp_jitter_us`, `gyro_bias` (dps), `gyro_bias_valid` and `stationary`.

## Viewing

- `python scripts/mavlink_monitor.py` prints the decoded stream (script from the Wi-Fi Link branch).
- QGroundControl: add a UDP comm link on port 14550, or rely on its default autoconnect, which listens on 14550.
- Any pymavlink client: `mavutil.mavlink_connection("udpin:0.0.0.0:14550")`.

Timestamps: `WHEEL_DISTANCE`, `DISTANCE_SENSOR`, `SCALED_IMU` and `ATTITUDE` carry the acquisition time of the sample (device clock), not the send time; `TIMESYNC` is answered with the same clock. See [TIMING.md](TIMING.md).

## Check-in

Full protocol and power interaction: [CHECKIN.md](CHECKIN.md).

- After a deep-sleep timer wake the robot, once Wi-Fi has an IP, sends `HEARTBEAT` with `system_status = MAV_STATE_STANDBY` and `STATUSTEXT "checkin <boot count> <battery mV>"` to the last known ground station (IPv4 and port kept in RTC memory; fallback `255.255.255.255:14550`), then listens for 3 s.
- `COMMAND_LONG` with `command = MAV_CMD_USER_1` (31010, OpenMBot stay-awake, `param1` = seconds, 0 or out of range = 600) calls `openmbot_power_keep_awake()` and is answered with `COMMAND_ACK` (`result_param2` = seconds). It is accepted at any time. Any other valid packet from a peer during the check-in window also holds the robot awake for 600 s.
- `python scripts/robot_wake.py --watch` prints check-ins; `--wake [seconds]` answers the next check-in (or an awake robot) with the stay-awake command and waits for the ACK.
- Only one process can bind UDP 14550: stop `mavlink_monitor.py` or QGroundControl first, or give one of them another port (`robot_wake.py --port`, `mavlink_monitor.py --listen udpin:0.0.0.0:<port>`).

# Stage M3: managed motion, acknowledgements and signing

M3 moves the Link motion semantics onto MAVLink with no new authority: `firmware/core/native_mavlink_cmd.c` only validates and calls `motion.c`. Host client: `openmbot/mavlink_robot.py` (`MavlinkRobot`, same public API as `NativeRobot`); apps choose the protocol with `openmbot.robot_factory.connect_robot(host, protocol="mavlink"|"link")`, default `mavlink`. USB Link stays as the maintenance fallback until M4.

## Messages (host to robot)

| Message | Use | Signed? | Answer |
| --- | --- | --- | --- |
| `COMMAND_LONG` `MAV_CMD_COMPONENT_ARM_DISARM`, param1 = 1 | arm managed motion for this system/component (param2 must be 0: no force-arm) | required | `COMMAND_ACK` |
| same, param1 = 0 | disarm whoever holds motion (Link STOP) | no (stopping is always safe) | `COMMAND_ACK` |
| `SET_POSITION_TARGET_LOCAL_NED` | velocity setpoint, see below | required, except a zero setpoint (a stop) | none; refusals are reported (below) |
| `MANUAL_CONTROL` with x = y = z = r = 0 and no buttons | immediate stop (any non-zero value is ignored) | no | none |
| `COMMAND_LONG` `MAV_CMD_PREFLIGHT_REBOOT_SHUTDOWN`, param1 = 1 | restart into the confirmed slot, only while disarmed (Link REBOOT) | required | `COMMAND_ACK`, restart after 200 ms |
| same, param1 = 3 | full peripheral reset ([POWER.md](POWER.md) "Full reset"), only while disarmed; ends in a 100 ms deep-sleep wake | required | `COMMAND_ACK`, the sequence starts 200 ms later |
| `COMMAND_LONG` `MAV_CMD_USER_2` (31011), param1 = peripheral id (0 lcd_backlight, 1 lcd_panel, 2 leds, 3 imu, 4 sonar, 5 color, 6 audio, 7 mic, 8 bluetooth, 9 wifi, 10 cpu), param2 = mode (0 auto, 1 on, 2 off), param3 = value (cpu: 80, 160 or 240 MHz; color: must be 0, no brightness control), param4 = 1 confirms an estimator pause (needed for imu off) | peripheral power ([POWER.md](POWER.md) "Peripheral power"); wifi off is refused over the air | required | `COMMAND_ACK` (`result_param2` 2 = bad params, 14 = refused) |
| any other `COMMAND_LONG` addressed to system 1 | not implemented | no | `COMMAND_ACK` `MAV_RESULT_UNSUPPORTED` |
| `HEARTBEAT` (signed) | keep-alive for the silence watchdog while armed and idle | optional | none |

Maintenance mode stays USB-only (as on Link TCP); it arrives with M4. Messages for another system id are ignored.

### Velocity setpoint

- `coordinate_frame` = `MAV_FRAME_BODY_FRD` (or the deprecated alias `MAV_FRAME_BODY_OFFSET_NED`); anything else is refused (`bad frame`).
- `type_mask` = `0x5F7` (bit 9, the force flag, is don't-care): only `vx` (bit 3) and `yaw_rate` (bit 11) are used, everything else ignored. Another mask is refused (`bad mask`).
- `vx` in m/s forward (limit 0.85), `yaw_rate` in rad/s in FRD, so clockwise positive (limit 4.0). The firmware converts to the motion authority's counter-clockwise mrad/s, the same value `NativeRobot.command_velocity(linear, angular, duration)` takes. NaN, infinity or a value beyond the limits is refused (`out of range`). Both zero is a stop.
- Lease: fixed **300 ms**, renewed by every accepted setpoint (below the 500 ms `motion.c` maximum; the message has no duration field). The host streams at 20 Hz for the requested duration, then sends a zero setpoint, which disarms exactly like the Link lease expiry.
- Setpoints are accepted only from the system/component that armed (`not owner` otherwise), only while that arm is held (`not armed`), and `target_system` must be 1 or 0.

## Safety semantics

- One owner at a time across all protocols: `MOTION_MAVLINK` is a new `motion.c` owner. While Link (USB or TCP), the gamepad or Python holds motion, a MAVLink arm is refused (`busy`, `MAV_RESULT_TEMPORARILY_REJECTED`) and the other way round. Maintenance and a failed motion watchdog refuse the arm (`maintenance`, `not ready`).
- Independent expiry is unchanged: the `motion.c` lease (arm 500 ms, then 300 ms per setpoint), stall watchdog, encoder staleness, and the control task all run without this module.
- Silence watchdog: while MAVLink holds motion, any authenticated (valid signature, fresh timestamp) message from the arming source must arrive at most every **250 ms** (same limit as Link TCP), otherwise the owner is disarmed with stop reason `link lost`. Unsigned, replayed and other-source traffic does not count as activity.
- Stopping is always possible: unsigned disarm, zero setpoint and zero `MANUAL_CONTROL` are honoured and, like Link STOP, disarm whoever holds motion.
- Re-arming from the source that already holds the arm is acknowledged again (a lost ack); it grants nothing new.
- No key provisioned (firmware started without the Link key): arm, setpoints and reboot are refused with `no key`; stop still works.

## Signing

MAVLink 2 message signing with the library's own implementation (`mavlink_signature_check`, 16 streams, per-stream monotonic timestamp, 60 s window for a new stream).

- Key: `SHA-256("openmbot-mavlink-sign" || link key)`, 32 bytes. The robot takes the Link key from `/link.key` (`main_wifi.py` passes it to `native_core.mavlink_start(14550, key)`); the host derives the same key from `~/.config/openmbot/link.key`. One secret serves both protocols and the same provisioning.
- Host: system 255, component 190, link id 0, timestamp from the wall clock in 10 microsecond units since 2015-01-01, so it grows across restarts. Replays are rejected per stream; a stale capture from a new stream older than 60 s is rejected too.
- The signature verdict is read from the library state after each parse (`last_status == OK` on a message flagged signed). The library's unsigned-accept callback returns true for every message so that stop and telemetry work unsigned, which also lets a badly signed packet through the parser; the handler therefore never trusts the flag alone and counts bad signatures.
- Acknowledgements of authenticated requests are signed by the robot; the host client only accepts an `ACCEPTED` ack that verified (a stop ack is believed unsigned, since an unsigned stop is acked unsigned). Telemetry is unsigned.
- Residual risk: the robot has no clock or stored counter, so after a reboot a capture from the previous boot that is less than 60 s old can be replayed once per stream until a newer message arrives. Replays cannot exceed one 500 ms arm and 300 ms setpoints, and the silence and lease limits still apply. A persistent counter or a challenge is an M4 candidate.

## Acknowledgements, refusal codes and status

`COMMAND_ACK.result` is `ACCEPTED`, `DENIED` (will not work as sent: unsigned, bad parameters, no key), `TEMPORARILY_REJECTED` (busy, maintenance, not ready, armed for reboot) or `UNSUPPORTED`. `result_param2` carries the reason, which is also the code in the `om_lastref` value and in the rate-limited (2 per second) `STATUSTEXT` `M3 refuse: <name>` that reports refused setpoints (setpoints have no ack):

| Code | Name | Code | Name |
| --- | --- | --- | --- |
| 0 | ok | 8 | bad mask |
| 1 | unsigned (missing, wrong key, replay or old timestamp) | 9 | out of range |
| 2 | bad params | 10 | not owner |
| 3 | busy (another owner holds motion) | 11 | no key |
| 4 | maintenance | 12 | motion refused (stale encoders, expired lease) |
| 5 | not ready (watchdog or debug gate) | 13 | armed (reboot refused) |
| 6 | not armed | 14 | unsupported |
| 7 | bad frame | | |

Exclusion and bounds: motion.c admits one owner at a time across Link USB, Link TCP, Python, gamepad and MAVLink. A Link HELLO (connect or resync) only releases an arm that the same session made, never another protocol's; an arm while another owner holds motion is refused (`busy`); only an explicit STOP/disarm from anyone ends another controller's arm (stop is always allowed). `MavlinkRobot.command_velocity` has the NativeRobot bounds (|v| <= 0.85 m/s, |w| <= 4 rad/s, 0.001 s <= duration <= 0.5 s); renew with overlapping calls, a newer call replaces the target so the older end-of-duration stop is never sent. The robot sends a HEARTBEAT immediately when the motion owner changes (besides 1 Hz); `status_flags()` reports the newer of that heartbeat and the host's own acknowledged arm/stop, with `state_age_s` and `state_source`. Test: `tests/test_motion_exclusion.py` (real motion.c, Link dispatch and MAVLink command logic on the host).

Robot to host, in addition to the M1 stream: `HEARTBEAT` safety-armed flag and `custom_mode` = owner (1 Link USB, 2 Python, 3 Link TCP, 4 gamepad, 5 MAVLink); `NAMED_VALUE_INT` at 1 Hz: `om_refused` (count), `om_lastref` (last refusal code), `om_stop` (latest `motion_stop_t`: 0 idle, 1 requested, 2 expired, 3 encoder stale, 4 wheel stalled, 5 session changed, 6 vm reset, 7 maintenance, 8 watchdog, 9 link lost, 12 stuck, 13 lifted), `om_badsig` (bad signatures), `om_owner`; and, once when MAVLink loses its arm, `STATUSTEXT` `M3 stop: <reason>` plus an immediate `om_stop`. All of this uses the standard `common` dialect, no OpenMBot dialect messages.

## Host client

```python
from openmbot.robot_factory import connect_robot
with connect_robot("10.42.0.230") as robot:          # protocol="mavlink" by default; "link" for the TCP Link
    robot.arm()
    robot.command_velocity(0.2, 0.0, 0.3)            # m/s, rad/s counter-clockwise, seconds (<= 0.5)
    sample = robot.read_sensors()                    # device_synced timestamps through TIMESYNC
    robot.stop()
```

`MavlinkRobot` mirrors `NativeRobot`: `arm`, `command_velocity` (returns after the first setpoint; a refusal from the robot raises on the next call), `stop` (waits for the ack), `status_flags` (armed, driving, owner, stop reason; `maintenance` is always false until M4), `read_sensors` (`SensorSample` from `WHEEL_DISTANCE` and `DISTANCE_SENSOR`, wheel angle = distance / 0.0325 m), `reboot`, `sync_clock`, `close`. Connection loss raises `ConnectionError` after 3 s without robot traffic, `TimeoutError` when the robot never answers, as the Link client does. `say()` stays Link-only.

## Clients

| Tool | Protocol |
| --- | --- |
| `scripts/teleop.py` (terminal) | MAVLink by default; `--protocol link` fallback; `--usb` is always the Link |
| `scripts/dashboard.py --host` | MAVLink by default (adds `/imu/attitude`, `/estimate`, `/status`); `--protocol link` fallback |
| ROS twin bridge (`robot_bridge`, launch `protocol:=mavlink\|link`) | MAVLink by default; also publishes `imu/data` (orientation from `ATTITUDE`) and `battery` (voltage) |
| `scripts/mavlink_monitor.py`, QGroundControl | MAVLink, read-only |
| `scripts/teleop_web.py` (web teleop) | MAVLink by default with an optional loopback mirror for read-only viewers |
| `scripts/qemu_*` | Link only: QEMU has no MAVLink transport |
| `scripts/robot_recover.py`, USB install/OTA/REPL tools, ROS `native_reader` | Link over USB (maintenance and recovery) |
| `say()` speech streaming | Link only |

There is no host gamepad bridge: the DualShock 4 is read by the firmware itself ([Gamepad](GAMEPAD.md)). OpenMBot Link is the legacy transport for maintenance, recovery, provisioning and existing Link-only workflows.

## Tests

`tests/test_mavlink_m3.py` compiles `native_mavlink_cmd.c` on the host against a fake motion authority (`tests/mavlink_cmd_host.c`) and drives it with pymavlink-signed packets: signing gate, replay, frames and masks, owner exclusion, silence watchdog, reboot, no-key mode, a static guard (no allocation, blocking calls or data-dependent loops on the command path) and a per-message cost pin. `tests/test_mavlink_robot.py` runs `MavlinkRobot` over UDP against a fake robot that executes the same C logic, including lease expiry when the sender goes silent.

## Events and memory metric

Every robot event (boot services, POST stages, warnings, errors; `native_core.event(severity, text)` and `visibility.py`) goes into a ring of the last 16 (`event_ring.c`) and out as STATUSTEXT. When a ground station appears (`have_peer` becomes true) the whole ring is sent again, so a host that connects later still gets the boot history. `NAMED_VALUE_INT` `om_iram` (largest free internal block) and `om_ifree` (internal free) go to the peer at 1 Hz. `python3 scripts/robot_log.py ROBOT_HOST [--errors]` prints them live. See [STATUS.md](STATUS.md) and [MEMORY.md](MEMORY.md).

The opt-in SLAM profile uses signed `COMMAND_LONG` 42120 (`OPENMBOT_SLAM_CONTROL`), `OPENMBOT_SLAM_STATE` (42260) and `OPENMBOT_SLAM_WALL` (42261). See the [SLAM firmware test release](SLAM.md#firmware-test-release).
