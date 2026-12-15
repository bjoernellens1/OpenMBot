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
| ODOMETRY | 20 Hz | fused odometry (wheel-only while the gyro is not fresh), see below; sent only while the last encoder pair is at most 80 ms old |
| SCALED_IMU | 50 Hz | onboard IMU, FRD axes; accel mG, gyro mrad/s (z bias-corrected); sent only while the IMU is delivering |
| ATTITUDE | 50 Hz | roll/pitch from the accelerometer (pitch nose-up positive, `atan2(-ax, hypot(ay, az))`), yaw = fused yaw (clockwise positive); same gating |
| DISTANCE_SENSOR | 10 Hz | forward ultrasound, centimetres clamped to 3 to 300; sent only while the sonar sample is current |

| OPENMBOT_STATE (42000) | on change, at most 10 Hz, keep-alive 1 Hz | gyro-only yaw, quad colour sensor raw bytes, last colour-light mode, motion stop reason, driving/armed/maintenance flags (private dialect, below) |
| OPENMBOT_PRESENTATION (42001) | on change, at most 10 Hz, keep-alive 1 Hz | LED frame as last written (5 RGB) plus global brightness, 8 eye levels, quad light, screen redraw counter and tag, sound counter, kind and tone Hz/ms (private dialect, below) |

### Private dialect (OpenMBot, ids 42000..42099)

`firmware/core/mavlink/openmbot.xml` defines the two messages above (standalone dialect, primitive fields only). The C headers in `firmware/core/mavlink/` and the host module `openmbot/mavlink_openmbot.py` are generated from it with `python -m pymavlink.tools.mavgen --wire-protocol 2.0 --lang C|Python3`; re-generate both together. Values come from native snapshots only: `presentation.c` (a short spinlock copy fed by `native_core.leds/leds_off/sonar_eyes/color_light`, `native_core.present_screen(tag)` from `status_display.py` after each LCD redraw, and the audio tone/PCM/stream entry points), `quad_color_read`, `openmbot_fusion_read` and `openmbot_motion_status`. The send path does no I2C or UART access and no allocation. Both messages are unicast to the peer (never broadcast), sent only when their content changed, at most every 100 ms, and once per second as keep-alive. Size on the wire: 27 B and 57 B, so at most 840 B/s when everything changes continuously and about 84 B/s idle. The quad colour bytes are raw (not yet mapped to colours; the host shows them as grey levels), the stop reason uses the `motion_stop_t` order (0 idle, 1 requested, 2 expired, 3 encoder stale, 4 wheel stalled, 5 session changed, 6 VM reset, 7 maintenance, 8 watchdog failure, 9 link lost), the LED frame is the colour list before the firmware's gamma and brightness stage.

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
- SCALED_IMU/ATTITUDE assume chip axes are robot x forward, y left, z up (accel Z = +1 g flat) and negate y and z for FRD. Roll/pitch are accelerometer-only (no dynamic correction).
- `native_core.odometry_history()` records are 64 bytes: `<Q5fI4f4f` = time_us, wheel x y yaw v w, flags, gyro-only x y yaw w, fused x y yaw w. Flags: bit0 rate valid, bit1 gyro fresh, bit2 bias valid, bit3 slip, bit4 stationary.

## Messages received

Any valid MAVLink packet makes its sender the destination. TIMESYNC with `tc1 == 0` is answered with `tc1` = robot time in nanoseconds and `ts1` echoed. `COMMAND_LONG` with `MAV_CMD_USER_1` (31010, the OpenMBot stay-awake command, see Check-in) is executed and acknowledged. Everything else is ignored.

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
