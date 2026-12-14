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
| ODOMETRY | 20 Hz | wheel-only odometry, see below; sent only while the last encoder pair is at most 80 ms old |
| DISTANCE_SENSOR | 10 Hz | forward ultrasound, centimetres clamped to 3 to 300; sent only while the sonar sample is current |

### ODOMETRY

Built with `OPENMBOT_ESTIMATION` (on by default with `OPENMBOT_MOTION`; `OPENMBOT_ESTIMATION=0` leaves it out). A CPU0 task (`core_est`, priority 4) integrates the encoder samples at the acquisition rate (25 Hz) into a planar wheel-only pose: uncalibrated nominal geometry, wheel radius 32.5 mm, half track 56 mm, right encoder already negated so forward is positive on both. Midpoint integration, 32-bit counter wrap handled modulo 2^32. Rates (v, w) are withheld across gaps longer than 160 ms.

- `frame_id` = `MAV_FRAME_LOCAL_FRD` (x forward, y right, z down), origin at the first encoder pair after boot; `child_frame_id` = `MAV_FRAME_BODY_FRD`. The estimator's left-positive y and counter-clockwise yaw are negated; z = 0, orientation is a yaw-only quaternion.
- Velocity: forward speed in `vx`, `yawspeed` negated to match FRD; other rates are NaN.
- `time_usec` = robot clock (esp_timer) receipt time of the newer encoder sample; `estimator_type` = `MAV_ESTIMATOR_TYPE_NAIVE`; covariances are NaN (unknown); `quality` 0 (unset); `reset_counter` 0.
- Gyro-only and fused estimates are not produced: the IMU gyro is not read on this build. They are reported as unavailable (`None`) by `native_core.odometry()`, not faked.

## Messages received

Any valid MAVLink packet makes its sender the destination. TIMESYNC with `tc1 == 0` is answered with `tc1` = robot time in nanoseconds and `ts1` echoed. Everything else is ignored: M1 accepts no commands.

## Health

`native_core.health()` reports `mavlink_tx`, `mavlink_rx`, `mavlink_peer` (a valid packet has been received) and `mavlink_stack_free` (stack high-water mark, bytes).

## Viewing

- `python scripts/mavlink_monitor.py` prints the decoded stream (script from the Wi-Fi Link branch).
- QGroundControl: add a UDP comm link on port 14550, or rely on its default autoconnect, which listens on 14550.
- Any pymavlink client: `mavutil.mavlink_connection("udpin:0.0.0.0:14550")`.
