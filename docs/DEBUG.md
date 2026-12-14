# Debug mode

Debug mode switches the robot's low-level periodic activities off and lets you enable them one at a
time, so each read and sensor can be observed alone (bus traffic, timing, interference). It is off by
default, never persists (a reboot leaves it) and is controlled from MicroPython (`native_core`).

```python
import native_core as n
n.debug_mode(True)            # closes every gate
n.debug_gate("encoders", True)  # open one gate
n.debug_gates()               # {name: open}
n.drivers()["bus"]            # tx/rx bps, misses, latencies; rows carry 'gated'
n.debug_mode(False)           # every gate open again
```

`debug_mode(on=None) -> bool`, `debug_gate(name, on=None) -> bool` (is the gate open; setting needs debug
mode, otherwise `ValueError`), `debug_gates() -> dict`. `health()` reports `debug_mode` and
`debug_gates_open` (bit mask); `drivers()` rows report `gated` for the encoders, battery, ultrasonic,
quad_color, shield_motor and imu rows.

## Gates

Each gate is tested with one relaxed atomic load at the top of its periodic pass
(`firmware/core/debug_gates.h`).

| Gate | Controls |
|---|---|
| `encoders` | left and right encoder polls (mBuild bus, 50 Hz) |
| `battery` | battery polls (1 Hz) |
| `ultrasonic` | sonar poll, push-report configuration and published pushes |
| `quad_color` | quad colour poll and push-report configuration |
| `module_lights` | queued module light frames (`sonar_eyes`, `color_light`, `mbuild_raw`); they stay queued while closed |
| `mbuild_enum` | the automatic discovery retries (an explicit `mbuild_enumerate()` still runs) |
| `motor_frames` | motor speed frames; stop frames always go out |
| `imu` | the IMU task, through `openmbot_imu_hold` (do not mix with manual `imu_hold`) |
| `estimation` | odometry and fusion |
| `recorder` | the sensor recorder and the history writer |
| `mavlink` | every MAVLink stream; the 1 Hz heartbeat stays |
| `display` | the CyberPi LCD and LED bar thread (`status_display.py`) |
| `eyes` | the character-mode eye thread (`lights.character`) |

## Safety rules

- Motion authority, leases, the motion watchdog, stop frames, the Link and OTA are never gated.
- Entering debug mode, or closing `encoders` or `motor_frames`, disarms motion first (stop frame).
- Arming (any owner) is refused while debug mode is active unless `encoders` and `motor_frames` are open.
  Encoder freshness is required for motion anyway.
- Debug mode is not persisted; reboot or `debug_mode(False)` restores normal operation.

## Per-subsystem session

`scripts/debug_session.py` enters debug mode over USB, opens each gate alone for N seconds and prints a
table of bus tx/rx bps, misses, late replies, max latencies and the affected driver rows.

```bash
python scripts/debug_session.py -n 5
python scripts/debug_session.py --only ultrasonic
python scripts/debug_session.py --combine encoders,battery
```

It uses `scripts/robot_repl.py` (Link MAINTENANCE, motion blocked, robot resets afterwards). Do not run it
while someone is driving. The first table row `(none)` is the idle bus with everything closed. Latency
columns are maxima since boot, so compare them with the `(none)` row rather than across rows.
