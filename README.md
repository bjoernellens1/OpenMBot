# OpenMBot

**A shared, community-maintained foundation for open mBot robotics.**

OpenMBot starts with Makeblock mBot2 and CyberPi. Our aim is to make existing robots programmable without proprietary desktop software, with reliable hardware access, approachable Python programming and research interoperability.

A core research objective is **resource-efficient adaptive multimodal sensor fusion**: estimate a local 6DoF pose and its uncertainty using the standard mBot2 sensors, adapting to changes in terrain, motion and sensor health. See [the C5 estimator architecture](docs/CORE.md#one-authoritative-multisensor-state-estimate) and [roadmap](ROADMAP.md#adaptive-multimodal-fusion-c5-follow-up). This is a target, not a claim of qualified 3D localization.

This is an independent project, not affiliated with Makeblock. We want existing projects to consume shared drivers, protocol tests and tooling, not abandon their own applications.

## Status

The default example runs the simulator. Physical robot qualification is deferred.
See the [v0.1 release candidate guide](docs/RELEASE.md) for clean installation, software reproduction and measured limits.
The [evidence gallery](docs/EVIDENCE.md) collects testing-branch bench measurements, webcam footage and simulation results.

| Backend or capability | Verified behavior |
| --- | --- |
| Python simulator | Modeled sensing, bounded motion and stop, controlled-room sonar mapping and replay |
| Stock CyberPi USB SDK | Read-only telemetry and command-line probe verified with software fixtures |
| Synthetic stock F3 fixture | Bounded turn and stop over virtual serial |
| OpenMBot Link on USB-only Core | Read-only battery, encoder and range telemetry in QEMU |
| Wi-Fi Link and teleop (standard hardware build) | Run the robot over Wi-Fi with `scripts/teleop.py`. Provision with `scripts/provision_wifi.py`. [Link over TCP](docs/LINK-TCP.md). USB-only is the fallback build. |
| Wi-Fi OTA update | `scripts/ota_wifi.py IMAGE` streams a new image into the inactive slot over authenticated TCP 7448 and confirms it after reboot. [Wi-Fi OTA](docs/OTA-WIFI.md) |
| Audio and speech | Speaker, microphone, beeps, emoji sounds and host-side TTS (`robot.say`, `scripts/say.py`); output pin and microphone mode need the hardware probe. [Audio](docs/AUDIO.md) |
| DualShock 4 teleoperation (opt-in build) | Pair a PS4 controller directly with the robot over Bluetooth and drive without a computer. [Gamepad](docs/GAMEPAD.md) |
| MAVLink 2 telemetry (stage M1) | Native heartbeat, battery, wheel distance and sonar over Wi-Fi UDP 14550, read-only. [MAVLink M1](docs/MAVLINK.md) |
| Native QEMU motion fixture | Bounded virtual wheel commands, stop, expiry during a scheduler hold or serial detach, and disarmed reconnect |
| ROS 2 Jazzy | Simulator bridge and RViz, with read-only stock and native telemetry readers in software tests. [ROS guide](ros/README.md); mBot2 [digital twin](ros/README.md#digital-twin) in RViz or Foxglove. |
| Blockly / micro-ROS | Unscheduled |

## Try the first slice

The simulator runs on Python 3.10+ with no runtime dependencies. From a clone:

```sh
python -m openmbot
python -m pytest -q tests
```

The example connects to the simulated robot, reads a modeled range, moves for a finite simulated interval and stops. `Room` in `openmbot.sim` sets the four wall coordinates in metres. Call `command_velocity()` and `advance()` to sample during a command, or `drive()` to execute the whole interval at once. Snapshots include encoder angles, wheel rates, yaw rate, ideal lateral acceleration and wall contact. These are idealized software measurements.

## Explore a simulated room

```sh
python -m openmbot.explore run --live --record exploration.json
python -m openmbot.explore replay exploration.json
```

Press Ctrl+C to stop the live run and save the partial recording. If saving fails, the previous recording remains available for replay. Omit `--live` for a fast run that prints the final map. Replay uses the recorded wheel angles, gyro samples and sonar echoes to rebuild the map and trajectory. The simulated sonar has a 30° beam and a 3 m range. A missing echo leaves occupancy unchanged. [Mapping and recording details](docs/ARCHITECTURE.md#simulated-exploration)

## Read stock firmware over USB

Use a CyberPi running stock firmware with the mBot2 chassis switch on. Close other serial clients and specify its port explicitly. The probe prints the firmware version and one sensor sample as JSON, then closes the port.

```sh
python -m pip install '.[stock-usb]'
python -m openmbot --stock-port /dev/ttyUSB0
```

Use the assigned `COM` port on Windows. The probe allows up to 12 seconds for stock Live Mode to respond after opening the port. Set `--startup-timeout SECONDS` to change this budget. Use `--boot-wait SECONDS` to wait before sending any bytes if the board needs a quiet boot interval. The stock SDK provides the same `read_sensors()` method as the simulator. See the [F3 contract](docs/STOCK-F3-CONTRACT.md) for units, port settings and evidence.

## Run the open firmware in QEMU

Build the public USB-only image and run the read-only SDK witness against its virtual serial ports. [Public QEMU image recipe](docs/PUBLIC-QEMU-IMAGE.md)

```sh
python -m scripts.qemu_mbuild_smoke --qemu /path/to/qemu-system-xtensa \
  --flash "$work/flash.bin" --sdk
```

The Link guide covers sensor reads, reconnect and return to MicroPython maintenance. [Link guide](docs/USB-LINK-SPIKE.md)

To exercise bounded motion, build the explicit QEMU motion fixture and run its SDK witness with the matching application ELF. It runs the same sensing, turn and stop example on the direct simulator, synthetic stock F3 fixture and native guest. Run just the two host-only cases with `python -m scripts.motion_example`. [Native SDK motion witness](docs/NATIVE-FEASIBILITY.md#native-sdk-motion-in-qemu)

## Check the open-firmware USB console

On the idle CyberPi bench, keep the wheels clear and close other serial clients. Install the optional bench dependency and pass the robot's USB port explicitly:

```sh
python -m pip install pyserial==3.5
python scripts/native_usb_bench.py /dev/ttyUSB0 --chassis-power off
```

The Linux bench tool resets the installed firmware, opens its MicroPython maintenance prompt at 115200 baud and checks 100 tagged replies across each of three cycles. It then resets back to normal boot. Its JSON report records startup bytes, exact replies, errors and round-trip timing. The exit status reports the result of the console check. Normal startup evidence is reported separately. Use the chassis switch position you can observe, or omit `--chassis-power` to report it as unknown. See the [native bench decision](docs/NATIVE-FEASIBILITY.md) for the physical sensor and watchdog checks.

## Develop together

Start with the [roadmap](ROADMAP.md), [architecture](docs/ARCHITECTURE.md) and [contribution rules](CONTRIBUTING.md). See the [founding contributor discussion](https://github.com/bjoernellens1/OpenMBot/issues/9) and [good first issues](https://github.com/bjoernellens1/OpenMBot/labels/good%20first%20issue). Existing projects are welcome to propose shared tests and integration points.

[Apps overview](docs/APPS.md) · [Community and upstream collaboration](docs/COMMUNITY.md) · [Security](SECURITY.md) · [GitHub project and wiki setup](docs/PROJECT.md) · [Wiki](https://github.com/bjoernellens1/OpenMBot/wiki)

New OpenMBot code is MIT-licensed. Third-party contributions and donor material require separate provenance and compatible permission; no vendor firmware is distributed.
