# OpenMBot

**A shared, community-maintained foundation for open mBot robotics.**

OpenMBot starts with Makeblock mBot2 and CyberPi. Our aim is to make existing robots programmable without proprietary desktop software, with reliable hardware access, approachable Python programming and research interoperability.

This is an independent project, not affiliated with Makeblock. We want existing projects to consume shared drivers, protocol tests and tooling, not abandon their own applications.

## Status

Early foundation. The default executable example runs the simulator. The stock USB reader has software fixture coverage. Physical OpenMBot qualification is pending.

| Capability | Status |
| --- | --- |
| Minimal Python simulation | Implemented; host tests |
| Stock CyberPi USB | Read-only SDK and command-line probe, verified with software fixtures |
| Autonomous sonar mapping | Controlled-room simulation, live map and recording replay |
| Open firmware / MicroPython | Read-only Link and SDK verified in QEMU |
| ROS 2 | [Jazzy simulator bridge and RViz demo](ros/README.md) |
| Blockly / micro-ROS | Unscheduled |

## Try the first slice

The simulator runs on Python 3.10+ with no runtime dependencies. From a clone:

```sh
python -m openmbot
python -m unittest discover -s tests -v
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

Build the [public-source QEMU image](docs/PUBLIC-QEMU-IMAGE.md) to read battery, encoders and range over virtual UART. The [Link guide](docs/USB-LINK-SPIKE.md) covers SDK reads, reconnect and the return to MicroPython maintenance.

## Check the open-firmware USB console

On the idle CyberPi bench, keep the wheels clear and close other serial clients. Install the optional bench dependency and pass the robot's USB port explicitly:

```sh
python -m pip install pyserial==3.5
python scripts/native_usb_bench.py /dev/ttyUSB0 --chassis-power off
```

The Linux bench tool resets the installed firmware, opens its MicroPython maintenance prompt at 115200 baud and checks 100 tagged replies across each of three cycles. It then resets back to normal boot. Its JSON report records startup bytes, exact replies, errors and round-trip timing. The exit status reports the result of the console check. Normal startup evidence is reported separately. Use the chassis switch position you can observe, or omit `--chassis-power` to report it as unknown. See the [native bench decision](docs/NATIVE-FEASIBILITY.md) for the physical sensor and watchdog checks.

## Develop together

Start with the [roadmap](ROADMAP.md), [architecture](docs/ARCHITECTURE.md) and [contribution rules](CONTRIBUTING.md). See the [founding contributor discussion](https://github.com/bjoernellens1/OpenMBot/issues/9) and [good first issues](https://github.com/bjoernellens1/OpenMBot/labels/good%20first%20issue). Existing projects are welcome to propose shared tests and integration points.

[Community and upstream collaboration](docs/COMMUNITY.md) · [Security](SECURITY.md) · [GitHub project and wiki setup](docs/PROJECT.md) · [Wiki](https://github.com/bjoernellens1/OpenMBot/wiki)

New OpenMBot code is MIT-licensed. Third-party contributions and donor material require separate provenance and compatible permission; no vendor firmware is distributed.
