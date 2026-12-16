# Changelog

## 0.1.0rc2 testing

- Added a Gazebo navigation preview with sonar occupancy, A* planning, replanning, a stale-sensor stop and gated SLAM corrections. The preview runs on the simulator host. See the [navigation results and limits](sim/gazebo/README.md#gazebo-only-navigation-slice).
- Added a dashboard floor-pattern layer for four-spot colour observations and recovery of sparse ultrasonic sweeps using measured angular sample spacing.
- The CyberPi test image can include passive onboard SLAM. It starts disabled and can be evaluated from the dashboard while the existing fused pose and motor authority remain in use. See the [SLAM test profile](docs/SLAM.md#firmware-test-release).

## 0.1.0rc1

- Added one Python sensor API for the mBot2 simulator, the stock F3 USB reader and OpenMBot Link. The stock and ordinary Link adapters provide read-only telemetry.
- Added differential-drive simulation, sonar occupancy mapping, bounded exploration, manual stop, and deterministic replay of recorded observations and calibration.
- Added a ROS 2 Jazzy simulator bridge and RViz configuration, plus read-only stock and native telemetry readers for wheel angles and range.
- Added a public-source USB-only MicroPython recipe for Espressif QEMU, virtual UART2 peripherals, and a separate bounded-motion witness. The serial maintenance and A/B firmware tests cover script recovery, interrupted updates, rollback, and shared FAT persistence in QEMU.
- Added audio: native I2S speaker and microphone drivers with a C tone synthesizer, `/audio.py` (beeps, emoji sounds, recording), pin and microphone probes, and host-side speech (`robot.say`, `scripts/say.py`) over an authenticated TCP 7449 stream. Pins are unconfirmed on hardware; see [Audio](docs/AUDIO.md).
- Added MAVLink 2 stage M3: signed managed motion (arm, velocity setpoints, stop, reboot) with acknowledgements, a 250 ms silence watchdog and one motion owner shared with Link, plus `MavlinkRobot` and `connect_robot()` as a drop-in for `NativeRobot`. See [MAVLink](docs/MAVLINK.md).

The [release candidate guide](docs/RELEASE.md) records the verified environments, provenance, and deferred physical qualification.
