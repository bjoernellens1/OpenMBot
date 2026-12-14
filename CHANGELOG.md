# Changelog

## 0.1.0rc1

- Added one Python sensor API for the mBot2 simulator, the stock F3 USB reader and OpenMBot Link. The stock and ordinary Link adapters provide read-only telemetry.
- Added differential-drive simulation, sonar occupancy mapping, bounded exploration, manual stop, and deterministic replay of recorded observations and calibration.
- Added a ROS 2 Jazzy simulator bridge and RViz configuration, plus read-only stock and native telemetry readers for wheel angles and range.
- Added a public-source USB-only MicroPython recipe for Espressif QEMU, virtual UART2 peripherals, and a separate bounded-motion witness. The serial maintenance and A/B firmware tests cover script recovery, interrupted updates, rollback, and shared FAT persistence in QEMU.

The [release candidate guide](docs/RELEASE.md) records the verified environments, provenance, and deferred physical qualification.
