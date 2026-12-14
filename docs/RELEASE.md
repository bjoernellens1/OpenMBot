# OpenMBot v0.1 software reproduction

The `0.1.0rc1` SDK is a software release candidate. An independent clean-install report is pending. A clearly labeled software prerelease can be published after the applicable clean-install and automated checks; independent feedback remains welcome and is not claimed before it arrives. [Release gate](https://github.com/bjoernellens1/OpenMBot/issues/10) · [Independent reproduction](https://github.com/bjoernellens1/OpenMBot/issues/47)

## Clean install and host checks

Use Python 3.10 or later. From a clean checkout, record `git rev-parse HEAD`, the OS and `python --version`. On Windows PowerShell, use `py -3` if `python` is unavailable.

```sh
python -m venv .venv
```

In Bash, activate it with `source .venv/bin/activate`. In PowerShell, replace `python` below with `& .\.venv\Scripts\python.exe`. Install the SDK and the serial extra used by the stock USB tests.

```sh
python -m pip install ".[stock-usb]"
python -I -m openmbot
python -m unittest discover -s tests -v
python -m scripts.motion_example
python -I -m openmbot.explore run --record exploration.json
python -I -m openmbot.explore replay exploration.json
```

The isolated `-I` examples import the installed SDK. The first example prints `SIMULATION ONLY`. The two motion examples report zero wheel rates after stop. Replay prints `Replayed 97 observations` and reproduces the rendered map and trajectory from the run. The checkout supplies the tests and hardware-free fixture scripts. CI additionally runs them outside the checkout against a wheel built from the source distribution. [Host CI](https://github.com/bjoernellens1/OpenMBot/actions/workflows/ci.yml)

A separate Linux run used CPython 3.15.3 and `build==1.6.1` to build the source distribution and install its wheel in a fresh environment. All 139 host tests, the motion example and the 97-observation simulator replay passed. The previous `build==1.3.0` pin failed before packaging on Python 3.15.3 because its CLI passed the removed `color` argument to `argparse.HelpFormatter`. [Packaging frontend](https://pypi.org/project/build/1.6.1/) · [CPython changelog](https://docs.python.org/3.15/whatsnew/changelog.html)

## Tested environments

| Path | Environment | Verified behavior and limits |
| --- | --- | --- |
| SDK and simulator | Python 3.12 on GitHub Actions Linux, macOS and Windows | Sensor API, finite motion, mapping, recovery, manual stop and deterministic replay. The model uses a rectangular room and dead-reckoning odometry. |
| Stock F3 | Same host matrix, with pySerial 3.5 | Synthetic Live Mode telemetry, reply correlation, failures and explicit reconnect. Linux and macOS also exercise a POSIX pseudoterminal. Bounded motion uses a separate synthetic F3 peer. The stock USB SDK exposes read-only telemetry. |
| Native Core | Linux host with Espressif QEMU 9.2.2, MicroPython 1.28.0 and ESP-IDF 5.4.2 | OpenMBot Link on UART0, battery/encoders/range through virtual mBuild on UART2, maintenance, interrupted update and rollback. The separate motion fixture uses a memory setpoint and modeled wheels. |
| ROS 2 | Ubuntu 24.04 with Jazzy, Python 3.12 and local DDS | Simulator bridge and RViz display. Stock and native readers publish wheel angles and range and exit on transport failure. Their tests use synthetic stock F3 and native QEMU. |

Stock command semantics are grounded in the upstream mBot2 team’s observations on CyberPiOS 44.01.013 and 115200 baud CH340 USB. The upstream timed watchdog observation was made on WLAN. The stock firmware boot experiment in QEMU produced no validated F3 reply. Physical OpenMBot USB reconnect, sensing, stopping and installation remain deferred. [Stock contract](STOCK-F3-CONTRACT.md) · [Deferred hardware issue](https://github.com/bjoernellens1/OpenMBot/issues/61)

## Native and ROS checks

1. Follow the [public QEMU source recipe](PUBLIC-QEMU-IMAGE.md) on Linux. Use the tested [Espressif QEMU build](https://github.com/espressif/qemu/releases/tag/esp-develop-9.2.2-20261109). Run the `qemu_mbuild_smoke` SDK, Link soak and telemetry witnesses with the locally built image. [Link commands and expected results](USB-LINK-SPIKE.md)
2. Build the matching ELF and run `qemu_sdk_motion` with that ELF and flash. The witness verifies the shared turn, explicit stop, lease expiry while the Python scheduler is held, expiry after serial detach, and disarmed reconnect. [Motion build and invocation](NATIVE-FEASIBILITY.md#native-sdk-motion-in-qemu)
3. Run the virtual serial maintenance and A/B recovery witnesses on disposable images. Keep the environment with pySerial active so that `mpremote` finds it. The update checks include invalid digest rejection, interrupted writes, readback, rollback after an unconfirmed boot, and shared FAT persistence. [Emulated recovery procedure](PUBLIC-QEMU-IMAGE.md#emulated-update-and-rollback)
4. Build the Jazzy overlay. Run the simulator smoke with the bridge running and then the stock PTY and native QEMU DDS witnesses. Use local discovery and a separate DDS domain for each witness. [ROS setup and checks](../ros/README.md)

## Measurements

On Fedora Linux x86-64 with CPython 3.12.13, the installed candidate mapper processed 29,100 observations. The wall time p50/p95/p99 was 8.00/31.03/38.91 µs per update. A 97-observation replay took 1.293/1.324/1.355 ms across 300 runs, excluding file I/O and rendering. All replays matched 97 poses and 493 cells. [Mapping timing method](https://github.com/bjoernellens1/OpenMBot/issues/5)

The stock reader processed 10,000 verified read-only snapshots per run on the same host with pySerial 3.5. Across three runs the median throughput was 26,247 cycles/s. The medians of the per-run RTT p50/p95/p99 were 0.0326/0.0571/0.0981 ms. Each cycle used an 83-byte request and a 37-byte reply. Peak process RSS was 22,180–22,640 KiB, including the interpreter, synthetic peer and measurement data. The local pseudoterminal was unpaced and excluded physical UART and CyberPi latency. [Stock PTY fixture](../tests/test_f3_stock_usb_pty.py)

The Jazzy simulator published odometry at 20.00 Hz. Subscriber age p50/p95/p99 was 1.06/1.56/1.75 ms, and the first fresh zero-twist sample after a stop arrived in 50.11/50.94/50.94 ms. These measurements were made on the accepted G2 bridge with local DDS. [ROS timing method](https://github.com/bjoernellens1/OpenMBot/issues/6)

The [final G3 QEMU build](https://github.com/bjoernellens1/OpenMBot/pull/60) used a 623,808-byte USB-only application with the timer fixture. Its 3 MiB slot had 2,521,920 bytes free before the 32 KiB reserve. The measurements below are from that build on Espressif QEMU 9.2.2.

| Workload | Result |
| --- | --- |
| Link health | 10,000 valid pings and 20 virtual reconnects. RTT p50/p95/p99 was 10.00/10.73/11.04 ms. |
| Battery, encoder and range telemetry | 3,334 cycles in 113.029 s, or 29.50 cycles/s. Cycle RTT p50/p95/p99 was 29.96/31.72/110.38 ms. It handled 156 injected faults and recovered on the next valid sample. The tail latency includes peripheral waits. |
| Guest memory during telemetry | 4,162,688 bytes free in the MicroPython GC heap before the workload and 4,166,944 after it. The final snapshot showed 277,087 bytes of internal free heap and a 114,688-byte largest block. The MicroPython task retained 13,028 of 16,384 untouched stack bytes. |

These are emulator wall-clock and guest memory measurements. The [native evidence](https://github.com/bjoernellens1/OpenMBot/issues/7) records the source, workload and additional measurements.

## Source and artifacts

The SDK wheel ships the MIT-licensed Python package. Use the repository checkout for the ROS package, emulator build recipe and reproduction tools. Build firmware locally from the pinned public MicroPython and ESP-IDF sources. The stock evidence and independently produced fixtures, including the permitted mBuild battery exchange, are recorded in the [provenance record](PROVENANCE.md). The release candidate carries no vendor firmware, factory backups, or prebuilt firmware.
