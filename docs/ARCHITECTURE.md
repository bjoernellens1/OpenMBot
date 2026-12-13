# Architecture

The diagrams describe the target design. The Python SDK runs the mBot2 simulator and a read-only stock F3 USB adapter. Software fixtures and POSIX pseudoterminal tests verify stock adapter behavior. The firmware emulator uses a read-only virtual starter shield.

## 1. System context

```mermaid
flowchart TD
  Python[Python SDK] --> API[Robot API]
  ROS[ROS 2 host bridge] --> API
  Web[Web control] --> API
  API --> Stock[Stock adapter: USB serial and F3]
  API --> Native[Open firmware adapter: OpenMBot Link proposed]
  API --> Sim[Simulator: initial slice]
  Stock --> Vendor[CyberPiOS]
  Native --> Runtime[Native runtime and safety]
  Compatibility[Optional mBlock and Python compatibility] --> Runtime
  MP[MicroPython maintenance and development] --> Runtime
  Runtime --> Drivers[Hardware drivers]
  Drivers --> Robot[mBot2 and mBuild]
  Vendor --> Robot
```

Host ROS 2 bridge first, no ROS dependency in the portable core. Use standard messages, REP-103/105 frames, a single publisher for each TF edge and the same motion safety path. Future micro-ROS is optional, assessed against host bridge for memory, jitter and value. Future Blockly generates SDK code or integrates upstream visual tools.

The dedicated firmware uses ESP-IDF boot selection between two OpenMBot application slots with a shared rollback-compatible filesystem. OpenMBot Link and explicitly selected Makeblock compatibility use the same runtime and safety authority. The [roadmap recovery gate](../ROADMAP.md#recovery-gate) governs the change from the bench layout.

## 2. Allowed dependencies (target)

```mermaid
flowchart TD
  Clients[SDK / ROS / UI] --> Backends[Backend adapters]
  Backends --> Core[Portable types and robotics algorithms]
  Backends --> Protocol[Protocol and device libraries]
  Firmware[ESP-IDF / MicroPython integration] --> Runtime[Native runtime]
  Runtime --> Core
  Runtime --> Protocol
```

Core must not depend on transports, specific boards, UI, ROS, Python or ML frameworks. F3 talks to stock CyberPiOS and mBuild talks to peripherals. OpenMBot Link is proposed for application traffic over the existing serial link on open firmware. Standard MicroPython tools remain available for maintenance. See the [roadmap](../ROADMAP.md#usb-communication-and-native-protocol) for the spike and its qualification. Start with Python and introduce portable Rust/native crates only for real reuse, resource/safety constraints or measured benefit. Keep ESP-IDF and MicroPython upstream and qualify Xtensa linkage on the original silicon. Prefer the existing upstream runtime where it fits. A C adapter is permitted as a fallback. No empty crates or binding packages.

The [OpenMBot Link spike](USB-LINK-SPIKE.md) exercises the open-firmware UART with a standalone MicroPython startup script and read-only requests. The managed runtime remains the integration target.

## 3. Managed runtime (target)

```mermaid
flowchart TD
  Sensors[Physical samples] --> Valid[Timestamp and validity]
  Valid --> State[Estimator and optional maps]
  State --> Apps[Navigation / telemetry]
  Apps --> Cmd[Command request]
  Clients[SDK / MicroPython / ROS] --> Cmd
  Cmd --> Owner[Ownership and expiry]
  Owner --> Safety[Independent safety supervisor]
  Valid --> Safety
  Safety --> Act[Bounded actuator commands]
  Act --> Motors[Motor hardware]
```

Native watchdog independent of Python/ROS/network execution. Stock backend uses only proven vendor-side enforcement; reduced guarantees must be explicit. Startup without motion, explicit arming, finite command lifetime and no auto-resume on reconnect. Stop latency requires physical qualification. No direct unmanaged motor path in normal operation.

## Minimal contracts

SI units, right-handed X forward/Y left/Z up. Acquisition time distinct from host receipt. Invalid, stale and unknown samples distinct. One authoritative estimate per output. Local hazard map and global dead-reckoning occupancy grid are separate concepts; do not claim SLAM without map-based localization. Versioned recordings preserve source/calibration. Introduce fields only when consumed; evolve with conformance fixtures.

## First slice

The Python example uses one planar differential-drive model in a rectangular room. A finite velocity command and explicit clock steps drive the pose, both wheel encoders, yaw rate and ideal lateral acceleration. A five-ray sonar beam reports the nearest modeled return within 3 m, with `None` for a missing echo. Wall contact stops the modeled circular chassis and both wheels. These are software fixtures with illustrative dimensions. Hardware timing and safety require their own physical evidence.

G1 uses upstream stock command evidence and reproducible OpenMBot fixtures to qualify the stock USB reader and the simulated motion contract. Physical stock validation remains a separate release decision. [Stock verification issue](https://github.com/bjoernellens1/OpenMBot/issues/3)

## Simulated exploration

The G2 mapper estimates planar motion from calibrated wheel angles and modeled gyro samples. It updates a local occupancy grid using the sonar cone and leaves cells alone when no echo is available. The grid and estimated trajectory share the frame of the initial pose. This is dead-reckoning mapping, with no global correction or loop closure.

```mermaid
flowchart LR
  Robot[Simulator] --> Samples[Timed sensor samples]
  Samples --> Mapper[Odometry and occupancy grid]
  Samples --> Recording[Versioned recording]
  Recording --> Mapper
  Mapper --> View[Live map and replay]
  Mapper --> Bridge[Optional ROS 2 bridge]
```

The exploration loop selects finite commands through the SDK. It stops on explicit user input and records the stopped simulator state. Replay feeds the recorded observations through the same mapper and produces the estimated trajectory and map without commanding the robot again.

The 24-second scenario uses a rectangular room and 0.2 m map cells. A timed scan builds the initial view. A short sequence of false long echoes exercises encoder-based stall detection, a bounded reverse and a recovery turn. The run also exercises natural and injected missing echoes. Calibration uses the simulator's 0.03 m wheel radius and 0.12 m axle track. It records encoder scales, gyro scale and bias, and sonar scale and bias with each run.

## Firmware emulation

The virtual robot target shares one world model between the fast SDK simulator and firmware peripherals. The emulator runs the actual bootloader and firmware, while the virtual peripheral bridge converts UART traffic to the same wheel and sensor state used in direct simulation. The [virtual mBot2 roadmap](../ROADMAP.md#virtual-mbot2) defines the UART2 gate and the order for adding devices and interactive views.

```mermaid
flowchart LR
  Tests[SDK contracts and fixtures] --> Fast[Fast simulator]
  Tests --> Serial[Virtual serial]
  Serial --> ESP[ESP32 emulator and firmware]
  ESP --> Devices[Virtual mBuild and board devices]
  Devices --> World[Shared robot and room model]
  Fast --> World
```

The [virtual starter shield](../openmbot/virtual_mbuild.py) responds to battery and encoder-position queries on the mBuild UART stream. The QEMU smoke test feeds bytes from its UART2 socket into `StarterShield.feed()` and returns the resulting bytes to the guest. Encoder reads sample the same `Robot` used by the SDK simulator, with port 1 mapped to the left wheel and port 2 to the right for the virtual device. Reads leave the simulation clock and motion state unchanged. Further device commands require their own fixtures.

Run the smoke test from the checkout on a host with Unix sockets. Supply Espressif's Xtensa QEMU and a locally built 8 MiB emulated CONTROL flash with the bootloader, partition table, MicroPython application and prepared FAT volume. Keep the flash image private.

```sh
python -m scripts.qemu_mbuild_smoke --qemu /path/to/qemu-system-xtensa --flash /path/to/emulated-flash.bin
```

The test boots a disposable copy over virtual UART0 and runs the firmware driver over UART2. It verifies the driver's fallback on a corrupt checksum, the valid battery reply immediately afterward, and both encoder readings before and after a simulated turn. The JSON report gives the versions, image SHA-256, observed results and pass status. A failed stage exits with status 1. Physical USB and sensor qualification require bench evidence.

The stock F3 session owns one serial port and sends one request at a time. A caller supplies a reply prefix with a fresh correlation value and a body size limit for the operation. A write failure, read failure, missing reply or oversized reply header retires the session. Reconnect starts a new session and sends only explicit new requests. A request that times out may have already reached the device. Host timeout and reconnect rules leave device-side command expiry to physical qualification. The [stock read-only contract](STOCK-F3-CONTRACT.md) describes how the Live Mode adapter verifies readiness and reads sensors.

`openmbot.virtual_serial.VirtualSerial` provides a headless serial endpoint for protocol fixtures. A test peer schedules raw reply chunks and disconnects relative to each request. Reads advance the virtual clock shared with `F3Session(clock=port.monotonic)`. Deadline and stale-reply checks run without wall-clock sleeps. The envelope tests use opaque payloads. The stock adapter fixtures exercise upstream-grounded Live Mode exchanges, and a Linux pseudoterminal exercises the SDK through pySerial.

## Emulated update and rollback

The [dedicated firmware plan](https://github.com/bjoernellens1/OpenMBot/pull/19) uses a separate 8 MiB emulated layout with confirmed application slot A, erased slot B and a prepared shared FAT volume. To repeat the update witness, supply that private image and a distinct compatible application binary. The host needs Espressif QEMU, `mcopy` and `fsck.fat`.

```sh
python -m scripts.qemu_ota_smoke --qemu /path/to/qemu-system-xtensa \
  --flash /path/to/emulated-flash.bin --candidate /path/to/second-app.bin
```

The witness stages the candidate on the disposable FAT copy. Add `--candidate-on-fat` to check and reuse an existing `/update.bin`, for example after uploading the file over a virtual UART. It must match `--candidate` byte for byte before QEMU starts.

The test verifies a bad digest leaves the selector and inactive slot unchanged, restarts after a partial write between blocks, and checks guest and host readback of a complete candidate. It then verifies rollback before confirmation, persistent boot selection after confirmation, and both slots' user files on the shared FAT volume. The JSON report records each passed check. A full-size application can take several minutes to write in QEMU. Physical update and restoration trials need separate bench evidence.

## Donor boundaries

Internal prototypes provide firmware/protocol knowledge, sensing, safety, odometry, mapping, calibration, exploration and simulation evidence. University-owned code and vendor artifacts are not assumed redistributable. Keep exact approved revisions, files and rights in the [provenance record](PROVENANCE.md). Keep private source details private. Use independent tests and permitted code. Research autonomy and large CAD assets remain outside the required production runtime.
