# Architecture

The diagrams describe the target design. The Python SDK uses the same sensor sample type across the mBot2 simulator, the stock F3 USB adapter and OpenMBot Link. The stock and ordinary Link adapters provide read-only telemetry. G3 verifies bounded motion in the simulator, a synthetic stock F3 fixture and the dedicated QEMU motion fixture.

## 1. System context

```mermaid
flowchart TD
  Python[Python SDK] --> API[Robot API]
  ROS[ROS 2 host bridge] --> API
  Web[Web control] --> API
  API --> Stock[Stock adapter: USB serial and F3]
  API --> Native[Open firmware adapter over OpenMBot Link]
  API --> Sim[Simulator]
  Stock --> Vendor[CyberPiOS]
  Native --> Runtime[Native runtime and safety]
  Compatibility[Optional mBlock and Python compatibility] --> Runtime
  MP[MicroPython maintenance and development] --> Runtime
  Runtime --> Drivers[Hardware drivers]
  Drivers --> Robot[mBot2 and mBuild]
  Vendor --> Robot
```

The portable SDK has no ROS dependency. The host ROS 2 simulator bridge uses standard messages, REP-103/105 frames and one publisher for each TF edge. It sends simulator commands through the SDK. The stock and native ROS readers publish wheel angles and range from read-only SDK connections. [ROS 2 bridge and readers](../ros/README.md)

Future micro-ROS is optional, assessed against the host bridge for memory, jitter and value. Future Blockly generates SDK code or integrates upstream visual tools.

The dedicated firmware design uses ESP-IDF boot selection between two OpenMBot application slots with a shared rollback-compatible filesystem. The target gives OpenMBot Link and future optional Makeblock compatibility the same runtime and safety authority. The [roadmap recovery gate](../ROADMAP.md#recovery-gate) governs the change from the bench layout.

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

Core must not depend on transports, specific boards, UI, ROS, Python or ML frameworks. F3 talks to stock CyberPiOS and mBuild talks to peripherals. Start with Python and introduce portable Rust/native crates only for real reuse, resource/safety constraints or measured benefit. Keep ESP-IDF and MicroPython upstream and qualify Xtensa linkage on the original silicon. Prefer the existing upstream runtime where it fits. A C adapter is permitted as a fallback. No empty crates or binding packages.

The public QEMU guest runs the OpenMBot Link startup application with standard MicroPython tools available for maintenance. [OpenMBot Link protocol and emulation](USB-LINK-SPIKE.md)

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

The target native watchdog runs independently of Python, ROS and network execution. The managed runtime starts disarmed, requires explicit arming and admits commands with a finite lifetime. Reconnect starts a new disarmed session. All actuator commands pass through the managed runtime. Any future stock motion backend must use proven vendor-side enforcement with explicit guarantees. Physical stopping and timing require bench qualification.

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

The [virtual mBuild peer](../openmbot/virtual_mbuild.py) answers battery, encoder and range queries on UART2. Encoders sample the same `Robot` used by the SDK simulator, with port 1 mapped to the left wheel and port 2 to the right. Reads leave the simulation clock and motion state unchanged. The SDK reads the samples through Link on the guest’s virtual UART0 connection. [Public QEMU image and smoke test](PUBLIC-QEMU-IMAGE.md)

The optional Core recorder copies the native acquisition cache into a bounded PSRAM ring. The sampler runs below acquisition and Link. Link maintenance supports cursor-based host export and a bounded on-device snapshot on the shared FAT volume. Both use the same offline replay format. [Core recording trial](../firmware/core/README.md#c6-recording-trial)

The optional Connected profile publishes the same source cache to one encrypted ESP-NOW peer. The trial can mirror state and event packets to an authenticated TLS endpoint. `Connected.health()` reports clock proof, driver queue behavior and application delivery decisions. Peer timing and session handling are separate from the local motion authority. [Connected telemetry](CONNECTED-TELEMETRY.md)

The standalone board-services witness builds the GPIO33 ULP program and checks the board pin map and Himem in QEMU. An opt-in ESP Emulator run exercises SPI DMA with a virtual expander, I²S microphone input and RTC timer wake. The Core and Connected profiles stay awake during normal operation while physical wake is qualified. [Board-services trial](../firmware/feasibility/board_services/README.md)

The separate standby witness runs on disposable Core and Connected images. It checks RTC timer wake, retires the previous native Link session and verifies the motion authority is disarmed before a fresh `HELLO`. The Connected Wi-Fi trial verifies authenticated telemetry on both sides of a station shutdown, timer wake and reassociation. [Native Link wake trial](../firmware/feasibility/board_services/README.md#native-link-wake-trial)

Motion in the dedicated QEMU fixture requires `NativeRobot.connect_emulated()` and explicit arming. An ESP-IDF timer clears a memory-only setpoint when its lease expires, including while MicroPython’s scheduler is held. The host projects that setpoint into the same simulator model. The witness verifies explicit stop, expiry after disconnect and disarmed reconnect. [Native SDK motion witness](NATIVE-FEASIBILITY.md#native-sdk-motion-in-qemu)

The C4 QEMU motion profile puts Link and MicroPython requests through the same native authority. Its control task owns the finite emulated lease and checks fresh encoder progress. The virtual shield has its own expiry clock, which keeps running when the guest is paused. The normal Core profile serves read-only telemetry. [C4 witness and watchdogs](../firmware/core/README.md#c4-managed-motion-in-qemu)

The P2 QEMU profiles vary control and odometry placement and recorder eligibility at build time. UART2 acquisition and Link transport stay on CPU 0, and the MicroPython VM stays on CPU 1. The C5 estimator is the sole writer of the experimental `odom` snapshot and uses timestamped pairs from the acquisition cache. The witness reads the effective task affinities and installed UART interrupt routes during disarmed maintenance. [Placement comparison](../firmware/core/README.md#p2-task-placement-comparison)

The optional Core profiler reads counters through the MicroPython diagnostics. It measures UART2 read wait, Link dispatch and control jitter in the guest. The Link witness measures host round trips separately. Kernel cycle data are available for the fixed-frequency estimator build. With tickless idle disabled, the profiler records explicit light-sleep call intervals. The standby witness withholds awake utilization for observations that cross a call. [Core health counters](../firmware/core/README.md)

The stock F3 session owns one serial port and sends one request at a time. A caller supplies a reply prefix with a fresh correlation value and a body size limit for the operation. A write failure, read failure, missing reply or oversized reply header retires the session. Reconnect starts a new session and sends only explicit new requests. A request that times out may have already reached the device. Host timeout and reconnect rules leave device-side command expiry to physical qualification. The [stock read-only contract](STOCK-F3-CONTRACT.md) describes how the Live Mode adapter verifies readiness and reads sensors.

`openmbot.virtual_serial.VirtualSerial` provides a headless serial endpoint for protocol fixtures. A test peer schedules raw reply chunks and disconnects relative to each request. Reads advance the virtual clock shared with `F3Session(clock=port.monotonic)`. Deadline and stale-reply checks run without wall-clock sleeps. The envelope tests use opaque payloads. The stock adapter fixtures exercise upstream-grounded Live Mode exchanges, and a Linux pseudoterminal exercises the SDK through pySerial.

The Core candidate starts an ESP-IDF acquisition task on CPU 0 and reserves UART2 before starting MicroPython on CPU 1. The task publishes timestamped battery, encoder and sonar samples with independent validity and sequence. The MicroPython bindings and the lower-priority native Link task consume cached state without waiting on the bus. The opt-in IMU profile exposes one timestamped I²C cache through both interfaces. Link owns UART0 until a maintenance request transfers it to the upstream REPL. A hard reset starts a fresh Link session. The v0.1 firmware supplies the on-demand conformance reference. [Core build and acquisition witness](../firmware/core/README.md)

## Emulated update and rollback

The [dedicated firmware plan](https://github.com/bjoernellens1/OpenMBot/pull/19) uses a separate 8 MiB emulated layout with confirmed application slot A, erased slot B and a prepared shared FAT volume. To repeat the update witness, supply that private image and a distinct compatible application binary. The host needs Espressif QEMU, `mcopy` and `fsck.fat`.

```sh
python -m scripts.qemu_ota_smoke --qemu /path/to/qemu-system-xtensa \
  --flash /path/to/emulated-flash.bin --candidate /path/to/second-app.bin
```

The witness stages the candidate on the disposable FAT copy. Add `--candidate-on-fat` to check and reuse an existing `/update.bin`, for example after uploading the file over a virtual UART. It must match `--candidate` byte for byte before QEMU starts. For a slot running native Link, select `--native-link-base` for A or `--native-link-candidate` for B. Each selected slot answers a tagged `PING` in a fresh session before handing UART0 to maintenance.

The test verifies a bad digest leaves the selector and inactive slot unchanged, restarts after a partial write between blocks, and checks guest and host readback of a complete candidate. In a separate pre-activation copy, the host stops QEMU during a guest sector write. The witness verifies the matching candidate prefix and erased suffix on disk, then cold-boots slot A and checks its user file and the FAT volume. A separate copy of the activated image has one byte flipped in slot B before first boot. The bootloader must fall back to confirmed slot A with its user file intact, then keep booting A after marking B aborted.

The confirmation interruption runs on another copy. The host stops QEMU after ESP-IDF erases the candidate's selector sector and checks that every byte outside it still matches the pre-confirmation image. The witness then cold-boots confirmed slot A and checks both user files, both application slots and the FAT volume. The original copy verifies ordinary rollback, completed confirmation and persistent boot selection. The JSON report records each passed check. A full-size application can take several minutes to write in QEMU. Physical update and restoration trials need separate bench evidence. [ESP-IDF selector rewrite](https://github.com/espressif/esp-idf/blob/v5.5.6/components/app_update/esp_ota_ops.c#L498-L510)

Add `--return-candidate /path/to/third-app.bin` to continue on the same emulated device after confirming B. This third application must run native Link. The witness overwrites the now-inactive slot A, verifies that an interrupted write and an unconfirmed boot both recover to B, then confirms A and reboots it through a fresh Link session. It checks readback of the new application, the unchanged slot B image and all three saved user files.

## Donor boundaries

Internal prototypes provide firmware/protocol knowledge, sensing, safety, odometry, mapping, calibration, exploration and simulation evidence. University-owned code and vendor artifacts are not assumed redistributable. Keep exact approved revisions, files and rights in the [provenance record](PROVENANCE.md). Keep private source details private. Use independent tests and permitted code. Research autonomy and large CAD assets remain outside the required production runtime.
