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

The dedicated firmware uses ESP-IDF boot selection between two OpenMBot application slots with shared LittleFS v2. The target gives OpenMBot Link and future optional Makeblock compatibility the same runtime and safety authority. The [roadmap recovery gate](../ROADMAP.md#recovery-gate) governs initial installation.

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

## Native robotics operating layer (proposed)

[OpenMBot Core](CORE.md) defines the proposed production split: native device management, acquisition, normalized state, local estimation, managed actuation, communication, logging and lifecycle under ESP-IDF/FreeRTOS, with MicroPython as the application environment. The portable kernel remains independent of platform and transport. This is a target for #61, not a claim about the existing QEMU fixtures or an expansion of v0.1.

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

The optional Core recorder copies the native acquisition cache into a bounded PSRAM ring. The sampler runs below acquisition and Link. The host exports cursor-based pages in Link maintenance and replays the resulting archive offline. [Core recording trial](../firmware/core/README.md#c6-recording-trial)

Motion in the dedicated QEMU fixture requires `NativeRobot.connect_emulated()` and explicit arming. An ESP-IDF timer clears a memory-only setpoint when its lease expires, including while MicroPython’s scheduler is held. The host projects that setpoint into the same simulator model. The witness verifies explicit stop, expiry after disconnect and disarmed reconnect. [Native SDK motion witness](NATIVE-FEASIBILITY.md#native-sdk-motion-in-qemu)

The C4 QEMU motion profile puts Link and MicroPython requests through the same native authority. Its control task owns the finite emulated lease and checks fresh encoder progress. The virtual shield has its own expiry clock, which keeps running when the guest is paused. The normal Core profile serves read-only telemetry. [C4 witness and watchdogs](../firmware/core/README.md#c4-managed-motion-in-qemu)

The stock F3 session owns one serial port and sends one request at a time. A caller supplies a reply prefix with a fresh correlation value and a body size limit for the operation. A write failure, read failure, missing reply or oversized reply header retires the session. Reconnect starts a new session and sends only explicit new requests. A request that times out may have already reached the device. Host timeout and reconnect rules leave device-side command expiry to physical qualification. The [stock read-only contract](STOCK-F3-CONTRACT.md) describes how the Live Mode adapter verifies readiness and reads sensors.

`openmbot.virtual_serial.VirtualSerial` provides a headless serial endpoint for protocol fixtures. A test peer schedules raw reply chunks and disconnects relative to each request. Reads advance the virtual clock shared with `F3Session(clock=port.monotonic)`. Deadline and stale-reply checks run without wall-clock sleeps. The envelope tests use opaque payloads. The stock adapter fixtures exercise upstream-grounded Live Mode exchanges, and a Linux pseudoterminal exercises the SDK through pySerial.

The Core candidate starts an ESP-IDF acquisition task on CPU 0 and reserves UART2 before starting MicroPython on CPU 1. The task publishes timestamped battery, encoder and sonar samples with independent validity and sequence. The MicroPython bindings and the lower-priority native Link task consume cached state without waiting on the bus. Link owns UART0 until a maintenance request transfers it to the upstream REPL. A hard reset starts a fresh Link session. The v0.1 firmware supplies the on-demand conformance reference. [Core build and acquisition witness](../firmware/core/README.md)

## Dedicated boot and recovery

```mermaid
flowchart TD
  ROM[ESP32 ROM and serial recovery] --> IDF[Upstream ESP-IDF 5.5.6 bootloader]
  IDF --> A[OpenMBot slot A · 3 MiB]
  IDF --> B[OpenMBot slot B · 3 MiB]
  A --> Core[Native Core]
  B --> Core
  Core --> Link[USB Link and diagnostics]
  Core --> VM[MicroPython maintenance and applications]
  VM --> VFS[Shared LittleFS v2]
```

The first dedicated install replaces Makeblock's second stage at `0x1000` with the standard ESP-IDF bootloader and retains the ESP32 ROM bootloader. The upstream second stage validates normal boot images and selects or rolls back application slots using the partition table at `0x8000`. The qualified build enables rollback and the boot watchdog, uses size optimization and warning-level boot logs, and preserves ESP32 revision 1.0 compatibility and the qualified flash settings. Native acquisition and Link start before user code. Maintenance can interrupt a busy startup or recover from a failed startup. [ESP-IDF bootloader guide](https://docs.espressif.com/projects/esp-idf/en/v5.5.6/esp32/api-guides/bootloader.html)

Motor-safe startup and discovery belong to Native Core and the shield. Native Core also owns any future ULP and standby integration. The host and Core handle firmware upload. MicroPython owns user programs and any application selection interface. The read-only profile uses normal boot. Keep validation enabled when qualifying a future deep-sleep path. Assess secure boot and flash encryption separately before any provisioning.

Pin the exact deployed bootloader and keep it with the private recovery artifacts. Ordinary firmware updates write the inactive application slot and preserve the bootloader, partition table and shared files. Change the bootloader only for a compatibility requirement or important upstream fix. Qualify updates against the deployed bootloader. [ESP-IDF A/B update guide](https://docs.espressif.com/projects/esp-idf/en/v5.5.6/esp32/api-reference/system/ota.html)

## Emulated update and rollback

The 8 MiB QEMU witness uses an initial slot A application, erased slot B and the shared filesystem. It supports the dedicated LittleFS v2 layout and the historical FAT12 image. Supply a disposable flash image and a distinct compatible application binary. The host needs Espressif QEMU and `littlefs-python` for LittleFS or `mcopy` and `fsck.fat` for FAT.

```sh
python -m scripts.qemu_ota_smoke --qemu /path/to/qemu-system-xtensa \
  --flash /path/to/emulated-flash.bin --candidate /path/to/second-app.bin
```

Add `--native-link-base --native-link-candidate` when both applications use native Link. The witness stages the candidate on the disposable filesystem. For legacy FAT, add `--candidate-on-fat` to reuse an existing `/update.bin` after uploading it over the virtual UART. It must match `--candidate` byte for byte before QEMU starts.

The test rejects a bad digest, cuts power during a sector write and during confirmation, and checks guest and host readback of a complete candidate. It verifies rollback for an unconfirmed or damaged candidate, persistent boot selection after confirmation, and files shared by both slots. A full-size application can take several minutes to write in QEMU. Physical app-slot updates require bench evidence.

## Digital twin: live, emulated, simulated and replayed

One host-side observer/visualization adapter consumes the existing SDK, native runtime and recordings. No additional device middleware, mandatory ROS dependency, firmware UI or physics model for visualization. Prefer an optional [Rerun SDK/Viewer](https://rerun.io/docs/) for the first interactive 3D, time-series and replay view (upstream URDF import and animated joint transforms); reuse existing ROS/RViz where useful. Keep the rendering dependency optional and the canonical log/viewer independent. Do not start a custom web dashboard or a new repository.

```mermaid
flowchart TD
    Real[Physical Core: Link now, MAVLink 2 target] --> Adapters[SDK state adapters]
    Guest[Actual firmware in QEMU] --> Adapters
    World[Shared deterministic world] <-->|Virtual peripherals / finite wheel commands| Guest
    World --> Adapters
    Log[Recorded sensor/state/command stream] --> Adapters
    Adapters --> State[Timestamped twin state]
    State --> Viewer[3D model / map / plots / event timeline]
    State --> Compare[Replay and shadow residuals]
    Model[Versioned cleared robot description and calibration] --> Viewer
    Model --> World
```

- **State contract:** robot identity, boot/session, model/calibration and schema revisions, source clock/time and host arrival time; per-field age, validity and provenance. Reuse SDK sensor/pose/recording types; introduce a small host aggregate only for fields consumed by the viewer. Measured joint angles and sensor readings, native or explicitly labeled host-estimated pose/covariance, requested/admitted commands (when available), health and faults remain distinct. The current native odometry is simulation-gated and Link does not stream every state yet; show unavailable fields honestly. Never treat missing data as zero.
- **Frames:** SI, X forward/Y left/Z up, `odom -> base_link -> sensor/wheel frames`; optional `map -> odom` from a single localization authority. Animate wheels with encoder angles, sonar beam/return with age and validity, trajectory and uncertainty, RGB sites and IMU only when acquired. Separate estimated occupancy from known world geometry. Ground truth and predicted state use separate named entities and timelines; they must never enter a deployable estimator or application as real sensor data. A real robot has no ground truth unless independently tracked.
- **Model:** use one provenance-cleared versioned mechanical description (URDF/visual primitives, simple collisions, measured calibration), generated from canonical geometry, not separate hand-maintained meshes for each backend. Use an explicitly provisional primitive model until measurements and asset redistribution rights are resolved. Leave unknown dimensions/extrinsics/inertials unknown in the qualified model. No private donor code/assets in public history.
- **Emulation:** reuse current QEMU UART0/virtual UART2 peer and deterministic world; real firmware controls virtual wheels, virtual devices return modeled observations, host truth stays outside firmware. Fast simulation uses the same world directly. Advance the world once from one clock/owner; viewer and recorder never advance physics. Pause/step/speed control applies to simulation/replay only, not the physical robot. Expose actual emulated capabilities; don't imply QEMU models all board peripherals or radio. Reuse firmware binaries and fixtures, no second board emulator.
- **Replay and synchronization:** normalize live/recorded streams without changing acquisition time, preserve device/host clock mapping and uncertainty; reset namespaces on a new session, mark gaps and stale state, bound live rendering queues. Retain raw transport/OMBR logs for reproducible replay; viewer exports are derived, not an additional required onboard format. Log commanded vs admitted vs observed motion separately. Interpolation is display-only, bounded and explicitly marked.
- **Shadow twin (later):** run a separate predictive world from the observed initial state and timestamped admitted commands, compare wheel speed, yaw/range, trajectories and residuals with real data or independent tracking. Fit parameters offline on calibration trajectories and validate held-out runs; show uncertainty and drift. No automatic changes to physical firmware, calibration or actuation from the viewer. MuJoCo/contact physics, floor material response and multi-robot worlds are optional later enhancements; reuse canonical generated descriptions when available rather than adding a second kinematics model.

### First twin increment

After the current physical Core milestone, reuse the existing deterministic room and SDK to show a primitive robot, rotating wheels, sonar, trace/map, sensor time series, and source/freshness labels in a single optional host viewer. Read-only real and QEMU sessions use the same presentation adapter; start with existing Link until MAVLink telemetry is ready. Replay one existing recording with gaps and a session change; native pose if available, labeled host estimate otherwise. Demonstrate the same view for fast sim, actual firmware emulation and a real read-only session; keep UI controls separate from the existing managed command API. A single functional demo and affected tests suffice. Do not make 3D assets, custom frontend, MuJoCo, new message schema or viewer development a prerequisite for the current hardware bring-up.

## Donor boundaries

Internal prototypes provide firmware/protocol knowledge, sensing, safety, odometry, mapping, calibration, exploration and simulation evidence. University-owned code and vendor artifacts are not assumed redistributable. Keep exact approved revisions, files and rights in the [provenance record](PROVENANCE.md). Keep private source details private. Use independent tests and permitted code. Research autonomy and large CAD assets remain outside the required production runtime.
