# Architecture

The diagrams describe the target design. The Python SDK uses the same sensor sample type across the mBot2 simulator, the stock F3 USB adapter and OpenMBot Link. The stock and ordinary Link adapters provide read-only telemetry. G3 verifies bounded motion in the simulator, a synthetic stock F3 fixture and the dedicated QEMU motion fixture.

## 1. System context

```mermaid
flowchart TD
  Python[Python SDK] --> API[Robot API]
  ROS[ROS 2 host bridge] --> API
  Web[Web control] --> API
  API --> Stock[Stock adapter: USB serial and F3]
  API --> Native[Open firmware adapter: Link now, MAVLink 2 target]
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

MAVLink 2 is the selected native communication target (see below). Future micro-ROS or direct XRCE-DDS is optional, assessed against the host bridge for memory, jitter and value. [OpenMBot Studio](../ROADMAP.md#openmbot-studio--web-programming-planned-follow-up) is the planned web programming client, based on the MIT-licensed ViperIDE with upstream Blockly added as an editor mode. Reuse its CodeMirror, REPL, file manager, offline assets and Python tooling; use an adapter to the existing authorized management/session path. Blockly generates Python and C/C++ directly against the same robot API, alongside independent text projects. Retain MicroPython application/REPL support; prefer a cached WASM-hosted Espressif LLVM/LLD toolchain and official ESP-IDF ELF Loader for trusted standalone native programs, conditional on the original-ESP32 module compatibility and memory/lifecycle demonstration in #145. No new compiler fork, parallel wire protocol or duplicated control path.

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

## MAVLink 2 communication target

MAVLink 2 is the selected primary production protocol for OpenMBot Core; current Link v1 remains the implemented baseline until a staged migration passes. Use upstream generated C bindings and pymavlink on the host. Pin the generator, dialect XML and library revision in the build when the first slice is implemented. Prefer the standard common dialect; add an OpenMBot dialect only for demonstrated missing semantics (capabilities, explicit finite-command leases, maintenance or compact state). Do not implement MAVLink framing or CRC independently, or pull in a flight-control stack. Existing SDK and simulator APIs remain stable.

| Need | First choice / scope |
| --- | --- |
| Identity and status | HEARTBEAT (ground rover), SYS_STATUS; advertise only actual capabilities |
| Sensors and estimate | DISTANCE_SENSOR, BATTERY_STATUS, IMU and ODOMETRY as supported; compact custom state only if measured bandwidth requires it |
| Native commands | Standard command/acknowledgement where semantics fit; preserve native finite expiry, explicit ownership/arming and disarm; a custom message may be needed for explicit leases |
| Time | TIMESYNC with measured offset quality; monotonic local safety timing remains independent |
| Configuration | Parameter service for supported, infrequently changed settings |
| Files and recordings | MAVLink FTP later, backed by bounded native file/recording service, disarmed persistence and explicit authorization |
| Firmware | File transfer or HTTPS OTA later, using one existing ESP-IDF inactive-slot update service and verification/rollback; FTP alone is not a firmware installer |
| Programming and recovery | Explicit disarmed UART0 handover to upstream mpremote/REPL, hard-reset recovery and ROM serial recovery |
| Peer communication | Same MAVLink message definitions over Wi-Fi/ESP-NOW where full frames fit; radio/channel management remains in Connected |
| ROS 2 | Host bridge now; optional micro-ROS or direct XRCE-DDS later |

Preserve Core SI units and right-handed X-forward/Y-left/Z-up conventions. Convert to each MAVLink message's explicitly selected frame (e.g. FRD/NED conventions where required), units, quaternion ordering, covariance, time domain and unavailable-value semantics at the adapter. Do not label wheel-only local odometry as global position; never fabricate GPS, attitude, battery voltage or covariance. Host translates back to ROS conventions. MAVLink packet sequence tracks link loss, not by itself command freshness or authorization. Native control admission remains the sole authority, including on reconnect, disconnect, duplicate or expired requests. Local and remote operations use the same lease and stop contract.

Keep generated parsing and transmission outside the critical control loop; use a bounded latest-state queue and priority for management/control replies, with explicit event loss counters. Maintain one owner of UART0 with explicit mode handover; do not simultaneously parse two protocols on one serial stream. Native sampling and logging are independent of transport.

Migration: finish current physical bring-up on the qualified Link path; then a single read-only USB MAVLink vertical slice (heartbeat, sensor state and local odometry when available), host SDK/ROS integration, followed by managed commands and maintenance parity. Compare size, internal RAM/stack, wire rate, message age, tail latency and control jitter against the existing primary build at matched rates. Use representative emulator/physical smoke and affected tests; no new exhaustive matrix. Retire Link as normal production messaging after parity; retain old host fixtures and a known-good recovery image. Delay optional micro-ROS/XRCE-DDS and radio expansion until the primary messaging path works.

Sources: [MAVLink 2 serialization](https://mavlink.io/en/guide/serialization.html), [common messages](https://mavlink.io/en/messages/common.html), [C library generation](https://mavlink.io/en/mavgen_c/), [FTP](https://mavlink.io/en/services/ftp.html), [signing](https://mavlink.io/en/guide/message_signing.html). This section is a decision and target, not a claim that MAVLink has been built or measured on CyberPi.

## Minimal contracts

SI units, right-handed X forward/Y left/Z up. Acquisition time distinct from host receipt. Invalid, stale and unknown samples distinct. One authoritative estimate per output. Local hazard map and global dead-reckoning occupancy grid are separate concepts; do not claim SLAM without map-based localization. Versioned recordings preserve source/calibration. Introduce fields only when consumed; evolve with conformance fixtures.

## Adaptive 6DoF state target

Adaptive multimodal fusion is a first-class Core objective. Use the existing scheduled acquisition and recording service, one native estimator and one authoritative state; the [C5 contract](CORE.md#one-authoritative-multisensor-state-estimate) defines its specialized ground-constrained ESKF and qualification. All standard mBot2 sensors can contribute either a geometric measurement or a context/health cue; unavailable sensors must not prevent IMU/encoder operation.

```mermaid
flowchart LR
  IMU[6-axis IMU] --> Samples[Timed calibrated samples]
  Wheels[Wheel encoders] --> Samples
  Sonar[Ultrasonic sonar] --> Samples
  RGB[Quad RGB ground sensor] --> Samples
  Mic[Microphone features] --> Samples
  Samples --> Fusion[3D ESKF]
  Samples --> Health[Adaptive reliability and health]
  Fusion -->|Innovation and uncertainty| Health
  Health -->|Bounded Q/R and gating| Fusion
  Fusion --> State[Local 6DoF pose and covariance]
  Health --> State
  State --> Wire[MAVLink 2 / current Link adapter]
  Wire --> Host[SDK / ROS / shared 3D twin]
  Samples --> Log[Existing bounded recorder]
  State --> Log
```

The local state represents position and a unit quaternion, velocity where observed, covariance, time and health. Ground-contact motion integrates wheel displacement along the estimated 3D orientation, not free inertial translation. Tilt is gravity-constrained when acceleration permits; yaw and position drift without independent observations, and lifted/slipping translation can be unobservable. Publish degraded/unknown components rather than invent a pose fix. The independent motor authority and hazard checks do not depend on adaptive confidence.

Use the selected MAVLink 2 target (#132, migration evidence #134), standard ODOMETRY with explicit frames, quaternion, covariance and quality where supported; sensor telemetry and health use applicable common-dialect messages. Translate the Core SI/FLU convention at the adapter and preserve unknown values. Existing Link remains the migration/fallback path. The shared twin (#133) consumes the same pose through nav_msgs/Odometry and TF, with diagnostic_msgs/DiagnosticArray for sensor health; display uncertainty, age and degraded modes, not a second dashboard estimator. Motion-capture truth is a separate synchronized stream for evaluation, never silently fed to the deployed estimate.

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

## Adaptive ground-constrained 3D estimation

This is the next estimator design under C5. The canonical pose is timestamped position `(x, y, z)` and a unit quaternion, with uncertainty, frame conventions and tracking quality. MAVLink `ODOMETRY`, ROS 2 odometry and TF, and the dashboard consume the same estimate. Raw IMU stays available for replay and diagnostics. A 6DoF representation can express pickup and inversion even when the robot has no reliable hand-carried translation.

```mermaid
flowchart TD
  IMU[IMU and encoders] --> Geom[Motion and gravity observations]
  Sonar[Ultrasonic sonar] --> Assoc[Echo validation and map association]
  Assoc --> Geom
  RGB[Ground colour sensor] --> Context[Surface and motion context]
  Mic[Microphone and vibration] --> Context
  Geom --> Health[Sensor reliability and innovation monitoring]
  Context --> Health
  Geom --> ESKF[Ground-constrained 3D ESKF]
  Health --> ESKF
  ESKF --> Output[Timestamped pose, uncertainty and tracking quality]
```

The proposed native ESKF maintains `(p, q, b_g)` and a nine-dimensional error state for position, rotation and gyro bias. A dense FP32 covariance uses 324 bytes before scratch space. On trusted ground contact, each wheel increment advances position along the quaternion's forward direction. Gyro propagation and gravity correction share one orientation and bias state. On slip or pickup, reduce or suspend wheel updates and let position uncertainty grow. During handling, the attitude stays live and any short IMU lift preview remains separate from the canonical position. Map-relative sonar or an independently referenced external pose can correct accumulated drift in observable directions.

| Input | Role in the first prototype |
| --- | --- |
| 6-axis IMU | Propagate orientation and estimate gyro bias. Gate gravity correction during acceleration and vibration. |
| Wheel encoders | Measure travel and turning when there is traction. Compare their motion with gyro and IMU evidence before trusting them. |
| Ultrasonic sonar | Associate range with qualifying mapped geometry. Gate inconsistent echoes and account for beam, tilt and incidence. |
| Quad ground colour | Look for marked surfaces and transitions. Use categorical readings as context and verify raw reflectance access before treating it as contact evidence. |
| Microphone | Test whether motor-band energy, rolling noise and impacts predict slip or floor changes. Control for motor speed, ambient noise and onboard audio. |

Check timestamps, validity and sensor consistency before updating. Use normalized innovations to detect outliers and bounded changes to measurement covariance `R` and process covariance `Q` when evidence persists. If two observations share sensor noise, model that correlation or choose one update. Unmapped sonar echoes, RGB classes and acoustic features can inform reliability without supplying a pose measurement. Keep fault handling and adaptive weights visible alongside the pose.

Compare the existing quaternion Mahony and wheel baseline, VQF with the same wheel model, and the ESKF against the same timestamped motion-capture recordings. Use separate tuning and evaluation runs for ramps, floor materials, wheel slip, pickups and sensor gaps. Compare fixed and adaptive covariance first, then test the incremental value of microphone and RGB context. Proposed targets are up to 200 Hz IMU processing, below 5% of one ESP32 core and 16 KB for the static estimator, and below 10% of one core for the full analytical fusion pipeline. Measure those budgets and pose latency on the CyberPi before promoting a backend. Optional camera, ToF, LiDAR and learned weighting can use the same interface as follow-up experiments.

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

Motor-safe startup and discovery belong to Native Core and the shield. Native Core also owns any future ULP and standby integration. The host and Core handle firmware upload. MicroPython remains the initial application runtime and REPL. The shared program lifecycle and CyberPi selection interface must also accommodate a future qualified native program backend (#145); they retain the same native command authority and existing persistence/recovery contract. The read-only profile uses normal boot. Keep validation enabled when qualifying a future deep-sleep path. Assess secure boot and flash encryption separately before any provisioning.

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

Provide a lightweight browser dashboard and optional research capabilities on the **same data/model/visualization path**. Do not build two twins or maintain separate rendering engines. Use the existing SDK/backend, map, recorder and QEMU world; no mandatory ROS installation, new embedded middleware, proprietary cloud service or separate project.

### Selected viewer and canonical interfaces

Start with an existing [Lichtblick](https://lichtblick-suite.github.io/docs/) browser/desktop viewer and a checked-in dashboard layout. It supports Foxglove WebSocket, ROS message schemas, 3D visualization, plots and MCAP playback; reuse its panels rather than write our own Three.js renderer, web framework, charts, playback controls or frontend build system. Verify that a pinned prebuilt viewer and selected layout work locally/offline. Offer hosted viewer only as an optional convenience, not a required cloud dependency. Keep the visualization adapter read-only and bound to loopback by default. No separate visualization frontend, Rerun, or additional rendering dependency unless a concrete missing capability warrants it. Studio (#145) extends ViperIDE for programming and reuses the web teleop/PWA from #134 as integrated, with one authorized device session, existing viewers, state projection and model. Keep the existing research visualization path; do not create a second renderer or robot authority.

```mermaid
flowchart TD
    Real[Physical Core: Link now, MAVLink 2 target] --> SDK[Existing SDK / backend]
    Guest[Actual firmware in QEMU] --> SDK
    World[Shared deterministic simulator] <-->|Virtual peripherals / finite wheel commands| Guest
    World --> SDK
    Log[Recorded sensor/state/command stream] --> SDK
    SDK --> Project[One projection to standard ROS message schemas]
    Model[One versioned URDF and calibration] --> Project
    Project --> Standalone[Optional Python WebSocket and MCAP sink]
    Project --> ROS[Existing ROS 2 Jazzy publisher]
    Standalone --> View[Same Lichtblick dashboard layout]
    ROS --> Bridge[Upstream Foxglove bridge]
    Bridge --> View
    ROS --> Research[RViz / rosbag2 / Gazebo / external tracking]
```

Canonical interfaces: keep MAVLink 2 as the selected embedded wire protocol (#132), existing SDK types and native recording semantics as the internal contract, and standard ROS 2 message definitions as the host visualization/research interchange. Use SI units and REP-103/105 frames. Do not invent a second dashboard DTO hierarchy, general-purpose state bus, custom serialization or an alternative map format.

| State | Canonical host interface |
| --- | --- |
| Robot geometry | URDF/Xacro (one model; cleared visual assets) |
| Transforms / joint state | tf2_msgs/TFMessage, sensor_msgs/JointState |
| Local pose, twist and covariance | nav_msgs/Odometry |
| IMU, range, battery | sensor_msgs/Imu, Range, BatteryState |
| Map and trajectory | nav_msgs/OccupancyGrid, nav_msgs/Path |
| Runtime status | diagnostic_msgs/DiagnosticArray |
| Commands | Existing SDK managed motion; geometry_msgs/TwistStamped in ROS when qualified |
| Recordings | Existing onboard OMBR plus host MCAP with standard schemas; rosbag2 for research |

One shared conversion from SDK/recorder data to canonical fields, used by both sinks. Reuse the current ROS publisher logic; adapt the type construction/serialization boundary rather than duplicate data conversion. In research mode use the existing ROS driver and upstream foxglove_bridge, and rosbag2. For the no-ROS install, first verify a small optional Python adapter using the upstream Foxglove SDK (MIT, WebSocket and MCAP) and, if needed, rosbags' Jazzy type store/CDR serializer. Publish the exact ROS 2 schema (ros2msg/ros2idl + CDR), using upstream type definitions and libraries rather than hand-writing serializers. These are candidate optional extras, not core dependencies; pin only after a working end-to-end demo. Confirm actual browser URDF/model asset loading, transform and map rendering, late-join static data, live/replay timestamp behavior, and packaging before selecting the minimal standalone implementation. If a separate type serializer is necessary, share the semantic field projection with the ROS publisher; never create parallel sensor processing. No ROS runtime, Node/npm, new HTTP server or GPU simulation is required for the proposed lightweight dashboard. Prebuilt viewer installation/serving is separate from the Python adapter unless a supported bundle is proven.

### Dashboard layout

One saved layout with a large robot-following, slightly elevated 3D view, orbit/top-down controls, articulated robot, floor occupancy grid, measured sonar cone/return, trajectory and pose uncertainty; compact speed/battery/link/fault indicators and plots of sensor values on the side. Use standard marker or viewer scene schemas only for presentation primitives not represented directly by standard messages, derived from the same model/state. Use no fake obstacle meshes, 3D reconstruction or exact robot pose claims from sparse sonar. Unknown/free/occupied map regions are distinct, and collision geometry is distinct from estimated occupancy. Use existing replay controls, not a second timeline. A clean FSD-inspired layout is a configuration target, not a UI clone or a new renderer.

### Uncertainty-aware map visualization

For the teleop mapping slice in #134, keep one planar sparse occupancy/TSDF representation and the existing 3D viewer rather than building a volumetric map. The current integration branch's `openmbot/sparse_map.py` already stores bounded occupancy log-odds and uint8 independent occupied-hit counts (viewpoint/time gating); its 16x16 blocks export SDF, weight and display occupancy through snapshot/diff. Reuse `scripts/web_static/lib/mapblock.js` and the instanced wall-block renderer in `scripts/web_static/world.js`. This is a follow-up contract, not a claim that the new visual mode is implemented.

| Visual encoding | Meaning |
| --- | --- |
| Tall, coarse, translucent | Provisional occupied hypothesis with high uncertainty |
| Shorter, thinner/finer, more opaque/solid | More strongly supported and spatially localized occupied hypothesis |
| Colour mode: uncertainty | Perceptually ordered ramp (e.g. warm amber to cool teal), with legend and explicit missing state |
| Colour mode: independent valid hits | Separate sequential, optionally logarithmic/saturating ramp; show count or saturated lower bound on inspection |
| Free / unknown | Keep existing free tint and unknown/unrendered space distinct from occupied hypotheses |

Height is an artificial uncertainty envelope, not physical wall height, measured elevation or clearance. Derive visual height and opacity monotonically from an explicitly labeled bounded evidence/uncertainty proxy (e.g. inverse occupied confidence, gated by independent support/pose quality when available), with a nonzero minimum visible height. Do not claim a calibrated spatial covariance from occupancy log-odds alone. Valid-hit count is support, not certainty: repeated same-view samples, stale/invalid returns, misses and contradictions must not inflate it; contradictions can shrink occupancy confidence even with many historic hits. Unknown or absent hit data is not zero. Preserve existing non-maximum suppression and occupied/free thresholds for localization and planning; only draw plausible provisional evidence, not every unknown cell. Actual measured terrain height and 6DoF pose remain separate.

Implement the smallest visual increment first: use existing display occupancy and instanced transforms/material attributes; if counts are not exposed, add an optional versioned/feature-detected uint8 hit plane to the existing dirty-block snapshot/diff codec, reusing stored counters (256 raw bytes per 16x16 block, not a new array in the estimator). Legacy three-plane payloads and recordings remain readable with hit mode unavailable. TSDF weight is not a substitute for valid-hit count. Update attributes only on changed blocks; preserve epoch/reset/reconnect and neighbour invalidation, bounded instance count, mobile rendering budget and existing distance-colour mode. No per-cell scene graph, extra render passes, synthetic Z voxels, new map protocol, dependency or robot-side work for presentation alone.

Start with reversible display-only coarsening within existing block/tile boundaries: group contiguous similarly uncertain cells without inventing occupancy across free/unknown gaps, split to native resolution when evidence and pose precision support it; use hysteresis to avoid flicker. Never show artificial sub-cell detail. If later actual map storage/compute is limiting, compare an optional bounded hierarchical tile refinement of the same map with the fixed-resolution baseline at matched input/rate. Account for parent/child evidence and conservative split/merge without copying certainty, double-counting or erasing unknown/free boundaries. Avoid changing the working SLAM kernel until an independently useful measured improvement exists.

Reuse existing sparse-map quality/replay and teleop tests for weak/strong/contradicted echoes, repeated same-view hits, block seams, missing metadata, reset and snapshot/diff compatibility. Verify one live or recorded teleop scene; compare map/pose decisions and output digests where unchanged, dirty-block processing latency, actual encoded bytes, peak memory and desktop/mobile frame times. Keep all motion and hazard decisions independent of display extrusion. Track implementation in #127 and #134, not a separate renderer or mapping project.

### Shared model, provenance and time

- Use one measured, provenance-cleared robot description; a provisional primitive URDF is acceptable before full geometry is measured. Generate downstream meshes/collision/SDF from canonical data only as needed. Do not duplicate model parameters or publish private donor assets. Unmeasured geometry remains explicitly provisional.
- Use `odom -> base_link -> sensor/wheel frames` and optional `map -> odom` from a single localization authority. Native pose when available, otherwise clearly labeled host estimate. The current native odometry is simulation-gated and Link does not stream every state yet. Show absent sensors as unavailable, not zero. Preserve per-field acquisition/receipt timestamps, session, freshness, calibration, uncertainty and provenance; do not imply ROS wall time is device acquisition time.
- Physical telemetry, simulated observations, estimated state, simulation truth and predictions are distinct. Only independent tracking provides real ground truth. Use separate namespaces/frames for shadow simulation and truth; never feed truth to deployable estimation. Bound queues, keep acquisition independent of viewer/recorder, mark gaps and session changes. Interpolation is display-only, bounded and labeled. Retain the onboard recorder and existing replay format; host MCAP is a derived/export format, not a firmware requirement.
- QEMU reuses the actual firmware, virtual mBuild and shared deterministic world; one physics clock/owner. The viewer never advances physics or acquires its own UART connection. Pause/step/speed control applies to simulation/replay only, not physical motion. Do not claim unsupported emulated peripherals or radio fidelity.

### Optional research extension

ROS 2 Jazzy is the research integration layer, with the same URDF, messages, frames and viewer layout. Use RViz only when existing ROS workflows need it, rosbag2/MCAP for research recordings, and Gazebo Harmonic when the simple simulator cannot represent the required dynamics, contact or sensor behavior. Connect QEMU to that world through the existing virtual-peripheral boundary when a specific experiment needs full firmware-in-the-loop. MuJoCo stays optional for measured research/learning needs, not a second default simulator. Use external motion capture and one shadow twin for system identification: admitted commands in, compare measured vs predicted wheel/pose/sensor state and covariance, fit offline and validate on held-out trajectories. No automatic calibration changes or motion authority from the visualization layer.

### First increment and scope

After the current physical Core milestone, start with the existing simulator, one provisional URDF, an existing viewer layout and standard joint/odom/map/sensor topics. Reuse the same projection for live read-only physical Link (MAVLink after migration), QEMU and one recording. The standalone optional install must work with a clean supported Python environment and a browser/viewer without ROS; research mode must consume the same canonical interface. Measure only a representative live update workload and verify a single recording/replay and reconnect. Do not require all sensor channels, a comprehensive dynamics model, custom UI, research dependencies or a new application schema before the initial demo. Stop at this acceptance; extend only for a demonstrated use case.

References: [Lichtblick live data](https://lichtblick-suite.github.io/docs/docs/connecting-to-data/live-data/), [supported schemas](https://lichtblick-suite.github.io/docs/docs/visualization/message-schemas/), [Foxglove SDK](https://github.com/foxglove/foxglove-sdk), [ROS 2 CDR schemas](https://docs.foxglove.dev/docs/getting-started/custom/custom-schema-encodings), [rosbags type store](https://ternaris.gitlab.io/rosbags/topics/typesys.html). This is a proposed design; viewer interoperability, performance and installation have not yet been tested on OpenMBot.

## Donor boundaries

Internal prototypes provide firmware/protocol knowledge, sensing, safety, odometry, mapping, calibration, exploration and simulation evidence. University-owned code and vendor artifacts are not assumed redistributable. Keep exact approved revisions, files and rights in the [provenance record](PROVENANCE.md). Keep private source details private. Use independent tests and permitted code. Research autonomy and large CAD assets remain outside the required production runtime.
