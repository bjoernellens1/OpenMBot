# Architecture

Status: target design unless marked implemented. The Python SDK currently runs the idealized simulator. The stock F3 envelope and serial session have offline contract tests.

## 1. System context

```mermaid
flowchart TD
  Python[Python SDK] --> API[Robot API]
  ROS[ROS 2 host bridge] --> API
  Web[Web control] --> API
  API --> Stock[Stock adapter: USB first]
  API --> Native[Open firmware adapter]
  API --> Sim[Simulator: initial slice]
  Stock --> Vendor[CyberPiOS]
  Native --> Runtime[Native runtime and safety]
  MP[MicroPython] --> Runtime
  Runtime --> Drivers[Hardware drivers]
  Drivers --> Robot[mBot2 and mBuild]
  Vendor --> Robot
```

Host ROS 2 bridge first, no ROS dependency in the portable core. Use standard messages, REP-103/105 frames, a single publisher for each TF edge and the same motion safety path. Future micro-ROS is optional, assessed against host bridge for memory, jitter and value. Future Blockly generates SDK code or integrates upstream visual tools.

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

Core must not depend on transports, specific boards, UI, ROS, Python or ML frameworks. F3 talks to stock CyberPiOS; mBuild talks to peripherals; do not conflate them. Start with Python and introduce portable Rust/native crates only for real reuse, resource/safety constraints or measured benefit. Keep ESP-IDF and MicroPython upstream; qualify Xtensa linkage on the original silicon. Prefer existing upstream runtime where it fits. C adapter fallback is permitted. No empty crates or binding packages.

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

The stock F3 session owns one serial port and sends one request at a time. A caller supplies a reply prefix with a fresh correlation value and a body size limit for the operation. A write failure, read failure, missing reply or oversized reply header retires the session. Reconnect starts a new session and sends only explicit new requests. A request that times out may have already reached the device. Host timeout and reconnect rules leave device-side command expiry to physical qualification. The [stock read-only contract](STOCK-F3-CONTRACT.md) describes how the Live Mode adapter verifies readiness and reads sensors.

`openmbot.virtual_serial.VirtualSerial` provides a headless serial endpoint for protocol fixtures. A test peer schedules raw reply chunks and disconnects relative to each request. Reads advance the virtual clock shared with `F3Session(clock=port.monotonic)`. Deadline and stale-reply checks run without wall-clock sleeps. The envelope tests use opaque payloads. The stock adapter fixtures exercise upstream-grounded Live Mode exchanges, and a Linux pseudoterminal exercises the SDK through pySerial.

## Donor boundaries

Internal prototypes provide firmware/protocol knowledge, sensing, safety, odometry, mapping, calibration, exploration and simulation evidence. University-owned code and vendor artifacts are not assumed redistributable. Keep exact approved revisions, files and rights in the [provenance record](PROVENANCE.md). Keep private source details private. Use independent tests and permitted code. Research autonomy and large CAD assets remain outside the required production runtime.
