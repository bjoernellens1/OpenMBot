# OpenMBot Core — native robotics operating layer

**Status: proposed v0.2 architecture, not implemented or physically qualified.** Preserve the v0.1 software preview and its acceptance gates. This document consolidates the runtime, radio, logging and hardware follow-up in [#61](https://github.com/bjoernellens1/OpenMBot/issues/61); it is not an additional release roadmap.

## Boundary

ESP-IDF and FreeRTOS provide scheduling, interrupts, memory and vendor hardware abstraction. OpenMBot Core owns reusable robotics services and device resources. MicroPython is the high-level application environment, not the execution dependency for native I/O, control, telemetry or safety.

The product-level Core contains a portable robotics kernel plus a platform runtime and drivers. The portable kernel does not depend on ESP-IDF, Python, ROS, transport or board details. Retain the host SDK and fast simulator as consumers of the same contracts; keep a single authoritative implementation for each deployed algorithm. Initially preserve the current Python reference implementations and fixtures for conformance; replace redundant implementations only after verified equivalence.

```mermaid
flowchart TD
    MP[MicroPython applications] --> API[Managed robotics API]
    Host[Host SDK / ROS / mBlock adapter] --> Transport[Native Link / optional network]
    Transport --> API
    API --> Control[Native command and safety authority]
    API --> State[Normalized timestamped state]
    Drivers[Native board and mBuild drivers] --> Acquire[Scheduled sensor acquisition]
    Acquire --> Convert[Decode, calibrate, validate]
    Convert --> State
    State --> Estimate[Local state estimation]
    Estimate --> State
    State --> Control
    Control --> Drivers
    State --> Telemetry[Bounded telemetry and event recorder]
    Telemetry --> Transport
    Drivers --> IDF[ESP-IDF and FreeRTOS]
```

## Service ownership

| Service | Native responsibility | Application boundary |
| --- | --- | --- |
| Device and resource management | Board configuration, discovery, capability/health state, exclusive bus and peripheral ownership | Choose supported sensors and request configuration |
| Sensor I/O | Asynchronous acquisition, deadlines, parser and bus arbitration, sample timestamps | Read latest values or subscribe; no raw owned-bus transactions in managed operation |
| Normalization | Decode vendor values, SI units, frame conventions, calibration, range/validity checks; retain raw diagnostics when requested | Choose calibration or request a qualified procedure |
| Local state | Wheel/gyro odometry, velocity, estimator validity and uncertainty, basic slip/stall indicators | Mission logic; optional higher-level estimation and external map corrections |
| Actuation and safety | One command authority, finite leases, limits, arm/stop, fault state and independent expiry; use existing shield control loops | Submit bounded intent; never directly own the motor bus |
| Communications | Native Link parser/session, bounded RX/TX, optional Wi-Fi and ESP-NOW peer service | Request/reply, state/events and peer application messages |
| Telemetry and recording | Cached state, event sequence and timestamps, bounded stream, preallocated rolling RAM history and export | Select rates/fields, retrieve logs, host visualization |
| Health and time | Monotonic clock, boot/session identity, deadline/queue counters, reset reason, clock-offset quality | Read diagnostics and correlate robot logs |
| Board services | Buttons, LED, display transfer, light and optional audio; shared I2C/SPI arbitration | Draw UI, make sounds, respond to events |
| Power and lifecycle | Disarmed startup, maintenance ownership, safe VM reset, watchdogs, optional standby/wake | Run/stop programs and request qualified power states |

Core is not a second operating system or a complete robotics framework. No full SLAM, planners, exploration policies, GUI, Blockly, Arena, full ROS graph or generic DDS/message bus in the mandatory runtime. Keep mapping and global localization on the host initially. Optional onboard algorithms can consume the same state and request motion. The initial local estimator is dead reckoning, not absolute localization.

## Data plane and API

A hardware transaction is not a public sensor read. The driver owns framing and correlation; a scheduled acquisition service updates a cached sample with per-field timestamp, sequence, validity, source and calibration identity. Distinguish device acquisition from receiver timestamp when a sensor does not expose its own clock. Never relabel an old value as fresh. Standardize forward-positive wheel angles in radians, velocities in SI units, X forward/Y left/Z up, and explicit local odom versus globally corrected map. Raw values are opt-in diagnostics.

Use a small native API with stable semantics, not a promise of specific method names yet: capabilities, state/sensors/odometry, bounded command and stop, events/telemetry, recording export, health, calibration and program/maintenance mode. Use the same concepts across host and embedded Python APIs, but keep wire serialization distinct from the in-process ABI. Copy small coherent snapshots under bounded synchronization; use bounded preallocated chunks/buffers for bulk data. No unbounded queue, dynamic allocation or Python object manipulation in critical execution. Prefer latest-wins state and separate ordered events with explicit sequence gaps; slow consumers cannot block control.

## Execution and memory

Start with two native services in addition to the upstream VM/system tasks: a high-priority control and acquisition service with a non-blocking bus state machine, and a lower-priority transport/telemetry service. A timer or ISR only records/notifies; no blocking I/O inside an ISR. Split further only when measurements justify it. Compare core affinity under both USB-only and Connected profiles, accounting for IDF Wi-Fi tasks and flash-cache/PSRAM limitations. Do not equate FreeRTOS priority or core affinity with a hard real-time guarantee.

Critical state, queues and required ISR code reside in appropriate internal memory. PSRAM holds application memory and a bounded rolling recorder; optional flash persistence is rate/size bounded and disarmed-only by default. RTC retained diagnostics are best effort, not guaranteed power-loss storage. Use standard upstream WDT, timer, UART, I2C, SPI, DMA and power APIs. ULP is optional diagnostic/wake support, not motor authority.

Use C for initial ESP-IDF tasks, driver and MicroPython binding integration; consider portable no_std Rust for protocol/math kernels when it improves reuse or robustness and the ABI/linker regression suite passes. Retain original ESP32 revision 1.0 compatibility. Core is USB-only; Connected adds networking and ESP-NOW without a separate runtime. Target latest compatible stable toolchain through the existing #61 qualification plan.

## Lifecycle and failure contracts

Native services start independently of the VM's user program. A CPU-heavy Python loop, GC or Python exception must not block acquisition or diagnostic access. User program failure or reset revokes its command authority; replacement sessions and wake start disarmed. Native Link owns UART0 in operation; explicit disarmed maintenance transfers it to upstream REPL/mpremote, and safe recovery restores it. Managed mode restricts raw access to owned hardware; this is not a security sandbox for arbitrary native code. Independent motor-shield expiry and physical stopping must be proven, including on CPU failure; resetting the CyberPi alone is not a stop guarantee.

## Minimal migration and acceptance

1. Read-only native vertical slice: native task, one real sensor provider, normalized cached sample, thin MicroPython binding and virtual Link endpoint. Compare against current Python fixture. Prove service progress with VM busy/GC/held, missing chassis and silent/malformed peripheral.
2. Generalize only needed devices: native mBuild scheduling, IMU, board capabilities, Link session ownership and maintenance. Keep physical motion disabled until recovery and supervised hardware qualification pass.
3. Admit physical bounded motion through one native authority with independent shield expiry; test watchdog/reconnect/reset and stopping. Then integrate local encoder+gyro estimation using current host conformance and replay fixtures.
4. Add bounded RAM recorder, USB subscription/export and health metrics. Add optional Wi-Fi/ESP-NOW, standby and other peripheral services only behind their own measured need and qualification.

Measure fresh sample rates and age, end-to-end latency and deadline misses (p50/p95/p99/max), bus occupancy, stop behavior, stack/heap and image size. Use QEMU and the fast simulator for functional acceptance; record real board timing, electrical behavior and physical stopping separately. Reuse the board recovery gate, #61, existing G4 and future v0.2 planning. No remote destructive operations or new active milestone. Avoid a task per peripheral, a generic plugin framework, and speculative full native rewrites.

## Current evidence

The existing [USB Link startup](../firmware/usb_link/main.py) and [sensor providers](../firmware/usb_link/link_shield.py) run in MicroPython. The [native timer fixture](../firmware/feasibility/esp_timer_latch/native_timer_latch.c) clears only an emulated setpoint. The [host mapper](../openmbot/mapping.py) provides an existing local odometry reference. These support the migration but do not yet demonstrate a native robotics runtime or physical real-time guarantees.
