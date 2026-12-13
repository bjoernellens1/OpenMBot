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

## Dual-core scheduling policy

Use one upstream ESP-IDF FreeRTOS SMP instance; do not boot separate OSes or implement a custom scheduler. The original ESP32 has two symmetric LX6 cores, shared flash/PSRAM/peripherals and core-local interrupts. Keep the upstream MicroPython VM and its Python threads on core 1 (`MP_TASK_COREID` in v1.29.0); Python threads also share its GIL. Native tasks must not access Python objects or take the VM lock in their timing-critical path.

| Configuration | Core 0 | Core 1 |
| --- | --- | --- |
| A: USB-only initial candidate | Native control/acquisition; bounded Link and telemetry at lower priority; IDF services | Unmodified VM and user apps |
| B: common / Connected initial candidate | Wi-Fi/ESP-NOW and system services; Link/telemetry at appropriate priorities | Higher-priority native control/acquisition/odometry; lower-priority VM |
| C: comparison | Pin control/acquisition as in B; allow eligible noncritical native workers to migrate | Same control affinity and VM |

Compare A and B on the USB-only build before choosing a common default. Compare A, B and C with networking under Connected load; keep a single production mapping if it meets deadlines in both profiles. Do not pin all work merely for symmetry or pursue maximum CPU utilization. Keep two additional native tasks initially, use timer/ISR notifications and bounded non-blocking bus state machines, and retain lower-priority work budgets. Wi-Fi default task priority is 23 on core 0; esp_timer task normally runs at priority 22 on core 0, and lwIP at 18 without fixed affinity in the documented IDF 5.5.2 defaults. Inspect the actual generated sdkconfig, task/interrupt allocation and priorities; do not assume these defaults are the deployed configuration. Do not starve system or idle tasks. Initialize and release owned peripheral interrupts from their pinned owner; external peripheral interrupts are normally allocated to the calling core. ESP-IDF's lazy FPU context switch pins tasks that use hardware float; explicitly pin the estimator and prefer float32 after accuracy validation, avoiding software double or floating point in ISR paths.

Use one writer for each state domain; cross-core bounded queues/notifications and short synchronized copies for snapshots. Never rely on volatile alone or disabling interrupts on only one core for shared-state safety. Never hold a shared lock while waiting for UART/I2C, VM, radio, logging or storage. Keep IRQ work minimal; native tasks must remain independent of VM GC. No flash writes while armed by default; cache-disabled flash operations can suspend tasks on both cores and block PSRAM/flash accesses. Core affinity is not fault isolation; retain independent shield expiry and hardware watchdogs.

Before committing to placement, run matched builds and workloads: idle, sustained VM CPU loop/GC, normal sensor polling, absent chassis/timeout, Link streaming and recorder wrap, and (Connected) concurrent ESP-NOW/Wi-Fi traffic/reconnect. Record per-core and per-task runtime, acquisition age, control-period jitter p50/p95/p99/max, deadline misses, Link RTT, queue drops, heap/stack and safe stop behavior. Compare QEMU functional behavior and real board timing separately. A short single-core reference build is optional if useful, not another supported profile. Prefer the smallest design meeting the measured deadlines; no extra worker or change to MicroPython affinity unless profiling establishes need. Do not intentionally stall the physical CPU or flash a candidate unattended before recovery/safety qualification.

Sources: [IDF SMP](https://docs.espressif.com/projects/esp-idf/en/v5.5/esp32/api-reference/system/freertos_idf.html), [system task priorities](https://docs.espressif.com/projects/esp-idf/en/v5.5.2/esp32/api-guides/performance/speed.html), [interrupt affinity](https://docs.espressif.com/projects/esp-idf/en/v5.5.2/esp32/api-reference/system/intr_alloc.html), [MicroPython core selection](https://github.com/micropython/micropython/blob/v1.29.0/ports/esp32/mphalport.h), [MicroPython thread creation](https://github.com/micropython/micropython/blob/v1.29.0/ports/esp32/mpthreadport.c), [flash constraints](https://docs.espressif.com/projects/esp-idf/en/release-v5.5/esp32/api-reference/peripherals/spi_flash/index.html).

## Profiling-driven placement and budgets

Include low-overhead native counters in the shared health/telemetry schema: interval per-core idle/busy time (report denominator and account for sleep), task runtime and affinity, execution vs response time, periodic deadline misses, max and percentile jitter, fresh per-sensor rate/age, bus wait, queue high water/drop, stack and heap minima, GC and storage events. Measure profiler overhead on/off. Use FreeRTOS runtime stats/idle counters for periodic summaries, esp_timer_get_time for elapsed time, and per-core cycle counts only on pinned tasks with known frequency and bounded intervals/wrap handling. Formatted runtime reports and full SystemView traces are development-only; never format/stream traces in a control task. IDF 5.5 UART SystemView traces one selected core at a time and shares limited serial bandwidth; use JTAG only if the physical board exposes a usable debug path. Otherwise use bounded native counters/trace summaries via Link, no competing UART0 owner or flash logging.

Build a host-side sweep of the existing A/B/C affinity options. Hold toolchain, clocks/power state, driver configuration, sensor inputs or recorded replay, radio workloads, rates and feature set fixed. Run idle, Wi-Fi+ESP-NOW, estimator, display/audio as applicable, full concurrent workloads, GC, peripheral silence, congestion and reconnect. Repeat with burst/soak workloads on physical hardware. Choose the simplest placement satisfying stop and control requirements, then compare tail latency, fresh sample age and application headroom. A provisional 20–30% idle margin per core is a heuristic, not a deadline guarantee. Treat QEMU timing only as a regression indicator. Keep critical tasks, driver interrupt owners and float-using estimator pinned; choose alternative qualified placements at startup/disarmed. Use bounded rate/backpressure adaptation for background telemetry, logging and optional DSP; never reduce safety supervision to recover throughput. No bespoke dynamic scheduler or live migration of active safety/driver tasks.

## One authoritative multisensor state estimate

Current host Mapper integrates wheel increments and conditionally blends gyro endpoints using a fixed weight. Sonar updates the occupancy grid but not pose. Preserve this as the baseline/reference, separate odometry from mapping, and extend the shared sample contract with individual timestamps, raw/calibrated values, covariance/quality, validity, and calibration ID. Measure asynchronous sample latency and clock uncertainty; do not pretend serial reply time is sensor acquisition time.

Start with planar differential-drive prediction and a small float32 error-state or extended Kalman filter, using measured wheel increments/velocity and yaw gyro with bias, calibrated geometry and process/measurement noise. Candidate state [x,y,yaw,v,gyro_bias]; add states only if observable and validated. Predict at fresh gyro timestamps (initial target 100 Hz); update on fresh wheel samples (25–50 Hz target), publish continuous local odom 50–100 Hz with covariance and ages. Handle encoder rollover/restarts, stale samples, missing gyro fallback, zero-motion bias updates and irregular dt. Avoid treating derived wheel yaw, velocity and pose as independent evidence; model shared uncertainty. Use accelerometer for tilt/gravity compensation, stationarity, impact and slip diagnostics; do not double integrate noisy accelerometer data by default. Flat-floor nonholonomic constraint is conditional on traction/terrain, not proof of motion. Inflate uncertainty or mark degraded/invalid when slipping, lifted or missing sensors; no fabricated freshness or zero motion on failure.

Additional modalities provide gated corrections only when their observations are informative:
- Sonar: beam-aware range prediction against a known or independently established map, with association, incidence/echo quality and innovation checks; one forward echo does not uniquely constrain planar pose. Do not feed a map built from the same uncertain observations back as independent truth. Unknown/outlier/missing echoes are mapping or hazard data, not pose fixes. Use a bounded timestamped correction path or host localization and map-to-odom transform; handle delayed observations with a short replay window or reject with explicit reason.
- Quad RGB: calibrate per-channel reflectance/color and sensor geometry across lighting, use known lines/edges/intersections or identifiable surveyed floor markers for lateral/heading or position constraints where observable. Ordinary unmarked floor colors do not measure displacement; no assumed optical flow. Validate marker association and ambiguity; unknown markers remain observations.
- Microphone: original CyberPi single-channel audio is not a bearing sensor. Optional native I2S/DMA feature extraction for motor/impact/stall diagnostics, or cooperative known acoustic landmarks with validated timing/geometry and multipath rejection. Do not fuse audio into pose by default, do not persist raw audio by default. ESP-NOW peer messages are not ranging or absolute localization.
- Optional host/external map-based pose corrections or surveyed references use explicit covariance, frame, capture time and provenance; do not fuse the same data twice. Device owns continuous odom->base_link; a single localization authority owns map->odom when available. API exposes one coherent state with local odom and optional corrected map pose, quality and age. Odometry drifts without external constraints; no absolute localization claims without evidence.

Calibrate wheel radius/track/scales, encoder signs, gyro bias/scale and axes/temperature, sonar offset/beam and range, RGB reflectance/geometry under actual surfaces and lighting. Reuse deterministic simulator/replay reference; acquire synchronized independent ground truth (overhead calibrated camera/fiducial tracking or surveyed paths) on physical bench. Compare wheel only; wheel+gyro baseline; adaptive estimator; add accel diagnostics, sonar map constraints and RGB landmark constraints separately; audio experimental only when repeatable gain. Use identical input sequences, held-out environments/paths and fault injections (straight, turns, square/loop, slip, stops, missing samples, unknown/ambiguous features). Report trajectory absolute/relative error with fixed initial frame/no hidden scale alignment, yaw/endpoint/loop drift, covariance consistency, rejection/availability, compute latency, deadline misses and memory. Add a modality only if held-out accuracy/robustness improves without violating timing. Keep measurement providers independently reusable; no full SLAM stack in mandatory Core.

## Numeric and hardware optimization policy

Use native float32 for estimator/covariance and calibrated robotics math initially; original LX6 has hardware single-precision FPU, double is software. Use float-suffixed constants and single-precision math APIs; inspect compiler warnings/ELF for accidental double promotion, preserve finite checks and covariance stability (no global fast-math). Use integer 64-bit monotonic microsecond timestamps, subtract before converting dt; unwrap encoder counts with appropriate width; use int16 raw IMU/audio and bounded integer wire fields, uint8/int8 occupancy/validity where suitable. Keep local origins to limit float32 position loss; use float64 host reference for accuracy checks. Fixed-point Q15/Q31 and reduced precision only after range, overflow, saturation, quantization and long-run drift analysis; not for covariance by default. Exploit sparse small fixed-size estimator matrices, scalar/sequential updates where independent, preallocate buffers, cache constants, avoid redundant serialization and dense inversion. Evaluate per-kernel -O2 vs size-optimized build, not global unsafe optimization. Hardware SPI/I2S DMA, UART interrupts, hardware I2C/ADC and timers reduce CPU polling; use compatible internal DMA memory. ULP remains low-power only.

Benchmark native scalar C vs selected ESP-DSP optimized kernels on original ESP32: vendor cycle table illustrates that 256-sample s16 dot product (437 cycles) beats f32 (1047) but 256-complex-point fixed-point FFT (45746) is slower than f32 (23210); int16 16x16 matrix multiply is essentially tied with f32 (~24697 vs 24659 cycles). These are upstream kernel microbenchmarks, not OpenMBot results or guarantees. Include conversion, cache, buffering and library footprint in end-to-end comparisons; no unnecessary accelerator/library dependencies. Keep a portable scalar/reference fallback. Benchmark matched float32 vs float64 reference and candidate fixed-point or DSP kernels on actual revision 1.0; use accuracy equivalence thresholds established before runs and preserve calibration/uncertainty. Optimize only demonstrated hotspots.

References: [ESP-IDF speed profiling](https://docs.espressif.com/projects/esp-idf/en/release-v5.5/esp32/api-guides/performance/speed.html), [FreeRTOS stats and FPU](https://docs.espressif.com/projects/esp-idf/en/v5.5/esp32/api-reference/system/freertos_idf.html), [IDF 5.5 tracing](https://docs.espressif.com/projects/esp-idf/en/release-v5.5/esp32/api-guides/app_trace.html), [ESP-DSP benchmark](https://docs.espressif.com/projects/esp-dsp/en/latest/esp32/esp-dsp-benchmarks.html), [REP-105](https://www.ros.org/reps/rep-0105.html). No new hardware evidence or implementation claimed. Keep this within the existing native runtime qualification, not a new active milestone.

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
