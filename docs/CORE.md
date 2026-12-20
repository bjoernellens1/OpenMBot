# OpenMBot Core — native robotics operating layer

**Status — v0.2 architecture with runtime candidates in open pull requests.** [ROADMAP.md](../ROADMAP.md) owns the current delivery goal, and [CONTRIBUTING.md](../CONTRIBUTING.md) defines change-proportionate testing and evidence reuse. Detailed profiling, qualification and sensor-ablation experiments below are design/reference methods, not mandatory reruns for each change. [Issue #61](https://github.com/bjoernellens1/OpenMBot/issues/61) tracks physical qualification.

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
| Communications | Native transport: Link v1 today, MAVLink 2 selected target; bounded RX/TX, optional Wi-Fi and ESP-NOW | State/events, managed commands, configuration and file services |
| Telemetry and recording | Cached state, event sequence and timestamps, bounded stream, preallocated rolling RAM history and export | Select rates/fields, retrieve logs, host visualization |
| Health and time | Monotonic clock, boot/session identity, deadline/queue counters, reset reason, clock-offset quality | Read diagnostics and correlate robot logs |
| Board services | Buttons, LED, display transfer, light and optional audio; shared I2C/SPI arbitration | Draw UI, make sounds, respond to events |
| Power and lifecycle | Disarmed startup, maintenance ownership, safe VM reset, watchdogs, optional standby/wake | Run/stop programs and request qualified power states |

Core is not a second operating system or a complete robotics framework. No full SLAM, planners, exploration policies, GUI, Blockly, Arena, full ROS graph or generic DDS/message bus in the mandatory runtime. Keep mapping and global localization on the host initially. Optional onboard algorithms can consume the same state and request motion. The initial local estimator is dead reckoning, not absolute localization.

The production communication target is [MAVLink 2](ARCHITECTURE.md#mavlink-2-communication-target). Keep current Link during physical bring-up and until migration parity; use generated bindings and the same normalized state, recorder, update and command authority. Optional micro-ROS/XRCE-DDS is a later adapter, not an internal middleware dependency. Detailed Link evidence below describes the implemented baseline, not a second production protocol to extend indefinitely.

## Data plane and API

A hardware transaction is not a public sensor read. The driver owns framing and correlation; a scheduled acquisition service updates a cached sample with per-field timestamp, sequence, validity, source and calibration identity. Distinguish device acquisition from receiver timestamp when a sensor does not expose its own clock. Never relabel an old value as fresh. Standardize forward-positive wheel angles in radians, velocities in SI units, X forward/Y left/Z up, and explicit local odom versus globally corrected map. Raw values are opt-in diagnostics.

Use a small native API with stable semantics, not a promise of specific method names yet: capabilities, state/sensors/odometry, bounded command and stop, events/telemetry, recording export, health, calibration and program/maintenance mode. Use the same concepts across host and embedded Python APIs, but keep wire serialization distinct from the in-process ABI. Copy small coherent snapshots under bounded synchronization; use bounded preallocated chunks/buffers for bulk data. No unbounded queue, dynamic allocation or Python object manipulation in critical execution. Prefer latest-wins state and separate ordered events with explicit sequence gaps; slow consumers cannot block control.

## Execution and memory

Start with two native services in addition to the upstream VM/system tasks: a high-priority control and acquisition service with a non-blocking bus state machine, and a lower-priority transport/telemetry service. A timer or ISR only records/notifies; no blocking I/O inside an ISR. Split further only when measurements justify it. Compare core affinity under both USB-only and Connected profiles, accounting for IDF Wi-Fi tasks and flash-cache/PSRAM limitations. Do not equate FreeRTOS priority or core affinity with a hard real-time guarantee.

Critical state, queues and required ISR code reside in appropriate internal memory. PSRAM holds application memory and a bounded rolling recorder; optional flash persistence is rate/size bounded and disarmed-only by default. RTC retained diagnostics are best effort, not guaranteed power-loss storage. Use standard upstream WDT, timer, UART, I2C, SPI, DMA and power APIs. ULP is optional diagnostic/wake support, not motor authority.

Use C for initial ESP-IDF tasks, driver and MicroPython binding integration; consider portable no_std Rust for protocol/math kernels when it improves reuse or robustness and the ABI/linker regression suite passes. Retain original ESP32 revision 1.0 compatibility. Core is USB-only; Connected adds networking and ESP-NOW without a separate runtime. Target latest compatible stable toolchain through the existing #61 qualification plan.

## Dual-core scheduling policy

Use one upstream ESP-IDF FreeRTOS SMP instance; do not boot separate OSes or implement a custom scheduler. The original ESP32 has two symmetric LX6 cores, shared flash/PSRAM/peripherals and core-local interrupts. Keep the upstream MicroPython VM and its Python threads on core 1 (`MP_TASK_COREID` in v1.29.0); Python threads also share its GIL. Native tasks must not access Python objects or take the VM lock in their timing-critical path.

The comparison profiles keep UART2 acquisition and the Link transport task on CPU 0 and MicroPython on CPU 1. The profiles change control, odometry and recorder placement.

| Profile | Control and odometry CPU | Recorder CPU eligibility |
| --- | --- | --- |
| S1, initial USB-only candidate | 0 | 0 |
| S2 | 1 | 0 |
| S3 | 1 | 0 or 1 |

Sweep S1–S3 in matched USB-only and Connected runs. Use S0 as a single-core reference for a specific comparison. Keep one production mapping if it meets both profiles' deadlines. Use timer and interrupt notifications, bounded bus transactions and lower-priority work budgets. Inspect the generated sdkconfig, task and interrupt affinity, and priorities for each build. Initialize and release peripheral interrupts from their pinned owner. ESP-IDF's lazy FPU context switch pins tasks that use hardware float. Pin the estimator explicitly and use float32 after accuracy validation.

Use one writer for each state domain; cross-core bounded queues/notifications and short synchronized copies for snapshots. Never rely on volatile alone or disabling interrupts on only one core for shared-state safety. Never hold a shared lock while waiting for UART/I2C, VM, radio, logging or storage. Keep IRQ work minimal; native tasks must remain independent of VM GC. No flash writes while armed by default; cache-disabled flash operations can suspend tasks on both cores and block PSRAM/flash accesses. Core affinity is not fault isolation; retain independent shield expiry and hardware watchdogs.

Before committing to placement, run matched builds and workloads: idle, sustained VM CPU loop/GC, normal sensor polling, absent chassis/timeout, Link streaming and recorder wrap, and (Connected) concurrent ESP-NOW/Wi-Fi traffic/reconnect. Record per-core and per-task runtime, acquisition age, control-period jitter p50/p95/p99/max, deadline misses, Link RTT, queue drops, heap/stack and safe stop behavior. Compare QEMU functional behavior and real board timing separately. A short single-core reference build is optional if useful, not another supported profile. Prefer the smallest design meeting the measured deadlines; no extra worker or change to MicroPython affinity unless profiling establishes need. Do not intentionally stall the physical CPU or flash a candidate unattended before recovery/safety qualification.

Sources: [IDF SMP](https://docs.espressif.com/projects/esp-idf/en/v5.5/esp32/api-reference/system/freertos_idf.html), [system task priorities](https://docs.espressif.com/projects/esp-idf/en/v5.5.2/esp32/api-guides/performance/speed.html), [interrupt affinity](https://docs.espressif.com/projects/esp-idf/en/v5.5.2/esp32/api-reference/system/intr_alloc.html), [MicroPython core selection](https://github.com/micropython/micropython/blob/v1.29.0/ports/esp32/mphalport.h), [MicroPython thread creation](https://github.com/micropython/micropython/blob/v1.29.0/ports/esp32/mpthreadport.c), [flash constraints](https://docs.espressif.com/projects/esp-idf/en/release-v5.5/esp32/api-reference/peripherals/spi_flash/index.html).

## Profiling-driven placement and budgets

Include low-overhead native counters in the shared health/telemetry schema: interval per-core idle/busy time (report denominator and account for sleep), task runtime and affinity, execution vs response time, periodic deadline misses, max and percentile jitter, fresh per-sensor rate/age, bus wait, queue high water/drop, stack and heap minima, GC and storage events. Measure profiler overhead on/off. Use FreeRTOS runtime stats/idle counters for periodic summaries, esp_timer_get_time for elapsed time, and per-core cycle counts only on pinned tasks with known frequency and bounded intervals/wrap handling. Formatted runtime reports and full SystemView traces are development-only; never format/stream traces in a control task. IDF 5.5 UART SystemView traces one selected core at a time and shares limited serial bandwidth; use JTAG only if the physical board exposes a usable debug path. Otherwise use bounded native counters/trace summaries via Link, no competing UART0 owner or flash logging.

Hold toolchain, clocks and power state, driver configuration, sensor inputs or recorded replay, radio workloads, rates and feature set fixed across the sweep. Run idle, Wi-Fi and ESP-NOW, estimator, display and audio where enabled, full concurrent workloads, GC, peripheral silence, congestion and reconnect. Repeat with burst and sustained workloads on physical hardware. Qualify stopping and control before comparing tail latency, fresh sample age and application headroom. Use QEMU timing to catch functional regressions. Select a qualified placement at startup or while disarmed. Keep critical tasks, driver interrupt owners and the estimator pinned, and adapt only bounded background telemetry, logging and optional DSP budgets during motion.

## Dynamic controller tuning

The current native motion authority checks the command lease, encoder freshness
and watchdog at a 10 ms period. The acquisition task sends the shield wheel RPM
setpoints at most every 20 ms and refreshes them after 75 ms. Each speed frame
requests a 150 ms shield duration. Shield-only expiry remains to be measured with
no subsequent stop frame. The UART owner retries a rejected stop write every
20 ms or later and gives the pending stop priority over speed frames. The shield
owns its internal velocity loop. The documented stock
mBot2 power command does not establish access to the shield's PID gains,
current feedback or an independent expiry in power mode.

The [controller candidate](https://github.com/bjoernellens1/OpenMBot/commit/ec67a5a09f42256e88365c270d90ba62051228ce)
provides a jerk-limited profile, per-wheel feedforward and bounded body speed
and yaw corrections. It also has slope compensation and pitch/roll limits.
It needs integration and physical identification before deployment. Tune the
outer loop around the speed-controlled shield. Log the requested and transmitted
setpoints with encoder, gyro and accelerometer timestamps. Start by measuring
wheel delay, deadband, braking and left/right asymmetry. Validate forward slip
against independent ground motion before closing a body-speed integrator.

Use encoder/IMU disagreement and attitude as fast control inputs, with age and
confidence checks. Sonar can limit forward speed near obstacles. Use ground
colour and audio as slower evidence about terrain and traction once validated.
Keep expiry, stop and disarmed recovery in the existing motion authority.

## One authoritative multisensor state estimate

Adaptive multimodal fusion is a core design and research objective. Keep a single authoritative local estimate for control, telemetry, recording and 3D visualization. First qualify the existing physical C5 baseline (#61); use #127 for the follow-up, not a parallel milestone. The current host Mapper (wheel increments with fixed gyro blend) and the frozen float64 planar EKF / float32 native kernel landed in #129 remain replay references and fallbacks. See [odometry qualification](ODOMETRY-QUALIFICATION.md); do not redo this evidence for unchanged code.

### Ground-constrained 3D ESKF target

Start with nominal position p in the local odom frame, unit quaternion q (body to odom), and 3-axis gyro bias b_g; the error state is [delta-p, delta-theta, delta-b_g] (9 dimensions, 324 bytes for a full FP32 covariance alone). Use a multiplicative rotation error, normalized quaternion injection and the corresponding covariance reset Jacobian. Derive forward velocity from timestamped wheel increments rather than adding velocity and accelerometer-bias states prematurely. Propagate orientation from fresh bias-corrected gyro; integrate encoder displacement along the 3D body-forward direction using interval/midpoint orientation, with calibrated wheel geometry, explicit frames and shared uncertainty. Include uncertainty from wheel input and orientation in translation; do not treat wheel-derived translation and yaw as independent if they share encoder noise. Use gravity direction from accelerometer only when motion/acceleration permits; use valid wheel yaw constraints and stationary zero-rate cues to refine bias. Do not separately fuse an AHRS quaternion derived from the same raw IMU as independent truth.

The model assumes rolling ground contact, small lateral displacement and a calibrated body/axle geometry. Ramp height changes follow orientation and wheel distance, not assumed flat z or double-integrated acceleration. Under lift, slip, impacts or missing wheels, stop applying unreliable contact constraints, predict only observable motion, inflate uncertainty and mark translation/velocity degraded or unknown. Without magnetometer or external heading reference yaw drifts; absolute position, airborne displacement and arbitrary vertical motion are not generally observable. A full 6DoF pose representation is not an unconstrained inertial navigation claim. Add extra states only after observability and held-out benefit justify them.

The connected firmware accepts two build-time calibration values for an individually measured unit. Set `OPENMBOT_ODOMETRY_TRACK_MM` to the effective encoder track in millimetres and `OPENMBOT_GYRO_YAW_SCALE` to the measured ratio of reference angle to bias-corrected gyro yaw. The defaults are 112 mm and 1.0. Use the same values for the control rate measurement and telemetry by building them into the image. Keep the nominal profile for other units and verify both directions after installing a calibrated image.

For bench measurements, `scripts/webcam_floor_pose.py` extracts planar heading from a fixed-camera video using OpenCV and SciPy. Provide `image_to_floor_m` and the reference `width_px` and `height_px` in the calibration JSON. Initialize a convex `--polygon` on the robot's rigid top in first-frame pixels. An optional `--reference-edge` sets the origin and positive x-axis from two ordered points on a flat paper edge. Supply two `--heading` points from the rear toward the front for heading in that frame. Otherwise the script reports rotation relative to the first image.

The tracker uses forward/backward keypoints and periodically renews its reference patch. The JSON lines include a valid flag, the tracked patch center, yaw and fit residuals. Record a stationary interval before and after each turn to check measurement noise. The patch can sit above the axle, so its plane-projected center is a position proxy. An annotated `--preview` video shows which features supported the estimate.

### Asynchronous inputs and adaptive health

Reuse the existing cached sample and recording contract: per-field acquisition/receipt timestamp and uncertainty, sequence, source/calibration ID, validity, raw/calibrated value and measurement noise. Update only on fresh samples; use monotonic 64-bit time, handle encoder rollover and resets, gaps/duplicates, delayed and out-of-order observations (bounded replay only if needed; otherwise reject explicitly). Start at measured sustainable rates (initial gyro 100 Hz, wheel 25–50 Hz and pose publication 50–100 Hz; explore up to 200 Hz IMU only if driver and deadlines permit). Process slower sensors and microphone feature windows at their own cadence. No blocking bus access, allocations or host work in the estimator loop.

Adapt both measurement covariance R and process covariance Q using bounded, smoothed scaling of calibrated nominal noise. Reuse innovation and innovation covariance for normalized innovation squared (NIS) checks; gate gross outliers against the predicted uncertainty before adaptation. Track residual trends and independent motion cues to distinguish transient outliers, poor measurements and model violations. Bound covariance scales, retain nonzero noise floors, hysteresis/recovery and finite PSD covariance; do not adapt until every observation is accepted. Keep sensor health (available, fresh, suspect, rejected, degraded, recovering), age, rejection reason/counters and applied noise scales observable. Cross-sensor disagreement does not by itself identify the faulty sensor. Preserve the existing encoder age and rejected-yaw behavior. Degrade gracefully to available measurements with uncertainty growth and recover without pose jumps; retain qualified baseline mode for comparison/fallback, not two simultaneous production estimators.

The standard mBot2 inventory is the initial scope; confirm actual native availability, axes, timing, raw access and limits rather than assuming all devices are qualified. No camera, ToF or LiDAR is required.

| Sensor | Direct use | Context and health |
| --- | --- | --- |
| Wheel encoders | Forward displacement, wheel yaw constraint | Age, rollover, asymmetry, gyro disagreement, slip/stall clues |
| 6-axis IMU | Gyro propagation, conditional gravity tilt and stationary bias correction | Acceleration, jerk/vibration, contact/impact and stationarity clues |
| Ultrasonic sonar | Beam-aware range against known or independently established mapped geometry, with association, incidence and echo checks | Missing/ambiguous echo, range validity; hazard and occupancy data independently of localization |
| Quad RGB ground sensor | Known surveyed lines/edges/markers with calibrated geometry and valid association | Per-channel reflectance/color, surface transitions, lighting, candidate terrain/slip context |
| Single-channel microphone | No direct geometric pose update by default | Low-cost RMS/band energy or short FFT for rolling/motor/impact/stall signatures if raw access and held-out utility are verified |

One sonar echo does not uniquely constrain pose; unknown/outlier returns are hazard/mapping observations, not pose fixes. A map from the same uncertain observations is not independent truth. Ordinary unmarked RGB colors are not optical flow or displacement measurements. Audio is not a bearing sensor; ambient noise and motor speed confound its cues. Do not persist raw audio by default. Optional external/map corrections carry frame, capture time, covariance and provenance; do not double count observations. Device owns continuous odom->base_link; one localization authority owns map->odom when available. External tracking for validation is not part of the deployed estimator.

### Canonical state and resource budget

Expose p, quaternion, observable twist, pose/twist uncertainty, timestamps, quality/mode and per-sensor health in the existing state contract. Use MAVLink 2 ODOMETRY, suitable standard IMU/range/wheel and health messages (see #132/#134); explicit conversion of frames and covariance from Core SI/FLU at the wire boundary. Preserve unknown components using defined message semantics; do not fabricate covariance or GPS. Current Link and legacy recordings remain migration references. Use the shared SDK and standard ROS Odometry/TF/diagnostics projection for the digital twin (#133), not another state hierarchy. Show stale/uncertain/degraded state and pose uncertainty.

The offline [ground-constrained ESKF reference](../openmbot/ground_eskf.py) and its [synthetic replay tests](../tests/test_ground_eskf.py) exercise the nine-state error model, quaternion propagation through inversion, wheel projection on ramps, held translation without ground contact, and gated gravity, rest-bias and independent position corrections. The reference uses host floating-point linear algebra to check the model before a native FP32 port. Its tuning and trajectory errors are synthetic, and the dashboard continues to use the deployed onboard estimator.

The reference supports a fixed-noise baseline and an adaptive mode. Wheel and gyro yaw disagreement reduces trusted wheel displacement, increases translation process noise and restores trust gradually when the samples agree. The gravity update uses acceleration magnitude and past accepted innovations to scale measurement noise within bounds. A rejected innovation cannot raise its own gate. With missing gyro data, quaternion and translation hold while uncertainty increases. The model still needs independent observations to estimate travel during severe or equal-wheel slip.

Use fixed-size static FP32 storage, sparse analytical transitions, scalar/sequential updates only for independent or whitened measurements, stable covariance correction (Joseph form or validated equivalent), and reuse innovations/intermediates. Target under 5% of one original ESP32 LX6 core and 16 KiB working memory for estimator/reliability, with the complete analytical acquisition/fusion/context processing targeting under 10% core where practical. These are engineering budgets, not measured performance or mandatory rates; include scratch, stack and feature extraction, report clock/rates and tail latency, and preserve control deadlines. No generic matrix framework, runtime ML or new mandatory dependencies; only profile and optimize actual bottlenecks.

### Motion-capture validation and research

Extend the existing deterministic replay and C5 benchmark rather than starting a new pipeline. Use synchronized independent motion capture in the lab (calibrated rigid-body/IMU transforms, clock offsets/uncertainty, fixed initial frame and no hidden scale fit). Record raw accessible samples and derived features, timestamps, calibration, truth, estimate, covariance and decisions once for all comparisons. Calibrate wheel radius/track/scales, encoder signs, IMU axes/bias/scale/temperature, sonar beam/offset and RGB geometry/reflectance. Separate tuning from held-out runs, floor types, robot speeds and environments; exercise straight motion, turns/loops, ramps, stationary bias, changes in traction and vibration, supervised disturbance/lift, missing samples, ambiguous echoes/markers and ambient acoustic/lighting changes.

Compare wheel only, existing wheel/gyro blend and planar EKF, tilt plus quaternion 3D wheel odometry (Mahony or VQF reference offline if useful), fixed-noise 3D ESKF, adaptive 3D ESKF, then ablate sonar/RGB geometric corrections and RGB/audio/IMU context. Score 3D position ATE/RPE, orientation geodesic error and yaw/vertical/loop drift, NIS/NEES where observable with correct error coordinates, covariance consistency, rejection/availability and recovery; report computation (mean and tail, deadline misses, peak RAM, image impact), sample age/rate and energy where measurable. Reuse held-out inputs and matched rates/budgets. Freeze meaningful tolerances before evaluation; promote a change only for measured robustness/accuracy gain without unacceptable nominal or timing regression. Keep planar reference evidence distinct from new physical 3D results.

Optional learned uncertainty is a research extension, not a Core dependency. Compare bounded analytical covariance adaptation against a small learned model predicting noise scales or slip/context reliability from accessible multimodal features, trained offline on motion-capture residuals with held-out surface/session splits. Do not learn absolute pose or use truth at runtime. Start with simple statistical models; only deploy a tiny fixed-size model if it beats the analytical baseline at matched compute/accuracy. Keep clamps, observability checks, health and deterministic analytical fallback independent of the model.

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

The runtime pull requests contain separate software and emulator evidence for each stage. The [host mapper](../openmbot/mapping.py) remains the reference for local odometry and occupancy updates.

| Scope | Candidate evidence | Supervised acceptance still open |
| --- | --- | --- |
| P1–P2 | Runtime health and counter width, explicit sleep accounting and S1–S3 placement comparisons. [Profiling](https://github.com/bjoernellens1/OpenMBot/pull/85) · [Counter width](https://github.com/bjoernellens1/OpenMBot/pull/118) · [Sleep](https://github.com/bjoernellens1/OpenMBot/pull/95) · [Connected load](https://github.com/bjoernellens1/OpenMBot/pull/86) | Board timing, profiling overhead, stopping and placement selection |
| C1–C3 | Native sensor cache and Link with busy Python, receiver fault isolation and maintenance recovery. Matched ESP-IDF 5.5.4 and 5.5.6 read-only candidates. [Matched builds](https://github.com/bjoernellens1/OpenMBot/pull/100) · [IMU cache](https://github.com/bjoernellens1/OpenMBot/pull/87) · [Maintenance](https://github.com/bjoernellens1/OpenMBot/pull/111) | Physical USB, sensor bus and calibration |
| C4–C5 | Emulated command ownership and leases, watchdog tests and hosted accuracy replay with an opt-in live wheel estimator. [Motion witness](https://github.com/bjoernellens1/OpenMBot/pull/69) · [Float32 accuracy](https://github.com/bjoernellens1/OpenMBot/pull/75) · [Live odometry](https://github.com/bjoernellens1/OpenMBot/pull/81) | Shield expiry, stopping and synchronized held-out physical trajectories |
| C6 | Recorder wrap under Link traffic, slow export and disarmed FAT snapshot recovery. [Recorder wrap](https://github.com/bjoernellens1/OpenMBot/pull/104) · [Slow export](https://github.com/bjoernellens1/OpenMBot/pull/107) · [FAT snapshot](https://github.com/bjoernellens1/OpenMBot/pull/108) · [FAT exhaustion](https://github.com/bjoernellens1/OpenMBot/pull/119) | Board timing under recording and physical storage interruption |
| C7 | Offline peer delivery and clock bounds, plus emulated Connected session renewal, TLS recovery and backpressure. [Peer age](https://github.com/bjoernellens1/OpenMBot/pull/113) · [Peer reconnect](https://github.com/bjoernellens1/OpenMBot/pull/120) · [TLS recovery](https://github.com/bjoernellens1/OpenMBot/pull/101) · [TLS backpressure](https://github.com/bjoernellens1/OpenMBot/pull/112) | Two-device ESP-NOW delivery, clock drift and radio coexistence |
| C8 and recovery | Offline ULP build, emulated board I/O, timer wake and A/B recovery. [Board services](https://github.com/bjoernellens1/OpenMBot/pull/84) · [Wake disarm](https://github.com/bjoernellens1/OpenMBot/pull/102) · [Interrupted confirmation](https://github.com/bjoernellens1/OpenMBot/pull/114) | USB and ULP wake, standby power, dedicated installation and independent backup recovery |
