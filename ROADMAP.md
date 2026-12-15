# Roadmap — deliver working OpenMBot

**One active goal, one execution queue.** Use [CONTRIBUTING.md](CONTRIBUTING.md) for risk-based validation and [AGENTS.md](AGENTS.md) for execution. The roadmap states outcomes; architecture documents specify contracts; PRs and issues hold evidence. Historical experiments and detailed previous acceptance plans remain available in the [December 14 roadmap snapshot](https://github.com/bjoernellens1/OpenMBot/blob/9f7808c06765dcb91fe6d6b60a3bae862b3f7293/ROADMAP.md) and linked evidence. They are not a checklist to rerun on every change.

## Current milestone

G0–G3 software foundations are delivered; G4 is the v0.1 software preview. The release candidate is on main at `9f7808c` (PR #63). Native acquisition and Link slices C1–C3 have landed; further Core functionality is in open PRs. Physical qualification is outstanding.

| Gate | Outcome | State |
| --- | --- | --- |
| G0 | Repository, provenance and simulator foundation | Complete (#1, #2) |
| G1 | Stock F3 SDK software | Complete (#3, #4) |
| G2 | Mapping and ROS 2 simulation | Complete (#5, #6) |
| G3 | Native Core feasibility and emulated motion | Complete for software (#7, #8) |
| G4 | Publish labeled software preview | Complete. [`v0.1.0rc1`](https://github.com/bjoernellens1/OpenMBot/releases/tag/v0.1.0rc1) (#10) |
| v0.2 | Working physical OpenMBot | Next (#61) |

The GitHub software prerelease includes the SDK wheel, source distribution and capability matrix from the tested #63 revision. Issue #10 records clean installation, the simulator example and the 97-observation replay. Issue #47 remains open for independent feedback.

## Fixed scope

One robot (mBot2), one SDK/managed runtime, shared simulation and firmware contracts. Use the actual CyberPi as the primary v0.2 demonstration target. Keep the existing stock USB reader and QEMU/ROS/map features working. Avoid new scope until the first physical sense, drive, stop and exploration demonstration.

## Integration first

Freeze new features while draining the stacked PRs. Use fresh branches from current main and review each net diff. Map each source PR to the changes carried forward or to a tracked issue for deferred work. Close superseded PRs after the replacement lands or the deferral is tracked. Preserve attribution and validate each increment in order.

| Increment | Acceptance |
| --- | --- |
| Native acquisition, Link, maintenance and LittleFS A/B (#94, #100, #122) | One primary build and one combined acquisition, Link and maintenance demonstration. Reuse A/B evidence for equivalent code. |
| Managed motion and local safety (#69 and later fixes) | One authority for SDK and on-device commands. Demonstrate expiry, host-stall and disconnect stop, stale-command rejection and disarmed reconnect on raised wheels. Measure stopping before floor trials. |
| Native odometry, telemetry and RAM recording | Carry over wheel-age, rollover and rejected-sample fixes. Demonstrate fresh odometry and telemetry alongside sensing, bounded drive and stop, then export and replay the recorded run. |
| Connected and board services | Defer Wi-Fi, ESP-NOW, optional mBlock and board services to v0.3 or later. Each earns its own demonstration after physical USB Core. |

Afterward keep at most two substantive implementation PRs/workstreams: the current delivery goal and one bounded independent task. Avoid long stacks or test-only PRs for every added case. A passing acceptance criterion ends the task.

## v0.2 — physical OpenMBot

| Step | Goal and completion |
| --- | --- |
| H0 | Recovery gate passed. Finish the controlled stock sonar and L2 grayscale session and record any limitations in #61. |
| H1 | Read-only Core installed. Normal Link startup, battery, both encoders, USB reconnect and maintenance file persistence passed on the bench. Valid native sonar with a target present remains open in #61. |
| H2 | Qualify managed motion, independent expiry and supervised stop; enable only demonstrated capabilities. |
| H3 | Run shared local odometry, Python example, exploration and ROS 2 on physical hardware. |
| H4 | Document install, supported capabilities, measured limits and recovery; publish a physical release only after its acceptance. |

Timebox investigation of blockers. If a nonessential feature fails, isolate or defer it and continue the vertical slice. No speculative scheduler, full Rust rewrite, advanced localization or wireless prerequisite for the first USB robot.

## USB communication and native protocol

Keep stock F3 for unmodified robots and OpenMBot Link for native operation. Use scheduled acquisition and cached snapshots, explicit validity, bounded requests and native operation independent of MicroPython. See [stock contract](docs/STOCK-F3-CONTRACT.md), [Link protocol](docs/USB-LINK-SPIKE.md) and [Core](docs/CORE.md).

### Order of work

1. On stock, repeat sonar at a measured 50 cm with nearer objects cleared, check for the out-of-range response beyond 3 m, and compare L2 grayscale on light and dark cards at the same gap under diffuse light. Preserve the earlier 20 cm result, color contrast, encoder direction checks and supervised pulse. A completed check with a recorded limitation closes that part of the stock session.
2. Install and demonstrate read-only native Core on the approved bench. Record unsupported readings in #61.
3. Qualify managed physical motion, then demonstrate odometry, telemetry and bounded RAM recording.

### OpenMBot Link proposal

COBS/CRC, session identity, correlation and bounded frames. Retain upstream mpremote/REPL maintenance. The existing 10,000-exchange and 20-reconnect witnesses are useful integration/regression evidence, not required for every edit. Re-run them for relevant transport changes and the release candidate.

## Native firmware size

Use MicroPython 1.29.0 / ESP-IDF 5.5.6 as the primary candidate, qualified in QEMU in [#100](https://github.com/bjoernellens1/OpenMBot/pull/100); exact board qualification remains pending. Keep 5.5.4 and 1.28.0/5.4.2 as recorded fallbacks. Do not build every combination by default. Keep original ESP32 revision 1.0, SPIRAM workarounds, the small dependency set and at least 32 KiB application reserve. Target Core <=1.25 MiB and Connected <=1.50 MiB, adjusted only with evidence.

### Controlled builds

Historical size comparison and build evidence: [Native feasibility](docs/NATIVE-FEASIBILITY.md#controlled-firmware-size-builds). Compare identical feature sets when changing a dependency or optimizing a measured bottleneck. Core is USB-only; Connected adds Wi-Fi/ESP-NOW without duplicating the runtime. No ongoing size campaign unless a limit is approached.

## Dedicated OpenMBot installation

Install the upstream ESP-IDF 5.5.6 second-stage bootloader in place of Makeblock's at the first dedicated installation. Keep the ESP32 ROM serial recovery path and retain the deployed bootloader privately. Ordinary updates write only the inactive application slot. Change the bootloader only for a specific compatibility need or upstream fix. [Boot and recovery contract](docs/ARCHITECTURE.md#dedicated-boot-and-recovery)

### Recovery gate

The verified factory and pre-install dual-boot 8 MiB archives satisfy this gate. The supervised factory restore passed full readback, normal boot, mBlock detection and a non-actuating program on the approved robot. Retain both private archives and refresh the evidence if device identity, image integrity or recovery assumptions change. Before the first dedicated installation, confirm the device and chassis power off, verify the selected image, and check written flash before boot. If verification or normal boot fails, recover the last known working image from the retained archive. Use A/B app-slot updates for subsequent ordinary releases. [Bench evidence](https://github.com/bjoernellens1/OpenMBot/issues/61)

### Dedicated 8 MiB layout

```csv
# Name, Type, SubType, Offset, Size
nvs,      data, nvs,   0x9000, 0x4000
otadata,  data, ota,   0xd000, 0x2000
phy_init, data, phy,   0xf000, 0x1000
ota_0,    app,  ota_0, 0x10000, 0x300000
ota_1,    app,  ota_1, 0x310000, 0x300000
vfs,      data, littlefs, 0x610000, 0x1F0000
```

Use two 3 MiB app slots and 1,984 KiB of shared LittleFS v2, provisioned from erased flash on first boot. The focused QEMU run passed staged updates, interrupted writes, rollback, confirmation and shared-file persistence. FAT12 remains the fallback with explicit provisioning. Keep high-rate logging in RAM and persist bounded snapshots while disarmed. [LittleFS evidence](https://github.com/bjoernellens1/OpenMBot/pull/122)

### Optional Makeblock compatibility

After physical Core works, add explicitly enabled F3/mBlock connection and thin `cyberpi`, `mbot2`, `mbuild` APIs through the shared runtime. Qualify Live Mode and upload separately. Vendor firmware updates require stock restore. Broader compatibility is not a v0.2 blocker.

## Virtual mBot2

Keep one deterministic world model and SDK. Fast simulation for daily tests, QEMU for actual firmware/UART2 and recovery, real hardware for physical behavior and timing. QEMU UART2 works; the ESP Emulator UART2 gap remains. Reuse the current witnesses. Defer advanced 3D, browser MCU emulation and rich accessories until needed.

## OpenMBot Core qualification

[Core architecture](docs/CORE.md) defines the native runtime and detailed data/measurement contracts. Track the physical milestone in #61. Integrate ready work rather than create additional witnesses for its own sake.

| Group | Useful increment |
| --- | --- |
| C1–C3 | Native execution, scheduled acquisition, normalized snapshots, Link and maintenance |
| C4 | Managed motion and local safety |
| C5 | Calibrated wheel/gyro estimator; promote additional sensors only when useful |
| C6 | Bounded RAM recorder, telemetry and export |
| C7 | Optional Connected Wi-Fi/ESP-NOW |
| C8 | Onboard display, inputs, audio and power features |
| P/F/O | Profiling and estimator/numerical investigations support these increments, not separate release gates |

Use the latest qualified primary stack, one production affinity mapping once measured, existing host/emulator tests and one physical end-to-end pass per affected increment. Keep critical state native and motion authority independent. Defer optional features behind capability flags. No new speculative test branches before the existing stack is integrated.

## Adaptive multimodal fusion (C5 follow-up)

Adaptive fusion is a core architectural and research target, not an additional active release gate. Complete the existing physical sense/drive/stop/odometry and RAM-replay baseline in #61 first; reuse the C5 planar estimator and frozen recordings landed in #129. #127 is the existing follow-up queue for this work, with #126 retaining board-service qualification. No separate estimator project or sensor purchase prerequisite.

| Order | Useful outcome |
| --- | --- |
| C5 foundation | Preserve qualified planar fallback; timestamp, calibrate and record the actual wheel encoders, 6-axis IMU, ultrasonic sonar, Quad RGB and microphone features as capabilities become available. Verify access, sample rate, age and availability on the original ESP32. |
| C5 3D | One ground-constrained quaternion ESKF; fixed-size FP32 kernel with 9-dimensional initial error state, full local 6DoF pose and covariance, compared to existing planar odometry and a tilt-plus-3D-wheel reference. Demonstrate ramp/turn/stop replay and shared 3D pose visualization. |
| C5 adaptive | Innovation gating, bounded adaptive process/measurement covariance, stationary/bias and slip cues, asynchronous updates and explicit health/degraded modes. Demonstrate robustness to surface changes and dropouts on held-out motion-capture recordings. |
| C5 multimodal | Add informative sonar/RGB geometric corrections and microphone/RGB/IMU contextual reliability cues individually when held-out evidence warrants; no camera/ToF/LiDAR required. |
| Research | Optional learned uncertainty from synchronized ground-truth recordings; compare against analytical adaptation at matched inputs and processing budget. No ML dependency in Core. |

Use [Core's estimator contract](docs/CORE.md#one-authoritative-multisensor-state-estimate) as the sole detailed design, and the [C5 replay evidence](docs/ODOMETRY-QUALIFICATION.md) as the benchmark baseline. Follow MAVLink 2 migration (#132, #134) and the shared digital twin (#133) using one native state, not new wire formats, renderers or estimators. Keep mode changes and confidence visible; a 6DoF output does not imply observable unconstrained 3D position. Promote the adaptive estimator only after the physical baseline and held-out comparisons; retain the simpler fallback where useful.

## Release gate

- Required Host tests pass; relevant clean-install/demo and affected integration evidence.
- Version/tag, concise changelog, capability matrix and limitations; no known critical safety or data-loss defects in advertised capabilities.
- Publish only provenance-cleared artifacts. An independent contributor report is welcome but not a prerequisite for a labeled software preview.
- Physical releases require the applicable supervised recovery, motion and repeatability evidence below.

### Deferred hardware qualification

Before enabling physical managed motion, demonstrate independent shield expiry, safe stopping (including host stall/disconnect), stale command rejection and disarmed restart/reconnect on the actual robot, initially supervised with wheels safely constrained and a physical stop/power-off path. Measure stopping latency/distance before controlled floor runs. Record actual firmware, hardware, calibration and outcomes. Three end-to-end trials per advertised physical backend remain a release-level repeatability check, not a requirement per PR. Requalify relevant behavior if actuator authority, timing or hardware changes. Physical installation remains gated by the one-time verified recovery above.

## Measure before optimizing

Measure only a demonstrated bottleneck or a requirement: fresh sample age/rate, command and control timing, heap/stack, bus occupancy, flash size or trajectory error. Compare matched workloads and preserve accuracy. Production profiler lightweight, expensive traces optional.

## Not in this release

Full Blockly/browser IDE, micro-ROS, advanced SLAM, learned policies, MuJoCo digital twin, fleet management, broad accessory support and other robot families. Connected, additional board services and experiments progress after the physical Core milestone unless they remove a current blocker.

### Deferred educational companion: OpenMBot Arena

[OpenMBot Arena](docs/ARENA.md) remains a separate future educational project for shared simulation/physical challenges. Do not create a second runtime or active workstream.
