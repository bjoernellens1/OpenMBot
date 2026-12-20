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
| Wi-Fi Link and MAVLink (standard build) | Demonstrate the connected hardware image with physical motion, MAVLink telemetry and teleop, and [Link TCP](docs/LINK-TCP.md). Retain the USB-only build as the fallback. |
| Board services | Qualify services such as ESP-NOW, audio and optional mBlock in their own demonstrations. |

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

Keep stock F3 for unmodified robots. MAVLink 2 is the primary protocol for the Wi-Fi dashboard. OpenMBot Link remains available for maintenance, recovery and migration. Use scheduled acquisition and cached snapshots, explicit validity, bounded requests and native operation independent of MicroPython. See [stock contract](docs/STOCK-F3-CONTRACT.md), [Link protocol](docs/USB-LINK-SPIKE.md) and [Core](docs/CORE.md).

### Order of work

1. On stock, repeat sonar at a measured 50 cm with nearer objects cleared, check for the out-of-range response beyond 3 m, and compare L2 grayscale on light and dark cards at the same gap under diffuse light. Preserve the earlier 20 cm result, color contrast, encoder direction checks and supervised pulse. A completed check with a recorded limitation closes that part of the stock session.
2. Install and demonstrate read-only native Core on the approved bench. Record unsupported readings in #61.
3. Qualify managed physical motion, then demonstrate odometry, telemetry and bounded RAM recording.

### MAVLink 2 — selected primary protocol

Use MAVLink 2 for native robot messaging, telemetry and management. Keep the existing OpenMBot Link v1 and mpremote/REPL path as the working migration baseline and recovery path until replacement parity. Do not interrupt the current physical motion/odometry work (#61) or requalify unchanged drivers, bootloader or filesystem merely to change messaging.

- First communication increment after the current physical bring-up: generated upstream MAVLink 2 C library, minimal common-dialect messages, bounded native RX/TX, asynchronous read-only USB telemetry, and a `pymavlink`-backed host SDK adapter. Demonstrate heartbeat, battery, range and local odometry where available; compare the relevant Link baseline at the same baud/rates. Use existing acquisition and state services.
- Then replace normal Link command and management paths with the same native authority and explicit maintenance handover. Add only needed standard command/acknowledgement, parameter, time-sync and file-transfer services. Keep finite command leases, safe reconnect and local stop independent of messaging; an acknowledgement is not proof of motion. Existing Link remains a maintenance/fallback mode until equivalent SDK, file transfer and recovery work; retire its normal production protocol after parity rather than maintain two evolving stacks. Preserve legacy software fixtures and recovery tooling.
- Connected adds the same MAVLink messages over Wi-Fi and, where complete frames fit, ESP-NOW. Use one bounded transport service per active link and explicit peer/session ownership; no competing UART0 parsers. MAVLink signing/authentication and transport encryption are distinct; authorize remote control/configuration/update requests, reject stale/replayed commands, and keep recovery local. ESP-NOW broadcast is not an authenticated control channel.
- Later, optional micro-ROS or direct Micro XRCE-DDS may expose ROS 2 topics from the same native state over a separate transport. No mandatory ROS agent, second estimator or parallel command authority. The host ROS bridge remains sufficient for the first physical release.

See [communication architecture](docs/ARCHITECTURE.md#mavlink-2-communication-target). The prior [Link protocol and witnesses](docs/USB-LINK-SPIKE.md) remain historical evidence. One focused build/demo and affected regression tests per increment; no new multi-protocol research matrix.

### Visualization: browser dashboard first, ROS digital twin for research (decided 2026-12-14)

Per [PR #133](https://github.com/bjoernellens1/OpenMBot/pull/133): reuse existing viewers instead of a custom frontend. Ordinary users get a browser dashboard (Lichtblick, open fork of Foxglove Studio) fed by a small Python adapter (Foxglove SDK WebSocket, standard schemas, MCAP recording) with no ROS install; researchers use the ROS 2 twin (`ros/`, URDF, RViz/Foxglove, Gazebo optional). One URDF, one coordinate convention, standard message types (JointState, Odometry, Imu, Range, BatteryState, OccupancyGrid, Path, DiagnosticArray). We build only the robot description, one SDK-to-standard-message adapter, one saved layout and the integration with simulator, robot and recordings.

### Communication protocol: MAVLink 2 (decided 2026-12-14, supersedes "Link stays primary")

MAVLink 2 becomes the primary protocol ([PR #132](https://github.com/bjoernellens1/OpenMBot/pull/132)): upstream generated C library on the robot, `pymavlink` on the host, common dialect plus a small OpenMBot dialect only where needed, async telemetry, parameter protocol, MAVLink FTP, TIMESYNC, MAVLink over ESP-NOW; A/B updates and ROM recovery unchanged; ROS 2 through the host bridge, optional micro-ROS later. Stages: M1 heartbeat + read-only telemetry, M2 sensors/odometry/diagnostics, M3 managed motion + acks, M4 parameters/FTP/maintenance, M5 Wi-Fi/ESP-NOW, M6 optional micro-ROS. OpenMBot Link stays operational until MAVLink reaches parity, then retires as the production protocol. One native state, one acquisition pipeline and one motor authority; protocols and transports are adapters. Because USB UART0 carries Link until parity, M1 runs first over Wi-Fi UDP (14550) next to Link TCP, then moves to USB when Link hands over.

**Stage status (2026-12-15):** M1 and M2 telemetry run over Wi-Fi UDP. M3 (signed managed motion with acks, `MavlinkRobot`, `connect_robot` factory; [docs/MAVLINK.md](docs/MAVLINK.md#stage-m3-managed-motion-acknowledgements-and-signing)) is implemented and passes the host tests with the real command logic; hardware qualification (supervised raised-wheel run) is pending. The host apps (terminal teleop, dashboard, ROS twin bridge) now default to MAVLink (`--protocol link` is the explicit fallback); the web teleop switches separately. QEMU scripts and USB recovery/maintenance tools stay on the Link, which remains the fallback and USB maintenance path until M4.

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

Keep one deterministic world model and SDK. Fast simulation for daily tests, QEMU for actual firmware/UART2 and recovery, real hardware for physical behavior and timing. QEMU UART2 works; the ESP Emulator UART2 gap remains. Reuse the current witnesses. Defer advanced 3D, browser MCU emulation and rich accessories until needed. After physical Core, add one optional host-side [digital twin dashboard](docs/ARCHITECTURE.md#digital-twin-live-emulated-simulated-and-replayed) using an existing browser viewer, standard ROS message schemas and one URDF. A small optional no-ROS adapter and the existing ROS driver share data conversion, model and layout; comprehensive Gazebo simulation is a research extension. No custom renderer, duplicate frontend, new active milestone or research dependencies for ordinary users.

### Deferred simulation research — OpenMBot Ball Balance

[Ball Balance feasibility (#151)](https://github.com/bjoernellens1/OpenMBot/issues/151)
asks whether the stock mBot2 can balance and steer on a freely rolling sphere
using its two drive wheels, encoders, passive front caster and onboard IMU.
The sphere is the only added object. Reuse the Gazebo bench, shared geometry,
[502.123 g mass reconstruction](docs/ROBOT-MODEL.md#stock-mass-and-inertia-estimates),
motor dynamics and MuJoCo locomotion code from
[#144](https://github.com/bjoernellens1/OpenMBot/pull/144). This is a
simulation-only experiment outside the physical Core milestone.

Use the [existing MuJoCo experiments](sim/mujoco/README.md#inflatable-sphere)
as the baseline. B0–B3 cover free contact and motor pulses, equilibrium,
sensing and controllability, then classical balance, steering and stopping.
Keep the 600 mm profile, static launch, moving release and continuous course
as regression cases. Current contact softness is a proxy for inflation.
Reuse the stock motor limits, sampled estimator, seeded replay, scoring and
parallel workers. Keep reverse travel separate from sonar-forward tracking.

**B4 — Robust recovery and steering.** Work in this order under #151.

1. **Ball physics.** Extend the existing load and drop tests with rolling
   decay, resting orientation and off-centre loading across inflation states.
   Fit pressure-dependent indentation, rebound and hysteresis to available
   measurements. Mark unmeasured ranges as hypotheses. Add body-fixed ribs,
   seams, asphericity and valve imbalance separately. Compare against smooth
   and symmetric controls. Check timestep sensitivity and energy balance.
   Use a pressurized shell reference on selected cases only if the fast model
   misses coupled deformation or changes controller rankings.
2. **Placement and release.** Let the free ball settle under gravity, lower
   the robot, then unload the simulated hand. Vary offset, heading, release
   duration, residual motion and controller delay. Log support work and verify
   zero assistance after release. Pair motors-off, open-loop replay and
   feedback from the same state. Score capture, drift and failure direction.
3. **Domain randomization.** Sample coherent ball instances linking pressure,
   shape, inertia, compliance and contact losses. Vary floor slope and grip,
   caster drag, motor asymmetry, latency, IMU drift and encoder errors.
   Hold out whole ball instances and release and disturbance sequences.
   Compare on matched seeds and motor limits, including pushes during turns.
4. **MAP-Elites.** Seed a small archive with existing launch and recovery
   controllers. Bin by accumulated yaw and wheel reversals. Select within
   each bin by capture, sustained support, signed progress, heading, speed
   tracking and quiet stops. Allow transient lean and rocking. Compare with
   existing search at equal rollout budgets. Report coverage and worst-case
   failures. Replay finalists with finer steps and varied contact settings.

**B5 — Distill to autonomous original ESP32 execution after repeatable recovery and course results.** Freeze reproducible teachers and per-task tolerances. Compare compact MLP/recurrent students, symbolic regression into bounded feedback laws, and classical or specialist controllers. Retrain sensor-group and joint ablations, shorten observation history and test reduced sampling rates; use only timestamped onboard signals and commands at deployment (no truth pose, contact loads or external computation). Separately simplify training physics while retaining detailed evaluation. Use closed-loop student rollouts and recovery-state data, not imitation error alone.

Target the original CyberPi ESP32 LX6 with fixed-size native C FP32 inference, existing acquisition/estimator and managed motor authority; no mandatory ML runtime, Wi-Fi or additional sensors. Preserve the 50 Hz motor interface and 23% duty cap for matched tests; explore higher internal rates only if measured useful. Provisional policy budgets: p99 inference under 1 ms, under 16 KiB parameter storage, under 8 KiB working RAM, under 5% of one core at 50 Hz. Measure actual board cycles, p99/max latency, stack/heap, flash delta and missed deadlines under representative concurrent services using disarmed replay with chassis power off and motor outputs mocked. Quantize only if profiling warrants it.

Compare teacher/student on matched detailed-physics held-out ball instances, placement, disturbances, tracking and quiet stops. Require recovery success loss at most 5 percentage points, no new critical failure modes or control deadline regressions, and predeclared tracking/drift tolerances; report uncertainty and worst-group outcomes. Reserve untouched final cases. Keep the smallest qualified policy; restore inputs or retain specialists when needed. Autonomous execution is a target, not a physical balance claim. No physical actuation or deployment authorization; any future powered trial requires separate approval and existing safety qualification.

## OpenMBot Core qualification

[Core architecture](docs/CORE.md) defines the native runtime and detailed data/measurement contracts. Track the physical milestone in #61. Integrate ready work rather than create additional witnesses for its own sake.

| Group | Useful increment |
| --- | --- |
| C1–C3 | Native execution, scheduled acquisition, normalized snapshots, Link and maintenance |
| C4 | Managed motion and local safety |
| C5 | Calibrated wheel/gyro baseline and staged [adaptive ground-constrained 3D estimation](docs/ARCHITECTURE.md#adaptive-ground-constrained-3d-estimation) |
| C6 | Bounded RAM recorder, telemetry and export |
| C7 | MAVLink 2 migration on the standard Wi-Fi build, with Link fallback and optional ESP-NOW |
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

## Uncertainty-aware sparse mapping and teleop visualization (follow-up)

Extend the existing sparse-sensing SLAM and 3D teleop mapping work in #134 and the C5 follow-up queue #127, after their relevant slices land; no new milestone, map stack or viewer. Reuse the current sparse occupancy/TSDF blocks, hit evidence, snapshot/diff stream and instanced teleop wall renderer. See the [map visualization contract](docs/ARCHITECTURE.md#uncertainty-aware-map-visualization).

1. **Viewer-first:** represent uncertain occupied hypotheses as tall, coarse, translucent volumes; increasingly well-constrained occupied evidence becomes shorter, narrower/more defined and more opaque/solid. Keep unknown, free, provisional and confirmed distinct. Provide a legend and separate colour modes for uncertainty and accepted independent hit count; retain distance colouring as an option. No artificial Z allocation or firmware compute.
2. **Evidence-driven visual resolution:** aggregate neighbouring uncertain cells in the existing block projection, split back to native cell resolution where independent viewpoints, pose quality and consistent evidence support detail. Use bounded dirty-block updates and the existing instance pool. Do not invent sub-cell precision or change safety/planner occupancy.
3. **Optional storage refinement:** only if matched profiling shows benefit, evaluate bounded multiresolution tiles within the existing sparse map (coarse unknown/free and uncertain areas; finer supported boundaries). Preserve uncertainty and conservative occupancy through split/merge, deterministic replay, wire compatibility and map quality; no octree/second map or mandatory embedded port. Reuse the existing mapping quality tests and real/sim recordings.

First acceptance is one live/replay demo in the existing teleop viewer with unchanged localization/occupancy outputs, clear visual semantics and measured incremental bytes, update cost and render frame time. No new sensor, dependency, transport or hardware qualification gate for presentation-only changes.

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

[#145 OpenMBot Studio](https://github.com/bjoernellens1/OpenMBot/issues/145), mandatory micro-ROS (optional adapter is MAVLink stage M6), advanced SLAM, learned policies, MuJoCo digital twin, fleet management, broad accessory support and other robot families. Connected, additional board services and experiments progress after the physical Core milestone unless they remove a current blocker.

### OpenMBot Studio — web programming (planned follow-up)

Deliver a self-contained, original, offline-first web IDE after the relevant physical Core and Connected integration. Extend [ViperIDE](https://github.com/vshymanskyy/ViperIDE) (MIT) with upstream Google Blockly; keep a narrow, upstreamable adaptation in OpenMBot. Reuse its CodeMirror, xterm.js, diagnostics, project/file workflow, mpy-cross-wasm and offline/PWA features. Reuse the web teleop/PWA connection, telemetry, map and model from #134 as they land, plus the same SDK/Core, native authority, LittleFS and simulator. Use one device session; keep optional research visualization intact. No separate IDE repository, renderer, mandatory host installation, cloud compiler or new active release gate.

- **Visual and text:** integrate upstream Blockly as a new mode in ViperIDE (not currently built in); direct independent Python and C/C++ generators, editable text projects, generated previews and explicit conversion to text. Reuse the editor and REPL; no Python-to-C transpiler, reverse conversion requirement, Blockly fork, or GPL IDE code import. Disable unnecessary analytics and cloud services.
- **Runtime:** retain MicroPython for applications and maintenance/REPL; measure its actual memory and timing overhead and keep native acquisition, estimation and control independent. Use thin bindings to the canonical robot API. Native/Viper optimization and existing ViperIDE mpy-cross-wasm are optional; qualify deployed firmware compatibility.
- **Native build target:** use [Espressif LLVM/Clang + LLD](https://github.com/espressif/llvm-project) `esp-22.1.4_20260825` as the primary WASM compiler/linker candidate, [Mokxi](https://mokxi.com/docs/compile) and [PCBKit](https://pcbkit.io/blog/esp32-compiler-in-a-browser-tab) as browser-build references, and [Espressif ELF Loader 2.1.0](https://components.espressif.com/components/espressif/elf_loader/versions/2.1.0/readme) as the primary standalone native loader candidate. Prefer redistributable upstream assets or a minimal reproducible recipe, lazy cached compiler and versioned small SDK; no full firmware compilation, remote compiler, bespoke loader or compiler fork. Original LX6 browser compilation has third-party simulation evidence; compatible dynamic modules and executable-memory budget on CyberPi are unverified. Keep native `.mpy` an optional later extension, not a second application backend. Browser connectivity on desktop and mobile must be demonstrated; Wi-Fi first, USB optional.
- **Program lifecycle:** upload, list, rename, delete, run and stop persistent programs using the existing management path; select and play them locally with CyberPi controls even without the IDE. Reuse the native command authority and qualified stop/expiry, maintenance ownership, LittleFS persistence and existing recovery.

| Order | Useful outcome |
| --- | --- |
| S1 | Timebox ViperIDE integration (existing management/session, editor, REPL and file manager); add upstream Blockly → MicroPython; real non-actuating run/stop and physical VM overhead check. |
| S2 | Persistent programs, CyberPi selector and offline execution; reuse existing board/storage/recovery work. |
| S3 | Official loader example, then browser Espressif LLVM → loader-compatible native ELF on physical CyberPi; record offline repeat, memory/timing and recovery. No firmware replacement per program. Does not block S1/S2. |
| S4 | C/C++ editor, direct Blockly C/C++ generation, browser Compile & Run, save native programs, if S3 passes. |
| S5 | Shared simulation, telemetry and examples; capability-gated localization/mapping/navigation blocks. |

[#145](https://github.com/bjoernellens1/OpenMBot/issues/145) is the single Studio execution backlog (upstream evidence, licensing, feasibility conditions and short acceptance), linked to #61, #126, #132 and #134. The [architecture](docs/ARCHITECTURE.md) retains the native firmware and shared viewer contracts; the initial IDE does not require full mBlock compatibility.

### Deferred follow-up: sparse-sensing SLAM (noted 2026-12-15)

When picked up, prototype in the simulator arena first (known ground truth, measured error):
- backbone: the on-device fused odometry (wheels + gyro);
- a sweep behaviour that turns in place every ~1 m or when uncertain, to build a 360° sonar "multi-scan" (in the spirit of Beevers & Huang, *SLAM with sparse sensing*, ICRA 2006);
- a host-side Rao-Blackwellised grid particle filter (50–100 particles) on the device-stamped samples, with the existing `openmbot/mapping.py` / `openmbot/sparse_map.py` grids as maps;
- optional exact loop closures from coloured floor marks read by the quad colour sensor, and Wi-Fi RSSI as a weak prior later.

Expected: room-scale maps, walls to ~5–10 cm. Long featureless corridors and clutter stay weak. Show the result in the 3D web teleop map view.

### Deferred educational companion: OpenMBot Arena

[OpenMBot Arena](docs/ARENA.md) remains a separate future educational project for shared simulation/physical challenges. Do not create a second runtime or active workstream.
