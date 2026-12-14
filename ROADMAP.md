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
| G4 | Publish labeled software preview | #10; RC merged, release pending |
| v0.2 | Working physical OpenMBot | Next (#61) |

Finish G4 without waiting for unrelated physical features or external feedback. Publish the installed-package-verified software preview with its limitations; #47 remains an independent reproduction invitation, not a prerelease blocker. Retain the independent evidence requirement for claims of independent reproduction. No unsupported physical firmware release.

## Fixed scope

One robot (mBot2), one SDK/managed runtime, shared simulation and firmware contracts. Use the actual CyberPi as the primary v0.2 demonstration target. Keep the existing stock USB reader and QEMU/ROS/map features working. Avoid new scope until the first physical sense, drive, stop and exploration demonstration.

## Integration first

Drain the current deep PR stacks. Freeze new feature branches temporarily, identify integrated tested tips and dependencies, group changes by a useful functionality boundary, reconcile against main and land in dependency order. Use the current tests and evidence; run one integrated smoke per coherent candidate. Review only the net changes, preserve all useful fixes and contributor attribution, and close superseded PRs with links after verifying their changes are included or intentionally deferred. Do not blindly merge the deepest tip, abandon work or force-push shared branches.

Afterward keep at most two substantive implementation PRs/workstreams: the current delivery goal and one bounded independent task. Avoid long stacks or test-only PRs for every added case. A passing acceptance criterion ends the task.

## v0.2 — physical OpenMBot

| Step | Goal and completion |
| --- | --- |
| H0 | Reuse existing verified recovery archives; complete outstanding copy/recovery requirement once. |
| H1 | Build and boot the exact CyberPi board with dedicated A/B layout; read physical onboard and powered mBuild sensors through Link. |
| H2 | Qualify managed motion, independent expiry and supervised stop; enable only demonstrated capabilities. |
| H3 | Run shared local odometry, Python example, exploration and ROS 2 on physical hardware. |
| H4 | Document install, supported capabilities, measured limits and recovery; publish a physical release only after its acceptance. |

Timebox investigation of blockers. If a nonessential feature fails, isolate or defer it and continue the vertical slice. No speculative scheduler, full Rust rewrite, advanced localization or wireless prerequisite for the first USB robot.

## USB communication and native protocol

Keep stock F3 for unmodified robots and OpenMBot Link for native operation. Use scheduled acquisition and cached snapshots, explicit validity, bounded requests and native operation independent of MicroPython. See [stock contract](docs/STOCK-F3-CONTRACT.md), [Link protocol](docs/USB-LINK-SPIKE.md) and [Core](docs/CORE.md).

### Order of work

1. Verify the physical USB path and onboard sensors with the current powered configuration.
2. Resolve mBuild enumeration, sonar and encoder readings with chassis power.
3. Demonstrate read-only native Link, normal maintenance and fresh reconnect.
4. Qualify managed physical motion; extend shared SDK and estimation.

### OpenMBot Link proposal

COBS/CRC, session identity, correlation and bounded frames. Retain upstream mpremote/REPL maintenance. The existing 10,000-exchange and 20-reconnect witnesses are useful integration/regression evidence, not required for every edit. Re-run them for relevant transport changes and the release candidate.

## Native firmware size

Use MicroPython 1.29.0 / ESP-IDF 5.5.6 as the primary candidate, qualified in QEMU in [#100](https://github.com/bjoernellens1/OpenMBot/pull/100); exact board qualification remains pending. Keep 5.5.4 and 1.28.0/5.4.2 as recorded fallbacks. Do not build every combination by default. Keep original ESP32 revision 1.0, SPIRAM workarounds, the small dependency set and at least 32 KiB application reserve. Target Core <=1.25 MiB and Connected <=1.50 MiB, adjusted only with evidence.

### Controlled builds

Historical size comparison and build evidence: [Native feasibility](docs/NATIVE-FEASIBILITY.md#controlled-firmware-size-builds). Compare identical feature sets when changing a dependency or optimizing a measured bottleneck. Core is USB-only; Connected adds Wi-Fi/ESP-NOW without duplicating the runtime. No ongoing size campaign unless a limit is approached.

## Dedicated OpenMBot installation

Use one OpenMBot firmware with standard ESP-IDF A/B updates. Preserve stock recovery outside the robot. See [native recovery evidence](docs/NATIVE-FEASIBILITY.md#dedicated-layout-validation).

### Recovery gate

The original factory and current dual-boot 8 MiB backups are already verified against recorded digests; the factory archive is device-matched. Reuse these records. The second independent private copy of the current backup and supervised full original stock restoration remain open. Complete the missing copy/restore requirements once, without restarting capture/verification work already proven. Before first destructive repartitioning, verify the approved device and retained artifacts, demonstrate genuine stock recovery with readback, boot and non-actuating mBlock operation. Refresh backup only if new valuable state, a different device, failed integrity or an invalidated recovery assumption requires it. Subsequent ordinary application-slot updates reuse the qualified recovery process; no factory restore or complete backup for every flash. Keep images private.

### Proposed 8 MiB layout

```csv
# Name, Type, SubType, Offset, Size
nvs,      data, nvs,   0x9000, 0x4000
otadata,  data, ota,   0xd000, 0x2000
phy_init, data, phy,   0xf000, 0x1000
ota_0,    app,  ota_0, 0x10000, 0x300000
ota_1,    app,  ota_1, 0x310000, 0x300000
vfs,      data, fat,   0x610000, 0x1F0000
```

Validated layout: two 3 MiB app slots and 1,984 KiB shared data. Keep standard boot confirmation and rollback; preserve user data. FAT12 is the tested fallback (#100, #119). LittleFS v2 is preferred for new installations if a short same-candidate mount/upload, A/B persistence, full-volume and interrupted-save comparison passes; otherwise use FAT and move on. No new partition layout or exhaustive filesystem benchmark. Blank `vfs` formats LittleFS; explicitly provision FAT if selected. Keep high-rate logging in RAM and persist bounded snapshots while disarmed.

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
