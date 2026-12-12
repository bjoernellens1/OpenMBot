# Roadmap — v0.1

**One active release, one source of truth.** GitHub issues track execution and evidence, not independent roadmaps. Start with a working stock-firmware slice; improve only measured bottlenecks or genuine portability, correctness and maintenance problems.

Six-week planning budget from kickoff, not an effort promise. First stock preview by end of week two. Review weekly; do not extend the horizon automatically. Keep at most two substantive workstreams active: the current delivery gate and a bounded native feasibility spike.

| Gate | Target | Output and acceptance | Issues |
| --- | --- | --- | --- |
| G0 | Days 1–2 | Charter, architecture, provenance decision, simulator smoke test, CI and GitHub tracking | #1, #2 |
| G1 | Week 1 | Connect to physical stock mBot2 over USB, read sensors, drive/stop with proven expiry; same API on simulation | #3, #4 |
| G2 | Week 2 | Controlled-room exploration, live occupancy map, recorded trajectory, deterministic replay, manual stop; thin ROS 2 bridge/RViz as soon as the API is ready | #5, #6 |
| G3 | Weeks 3–4 | Qualified native path, sensor and bounded motion through same API; ROS bridge on native if supported | #7, #8 |
| G4 | Weeks 5–6 | Independent clean installation, qualified stock/native/sim demo, supported hardware and recovery documentation | #10 |

Current gate: **G1**. Community outreach (#9) runs alongside the current gate. The open issues are the task queue. Do not start a later gate unless it is required to remove a documented blocker.

## Fixed scope

One robot model (mBot2), one minimal Python API, stock USB first, lightweight deterministic sim, timestamped sensor/command semantics, calibration, fused odometry, sonar occupancy mapping, exploration/stuck recovery, recording/replay, simple visualization, host ROS 2 bridge, and one safe native open-firmware witness. Wi-Fi only after its command-expiry/security behavior is demonstrated. Keep standalone MicroPython programming and native reusable libraries as the direction, not a reason to block the first working slice.

Run a maximum three-engineering-day native spike in parallel with G1–G2: prove Rust/ESP-IDF/MicroPython linkage, actual peripheral I/O and memory headroom on the exact CyberPi revision. If blocked, record evidence, choose a narrow C integration or existing MicroPython path, and continue. Compare upstream openbricks/Rocky before duplicating runtime. Preserve the current bench layout until the dedicated installation recovery gate is met.

## USB communication and native protocol

Keep F3 over USB serial for CyberPiOS. Diagnose CH340/UART enumeration, serial line state, startup console output and the internal mBuild bus independently. At 115200 baud the native maintenance console returned 900/900 exact replies across nine reset trials, including 300/300 each with chassis power on and off. The p95 round-trip latency was 19.30 ms on and 19.28 ms off. Startup corruption occurred in both power states. Those trials establish post-startup console integrity. Cable reconnects and loaded runtime remain unqualified. The most recent ultrasonic scan received zero replies across 254 requests while the shield answered before and after the scan. [Native evidence](docs/NATIVE-FEASIBILITY.md) · [Bench record](https://github.com/bjoernellens1/OpenMBot/issues/7#issuecomment-7625931328)

Keep 115200 baud as the comparison baseline. At 8N1 it provides a theoretical 11,520 wire bytes/s in each direction. Measure encoded bytes, fresh sample rate and errors under the same workload before changing baud. Test a different rate only when both endpoints support it and the baseline shows a reason to change.

### Order of work

Stock delivery remains the first priority. Use the existing [stock issue #3](https://github.com/bjoernellens1/OpenMBot/issues/3) and [native issue #7](https://github.com/bjoernellens1/OpenMBot/issues/7). When the bench is unavailable, advance fixtures and offline read-only work and leave the physical checks pending.

| Step | Issue | Acceptance |
| --- | --- | --- |
| 1. Qualify stock F3 | #3 | Get a valid physical read-only Live Mode reply for [PR #18](https://github.com/bjoernellens1/OpenMBot/pull/18). Verify actual reply correlation and apply operation-specific frame limits before SDK integration. |
| 2. Diagnose USB reconnect | #7 | Verify repeatable cold boot and powered USB reconnect. Recover without manual or unintended resets when device power is maintained. Record RTS/DTR activity on port open and exact, corrupt and missing replies with chassis power off and on. [pySerial port behavior](https://pyserial.readthedocs.io/en/latest/pyserial_api.html#serial.Serial.open) |
| 3. Resolve ultrasonic | #7 | Check sensor power, cabling, enumeration and command compatibility. Record valid readings at two measured distances with chassis power on. |
| 4. Spike OpenMBot Link | #7 | Read structured telemetry during normal open-firmware operation with no REPL interruption. |
| 5. Compare protocols | #7 | Use identical hardware and read-only workload. Report valid, rejected and missing replies, p50/p95/p99 latency, recovery time, flash and heap/stack headroom. |
| 6. Qualify motion | #3, #7 | Under physical supervision, verify independent device-side expiry and wheel stop after stale commands, host stall and disconnect. Verify reconnect never resumes motion. |
| 7. Integrate SDK | #8 | Use one Python API across qualified stock, native and simulation backends, with explicit capabilities. |

### OpenMBot Link proposal

Start with the smallest read-only MicroPython implementation if it can own the UART during normal operation. Compare bounded newline-delimited JSON as a reference and prefer [COBS framing](https://stuartcheshire.org/papers/COBSforToN/) with a standard CRC for the native candidate. Define a version, bounded frame and queue sizes, a fresh session and request correlation. Reject invalid or stale frames and resynchronize after startup noise or a truncated frame. CRC detects accidental corruption. Remote access requires independent authentication.

Start with `HELLO` for protocol and firmware versions, capabilities and session setup, `PING` for link health, `READ_STATE` for timestamped samples and validity, and `STATUS` for battery, runtime and safety state. Expose bounded `DRIVE` and `STOP` through the existing runtime supervisor after physical expiry checks. Keep robot algorithms and ROS outside the protocol. Defer generic RPC, routing, compression, MAVLink and micro-ROS until there is demonstrated demand.

Keep the standard MicroPython REPL and raw-paste tools for maintenance, deployment and recovery. The installed build echoed all 256 byte values in a temporary maintenance test and restored Ctrl-C. Repeat byte-transparency testing during normal runtime with bounded, polled binary I/O and a maintenance transition that restores the keyboard interrupt. Route runtime logs away from application frames and recover framing after startup console output. Normal operation should leave the runtime running through link loss and recovery. [Native evidence](docs/NATIVE-FEASIBILITY.md) · [MicroPython REPL](https://docs.micropython.org/en/v1.28.0/reference/repl.html) · [ESP-IDF log routing](https://docs.espressif.com/projects/esp-idf/en/v5.4.2/esp32/api-reference/system/log.html)

Proposed acceptance is 10,000 read-only exchanges without accepting invalid or stale replies, 20 physical cable disconnect/reconnect cycles, recovery after malformed or truncated input, and stable operation with measured memory use and latency. The tested open image leaves 56,736 bytes in its 2 MiB slot. Preserve the 32 KiB reserve, which leaves about 23 KiB of image growth on that build. Stay within the existing native timebox and fallback. Consider C or Rust for framing, buffering or scheduling only if integration constraints or measurements require it. [Bench resource evidence](https://github.com/bjoernellens1/OpenMBot/issues/7#issuecomment-7625931328)

## Native firmware size

Under [#7](https://github.com/bjoernellens1/OpenMBot/issues/7), target an initial open application of **at most 1.50 MiB**. The installed image uses 2,040,416 bytes in its 2 MiB slot. It has 55.4 KiB free in the slot, 23.4 KiB of growth after the 32 KiB reserve, and 246.8 KiB of free internal heap at the idle maintenance console. Preserve ESP32 revision 1.0 compatibility. Use the existing layout for the size comparisons and hold repartitioning behind the recovery checks below. [Native evidence](docs/NATIVE-FEASIBILITY.md)

### Controlled builds

Record the installed configuration if it can be recovered. Otherwise pin the closest reproducible baseline and state the mismatch. The historical CONTROL build with Bluetooth and LVGL disabled reproduced locally at **1,478,096 bytes**. Use it as the controlled baseline. Keep existing size optimizations and the application budget gate. Compare changes one at a time and qualify the resulting image before adopting it. [Build evidence](docs/NATIVE-FEASIBILITY.md#controlled-firmware-size-builds)

| Build | Change to evaluate |
| --- | --- |
| B0 | Pin the baseline source, toolchain, board and features. |
| B1 | Reproduce CONTROL with Bluetooth and LVGL disabled. Keep the existing simple LCD path. |
| B2 | Use an explicit frozen-module allowlist. Freeze stable drivers, runtime and safety code. Test installation of optional `.mpy` applications and accessories from the filesystem. [Link bytecode witness](docs/NATIVE-FEASIBILITY.md#filesystem-bytecode-witness) |
| B3 | Use size attribution to remove unused native modules such as `btree`, ESP-NOW, Ethernet, PPP, ULP or WebREPL. Keep I²S when audio requires it. |
| B4 | Build USB-only Core. Remove Wi-Fi, lwIP, TLS and web services where dependency checks permit. |
| B5 | Evaluate log levels and Newlib Nano in separate builds. Check the SPIRAM configuration and test timestamp and diagnostic formatting, including 64-bit values. |
| B6 | Move nonessential web, visualization, logging and ROS functions to the host. Connect OpenMBot Link to the shared onboard runtime and safety supervisor. |

For each comparison record flashed `.bin` bytes and `idf.py size`, `size-components` and `size-files`. Retain the ELF, linker map, effective `sdkconfig`, frozen manifest and build metadata locally. Measure internal heap, largest free block, PSRAM, boot behavior, sensor functionality and control latency on matched trials. Keep the compiler, filesystem, native emitters, board drivers, timers and watchdog. Reject changes that regress required features or safety. Archive compression and upload compression affect transfer size. Moving optional modules to the filesystem changes slot usage and needs its own total-flash and RAM measurements. [ESP-IDF size guide](https://docs.espressif.com/projects/esp-idf/en/v5.4.2/esp32/api-guides/performance/size.html) · [MicroPython SPIRAM configuration](https://github.com/micropython/micropython/blob/v1.28.0/ports/esp32/boards/sdkconfig.spiram)

Keep one runtime with two planned profiles. **Core** is USB-only and retains standalone MicroPython programming, simple LCD output, hardware access and independent motor safety. **Connected** extends Core with Wi-Fi and only the required network transports and TLS. Keep LVGL and Bluetooth as optional experiments outside both profiles. Use provisional budgets of **1.25 MiB for Core** and **1.50 MiB for Connected** after the initial target is demonstrated. Treat 1.75 MiB as a future planning ceiling. Every build keeps the 32 KiB reserve.

For mBuild, derive compact embedded command tables and host documentation from one independently documented specification for qualified mBot2 hardware. Resolve provenance before any registry reuse. Measure frozen application bytes and runtime RAM before adopting generated tables. Stock delivery remains first, and scope and timebox decisions for native work stay in #7.

## Dedicated OpenMBot installation

Use the full 8 MiB for one OpenMBot firmware with A/B updates, a shared filesystem and standard ESP-IDF boot recovery. The existing dual-boot setup stays available as a separate recovery image. Genuine CyberPiOS remains available through a verified private factory restore. Continue the stock USB SDK and offline read-only Link work independently of the installation gate. [Native issue #7](https://github.com/bjoernellens1/OpenMBot/issues/7)

### Recovery gate

Keep factory and current full-flash images private and tied to the device. Retain the source revision, partition metadata, size and digest for built OpenMBot releases.

| Artifact | Required evidence |
| --- | --- |
| Original factory flash | Match the archived 8 MiB image to the exact CyberPi, confirm the original partition layout and verify that the image predates the changes. Check both independent reads and their SHA-256 digests. |
| Current dual-boot flash | Retain a separate 8 MiB backup that matches the current device readback and its SHA-256. Refresh the backup if flash changes before installation. |
| OpenMBot releases | Keep versioned images, checksums and layout metadata for clean install and recovery. |

Store verified stock and dual-boot backups in two independent private locations. The archive-to-device match and both retained image digests have been checked offline. Before repartitioning, perform a supervised genuine stock restoration on a spare with its own backup or on the approved target. Use standard esptool and verify readback before boot. Confirm CyberPiOS boots, mBlock detects it and a simple non-actuating program runs. A dual-boot backup or a boot from its existing stock slot leaves this gate open. [Recovery evidence](docs/NATIVE-FEASIBILITY.md#dedicated-layout-validation) · [esptool readback and verification](https://docs.espressif.com/projects/esptool/en/latest/esp32/esptool/advanced-commands.html#verify-flash-data-verify-flash)

### Proposed 8 MiB layout

The first 64 KiB holds boot and configuration data. Each OpenMBot slot has 3 MiB and the shared FAT `vfs` has 1,984 KiB. Keep the 1.50 MiB lean firmware target. Budget 256 KiB for compatibility and future features, leaving 1,280 KiB of raw space per slot and 1,248 KiB after the 32 KiB reserve.

```csv
# Name, Type, SubType, Offset, Size
nvs,      data, nvs,   0x9000, 0x4000
otadata,  data, ota,   0xd000, 0x2000
phy_init, data, phy,   0xf000, 0x1000
ota_0,    app,  ota_0, 0x10000, 0x300000
ota_1,    app,  ota_1, 0x310000, 0x300000
vfs,      data, fat,   0x610000, 0x1F0000
```

Validate the build with the pinned ESP-IDF partition generator. Provision FAT explicitly on first install because MicroPython 1.28.0 initializes a blank `vfs` as LittleFS. Verify that MicroPython mounts the intended filesystem and preserve it during application updates. Update the inactive application slot, retain the previous known-good slot and enable bootloader rollback. Mark the new slot healthy after startup and data checks. Prove that a failed update returns to the previous firmware and its saved user data. Shared filesystem migrations must remain readable after rollback. [MicroPython filesystem initialization](https://github.com/micropython/micropython/blob/v1.28.0/ports/esp32/modules/inisetup.py) · [ESP-IDF OTA rollback](https://docs.espressif.com/projects/esp-idf/en/v5.4.2/esp32/api-reference/system/ota.html)

| Stage | Acceptance |
| --- | --- |
| 1. Verify factory backup | Match the exact device, original layout and digest. |
| 2. Preserve the current installation | Keep a verified independent dual-boot backup. |
| 3. Prove stock restoration | Verify full readback before boot, then confirm non-actuating mBlock operation. |
| 4. Build the dedicated image | Use the standard bootloader, validated table and measured flash budget. |
| 5. Qualify installation | Verify first boot, filesystem, USB and peripheral communication on the dedicated image. |
| 6. Qualify rollback | Recover the previous application and readable user data after a failed update on hardware. The emulator passed virtual UART delivery, guest programming, rollback and confirmed boot. [Evidence](docs/NATIVE-FEASIBILITY.md#guest-written-update-and-rollback) |
| 7. Qualify OpenMBot Link | Verify stable normal-operation communication under the USB criteria above. |
| 8. Qualify the compatibility shim | Demonstrate mBlock connection and basic compatible programs. |

### Optional Makeblock compatibility

Use an explicitly enabled adapter for mBlock communication and thin `cyberpi`, `mbot2` and `mbuild` modules for existing Python programs. Both use the same hardware drivers and managed runtime. Maintain the same on-device command expiry and stop authority for all motor requests. Qualify mBlock Live Mode and uploaded programs separately. Route genuine vendor updates through a stock restore and disallow the Makeblock firmware updater on the dedicated layout. [SDK issue #8](https://github.com/bjoernellens1/OpenMBot/issues/8) · [Makeblock Live and Upload modes](https://support.makeblock.com/hc/en-us/articles/4411195519511-Python-Programming-on-mBlock-5)

| Priority | Compatibility scope |
| --- | --- |
| P0 | USB discovery and connection, basic sensor reads and the three Python imports. |
| P1 | LEDs and display, qualified bounded motion, mBlock Live Mode and program upload. |
| P2 | Broader Blockly-generated programs after coverage is demonstrated. |
| P3 | Bluetooth after a separate compatibility and release review. |

## Virtual mBot2

Keep the fast simulator as the default development target. Use one deterministic robot and room model for software-in-the-loop tests and for the virtual devices attached to emulated firmware. Exercise the same SDK behavior and fixtures wherever the backends support the same capabilities. Keep hardware-in-the-loop trials for USB line behavior, electrical interference, real sensor behavior and measured stopping distances.

| Environment | Use |
| --- | --- |
| Software-in-the-loop | Fast SDK, mapping, navigation and replay tests. |
| Firmware emulation | Boot the actual ESP32 image and ESP-IDF bootloader with disposable 8 MiB flash, a virtual USB serial stream and protocol-level mBuild devices. Test MicroPython, persistent data and A/B updates. |
| Hardware-in-the-loop | Verify electrical behavior, physical sensors, control timing, disconnect recovery and independent motion safety. |

Use Espressif QEMU for the headless firmware checks and the initial mBuild co-simulation. It passed the dedicated firmware boot, shared FAT and OTA rollback, and returned valid requests and replies through **UART2** with the actual mBuild driver. Espressif ESP Emulator v1.5.0 booted the same candidate, but its virtual serial part replied on UART1 and had no serial attachment on UART2. Reevaluate it when UART2 is available and the executable terms and source availability are clear. Keep the fast simulator and mocked transport for tests that do not need firmware or hardware timing. Use the MicroPython Unix port for portable application tests where useful. PICSimLab remains an alternative if needed. [Spike evidence](docs/NATIVE-FEASIBILITY.md#firmware-emulator-uart2-spike) · [ESP Emulator serial parts](https://github.com/espressif/esp-emulator/blob/v1.5.0/docs/guides/PARTS.md#wire-a-serial-part)

| Phase | Deliverable and acceptance |
| --- | --- |
| E1 | Extend the existing simulator with wheel state, encoders, IMU, finite-beam sonar with missing echoes, and a 2D room with differential-drive motion and collisions. Start with the shared G1 SDK behavior. Use the room and replay in the G2 mapping demonstrator. |
| E2 | Add a virtual serial endpoint and common SDK contract tests for fragmented, delayed and dropped messages, disconnect and stale commands. Keep emulator setup optional for regular host tests. |
| E3 | Close the emulator spike within one day of the native timebox. The preferred emulator reached the console but missed UART2. QEMU passed a battery exchange through the actual UART2 driver. Use this evidence to start E4 on QEMU. |
| E4 | Attach virtual mBuild devices to the shared environment after E3. Model the motor shield and simulated expiry, encoders, IMU, sonar, quad RGB, battery, LEDs, buttons and joystick, and the 128 × 128 display as their tests need them. |
| E5 | Run headless firmware behavior, protocol, shared-storage and recovery tests. Add ROS 2 bridge checks under #6 and qualified Makeblock exchanges under #8 as those interfaces become available. |
| E6 | After headless testing works, expose a simple 2D browser view of the robot, its display, sensor state and virtual controls. |
| E7 | Keep browser firmware execution, audio, detailed traction and battery models, and a richer MuJoCo twin as future options. |

Headless runs use deterministic stepping, reproducible seeds, optional acceleration and machine-readable results with firmware and emulator versions. Compare virtual sensor reads with known values, map replay with known room geometry, and wheel responses with requested commands. Include firmware readiness, persistent files, rollback, disconnect and simulated expiry in the fixture suite. Record details through [SDK issue #3](https://github.com/bjoernellens1/OpenMBot/issues/3), [mapping issue #5](https://github.com/bjoernellens1/OpenMBot/issues/5) and [native feasibility issue #7](https://github.com/bjoernellens1/OpenMBot/issues/7). Stock delivery and supervised physical qualification remain the release gates.

## Release gate

- Passing automated checks; no known critical safety or data-loss defects.
- At least three documented end-to-end trials per claimed physical backend, with firmware/hardware revision, calibration and raw logs. Prove stop on disconnect, application stall, stale command and reconnect; justify bounds by measured stopping distance.
- Simulator quick start and one independent reproduction of the real demo.
- For downloadable firmware, verify flash/RAM margins, local stock backup and recovery. No proprietary image distribution.
- Cleared provenance, supported hardware matrix, explicit limitations, changelog and tag.

If native qualification misses the timebox, publish a clearly labeled stock preview, not a false full v0.1 claim. No legal or safety shortcuts.

## Measure before optimizing

Baseline fresh sensor rate, command latency median/p95/p99, control jitter/deadlines, stop latency, mapping cycle time, heap/stack headroom and failure events. Record identical hardware/input/configuration. Profile, change one bottleneck, repeat correctness and performance checks. Avoid blanket performance promises and blanket rewrites.

## Not in this release

Production micro-ROS, full Blockly/browser IDE, Nav2 and ros2_control, advanced SLAM, learned policies, full MuJoCo twin, fleet management, broad accessory support, other robot families. Promote only after a release review and concrete demand.

### Deferred educational companion: OpenMBot Arena

Explore a separate [OpenMBot Arena](docs/ARENA.md) project for MakeCode Arcade-style programming challenges, simulated and physical robot racing, safe non-destructive competitions and community-created exercises. It consumes the shared SDK and simulator rather than duplicating drivers, firmware or physics. Revisit after the G2 SDK/simulator demonstration; physical events require qualified hardware and safety. Not a v0.1 deliverable, active milestone or additional workstream.
