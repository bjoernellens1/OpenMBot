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

Run a maximum three-engineering-day native spike in parallel with G1–G2: prove Rust/ESP-IDF/MicroPython linkage, actual peripheral I/O and memory headroom on the exact CyberPi revision. If blocked, record evidence, choose a narrow C integration or existing MicroPython path, and continue. Compare upstream openbricks/Rocky before duplicating runtime. No unqualified dual boot.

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

Keep the standard MicroPython REPL and raw-paste tools for maintenance, deployment and recovery. First verify byte-transparent I/O on the exact build, including NUL, Ctrl-C, CR, LF and high bytes. A MicroPython prototype needs bounded, polled binary I/O and a maintenance transition that restores the keyboard interrupt. Route runtime logs away from application frames and recover framing after startup console output. Normal operation should leave the runtime running through link loss and recovery. [ESP32 UART receive path](https://github.com/micropython/micropython/blob/v1.28.0/ports/esp32/uart.c) · [MicroPython REPL](https://docs.micropython.org/en/v1.28.0/reference/repl.html) · [ESP-IDF log routing](https://docs.espressif.com/projects/esp-idf/en/v5.4.2/esp32/api-reference/system/log.html)

Proposed acceptance is 10,000 read-only exchanges without accepting invalid or stale replies, 20 physical cable disconnect/reconnect cycles, recovery after malformed or truncated input, and stable operation with measured memory use and latency. The tested open image leaves 56,736 bytes in its 2 MiB slot. Preserve the 32 KiB reserve, which leaves about 23 KiB of image growth on that build. Stay within the existing native timebox and fallback. Consider C or Rust for framing, buffering or scheduling only if integration constraints or measurements require it. [Bench resource evidence](https://github.com/bjoernellens1/OpenMBot/issues/7#issuecomment-7625931328)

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
