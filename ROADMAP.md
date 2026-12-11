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

Current gate: **G0**. Community outreach (#9) runs alongside the current gate. The open issues are the task queue. Do not start a later gate unless it is required to remove a documented blocker.

## Fixed scope

One robot model (mBot2), one minimal Python API, stock USB first, lightweight deterministic sim, timestamped sensor/command semantics, calibration, fused odometry, sonar occupancy mapping, exploration/stuck recovery, recording/replay, simple visualization, host ROS 2 bridge, and one safe native open-firmware witness. Wi-Fi only after its command-expiry/security behavior is demonstrated. Keep standalone MicroPython programming and native reusable libraries as the direction, not a reason to block the first working slice.

Run a maximum three-engineering-day native spike in parallel with G1–G2: prove Rust/ESP-IDF/MicroPython linkage, actual peripheral I/O and memory headroom on the exact CyberPi revision. If blocked, record evidence, choose a narrow C integration or existing MicroPython path, and continue. Compare upstream openbricks/Rocky before duplicating runtime. No unqualified dual boot.

For the native bench (#7), establish stable USB serial and read-only telemetry before enabling motion. Verify repeatable normal boot and serial recovery after resets and USB reconnects. Record valid replies, corrupt replies and timeouts with chassis power off and on. Compare a lower baud rate only when both endpoints support it. Confirm ultrasonic readings at two measured distances on the powered chassis before attempting the attended watchdog tests.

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
