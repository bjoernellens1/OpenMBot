# Future companion project: OpenMBot Arena

**Status: deferred side goal, not an OpenMBot v0.1 deliverable.** This is a concept, not a second active roadmap. Revisit after G2 has a working shared SDK and simulator, and only start implementation when it will not delay core release work.

## Purpose

Make robotics programming approachable and fun: write a program, test it on a virtual mBot2, compete or complete a challenge, then run the same program on a real robot through the OpenMBot SDK. Inspiration: [Microsoft MakeCode Arcade](https://arcade.makecode.com/), [Open Roberta Lab](https://roberta-home.de/en/lab/) and educational robotics competitions. OpenMBot Arena is a proposed separate repository and application, not a new hardware stack.

## Candidate challenges

| Challenge | Learning objective |
| --- | --- |
| Drive a square / obstacle course | Sequences, loops, conditions, sensor feedback |
| Grand Prix | Line following, feedback control, lap-time optimization |
| Maze Runner / rescue | Exploration, mapping and planning |
| Robot Sumo | Non-destructive opponent detection and reactive strategy; virtual first |
| Capture the Flag | State machines and multi-agent strategy |
| Warehouse missions | Coordination, scheduling and efficiency |

Begin with small Python challenges and local scoring, then a two-robot simulated race. Physical races use the same compatible controller logic and sensor contract; separate lanes initially. Physical sumo or tag requires supervised low-speed contained play, soft bumpers and independently qualified motion limits/stop mechanisms. No destructive combat or hardware modification requirement.

## Boundaries

```mermaid
flowchart TD
    Arena[OpenMBot Arena: lessons, rules, scoring, runner] --> SDK[OpenMBot SDK]
    SDK --> Sim[Shared deterministic simulator]
    SDK --> Emu[Optional firmware emulator]
    SDK --> Real[Qualified real robot backends]
```

OpenMBot owns drivers, firmware, protocol, safety, robot models and simulation. Arena owns exercise definitions, educational content, arenas, reference solutions, scoring and competition UX. Do not fork the simulator or implement independent drivers in Arena. Keep CPS Robot Lab independent as a university teaching/research consumer. Blockly/MakeCode-style editor, MicroPython and later advanced ROS 2/Rust exercises are optional frontends to the same API, not requirements for the first challenge.

## Entry and success criteria

- Entry: reproducible SDK/simulator quick start, deterministic stepping and a usable motion/sensor contract. Extend the platform only for demonstrated needs. Physical deployment additionally requires qualified backend, calibration and safety gates.
- First slice: one local, reproducible challenge with starter program, reference solution, bounded runtime, independent score and replay; then add two-robot virtual racing. Player code sees only deployable sensor inputs; world truth is referee-only.
- Next: demonstrate the same compatible program on physical mBot2 robots. Record separate simulation and real-world results; do not claim parity based on simulation alone. Define reproducible course geometry, allowed hardware, time limits and scoring.
- Isolate submitted code in simulation with process/resource limits before accepting untrusted programs. Physical runs are supervised and may not bypass safety. No accounts, online matchmaking, cloud service or global leaderboard until real demand.

## Community

Use local challenges and shareable replays to attract students, educators, makers and maintainers. A university or community pilot competition could follow the physical demonstration, with a simulation-only entry option for people without hardware. Invite user-created challenges and tested reference solutions. Do not claim an event or external partnership is arranged.

Working name: OpenMBot Arena (proposed repository `OpenMBot-Arena`; not created). Review naming and scope at the entry gate. The core [roadmap](../ROADMAP.md) remains authoritative.
