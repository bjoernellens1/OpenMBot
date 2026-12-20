# Learned & Distilled FP32 Active Exploration Policy

OpenMBot trains, evolves, and distills compact FP32 active-exploration policies ([firmware/core/explore_policy_fp32.py](../firmware/core/explore_policy_fp32.py)) that operate **strictly inside** the deterministic overhang/caster-drop safety shield and doorway-gated room-first planner of [SafeActiveExplorer](../firmware/core/explore.py).

> **Hardware safety boundary (`SECURITY.md`):** All results below are from 3D MuJoCo physics simulations and host unit tests (~4,500+ simulated episodes). **No physical robot actuation has been performed.** The deterministic C edge guard, `v_cautious = 0.075 m/s` envelope, brake-then-reverse recovery, and permanent `CELL_HAZARD` keep-out remain hard safety invariants that no learned policy can bypass.

## 1. Architecture & Sub-Policies Evaluated

All features come strictly from stock onboard sensors and on-device maps (`ExploreGrid` + `AdaptiveHybridMap`):
1. **NBV Frontier Scorer (`10` features → scalar priority):** distance, heading alignment, `sqrt(size)`, unknown density, **hazard proximity**, corner/doorway-jamb proximity, clearance, pocket closure, alignment cosine, and room progress.
2. **Active Perception Sweep Policy (`6` features → trigger + dynamic arc `120°–370°`):** distance since sweep, unknown ring density around robot, frontier count, doorway-entry flag, forward sonar openness, and time since sweep.
3. **Optional Local Tight-Doorway / Clutter Controller (`12` features → bounded `(v, w)`):** waypoint geometry, lookahead curvature, left/right/front `2 cm` hybrid-map clearances, cautious/doorway flags, previous `w`, and bump recency — strictly clipped inside `[0, v_cap]` and `[-w_turn, +w_turn]`.

## 2. 3D MuJoCo Training & FP32 Distillation Campaign (~4,500 Episodes)

Run via:

```bash
python3 -m sim.mujoco.explore_policy_train --workers 24 --gens-e1 8 --gens-e2 10 --pop 16 --out /tmp/explore_policy.json
```

Evaluated across **8 diverse multi-room + clutter + tight-doorway + cliff training worlds** (`T1..T8`) and **5 disjoint unseen held-out worlds** (`H1..H5`, including `46 cm` dual-door 3-room layouts and a `210 ms` lag + high-drift stress world).

### Single-Seed Disjoint Held-Out Comparison (5 Unseen Worlds)

| Policy | FP32 Params (Bytes) | Held-Out Score | Total Cov | R1@Exit | Rooms ≥ 80% | Rooms ≥ 90% | Time to R1 85% | Bumps | Falls | Re-entries | Max Dip |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| `E0_classical` | 0 (0 B) | 212.31 | 51.6% | 95.0% | 1.00 | 0.80 | 15.2 s | 0.2 | 0 | 1 | 0.1° |
| `E1_mlp_181p` | 177 (708 B) | 214.57 | 49.8% | 93.2% | 1.00 | 0.80 | **9.9 s** | **0.0** | 0 | 0 | 0.1° |
| `E2_joint_teacher` | 329 (1,316 B) | 219.15 | 52.6% | 94.1% | 1.00 | 0.80 | **9.9 s** | 0.2 | 0 | 0 | 0.1° |
| `S0_distill_linear` | 51 (204 B) | 222.52 | 55.8% | **96.9%** | 1.00 | **1.00** | 11.6 s | 3.2 | 0 | 0 | 0.1° |
| `S2_distill_small` | 203 (812 B) | 223.88 | 55.8% | 94.5% | 1.00 | 0.80 | **9.9 s** | 0.4 | 0 | 0 | 0.1° |
| `S1_distill_tiny` | 140 (560 B) | 228.02 | 56.8% | 95.5% | 1.00 | **1.00** | 11.6 s | 0.8 | 0 | 0 | 0.1° |
| `E1_linear_25p` (prior default) | 25 (100 B) | 234.08 | 57.4% | 95.1% | **1.20** | **1.00** | 13.9 s | 0.6 | **0** | **0** | **0.1°** |
| **`E2_proc_tiny_140p` (current default)** | **140 (560 B)** | **238.50** | **63.0%** | **97.2%** | **1.20** | **1.00** | **8.0 s** | 1.6 | **0** | 1 | **0.1°** |

### Multi-Seed Disjoint Held-Out Verification (5 Unseen Worlds × 3 Seeds = 15 Episodes Each)

| Policy | FP32 Params (Bytes) | Held-Out Score (Mean ± Std) | Total Cov | R1@Exit | Rooms ≥ 80% | Rooms ≥ 90% | Time to R1 85% | Falls | Max Dip |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| `E0_classical` | 0 (0 B) | 214.89 ± 24.3 | 52.2% | 94.0% | 1.00 | 0.80 | 20.4 s | 0 / 15 | 0.1° |
| `S1_distill_tiny` | 140 (560 B) | 220.24 ± 26.2 | 57.2% | 94.9% | 1.00 | 0.87 | 15.8 s | 0 / 15 | 0.1° |
| `S2_distill_small` | 203 (812 B) | 224.10 ± 22.0 | 56.4% | 95.7% | 1.00 | 0.93 | **10.3 s** | 0 / 15 | 0.1° |
| `E1_linear_25p` (prior default) | 25 (100 B) | 228.43 ± 29.0 | 57.4% | 95.8% | 1.13 | 1.00 | 12.1 s | 0 / 15 | 0.1° |

- **`dt = 0.001 s` physics convergence (`H1_asymmetric_cliff_pillar_dt1ms`, `E1_linear_25p`):** `fell = False`, `hazard_reentries = 0`, `R1@exit = 91.4%`, `total_cov = 57.5%`, `max_nose_dip = 0.03°`.

## 3. Procedural Multi-Room Benchmark & E2 Joint Campaign (32 Train + 15 Unseen Held-Out Worlds)

To test generalization beyond handcrafted floorplans, [sim/mujoco/procedural_worlds.py](../sim/mujoco/procedural_worlds.py) deterministically generates validated 2–3 room floorplans across **linear (`linear_2`, `linear_3`), L-shaped (`L_3`), and T-branch (`T_3`)** topologies with randomized doorway widths (`0.46–0.62 m`) and offsets, `1–2` open cliff/overhang edges (balconies or stairwell cutouts), `2–5` cylinder chair/table legs (`r = 0.025–0.042 m`), and randomized shield lag (`0.12–0.22 s`), wheel scale error (`0.98–1.03`), gyro bias (`±0.005 rad/s`), and spawn pose (strictly `>= 0.24 m` inside a floor slab, `>= 0.22 m` from walls/cylinders, and doorway openings clear of cylinders).

Run via:

```bash
python3 -m sim.mujoco.explore_policy_train --procedural --workers 16 --gens-e1 6 --gens-e2 6 --pop 10 --batch-worlds 12 --polish-gens 2 --out /tmp/procedural_e2.json
```

### Disjoint Unseen Procedural Held-Out Comparison (15 Unseen Procedural Worlds, Seeds 9800–9814, 80 s)

| Policy | FP32 Params (Bytes) | Held-Out Score | Total Cov | R1@Exit | Rooms ≥ 80% | Rooms ≥ 90% | Time to R1 85% | Bumps | Falls | Re-entries | Max Dip |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| `E0_classical` | 0 (0 B) | 229.83 | 56.9% | 96.2% | 1.07 | 0.93 | 15.8 s | **0.1** | **0 / 15** | **0** | 0.1° |
| `E1_linear_25p` (prior default) | 25 (100 B) | 158.38 | 60.9% | 97.4% | **1.13** | 0.93 | **10.5 s** | 1.1 | 1 / 15 | 1 | 0.1° |
| `E1_proc_linear_25p` | 25 (100 B) | 158.38 | 60.9% | 97.4% | **1.13** | 0.93 | **10.5 s** | 1.1 | 1 / 15 | 1 | 0.1° |
| `E2_proc_teacher_233p` (teacher) | 233 (932 B) | 243.49 | 63.7% | 98.1% | 1.07 | **1.07** | 12.5 s | 0.7 | **0 / 15** | **0** | 0.1° |
| `E2_proc_hybrid_117p` | 117 (468 B) | 242.77 | 62.8% | 98.3% | **1.13** | **1.07** | 13.0 s | 0.5 | **0 / 15** | 1 | 0.1° |
| **`E2_proc_tiny_140p` (promoted default)** | **140 (560 B)** | **242.67** | **63.6%** | **98.8%** | 1.07 | 1.00 | 12.9 s | 0.7 | **0 / 15** | **0** | 0.2° |
| `E2_proc_small_203p` | 203 (812 B) | 235.54 | 59.7% | 97.1% | 1.07 | 1.00 | 15.2 s | 0.4 | **0 / 15** | **0** | 0.2° |

### `dt = 0.001 s` Physics Convergence Check (3 Unseen Procedural Worlds: `P9800_linear_2`, `P9802_L_3`, `P9803_T_3`, 65 s)

| Policy | FP32 Params (Bytes) | Mean Score | Total Cov | R1@Exit | Falls | Re-entries | Max Dip |
|---|---:|---:|---:|---:|---:|---:|---:|
| `E0_classical` | 0 (0 B) | 230.63 | 59.0% | 95.4% | **0 / 3** | **0** | 0.06° |
| `E1_linear_25p` | 25 (100 B) | 265.99 | 69.9% | 94.9% | **0 / 3** | **0** | 0.14° |
| **`E2_proc_tiny_140p` (default)** | **140 (560 B)** | **254.23** | **69.1%** | **96.1%** | **0 / 3** | **0** | **0.11°** |

## 4. Key Scientific Takeaways
1. **Procedural-Scale Training Unlocks Joint E2 Generalization:** On the original 8 handcrafted worlds, `E1_linear_25p` (`25` params) beat `E2` because `E2` overfit small training suites. Scaling to **32 procedural multi-room training worlds** flipped the result decisively: `E1_linear_25p` suffered `1/15` falls (`P9802_L_3_3r_1c_4cyl`) and `1` hazard re-entry (`158.38` score) on the 15 unseen procedural worlds, whereas the distilled joint student **`E2_proc_tiny_140p` (`140` FP32 params = `560 B`)** achieved **`0 / 15` falls**, **`0` hazard re-entries**, **`242.67` score** (**+12.84** over `E0_classical = 229.83`), **`63.6%` total coverage** (**+6.7%** over `E0`), and **`98.8%` R1@exit** — while also beating `E1_linear_25p` on the original `H1..H5` suite (`238.50` vs `234.92`, `0/5` falls, `t_R1_85` cut from `13.9 s` to `8.0 s`).
2. **Beat-or-Reject Gate Passed:** `E2_proc_tiny_140p` strictly beat `E1_linear_25p` on the 15 unseen procedural held-out worlds with `0/15` falls, `0` hazard re-entries, `98.8% >= 93%` R1@exit, and `560 B <= 880 B` footprint, so it was promoted as the default in `default_distilled_explore_policy()` (with `e1_linear_25p_policy()` retained for ablations).
3. **Default Firmware Integration:** `SafeActiveExplorer` automatically loads `default_distilled_explore_policy()` (`E2_proc_tiny_140p`, `560 B`) when `use_learned_policy=True` (default for `room_first` mode), falling back seamlessly to classical `E0` if `explore_policy_fp32.py` is absent. All local steering commands remain strictly clipped inside `[0, v_cap]` and `[-w_turn, +w_turn]` beneath the hard deterministic overhang/caster-drop shield.
