# Milestone 4 Pre-January Experiment Freeze Pack (`#127` & `#151`)

- **Pinned baseline code commit:** `3cdb748` (`main` after PRs `#189`, `#192–#219`)
- **Bounded real-world rollout runbook:** [`docs/REAL-WORLD-ROLLOUT.md`](../../REAL-WORLD-ROLLOUT.md) & gate harness [`scripts/validate_rollout.py`](../../../scripts/validate_rollout.py)
- **Scope & safety boundary:** Strictly simulation, host C99 verification, and real Xtensa ESP32 LX6 static ELF cross-compilation.
  - `xtensa_lx6_static_elf_measured: true` (`xtensa-esp32-elf-gcc 14.2.0` via `docker.io/espressif/idf:v5.5.6`)
  - `esp32_lx6_runtime_cycles_measured: false` (`pending_disarmed_board_replay_chassis_off_mocked_motors`)
  - `physical_validation_status: "deferred_until_mid_january_hardware_available"`
  - `physical_actuation_authorized: false`

---

## Frozen Artifacts

| Artifact | Purpose |
|---|---|
| [`xtensa_lx6_footprint.json`](xtensa_lx6_footprint.json) | Real Xtensa ESP32 LX6 static ELF `.text`/`.literal`/`.rodata`/`.data`/`.bss` sizes (`-Os` & `-O2`) + host struct RAM parity for `impact_h0_fp32.c`, `ball_policy_fp32.c`, and `imu_range.h` |
| [`impact_imu_sweep_m1.json`](impact_imu_sweep_m1.json) | Continuous-contact MuJoCo (`mj_contactForce`) `90/100/200/400/800 Hz × ±8g/±2g` sweep (`100` pos / `100` neg) |
| [`impact_scaling_m2_m4.json`](impact_scaling_m2_m4.json) | Episode-disjoint continuous-contact MuJoCo scaling study (`N = 100 / 500 / 1,000`) across `C3, L1, L2, H0, H0.1–H0.4` after validation-calibrated thresholding (`PR #210`) |
| [`ball_map_elites.json`](ball_map_elites.json) | 16-worker MAP-Elites 4-family archive + fine-step (`dt = 0.5 ms`) held-out finalist validation |
| [`ball_distill_b5_summary.json`](ball_distill_b5_summary.json) | Closed-loop B5 DAgger distillation & 26-candidate sensor/temporal ablation from validated finalist `gen10_cand5` |
| [`ball_distill_b5.h`](ball_distill_b5.h) | Smallest simulation-qualified exported C99 policy header (`symbolic_omp_k6`, `48 B` params) |
| [`ball_cross_physics_audit.json`](ball_cross_physics_audit.json) | Cross-physics generalization (`rigid`/`compliant`/`elastic`/`flex_calibrated`), `0.5 ms` timestep convergence, and sensitivity-ranked mid-January bench checklist |
| [`ball_b0_b3_multiseed_summary.json`](ball_b0_b3_multiseed_summary.json) | Multi-seed `B0–B3` impact-aware ball ablation (5-seed `2.0 s` + converged 3-seed `12`-gen `1.4 s`) |
| [`vb_shootout_summary.json`](vb_shootout_summary.json) | Virtual bumper model shootout (`VB-0..VB-3`), promoting `H0.4` (`PR #213`) |
| [`slam_nav_impact_tuning.json`](slam_nav_impact_tuning.json) | Closed-loop MuJoCo SLAM + nav + 6D impact tuning (`PR #212`) |
| [`maze_zero_phantom_benchmark.json`](maze_zero_phantom_benchmark.json) | 24 seeded hard procedural MuJoCo mazes + Newtonian passivity & hard-brake zero-phantom guards (`PR #215`) |
| [`probabilistic_mapping_benchmark.json`](probabilistic_mapping_benchmark.json) | Offline 3-room wide-cone outlier benchmark (`M0..M4`: `SparseMap`, `EvidentialSonarMap`, `ForwardModelEMMap`) (`PR #218`) |
| [`near_far_clear_path_benchmark.json`](near_far_clear_path_benchmark.json) | 4-scenario near-vs-far clear-path view, specular protection & 24-maze closed-loop comparison (`PR #219`) |
| [`mujoco_open_space_clutter_benchmark.json`](mujoco_open_space_clutter_benchmark.json) | 12-world MuJoCo wide-open small-object clutter suite (`16..38` small cylinders & oriented boxes per `8 m × 8 m` world) (`PR #219`) |
| [`gazebo_procedural_clutter_xval.json`](gazebo_procedural_clutter_xval.json) | 2-world Gazebo Harmonic cross-validation (DART + 19×19 GPU specular sonar + native wheel-drive plugin, seeds `101` & `103`) (`PR #219`) |

---

## Key Frozen Findings

### 1. Real Xtensa ESP32 LX6 Static ELF Footprint (`-Os`, `xtensa-esp32-elf-gcc 14.2.0`)
- **`firmware/core/impact_h0_fp32.o`:** `.text = 8,596 B`, `.literal = 620 B`, `.rodata = 3,996 B` (`472 B` learned + `3,388 B` 121-node CAD table + `136 B` rigid-body constants), `.data = 0 B`, `.bss = 0 B` → **`13,212 B` (`12.90 KiB`) total Flash** (`16,000 B` at `-O2`); zero-heap state RAM **`5,832 B` (`5.70 KiB` <= `8 KiB`)**.
- **`firmware/core/ball_policy_fp32.o`:** `.text + .literal = 1,281 B` (`1.25 KiB`), `.rodata = 0 B`, `.data = 0 B`, `.bss = 0 B`; working RAM **`1,004 B` (`0.98 KiB` <= `8 KiB`)**.
- **`firmware/core/drivers/imu.c` (`imu_range.h`, PR `#206`):** Explicit `REG_ACCEL_CONFIG` write defaulting to `±8 g` (`OPENMBOT_IMU_ACCEL_FS_G=8`, configurable `2|4|8|16`) with read-back `accel_lsb` calibration and scaled burst tolerances.

### 2. Stream B (`#127`) — Continuous-Contact MuJoCo 6D Impact Sensing & `H7` SLAM
- **IMU Sampling & Clipping (`M1`, `N = 200`):** `±2 g` clips `114–171 / 200` trials and degrades median direction error to `44.1°–54.0°` (`7.79–8.79 cm` loc). **`200–400 Hz ±8 g`** is optimal (`200 Hz`: `4.71 cm` mean / `3.21 cm` median loc, `19.1°` median dir, `19/200` clipped; `400 Hz`: `4.67 cm` mean / `15.9°` median dir, `40/200` clipped; `800 Hz` degrades from 8-sample FIFO latency).
- **Scaled Continuous-Contact Estimator Comparison (`M3`, `N = 1,000`, `n_test = 200`: `149 pos / 51 neg`, zero test-split tuning):**
  - Validation-calibrated thresholding + tightened `H0.2` sustained-push guard (`PR #210`) reduced `H0.1–H0.4` FPR from `25.5%–33.3%` down to **`17.65%–19.61%`** (all `<= 20%`, with `H0.1`/`H0.2` at `4.35%` FPR on `N = 500`) while keeping 100% of silent sustained pushes detected and graceful modality dropout (`imu_dropped` FPR `0.0%`).
  - **`H0.1` (`472 B`) & `H0.4` (`1,804 B`)** beat `L1` (`5,908 B`) and `L2` (`5,508 B`) on 3D localization (`4.44–4.45 cm` vs `4.87 / 7.81 cm`), 3D direction (`31.9°` vs `67.8° / 79.2°`), and calibration (`HypECE = 0.022–0.026` vs `0.134 / 0.085`; `H0.4` lowest NLL `0.9682`), whereas `L1` retains the lowest detection FPR (`3.9%`, `FPR95 = 11.8%`) at `N = 1,000` (clear sample-efficiency vs. learned-detector Pareto frontier).
- **`H7` ESKF & Sparse SLAM (`PR #207`):** `GroundESKF.observe_impact_event` and `GridSlam.observe_impact_event` map static side/rear collisions outside the `±15°` sonar cone into bounded copy-on-write occupancy cells while external strikes/pushes inflate uncertainty and trigger `SweepPlanner` with zero phantom wall writes.

### 3. Stream A (`#151`) — Coupled Elastic Ball Balancing, B5 Distillation & `B0–B3`
- **Cross-physics transfer & timestep convergence (`ball_cross_physics_audit.json`):** Validated MAP-Elites finalist `gen10_cand5` transfers tightly from `elastic` (`1.376 s` mean hold, `25%` capture) to `flex_calibrated` pressurized shell (`1.373 s`, `25%` capture) and `compliant` (`1.352 s`, `25%` capture), with **`0.055%` timestep difference** (`1.0 ms` vs `0.5 ms`) and `zero_assistance_verified_all: true`, while `rigid` collapses to `1.004 s` (`0%` capture) — proving deformable modeling changes the control dynamics.
- **B5 Closed-Loop Distillation (`ball_distill_b5_summary.json`):** `symbolic_omp_k6` (`48 B` params, `116 B` RAM), `linear_h1_full` (`120 B`, `1.338 s` hold), and `mlp_h5_d16_full` (`100 ms` history, `3,912 B`, `1.332 s` hold) all passed every simulation B5 acceptance gate at **`50.0%` held-out capture (`+16.7 pp` over teacher)**. Dropping roll/pitch gyro or wheel acceleration at `200 ms` history degraded capture to `0%` and `17%`.
- **Honest Multi-Seed `B0–B3` Outcome (`ball_b0_b3_multiseed_summary.json`):** Multi-seed runs overturned an earlier single-seed `B2` spike. Across both 5-seed (`2.0 s`) and converged 3-seed `12`-gen (`1.4 s`) sweeps, compact `11`-D `B0` (`imu_encoders_only`, `544 B`) led every metric (`58.3% ± 23.6%` capture, `1.317 ± 0.049 s` hold, `26.4°` peak roll) over `B1` (`41.7%`), `B2` (`33.3%`), and privileged `B3` (`25.0%`). We therefore keep compact `B0` temporal/linear/symbolic candidates for `#151` and keep `#127` 6D impact sensing independently qualified.

---

## Sensitivity-Ranked Mid-January Passive Bench Order (From `ball_cross_physics_audit.json`)

1. **Priority #1 (`sensitivity_score = 0.420`, `-22.1%` hold drop under `2x` anisotropy):** `rib_geometry_friction_anisotropy` — P0 Exp 1 & 6: caliper rib height/count + aligned vs. cross-rib rolling/friction check.
2. **Priority #2 (`0.024`):** `ball_viscoelastic_damping` — P0 Exp 3 & 6: vertical ringdown log-decrement & unloaded rolling decay.
3. **Priority #3 (`0.014`):** `ball_inflation_stiffness` — P0 Exp 2–3: static loaded sag & vertical ringdown across soft/nominal/firm inflation.
4. **Disarmed CyberPi Hardware Profiling (Chassis Power OFF, Motors Mocked):** Run `impact_h0_fp32.c` and `ball_policy_fp32.c` on the real ESP32 LX6 for actual p99/max latency (`< 1 ms`), CPU %, and stack/heap; capture synchronized `200 Hz ±8 g` IMU + onboard I2S mic tap calibration for `M5`.

---

## Reproduction Commands

```bash
# 1. Real Xtensa ESP32 LX6 ELF footprint audit (requires podman + docker.io/espressif/idf:v5.5.6)
python3 scripts/audit_xtensa_fp32.py --out /tmp/xtensa_lx6_footprint.json

# 2. Continuous-contact MuJoCo IMU sweep & N=100/500/1000 scaling study
python3 -m sim.mujoco.impact_scaling_benchmark imu-rate-sweep \
  --rates 90 100 200 400 800 --ranges 8.0 2.0 --n-pos 100 --n-neg 100 --seed 2026 --workers 16 --out /tmp/m1.json
python3 -m sim.mujoco.impact_scaling_benchmark scaling-study \
  --tiers 100 500 1000 --models C3 L1 L2 H0 H0.1 H0.2 H0.3 H0.4 --imu-rate-hz 200 --accel-range-g 8.0 --seed 2026 --workers 16 --out /tmp/m2_m4.json

# 3. MAP-Elites discovery, B5 distillation, cross-physics audit & multi-seed B0-B3 ablation
python3 -m sim.mujoco.ball_map_elites --seed 151 --generations 12 --batch-size 16 --scenarios 6 --duration-s 2.5 --workers 16 --out /tmp/elites.json
python3 -m sim.mujoco.ball_distill --elites-report /tmp/elites.json --min-held-out-hold-s 0.5 --min-held-out-min-hold-s 0.4 --min-held-out-capture-rate 0.0 --train-scenarios 6 --held-out-scenarios 6 --duration-s 1.4 --eval-dt 0.001 --history-lengths 1,3,5,10 --out /tmp/b5.json
python3 -m sim.mujoco.sim_to_real_audit --map-elites-report /tmp/elites.json --scenarios 4 --duration-s 1.5 --json-out /tmp/audit.json
python3 -m sim.mujoco.ball_impact_ablation --seeds 151 2026 303 --generations 12 --batch-size 10 --train-scenarios 3 --held-out-scenarios 4 --duration-s 1.4 --workers 12 --out /tmp/b0_b3.json
```
