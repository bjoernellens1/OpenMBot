# Gazebo Raw-Duty Mode, Causal Startup Gyro-Zero & Dual-Engine Control Co-Training (`MuJoCo + Gazebo Harmonic/DART`)

> Simulation-only qualification; **zero physical hardware actuation** ([SECURITY.md](../SECURITY.md)). All firmware policies remain strictly in `.rodata` (`0 B` static internal DRAM, zero heap, strict C99 warning-clean, bit-accurate zero-NumPy Python mirrors, fail-closed on NaN/Inf).

---

## Summary & Strict Dual-Engine Promotion Gate Outcomes

Building on the zero-shot solver-gap analysis in [docs/SIM2SIM-BALL-GAZEBO.md](SIM2SIM-BALL-GAZEBO.md), this workstream delivers two simulation/firmware interface fixes plus a dual-engine (`MuJoCo + Gazebo Harmonic/DART`) control co-training harness ([sim/gazebo/cotrain_control.py](../sim/gazebo/cotrain_control.py)):

1. **Backwards-Compatible Raw-Duty Mode in [sim/gazebo/motor.cc](../sim/gazebo/motor.cc):** Added optional `/openmbot/{left,right}/cmd_duty` (`gz::msgs::Double`, clamped to `[-1.0, 1.0]`) alongside the existing `/openmbot/{left,right}/cmd_rad_s` velocity-PID topic (100% unchanged when no `cmd_duty` is published). Raw-duty mode preserves `kCommandPeriod = 0.020 s` command latching, `kCommandExpiry = 0.150 s` safety expiry, `14 ms` torque LPF, and `-0.008 * speed` passive shorted-motor braking at `duty == 0`, while computing direct DC-motor torque with zero velocity-integrator windup.
2. **Causal Startup Rest Gyro-Bias Zeroing:** Added zero-NumPy, fail-safe causal rest calibration (`calibrate_rest_gyro`, `remove_gyro_bias`) to [firmware/core/ball_steer_fp32.py](../firmware/core/ball_steer_fp32.py) and [firmware/core/wheelie_fp32.py](../firmware/core/wheelie_fp32.py), wired into [sim/gazebo/ball_sim2sim.py](../sim/gazebo/ball_sim2sim.py) (`--motor-mode {pid,duty}`, `--gyro-zero`, `--image`), plus 200 Hz IMU clock synchronization for jitter-free 50.0 Hz control ticks. In Gazebo, causal startup rest calibration removes the injected `+0.0065 rad/s` gyro-X bias (estimating `+0.00686 rad/s` from 0.20 s of resting IMU packets with zero privileged ground truth).
3. **Strict Dual-Engine Promotion Gate (Disjoint Held-Out MuJoCo + Disjoint Held-Out Gazebo):**
   - **`ball_steer_fp32` (`230 params / 920 B .rodata`, `0 B` DRAM) — PROMOTED:** Improved held-out MuJoCo (`34.08 → 39.72`, `+16.6%`; survival `63.2% → 70.4%`; `dt=0.001 s` convergence `26.89 → 40.33`, `+50.0%`) **AND** improved held-out Gazebo in BOTH raw-duty + gyro-zero (`32.45 M0 → 33.24 M1 → 40.75 M2`; **`600 mm` gym ball `100.0%` (`8/8`) full-course survival**) AND velocity-PID mode (`32.45 M0 → 41.24 M2`; **`600 mm` `96.7%` (`7/8`) full-course survival**).
   - **`wheelie_fp32` (`121 params / 484 B .rodata <= 512 B`, `0 B` DRAM) — HELD AT `main` WEIGHTS (NOT PROMOTED):** The dual-engine candidate improved held-out Gazebo overall (`50.35 → 52.21`; Gazebo PID `61.92 → 68.36`, dynamic wheelie band hover `0.232 → 0.317 s`; Gazebo raw-duty dynamic wheelie peak slip `1.165 → 0.931 m/s`) and MuJoCo `dt=0.001 s` (`80.00 → 81.52`), **but** regressed held-out MuJoCo `dt=0.002 s` stock composite (`77.17 → 74.52`, `-2.65`) and dropped `1/3` held-out Gazebo raw-duty `15 mm` curb hops (`100.0% → 66.7%`). Meanwhile, `main`'s frozen `wheelie_fp32` weights already achieve **`0` rear slams across all `12/12` held-out Gazebo episodes** (`6` PID + `6` raw duty) and **`100.0%` (`6/6`) `15 mm` curb-hop clearance** once paired with the 200 Hz-synchronized control loop.

---

## Target B — `ball_steer_fp32` (`920 B` `.rodata`, PROMOTED)

### 1. Held-Out MuJoCo (`12` Disjoint Unseen Elastic/Ribbed Courses + `4` Unseen `dt = 0.001 s` Courses)

| Evaluation Split | Policy | Mean Score | Min Score | Survival | Full Surv | `v_mae` | `w_mae` | `yaw_mae` | Max Tilt |
|---|---|---:|---:|---:|---:|---:|---:|---:|---:|
| Held-out `dt = 0.002 s` (`12` courses) | `BEFORE` (`main`) | 34.08 | 14.91 | 63.2% | 25.0% | 0.1156 m/s | 1.022 rad/s | 69.1° | 58.7° |
| Held-out `dt = 0.002 s` (`12` courses) | **`AFTER` (`M2` co-trained)** | **39.72 (+5.64)** | **19.65 (+4.74)** | **70.4% (+7.2 pp)** | **33.3% (+8.3 pp)** | **0.1125 m/s** | **0.879 rad/s** | **67.7°** | **54.9°** |
| Held-out `dt = 0.001 s` (`4` courses) | `BEFORE` (`main`) | 26.89 | 15.32 | 52.8% | 25.0% | 0.1212 m/s | 1.344 rad/s | 93.4° | 53.0° |
| Held-out `dt = 0.001 s` (`4` courses) | **`AFTER` (`M2` co-trained)** | **40.33 (+13.44)** | **29.38 (+14.06)** | **78.8% (+26.0 pp)** | **50.0% (+25.0 pp)** | **0.1115 m/s** | **1.044 rad/s** | **84.7°** | **40.5°** |

Per-course held-out MuJoCo (`dt = 0.002 s`):
- `crown_hold_disturb`: `30.17 → 31.84` (`yaw_mae: 68.6° → 61.0°`, `disp: 0.305 → 0.285 m`)
- `straight_transport_stop`: **`33.15 → 49.40 (+16.25)`** (`surv: 57.6% → 79.0%`, `full: 33.3% → 66.7%`, `fwd: +0.139 → +0.165 m`)
- `curve_turn_90`: **`26.24 → 32.46 (+6.22)`** (`surv: 49.9% → 65.8%`, `v_mae: 0.1097 → 0.1070 m/s`)
- `slalom_weave`: `46.76 → 45.18` (`full: 66.7%` maintained, `yaw_mae: 57.4° → 36.7°`)

### 2. Held-Out Gazebo Harmonic/DART (`seed = 42, 200`, Strictly Unseen During Training) — 3-Way Matched Ablation

Training used **only** Gazebo seeds `100, 101` (`Stage 1 MuJoCo DR` + `Stage 2 Dual-Engine ES Polish`). All held-out Gazebo results below are averaged across disjoint seeds `42, 200` (`8` episodes per ball size, `16` total per row):

| Variant | Weights | Gazebo Motor Mode & Cal | `600 mm` Score | `600 mm` Surv (`Full`) | `250 mm` Score | `250 mm` Surv (`Full`) | Overall Score | Overall Surv |
|---|---|---|---:|---:|---:|---:|---:|---:|
| **`M0_baseline_pid`** | Frozen `main` | `cmd_rad_s` (PID), no gyro-zero | 42.90 | 66.7% (`3/8`) | 21.99 | **46.3%** (`0/8`) | 32.45 | 56.5% |
| **`M1_raw_duty_gyro_zero`** | Frozen `main` | `cmd_duty` (raw) + causal gyro-zero | 48.57 (+5.67) | 80.6% (`3/8`) | 17.92 | 27.2% (`0/8`) | 33.24 (+0.79) | 53.9% |
| **`M2_sim2sim_cotrained` (`duty+gz`)** | **Co-trained (`920 B`)** | **`cmd_duty` (raw) + causal gyro-zero** | **63.51 (+20.61)** | **100.0% (`8/8`)** | 17.98 | 28.7% (`0/8`) | **40.75 (+8.30)** | 64.3% |
| **`M2_sim2sim_cotrained` (`pid`)** | **Co-trained (`920 B`)** | `cmd_rad_s` (PID), no gyro-zero | **59.57 (+16.67)** | **96.7% (`7/8`)** | **22.91 (+0.92)** | 37.9% (`0/8`) | **41.24 (+8.79)** | **67.3%** |

#### Detailed Per-Scenario Held-Out Gazebo Breakdown (`600 mm` In-Distribution Gym Ball, `seed = 42, 200`)

| Scenario | `M0` (`pid`) Surv / `sat` / `yaw_mae` | `M1` (`duty+gz`) Surv / `sat` / `yaw_mae` | **`M2` (`duty+gz`) Surv / `sat` / `yaw_mae`** | `M2` (`pid`) Surv / `sat` / `yaw_mae` |
|---|---|---|---|---|
| `gz_ball_hold` (`6.0 s`) | 84.8% / 20.6% / 33.7° | 98.4% / 8.9% / 7.2° | **100.0% / 0.5% / 9.7°** | **100.0% / 0.5% / 3.1°** |
| `gz_ball_straight_steer` (`7.0 s`) | 40.9% / 35.5% / 20.9° | 75.5% / 22.6% / 14.4° | **100.0% / 0.0% / 5.5°** | **100.0% / 0.3% / 14.4°** |
| `gz_ball_curved_steer` (`7.0 s`) | 41.0% / 38.2% / 41.4° | 53.3% / 44.1% / 41.2° | **100.0% / 0.6% / 26.8°** | 86.8% / 3.6% / 26.5° |
| `gz_ball_terrain_5deg_bar` (`7.0 s`) | 100.0% / 0.0% / 85.9° | 95.2% / 19.8% / 82.2° | **100.0% / 0.0% / 10.9°** | **100.0% / 0.0% / 15.2°** |

#### Detailed Per-Scenario Held-Out Gazebo Breakdown (`250 mm` Rigid Small Sphere, `seed = 42, 200`)

| Scenario | `M0` (`pid`) Surv / `sat` / `yaw_mae` | `M1` (`duty+gz`) Surv / `sat` / `yaw_mae` | `M2` (`duty+gz`) Surv / `sat` / `yaw_mae` | `M2` (`pid`) Surv / `sat` / `yaw_mae` |
|---|---|---|---|---|
| `gz_ball_hold` (`6.0 s`) | 44.8% / 59.3% / 20.2° | 31.6% / 63.1% / 21.7° | 29.5% / **24.6%** / **7.9°** | 33.1% / **6.5%** / **1.9°** |
| `gz_ball_straight_steer` (`7.0 s`) | 47.2% / 57.8% / 28.0° | 23.9% / 60.7% / 12.8° | 27.9% / **11.8%** / **6.5°** | 42.8% / **5.0%** / **1.9°** |
| `gz_ball_curved_steer` (`7.0 s`) | 40.5% / 63.3% / 42.9° | 27.4% / 62.0% / 7.0° | 29.1% / **11.6%** / **6.2°** | 36.3% / **4.1%** / **10.1°** |
| `gz_ball_terrain_5deg_bar` (`7.0 s`) | 52.9% / 49.8% / 11.1° | 25.8% / 66.9% / 22.5° | 28.4% / **11.1%** / **7.2°** | 39.5% / **5.2%** / **3.2°** |

### 3. Attribution: Engineering Fixes (`M0 → M1`) vs. Dual-Engine Co-Training (`M1 → M2`)

- **Engineering fixes alone (`cmd_duty` + causal startup gyro-zero, `M0 → M1` with frozen `main` weights):**
  - Delivered **`+13.9 pp` survival (`66.7% → 80.6%`)** and **`+5.67` score (`42.90 → 48.57`)** on the in-distribution `600 mm` Gazebo sphere (`gz_ball_hold` jumped `84.8% → 98.4%`, `gz_ball_straight_steer` `40.9% → 75.5%`, `yaw_mae` dropped `33.7° → 7.2°` on hold).
  - On the `32×` lower-inertia rigid `250 mm` sphere, raw `cmd_duty` without co-training shortened survival (`46.3% → 27.2%`) because direct torque (`0.145 * duty`) has `1.59×` higher low-duty gain than MuJoCo's `low_duty_rpm` stand calibration (`220.11 / 350 = 0.629`), saturating the small rigid crown (`61–67%`), while still halving `v_mae` and `yaw_mae`.
- **Dual-engine co-training (`M1 → M2`):**
  - Delivered an additional **`+19.4 pp` survival (`80.6% → 100.0%`, `8/8` full survival!)** and **`+14.94` score (`48.57 → 63.51`)** on `600 mm` Gazebo, eliminating duty saturation (`22–44% → 0.0–0.6%`) and cutting `gz_ball_terrain` `yaw_mae` from `82.2°` down to `10.9°`.
  - Crucially, **`M2` generalized across motor modes**: even in Gazebo `cmd_rad_s` PID mode (without gyro-zero), `M2` jumped `600 mm` survival from `66.7% → 96.7%` (`7/8` full) and raised overall Gazebo score from `32.45 → 41.24 (+8.79)` while cutting `250 mm` saturation from `50–63%` down to `4.1–6.5%`.
  - Best of all, co-training against Gazebo's stiff-contact, low-lag, causal-crown regime **reduced MuJoCo train/held-out overfitting**, lifting MuJoCo held-out score by **`+5.64` (`34.08 → 39.72`)** and MuJoCo `dt = 0.001 s` convergence by **`+13.44` (`26.89 → 40.33`)**!
  - **Honest residual limitation:** On the out-of-distribution `250 mm` rigid point-contact sphere (`I = 0.0025 kg·m²`), neither `M1` nor `M2` sustained full `6–7 s` balance (`28.7%` duty / `37.9%` PID) due to DART's zero-patch rigid point contact on the unactuated lateral roll axis, though co-training eliminated saturation (`63% → 11%`) and stabilized yaw (`< 8°`).

---

## Target A — `wheelie_fp32` (`484 B <= 512 B` `.rodata`, HELD AT `main` WEIGHTS)

### Held-Out MuJoCo (`12` Unseen Episodes + `4` Unseen `dt = 0.001 s`) & Held-Out Gazebo (`seed = 42, 200, 201`)

| Engine / Mode | Scenario / Split | `BEFORE` (`main`, **Retained**) | `AFTER` (Co-Trained Candidate, Not Promoted) |
|---|---|---:|---:|
| MuJoCo Held-Out (`dt = 0.002 s`) | Stock composite (`9` eps) | **77.17** (`curb 3/3`, `jturn 3/3`, `0` slams) | 74.52 (`curb 3/3`, `jturn 3/3`, `0` slams) |
| MuJoCo Held-Out (`dt = 0.002 s`) | `stock_dynamic_wheelie` | `37.81` (`hov 0.473 s`, `band 0.371 s`, `slip 0.369 m/s`) | `36.42` (`hov 0.487 s`, `band 0.379 s`, `slip 0.435 m/s`) |
| MuJoCo Held-Out (`dt = 0.002 s`) | `stock_curb_hop` (`10/15/20 mm`) | **103.91** (`100% 3/3`, `0` slams) | 100.98 (`100% 3/3`, `0` slams) |
| MuJoCo Held-Out (`dt = 0.002 s`) | `stock_drift_jturn` | **89.79** (`100% 3/3`, `t180 = 0.77 s`, `err = 0.83°`) | 86.17 (`100% 3/3`, `t180 = 0.87 s`, `err = 1.20°`) |
| MuJoCo Held-Out (`dt = 0.002 s`) | Ballasted wheelie (`3` eps, `8 s`) | **106.95** (`100%` balance, `0` slams) | **106.95** (unchanged) |
| MuJoCo Held-Out (`dt = 0.001 s`) | Stock convergence (`3` eps) | 80.00 | **81.52 (+1.52)** |
| Gazebo Held-Out (`seed 42,200,201`) | **Overall (`pid` + `duty`, `12` eps)** | 50.35 (`0/12` slams, **`6/6` curb clear**) | **52.21 (+1.86)** (`0/12` slams, `5/6` curb clear) |
| Gazebo Held-Out (`cmd_rad_s` PID) | `gz_stock_dynamic_wheelie` | `hov 0.368 s`, `band 0.232 s`, `slip 0.604 m/s`, `0` slams | `hov 0.402 s`, **`band 0.317 s`**, `slip 0.630 m/s`, `0` slams |
| Gazebo Held-Out (`cmd_rad_s` PID) | `gz_stock_curb_hop_15mm` | `100% (3/3)`, `band 0.193 s`, `slip 0.717 m/s`, `0` slams | `100% (3/3)`, `band 0.181 s`, `slip 0.834 m/s`, `0` slams |
| Gazebo Held-Out (`cmd_duty` + gz) | `gz_stock_dynamic_wheelie` | `hov 0.357 s`, `band 0.249 s`, `slip 1.165 m/s`, `0` slams | `hov 0.397 s`, **`band 0.323 s`**, **`slip 0.931 m/s`**, `0` slams |
| Gazebo Held-Out (`cmd_duty` + gz) | `gz_stock_curb_hop_15mm` | **`100% (3/3)`**, `band 0.176 s`, `slip 1.141 m/s`, `0` slams | `66.7% (2/3)`, `band 0.113 s`, `slip 1.021 m/s`, `0` slams |

**Gate Decision:** Because the co-trained `wheelie_fp32` candidate regressed held-out MuJoCo `dt = 0.002 s` stock composite (`77.17 → 74.52`) and missed `1/3` held-out Gazebo raw-duty `15 mm` curb hops, the strict dual-engine gate **retained `main`'s proven `wheelie_fp32` weights** (while keeping the Gazebo-aligned `265–350 RPM` / `pid` actuator DR branch in [sim/mujoco/wheelie_acrobatics_train.py](../sim/mujoco/wheelie_acrobatics_train.py) and causal rest gyro-zero helper in [firmware/core/wheelie_fp32.py](../firmware/core/wheelie_fp32.py)).

---

## Reproducing

### 1. Rebuilding the Gazebo Motor Plugin Container

To pick up `/openmbot/{left,right}/cmd_duty` in the Gazebo container after merge, rebuild `localhost/openmbot-gazebo:motor` (or use an isolated tag such as `localhost/openmbot-gazebo:motor-duty` via `--image`):

```bash
# Build updated motor.cc plugin image (isolated tag or :motor after merge)
podman build -t localhost/openmbot-gazebo:motor-duty sim/gazebo
# After merge, rebuilding :motor picks up cmd_duty cleanly while keeping cmd_rad_s 100% unchanged:
# podman build -t localhost/openmbot-gazebo:motor sim/gazebo
```

### 2. Running Evaluation & Co-Training

```bash
# Host-CI unit tests (no Gazebo/Podman/MuJoCo required)
PYTHONPATH=. pytest -q tests/test_wheelie_fp32.py tests/test_ball_steer_fp32.py \
  tests/test_gazebo_ball_sim2sim.py tests/test_sim2sim_cotrain_control.py tests/test_ram_budget.py

# Run Gazebo Ball & Wheelie validation in raw-duty + causal gyro-zero mode (600 mm gym ball)
PYTHONPATH=. python3 -m sim.gazebo.ball_sim2sim \
  --image localhost/openmbot-gazebo:motor-duty \
  --motor-mode duty --gyro-zero --ball-radius 0.30 --ball-mass 1.30 --seed 42

# Full dual-engine BEFORE/AFTER co-training & held-out gate suite
PYTHONPATH=. python3 -m sim.gazebo.cotrain_control \
  --stage all --image localhost/openmbot-gazebo:motor-duty
```
