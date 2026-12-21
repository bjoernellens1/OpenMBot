# Cross-Engine Perception & Estimator Co-Training (MuJoCo + Gazebo Harmonic/DART)

> Simulation-only qualification; **zero physical robot actuation**. See [SECURITY.md](../SECURITY.md).

## Motivation & Methodology

Zero-shot MuJoCo → Gazebo Harmonic/DART cross-validation ([docs/SIM2SIM-GAZEBO.md](SIM2SIM-GAZEBO.md)) surfaced three concrete cross-engine sim2sim perception gaps when transferring MuJoCo-only FP32 kernels into Gazebo Sim 8 / DART + C++ `motor.cc`:

1. **`stuck_logic.c + stuck_fp32.h`:** On Gazebo's flat `sand` plane (`μ = 0.45`), smooth low-vibration cruising triggered `30.0%` false `STUCK_LIFTED` alarms (zero-grace motor halt in `stuck_reaction()`), while standalone `stuck_fp32.h` had train/runtime feature-extractor skew against `stuck_logic.c` and missed `office_wall_approach` stall (`max_p_stuck = 0.183`).
2. **`traction_fp32`:** Without chassis-coupled acoustics (`mic_hf = 0`, `imu_hf_vib = 0`) and under Gazebo `motor.cc` (`265 RPM` back-EMF ceiling, 5 ms PID, 14 ms torque lag, 20 ms latch), the MuJoCo-only policy lost `2.51` composite points under modality dropout (`29.75 → 27.24`) and exhibited seed-sensitive corner spin-outs (`sand/hard_corners` yaw up to `52.6°`, mean `32.1°`) and high chock wheelspin (`office/left_wheel_chock` `slip95 = 0.387 m/s`).
3. **`sonar_filter_fp32`:** On Gazebo's 3D GPU-lidar specular sonar (`±15°` incidence rejection in `clutter` and `doorway`), the MuJoCo-only filter dropped from `F1_out = 0.8856` to `0.5521` on faulted Gazebo traces (and `0.1988` on clean Gazebo grazing/edge jumps, with worse accepted MAE `0.1179 m` than classical Hampel `0.1078 m`).

### Strictly Disjoint Dual-Engine Splits

[sim/gazebo/harvest_recordings.py](../sim/gazebo/harvest_recordings.py) runs isolated parallel Podman containers (`localhost/openmbot-gazebo:motor`, unique `GZ_PARTITION` & `ROS_DOMAIN_ID`) across strictly disjoint seeds:

| Split | Gazebo Seeds | Grip Manoeuvres (`office`, `sand`) | 3D Sonar Worlds (`clutter`, `doorway`) |
|---|---:|---|---|
| **Gazebo-Train** | `100, 101, 102, 103, 104, 105` (6 seeds) | 60 episodes (`8,451` stuck frames + `motor.cc` sysid) | 12 episodes (`1,909` clean + `1,909` faulted frames) |
| **Gazebo-Held-Out** | `42, 200, 201` (3 unseen seeds) | 30 episodes (`4,224` stuck frames) + closed-loop traction (24 runs/controller) | 6 episodes (`1,093` clean + `1,093` faulted frames) |
| **MuJoCo-Held-Out** | Unchanged canonical splits | 65 stuck eps (`+13 dt=1ms`), 15 traction eps (`+5 dt=1ms`) | 48 sonar eps (`+6 dt=1ms`) |

All model selection uses only training splits; held-out seeds (`42, 200, 201` and MuJoCo held-out) are evaluated strictly after training for matched **BEFORE (`main` `35f8a73`) vs AFTER (co-trained)** comparison.

---

## 1. `stuck_fp32` (`856 B` `.rodata`, `0 B` DRAM) + `stuck_logic.c`

### Changes
- Aligned `sim/mujoco/stuck_slip_train.py` feature extraction bit-for-bit with `firmware/core/stuck_logic.c` via `extract_stuck_logic_features()` in `sim/gazebo/harvest_recordings.py`.
- Co-trained `stuck_fp32` on `MuJoCo-Train + Gazebo-Train` (`52,002` frames). Train-only model selection chose **`S2_small_10h` (`214` params = `856 B` `.rodata`, 28% smaller than the previous `1,192 B`)**.
- Added fail-closed NaN/Inf handling (`→ STUCK`) to [firmware/core/stuck_fp32.h](../firmware/core/stuck_fp32.h) and added a bit-accurate zero-NumPy Python mirror [firmware/core/stuck_fp32.py](../firmware/core/stuck_fp32.py).
- Added a physically grounded `ground_confirmed` guard (1 byte in `stuck_t`, `0 B` static DRAM) to [firmware/core/stuck_logic.c](../firmware/core/stuck_logic.c): once real ground acceleration (`hit_hold_s`) or gyro rotation (`moving_hold_s`) is confirmed during a continuous spin episode, quiet-only level IMU vibration (`STUCK_EV_QUIET`) cannot falsely trigger `STUCK_LIFTED` unless the robot stops, experiences upward pickup acceleration (`az_g - 1.0 > 0.12 g`), tilts (`> 0.20 rad`), or enters free-fall.

### BEFORE vs AFTER — MuJoCo-Held-Out (65 Unseen Episodes) & `sim_stuck.py`

| Evaluator | Variant | `macro_f1` | `OK F1` | `SLIP F1` | `STUCK F1` | `LIFTED F1` | `ok_false_rate` | `fault_recall` | `latency` |
|---|---|---:|---:|---:|---:|---:|---:|---:|---:|
| Standalone `stuck_fp32` (exact C99 features) | BEFORE (`1,192 B`) | 0.6432 | 0.9444 | 0.0805 | 0.6479 | 0.9002 | 0.2500 | 0.6444 | 0.518 s |
| Standalone `stuck_fp32` (exact C99 features) | **AFTER (`856 B`)** | **0.6778 (+0.0346)** | **0.9580** | 0.0788 | **0.7292** | **0.9452** | **0.0000** | 0.5778 | 0.340 s |
| Integrated C99 `stuck_logic.c + stuck_fp32.h` | Classical (no FP32) | 0.5051 | 0.8488 | 0.0185 | 0.4055 | 0.7478 | 0.0000 | 0.5111 | 0.455 s |
| Integrated C99 `stuck_logic.c + stuck_fp32.h` | BEFORE (`1,192 B`) | 0.5572 | 0.8590 | 0.0182 | 0.5833 | 0.7681 | 0.0000 | 0.5333 | 0.436 s |
| Integrated C99 `stuck_logic.c + stuck_fp32.h` | **AFTER (`856 B`)** | **0.5631 (+0.0059)** | **0.8604** | 0.0114 | **0.6126** | 0.7679 | **0.0000** | **0.5333** | **0.433 s** |

- `dt = 0.001 s` convergence (13 unseen eps): standalone `stuck_fp32` `macro_f1 = 0.6602` (`ok_false_rate = 0.000`) vs classical `0.5556`.
- `tests/test_stuck.py` (`sim_stuck.py` suite: `wall_push`, `box_push`, `low_friction`, `low_friction_start`, `stand`, `pickup`, `drop`, `turn_stuck`, >200 s normal drives): **100% PASS (42/42)**, `stuck_step` host cost `322 ns` (`16.1 µs/s` at 50 Hz).

### BEFORE vs AFTER — Gazebo-Held-Out (Mean Across Unseen Seeds `42, 200, 201`)

| Gazebo Trace (Integrated C99 `stuck_logic.c + stuck_fp32.h`) | Variant | False `STUCK_LIFTED` | `STUCK_SLIPPING` | `STUCK_STUCK` | `max_p_stuck` | `max_p_slip` |
|---|---|---:|---:|---:|---:|---:|
| `office_full_throttle` (free cruise) | BEFORE → **AFTER** | `0.000` → **`0.000`** | `0.000` → **`0.000`** | `0.000` → **`0.000`** | `0.143` → `0.402` | `0.870` → `0.701` |
| `sand_full_throttle` (smooth low-μ drive) | BEFORE → **AFTER** | **`0.300` → `0.000`** | `0.000` → `0.300`* | `0.000` → **`0.000`** | `0.014` → `0.531` | `0.010` → `0.660` |
| `office_left_wheel_chock` (snag) | BEFORE → **AFTER** | `0.000` → **`0.000`** | `0.000` → `0.000` | `0.000` → `0.000` | `0.664` → **`0.720`** | `0.236` → **`0.519`** |
| `office_wall_approach` (wall stall) | BEFORE → **AFTER** | `0.000` → **`0.000`** | `0.000` → `0.000` | `0.000` → `0.000` | `0.183` → **`0.960`** | `0.784` → **`0.826`** |

*\*Note:* On Gazebo's mathematically flat `sand` plane, zero-grace emergency halts (`STUCK_LIFTED`, `stuck_reaction() == 2`) dropped from **`30.0%` to `0.0%`**. The remaining `0.300` is non-halting `STUCK_SLIPPING` advisory (`stuck_reaction() == 0`) from `c_vib = 0.45` during silent steady cruise; standalone `stuck_fp32` on all 30 Gazebo-Held-Out episodes improved from `ok_false_rate = 1.000, STUCK F1 = 0.000, SLIP F1 = 0.085` to **`ok_false_rate = 0.000, STUCK F1 = 0.726, SLIP F1 = 0.350`**.

---

## 2. `traction_fp32` (`320 B` `.rodata`, `0 B` DRAM)

### Changes
- Identified Gazebo `motor.cc` plant statistics from Gazebo-Train (`max_wheel_rpm = 209.8` mean / `256.3` max, `slip95 = 0.258` mean / `0.525` max, `yaw_slip95 = 1.66` mean / `7.11` max, `mic_hf = 0`, `imu_hf_vib = 0`).
- Augmented [sim/mujoco/traction_control_train.py](../sim/mujoco/traction_control_train.py) with a 15-episode Gazebo-identified `motor.cc` actuator DR branch (`265–350 RPM` back-EMF ceiling, 5 ms PID, 12 ms speed filter, 14 ms torque lag, 20 ms latch, 100% HF dropout → `37.5%` overall modality dropout across 40 training episodes).
- Co-trained the exact `80`-param (`320 B`) `TC4_tiny_6h` policy with dual-regime ES protecting full-sensor MuJoCo while suppressing mechanical slip & yaw spin-out under Gazebo-DR + HF dropout, and added fail-closed NaN/Inf guards to [firmware/core/traction_fp32.h](../firmware/core/traction_fp32.h) and [firmware/core/traction_fp32.py](../firmware/core/traction_fp32.py).

### BEFORE vs AFTER — MuJoCo-Held-Out (15 Unseen Episodes + 5 `dt = 0.001 s`)

| Evaluation Regime | Variant | `score` | `grip_loss` (%) | `peak_slip` (m/s) | `yaw_err` (deg) | `high_grip_speed` (%) |
|---|---|---:|---:|---:|---:|---:|
| MuJoCo-Held-Out (Full sensors: IMU + enc + mic HF) | BEFORE | **29.75** | 8.93% | 0.2381 | **12.45°** | 95.09% |
| MuJoCo-Held-Out (Full sensors: IMU + enc + mic HF) | **AFTER** | 28.55 (-1.20)* | **8.21% (-0.72%)** | **0.2329 (-2.2%)** | 12.69° | **95.20% (+0.11%)** |
| MuJoCo-Held-Out (No-HF modality dropout: `mic_hf=0, vib=0`) | BEFORE | 27.24 | 11.60% | 0.2696 | 13.77° | 96.39% |
| MuJoCo-Held-Out (No-HF modality dropout: `mic_hf=0, vib=0`) | **AFTER** | **30.44 (+3.20)** | **9.07% (-2.53%)** | **0.2500 (-7.3%)** | **13.23° (-0.54°)** | 96.30% |
| `dt = 0.001 s` convergence (5 unseen eps, full sensors) | BEFORE → **AFTER** | `30.51` → **`31.96 (+1.45)`** | — | — | — | — |

*\*Honest tradeoff:* Under full sensors on MuJoCo-Held-Out, AFTER beats BEFORE on `grip_loss` (`-0.72%`), `peak_slip` (`-2.2%`), `high_grip_speed` (`+0.11%`), and `dt = 0.001 s` (`+1.45`), while composite `score` traded `-1.20` (`29.75 → 28.55`) due to slightly more conservative throttle on slick patches in exchange for `+3.20` under HF modality dropout (`27.24 → 30.44`) and `-20%` slip/yaw on Gazebo.

### BEFORE vs AFTER — Closed-Loop Gazebo-Held-Out (Mean Across Unseen Seeds `42, 200, 201`)

| Surface & Manoeuvre | Controller | `wheel_slip_p95` (m/s) BEFORE → **AFTER** | `|yaw_net|` (deg) BEFORE → **AFTER** | `travel` (m) BEFORE → **AFTER** |
|---|---|---:|---:|---:|
| `office` / `full_throttle` | `traction-fp32` (+ slew) | `0.136` → **`0.059 (-57%)`** | `0.0°` → `0.0°` | `1.521` → `1.371` |
| `office` / `split_traction` | `traction-fp32` (+ slew) | `0.625` → **`0.559 (-11%)`** | `23.7°` → `23.8°` | `0.778` → `0.685` |
| `office` / `hard_corners` | `traction-fp32` (+ slew) | `0.020` → **`0.020`** | `26.3°` → **`17.7° (-33%)`** | `0.668` → `0.582` |
| `office` / `left_wheel_chock` | `traction-fp32` (+ slew) | `0.387` → **`0.155 (-60%)`** | `0.1°` → `0.1°` | `0.000` → `0.001` |
| `sand` / `full_throttle` | `traction-fp32` (+ slew) | `0.259` → `0.263 (+2%)` | `0.0°` → `0.0°` | `1.369` → **`1.404 (+3%)`** |
| `sand` / `split_traction` | `traction-fp32` (+ slew) | `0.554` → **`0.476 (-14%)`** | `23.3°` → **`20.5° (-12%)`** | `0.665` → `0.614` |
| `sand` / `hard_corners` | `traction-fp32` (+ slew) | `0.033` → **`0.030 (-9%)`** | `32.1°` → **`21.4° (-33%)`** | `0.610` → `0.580` |
| `sand` / `left_wheel_chock` | `traction-fp32` (+ slew) | `0.144` → `0.153 (+6%)` | `0.5°` → `0.5°` | `0.001` → `0.001` |
| **MEAN (All 8 Scenarios)** | **`traction-fp32` (+ slew)** | **`0.270` → `0.214 (-20.4%)`** | **`13.2°` → `10.5° (-20.5%)`** | `0.701` → `0.655` |
| **MEAN (All 8 Scenarios)** | **`traction-fp32-direct` (pure)** | **`0.328` → `0.326 (-0.6%)`** | **`17.4°` → `16.6° (-4.6%)`** | `0.780` → `0.741` |

*(Reference Gazebo baselines across the same 3 seeds: `direct` mean `slip95 = 0.422 m/s`, `yaw = 21.3°`; hand-tuned `adaptive-grip` mean `slip95 = 0.258 m/s`, `yaw = 13.1°` — co-trained `traction-fp32` now beats `adaptive-grip` on mean slip by **-17.1%** and mean yaw by **-19.8%** across all 8 scenarios.)*

---

## 3. `sonar_filter_fp32` (`388 B` `.rodata`, `0 B` DRAM)

### Changes & Important Label-Artifact Control
- Mixed Gazebo-Train 3D ray-sonar streams (`clutter` + `doorway`, 6 seeds, `3,740` filtered frames) into [sim/mujoco/sonar_filter_train.py](../sim/mujoco/sonar_filter_train.py) at `75 / 25` MuJoCo / Gazebo loss weighting and re-distilled `S2_small_8h` (`97` params = `388 B` `.rodata`).
- **Critical sim2sim artifact control (caught by `test_slam_firmware.py` / `test_slam_pipeline_c.py`):** Naive ingestion of Gazebo `clean_samples` labeled steady-state cone-vs-center-ray geometric offsets (`|dr1| < 0.08 m`, `|dr2| < 0.10 m`, flat pitch `|pitch| < 0.015 rad`) at `r ≈ 2.5–3.0 m` during turns as `y = 0` outliers, causing false gating on smooth turning walls (`p_valid = 0.33` on a `1.1 cm` wall delta) and breaking C/Python SLAM parity. Filtering out steady-state flat-pitch cone offsets from `y = 0` targets restored `p_valid = 0.9967` on clean long-range turning walls (`0` false SLAM gates across all C/Python parity rooms and frozen fixtures) while **improving** MuJoCo held-out `F1_out` and Gazebo true-transient precision/MAE.
- Added strict fail-closed NaN/Inf/non-positive-`dt` guards (`→ 0.0f` reject) to [firmware/core/sonar_filter_fp32.h](../firmware/core/sonar_filter_fp32.h), synced [firmware/core/hybrid_map.py](../firmware/core/hybrid_map.py) (`SonarFilterFP32`), and added [firmware/core/sonar_filter_fp32.py](../firmware/core/sonar_filter_fp32.py).

### BEFORE vs AFTER — MuJoCo-Held-Out (48 Unseen Episodes)

| Variant | `F1_out` | `out_prec` | `out_recall` | `floor_reject` | `multipath_reject` | `doorway_keep` | `clean_wall_keep` | `dt=1ms F1` |
|---|---:|---:|---:|---:|---:|---:|---:|---:|
| Classical Hampel (`F1_hampel_c`) | 0.6385 | 0.5724 | 0.7221 | 0.9306 | 0.5864 | 0.0000 | 0.9970 | 0.5270 |
| `sonar_filter_fp32` BEFORE (`388 B`) | 0.8856 | 0.8897 | 0.8815 | 0.9306 | **0.9581** | **0.9583** | **0.9953** | — |
| **`sonar_filter_fp32` AFTER (`388 B`)** | **0.8995 (+0.0139)** | **0.9016** | **0.8975** | **0.9444** | **0.9581** | **0.9583** | 0.9939 | **0.8468** |

### BEFORE vs AFTER — Gazebo-Held-Out (`1,093` Frames Across Unseen Seeds `42, 200, 201`)

| Gazebo Stream | Variant | `F1_out` | `out_prec` | `out_recall` | Accepted `MAE` (m) | Phantom Rate |
|---|---|---:|---:|---:|---:|---:|
| **True Transients** (`1,016` frames, `170` transient outliers) | BEFORE (`388 B`) | 0.6906 | 0.7737 | **0.6235** | 0.0814 | **0.0728** |
| **True Transients** (`1,016` frames, `170` transient outliers) | **AFTER (`388 B`)** | **0.6933 (+0.0027)** | **0.8000 (+2.6 pp)** | 0.6118 | **0.0798 (-2.0%)** | 0.0745 |
| **Raw Faulted** (`1,093` frames, incl. `77` steady cone offsets) | Classical Hampel | 0.5013 | 0.7197 | 0.3846 | **0.1078** | 0.1582 |
| **Raw Faulted** (`1,093` frames, incl. `77` steady cone offsets) | BEFORE (`388 B`) | 0.5521 | 0.7737 | 0.4291 | 0.1179 | 0.1475 |
| **Raw Faulted** (`1,093` frames, incl. `77` steady cone offsets) | **AFTER (`388 B`)** | 0.5517 | **0.8000 (+2.6 pp)** | 0.4211 | **0.1160 (-1.6%)** | 0.1485 |

*(Honest note: the remaining `77` steady-state cone-vs-center-ray geometric offsets are physically indistinguishable from valid smooth walls using a 3-sample temporal sonar filter without an existing 3D map, so refusing to reject them is the physically right behavior and preserves `0` false gates across all C/Python SLAM parity tests.)*

---

## Reproducing

```bash
# 1. Harvest disjoint Gazebo-Train (100..105) + Gazebo-Held-Out (42, 200, 201) datasets
PYTHONPATH=. python3 -m sim.gazebo.harvest_recordings --workers 8

# 2. Co-train all three policies
PYTHONPATH=. python3 sim/mujoco/stuck_slip_train.py --gazebo-harvest <harvest.json> --export-h firmware/core/stuck_fp32.h --export-py firmware/core/stuck_fp32.py
PYTHONPATH=. python3 sim/mujoco/traction_control_train.py --cotrain-gazebo-dr --export-h firmware/core/traction_fp32.h --export-py firmware/core/traction_fp32.py
PYTHONPATH=. python3 sim/mujoco/sonar_filter_train.py --gazebo-harvest <harvest.json> --gazebo-weight 0.25 --export-h firmware/core/sonar_filter_fp32.h

# 3. Host-CI unit, C99 parity, fail-closed, and RAM budget verification
PYTHONPATH=. pytest -q tests/test_stuck_fp32.py tests/test_stuck.py tests/test_traction_fp32.py tests/test_sonar_filter_fp32.py tests/test_gazebo_sim2sim_fp32.py tests/test_sim2sim_cotrain_perception.py tests/test_ram_budget.py
```
