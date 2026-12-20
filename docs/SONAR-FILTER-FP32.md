# Sonar Outlier / Floor-Echo / Multipath FP32 Confidence Filter (Tier 1 #5)

> Simulation-only MuJoCo qualification; zero physical robot actuation. See [SECURITY.md](../SECURITY.md).

## Problem

Stock mBot2 ultrasonic sonar suffers from three distinct false-echo modes during autonomous driving:
1. **Hard-brake nose-dip floor echoes** at pitch dips (`-1.2°` to `-2.9°`) below the hard `3°` IMU tilt gate.
2. **Oblique-wall specular multipath spikes** (`1.4×–2.3×` double bounces) along smooth walls.
3. **Isolated acoustic crosstalk glitches** uncorrelated with robot motion.

Meanwhile, the previous fixed 3-point Hampel spike gate in [firmware/core/slam/slam_pipeline.c](../firmware/core/slam/slam_pipeline.c) rejected **100% of legitimate doorway step transitions** during sweeps/turns while missing **41% of oblique multipath spikes**.

## Architecture & Integration

[firmware/core/sonar_filter_fp32.h](../firmware/core/sonar_filter_fp32.h) (`S2_small_8h`: `10 → 8 → 1`, **97 FP32 parameters = 388 B `.rodata`**, **0 B static internal DRAM**, strict C99 warning-clean) outputs a calibrated echo-validity probability `p_valid ∈ [0, 1]` from 10 causal zero-heap features:
- `r`, `r - r_prev`, `r - r_prev2`, `|r_prev - r_prev2|`, kinematic residual `(r - r_prev) + v_fwd * dt`, `pitch`, `|roll|`, `dpitch/dt`, `|dyaw/dt|`, and floor-ray grazing ratio `r * max(0, -pitch + 0.015) / 0.044`.

Integrated in two places while preserving all deterministic EKF math and hazard-cell invariants:
- [firmware/core/slam/slam_pipeline.c](../firmware/core/slam/slam_pipeline.c): replaces the brittle Hampel gate in forward cruising while preserving hard range/jolt/`3°` tilt/floor-reject guards and full C-vs-Python EKF parity.
- [firmware/core/hybrid_map.py](../firmware/core/hybrid_map.py): bit-accurate `SonarFilterFP32` mirror filters outliers before ray carving or occupancy stamping (`CELL_HAZARD` immunity preserved).

## 3D MuJoCo Disjoint Held-Out Results

Evaluated by [sim/mujoco/sonar_filter_train.py](../sim/mujoco/sonar_filter_train.py) across **48 disjoint held-out episodes** (`4,224` echoes, `439` physical outliers across 6 regimes):

| Filter | Params / Flash | Outlier F1 | Outlier Recall | Floor Reject | Multipath Reject | Doorway Keep | Clean Wall Keep | Balanced Acc |
|---|---:|---:|---:|---:|---:|---:|---:|---:|
| `F0_raw_3deg` | 0 / 0 B | 0.1797 | 12.5% | 76.4% | 0.0% | 100.0% | 100.0% | 0.5471 |
| `F1_hampel_c` (prior C) | 0 / 0 B | 0.6385 | 72.2% | 93.1% | 58.6% | 0.0% | 99.7% | 0.8297 |
| `S0_linear_11p` | 11 / 44 B | 0.5734 | 47.1% | 44.4% | 66.5% | 75.0% | 99.8% | 0.7257 |
| `S1_tiny_6h` | 73 / 292 B | 0.8128 | 86.6% | 81.9% | 89.5% | 66.7% | 99.2% | 0.9175 |
| **`S2_small_8h` (shipped)** | **97 / 388 B** | **0.8856** | **88.1%** | **93.1%** | **95.8%** | **95.8%** | **99.5%** | **0.9344** |
| `T1_teacher_16h` | 193 / 772 B | 0.9151 | 92.0% | 97.2% | 94.2% | 100.0% | 99.5% | 0.9549 |

### Timestep Convergence (`dt = 0.001 s`, 6 unseen episodes)

- `F1_hampel_c`: `F1_out = 0.5270`, `doorway_keep = 0.0%`
- **`S2_small_8h`**: **`F1_out = 0.8073`**, **`floor_reject = 88.9%`**, **`doorway_keep = 100.0%`**

## Reproducing

```bash
PYTHONPATH=. python3 sim/mujoco/sonar_filter_train.py --export-h firmware/core/sonar_filter_fp32.h
PYTHONPATH=. pytest tests/test_sonar_filter_fp32.py tests/test_slam_pipeline_c.py tests/test_hybrid_map.py tests/test_ram_budget.py
```
