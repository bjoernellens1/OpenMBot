# Tier 1 Sensor-Fused Ball Balancing & Steering FP32 Residual Policy

> Simulation-only MuJoCo qualification; zero physical robot actuation. See [SECURITY.md](../SECURITY.md).

## Problem & Physical Plant

Steering a stock mBot2 atop a freely rolling compliant, body-fixed ribbed inflatable ball combines inverted-pendulum balance, non-minimum-phase velocity/yaw coupling, asymmetric geared-DC motor dynamics, and realistic `120–200 ms` shield command-pipe lag. Naive lag-unaware classical steering (`BS1`) excites roll/pitch oscillations under high shield lag and membrane bounce, degrading survival compared to balance-only stabilization (`BS0`).

[sim/mujoco/ball_steer_fusion.py](../sim/mujoco/ball_steer_fusion.py) reuses the full coupled 5-mode elastic membrane and body-fixed ribbed sphere physics ([ball_elastic.py](../sim/mujoco/ball_elastic.py), [ball_surface.py](../sim/mujoco/ball_surface.py), [ball_release.py](../sim/mujoco/ball_release.py), [ball_randomization.py](../sim/mujoco/ball_randomization.py)) with strictly stock onboard sensors and **zero privileged ground truth** reaching any policy:

- **200 Hz noisy IMU** (at `IMU_XYZ`): roll, pitch, 3-axis gyro `(gx, gy, gz)`, body linear acceleration `(ax, ay)`, and vertical bounce/contact-unloading acceleration `az_centered`.
- **50 Hz 1°-quantized wheel encoders**: wheel mean/diff angular rates `(wm, wd)` and causal onboard dead-reckoning odometry.
- **4-spot downward quad reflectance bar at `QUAD_X = +94 mm`**: real MuJoCo raycasts onto the curved ball surface converted through an inverse-square optical reflectance + ADC noise model into front crown curvature dropoff (`quad_drop_front`) and lateral crown asymmetry (`quad_lr_asym`).
- **Reused Tier 1 causal primitives**:
  - `TractionStateTracker` ([firmware/core/traction_fp32.py](../firmware/core/traction_fp32.py)): `a_wheel_ema - a_imu_x`, `v_slip_est`, and `yaw_slip = w_enc_z - gyro_z`.
  - Lag-aware residual formulation ([firmware/core/track_fp32.h](../firmware/core/track_fp32.h)): `(prev_cmd - meas)` common/diff actuator lag residuals wrapping the inner 50 Hz balance + classical steering base.
  - Compact zero-heap FP32 MLP inference ([firmware/core/explore_policy_fp32.py](../firmware/core/explore_policy_fp32.py)) with strict C99 fail-closed bounds (`<= 0.23` stock duty cap).

## Exported Firmware Artifacts

- **C99 header**: [firmware/core/ball_steer_fp32.h](../firmware/core/ball_steer_fp32.h) — `16 → 12 → 2` (`230` FP32 parameters = **920 B `.rodata`**, **0 B static internal DRAM**, zero heap, strict `-std=c99 -O2 -Wall -Wextra -Werror -Wshadow -Wconversion -Wdouble-promotion -Wvla` warning-clean, **198.5 ns** host inference latency, fail-closed `(0.0f, 0.0f)` on NaN/Inf).
- **MicroPython-safe mirror**: [firmware/core/ball_steer_fp32.py](../firmware/core/ball_steer_fp32.py) — zero NumPy, matches `ball_steer_fp32.h` to `< 1e-5` (`BallSteerFP32` + stateful 50 Hz `BallSteerTier1Fusion`).

## 3D MuJoCo Disjoint Held-Out Ablation (12 Unseen Courses)

Trained on **20 courses** (`train` split) and evaluated on **12 disjoint unseen courses** (`held_out_instances` + `held_out_releases` splits, randomized ball inflation pressure/stiffness/diameter/friction/ribs/release/motor gains and `120–200 ms` shield lag) across 4 course regimes:

1. `crown_hold_disturb`: survive release + two `0.48–0.75 N` forward/lateral pushes while holding near origin.
2. `straight_transport_stop`: roll ball `0.80 m` forward and brake smoothly to a stop.
3. `curve_turn_90`: roll and steer ball through a `±90°` turn.
4. `slalom_weave`: S-curve ball steering through alternating left/right heading shifts.

| Controller | Architecture / Flash | Held-Out Score | Survival | Full-Course Surv | `v_mae` (m/s) | `w_mae` (rad/s) | `yaw_mae` (°) |
|---|---:|---:|---:|---:|---:|---:|---:|
| `BS0_balance_only` | 0p / 0 B | 29.97 | 55.1% | 8.3% | 0.1253 | 0.953 | 71.4° |
| `BS1_classical_steer` | 0p / 0 B | 26.00 | 49.9% | 0.0% | 0.1245 | 1.020 | 68.6° |
| `BS2_fp32_imu_enc` | `12→10→2` (152p / 608 B) | 31.88 | 57.5% | 16.7% | 0.1196 | 1.033 | 66.0° |
| **`BS3_fp32_tier1_fused` (shipped)** | **`16→12→2` (230p / 920 B)** | **34.08 (+8.08 vs BS1, +2.20 vs BS2)** | **63.2%** | **25.0%** | **0.1156** | **1.022** | **69.1°** |

### Per-Course Held-Out Breakdown (`score / survival`)

| Course Kind (3 unseen each) | `BS0_balance_only` | `BS1_classical_steer` | `BS2_fp32_imu_enc` | **`BS3_fp32_tier1_fused`** |
|---|---:|---:|---:|---:|
| `crown_hold_disturb` | 25.23 / 45.9% | 28.22 / 56.1% | 31.33 / 57.5% | **30.17 / 58.9%** |
| `straight_transport_stop` | 32.82 / 58.1% | 18.07 / 34.7% | 32.01 / 57.2% | **33.15 / 57.6%** |
| `curve_turn_90` | 21.73 / 37.3% | 18.91 / 32.9% | 20.72 / 38.3% | **26.24 / 49.9%** |
| `slalom_weave` | 40.09 / 79.1% | 38.77 / 75.6% | 43.48 / 76.9% | **46.76 / 86.4%** (66.7% full) |

The largest gains from Tier 1 fusion appear on dynamic steering courses (`curve_turn_90`: `+11.6 pp` survival / `+5.52` score over `BS2`; `slalom_weave`: `+9.5 pp` survival / `2×` full-course survival over `BS2`), driven by `TractionStateTracker` wheel-slip (`a_wheel_ema - a_imu_x`, `v_slip_est`), differential lag residual (`lag_res_diff`), and downward quad crown dropoff (`quad_drop_front`).

### Timestep Convergence (`dt = 0.001 s`, 4 Unseen Courses)

| Controller | `dt=0.001 s` Score | Survival | Full-Course Surv | `v_mae` (m/s) |
|---|---:|---:|---:|---:|
| `BS0_balance_only` | 24.76 | 49.5% | 0.0% | 0.1320 |
| `BS1_classical_steer` | 21.85 | 44.7% | 0.0% | 0.1331 |
| `BS2_fp32_imu_enc` | 23.22 | 48.8% | 0.0% | 0.1326 |
| **`BS3_fp32_tier1_fused`** | **26.89 (+5.04 vs BS1, +3.67 vs BS2)** | **52.8%** | **25.0%** | **0.1212** |

## Reproducing

```bash
PYTHONPATH=. python3 sim/mujoco/ball_steer_fusion.py \
  --workers 10 --gens 12 --pop 14 --sigma 0.16 \
  --export-h firmware/core/ball_steer_fp32.h \
  --export-py firmware/core/ball_steer_fp32.py \
  --out /tmp/ball_steer_fusion_r1.json

PYTHONPATH=. pytest -q tests/test_ball_steer_fp32.py tests/test_ram_budget.py
```
