# Lag-Aware Local Path Tracking & Braking FP32 Residual Controller (Tier 1 #4)

> Simulation-only MuJoCo qualification; zero physical robot actuation. See [SECURITY.md](../SECURITY.md).

## Problem

OpenMBot's stock pure-pursuit / PD tracker ([openmbot/nav/control.py](../openmbot/nav/control.py)) computes `(v_pd, w_pd)` from instantaneous heading error, goal distance, and forward sonar clearance. Under realistic mBot2 Shield command-pipe latency (`140–250 ms`), variable floor friction (`0.24–1.05`), and tight `40 cm` doorways / post slaloms / sharp `90°` corridors, lag-unaware PD loses tracking precision and reacts late to upcoming curvature.

## Residual Architecture & Non-Bypassable Safety

[firmware/core/track_fp32.h](../firmware/core/track_fp32.h) (`S2_small_8h`: `10 → 8 → 2`, **106 FP32 parameters = 424 B `.rodata`**, **0 B static internal DRAM**, zero heap) wraps classical `(v_base, w_base)` as a zero-centered residual:

- **Inputs (10)**: normalized goal distance, `sin(herr)`, `cos(herr)`, next-segment lookahead `sin(nherr)`, signed cross-track error `cte`, measured linear/angular speeds `(v_meas, w_meas)`, instantaneous actuator lag residuals `(prev_v - v_meas, prev_w - w_meas)`, and normalized forward sonar range.
- **Residual output**: `v = clamp(v_base * (0.35 + 1.30 * sigmoid(dv)), 0, v_max)` and `w = clamp(w_base + 0.75 * w_max * tanh(dw), -w_max, w_max)`.
- **Safety preservation**: deterministic `ControlLimits` speed bounds, slew-rate limits, and sonar stop-distance braking (`v * latency + v^2 / (2 * brake) <= front_range - stop_margin`) remain non-bypassable outside the residual kernel.
- **Python parity**: [openmbot/nav/control.py](../openmbot/nav/control.py) provides `LagAwareTrackFP32` and `WaypointController(..., use_fp32_residual=True)` matching `track_fp32.h` to `< 1e-5`.

## 3D MuJoCo Disjoint Held-Out Results

Evaluated by [sim/mujoco/track_control_train.py](../sim/mujoco/track_control_train.py) across **12 disjoint held-out courses** (`doorway_sbend`, `post_slalom`, `sharp_90`, `fast_stop`) with randomized `140–250 ms` shield lag, `0.24–1.05` floor friction, and `0.80–1.22` motor torque scale:

| Controller | Params / Flash | Held-Out Score | Reach Rate | Mean Time | Mean CTE | Collisions | Max Nose Dip |
|---|---:|---:|---:|---:|---:|---:|---:|
| `T0_classical_PD` | 0 / 0 B | 104.34 | 100.0% | 6.92 s | 1.71 cm | 0/12 | 0.5° |
| `S0_linear_22p` | 22 / 88 B | 106.13 | 100.0% | 6.60 s | 1.33 cm | 0/12 | 0.4° |
| `T1_teacher_12h` | 158 / 632 B | 106.38 | 100.0% | 6.61 s | 1.25 cm | 0/12 | 0.4° |
| `S1_tiny_6h` | 80 / 320 B | 106.47 | 100.0% | 6.60 s | 1.24 cm | 0/12 | 0.4° |
| **`S2_small_8h` (shipped)** | **106 / 424 B** | **106.56 (+2.22)** | **100.0%** | **6.50 s (-6.1%)** | **1.31 cm (-23.4%)** | **0/12** | **0.4°** |

### Timestep Convergence (`dt = 0.001 s`, 4 unseen courses)

- `T0_classical_PD`: `score = 104.92`, `CTE = 1.65 cm`, `0` collisions.
- **`S2_small_8h`**: **`score = 107.01`**, **`CTE = 1.33 cm (-19.4%)`**, **`0` collisions**.

## Reproducing

```bash
PYTHONPATH=. python3 sim/mujoco/track_control_train.py --gens 12 --pop 16 --export-h firmware/core/track_fp32.h
pytest tests/test_track_fp32.py tests/test_sim_nav.py tests/test_ram_budget.py
```
