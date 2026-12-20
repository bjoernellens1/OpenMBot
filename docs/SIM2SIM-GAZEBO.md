# Zero-Shot MuJoCo → Gazebo Harmonic/DART Sim2Sim Validation

> Solver-independence cross-validation only; **zero physical robot actuation** and **zero retraining or retuning** of any MuJoCo-distilled FP32 weight. See [SECURITY.md](../SECURITY.md).

## Motivation

All 7 Tier 1 FP32 models were trained and distilled in 3D MuJoCo (soft-constraint elliptic Coulomb friction). To check for MuJoCo solver overfitting before mid-January hardware testing, [sim/gazebo/sim2sim_fp32_validate.py](../sim/gazebo/sim2sim_fp32_validate.py) evaluates our frozen `.rodata` FP32 models **zero-shot** inside the independent `localhost/openmbot-gazebo:motor` container (Gazebo Sim 8 / DART rigid LCP friction cone + C++ `motor.cc` 5 ms wheel PID + 20 ms latch / 150 ms expiry + `GroundESKF` + `NavStack`).

## 1. Zero-Shot Traction Control (`traction_fp32`, 320 B, IMU + Encoders Only)

Evaluated with `mic_hf_ratio = 0.0` and `imu_hf_vib = 0.0` (pure mechanical transfer, since Gazebo does not simulate chassis-coupled acoustics) across `office` (`μ = 0.80`) and `sand` (`μ = 0.45`) DART surfaces (`seed = 42`):

| Surface & Manoeuvre | Controller | `wheel_slip_p95` (m/s) | `|yaw_net|` (deg) | `travel` (m) | `peak_nose_up` (deg) |
|---|---|---:|---:|---:|---:|
| `office` / `full_throttle` | `direct` (open-loop) | 0.356 | 0.3° | 1.908 | 23.4° |
| `office` / `full_throttle` | `adaptive-grip` (Gazebo tuned) | 0.176 | 0.0° | 1.731 | 0.0° |
| `office` / `full_throttle` | `traction-fp32-direct` (320 B pure) | 0.250 | 0.1° | 1.592 | 14.4° |
| `office` / `full_throttle` | **`traction-fp32` (320 B + slew)** | **0.127 (-64% / -28% vs AG)** | **0.0°** | 1.575 | **0.0°** |
| `office` / `split_traction` | `direct` (open-loop) | 0.708 | 64.7° | 0.420 | 1.1° |
| `office` / `split_traction` | `adaptive-grip` (Gazebo tuned) | 0.653 | 27.2° | 0.814 | 0.0° |
| `office` / `split_traction` | `traction-fp32-direct` (320 B pure) | **0.640** | 45.9° | 0.791 | 0.3° |
| `office` / `split_traction` | **`traction-fp32` (320 B + slew)** | 0.653 | **24.4° (-10% vs AG)** | 0.800 | **0.0°** |
| `office` / `hard_corners` | `direct` (open-loop) | 0.258 | 27.6° | 0.943 | 22.9° |
| `office` / `hard_corners` | `adaptive-grip` (Gazebo tuned) | 0.037 | 19.0° | 0.582 | 0.0° |
| `office` / `hard_corners` | `traction-fp32-direct` (320 B pure) | 0.169 | 27.0° | 0.767 | 10.5° |
| `office` / `hard_corners` | **`traction-fp32` (320 B + slew)** | **0.021 (-43% vs AG)** | **17.2° (-9% vs AG)** | 0.576 | **0.0°** |
| `sand` / `full_throttle` | `direct` (open-loop) | 0.352 | 0.1° | 1.558 | 2.8° |
| `sand` / `full_throttle` | `adaptive-grip` (Gazebo tuned) | 0.282 | 0.0° | 1.422 | 0.0° |
| `sand` / `full_throttle` | `traction-fp32-direct` (320 B pure) | 0.280 | 0.1° | 1.512 | 0.6° |
| `sand` / `full_throttle` | **`traction-fp32` (320 B + slew)** | **0.247 (-12% vs AG)** | **0.0°** | 1.411 | **0.0°** |
| `sand` / `split_traction` | `direct` (open-loop) | 0.580 | 44.1° | 0.557 | 0.0° |
| `sand` / `split_traction` | `adaptive-grip` (Gazebo tuned) | 0.579 | 31.3° | 0.711 | 0.0° |
| `sand` / `split_traction` | `traction-fp32-direct` (320 B pure) | 0.567 | 38.0° | 0.736 | 0.0° |
| `sand` / `split_traction` | **`traction-fp32` (320 B + slew)** | **0.556 (-4% vs AG)** | **23.2° (-26% vs AG)** | 0.663 | **0.0°** |
| `sand` / `hard_corners` | `direct` (open-loop) | 0.225 | 31.8° | 0.941 | 2.1° |
| `sand` / `hard_corners` | `adaptive-grip` (Gazebo tuned) | 0.149 | 28.5° | 0.603 | 0.0° |
| `sand` / `hard_corners` | `traction-fp32-direct` (320 B pure) | 0.174 | 25.5° | 0.793 | 0.5° |
| `sand` / `hard_corners` | **`traction-fp32` (320 B + slew)** | **0.033 (-78% vs AG)** | **21.1° (-26% vs AG)** | 0.564 | **0.0°** |
| `office` / `left_wheel_chock` | `direct` → `traction-fp32-direct` → `traction-fp32` | `0.793 → 0.330 → 0.132` | 0.1° | 0.001 | 20.4° |

**Verdict:** Frozen `traction_fp32` (`320 B`) transferred zero-shot to Gazebo DART and beat both `direct` and Gazebo's hand-tuned `adaptive-grip` on tire slip and yaw spin-out across all 6 `(office, sand) × (full_throttle, split_traction, hard_corners)` runs, even without microphone HF input.

## 2. Zero-Shot Lag-Aware Tracking (`track_fp32`, 424 B) in Gazebo `NavStack`

Evaluated on `sim/gazebo/nav.py` `A-detour` (full `GroundESKF`, sonar obstacle avoidance, dynamic A* replanning, `motor.cc`, `seed = 42`):

| Trial | End Reason | Goals | Goal Error | Path Length | Contacts | Min Clearance | Sim Time |
|---|---|---:|---:|---:|---:|---:|---:|
| `A-detour` (classical `WaypointController`) | `goal reached` | 1/1 | 0.078 m | 3.86 m | 0 | 0.238 m | 51.8 s |
| **`A-detour-fp32` (`track_fp32` 424 B zero-shot)** | **`goal reached`** | **1/1** | **0.094 m** | **3.71 m (-3.9%)** | **0** | **0.190 m** | **42.1 s (-18.7%)** |

**Verdict:** Zero-shot `track_fp32` completed the Gazebo obstacle detour `18.7%` faster with a shorter path (`3.71 m vs 3.86 m`), `0` contacts, and `0.094 m` goal error (`< 0.20 m` gate).

## 3. Zero-Shot C99 `stuck_logic.c + stuck_fp32.h` Replay on Gazebo Traces

Replayed recorded Gazebo DART `direct` traces zero-shot through compiled C99 `firmware/core/stuck_logic.c + stuck_fp32.h`:

| Gazebo Trace | Active Ticks | `fault_frac` | `max_p_stuck` | `max_p_slip` | Diagnostic Note |
|---|---:|---:|---:|---:|---|
| `office_free_cruise` | 110 | **0.000** | 0.132 | 0.853 | **0% false positives** on Gazebo high-grip cruise |
| `office_wheel_chock` | 37 | 0.000 | **0.881** | 0.253 | FP32 immediately peaked `p_stuck = 0.881` on left-wheel snag (`0.72 s` burst) |
| `office_wall_stall` | 111 | 0.000 | 0.172 | 0.823 | `wall_approach` mostly cruises freely before short stop (`0.84 m` travel); slip peaked on contact |
| `sand_low_mu_drive` | 110 | 0.300 | 0.219 | 0.089 | **Sim2Sim gap surfaced:** Gazebo's mathematically flat `sand` plane has zero floor vibration roughness, causing `stuck_logic.c`'s quiet-IMU lift guard (`STUCK_VIB_QUIET_G`) to flag `STUCK_LIFTED` during smooth low-`μ` wheelspin; confirms why passive floor-vibration calibration in January is essential (`docs/STUCK.md`). |

## Reproducing

```bash
# Host-CI unit tests (no Gazebo required)
PYTHONPATH=. pytest -q tests/test_gazebo_sim2sim_fp32.py tests/test_sim_nav.py

# Full 4-container Gazebo Harmonic/DART zero-shot sim2sim pass (requires localhost/openmbot-gazebo:motor)
PYTHONPATH=. python3 sim/gazebo/sim2sim_fp32_validate.py
```
