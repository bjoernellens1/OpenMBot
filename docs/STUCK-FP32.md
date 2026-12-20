# Distilled FP32 Stuck / Wheel-Slip / Snag / Lift Classifier (`stuck_fp32.h`)

Increment 1 of the Tier 1 learned-policy roadmap replaces hand-tuned confidence fusion in [firmware/core/stuck_logic.c](../firmware/core/stuck_logic.c) with a compact, zero-heap C99 FP32 temporal classifier ([firmware/core/stuck_fp32.h](../firmware/core/stuck_fp32.h)) distilled from a 3D MuJoCo teacher, while exposing continuous `slip_prob` (`0..1`) on `stuck_t` for downstream SLAM odometry weighting.

> **Hardware safety boundary (`SECURITY.md`):** All validation below is from 3D MuJoCo physics simulations and host-compiled C99 tests. **No physical robot actuation has been performed.** Hard lift free-fall/tilt/quiet invariants and the `STUCK_LIFTED` immediate stop rule remain strictly deterministic.

## 1. Model Footprint & Runtime Cost
- **Architecture:** `16 → 14 → 4` tanh MLP (`298` FP32 parameters = **`1,192 bytes` in `.rodata` flash**, **`0 bytes` internal DRAM**).
- **Inputs (16 causal features already computed inside `stuck_step()`):** smoothed wheel `|v_s|`, `|w_s|`, gyro `|g_s|`, yaw mismatch, `spin_s`, `straight_s`, `vib_g`, `vib_g/ref_g`, `|mag_g - 1|`, `tilt`, `lin_conf`, `sonar_conf`, `rot_conf`, moving `veto`, `fall_hold_s`, `impact_hold_s`.
- **Host C99 benchmark (`-O2 -Wall -Wextra -Werror`):** **`193 ns/call`** (`9.7 µs/s` at 50 Hz; well below the `5,000 ns` budget in `tests/test_stuck.py`).

## 2. 3D MuJoCo Benchmark Results (156 Train + 65 Disjoint Held-Out + 13 `dt=0.001 s` Episodes)

Run via:

```bash
python3 -m sim.mujoco.stuck_slip_train --workers 24 --export-h firmware/core/stuck_fp32.h
```

| Model / Binary (65 Disjoint Held-Out MuJoCo Episodes) | Params (Bytes) | Macro-F1 | OK F1 | SLIP F1 | STUCK F1 | LIFTED F1 | OK False-Alarm | Latency |
|---|---:|---:|---:|---:|---:|---:|---:|---:|
| `B0_stuck_logic_C` (`-DSTUCK_DISABLE_FP32`) | 0 (0 B) | 0.5051 | 0.8488 | 0.0185 | 0.4055 | 0.7478 | **0.000** | 0.455 s |
| `T0_teacher_24h` (standalone FP32 + hyst) | 508 (2,032 B) | 0.6928 | 0.9613 | 0.1073 | 0.7565 | 0.9461 | **0.000** | 0.207 s |
| `S0_linear` (standalone FP32 + hyst) | 68 (272 B) | 0.6372 | 0.9383 | 0.0659 | 0.6669 | 0.8776 | **0.000** | 0.562 s |
| `S1_tiny_6h` (standalone FP32 + hyst) | 130 (520 B) | 0.6787 | 0.9527 | 0.0836 | 0.7414 | 0.9372 | **0.000** | 0.234 s |
| **`S3_med_14h` (standalone `stuck_fp32.h`)** | **298 (1,192 B)** | **0.6845** | **0.9558** | **0.0896** | **0.7538** | **0.9388** | **0.000** | **0.230 s** |
| **`stuck_logic.c + stuck_fp32.h` (C integrated)** | **298 (1,192 B)** | **0.5572** | **0.8590** | **0.0182** | **0.5833** | **0.7681** | **0.000** | **0.436 s** |

- **`dt = 0.001 s` convergence (13 unseen episodes):** `B0_classical` `macroF1 = 0.5482 (ok_fp = 0.000)` → **`S3_med_14h` `macroF1 = 0.6780 (ok_fp = 0.000)`**.
- **Existing firmware regression suite (`tests/test_stuck.py` + `tests/test_ram_budget.py`):** **100% pass** (including > 200 s of normal drives with 0 false alarms).
