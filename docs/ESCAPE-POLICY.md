# Distilled FP32 Active Un-Stick & Tight-Trap Escape Policy (`S1_escape_tiny_6h`)

Increment 3 of the Tier 1 learned-policy plan replaces fixed open-loop `PHASE_AVOID` (`reverse 0.12 m → turn 1.25 rad`) in [firmware/core/explore.py](../firmware/core/explore.py) with a closed-loop compact FP32 escape policy ([firmware/core/explore_policy_fp32.py](../firmware/core/explore_policy_fp32.py)) trained in a 3D MuJoCo trap playground ([sim/mujoco/escape_trap_train.py](../sim/mujoco/escape_trap_train.py)) and strictly bounded inside `v_cautious` and the overhang `PHASE_RECOVER` safety shield.

> **Hardware safety boundary (`SECURITY.md`):** All validation below is from 3D MuJoCo physics simulations and host unit tests. **No physical robot actuation has been performed.** Any overhang/edge trigger immediately pre-empts `PHASE_AVOID` into `PHASE_RECOVER`.

## 1. Model Footprint
- **Architecture:** `10 → 6 → 2` tanh MLP (`80` FP32 parameters = **`320 bytes`**), zero NumPy, MicroPython + CPython compatible.
- **Inputs (10 stock-sensor + `AdaptiveHybridMap` features):** `elapsed`, `backed_m`, `turn_accum`, forward `sonar_m`, left/right/rear `2 cm` local clearances, `best_turn_dir`, `pitch_deg`, and actual displacement progress rate.
- **Hard bounds:** `v ∈ [-0.14, +0.075] m/s`, `w ∈ [-1.35, +1.35] rad/s`.

## 2. 3D MuJoCo Disjoint Held-Out Results (15 Unseen Tight Traps)

Run via:

```bash
python3 -m sim.mujoco.escape_trap_train --workers 24 --gens 12 --pop 16
```

Trap families: `u_alcove` (tight `28–36 cm` 3-wall dead end), `chair_cluster` (4 thin posts including rear blocker), `curb_snag` (`2.2 cm` diagonal low curb), `corner_cliff` (angled wall corner beside a 45 cm sheer cliff), and `narrow_chute`.

| Policy (15 Disjoint Unseen Traps) | Params (Bytes) | Escape Rate | Mean Escape Time | Contacts | Falls | Score |
|---|---:|---:|---:|---:|---:|---:|
| `E0_fixed_avoid` (`reverse 0.12 m → turn 1.25 rad`) | 0 (0 B) | 0.0% (0/15) | 8.00 s | 19.0 | 0 | 5.78 |
| `S0_linear_22p` | 22 (88 B) | 66.7% (10/15) | 4.42 s | 30.7 | 0 | 91.79 |
| `T0_escape_12h` (teacher) | 158 (632 B) | 80.0% (12/15) | 3.56 s | 17.9 | 0 | 114.53 |
| **`S1_tiny_6h` (default `S1_escape_tiny_6h`)** | **80 (320 B)** | **80.0% (12/15)** | **3.56 s** | **17.5** | **0** | **114.84** |
| **`dt = 0.001 s` check (5 unseen traps)** | **80 (320 B)** | **80.0% vs E0 0.0%** | **3.64 s** | — | **0** | — |
