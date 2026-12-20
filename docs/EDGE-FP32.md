# Distilled Asymmetric-Loss FP32 Cliff vs Dark-Carpet Discriminator (`edge_fp32.h`)

Increment 2 of the Tier 1 learned-policy plan adds a compact, zero-heap, `.rodata`-only C99 FP32 discriminator ([firmware/core/edge_fp32.h](../firmware/core/edge_fp32.h)) inside [firmware/core/edge_logic.c](../firmware/core/edge_logic.c) to separate **real cliffs, angled ledges, and shallow steps** from **black carpets, dark tile grout, ramps, and floor bumps** while keeping all hard void (`<= 2` counts), deep-pitch (`EDGE_AT`), and free-fall (`EDGE_FALL`) stops 100% non-bypassable.

> **Hardware safety boundary (`SECURITY.md`):** All results below are from 3D MuJoCo physics simulations and host-compiled C99 tests. **No physical robot actuation has been performed.** Real floor reflectance thresholds still require passive disarmed verification per [EDGE.md](EDGE.md).

## 1. Model Footprint
- **Architecture:** `14 → 6 → 2` tanh MLP (`104` FP32 parameters = **`416 bytes` in `.rodata` flash**, **`0 bytes` internal DRAM**).
- **Training objective:** Asymmetric cross-entropy (`16×` penalty on missed cliffs vs false stops) distilled from a `20`-hidden teacher (`342` params) across **126 training + 54 disjoint held-out + 9 `dt = 0.001 s` 3D MuJoCo episodes** (`sim/mujoco/edge_cliff_train.py`).

## 2. 3D MuJoCo Disjoint Held-Out Results (54 Unseen Episodes)

Run via:

```bash
python3 -m sim.mujoco.edge_cliff_train --workers 24 --export-h firmware/core/edge_fp32.h
```

| Model / C Binary (54 Disjoint Held-Out Episodes) | Params (Bytes) | Reachable Cliff Recall | Neg False-Stop Rate (Carpet/Grout/Bump/Ramp/Brake) | Detect Latency |
|---|---:|---:|---:|---:|
| `B1_edge_C_HIGH` (`-DEDGE_DISABLE_FP32`) | 0 (0 B) | 100.0% (21/21) | 43.3% (13/30) | — |
| `S0_linear` (standalone FP32) | 30 (120 B) | 100.0% (21/21) | 23.3% (7/30) | 33.8 ms |
| **`S1_tiny_6h` (standalone `edge_fp32.h`)** | **104 (416 B)** | **100.0% (21/21)** | **3.3% (1/30)** | **34.3 ms** |
| **`edge_logic.c + edge_fp32.h` (`SENS_HIGH` C integrated)** | **104 (416 B)** | **100.0% (21/21)** | **23.3% (7/30, −46% vs B1)** | **34.3 ms** |

- **`dt = 0.001 s` convergence (9 unseen episodes across all 9 scenario kinds):** **`recall = 100.0%`**, **`neg_false = 0.0%`**, **`detect = 32.5 ms`**.
- **Existing firmware regression suite (`tests/test_edge.py`, `tests/test_edge_fp32.py`, `tests/test_ram_budget.py`):** **100% pass** (`-O2 -Wall -Wextra -Werror` clean, zero internal DRAM added).
