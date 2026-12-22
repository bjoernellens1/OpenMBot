# 204 mm & 220 mm PETG+TPU Big-Wheel Inverted-Pendulum Balancing (`WHEELIE_MODE_BIG_WHEELS`)

> **Scope & Safety (`SECURITY.md`):** Simulation-only qualification in MuJoCo and real local Gazebo Harmonic/DART (`localhost/openmbot-gazebo:motor-duty`). Zero physical hardware actuation. Hardware torque (`0.145 N·m` stall/motor prior) and tire friction remain subject to bench validation on your robot.

## Executive Summary

Mounting the audited single-pause printed **`204 mm` or `220 mm` PETG+TPU wheels** with the **`14.8 g` TPU nose-skid** ([cad/wheels/README.md](../cad/wheels/README.md), Mode 2 — stock caster removed, **zero external rear ballast**) shifts the robot's static 2-wheel inverted-pendulum equilibrium to **`+56.27°` nose-up** (`CoM = (+24.56, 0, +16.39) mm`, `r_CoM = 29.53 mm`) with complete chassis floor clearance and **`2.21×` (`204 mm`) / `2.34×` (`220 mm`)** torque margin to **self-stand up from resting flat on the TPU nose-skid (`−55.4° / −64.0°` → `+56.3°`)** using stock mBot2 motors (`2 × 0.145 N·m`).

We trained and compared **Rank-2 LoRA adapters** (`37` FP32 params / `148 B .rodata`) against a **dedicated full-rank mode** (`WHEELIE_MODE_BIG_WHEELS = 2`, `10 → 5 → 2`, **`67` FP32 params / `268 B .rodata`**, **`0 B` static internal DRAM**) on both `204 mm` and `220 mm` wheels across MuJoCo and **zero-shot real Gazebo Harmonic/DART**:

| Model (`wheelie_fp32`, 0 B DRAM) | Extra `.rodata` | MuJoCo Held-Out (16 eps) | MuJoCo `dt = 1 ms` (8 eps) | **Zero-Shot Gazebo Harmonic/DART (8 eps: 204 & 220 mm)** | Self-Standup (GZ) |
|---|---:|---:|---:|---:|---:|
| Frozen `WHEELIE_MODE_BALLASTED` | `0 B` | `36.56` (`16.9%` up, `3/16` full) | `23.6%` (`2/8`) | `24.4%` surv (`1/8` full) | `1/2` |
| `lora_shared_148B` (1 Rank-2 LoRA) | `148 B` | **`83.28`** (`98.5%` up, `16/16` full) | **`98.4%` (`8/8`)** | `85.4%` surv (`5/8` full; `4/4` on 220 mm) | **`2/2`** |
| `lora_per_wheel_2x148B` (204 + 220 LoRAs) | `296 B` | `82.60` (`97.6%` up, `16/16` full) | `97.6%` (`8/8`) | `89.2%` surv (`7/8` full; `4/4` on 220 mm) | **`2/2`** |
| **`WHEELIE_MODE_BIG_WHEELS` (Exported)** | **`268 B`** | **`82.11`** (`96.8%` up, **`16/16` full**) | **`98.0%` (`8/8`)** | **`100.0%` surv (`94.1%` up, `8/8` FULL!!)** | **`2/2`** |

**Why `WHEELIE_MODE_BIG_WHEELS` (`268 B`) was chosen for firmware export:**
Because `WHEELIE_MODE_BALLASTED` is only `67` params (`268 B`), a single full-rank mode for both `204 mm` and `220 mm` is **smaller than two `148 B` per-wheel LoRAs (`268 B < 296 B`)**, adapts the `W2` output mixing layer too, achieves **`100.0% (8/8 full)` zero-shot transfer into real Gazebo Harmonic/DART** across both wheel sizes and all 4 maneuvers (hold+push, drive+stop, 180° turn, and self-standup from resting on the TPU nose-skid), keeps `WHEELIE_MODE_STOCK` (`0`) and `WHEELIE_MODE_BALLASTED` (`1`) **100% untouched** (zero forgetting), and keeps total `wheelie_fp32` `.rodata` at **`752 B` (`< 1 KiB`, `0 B` DRAM)**.

---

## 1. Speed & High-Speed Turning Stability (`204 / 220 mm` vs Stock `64.5 mm`)

| Metric | Stock `64.5 mm` (`R = 32.25 mm`) | `204 mm` PETG+TPU (`R = 102 mm`) | `220 mm` PETG+TPU (`R = 110 mm`) |
|---|---:|---:|---:|
| **No-load max wheel speed (`350 RPM`)** | `1.18 m/s` (`4.3 km/h`) | **`3.74 m/s` (`13.5 km/h`, `3.16×`)** | **`4.03 m/s` (`14.5 km/h`, `3.41×`)** |
| **Typical loaded 3-wheel speed (`~265 RPM`)** | `~0.90 m/s` (`3.2 km/h`) | **`~2.8 m/s` (`10.2 km/h`)** | **`~3.1 m/s` (`11.0 km/h`)** |
| **Safe 2-wheel balancing cruise (current `±8°` trim)** | N/A *(needs +95 g rear ballast)* | **`~0.55 m/s`** (`100%` surv, `3.6°–5.4°` pitch MAE) | **`~0.52 m/s`** (`100%` surv, `3.9°–5.8°` pitch MAE) |
| **Peak ground push force (`2 × 0.145 N·m / R`)** | `8.99 N` | `2.84 N` | `2.64 N` |
| **Effective track / CoM height upright** | `114 mm` / `~47 mm` | `128 mm` / `~128 mm` | `128 mm` / `~136 mm` |
| **Static lateral rollover limit `g · (b/2) / h`** | `~1.21 g` *(slides before tipping)* | **`~0.50 g`** *(tips before sliding on high grip!)* | **`~0.47 g`** *(tips before sliding on high grip!)* |
| **Min safe turn radius at `1.5 m/s` (`5.4 km/h`)** | `~0.19 m` | **`~0.46 m`** | **`~0.49 m`** |

**Practical driving guidance:**
- **Straight-line 2-wheel balancing** stays rock-solid (`94–100%` upright, `3.6°–5.8°` pitch MAE) because the `±8°` forward-lean clamp keeps `>3.0 m/s` of motor speed reserve to catch stumbles and brake cleanly to a stop.
- **High-speed turning:** Because the CoM sits `~2.8×` higher while track only widens by `1.12×`, sharp turns above `~1.0–1.5 m/s` on high-grip floors will hit the `~0.47–0.50 g` lateral rollover limit before the TPU tires slide — ramp yaw rate smoothly with forward speed (`w_max ∝ 1 / v`) for fast driving.

---

## 2. Reproducible Commands

```bash
# Train & compare Rank-2 LoRA (148 B) vs Full-Rank Mode (268 B) in MuJoCo + Gazebo Harmonic
PYTHONPATH=. python3 -u -m sim.gazebo.train_big_wheel_balance \
  --workers 12 --gens 28 --pop 28 --out /tmp/big_wheel_lora_vs_full.json

# Verify strict C99 bit-exact parity across all 3 wheelie modes + MuJoCo & SDF smoke checks
PYTHONPATH=. pytest -q tests/test_wheelie_fp32.py tests/test_big_wheel_balance.py
```
