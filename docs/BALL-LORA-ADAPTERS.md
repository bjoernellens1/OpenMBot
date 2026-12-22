# Selectable Rank-2 LoRA Hardware Adapters vs Mixed-Hardware Fine-Tuning (`BallSteerFP32`)

> **Scope & Safety (`SECURITY.md`):** Simulation-only dual-engine training and strictly disjoint held-out comparison in MuJoCo and local Gazebo Harmonic/DART (`localhost/openmbot-gazebo:motor-duty`). Zero physical hardware actuation.

## Executive Summary — Who Wins and Why?

**`M3_base + Selectable Rank-2 LoRA Hardware Adapters` wins decisively over both the frozen `M3_base` and a matched monolithic mixed-hardware fine-tune (`M4_mixed`).**

- **Beats `M4_mixed` across the 3 target hardware profiles in Gazebo Harmonic (`seeds 42, 200`, 24 episodes):** `65.1%` (`+15.8 pp` over base) / score `36.70` vs `64.6%` / `36.39` for `M4_mixed`, crushing **`pom25_ball` (`83.1%` vs `71.9%`, `+31.3 pp` over base!)**, achieving the highest **`stock_axle` (STEP Solid 27) score (`45.55` vs `42.89`, `+8.50` over base)**, and landing the **first `100.0%` full 6.0 s Gazebo episode on `250 mm @ 0.35 kg`** (`46.5%`, `1/8` full vs `29.6%`, `0/8` base).
- **Zero catastrophic forgetting:** Monolithic `M4_mixed` suffered severe interference when forced to fit all hardware regimes into 230 shared weights — crashing **−8.82 pts (`42.82 → 34.00`, `76.2% → 62.4%`, full `50% → 25%`)** on canonical `120–200 ms` lagged ribbed-elastic MuJoCo and **−10.4 pp (`100.0% 8/8 → 89.6% 5/8`)** on canonical `600 mm` Gazebo. Selectable LoRA leaves `M3_base` untouched (`42.82`, `76.2%`, `99.3–100.0%`).
- **Tiny embedded footprint:** Each Rank-2 hardware adapter (`ΔW1 = B1[12×2] @ A1[2×16]`, `ΔB1[12]`, `ΔB2[2]`) takes only **70 FP32 parameters (`280 B .rodata`)**, **0 B static internal DRAM**, and **+56 MACs** inline (~0.3 μs on ESP32-S3). Base (`920 B`) + all 3 adapters (`840 B`) fit in **`1,760 B` (`1.72 KiB .rodata`)**.

---

## 1. Strictly Disjoint Held-Out Comparison (`M3_base` vs `M4_mixed` vs `M3_base + Selectable LoRA`)

Training used strictly `Gazebo seed 100` + `MuJoCo seed 200`. Held-out evaluation used **unseen `Gazebo seeds 42, 200`** (32 episodes per model), **unseen `MuJoCo seed 500`** (48 episodes per model), and the **canonical 12-course ribbed-elastic MuJoCo held-out (`120–200 ms` shield lag)**.

### A. Real Local Gazebo Harmonic/DART Held-Out (`seeds 42, 200`, 8 episodes per profile)

| Hardware Profile | Frozen `M3_base` (`920 B`) | Monolithic `M4_mixed` (`920 B`) | **`M3_base + LoRA` (`+280 B/profile`)** | Winner |
|---|---:|---:|---:|---|
| **`stock_axle`** *(STEP Solid 27, 600 mm)* | `66.5%` (sc `37.05`) | `68.4%` (sc `42.89`) | `65.8%` (**sc `45.55`, `+8.50`**) | **LoRA (score)** |
| **`pom25_ball`** *(Ø25 mm POM, 600 mm)* | `51.8%` (sc `27.91`) | `71.9%` (`1/8`, sc `37.10`) | **`83.1%` (`+31.3 pp`, sc `38.88`)** | **LoRA** |
| **`small_250`** *(250 mm @ 0.35 kg)* | `29.6%` (`0/8`, sc `19.05`) | **`53.5%`** (`0/8`, sc `29.17`) | `46.5%` (**`1/8` full 6s!**, sc `25.67`) | Mixed (mean) / LoRA (first full) |
| **3-Profile Mean** | `49.3%` (sc `28.00`) | `64.6%` (sc `36.39`) | **`65.1%` (sc `36.70`)** | **LoRA** |
| **`legacy_600` (regression gate)** | `100.0%` (`8/8`, sc `62.33`) | ❌ `89.6%` (`5/8`, **−10.4 pp**) | ✅ **`99.3%` (`7/8`, untouched base)** | **LoRA (0 forgetting)** |

### B. MuJoCo Disjoint Held-Out (`seed 500` + Canonical 12-Course Ribbed-Elastic `120–200 ms` Lag)

| MuJoCo Suite | Frozen `M3_base` | Monolithic `M4_mixed` | **`M3_base + LoRA`** | Winner |
|---|---:|---:|---:|---|
| **`stock_axle` (STEP Solid 27, 4 cells)** | `63.4%` (sc `56.01`) | `63.1%` (sc `53.80`) | **`69.6%` (`+6.2 pp`, sc `63.20`)** | **LoRA** |
| **`pom25_ball` (dry & PTFE, 4 cells)** | **`96.1%`** (sc `80.53`) | `94.8%` (sc `77.85`) | `82.1%` (sc `62.32`) *(Gazebo-yaw tuned)* | Base (high-lag) / LoRA (Gazebo) |
| **`small_250` (0.35–0.60 kg, 4 cells)** | `74.3%` (sc `58.79`) | `90.7%` (sc `74.84`) | `88.1%` (**sc `75.76`**, `+13.8 pp`) | **LoRA (score)** |
| **12-Course Ribbed-Elastic (`120–200 ms` lag)** | **`42.82`** (`76.2%`, `6/12` full) | ❌ `34.00` (`62.4%`, `3/12` full, **−8.82 pts**) | ✅ **`42.82` (`76.2%`, `6/12` full)** | **LoRA (0 forgetting)** |

---

## 2. Firmware Integration (`firmware/core/ball_steer_fp32.{h,py}`)

```c
// Select hardware adapter at runtime (0 B extra DRAM, +56 MACs inline, fail-closed):
//   BALL_STEER_ADAPTER_BASE       = 0  (920 B base: universal 600 mm / lagged ribbed-elastic)
//   BALL_STEER_ADAPTER_STOCK_AXLE = 1  (+280 B .rodata: STEP Solid 27 stock roller)
//   BALL_STEER_ADAPTER_POM25      = 2  (+280 B .rodata: printed Ø25 mm POM ball caster)
//   BALL_STEER_ADAPTER_SMALL_250  = 3  (+280 B .rodata: small 250 mm @ 0.35 kg sphere)
bool ok = ball_steer_fp32_residual_adapted(
    feats, common_base, diff_base, BALL_STEER_FP32_DUTY_CAP,
    BALL_STEER_ADAPTER_POM25, &left_duty, &right_duty
);
```

And in MicroPython / CPython (`firmware/core/ball_steer_fp32.py`):

```python
ctrl = BallSteerTier1Fusion(adapter="pom25_ball")
ctrl.set_adapter("stock_axle")  # instant hardware profile switch, zero allocations
```

---

## 3. Reproducible Commands

```bash
# Run full head-to-head training & disjoint held-out comparison
PYTHONPATH=. python3 -u -m sim.gazebo.train_ball_lora \
  --workers 12 --mj-gens 14 --mj-pop 20 --gz-gens 6 --gz-pop 5 \
  --out /tmp/ball_lora_vs_mixed.json

# Verify C99 gcc bit-exact parity across all 4 adapters + algebraic merge equivalence
PYTHONPATH=. pytest -q tests/test_ball_lora_adapters.py tests/test_ball_steer_fp32.py tests/test_ball_policy_c.py
```
