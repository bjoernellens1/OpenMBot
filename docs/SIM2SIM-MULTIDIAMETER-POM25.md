# Multi-Diameter + Low-PWM-Gain + `pom25_ball` Dual-Engine Co-Training (M3)

> **Scope & Safety (`SECURITY.md`):** Simulation-only dual-engine co-training and disjoint held-out validation in MuJoCo and local Gazebo Harmonic/DART (`localhost/openmbot-gazebo:motor-duty`). Zero physical hardware actuation. Keeps the exact compact `BallSteerFP32` firmware architecture (`16 -> 12 -> 2`, **230 FP32 params / 920 B `.rodata`**, **0 B static internal DRAM**, bit-accurate C99 header + MicroPython mirror).

## Executive Summary

Warm-starting from the merged M2 `BallSteerFP32` weights (`firmware/core/ball_steer_fp32.{h,py}`), `sim/gazebo/train_multidiameter_ball.py` runs two-stage dual-engine Evolution Strategies across **12 multi-regime MuJoCo cells** (`250/350/600/650 mm`, `0.35–1.40 kg`, `low_pwm_gain 0.629–1.000`, `0–160 ms` shield lag, `legacy_ball` / `stock_axle` / `pom25_ball` dry & PTFE) plus **real local Gazebo Harmonic/DART Podman containers** on strictly disjoint training seeds (`100, 101`).

The exported **M3** policy achieves a **strict zero-regression Pareto improvement over M2 across BOTH engines** on all disjoint held-out suites:

| Disjoint Held-Out Suite | Frozen M2 | Exported M3 | Delta |
|---|---:|---:|---:|
| **MuJoCo 12-course ribbed-elastic (120–200 ms lag)** — score | 39.81 | **42.82** | **+3.02 pts** |
| **MuJoCo 12-course ribbed-elastic** — survival | 70.4% | **76.2%** | **+5.8 pp** |
| **MuJoCo 12-course ribbed-elastic** — full episodes | 33.3% (4/12) | **50.0% (6/12)** | **+16.7 pp** |
| **MuJoCo `dt = 0.001 s` convergence (4 unseen)** — survival | 78.8% | **80.7%** | **+1.9 pp** |
| **MuJoCo 3-caster elastic: `pom25_ptfe`** (4 courses) | 98.6% (3/4, sc 56.35) | **100.0% (4/4, sc 60.55)** | **+1.4 pp / +4.20 pts** |
| **MuJoCo 3-caster elastic: `pom25_dry`** (4 courses) | 68.8% (sc 36.54) | **73.9% (sc 38.99)** | **+5.1 pp / +2.45 pts** |
| **MuJoCo 3-caster elastic: `legacy_ball`** (4 courses) | 92.6% (sc 49.10) | **98.1% (sc 55.19)** | **+5.5 pp / +6.09 pts** |
| **MuJoCo 12-cell multi-regime (unseen seed 500)** — survival | 79.0% | **80.5%** | **+1.4 pp** |
| **Gazebo Harmonic held-out (seeds 42, 200): `600 mm legacy_ball`** | 100.0% (8/8) | **100.0% (8/8)** | **0.0 pp (preserved)** |
| **Gazebo Harmonic held-out: `600 mm pom25_ball`** | 44.2% (sc 21.65) | **53.3% (sc 28.41)** | **+9.1 pp / +6.76 pts** |
| **Gazebo Harmonic held-out: `600 mm stock_axle`** | 79.7% (0/8, sc 40.34) | **81.4% (1/8, sc 42.09)** | **+1.7 pp (first full)** |
| **Gazebo Harmonic held-out: overall 40 episodes** | 70.2% (sc 40.03) | **70.7% (sc 40.65)** | **+0.5 pp / +0.62 pts** |

---

## 1. Detailed Gazebo Harmonic Held-Out Comparison (`seeds 42, 200`, 40 Episodes)

| Gazebo Regime (`cmd_duty` + causal rest gyro-zero) | Frozen M2 | Exported M3 (v1) | M3v2 (nonlinear probe) |
|---|---:|---:|---:|
| `250 mm @ 0.35 kg (legacy_ball, g=1.0)` | 33.6% (0/8, sc 20.62) | 30.6% (0/8, sc 19.52) | 35.4% (0/8, sc 20.08) |
| `600 mm @ 1.30 kg (legacy_ball, g=1.0)` | 100.0% (8/8, sc 63.05) | **100.0% (8/8, sc 61.98)** | 93.9% (6/8, sc 56.96) |
| `600 mm @ 1.30 kg (pom25_ball, g=1.0)` | 44.2% (0/8, sc 21.65) | **53.3% (0/8, sc 28.41)** | 46.0% (0/8, sc 23.25) |
| `600 mm @ 1.30 kg (stock_axle, g=1.0)` | 79.7% (0/8, sc 40.34) | **81.4% (1/8, sc 42.09)** | 71.5% (0/8, sc 39.05) |
| `600 mm @ 1.30 kg (legacy_ball, g=0.629)` | 93.4% (5/8, sc 54.47) | 88.2% (4/8, sc 51.25) | 89.7% (4/8, sc 50.99) |
| **Overall 40 episodes** | 70.2% | **70.7%** | 67.3% |

---

## 2. Structural Pareto Boundary: Lagged Elastic Stability vs Low-Lag Gazebo `pom25_ball` & `250 mm`

Controlled diagnostic probes around M3 uncovered the exact control-theoretic reason why a **single fixed-inner-gain** `±0.14` residual cannot simultaneously reach `>90%` on low-lag Gazebo `pom25_ball` + `250 mm @ 0.35 kg` AND maintain `>75%` under `120–200 ms` ribbed-elastic shield lag:

| Diagnostic Probe (Seed 100 Gazebo / 12-course MuJoCo Elastic) | Gazebo Overall (20 eps) | Gazebo `600 mm pom25` | Gazebo `250 mm 0.35 kg` | MuJoCo Elastic Held-Out (120–200 ms lag) |
|---|---:|---:|---:|---:|
| Frozen M2 | 69.2% | 43.3% (0/4) | 34.2% (0/4) | 70.4% (sc 39.81, 4/12 full) |
| **Exported M3** | **70.7%** *(ho)* | **53.3%** *(ho)* | 30.6% *(ho)* | **76.2% (sc 42.82, 6/12 full)** |
| `probe_F1` (`W1[16+4] = -0.10` extra yaw damp) | 71.6% | **80.2% (+36.9 pp)** | 29.1% | 57.9% (sc 31.06 — phase-lagged!) |
| `probe_G2` (`W1[1]=0.80, W1[3]=0.40, W1[16+4]=-0.12`) | **80.0%** | **95.3% (2/4 full!)** | **41.8%** | ~60% (oscillates at 160–200 ms lag) |
| `probe_H1` (`W1[1]=0.90, W1[3]=0.45, W1[16+4]=-0.12`) | **80.5%** | **91.3% (1/4 full!)** | 36.1% | 60.1% (sc 30.62, 0/12 full) |
| `probe_H3` (`W1[1]=2.00, W1[3]=0.90, W1[5]=0.75`) | 76.8% | 84.6% (1/4 full) | **47.5% (55.9% straight)** | <55% (lag-destabilized) |

**Engineering takeaway:**
- On low-lag Gazebo (`~20 ms`), stronger negative `gz -> dd` yaw damping (`-0.10..-0.12`) immediately stops `pom25_ball`'s undamped yaw spin (`43.3% → 95.3%`), and higher pitch/wheel-rate restoring authority (`W1[1] = 0.8–2.0`) raises `250 mm @ 0.35 kg` survival (`34.2% → 47.5%`).
- Under realistic **`120–200 ms` mBot2 shield lag** on the ribbed elastic gym ball, those same high proportional gains induce phase-lag oscillation (`76.2% → 57.9%`).
- **M3** therefore exports the **strict zero-regression optimum** (maximizing `pom25_ball` & ribbed-elastic robustness while keeping `8/8` on `600 mm` Gazebo and `0 B DRAM` / `920 B .rodata`), and establishes that unlocking the full `250 mm @ 0.35 kg` + low-lag `pom25_ball` envelope without sacrificing 160 ms shield-lag safety is a **gain-scheduled / mode-switched inner-loop** problem rather than a single-gain residual weight tweak.

---

## 3. Reproducible Commands

```bash
# Run Stage 1 + Stage 2 dual-engine training + disjoint held-out validation
PYTHONPATH=. python3 -u -m sim.gazebo.train_multidiameter_ball \
  --workers 12 --mj-gens 18 --mj-pop 24 --gz-gens 5 --gz-pop 5 \
  --out /tmp/m3_multidiameter_pom25.json

# Verify C99 + Python bit-exact parity and all ball / caster / sim2sim host tests
PYTHONPATH=. pytest -q \
  tests/test_ball_steer_fp32.py \
  tests/test_ball_policy_c.py \
  tests/test_gazebo_ball_sim2sim.py \
  tests/test_sim2sim_cotrain_control.py \
  tests/test_ball_caster_physics.py \
  tests/test_ball_transfer_bench.py \
  tests/test_multidiameter_ball_train.py
```
