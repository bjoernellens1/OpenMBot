# 250 mm <-> 600 mm Ball-Control Transfer Boundary Analysis

> **Scope & Safety (`SECURITY.md`):** Simulation-only qualification in MuJoCo and local Gazebo Harmonic/DART (`localhost/openmbot-gazebo:motor-duty`). Zero physical hardware actuation; frozen `BallSteerFP32` M2 weights (`firmware/core/ball_steer_fp32.py`) and classical baseline only.

## Executive Summary

A full cross-engine factorial decomposition (`sim/gazebo/ball_transfer_bench.py`) across **256 MuJoCo episodes per lag regime** (`2^5 = 32` cells × 4 courses × 2 controllers + 6 three-caster anchors) and **44 real local Gazebo Harmonic/DART episodes** explains the `250 mm` (`0/4` full) vs `600 mm` (`4/4` full) transfer boundary and uncovers two critical caster-transfer findings:

1. **Mass + Diameter + Low-PWM Motor Gain drive the `250 ↔ 600 mm` cliff:**
   - Raising the Gazebo `250 mm` ball mass from the original `0.35 kg` (`I = 0.00365 kg·m²`) to `1.30 kg` (`I = 0.01354 kg·m²`) lifts frozen M2 Gazebo survival from **`38.2%` (`0/4` full)** to **`95.2%` (`3/4` full)** (`+57.0 pp`).
   - At fixed `1.30 kg` mass in **Gazebo Harmonic/DART** (`2×2×2` grid over `diameter × inertia × low_pwm_gain`; DART skips ODE `kp/kd`), **`low_pwm_gain` (`0.629 → 1.000`) is the #1 effect (`+16.70 pp`)**, followed by **`diameter_mm` (`250 → 600 mm`, `+8.55 pp`)**, with a **`+13.90 pp` diameter × gain interaction** (`+23.65 pp` on `600 mm` vs `+9.75 pp` on `250 mm`).
   - At fixed `1.30 kg` mass in **MuJoCo under realistic `160 ms` shield lag**, **`diameter_mm` (`250 → 600 mm`) is the #1 effect on M2 (`+17.03 pp`** vs `+6.53 pp` on classical), with a **`+7.76 pp` diameter × gain interaction** (`+0.16 pp` on `600 mm` vs `-7.59 pp` overdrive penalty on `250 mm`).
2. **Cylindrical `stock_axle` vs `pom25_ball` Caster Transfer Boundary:**
   - Replacing the old idealized `legacy_ball` with the real cylindrical 1-DOF `stock_axle` roller (`Ø16 × 23.5 mm`) drops frozen M2 `600 mm` survival in **both** engines: MuJoCo `93.3% → 32.8%` (`lag=0`) / `100.0% → 41.7%` (`lag=160 ms`), Gazebo `100.0% (4/4) → 78.3% (0/4)`.
   - On `Ø600 mm` in MuJoCo, `pom25_ball` (`ptfe_lubed`) recovers strongly to **`88.9%` (`lag=0`, `+56.1 pp` vs `stock_axle`)** and **`71.9%` (`lag=160 ms`, `+30.2 pp` vs `stock_axle`)**.
   - **Geometric curvature limit on `Ø250 mm`:** The `pom25_ball` PETG clamshell housing bevel was designed for `Ø600–650 mm` gym balls (`+2.95 mm` / `+3.10 mm` static rear-lip clearance). On a high-curvature `Ø250 mm` ball, static rear-lip clearance drops to **`0.42 mm`**, causing immediate lip snagging on pitch (`10.4%` MuJoCo, `18.1%` Gazebo).
   - **Untrained `pom25_ball` wheelbase/yaw shift in Gazebo (`44.5%` on `Ø600 mm`):** Moving the caster to `X = +43.5 mm` (`-17 mm` shorter wheelbase, resting pitch `-4.71°` vs `-1.83°`) combined with DART's undamped ball joint produces `111°–132°` yaw drift under frozen M2 weights trained solely on `X = +60.5 mm`.

---

## 1. MuJoCo `2^5` Factorial Decomposition (Fixed `1.30 kg` Ball Mass)

Each cell evaluates 4 canonical courses (`crown_hold_disturb`, `straight_transport_stop`, `curve_turn_90`, `slalom_weave`, `4.0 s`, `dt = 2 ms`) using the exact production `BallSteerTier1Fusion` 16-feature pipeline and `ShieldDrive` plant.

| Factor (`low → high`) | M2 `lag = 160 ms` (pp) | Classical `lag = 160 ms` (pp) | M2 `lag = 0 ms` (pp) | Classical `lag = 0 ms` (pp) |
|---|---:|---:|---:|---:|
| `diameter_mm` (`250 → 600 mm`) | **+17.03** | +6.53 | −1.59 | +1.88 |
| `inertia_kgm2` (`0.0025 → 0.012 kg·m²`) | +1.18 | +0.77 | +3.13 | +2.49 |
| `stiff_contact` (`soft → stiff`) | −0.44 | −6.53 | **−5.00** | **−10.62** |
| `friction_mu` (`0.55 → 0.85`) | +0.44 | −0.05 | +1.50 | −0.73 |
| `low_pwm_gain` (`0.629 → 1.000`) | −3.71 | −1.69 | +0.64 | +2.41 |
| `gain` effect on `600 mm` | +0.16 | −1.11 | −1.77 | +2.87 |
| `gain` effect on `250 mm` | −7.59 | −2.27 | +3.05 | +1.96 |
| **`diameter × gain` interaction** | **+7.76** | +1.16 | −4.82 | +0.90 |
| Overall 32-cell mean survival | **88.06%** | 86.11% | **95.93%** | 86.15% |

---

## 2. Real Local Gazebo Harmonic/DART Results (`podman`, `localhost/openmbot-gazebo:motor-duty`)

> **Physics Engine Note:** Gazebo Harmonic's DART collision loader skips ODE normal-contact `kp`/`kd` fields, so the crossed Gazebo factorial spans the three active DART factors (`diameter_mm × inertia_kgm2 × low_pwm_gain`, 8 cells × 2 scenarios = 16 episodes) alongside 7 full 4-scenario anchors (28 episodes).

### 2a. Gazebo `2×2×2` Factorial Main Effects (Fixed `1.30 kg`, `legacy_ball`, `gz_ball_hold` + `gz_ball_straight_0p6m`)

| Factor (`low → high`) | Gazebo DART Main Effect (pp) | Notes |
|---|---:|---|
| `low_pwm_gain` (`0.629 → 1.000`) | **+16.70** | `+23.65 pp` on `600 mm` (`73.9% → 97.5%`) vs `+9.75 pp` on `250 mm` (`72.3% → 82.0%`) |
| `diameter_mm` (`250 → 600 mm`) | **+8.55** | At `g = 1.0`: `600 mm` `97.5%` (`3/4` full) vs `250 mm` `82.0%` (`0/4` full) |
| `inertia_kgm2` (`0.0025 → 0.012 kg·m²`) | −0.60 | Negligible at fixed `1.30 kg` mass |
| **`diameter × gain` interaction** | **+13.90** | Mirrors MuJoCo's positive `diameter × gain` interaction |

### 2b. Complete 3-Caster × 2-Diameter Anchor Matrix (Frozen M2 `BallSteerFP32`)

| Anchor | Mass (kg) | `I` (`kg·m²`) | MuJoCo `lag=0` | MuJoCo `lag=160 ms` | Gazebo DART (4 sc.) | Gazebo Full |
|---|---:|---:|---:|---:|---:|---:|
| `250 mm legacy_ball` (orig.) | 0.35 | 0.00365 | — | — | **38.2%** | **0/4** |
| `250 mm legacy_ball` | 1.30 | 0.01354 | 100.0% (4/4) | 71.9% (1/4) | **95.2%** | **3/4** |
| `250 mm stock_axle` | 1.30 | 0.01354 | 52.4% (0/4) | 48.6% (0/4) | **66.8%** | **0/4** |
| `250 mm pom25_ball` | 1.30 | 0.01354 | 10.4% (0/4) | 31.3% (0/4) | **18.1%** | **0/4** |
| `600 mm legacy_ball` | 1.30 | 0.07800 | 93.3% (3/4) | 100.0% (4/4) | **100.0%** | **4/4** |
| `600 mm stock_axle` | 1.30 | 0.07800 | 32.8% (0/4) | 41.7% (0/4) | **78.3%** | **0/4** |
| `600 mm pom25_ball` | 1.30 | 0.07800 | **88.9% (3/4)** | **71.9% (0/4)** | **44.5%** | **0/4** |

### 2c. `pom25_ball` Static Housing-Lip Clearance vs Ball Diameter

| Ball Diameter (mm) | `caster_housing_body` gap (mm) | `caster_housing_lip_rear` gap (mm) | `caster_housing_lip_front` gap (mm) | Safe for `pom25_ball`? |
|---:|---:|---:|---:|---|
| 250 | 2.97 | **0.42** | 10.59 | No — rear lip snags on small pitch |
| 350 | 4.91 | 1.59 | 8.91 | Marginal |
| 450 | 6.04 | 2.30 | 7.98 | Yes |
| 600 | 7.03 | **2.95** | 7.19 | **Yes (design target)** |
| 650 | 7.25 | **3.10** | 7.02 | **Yes (design target)** |

---

## 3. Reproducible Commands

```bash
# MuJoCo full 2^5 factorial + 3-caster anchors (realistic 160 ms shield lag)
PYTHONPATH=. python3 -m sim.gazebo.ball_transfer_bench \
  --engine mujoco --shield-lag-s 0.16 --workers 8 --out /tmp/transfer-mujoco-lag160.json

# MuJoCo low-lag regime (Gazebo-matched)
PYTHONPATH=. python3 -m sim.gazebo.ball_transfer_bench \
  --engine mujoco --shield-lag-s 0.0 --workers 8 --out /tmp/transfer-mujoco-lag0.json

# Local Gazebo Harmonic/DART anchors + 2x2x2 factorial via Podman
PYTHONPATH=. python3 -m sim.gazebo.ball_transfer_bench \
  --engine gazebo --workers 4 --out /tmp/transfer-gazebo.json
```
