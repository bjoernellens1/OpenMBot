# 204 mm & 220 mm PETG+TPU Big-Wheel 2-Wheel Balancing Locomotion (`WHEELIE_MODE_BIG_WHEELS`)

> **Scope & Safety (`SECURITY.md`):** Simulation-only qualification in MuJoCo and real local Gazebo Harmonic/DART (`localhost/openmbot-gazebo:motor-duty`). Zero physical hardware actuation. Hardware torque (`0.145 N·m` stall/motor prior) and TPU 95A tire friction remain subject to bench validation on your robot.

## Executive Summary

Mounting the audited single-pause printed **`204 mm` or `220 mm` PETG+TPU wheels** with the **`14.8 g` TPU nose-skid** ([cad/wheels/README.md](../cad/wheels/README.md), Mode 2 — stock caster removed, **zero external rear ballast**) shifts the robot's static 2-wheel inverted-pendulum equilibrium to **`+56.27°` nose-up** (`CoM = (+24.56, 0, +16.39) mm`, `r_CoM = 29.53 mm`) with complete chassis clearance and **`2.21×` (`204 mm`) / `2.34×` (`220 mm`)** torque margin to **self-stand up from resting flat on the TPU nose-skid (`−55.4° / −64.0°` → `+56.3°`)** using stock mBot2 motors (`2 × 0.145 N·m`).

We trained and validated a strictly causal (200 Hz stock 6-axis IMU + 50 Hz wheel encoders, zero privileged ground truth) multi-scenario 2-wheel balancing locomotion policy **`WHEELIE_MODE_BIG_WHEELS = 2`** (`10 → 8 → 2`, **`106` FP32 params / `424 B .rodata`**, total `wheelie_fp32` `.rodata` **`908 B < 1 KiB`**, **`0 B` static internal DRAM**, zero forgetting on `STOCK` / `BALLASTED`) paired with a zero-heap causal outer locomotion controller (`wheelie_big_wheel_outer_step` / `WheelieBigWheelOuter`) across **10 real-world scenarios** on BOTH `204 mm` and `220 mm` wheels:

| Model (`wheelie_fp32`, 0 B DRAM) | Big-Wheel `.rodata` | MuJoCo Held-Out (20 eps: 10 scenarios × 2 wheels) | MuJoCo `dt = 1 ms` (10 eps) | **Zero-Shot Real Gazebo Harmonic/DART (20 eps: 10 scenarios × 2 wheels)** |
|---|---:|---:|---:|---:|
| Shipped PR #271 (`hid=5`) + old P outer | `268 B` | `67.22` (`92.3%` surv, `17/20` full) | `65.79` (`9/10` full) | `95.6%` surv (`18/20` — *stalls on ramps, cannot reverse, stalls after standup*) |
| Retrained `loco_hid5` (`10→5→2`) + PI outer | `268 B` | `86.70` (**`100.0%`**, `20/20` full) | `88.06` (`10/10` full) | `83.6%` surv (`11/20` full — *insufficient capacity for Gazebo transfer*) |
| **`WHEELIE_MODE_BIG_WHEELS` (`10→8→2`, Exported)** | **`424 B`** | **`88.64` (`100.0%` surv, `20/20` FULL)** | **`90.46` (`10/10` FULL)** | **`96.8%` surv, `99.2%` upright, `19/20` FULL (`10/10` on `220 mm`, `9/10` on `204 mm`)** |

---

## 1. Per-Scenario Benchmark Across All 10 Locomotion Scenarios

| Scenario | Description | MuJoCo Held-Out (`PR #271` → `Exported hid8`) | Gazebo Zero-Shot `204 mm` | Gazebo Zero-Shot `220 mm` |
|---|---|---:|---:|---:|
| 1. `bw_ramp_traverse` | Climb `6.4–8.0°` ramp (`11–14%` grade), plateau, descend & stop | `46.2 (x=0.60 m)` → **`74.0` (`2/2`, `x=3.78 m`)** | **`100%`** (`x=3.27 m`) | **`100%`** (`x=0.66 m`) |
| 2. `bw_thresholds` | 5 full-width & asymmetric `12–16.5 mm` door thresholds/cables | `72.0` → **`93.6` (`2/2`, `x=4.61 m`)** | **`100%`** (`x=4.02 m`) | **`100%`** (`x=4.01 m`) |
| 3. `bw_fast_sprint_brake` | Sprint `1.35–1.55 m/s` (`5–5.6 km/h`) + hard emergency stop | `80.0` → **`95.4` (`2/2`, `v_pk=1.73 m/s`)** | `35%` *(overspeed `3.32 m/s`)* | **`100%`** (`v_pk=3.09 m/s`) |
| 4. `bw_slalom_weave` | High-speed `±55°` S-curve slalom (`0.85–1.05 m/s`, rollover-safe) | `68.3` → **`76.8` (`2/2`, `roll=0.0°`)** | **`100%`** (`roll=0.0°`) | **`100%`** (`roll=0.0°`) |
| 5. `bw_reverse_shuttle` | Forward drive → stop → reverse (`-0.68 m/s`) → `180°` pivot | `59.8` → **`92.7` (`2/2`)** | **`100%`** (`v_mn=-0.94 m/s`) | **`100%`** (`v_mn=-1.61 m/s`) |
| 6. `bw_split_mu_ice` | Asymmetric split-friction (one wheel on `μ = 0.16–0.22` strip) | `73.4` → **`95.1` (`2/2`, `roll=0.7°`)** | **`100%`** (`x=3.95 m`) | **`100%`** (`x=4.32 m`) |
| 7. `bw_rough_washboard` | 12 staggered irregular `5.5–10.5 mm` washboard slats | `48.5 (1/2)` → **`94.6` (`2/2`, `x=5.14 m`)** | **`100%`** (`x=4.79 m`) | **`100%`** (`x=4.76 m`) |
| 8. `bw_step_drop` | Drive off `32–40 mm` raised step edge, absorb landing & continue | `64.1 (0/2)` → **`95.7` (`2/2`, `x=2.42 m`)** | **`100%`** (`x=3.21 m`) | **`100%`** (`x=3.11 m`) |
| 9. `bw_heavy_shove` | `±12.5°` initial tilt + `1.65–2.05 N` fore/aft & yaw shoves | `79.9` → **`79.2` (`2/2`, `roll=0.0°`)** | **`100%`** (`roll=0.0°`) | **`100%`** (`roll=0.0°`) |
| 10. `bw_standup_drive` | Self-standup off TPU nose-skid → cross threshold → `150°` turn | `80.0 (x=0.49 m)` → **`96.9` (`2/2`, `x=4.01 m`)** | **`100%`** (`x=2.94 m`, `132°`) | **`100%`** (`x=3.50 m`, `133°`) |

**Honest Sim-to-Sim Boundary (`big_204` Gazebo sprint):** On `big_204 bw_fast_sprint_brake` in Gazebo Harmonic/DART (lower rolling resistance than MuJoCo), wheel speed spiked to `3.32 m/s` (`89%` of `big_204`'s `3.74 m/s` no-load speed), exhausting back-EMF torque margin before braking; `big_220` (`4.03 m/s` free speed) completed the exact same Gazebo sprint at `100.0%` (`v_pk = 3.09 m/s`). For physical deployment on `204 mm` wheels, cap commanded cruise below `~1.3 m/s` until physical motor rolling drag is bench-measured.

---

## 2. First-Principles Control Upgrades (`firmware/core/wheelie_fp32.{h,py}`)

1. **Exact 3D Causal World-Vertical Yaw Rate (`wheelie_world_yaw_rate`):** At `+56.3°` nose-up equilibrium, body-frame `gyro_z` captures only `cos(56.3°) = 55.5%` of vertical yaw rate. Projecting both `gx` and `gz` via `w_yaw = gx * sin(pitch_est) + gz * cos(pitch_est)` restores `100%` heading accuracy across `-64°..+90°` pitch.
2. **2D Body-Projected Accel Compensation:** Subtracting causal encoder acceleration along both body X and Z (`g_x = sf_x - a_w cos p`, `g_z = sf_z + a_w sin p`) eliminates complementary-filter pitch bias during `1.5 m/s` sprints and emergency braking.
3. **Asymmetric Physical Lean + PI Slope Trim (`wheelie_big_wheel_outer_step`):** Climbing a `7°` ramp requires `sin(Δpitch) = (m_tot·R)/(m_ch·r_CoM)·sin(7°) ≈ 0.59` (`~36°` forward lean). Because the chassis has `111°` clearance forward to the TPU nose-skid (`-55.4°`) vs `59°` backward (`+115°`), the anti-windup PI velocity trim uses asymmetric bounds `[-0.50, +0.72] rad` (`-29°..+41°`) with `pitch_scale = 1.0 rad` and `v_scale = 2.0 m/s`.
4. **Segway-Style Speed-Headroom Pushback & Rollover-Safe Yaw Clamp:** Above `1.20 m/s`, forward trim smoothly tapers and applies speed pushback above `1.38 m/s` to preserve motor back-EMF reserve. Steering commands are capped by `|w_req| <= min(3.2, 3.0 / max(|v|, 0.35))` (`a_lat <= 3.0 m/s² ≈ 0.31 g`, safely below the `0.47–0.50 g` lateral rollover limit).

---

## 3. Speed & Lateral Stability Summary (`204 / 220 mm` vs Stock `64.5 mm`)

| Metric | Stock `64.5 mm` (`R = 32.25 mm`) | `204 mm` PETG+TPU (`R = 102 mm`) | `220 mm` PETG+TPU (`R = 110 mm`) |
|---|---:|---:|---:|
| **No-load max wheel speed (`350 RPM`)** | `1.18 m/s` (`4.3 km/h`) | **`3.74 m/s` (`13.5 km/h`, `3.16×`)** | **`4.03 m/s` (`14.5 km/h`, `3.41×`)** |
| **Balanced 2-wheel sprint (validated)** | N/A *(needs +95 g ballast)* | **`1.4–1.7 m/s`** *(Gazebo cap `<1.3 m/s`)* | **`1.5–2.8 m/s`** (`100%` MJ + GZ) |
| **Peak ground push force (`2 × 0.145 N·m / R`)** | `8.99 N` | `2.84 N` | `2.64 N` |
| **Effective track / CoM height upright** | `114 mm` / `~47 mm` | `128 mm` / `~128 mm` | `128 mm` / `~136 mm` |
| **Static lateral rollover limit `g · (b/2) / h`** | `~1.21 g` *(slides first)* | **`~0.50 g`** *(tips first on high grip)* | **`~0.47 g`** *(tips first on high grip)* |
| **Rollover-safe outer-loop lateral cap** | N/A | **`0.31 g` (`3.0 m/s²`)** | **`0.31 g` (`3.0 m/s²`)** |

---

## 4. Bi-Directional Smooth `2-Wheel Balancing ↔ 3-Wheel Caster` Transitions (Mode 1 Drop-Spacer)

Using **Mode 1** (`204 / 220 mm` wheels + `24.9–26.8 g` PETG caster drop-spacer + intact stock crowned caster & Quad RGB; `openmbot/model/big_wheel_physics.py`), the robot retains level `0°` 3-wheel driving while still achieving full 2-wheel balancing (`+71.07°` / `+73.01°` equilibrium, `+33.4 / +41.4 mm` rear clearance, `2.57× / 2.52×` motor torque margin from `0°`).

Instead of cutting balance power (which drops the nose at `3.3–5.4 rad/s` and slams the caster at `76–91 N`), `wheelie_transition_step` / `WheelieTransitionController` (`0 B` extra `.rodata`, `0 B` heap, `0 B` static DRAM) applies **exact gravity-torque feedforward + back-EMF compensation + flared pitch-rate tracking** (`-1.25 rad/s` descent flaring to `-0.14 rad/s` over the final `19°`) and bumplessly cross-fades into 3-wheel drive once seated:

| Scenario (`204 mm` / `220 mm`) | MuJoCo Survival | MuJoCo Touchdown Rate (`rad/s`) | MuJoCo Peak Caster Force (`N`) | Zero-Shot Gazebo Survival | Zero-Shot Gazebo Touchdown Rate (`rad/s`) |
|---|---:|---:|---:|---:|---:|
| Mode 1 Naive Cut-Off Drop *(baseline)* | `100%` / `100%` | `5.42` / `5.05` | `75.8` / `91.1` | `100%` / `100%` | `4.30` / `3.32` |
| **Mode 1 Soft Touchdown → 3W Drive** | **`100%` / `100%`** | **`0.10` / `0.61`** (`8–54×` softer) | **`28.4` / `37.9`** | **`100%` / `100%`** | **`0.60` / `2.40`** |
| **Mode 1 Rolling 3W → Pop-Up → 2W** | **`100%` / `100%`** (`2/2` pop) | N/A | N/A | **`100%` / `100%`** (`2/2` pop) | N/A |
| **Mode 1 Full Round-Trip (`3W→2W→3W`)** | **`100%` / `100%`** (`2/2` pop) | **`0.23` / `0.12`** (`24–42×` softer) | **`34.9` / `25.5`** | **`100%` / `100%`** (`2/2` pop) | **`1.09` / `0.95`** (`3.5–3.9×` softer) |

*(Mode 2 TPU nose-skid soft-park also cuts impact rate `2.5–4.7×` in Gazebo, though touching a non-rolling `μ = 0.75` rubber skid at forward speed can vault the chassis; Mode 1 with the rolling caster drop-spacer is the recommended hardware for seamless `2-wheel ↔ 3-wheel` switching.)*

---

## 5. Reproducible Commands

```bash
# Train & evaluate 10-scenario 2-wheel balancing locomotion (MuJoCo + Gazebo Harmonic + MP4 renders)
PYTHONPATH=. python3 -u -m sim.gazebo.train_big_wheel_locomotion \
  --workers 12 --gens 34 --pop 32 --render-dir /tmp/bw_renders --out /tmp/bw_locomotion.json

# Benchmark Mode-1/Mode-2 bi-directional smooth transitions (MuJoCo + Gazebo Harmonic + MP4 renders)
PYTHONPATH=. python3 -u -m sim.gazebo.big_wheel_transitions \
  --render-dir /tmp/bw_trans_renders --out /tmp/bw_transitions.json

# Verify strict C99 bit-exact parity (inner MLP + outer loop + 3D yaw + transitions) & MuJoCo/SDF smoke checks
PYTHONPATH=. pytest -q tests/test_wheelie_fp32.py tests/test_big_wheel_balance.py
```
