# Grip-Aware Controlled Wheelies & Ground Acrobatics FP32 Policy

> Simulation-only 3D MuJoCo qualification; zero physical robot actuation. See [SECURITY.md](../SECURITY.md).

## Physical Envelope: 100% Stock vs. Rear-Ballasted mBot2

Using the canonical STEP-refined 3D rigid-body twin ([sim/mujoco/robot_model.py](../sim/mujoco/robot_model.py), [openmbot/model/mbot2_spec.py](../openmbot/model/mbot2_spec.py)) and geared DC motor envelope (`stall_torque = 0.145 N·m/wheel`, `brake_torque = 0.115 N·m/wheel`, `free_speed = 350 RPM = 36.65 rad/s ≈ 1.18 m/s`, first-order voltage lag `15–28 ms`, L/R motor asymmetry `±3.5%`):

| Hardware Configuration | Total Mass | CoM `(x, z)` from Axle | Inverted-Pendulum Equilibrium Pitch `atan2(x, z)` | First Rear Floor Contact | Wheelie Physics Regime |
|---|---:|---:|---:|---:|---|
| **Config 1 — 100% Stock mBot2** | `502.1 g` | `(+20.56 mm, +14.44 mm)` | `54.9°` (blocked by rear bracket) | `30.5°` (`rear_flange`), `31.0°` (`side_plate`) | **Dynamic accelerating wheelie**, **10/15/20 mm curb-hop**, and **180° drift J-turn** |
| **Config 2 — Rear-Ballasted mBot2 (`+95 g` at `(-64, 0, +42) mm`)** | `597.1 g` | `(+7.10 mm, +18.82 mm)` | **`20.7°`** (`22.7 mm` caster clearance, **`10.3°`** rear margin) | `31.0°` (`rear_flange`) | **Continuous multi-second inverted-pendulum two-wheel balance + commanded driving & turning** |

- **Why stock mBot2 cannot statically balance**: at every pitch angle below the `30.5°` rear-flange stop, the stock CoM remains forward of the wheel axle (`x' > 0`), exerting a nose-down gravity torque (`0.101 N·m` at `0°`, `0.078 N·m` at `16°`). Hovering on two wheels therefore requires continuous forward wheel acceleration (`~0.5–0.7 s` until motor back-EMF reaches `350 RPM`, extended via a brief reverse weight-shift pre-roll).
- **Why `+95 g` rear ballast unlocks continuous balance**: bolting `95 g` (`20 × 60 × 16 mm`) onto the rear upper aluminum bracket ears shifts the equilibrium pitch to `20.7°` — resting stably on the caster at `0°`, lifting the caster `22.7 mm` off the floor at balance, and keeping `10.3°` of clearance before the rear flange touches at `31.0°`.

## Causal Sensors, Architecture & Memory Budget

[firmware/core/wheelie_fp32.h](../firmware/core/wheelie_fp32.h) (strict C99 `-O2 -Wall -Wextra -Werror -Wshadow -Wconversion -Wdouble-promotion -Wvla`, zero heap, **0 B static internal DRAM**, **484 B `.rodata` ≤ 512 B**) and its bit-accurate zero-NumPy MicroPython/CPython mirror [firmware/core/wheelie_fp32.py](../firmware/core/wheelie_fp32.py) (`< 1e-5` parity, `< 5000 ns` inference) fuse **100% stock sensors** with zero privileged ground truth:

- **Shared traction tracker**: `WheelieStateTracker` wraps `TractionStateTracker` ([firmware/core/traction_fp32.py](../firmware/core/traction_fp32.py)) directly, applying causal gravity compensation (`a_lin_x = sf_x - g * sin(pitch_est)`) so `20°+` nose-up pitch never corrupts slip estimation.
- **Causal 200 Hz IMU pitch filter**: subtracts causal encoder acceleration (`a_wheel_ema`) from `sf_x` before computing the accelerometer tilt correction, eliminating forward-acceleration pitch bias during dynamic wheelies.
- **10 causal inputs**: `[pitch_rad, pitch_rate, v_wheel, w_yaw, a_mismatch, v_slip_est, yaw_slip, imu_hf_vib, prev_v, target_pitch]`.
- **Two distilled FP32 modes inside 484 B `.rodata`**:
  - `WHEELIE_MODE_STOCK` (`0`): `10 -> 4 -> 2` (`54` FP32 params = `216 B`) — unified controller for dynamic wheelie, curb-hop, and drift J-turn.
  - `WHEELIE_MODE_BALLASTED` (`1`): `10 -> 5 -> 2` (`67` FP32 params = `268 B`) — inverted-pendulum balance + commanded forward/turn driving.
- **Strictly bounded motor outputs**: `u_v = tanh(o0)`, `u_w = tanh(o1)`, `u_left = clamp(u_v - u_w, -1, 1)`, `u_right = clamp(u_v + u_w, -1, 1)`.

## 3D MuJoCo Disjoint Held-Out Results (12 Unseen Episodes)

Evaluated by [sim/mujoco/wheelie_acrobatics_train.py](../sim/mujoco/wheelie_acrobatics_train.py) across **20 train + 12 disjoint unseen held-out episodes** (`3` per manoeuvre) with randomized surface friction, motor lag, torque scale, L/R asymmetry, bar-localization noise, and ballast mounting tolerances:

### Config 1 — 100% Stock mBot2 (9 Disjoint Held-Out Episodes)

| Method | Params / `.rodata` | Stock Composite | `stock_dynamic_wheelie` (`μ = 0.45..0.95`) | `stock_curb_hop` (`10 / 15 / 20 mm`) | `stock_drift_jturn` (`μ = 0.35..0.60`) |
|---|---:|---:|---|---|---|
| `W0_open_loop_blast` | 0 / 0 B | `-11.47` | `band=0.145 s`, `hov=0.429 s`, `slams=1.0`, `peak_slip=0.687 m/s`, `max_p=28.5°` | **`0.0%` (`0/3`)** — snags on all 3 bars | `33.3%` ok, `t180=1.99 s`, `err=35.0°`, `exit=0.24 m` |
| `W1_classical_pitch_pd` | 0 / 0 B | `69.92` | `band=0.356 s`, `hov=0.489 s`, `slams=0.0`, `peak_slip=0.709 m/s`, `slip=25.6%` | `100.0%` (`3/3`), `slams=0.0` | `100.0%` ok, `t180=0.94 s`, `err=0.7°`, `exit=0.44 m`, `slams=1.0` |
| `W2_teacher_10h` (teacher) | 132 / 528 B | `57.73` | `band=0.371 s`, `hov=0.539 s`, `slams=0.0`, `peak_slip=0.565 m/s` | `66.7%` (`2/3`), `slams=0.7` | `100.0%` ok, `t180=0.78 s`, `err=1.2°`, `exit=0.74 m` |
| **`W2_wheelie_fp32` (`4h`, shipped)** | **54 / 216 B** | **`77.17` (`+7.25` vs `W1`)** | **`band=0.371 s`**, `hov=0.473 s`, **`slams=0.0`**, **`peak_slip=0.369 m/s` (`-48%` vs `W1`)**, `slip=19.0%`, `max_p=19.9°` | **`100.0%` (`3/3`)**, **`slams=0.0`**, `caster_clear=29.2–35.9 mm` | **`100.0%` ok**, **`t180=0.77 s` (`-18%` vs `W1`)**, **`err=0.8°`**, **`exit=0.90 m` (`2.0×`)**, `max_roll=1.0°`, `slams=0.0` |

#### Held-Out `stock_curb_hop` Breakdown (`10 mm`, `15 mm`, `20 mm` Square Floor Lips)

| Bar Height / Surface `μ` | `W0_open_loop_blast` (flat drive) | `W1_classical_pitch_pd` | **`W2_wheelie_fp32` (shipped)** |
|---|---|---|---|
| **`10 mm`** (`μ = 0.89`) | Snagged (`max_x = 0.356 m`, `caster = 3.4 mm`) | Cleared (`max_x = 0.841 m`, `slams = 0`) | **Cleared** (`max_x = 1.500 m`, `caster_clear = 29.2 mm`, `max_p = 22.4°`, **`slams = 0`**) |
| **`15 mm`** (`μ = 0.82`) | Snagged (`max_x = 0.298 m`, `caster = 0.9 mm`) | Cleared (`max_x = 0.755 m`, `slams = 0`) | **Cleared** (`max_x = 1.455 m`, `caster_clear = 30.1 mm`, `max_p = 23.0°`, **`slams = 0`**) |
| **`20 mm`** (`μ = 0.68`) | Snagged (`max_x = 0.324 m`, `caster = 2.0 mm`) | Cleared (`max_x = 0.618 m`, `slams = 0`) | **Cleared** (`max_x = 1.200 m`, `caster_clear = 35.9 mm`, `max_p = 26.7°`, **`slams = 0`**) |

### Config 2 — Rear-Ballasted mBot2 (`+95 g`, 3 Disjoint Held-Out 8.0 s Episodes, `μ = 0.58..0.93`)

| Method | Params / `.rodata` | Composite Score | Balance % (of `7.55 s` post-pop) | Rear Slams | Caster Touches | Speed Err (`v_err`) | Yaw Err | Peak Tire Slip |
|---|---:|---:|---:|---:|---:|---:|---:|---:|
| `W0_open_loop` | 0 / 0 B | `-506.78` | `0.4%` (`0.03 s`) | `14.3` | `3743.0` | `0.102 m/s` | `17.9°` | `0.962 m/s` |
| `W1_classical_lqr_pd` | 0 / 0 B | `28.71` | `91.9%` (`6.94 s`) | `125.3` | `0.0` | `0.306 m/s` | `3.5°` | `0.663 m/s` |
| `W2_teacher_8h` (teacher) | 106 / 424 B | `105.21` | `100.0%` (`7.55 s`) | `0.0` | `0.0` | `0.079 m/s` | `5.6°` | `0.027 m/s` |
| **`W2_wheelie_fp32` (`5h`, shipped)** | **67 / 268 B** | **`106.98` (`+78.27` vs `W1`)** | **`100.0%` (`7.55 s`)** | **`0.0`** | **`0.0`** | **`0.039 m/s` (`-87%`)** | `6.0°` | **`0.027 m/s` (`-96%`)** |

## Timestep Convergence (`dt = 0.001 s`, 4 Unseen Episodes)

| Config & Method | Composite Score | Key `dt = 0.001 s` Metrics |
|---|---:|---|
| Stock `W0_open_loop_blast` | `13.29` | Wheelie `band=0.111 s` (`5` slams, `31.4°`); Curb `15 mm`: **`0/1` snagged**; J-turn `t180=0.94 s`, `err=10.2°` |
| Stock `W1_classical_pitch_pd` | `75.88` | Wheelie `band=0.391 s` (`peak_slip=0.671 m/s`); Curb `15 mm`: `1/1`; J-turn `t180=0.94 s`, `err=1.2°` |
| **Stock `W2_wheelie_fp32` (shipped)** | **`80.00`** | **Wheelie `band=0.417 s` (`0` slams, `peak_slip=0.295 m/s`, `17.8°`)**; **Curb `15 mm`: `1/1` (`0` slams)**; **J-turn `t180=0.76 s`, `err=2.0°`, `exit=0.90 m`** |
| Ballasted `W0_open_loop` | `-502.84` | `balance = 0.6%` (`0.045 s`), `29` rear slams, `7468` caster touches |
| Ballasted `W1_classical_lqr_pd` | `-18.69` | `balance = 85.5%` (`6.45 s`), **`526` rear slams**, `v_err = 0.136 m/s`, `peak_slip = 0.928 m/s` |
| **Ballasted `W2_wheelie_fp32` (shipped)** | **`106.03`** | **`balance = 100.0%` (`7.55 / 7.55 s`)**, **`0` rear slams**, **`0` caster touches**, **`v_err = 0.050 m/s`**, **`peak_slip = 0.017 m/s`** |

## Reproducing & Verification

```bash
PYTHONPATH=. python3 sim/mujoco/wheelie_acrobatics_train.py \
  --workers 10 --gens 14 --pop 18 \
  --export-h firmware/core/wheelie_fp32.h \
  --sync-py firmware/core/wheelie_fp32.py

PYTHONPATH=. pytest -q tests/test_wheelie_fp32.py tests/test_ram_budget.py
```
