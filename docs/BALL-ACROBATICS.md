# Ball Terrain Acrobatics Frontier (Stock mBot2 on Free Sphere)

> Simulation-only 3D MuJoCo qualification; zero physical robot actuation. See [SECURITY.md](../SECURITY.md).

## Overview & Stock-Hardware Physical Setup

This study quantifies **how much terrain acrobatics an unmodified stock mBot2 balanced on a freely rolling sphere can physically achieve** under realistic onboard sensing and actuation constraints—with **zero privileged ground truth** supplied to any controller:

- **Robot**: Unmodified STEP-refined stock mBot2 (`m = 0.552 kg`, driven wheels `r_w = 0.032 m`, caster at `x = +60.1 mm`, placed in caster-trailing orientation for stable forward ball transport).
- **Spheres**:
  - **Standard ball (`BALL_250`)**: `250 mm` diameter (`R = 0.125 m`), `m = 0.35 kg`, hollow shell (`I = 2/3 m R²`), PVC-tire friction `μ_tire = 0.75`, caster friction `0.40`, floor friction `0.85`, compliant contact (`contact_time_s = 0.032 s`, `damping_ratio = 0.30`).
  - **Gym ball (`BALL_480`)** (residential staircase study): `480 mm` diameter (`R = 0.240 m`), `m = 0.95 kg`, hollow shell (`I = 2/3 m R²`).
- **Actuation & Lag**: 50 Hz control loop feeding a **100–180 ms** randomized shield lag (1-frame `20 ms` bus delay + first-order shield actuator lag) into the 1 kHz `ShieldDrive` DC motor plant (`0.145 N·m` stall torque/wheel, `0.115 N·m` brake torque, `350 RPM` free speed, duty cap `0.85`).
- **100% Causal Stock Sensors**: 200 Hz CyberPi IMU (fused gravity roll/pitch, 3-axis gyro, 3-axis body accelerometer at `IMU_OFFSET` with Gaussian noise, smoothed into 50 Hz control) + 50 Hz `1°`-quantized wheel encoders + previous command memory + operator mission reference `(v_cmd, w_cmd)`.

## Policy Architecture & Firmware Footprint

[firmware/core/ball_acro_fp32.h](../firmware/core/ball_acro_fp32.h) (`BA1_acro_fp32`) and its zero-NumPy bit-accurate Python mirror [firmware/core/ball_acro_fp32.py](../firmware/core/ball_acro_fp32.py) (`BallAcroFP32`):

- **Architecture**: `18 -> 12 (tanh) -> 2` with a `2 × 18` linear skip connection (`out = clamp(W_lin x + W2 tanh(W1 x + B1) + B2, ±0.85)`).
- **18 Causal Inputs**: `roll`, `pitch_err`, `gx`, `-gy`, `gz`, peak vertical impact shock `(az - g)`, filtered `ax` & `ay`, wheel encoder `w_mean` & `w_diff`, velocity tracking error `v_err`, leaky velocity integral `v_int` (causal slope/resistance estimator), causal IMU-integrated heading error `yaw_err`, yaw-rate command `w_cmd`, causal impact envelope `impact_env`, Smith-predictor lag memory `prev_common` & `prev_diff`, and caster-trail bilinear coupling `w_mean * roll`.
- **Footprint**: **290 FP32 parameters = 1,160 B `.rodata`** (`<= 1,536 B` budget), **0 B static internal DRAM**, zero heap.
- **Strict C99 & Speed**: Compiles warning-clean under `-O2 -Wall -Wextra -Werror -Wshadow -Wconversion -Wdouble-promotion -Wvla`, matches Python parity to `< 1e-5`, and runs in **`140.2 ns`** per inference on host (`< 5,000 ns` budget).

## Complete Acrobatics Feasibility Frontier (7 Core Regimes + Residential Staircases)

Evaluated in 3D MuJoCo ([sim/mujoco/ball_acrobatics.py](../sim/mujoco/ball_acrobatics.py)) on a **21-episode disjoint unseen held-out frontier** (7 core regimes), a **4-episode normal residential staircase frontier** (`rise = 170 mm`, `tread = 280 mm`, 4 steps), and an **8-episode `dt = 0.001 s` convergence check** after two-stage evolution on 24 randomized training episodes.

| Regime | Tested Tiers | `BA0_classical` Frontier | `BA1_acro_fp32` Frontier | `dt = 0.001 s` Check (`BA1`) | Governing Physical Limit |
|---|---|---|---|---|---|
| **1. `ramp_climb`** | `3°, 6°, 9°, 12°` (probe `3°–9°`) | Passes **`6.0°`** (`x=+1.01 m`, `z=+90 mm`); stalls at `7°+` | Passes **`5.5°`** (`x=+1.04 m`, `z=+85 mm`); climbs `+64 cm` balanced on `6.0°`; stalls at `7°+` | `6°`: `6.00 s` survival, yawed off climb line | Steady perch angle `sin(φ) = ((m_r+m_b)/m_r) sin(α) = 1.634 sin(α)` requires `φ ≈ 10°–20°` at `6°–12°`; dynamic pitch/caster clearance + `140 ms` shield lag phase margin caps sustained climb near **`~6°`** (well below `μ=0.75` friction ceiling `21°`) |
| **2. `ramp_descend`** | `4°, 8°` (descend & brake) | `0/2` pass; loses balance braking (`4.83 s` on `4°`, `3.11 s` on `8°`) | `0/2` pass; descends `1.80 m` (`4°`, `4.47 s`, `v_max=0.61 m/s`) & `1.31 m` (`8°`, `2.93 s`, `v_max=0.89 m/s`) before braking yaw-out | `8°`: `3.00 s` (`x=+1.34 m`, yaw-out) | Braking on downhill slope drives `w_mean -> 0` (losing caster-trail stabilization); `140–160 ms` lag causes reverse-pitch + yaw coupling instability above `~0.6 m/s` downhill speed |
| **3. `banked_traverse`** | `4°, 8°` cross-slope | `0/2` pass (`3.80 s` on `4°`, `2.61 s` on `8°`) | **Passes `4°`** (`6.00 s`, `x=+2.07 m`, `|y|=0.15 m`, `yaw=-1.2°`); **survives full `6.00 s` on `8°`** (`x=+2.04 m`, `yaw=-7.2°`, `|y|=0.265 m`, `1.5 cm` past `25 cm` corridor) | `8°`: **full `6.00 s` survival** (`x=+2.02 m`, `yaw=-0.9°`, `|y|=0.31 m`) | Nonholonomic lateral-roll constraint: differential-drive chassis has zero direct lateral force and must crab-yaw into the bank (`|y|` drift grows linearly with `sin(β)`) |
| **4. `obstacle_bar`** | `10, 18, 28, 40 mm` (probe `10–28 mm`) | Passes **`10 mm`** (`22.2°` contact angle); stops on crest at `18 mm` (`x=0.56 m`) | **Passes & recovers up to `14 mm`** (`26.3°`, `6.00 s`, `x=+2.67 m`); **physically rolls OVER `16–18 mm`** (`29.9°`, `x=+0.78 m` past `0.55 m` bar) before post-landing shock; blocked at `22–40 mm` | `18 mm`: clears bar (`x=+0.78 m`), post-landing shock at `2.36 s` | Geometric sphere-bar contact angle `cos(θ) = (R - h/2)/(R + h/2)`: `10 mm -> 22.2°`, `18 mm -> 29.9°`, `28 mm -> 37.3°`, `40 mm -> 44.6°`. Impact pitch shock unseats chassis at `16–18 mm`; geometric wall + `7.2 mm` deck clearance blocks `>= 22 mm` |
| **5. `step_drop`** | `20, 35, 50 mm` (probe `20–120 mm`) | `0/3` pass (lands, then loses yaw/roll at `3.34–5.34 s`) | **Passes `20, 35, 45, 50, 60 mm`** (`6.00 s`, `x=+1.96..2.05 m`) at `140 ms` lag (`20 & 35 mm` pass held-out; `50 mm` fails at `160 ms` lag, **passes at `150 ms` `dt=1 ms`**); ceiling **`60 mm` (`0.48 R`)**, fails at `70 mm+` | **`50 mm`: PASS** (`6.00 s`, `x=+2.00 m`, `|y|=0.09 m`) | Vertical landing impulse + elastic ball rebound (`e ≈ 0.35`) excites heave/pitch oscillation; above `60 mm` (`0.48 R`) rebound kinetic energy exceeds `140 ms`-lagged pitch damping authority |
| **6. `washboard`** | `12, 18 mm` @ `28 cm` spacing (probe `10–18 mm`) | `0/3` pass (`0–2` bumps, falls at `2.21–2.84 s`) | **Passes `10 mm` (`6` bumps) & `12 mm` (`5` bumps, `6.00 s`, `x=+1.94 m`)** at `120–140 ms` lag; `2` bumps at `170 ms` lag; blocked at `14–18 mm` | **`12 mm`: PASS** (`6.00 s`, **`5` bumps**, `x=+1.96 m`) | Periodic `~1.2 Hz` bump excitation near ball-robot pitch natural frequency (`~1.5 Hz`) induces resonance; at `>= 14 mm` consecutive bump shocks outpace `140 ms` shield lag |
| **7. `crown_pirouette`** | `±360°` at `115, 145, 175 ms` lag | `0/3` pass (falls at `1.6–2.4 s`, `<150°`) | **Passes `115 ms` lag (`6.50 s`, `-592°` total, `360°` in `4.90 s`, peak `225°/s`)**; completes **`>360°` in all 3 lag tiers** (`+373°` in `4.82 s` at `145 ms`; `-389°` in `5.07 s` at `175 ms`) | **`+360°` (`140 ms`): PASS** (`6.50 s`, **`-579°`**, `360°` in `4.91 s`) | Sustained differential torque induces roll-yaw coupling; above `~145 ms` lag, centrifugal/roll drift accumulates after `~5 s` of continuous spinning |
| **8. `staircase_down`** *(residential `170×280 mm`, 4 steps)* | `R=0.125 m` (`250 mm`) vs `R=0.240 m` (`480 mm`) | `250 mm`: `1/4` steps (`3.05 s`); `480 mm`: `1/4` steps (`3.62 s`) | **`250 mm`: `2/4` steps** (`351 mm` drop, `x=+0.83 m`); **`480 mm`: `3/4` full stairs** (`504 mm` drop, `x=+1.18 m`, `z=+176 mm`, `0.096 N·m` peak torque) | `480 mm`: `2/4` steps (`3.34 s`, `349 mm` drop) | Each `170 mm` drop is `1.36 × R` on `250 mm` (free-fall flip) and `0.71 × R` on `480 mm`; cumulative pitch-bounce energy across consecutive `280 mm` treads unseats the crown on step 3–4 |
| **9. `staircase_up`** *(residential `170×280 mm`, 4 steps)* | `R=0.125 m` (`250 mm`) vs `R=0.240 m` (`480 mm`) | `0/4` steps on both (`250 mm`: `0.6 mm` rise; `480 mm`: `5 mm` rise) | **`0/4` steps on both** (`250 mm`: `0.6 mm` rise, `0.084 N·m`; `480 mm`: `5.0 mm` rise, `0.085 N·m`) | *(same physical wall)* | **Hard physical impossibility**: `250 mm` has `H = 170 mm > R = 125 mm` (nosing strikes above ball equator!). `480 mm` has `R > H` but contact angle `arccos((240-170)/240) = 73.0°`, requiring **`48.2 N`** static climb force (**`5.3×`** stock stall limit `9.06 N` from `0.145 N·m`, **`4.4×`** `μ=0.75` tire friction) or **`6.27 m/s`** momentum approach (**`5.4×`** wheel free speed `1.17 m/s` at 350 RPM) |

## Summary Metrics: `BA0_classical` vs `BA1_acro_fp32`

| Suite | Episodes | `BA0_classical` Pass / Survive / Score | `BA1_acro_fp32` Pass / Survive / Score | Delta (`BA1 - BA0`) |
|---|---:|---|---|---|
| **Training (randomized)** | 24 | `0 / 24` (`0.0%`) / `0 / 24` / `12.12` | **`12 / 24` (`50.0%`) / `13 / 24` (`54.2%`) / `33.07`** | `+50.0 pp` pass, `+20.95` score |
| **Disjoint Unseen Held-Out Frontier** | 21 | `3 / 21` (`14.3%`) / `3 / 21` / `20.35` | **`7 / 21` (`33.3%`) / `9 / 21` (`42.9%`) / `28.57`** | **`+19.0 pp` pass (`2.33×`), `+28.6 pp` survival (`3.0×`), `+8.22` score** |
| **Residential Staircase Frontier** | 4 | `0 / 4` (max `1/4` down, `0/4` up) / `8.63` | **`0 / 4` (max `3/4` down on `480 mm`, `2/4` on `250 mm`, `0/4` up) / `16.46`** | `+2` steps descended (`504 mm` drop), `+7.83` score |
| **`dt = 0.001 s` Convergence Check** | 8 | `0 / 8` (`0.0%`) / `1 / 8` / `16.82` | **`3 / 8` (`37.5%`) / `5 / 8` (`62.5%`) / `29.24`** | **`+37.5 pp` pass, `+50.0 pp` survival, `+12.42` score** |

## Reproducing & 3D Video Rendering Hooks

Run the full evolution, frontier evaluation, and C99/Python export:

```bash
PYTHONPATH=. python3 sim/mujoco/ball_acrobatics.py --workers 10 --gens 30 --pop 24 --export-h firmware/core/ball_acro_fp32.h --export-py firmware/core/ball_acro_fp32.py
PYTHONPATH=. pytest -q tests/test_ball_acrobatics.py tests/test_ram_budget.py
```

Render high-resolution 3D MP4 videos of any regime (including `staircase_down` and `staircase_up` on `250 mm` or `480 mm` balls) directly via the exported helpers in [sim/mujoco/ball_acrobatics.py](../sim/mujoco/ball_acrobatics.py):

```python
from sim.mujoco.ball_acrobatics import AcroEpisode, BallAcroMLP, run_acrobatics_episode
from firmware.core.ball_acro_fp32 import BallAcroFP32

ep = AcroEpisode("demo_stairs_down", "demo", "staircase_down", 4.0, ball_mm=480, lag_s=0.14, duration_s=8.0)
run_acrobatics_episode(ep, policy, visuals=True, paint_ribs=True, frame_callback=capture_frame)
```
