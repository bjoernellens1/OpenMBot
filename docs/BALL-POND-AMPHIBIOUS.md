# Amphibious Pond Crossing with Physically Grounded Hydrodynamics

> **Qualification scope:** Simulation-only qualification in 3D MuJoCo using the stock mBot2 rigid-body model (`sim/mujoco/robot_model.py`, `stock_model`) and 450 mm thin-shell inflatable PVC ball (`R = 0.225 m`, `m_ball = 1.05 kg`, `I = 2/3 m R^2`). Zero physical hardware actuation; does not authorize unguarded physical water deployment.

## 1. Physically Grounded Hydrodynamic Model

All fluid forces and torques are computed in pure Python (`sim/mujoco/ball_pond_amphibious.py`) and injected into MuJoCo via `data.xfrc_applied[ball_bid]` (and `data.xfrc_applied[ch_bid]` whenever the stock mBot2 chassis enters the water basin).

### 1.1 Exact Archimedes Spherical-Cap Buoyancy

For a pond water surface at `z_water = 0.35 m`, pond bed at `z = 0.00 m` (`0.35 m` depth, `1.50 m` span `x in [0.00, 1.50] m`), and sphere center `(x_b, y_b, z_b)` over the basin:

- Submersion depth: `h = clamp(z_water - (z_b - R), 0, 2R)`
- Displaced spherical-cap volume:

$$V_{\text{sub}}(h) = \frac{\pi h^2}{3}(3R - h)$$

- Upward buoyancy force (`rho_w = 1000.0 kg/m^3`, `g = 9.81 m/s^2`):

$$F_{\text{buoy}} = \rho_w g V_{\text{sub}}(h)$$

- Submerged geometric areas:
  - Wetted surface area: $A_{\text{wet}} = 2\pi R h$
  - Waterplane area: $A_{\text{wp}} = \pi h (2R - h)$
  - Submerged frontal area: $A_{\text{front}} = R^2 \arccos(\text{clamp}(1 - h/R, -1, 1)) - (R - h)\sqrt{\max(0, h(2R - h))}$

### 1.2 Equilibrium Draft & Heave Resonance (`R = 0.225 m`, `m_robot = 0.5021 kg`)

Linearized heave stiffness at equilibrium draft $h_{\text{eq}}$ is $k_{\text{heave}} = \rho_w g A_{\text{wp}}(h_{\text{eq}})$ with effective mass $m_{\text{eff}} = m + m_{\text{added}} = m + 0.5 \rho_w V_{\text{sub}}(h_{\text{eq}}) = 1.5 m$:

$$f_{\text{heave}} = \frac{1}{2\pi}\sqrt{\frac{\rho_w g A_{\text{wp}}(h_{\text{eq}})}{1.5\, m}}$$

| Load State | Total Mass (kg) | Equilibrium Draft $h_{\text{eq}}$ (mm) | Top-of-Ball Height $z_{\text{top}} - z_{\text{water}}$ (mm) | Heave Frequency $f_{\text{heave}}$ (Hz) |
| --- | ---: | ---: | ---: | ---: |
| Unloaded ball | 1.0500 | 39.73 | 410.27 | 2.842 |
| Loaded (ball + stock mBot2) | 1.5521 | 48.64 | 401.36 | 2.559 |
| Boarding draft sink ($\Delta h$) | +0.5021 | **+8.92** | -8.92 | -0.283 |

Both unloaded (`2.842 Hz`) and loaded (`2.559 Hz`) heave natural frequencies lie squarely inside the realistic floating-sphere heave band (`2.5–3.2 Hz`).

### 1.3 Drag, Heave Damping, and Added Mass

With water current $\mathbf{v}_{\text{current}} = (v_{cx}, v_{cy}, 0)$ and relative velocity $\mathbf{v}_{\text{rel}} = \mathbf{v}_{\text{ball}} - \mathbf{v}_{\text{current}}$:

- Horizontal form + skin drag ($C_D = 0.47$, $c_{\text{lin}} = 1.8\ \text{N}\cdot\text{s}/\text{m}^3$):
  $$\mathbf{F}_{\text{drag},xy} = -\left(\tfrac{1}{2}\rho_w C_D A_{\text{front}} \|\mathbf{v}_{\text{rel},xy}\| + c_{\text{lin}} A_{\text{wet}}\right)\mathbf{v}_{\text{rel},xy}$$
- Vertical heave damping (wave radiation + form drag, $C_{Dz} = 1.15$, $c_z = 38.0\ \text{N}\cdot\text{s}/\text{m}^3$):
  $$F_{\text{drag},z} = -\left(\tfrac{1}{2}\rho_w C_{Dz} A_{\text{wp}} |v_z| + c_z A_{\text{wp}}\right) v_z$$
- Smoothly filtered added-mass inertia ($m_{\text{added}} = 0.5\rho_w V_{\text{sub}}$, $\tau_a = 0.012\ \text{s}$ continuous-time acceleration filter, verified stable at `dt = 0.002 s` and convergent at `dt = 0.001 s`):
  $$\mathbf{F}_{\text{added}} = -m_{\text{added}}\,\text{clip}(\mathbf{a}_{\text{filt}}, -25, 25)$$

### 1.4 Newton-3rd-Law Paddle Propulsion & Strict Passivity

At the effective submerged bottom contact lever $\mathbf{r}_{\text{sub}} = (0, 0, -(R - 0.35 h))$, local submerged surface velocity relative to water is:

$$\mathbf{v}_{\text{surf}} = \mathbf{v}_{\text{ball}} + \boldsymbol{\omega}_{\text{ball}} \times \mathbf{r}_{\text{sub}} - \mathbf{v}_{\text{current}}$$

Tangential viscous shear + PVC rib-paddle thrust on the submerged spherical cap and its exact Newton-3rd-law reaction torque on the ball are:

$$\mathbf{F}_{\text{prop},xy} = -\left(\tfrac{1}{2}\rho_w C_{\text{rib}} A_{\text{wet}} \|\mathbf{v}_{\text{surf},xy}\| + c_{\text{visc}} A_{\text{wet}}\right)\mathbf{v}_{\text{surf},xy}$$

$$\boldsymbol{\tau}_{\text{prop}} = \mathbf{r}_{\text{sub}} \times \mathbf{F}_{\text{prop}} - c_{\text{spin}}\rho_w A_{\text{wet}} R^2 \|\boldsymbol{\omega}\|\boldsymbol{\omega}$$

By construction, $\mathbf{F}_{\text{prop}} \cdot \mathbf{v}_{\text{surf}} \le 0$ and total non-buoyant fluid power $\mathbf{F}_{\text{fluid}}\cdot\mathbf{v}_{\text{rel}} + \boldsymbol{\tau}_{\text{prop}}\cdot\boldsymbol{\omega} \le 0$ identically at every step (`0` energy violations across every trial and unit test). When the ball spins forward ($\omega_y > 0$), its submerged bottom sweeps backward ($v_{\text{surf},x} < 0$), producing forward thrust $F_{\text{prop},x} > 0$ and an equal-and-opposite resisting reaction torque $\tau_y < 0$.

### 1.5 Chassis Water Immersion Model

When the stock mBot2 chassis enters the pond basin without ball support, its solid displaced volume ($\approx 3.0\times 10^{-4}\ \text{m}^3$, max buoyancy $2.94\ \text{N} < 4.93\ \text{N}$ weight) causes it to sink cleanly to the recessed pond floor (`z = 0.0 m`). Electronics immersion (`chassis_wet = True`) is triggered whenever the lowest chassis electronics plane (`z_c - 0.01325 m`) drops below `z_water` over the basin.

## 2. Autonomous 5-Phase Amphibious Mission & Compact FP32 Policy

- **Mission phases (100% stock sensors: 200 Hz IMU, 50 Hz wheel encoders, forward sonar, 4-spot quad reflectance; zero privileged truth):**
  `BOARD_FROM_BANK_A -> SPLASH_STABILIZE -> PADDLE_CROSS_POND -> DOCK_AND_DISMOUNT_BANK_B -> DRY_LAND_GOAL`
- **Tail-first geometry:** Facing `-X` leads Bank A boarding and Bank B dismount with the large `32.25 mm` driven rear tires (never catching the `8 mm` caster), provides passive trailing-caster yaw stability while paddling, and aligns the forward nose sonar with the Bank A lighthouse wall for continuous causal crossing progress (`0.85 m -> 2.48 m`).
- **Dual-rate latency architecture:** On the floating 450 mm ball, free pitch divergence rate is $\lambda_{\text{pitch}} \approx 6.22\ \text{s}^{-1}$, so pure 160 ms inner-loop transport delay hits the Bode controllability limit ($\lambda \tau \approx 1.0$). Accordingly, the compact distilled FP32 kernel runs locally at 50 Hz on CyberPi (strictly clamped to the `0.23` bench duty cap with calibrated `MotorPlant` lag), while high-level paddle-rate guidance (`bry_hl`) traverses the randomized `100–160 ms` shield lag queue.
- **Exported firmware artifacts:**
  - C99 header: [`firmware/core/ball_pond_fp32.h`](../firmware/core/ball_pond_fp32.h)
  - Bit-accurate Python mirror (zero NumPy): [`firmware/core/ball_pond_fp32.py`](../firmware/core/ball_pond_fp32.py)
  - Architecture: Residual Linear + 8-unit Tanh MLP (`12 -> 8 -> 2 + 2x12` skip = **146 FP32 params = 584 B `.rodata`**, **0 B static internal DRAM**, fail-closed on NaN/Inf).
  - Strict C99 verification (`gcc -O2 -std=c99 -Wall -Wextra -Werror -Wshadow -Wconversion -Wdouble-promotion -Wvla`): **0 warnings**, Python/C parity **`< 1e-5`**, measured host latency **`58.5 ns/step`** (`< 5000 ns` budget).

## 3. Held-Out Evaluation Results (12 Randomized Trials)

Held-out domain randomization spans `C_rib in [0.14, 0.30]`, `v_current_x in [-0.038, +0.038] m/s`, `ball_mass in [0.96, 1.08] kg`, Bank A/B lip offset `[-4.8, +4.8] mm`, and high-level shield lag `[100, 160] ms` (`dt = 0.002 s`).

| Policy | Crossing Success | Dry Electronics (0% Wet) | Mean Crossing Time (s) | Mean Pond Speed (m/s) | Hydro Energy Violations |
| --- | ---: | ---: | ---: | ---: | ---: |
| `P0_solo_ground` (no ball) | 0 / 12 (0.0%) | 0 / 12 (0.0%) | — | 0.0000 | 0 |
| `P1_land_ball_controller` (no-slip land observer) | 0 / 12 (0.0%) | 0 / 12 (0.0%) | — | 0.0000 | 0 |
| `P2_pond_fp32` (**584 B `.rodata`, 0 B DRAM**) | **11 / 12 (91.7%)** | **11 / 12 (91.7%)** | **35.10** | **0.0527** | **0** |

**Why `P1_land_ball_controller` fails (0/12):** The unmodified land ball controller assumes no-slip rolling ($\mathbf{v}_{\text{ball}} = R\,(\boldsymbol{\omega}_{\text{ball}} \times \hat{\mathbf{z}})$) and integrates phantom ball displacement. On water, hydrodynamic slip is `12–80%` depending on current and ribbing, causing `P1` to hallucinate large phantom position error and pitch the robot off the ball into the pond.

Across the 11 successful `P2_pond_fp32` crossings, maximum roll stayed between `0.17°` and `0.73°`, and loaded heave draft oscillated within `45.1–51.6 mm` around the `48.64 mm` Archimedes equilibrium.

## 4. Smooth vs. Ribbed PVC Propulsion Ablation (`C_rib = 0.06` vs. `0.22`)

| Condition | Water Current (m/s) | Smooth PVC (`C_rib = 0.06`) | Ribbed PVC (`C_rib = 0.22`) | Rib Benefit |
| --- | ---: | --- | --- | --- |
| Still water | `0.000` | PASS/DRY: `33.14 s`, `0.0489 m/s`, `51%` slip | **PASS/DRY: `28.72 s`, `0.0565 m/s`, `43%` slip** | **+15.5% speed, -4.42 s (-13.3%)** |
| Head-current | `-0.030` | FAIL (washed back at `5.62 s`) | **PASS/DRY: `48.00 s`, `0.0274 m/s`, `72%` slip** | **Enables crossing against head-current** |
| Tail-current | `+0.025` | PASS/DRY: `26.24 s`, `0.0705 m/s`, `29%` slip | **PASS/DRY: `23.50 s`, `0.0788 m/s`, `20%` slip** | **+11.8% speed, -2.74 s (-10.4%)** |

Surface ribbing (`C_rib = 0.22`) substantially increases submerged paddle shear coupling, cutting crossing time by `10.4–13.3%` in calm/tail-current water and enabling reliable crossing against `-0.030 m/s` opposing currents where smooth PVC stalls.

## 5. Numerical Timestep Convergence (`dt = 0.002 s` vs. `dt = 0.001 s`)

| Held-Out Trial | Current / Lip | `dt = 0.002 s` Outcome & Speed | `dt = 0.001 s` Outcome & Speed | $|\Delta v_x|$ (m/s) | $|\Delta t|$ (s) |
| --- | --- | --- | --- | ---: | ---: |
| `pond_ho_00` | `-0.038 m/s`, `-4.8 mm` | PASS/DRY, `64.46 s`, `0.0194 m/s` | PASS/DRY, `63.32 s`, `0.0194 m/s` | `0.0000` | `1.14` |
| `pond_ho_04` | `0.000 m/s`, `0.0 mm` | PASS/DRY, `29.16 s`, `0.0556 m/s` | PASS/DRY, `29.26 s`, `0.0557 m/s` | `0.0001` | `0.10` |
| `pond_ho_06` | `+0.018 m/s`, `+4.8 mm` | PASS/DRY, `24.54 s`, `0.0751 m/s` | PASS/DRY, `26.14 s`, `0.0747 m/s` | `0.0004` | `1.60` |

All 3 convergence pairs agree 100% on crossing and dry-electronics outcomes with steady-state pond crossing velocity agreeing to within **`<= 0.0004 m/s` (`< 0.6%`)**.

## 6. Reproducing & Rendered Media Artifacts

```bash
# Distill & export firmware/core/ball_pond_fp32.{h,py}
PYTHONPATH=. python3 sim/mujoco/ball_pond_amphibious.py --train --workers 6

# Run 12 held-out trials (P0/P1/P2), smooth-vs-ribbed ablation, and dt=0.001 convergence
PYTHONPATH=. python3 sim/mujoco/ball_pond_amphibious.py --eval --workers 6 \
  --out /home/bjoern/.gemini/antigravity-cli/brain/c7c67d47-9c3f-48c5-a03a-c799d105dc76/scratch/ball_pond_r1.json

# Render 3D MP4 videos (raw rgb24 -> ffmpeg H.264) and 6-panel keyframe montage PNG
PYTHONPATH=. python3 sim/mujoco/ball_pond_amphibious.py --render \
  --render-dir /home/bjoern/.gemini/antigravity-cli/brain/c7c67d47-9c3f-48c5-a03a-c799d105dc76/renders

# Run CI-safe hydrodynamics, C99 parity/latency, RAM budget, and MuJoCo smoke tests
PYTHONPATH=. pytest -q tests/test_ball_pond.py tests/test_ram_budget.py
```

- Crossing 3D MP4 (`P2_pond_fp32`): `/home/bjoern/.gemini/antigravity-cli/brain/c7c67d47-9c3f-48c5-a03a-c799d105dc76/renders/ball_pond_crossing.mp4`
- Solo sink 3D MP4 (`P0_solo_ground`): `/home/bjoern/.gemini/antigravity-cli/brain/c7c67d47-9c3f-48c5-a03a-c799d105dc76/renders/ball_pond_solo_sink.mp4`
- 6-panel keyframe montage PNG: `/home/bjoern/.gemini/antigravity-cli/brain/c7c67d47-9c3f-48c5-a03a-c799d105dc76/renders/ball_pond_keyframes.png`
- Full evaluation JSON: `/home/bjoern/.gemini/antigravity-cli/brain/c7c67d47-9c3f-48c5-a03a-c799d105dc76/scratch/ball_pond_r1.json`
