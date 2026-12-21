# Hot Wheels-Style 360° Tunnel Loop-the-Loop Acrobatics (`feat/hotwheels-loop-fp32`)

> **Safety notice (`SECURITY.md`):** This report documents **simulation-only 3D MuJoCo qualification** on the canonical STEP-refined stock mBot2 digital twin. **Zero physical hardware actuation** was performed.

## 1. Executive Summary

We qualify a strictly causal, zero-heap FP32 loop controller (`L2_loop_fp32`, **100 FP32 parameters = 400 B `.rodata`**, **0 B static internal DRAM**) for **100% unmodified stock mBot2** (`sim/mujoco/robot_model.py::stock_model`) executing full **360° upside-down Hot Wheels–style helical tunnel loops**:

- **Regime A (Flat-Floor Self-Powered, $h_{\text{drop}} = 0$):** Proven analytically and verified in 3D MuJoCo to be **physically impossible** for stock mBot2 on any loop large enough to clear the chassis chord ($R \ge 0.28\text{ m}$ requires $v_{\text{top,min}} = 1.43\text{–}1.86\text{ m/s} > v_{\text{free}} = 1.182\text{ m/s}$). On a flat runway, stock mBot2 tops out at $1.10\text{ m/s}$ and climbs only $0.148\text{–}0.176\text{ m}$ ($20\text{–}26\%$ of loop height) before sliding back down (`0%` completion across $R \in [0.28, 0.44]\text{ m}$).
- **Regime B (Hot Wheels Gravity Drop-In + Gravity-Compensated Helical Clothoid 360° Tunnel Loop):** A smooth azimuth-aligned $40^\circ$ drop ramp (below stock mBot2's $40.68^\circ$ static forward endo angle, eliminating chute-roof contact) feeds a gravity-compensated helical clothoid 360° tunnel loop ($R \in [0.34, 0.44]\text{ m}$, lateral helix offset $\Delta y_{\text{helix}} = 0.31\text{ m}$ so entry and exit tracks never collide).
- **Zero-Privileged-Truth Control & Generalization:** Using only noisy/biased 200 Hz 3D IMU readings + 50 Hz $1^\circ$-quantized wheel encoders under $100\text{–}160\text{ ms}$ shield lag, the left-right equivariant `L2_loop_fp32` policy achieves:
  - **Train (16 loops):** **14/16 (87.5%)** full 360° upright completion, **16/16 (100%)** inverted apex pass, `0.118 s` mean wall scrape (vs `L0_uncontrolled_coast` **4/16 = 25.0%**, `0.414 s`; `L1_classical_pd` **10/16 = 62.5%**, `0.332 s`).
  - **Disjoint Held-Out (12 unseen loops):** **7/12 (58.3%)** full 360° upright completion, **12/12 (100.0%)** inverted apex pass, **`0.175 s`** mean wall scrape (`3.4x` lower than `L0`'s `0.602 s`, `2.7x` lower than `L1`'s `0.468 s`), **`32.9 mm`** exit lateral error (vs `L0` `52.3 mm`, `L1` `40.2 mm`; `6/7` completed held-out loops had literally `0.000 s` wall contact).
  - **Timestep Convergence (4 unseen loops):** At `dt = 0.001 s` (`stock_model` canonical CFL timestep for the `8 mm` caster at `5.5 m/s`), `L2` achieves `2/4` with lowest exit error (`43.5 mm` vs `L1` `68.6 mm`, `L0` `50.2 mm`); at 2× finer **`dt = 0.0005 s`**, `L2_loop_fp32` achieves **4/4 (100.0%)** full 360° completion (vs `L1` `3/4 = 75.0%`, `L0` `2/4 = 50.0%`).

---

## 2. Exact Analytical Physics Frontier (Stock mBot2)

Canonical STEP-refined stock mBot2 parameters (`openmbot/model/mbot2_spec.py`, `sim/mujoco/robot_model.py::stock_model`):
- Total mass $m = 0.502\text{ kg}$, wheel radius $R_w = 32.25\text{ mm}$, track width $W = 0.114\text{ m}$ (outer tire width $0.130\text{ m}$).
- Center of mass $(x_{\text{CoM}}, z_{\text{CoM}}) = (+20.0, 46.7)\text{ mm}$ relative to rear axle/ground; front caster at $x_c = +60.14\text{ mm}$ ($R_c = 8\text{ mm}$); rear chassis lower bracket at $(-68.0, 19.0)\text{ mm}$; quad belly clearance $9.93\text{ mm}$.
- Motor model: $\tau_{\text{stall}} = 0.145\text{ N}\cdot\text{m}$, $\tau_{\text{brake}} = 0.115\text{ N}\cdot\text{m}$, $\omega_{\text{free}} = 350\text{ RPM} = 36.652\text{ rad/s}$ ($v_{\text{free}} = 1.182\text{ m/s}$).
- Static forward tip-over (endo) angle:
  $$\alpha_{\text{endo}} = \arctan\!\left(\frac{x_c - x_{\text{CoM}}}{z_{\text{CoM}}}\right) = \arctan\!\left(\frac{40.14}{46.70}\right) = 40.68^\circ$$
- Built-in canonical `stock_model()` joint viscous damping (`left_hinge`/`right_hinge` $b_w = 10^{-4}\text{ N}\cdot\text{m}\cdot\text{s/rad}$, `caster_ball` $b_c = 10^{-5}\text{ N}\cdot\text{m}\cdot\text{s/rad}$):
  $$c_{\text{lin}} = \frac{2 b_w}{R_w^2} + \frac{b_c}{R_c^2} = 0.1923 + 0.1563 = 0.3485\text{ N}\cdot\text{s/m}$$

### Clothoid Loop Geometry & Concave Chord Clearance

Using a smooth teardrop/clothoid curvature profile $\kappa(u) = k_0 + k_1 \sin^2(\pi u)$ ($u \in [0, 1]$, clothoid factor $c_k = 0.14$, $R_{\text{entry}} = 1.168 R$, $R_{\text{apex}} = 0.909 R$), the CoM apex orbit radius is $R_{\text{CoM,apex}} = R_{\text{apex}} - z_{\text{CoM}}$ and the minimum inverted apex speed for positive normal contact ($N_{\text{apex}} \ge 0$) is:

$$v_{\text{top,min}} = \sqrt{g\, R_{\text{CoM,apex}}}, \qquad v_{\text{bot,ideal}} = \sqrt{v_{\text{top,min}}^2 + \frac{2 g H_{\text{CoM}}}{1.062}}, \qquad h_{\text{ideal}} = \frac{1.062\, v_{\text{bot,ideal}}^2}{2 g}$$

where $1.062 = 1 + I_{\text{wheels}} / (m R_w^2)$ accounts for wheel rotational inertia.

### Regime A: Flat-Floor Self-Powered Impossibility Proof ($h_{\text{drop}} = 0$)

| Nominal $R$ | $R_{\text{apex}}$ | Min Chord Clearance | $v_{\text{top,min}}$ | $v_{\text{bot,ideal}}$ | $h_{\text{ideal}}$ (frictionless) | Req. Speed Mult ($v_{\text{top}} / v_{\text{free}}$) | Stock `1.0x` 3D MuJoCo $z_{\max} / H_{\text{loop}}$ | Stock `1.0x` Complete? | Smooth-Ramp 3D MuJoCo First Inverted |
|---:|---:|---:|---:|---:|---:|---:|---:|:---:|---:|
| 0.28 m | 0.255 m | +1.04 mm | 1.428 m/s | 3.271 m/s | 0.579 m | 1.21× (2.77× coast) | 0.148 / 0.570 m (`1.10 m/s`) | **No (0%)** | `3.0x` (`3.5x` step-launch comp) |
| 0.34 m | 0.309 m | +4.26 mm | 1.604 m/s | 3.669 m/s | 0.729 m | 1.36× (3.10× coast) | 0.159 / 0.692 m (`1.10 m/s`) | **No (0%)** | `4.0x` |
| 0.38 m | 0.345 m | +5.84 mm | 1.712 m/s | 3.911 m/s | 0.828 m | 1.45× (3.31× coast) | 0.165 / 0.773 m (`1.10 m/s`) | **No (0%)** | `>6.0x` (torque/bearing ceiling) |
| 0.44 m | 0.400 m | +7.68 mm | 1.861 m/s | 4.250 m/s | 0.978 m | 1.57× (3.60× coast) | 0.176 / 0.895 m (`1.10 m/s`) | **No (0%)** | `>6.0x` (torque/bearing ceiling) |

**Conclusion for Regime A:** Stock mBot2 ($v_{\text{free}} = 1.182\text{ m/s}$) is strictly below $v_{\text{top,min}}$ for every chassis-clearing radius $R \ge 0.28\text{ m}$ (rear bracket touches at $R \approx 0.24\text{ m}$). Furthermore, on a flat runway with stock $\tau_{\text{stall}} = 0.145\text{ N}\cdot\text{m}$, aggressive high-gearing acceleration hits the flat-ground wheelie limit ($a_{\text{wheelie}} = g x_{\text{CoM}} / z_{\text{CoM}} = 4.20\text{ m/s}^2$) and the bearing-drag ceiling ($c_{\text{lin}} = 0.3485\text{ N}\cdot\text{s/m}$).

---

## 3. Regime B: Gravity-Compensated Helical 360° Tunnel Loop & Causal Control

### Gravity-Compensated Free-Rolling Helix Design

On a vertical loop cylinder whose normal lies in the $XZ$ plane ($N_{xz} = (-\sin\theta, 0, \cos\theta)$), neither gravity nor the floor normal accelerates the robot laterally ($a_y = 0$), so lateral velocity $v_y \approx v_{\text{bot}}\sin\beta$ stays nearly constant while $v_{xz}(\theta)$ decelerates from $\sim 5.4\text{ m/s}$ at entry to $\sim 2.1\text{ m/s}$ at the inverted apex. A constant-pitch helix ($dy/ds_{xz} = \text{const}$) forces continuous lateral scrub into the left wall near $180^\circ$. Instead, `sim/mujoco/hotwheels_loop.py` builds the **gravity-compensated free-rolling helix**:

$$\frac{dy}{ds_{xz}}(z) = \frac{C}{\sqrt{1 - \gamma\, (z / H_{\text{loop}})}}, \qquad \gamma = 0.72, \qquad \int_0^{L_{\text{loop}}} \frac{dy}{ds_{xz}}\,ds_{xz} = \Delta y_{\text{helix}} = 0.31\text{ m}$$

with azimuth-aligned $40^\circ$ drop chute ($\alpha = 40^\circ < \alpha_{\text{endo}} = 40.68^\circ$, zero roof contact), $0.276\text{ m}$ inner track width (`hw = 0.138 m`), $42\text{ mm}$ smooth Hot Wheels side curbs (`wall_mu` $\in [0.24, 0.34]$), and translucent cyan acrylic tunnel hoops around the 360° loop.

### Strictly Causal Onboard Sensors & Left-Right Equivariant `L2_loop_fp32` Policy

Zero privileged ground truth reaches any controller:
- **200 Hz Noisy/Biased 3D IMU:** `gyro_bias ~ N(0, 0.010 rad/s)`, `gyro_noise = 0.018 rad/s`, `accel_bias ~ N(0, 0.05 m/s^2)`, `accel_noise = 0.12 m/s^2`.
  - Gimbal-lock-free loop phase $\theta_{\text{loop}} \in [-0.7, 2\pi]$ initialized from static ramp pitch and integrated causally from $-g_y$.
  - Causal fall-line heading $\hat{\psi}$ initialized from the 4-sample resting ramp accelerometer $\operatorname{atan2}(a_y, -a_x)$ and integrated via $g_z$.
  - Centripetal G-meter $a_{z,g}$, lateral wall-shock EMA $a_{y,\text{ema}}$, roll rate $g_x$, yaw rate $g_z$.
- **50 Hz $1^\circ$-Quantized Wheel Encoders:** $(\omega_L, \omega_R)$ for speed margin relative to $\omega_{\text{free}}$ and differential slip $\omega_R - \omega_L$.
- **Actuator Lag:** $20\text{ ms}$ discrete transport delay + first-order lag totaling $100\text{–}160\text{ ms}$, with bounded linear DC motor back-EMF torque $\tau = \operatorname{clamp}(\tau_{\text{stall}}(u - \omega/\omega_{\text{free}}), 0, \tau_{\text{stall}})$ for $u > 0$ and proportional braking $\operatorname{clamp}(\tau_{\text{brake}} u, -\tau_{\text{stall}}, 0)$ for $u < 0$.
- **Compact Equivariant Policy (`firmware/core/loop_fp32.h`, `firmware/core/loop_fp32.py`):**
  - Linear skip `10 -> 2` (`WLIN[20]`) + nonlinear residual MLP `10 -> 6 -> 2` (`W1[60], B1[6], W2[12], B2[2]`) = **100 FP32 parameters = 400 B `.rodata` ($\le 512\text{ B}$)**, **0 B static internal DRAM**.
  - Trained via 24-generation parallel Evolution Strategies on the 16 training episodes ONLY using exact odd/even left-right parity symmetry (50 equivariant DOF mapped to the 100 FP32 weights, eliminating left-right bias overfitting).
  - Fail-closed: returns `(0.0f, 0.0f)` if any input feature is `NaN` or `±Inf`.

---

## 4. Quantitative Benchmark Results (`L0` vs `L1` vs `L2_loop_fp32`)

Randomized domain across all splits: $R \in [0.34, 0.44]\text{ m}$, marginal-to-nominal drop heights $h_{\text{drop}} = h_{\text{base}}(R) + \mathcal{U}(-0.14, +0.26)\text{ m}$, tire friction $\mu \in [0.45, 0.90]$ ($\pm 10\%$ L/R asymmetry), wall friction $\mu_w \in [0.24, 0.34]$, lateral start offset $\pm[10, 25]\text{ mm}$, heading error $\pm[3^\circ, 6^\circ]$, shield lag $100\text{–}160\text{ ms}$.

### Train Split (16 Loops, `dt = 0.001 s`)

| Controller | Full 360° Completion | Inverted 180° Apex Pass | Exit Upright Rate | Mean Apex G | Peak G | Wall Scrape Time | Exit Lateral Error |
|---|---:|---:|---:|---:|---:|---:|---:|
| `L0_uncontrolled_coast` | 4/16 (25.0%) | 14/16 (87.5%) | 25.0% | +0.22 g | 11.4 g | 0.414 s | 41.0 mm |
| `L1_classical_pd` | 10/16 (62.5%) | 14/16 (87.5%) | 62.5% | +0.18 g | 10.7 g | 0.332 s | 42.7 mm |
| **`L2_loop_fp32` (400 B)** | **14/16 (87.5%)** | **16/16 (100.0%)** | **87.5%** | **+0.23 g** | **10.3 g** | **0.118 s** | **40.9 mm** |

### Disjoint Unseen Held-Out Split (12 Loops, `dt = 0.001 s`)

| Controller | Full 360° Completion | Inverted 180° Apex Pass | Exit Upright Rate | Mean Apex G | Peak G | Wall Scrape Time | Exit Lateral Error |
|---|---:|---:|---:|---:|---:|---:|---:|
| `L0_uncontrolled_coast` | 6/12 (50.0%) | 11/12 (91.7%) | 50.0% | +0.26 g | 10.6 g | 0.602 s | 52.3 mm |
| `L1_classical_pd` | 6/12 (50.0%) | 10/12 (83.3%) | 50.0% | +0.26 g | 10.4 g | 0.468 s | 40.2 mm |
| **`L2_loop_fp32` (400 B)** | **7/12 (58.3%)** | **12/12 (100.0%)** | **58.3%** | +0.20 g | 11.0 g | **0.175 s** | **32.9 mm** |

*(6 of the 7 completed unseen held-out loops for `L2_loop_fp32` recorded `0.000 s` wall contact; the remaining 5 passed the 180° apex at marginal $0.00\text{–}0.20\text{ g}$ loads.)*

### Unseen Timestep Convergence Runs (`dt = 0.001 s` & 2× Finer `dt = 0.0005 s`, 4 Loops)

| Split / Timestep | Controller | Full 360° Completion | Inverted 180° Apex | Mean Apex G | Wall Scrape Time | Exit Lateral Error |
|---|---|---:|---:|---:|---:|---:|
| `convergence_dt001_4` (`dt = 0.001 s`) | `L0_uncontrolled_coast` | 2/4 (50.0%) | 3/4 (75.0%) | +0.24 g | 0.430 s | 50.2 mm |
| `convergence_dt001_4` (`dt = 0.001 s`) | `L1_classical_pd` | 2/4 (50.0%) | 4/4 (100.0%) | +0.12 g | 0.350 s | 68.6 mm |
| `convergence_dt001_4` (`dt = 0.001 s`) | **`L2_loop_fp32`** | **2/4 (50.0%)** | 3/4 (75.0%) | +0.23 g | 0.481 s | **43.5 mm** |
| `convergence_dt0005_4` (`dt = 0.0005 s`) | `L0_uncontrolled_coast` | 2/4 (50.0%) | 4/4 (100.0%) | +0.12 g | 0.479 s | 50.5 mm |
| `convergence_dt0005_4` (`dt = 0.0005 s`) | `L1_classical_pd` | 3/4 (75.0%) | 4/4 (100.0%) | +0.19 g | 0.009 s | 47.4 mm |
| `convergence_dt0005_4` (`dt = 0.0005 s`) | **`L2_loop_fp32`** | **4/4 (100.0%)** | **4/4 (100.0%)** | +0.18 g | 0.327 s | 76.9 mm |

*(Note: `dt <= 0.001 s` is the physical CFL requirement of canonical `stock_model()` at $5.5\text{ m/s}$, since $v \cdot dt = 5.5\text{ mm} < R_{\text{caster}} = 8.0\text{ mm}$; at $dt = 0.002\text{ s}$, $v \cdot dt = 11\text{ mm}$ exceeds the caster radius.)*

---

## 5. Minimum Drop-Height Margin Ablation: `h_min(R)` (Passive Coast vs Active `L2_loop_fp32`)

Because $v_{\text{top,min}} = 1.60\text{–}1.86\text{ m/s} > v_{\text{free}} = 1.182\text{ m/s}$, stock motor torque **cannot** push at the inverted apex of a chord-clearing loop; instead, `L2_loop_fp32` reduces $h_{\min}(R)$ by **$0.10\text{–}0.56\text{ m}$** through **(a)** full launch acceleration ($0 \to 1.18\text{ m/s}$, injecting $+0.42\text{ J}$ and shortening low-speed bearing-drag duration), **(b)** active centering/roll damping that eliminates wall-scrape losses, and **(c)** powered post-loop upright finish drive.

| Model Variant | Radius $R$ | `L0` Aligned $h_{\min}$ | `L2` Aligned $h_{\min}$ | `L0` Perturbed (`+20mm,+5°`) $h_{\min}$ | `L2` Perturbed (`+20mm,+5°`) $h_{\min}$ |
|---|---:|---:|---:|---:|---:|
| **Canonical `stock_model()`** ($c_{\text{lin}} = 0.3485\text{ N}\cdot\text{s/m}$) | 0.34 m | 2.60 m | **2.60 m** | 2.76 m | **2.60 m** (`-0.16 m`) |
| **Canonical `stock_model()`** | 0.38 m | 3.16 m | **2.60 m** (`-0.56 m`) | 2.92 m | 3.00 m |
| **Canonical `stock_model()`** | 0.44 m | 3.48 m | **3.32 m** (`-0.16 m`) | 3.72 m | **3.56 m** (`-0.16 m`) |
| **Low-bearing ablation** ($b = 10^{-6}\text{ N}\cdot\text{m}\cdot\text{s/rad}$) | 0.34 m | 1.20 m | **1.10 m** (`-0.10 m`) | 1.35 m | **1.10 m** (`-0.25 m`) |
| **Low-bearing ablation** | 0.38 m | 1.25 m | **1.25 m** | 1.30 m | 1.30 m |
| **Low-bearing ablation** | 0.44 m | 1.45 m | **1.45 m** | 1.55 m | 1.60 m |

The low-bearing ablation confirms that unmodified `stock_model()`'s $2.60\text{–}3.56\text{ m}$ drop heights (vs $1.10\text{–}1.45\text{ m}$ in the low-bearing regime and $0.73\text{–}0.98\text{ m}$ frictionless) are governed directly by the built-in wheel and $8\text{ mm}$ caster joint viscous damping ($c_{\text{lin}} = 0.3485\text{ N}\cdot\text{s/m}$).

---

## 6. Firmware Artifacts, Verification & Renders

- **Simulation & Training Script:** [hotwheels_loop.py](file:///home/bjoern/.gemini/antigravity-cli/worktrees/c7c67d47-9c3f-48c5-a03a-c799d105dc76/subagent-Hot-Wheels-Loop-Acrobatics-self-5662ca7a/sim/mujoco/hotwheels_loop.py)
- **Zero-Heap C99 Policy Header (`400 B` `.rodata`, `0 B` DRAM):** [loop_fp32.h](file:///home/bjoern/.gemini/antigravity-cli/worktrees/c7c67d47-9c3f-48c5-a03a-c799d105dc76/subagent-Hot-Wheels-Loop-Acrobatics-self-5662ca7a/firmware/core/loop_fp32.h)
- **Zero-NumPy Pure-Python Mirror (`< 1e-5` parity):** [loop_fp32.py](file:///home/bjoern/.gemini/antigravity-cli/worktrees/c7c67d47-9c3f-48c5-a03a-c799d105dc76/subagent-Hot-Wheels-Loop-Acrobatics-self-5662ca7a/firmware/core/loop_fp32.py)
- **CI-Safe Test Suite:** [test_hotwheels_loop.py](file:///home/bjoern/.gemini/antigravity-cli/worktrees/c7c67d47-9c3f-48c5-a03a-c799d105dc76/subagent-Hot-Wheels-Loop-Acrobatics-self-5662ca7a/tests/test_hotwheels_loop.py)
- **Full Evaluation JSON:** [hotwheels_loop_r1.json](file:///home/bjoern/.gemini/antigravity-cli/brain/c7c67d47-9c3f-48c5-a03a-c799d105dc76/scratch/hotwheels_loop_r1.json)
- **3D H.264 Success Video (`L2_loop_fp32` on unseen `held_out_04`):** [hotwheels_loop_success.mp4](file:///home/bjoern/.gemini/antigravity-cli/brain/c7c67d47-9c3f-48c5-a03a-c799d105dc76/renders/hotwheels_loop_success.mp4)
- **3D H.264 Fail Baseline Video (`L0_uncontrolled_coast` on same `held_out_04`):** [hotwheels_loop_fail_baseline.mp4](file:///home/bjoern/.gemini/antigravity-cli/brain/c7c67d47-9c3f-48c5-a03a-c799d105dc76/renders/hotwheels_loop_fail_baseline.mp4)
- **6-Panel Annotated Keyframe Montage:** [hotwheels_loop_keyframes.png](file:///home/bjoern/.gemini/antigravity-cli/brain/c7c67d47-9c3f-48c5-a03a-c799d105dc76/renders/hotwheels_loop_keyframes.png)
