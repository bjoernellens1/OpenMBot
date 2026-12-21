# One-Wheel Pop-Up & Dynamic Balance Surfing (Workstream H)

Simulation-only 3D rigid-body qualification on the canonical STEP-refined stock mBot2 (`sim/mujoco/robot_model.py::stock_model`) with realistic 50 Hz control, 200 Hz noisy/biased CyberPi IMU + causal gyro-dominant complementary filter, 50 Hz 1-degree quantized wheel encoders, and 1 kHz `ShieldDrive` electrical lag + transport delay. **Zero privileged ground truth reaches any controller; zero physical actuation.**

## 1. Physical Controllability & Rollover Analysis

From the CAD-derived stock mass model (`openmbot/model/mass_properties.py::ASSEMBLED`) and geometry (`openmbot/model/mbot2_spec.py`):

| Configuration | Mass $m$ | $z_{\mathrm{CoM}}$ (above floor) | Half-track $b$ | Rollover $a_y = g\frac{b}{z_{\mathrm{CoM}}}$ | Static 1-wheel eq. roll $\arctan(b/z_{\mathrm{CoM}})$ | Inverted-pendulum $\tau = 1/\omega$ |
|---|---:|---:|---:|---:|---:|---:|
| **Stock mBot2** | `0.5021 kg` | `46.69 mm` | `57.0 mm` | **`1.221 g` (`11.97 m/s²`)** | `50.68°` | `96.9 ms` |
| **High-CoM (+80 g @ +11 cm)** | `0.5821 kg` | `55.39 mm` | `57.0 mm` | **`1.029 g` (`10.09 m/s²`)** | `45.82°` | `101.1 ms` |

### Key Physical Findings

1. **Flat-Floor J-Flick (`flat_floor_jflick`, $\mu \in [0.85, 1.15]$) Cannot Pop Stock mBot2 onto 1 Wheel:**
   - Pure lateral rollover requires $a_y > g(b / z_{\mathrm{CoM}}) = 1.221\,g$, which exceeds the tire-floor friction limit $\mu \le 1.15$.
   - Even with an aggressive full-speed sprint into an asymmetric `(-1.0, +1.0)` brake-reverse J-flick, sustained 25 ms filtered lateral acceleration peaks at `0.56–0.65 g`, producing only `2.9°–3.6°` of body roll and `4.1–6.1 mm` transient tire unloading — **`0.000 s` of true 1-wheel balance** across every train, held-out, and `dt = 0.001 s` episode.
   - **Honest conclusion:** Autonomous 1-wheel entry on a stock mBot2 requires a small geometric impulse (such as an `18–26 mm` single-wheel ski-ramp or curb edge under one tire) or an elevated CoM.

2. **Wheels-Leading Reverse Ski-Ramp Launch (`18–26 mm` Wedge under Left Wheel Only):**
   - Because the stock mBot2's CoM (`x = +20.56 mm`) and front caster (`x = +60.14 mm`) sit forward of the driven axle (`x = 0`), driving *forward* up a left-wheel ramp pitches the nose down into the floor (`quad` sensor scrape).
   - Driving **wheels-leading (in reverse)** up a small `19–26 mm` curved single-wheel ski-ramp (`y ∈ [52, 145] mm`, clearing the left aluminium side plate at `y = 46 mm`) cleanly launches the robot onto **only the right wheel** (`roll ≈ 28°–62°`, `left_clear = 52–89 mm`, `caster_clear > 2 mm`, near-zero ramp scrape).

3. **Bidirectional Dynamic Roll Authority via Centripetal Coupling ($m v \omega_z z_{\mathrm{CoM}}$):**
   - While surfing on the grounded right wheel (`y = -b`) moving in `-X` with `roll > 0` (left wheel airborne):
     - **Driving the right wheel further backward ($u_r < 0$)** creates a rightward yaw torque ($\omega_z < 0$); the resulting leftward centripetal acceleration ($\omega \times v$ toward `+Y`) produces an outward rightward centrifugal roll moment ($m v |\omega_z| z_{\mathrm{CoM}}$) that **fights gravity to sustain or increase roll**.
     - **Braking / reversing the right wheel forward ($u_r > 0$)** counters yaw rate, drops the outward centrifugal moment to **pull roll back down and arrest turtle flips**, and pitches the nose up to keep the caster clear of the floor.
   - **Honest physical ceiling:** Balanced on a single tire, the robot is strictly underactuated — **two** fast unstable inverted-pendulum modes (roll $\tau \approx 97\text{–}101\text{ ms}$ and pitch $\tau \approx 95\text{ ms}$) must be stabilized simultaneously through a **single** grounded wheel subject to `24 ms` voltage lag, `10 ms` transport delay, and `50 Hz` control ticks. The airborne left wheel adds only minor inertial/gyroscopic reaction (`I_w = 1.61e-5 kg·m²`, ~1% of gravity roll torque) plus touchdown spin matching. Consequently, single-wheel balance is a **dynamic finite-horizon surfing maneuver** (`~0.18–0.54 s` continuous 1-wheel airtime, `~0.09–0.22 m` 1-wheel distance), NOT indefinite stationary unicycle hovering — and active closed-loop control is critical to extend surf duration/distance, cut chassis scrape by `52–82%`, and eliminate turtle flips (`0%` vs `22–50%` passive).

4. **Elevated-CoM Effect (`+80 g` at `z = +11 cm`):**
   - Raising $z_{\mathrm{CoM}}$ by `8.7 mm` slows the roll fall rate ($\tau: 96.9 \to 101.1\text{ ms}$) and lowers equilibrium roll (`50.7° → 45.8°`), allowing the exact same `320 B` FP32 controller to surf **46% longer** on held-out episodes (`0.263 s` vs `0.180 s` on `wedge_launch_stock`, peaking at `0.542 s` on train / `0.324 s` on held-out) while rescuing passive turtle flips (`33.3% → 0.0%`).

---

## 2. Benchmark Results (`OW0` vs `OW1` vs `OW2`)

Evaluated strictly on stock sensors across **16 train** (4/regime), **12 disjoint unseen held-out** (3/regime), and **4 unseen `dt = 0.001 s`** (1/regime) episodes using `sim/mujoco/onewheel_acrobatics.py`:

- **`OW0_passive_coast`**: Launch onto 1 wheel, then zero duty `(0.0, 0.0)` (ballistic baseline).
- **`OW1_classical_pd`**: Hand-tuned classical roll + roll-rate + pitch PD on the grounded right wheel.
- **`OW2_onewheel_fp32` (`OW2_tiny_6h`)**: Evolved & distilled compact `10 → 6 → 2` FP32 MLP (**80 params / `320 B .rodata`**, `0 B` internal DRAM).

### Aggregate Launch-Regime Comparison (3 Launch Regimes; `flat_floor_jflick` Reported Separately Below)

| Split | Policy | Params / `.rodata` | `mean_1wheel_s` | `max_1wheel_s` | `1wheel_dist_m` | `peak_roll_deg` | `upright_land_rate` | `turtle_flip_rate` | `chassis_scrape_s` | Composite Score |
|---|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| **Held-Out (9 launch + 3 flat)** | `OW0_passive_coast` | `0 / 0 B` | `0.131 s` | `0.294 s` | `0.095 m` | `63.3°` | `77.8%` | `22.2%` | `0.562 s` | `-30.37` |
| **Held-Out (9 launch + 3 flat)** | `OW1_classical_pd` | `0 / 0 B` | `0.214 s` | `0.362 s` | `0.088 m` | `31.4°` | `100.0%` | `0.0%` | `0.219 s` | `+52.04` |
| **Held-Out (9 launch + 3 flat)** | **`OW2_onewheel_fp32`** | **`80 / 320 B`** | **`0.204 s`** | **`0.324 s`** | **`0.107 m`** | **`33.0°`** | **`100.0%`** | **`0.0%`** | **`0.104 s`** | **`+58.37`** |
| **Held-Out (reference)** | `OW2_small_8h` | `106 / 424 B` | `0.203 s` | `0.302 s` | `0.105 m` | `32.3°` | `100.0%` | `0.0%` | `0.188 s` | `+53.61` |
| **Held-Out (reference)** | `OW2_teacher_12h` | `158 / 632 B` | `0.206 s` | `0.342 s` | `0.103 m` | `31.8°` | `100.0%` | `0.0%` | `0.172 s` | `+54.51` |
| **Train (12 launch + 4 flat)** | `OW0_passive_coast` | `0 / 0 B` | `0.144 s` | `0.370 s` | `0.097 m` | `78.3°` | `66.7%` | `33.3%` | `0.725 s` | `-63.18` |
| **Train (12 launch + 4 flat)** | `OW1_classical_pd` | `0 / 0 B` | `0.174 s` | `0.336 s` | `0.083 m` | `56.7°` | `83.3%` | `16.7%` | `0.524 s` | `-9.87` |
| **Train (12 launch + 4 flat)** | **`OW2_onewheel_fp32`** | **`80 / 320 B`** | **`0.250 s`** | **`0.542 s`** | **`0.113 m`** | **`34.2°`** | **`100.0%`** | **`0.0%`** | **`0.071 s`** | **`+68.02`** |

### Per-Regime Breakdown on 12 Disjoint Unseen Held-Out Episodes (`dt = 0.002 s`)

| Regime | Policy | `max_1wheel_s` | `mean_1wheel_s` | `peak_roll_deg` | `1wheel_dist_m` | `upright_land_rate` | `turtle_flip_rate` | `chassis_scrape_s` | `max_left_clear` | Peak $a_y$ |
|---|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| **`flat_floor_jflick`** | `OW0` / `OW1` / **`OW2`** | `0.000 s` | `0.000 s` | `3.2°` | `0.000 m` | `100.0%` | `0.0%` | `0.003 s` | `5.2 mm` | `0.58–0.62 g` |
| **`wedge_launch_stock`** | `OW0_passive_coast` | `0.156 s` | `0.138 s` | `29.4°` | `0.083 m` | `100.0%` | `0.0%` | `0.029 s` | `53.7 mm` | `1.10 g` |
| **`wedge_launch_stock`** | `OW1_classical_pd` | `0.206 s` | `0.203 s` | `28.3°` | `0.086 m` | `100.0%` | `0.0%` | `0.050 s` | `52.4 mm` | `1.25 g` |
| **`wedge_launch_stock`** | **`OW2_onewheel_fp32`** | **`0.196 s`** | **`0.180 s`** | **`28.2°`** | **`0.093 m`** | **`100.0%`** | **`0.0%`** | **`0.035 s`** | **`52.3 mm`** | **`1.13 g`** |
| **`ski_ramp_curved_surf`** | `OW0_passive_coast` | `0.294 s` | `0.173 s` | `72.7°` (flip) | `0.108 m` | `66.7%` | `33.3%` | `0.961 s` | `62.3 mm` | `1.05 g` |
| **`ski_ramp_curved_surf`** | `OW1_classical_pd` | `0.148 s` | `0.137 s` | `30.0°` | `0.082 m` | `100.0%` | `0.0%` | `0.557 s` | `49.3 mm` | `1.05 g` |
| **`ski_ramp_curved_surf`** | **`OW2_onewheel_fp32`** | **`0.264 s`** | **`0.168 s`** | **`33.1°` (max `61.5°`)** | **`0.116 m`** | **`100.0%`** | **`0.0%`** | **`0.162 s`** | **`52.9 mm`** | **`1.13 g`** |
| **`high_com_onewheel`** | `OW0_passive_coast` | `0.120 s` | `0.083 s` | `87.9°` (flip) | `0.094 m` | `66.7%` | `33.3%` | `0.698 s` | `86.9 mm` | `1.06 g` |
| **`high_com_onewheel`** | `OW1_classical_pd` | `0.362 s` | `0.301 s` | `35.9°` | `0.097 m` | `100.0%` | `0.0%` | `0.049 s` | `64.8 mm` | `1.17 g` |
| **`high_com_onewheel`** | **`OW2_onewheel_fp32`** | **`0.324 s`** | **`0.263 s`** | **`37.8°` (max `45.2°`)** | **`0.113 m`** | **`100.0%`** | **`0.0%`** | **`0.114 s`** | **`67.4 mm`** | **`1.12 g`** |

### `dt = 0.001 s` Finest-Timestep Convergence Check (4 Unseen Episodes, 1 per Regime)

At `dt = 0.001 s`, both `OW0_passive_coast` and `OW1_classical_pd` **turtle-flip upside down (`180.0°`)** on the high-speed `ski_ramp_curved_surf` episode, whereas **`OW2_onewheel_fp32` is the ONLY controller with `0%` turtle flips and `100%` upright landings**, achieving the highest mean 1-wheel duration (`0.235 s`), longest 1-wheel surf distance (`0.128 m`), and lowest chassis scrape (`0.120 s`):

| Policy (`dt = 0.001 s`) | `mean_1wheel_s` | `max_1wheel_s` | `1wheel_dist_m` | `upright_land_rate` | `turtle_flip_rate` | `chassis_scrape_s` | Composite Score |
|---|---:|---:|---:|---:|---:|---:|---:|
| `OW0_passive_coast` | `0.153 s` | `0.199 s` | `0.116 m` | `66.7%` | `33.3%` | `0.623 s` | `-54.83` |
| `OW1_classical_pd` | `0.228 s` | `0.305 s` | `0.105 m` | `66.7%` | `33.3%` | `0.451 s` | `-35.23` |
| **`OW2_onewheel_fp32` (`320 B`)** | **`0.235 s`** | **`0.289 s`** | **`0.128 m`** | **`100.0%`** | **`0.0%`** | **`0.120 s`** | **`+63.62`** |

Per-regime `dt = 0.001 s` results for `OW2_onewheel_fp32`:
- `flat_floor_jflick`: `0.000 s` 1-wheel, `peak_roll = 3.2°`, `a_y = 0.65 g`, `100%` upright
- `wedge_launch_stock`: `0.174 s` 1-wheel (`+30%` over OW0 `0.134 s`), `peak_roll = 29.5°`, `dist = 0.095 m`, `scrape = 0.035 s`, `100%` upright
- `ski_ramp_curved_surf`: `0.243 s` 1-wheel (`OW0` & `OW1` both flipped `180°`!), `peak_roll = 52.3°`, `dist = 0.170 m`, `scrape = 0.266 s`, `100%` upright
- `high_com_onewheel`: `0.289 s` 1-wheel (`2.28×` OW0 `0.127 s`!), `peak_roll = 35.0°`, `dist = 0.119 m`, `scrape = 0.058 s`, `100%` upright

---

## 3. Firmware Deployment Artifacts & Verification

- **C99 Header:** [`firmware/core/onewheel_fp32.h`](../firmware/core/onewheel_fp32.h)
  - Architecture: `10 → 6 → 2` (`tanh` hidden + `tanh` output bounded strictly to `[-1.0f, 1.0f]`)
  - Footprint: **`80` FP32 parameters = `320 B .rodata`** (well under the `<= 512 B` budget), **`0 B` static internal DRAM**
  - Strict C99 compilation: passes `gcc -std=c99 -O2 -Wall -Wextra -Werror -Wshadow -Wconversion -Wdouble-promotion -Wvla`
  - Parity & speed (`tests/test_onewheel_fp32.py`): `< 1e-5` bit-parity against Python mirror, `< 5000 ns` per inference
- **MicroPython-Safe Python Mirror:** [`firmware/core/onewheel_fp32.py`](../firmware/core/onewheel_fp32.py) (zero NumPy; includes zero-heap `__slots__` `OneWheelStateTracker` with 200 Hz accel-gated complementary filter)
- **Simulation & Training Script:** [`sim/mujoco/onewheel_acrobatics.py`](../sim/mujoco/onewheel_acrobatics.py)
- **Tests:** [`tests/test_onewheel_fp32.py`](../tests/test_onewheel_fp32.py) + `tests/test_ram_budget.py`

---

## 4. Rendered 3D Showcase Media & Full Results JSON

- **Stock mBot2 1-Wheel Surf (`OW0` turtle-flip vs `OW2` `61.5°` catch & upright landing, 0.5× slow-mo):**
  `/home/bjoern/.gemini/antigravity-cli/brain/c7c67d47-9c3f-48c5-a03a-c799d105dc76/renders/onewheel_stock_surf.mp4`
- **High-CoM mBot2 (+80 g @ 11 cm, `OW0` turtle-flip vs `OW2` `45.2°` surf & upright landing, 0.5× slow-mo):**
  `/home/bjoern/.gemini/antigravity-cli/brain/c7c67d47-9c3f-48c5-a03a-c799d105dc76/renders/onewheel_high_com.mp4`
- **Annotated 2×5 Keyframe Strip:**
  `/home/bjoern/.gemini/antigravity-cli/brain/c7c67d47-9c3f-48c5-a03a-c799d105dc76/renders/onewheel_keyframes.png`
- **Full Benchmark JSON:**
  `/home/bjoern/.gemini/antigravity-cli/brain/c7c67d47-9c3f-48c5-a03a-c799d105dc76/scratch/onewheel_r1.json`
