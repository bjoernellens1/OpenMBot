# Ø25.0 mm POM Ball Roller Caster Physics Model

First-principles rigid-body, contact, and internal bearing-cup tribology model for the audited 2-piece bolted PETG + Ø25.00 mm POM ball caster ([cad/wheels/README.md](../cad/wheels/README.md), PR #264).

---

## 1. Geometry & Mass Properties (`openmbot/model/ball_caster_physics.py`)

Replacing the stock fixed-axis mBot2 roller (`6.993 g` @ `X = 60.14 mm`) and stock bracket (`3.007 g` @ `X = 69.82 mm`) with the printed Ø25 mm POM ball caster changes both mass distribution and contact geometry:

| Component | Mass (g) | CoM in `base_link` (mm) | Frame / Attachment |
|---|---:|---|---|
| Removed stock roller + bracket | `−10.00` | `(63.05, 0, −20.59)` | Removed |
| 2-piece PETG clamshell (`11.90 cm³` @ 92% FDM) | `+13.90` | `(46.46, 0, −13.06)` | Rigid on `base_link` |
| `2× M3 × 30 mm` screws + locknuts | `+4.30` | `(44.25, 0, −18.50)` | Rigid on `base_link` |
| Solid `Ø25.00 mm` POM/Acetal sphere (`ρ = 1410 kg/m³`) | `+11.54` | `(43.50, 0, −19.75)` | Free 3-DOF `ball` joint (`I = 7.21 × 10⁻⁷ kg·m²`) |
| **Net robot delta** | **`+19.74 g`** | Static caster load `2.49 N` (`+38%` vs stock) | Ground tangent `Z = −32.25 mm` |

Three conservative collision boxes (`HOUSING_COLLISION_BOXES`: upper body plus rear/front capture lips at `Z = −27.25 mm`, `5.0 mm` flat-floor clearance, beveled up to `10.0 mm` at rear/front ears) are attached rigidly to `base_link` in both MuJoCo and Gazebo so housing-lip grazing on deeply indented PVC gym balls or thresholds is physically detected.

---

## 2. 4-Facet PETG-on-POM Internal Bearing-Cup Friction Law

Because the POM ball glides on **4 upper oblique PETG bearing facets** (`60° / 120°` in `XZ`, lateral slope `0.42`, outward unit vectors `u_i = (±0.4610, ±0.3872, +0.7985)`) rather than recirculating steel balls, a tiny constant ball-joint damping (`1e-5 N·m·s/rad`) understates internal cup drag and misses the rolling-vs-sliding transition.

At every step, given external ground/ball contact force `F` on the ball (in `base_link`) and relative angular velocity `ω_rel = ω_ball − ω_chassis`:

1. **Unilateral 4-facet load distribution:** Solve `Σ N_i u_i = F` with `N_i ≥ 0` (elastic diagonal projection when all 4 facets carry compression, exact active-set fallback under heavy lateral/braking load, and lower capture-lip fallback when inverted `F_z < 0`). Under pure vertical support `F_z`, the wedge amplification is `Σ N_i / F_z = 1 / 0.7985 = 1.2524`.
2. **Exact passive Coulomb torque:** At each loaded facet `r_i = R u_i`, slip velocity `v_i = ω_rel × r_i` is strictly tangent to facet `i`, producing friction force `f_i = −μ_cup N_i v_i / √(|v_i|² + v_reg²)` and total resisting torque `τ_cup = Σ (r_i × f_i) − c_v ω_rel`.
   - **Strict passivity:** `P = ω_rel · τ_cup ≤ 0` unconditionally.
   - **Exact momentum conservation:** MuJoCo applies `+τ_cup` to `caster` and `−τ_cup` to `chassis` in world coordinates.
3. **Analytical effective rolling friction (`μ_eff = |τ| / (R F_z)`):**
   - Forward/backward roll: `μ_eff,fwd = 1.1547 · μ_cup` (`0.208` dry `μ_cup = 0.18`; `0.115` PTFE-lubed `μ_cup = 0.10`)
   - Lateral yaw roll: `μ_eff,lat = 1.1114 · μ_cup` (`0.200` dry; `0.111` PTFE-lubed)
   - Vertical drilling spin: `μ_eff,spin = 0.7540 · μ_cup`
   - **Rolling-vs-sliding criterion:** The ball rolls cleanly when `μ_ground > μ_eff` and slides when `μ_ground < μ_eff`.

---

## 3. Caster Profiles & Frozen-Policy Comparison (`legacy_ball` vs `stock_axle` vs `pom25_ball`)

Both MuJoCo (`sim/mujoco/robot_model.py`, `ball_balance.py`, `ball_elastic.py`, `ball_steer_fusion.py`) and Gazebo (`sim/gazebo/generate.py`, `ball_sim2sim.py`) now expose three explicit caster profiles via `normalize_caster_profile(...)`:

| Profile | Contact Geometry | Joint DOF | Purpose |
|---|---|---|---|
| `legacy_ball` (alias `stock`) | `Ø16 mm` sphere at `X = 60.14 mm` | 3-DOF free `ball` | Reproduces historical published baselines without silent drift |
| `stock_axle` (alias `stock_fixed_roller`) | **STEP Solid 27 crowned/tapered tread mesh** (`23.50 mm` total width, `3.31 mm` central crown at `R = 8.00 mm`, `1.50 mm` shoulder fillets, tapering to `R = 3.25 mm` at ends; `8.19 mm` reach at `10°` lean) at `X = 60.14 mm` | **1-DOF `Y`-axis hinge/revolute** | Physically faithful stock mBot2 roller (short flat-floor line contact, rounded shoulder contact on lean, rolls longitudinally, scrubs laterally on yaw) |
| `stock_cylinder` | Previous full-width `Ø16 × 23.5 mm` cylinder (`9.92 mm` reach at `10°` lean) at `X = 60.14 mm` | 1-DOF `Y`-axis hinge/revolute | Preserved full-width cylinder baseline for contour A/B comparison |
| `pom25_ball` (alias `pom25`) | `Ø25 mm` POM sphere at `X = 43.5 mm` + beveled PETG housing lip boxes | 3-DOF `ball` + 4-facet Coulomb cup friction | Audited printed Ø25 mm POM ball roller caster (PR #264) |

### STEP Solid 27 Stock Roller Contour vs Full-Width Cylinder (`stock_axle` vs `stock_cylinder`)

- **Geometry (`MBOT2.STEP` Solid 27, revolved around `Y`):** Total width `23.50 mm` (`Y ∈ [−11.75, +11.75] mm`), central cylindrical crown `3.31 mm` (`|Y| ≤ 1.655 mm`) at `R = 8.00 mm`, `1.50 mm` shoulder fillets tangent to linear end cones tapering to `R = 3.25 mm` at the ends.
- **Lean reach (`10°` sideways lean):** `8.19 mm` below the axle (vs `9.92 mm` for `stock_cylinder`, `−1.73 mm` less false sharp-edge reach). Shared across MuJoCo (`stock_caster_roller.obj`) and Gazebo (`ros/openmbot_ros/meshes/stock_caster_roller.stl`).
- **Matched 4-course MuJoCo M3 comparison (`4.0 s` elastic ball):** `stock_axle` (STEP contour) vs `stock_cylinder` shifts survival by `−0.080 s` to `+0.120 s` (mean `+0.020 s`: `56.25%` vs `55.75%`).
- **Real Gazebo Harmonic/DART (`600 mm @ 1.30 kg`, M3, seed 42):** `stock_axle` (STEP STL tread mesh) achieves `69.6%` (`0/4` full, `yaw_span 2.2°–17.8°`) vs `88.2%` (`1/4` full) for the artificially wide `stock_cylinder` (`−18.6 pp` roll-off sensitivity revealed once the `9.92 mm → 8.19 mm` shoulder taper is modeled). Loaded physical footprint on the real robot still requires passive bench measurement.

### A. Frozen-Policy 32-Run Elastic-Ball Comparison (`run_frozen_policy_comparison`, 4 paired 4.0 s maneuvers)

| Caster Profile | Frozen M2 `BallSteerFP32` Survival (`s`) | M2 Score | Classical Steer Survival (`s`) | Classical Score |
|---|---:|---:|---:|---:|
| `legacy_ball` (old idealized free sphere) | `92.6%` (`3.703 s`, `2/4` full) | `49.10` | `74.8%` (`2.992 s`, `1/4` full) | `36.39` |
| **`stock_axle` (cylindrical 1-DOF stock roller)** | **`56.0%`** (`2.240 s`, `0/4` full) | `33.39` | **`53.7%`** (`2.147 s`, `0/4` full) | `33.53` |
| **`pom25_ball` (`dry_petg_pom`, `μ_cup = 0.18`)** | **`68.8%`** (`2.752 s`, `+12.8 pp` vs `stock_axle`) | `36.54` | **`60.5%`** (`2.420 s`, `+6.8 pp`) | `32.89` |
| **`pom25_ball` (`ptfe_lubed`, `μ_cup = 0.10`)** | **`98.6%`** (`3.945 s`, **`+42.6 pp` vs `stock_axle`**) | **`56.35`** | **`73.4%`** (`2.935 s`, `1/4` full) | **`37.99`** |

*Takeaway:* The legacy free-sphere proxy hid a **`−36.6 pp`** lateral-scrub penalty on the real cylindrical stock roller (`92.6% → 56.0%`), while the Ø25 mm POM ball caster recovers **`+12.8 pp`** dry and **`+42.6 pp`** with a light dry-PTFE smear (`98.6%`, score `56.35`).

### B. Controlled MuJoCo Yaw & Lip-Clearance A/B Benchmark (`sim/mujoco/ball_caster_sim.py`)

| Scenario | Cylindrical `stock_axle` (1-DOF Y-hinge) | Ø25 mm POM Ball (`dry_petg_pom`, `μ_cup = 0.18`) | Ø25 mm POM Ball (`ptfe_lubed`, `μ_cup = 0.10`) |
|---|---:|---:|---:|
| **Flat grippy floor (`μ = 0.86`, `0.022 N·m` diff)** | `0.02 rad/s` (stalled in yaw) | **`10.41 rad/s`** (`roll = 0.93`, `0.0 N` lip) | **`11.69 rad/s`** (`roll = 0.90`, `0.0 N` lip) |
| **Slick floor (`μ = 0.18`, `0.016 N·m` diff)** | `6.29 rad/s` (`roll = 0.12`, slides) | `8.20 rad/s` (`roll = −0.13`, **slides!**) | **`7.48 rad/s`** (**`roll = 0.91`, rolls!**) |
| **Firm `Ø600 mm` PVC gym ball (`μ = 0.80`, `0.022 N·m` diff)** | `0.84 rad/s` (`0.86 mm` indent) | **`10.01 rad/s`** (`11.9×`, `0.0 N` lip) | **`11.20 rad/s`** (`13.3×`, `0.0 N` lip) |
| **Soft under-inflated `Ø600 mm` PVC (`> 2.8 mm` indent)** | — | Physically detects housing-lip contact (`~1.59 N`) | Physically detects housing-lip contact |

---

## 4. Passive Bench Friction-Measurement Protocol (Disarmed, Zero Actuation)

Before relying on `μ_cup` presets (`ptfe_lubed = 0.10`, `dry_petg_pom = 0.18`, `rough_dry = 0.26`) for physical tuning, measure actual printed PETG-on-POM cup friction passively (motors unpowered / robot disarmed):

1. **Dead-weight inclined-plane rolling onset (dry vs PTFE-lubed):** Place the assembled caster housing under a `250 g` (`2.45 N`, matching static caster load) mass on a high-grip mat (`μ_ground ≥ 0.80`, e.g., rubber mat or deflated PVC sheet) so the ball rolls rather than slides. Slowly tilt the plane until smooth rolling begins at angle `θ_fwd` (longitudinal) and `θ_lat` (lateral). Infer `μ_cup ≈ tan(θ_fwd) / 1.1547` and verify `tan(θ_lat) / tan(θ_fwd) ≈ 0.962`.
2. **Smooth-surface slide-vs-roll check:** Repeat on a clean laminated desk / tile (`μ_ground ≈ 0.20–0.25`) with a small ink mark on the POM ball; verify whether the mark rotates cleanly (rolling regime) or drags without rotating (sliding regime — apply dry PTFE spray to the 4 upper PETG facets and re-test).
3. **Loaded lip-clearance gauge on inflated gym ball:** Set the disarmed robot on the inflated `Ø600–650 mm` gym ball and slide a `1.0 mm` / `2.0 mm` feeler strip under both rear/front capture lips (`X = 30..57 mm`) to confirm zero housing-lip drag at working inflation pressure.

---

## 5. Usage

```python
from openmbot.model.ball_caster_physics import BallCasterPhysicsParams
from sim.mujoco.robot_model import stock_model
from sim.mujoco.ball_caster_sim import BallCasterCupPhysics
import mujoco

xml, assets = stock_model(dt=0.001, caster_profile="pom25_ball")
model = mujoco.MjModel.from_xml_string(xml, assets)
data = mujoco.MjData(model)
cup = BallCasterCupPhysics(model, BallCasterPhysicsParams.preset("ptfe_lubed"))
info = cup.step(data)  # applies exact 4-facet Coulomb cup torque + monitors lip contact
```

Run the standalone A/B benchmark and tests:

```bash
PYTHONPATH=. python3 sim/mujoco/ball_caster_sim.py
PYTHONPATH=. pytest -v tests/test_ball_caster_physics.py
```

All `μ_cup` presets (`ptfe_lubed = 0.10`, `dry_petg_pom = 0.18`, `rough_dry = 0.26`) are engineering priors pending physical tribology and yaw-drag bench measurement on printed PETG halves.
