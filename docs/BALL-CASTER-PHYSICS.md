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

## 3. MuJoCo A/B Benchmark Summary (`sim/mujoco/ball_caster_sim.py`)

| Scenario | Stock Fixed-Axis Roller (1-DOF Y-hinge) | Ø25 mm POM Ball (`dry_petg_pom`, `μ_cup = 0.18`) | Ø25 mm POM Ball (`ptfe_lubed`, `μ_cup = 0.10`) |
|---|---:|---:|---:|
| **Flat grippy floor (`μ = 0.86`, `0.022 N·m` diff)** | `0.03 rad/s` (stalled in yaw) | **`10.32 rad/s`** (`roll = 0.89`, `0.0 N` lip) | **`11.57 rad/s`** (`roll = 0.87`, `0.0 N` lip) |
| **Slick floor (`μ = 0.18`, `0.016 N·m` diff)** | `6.41 rad/s` (`roll = 0.13`, slides) | `8.24 rad/s` (`roll = 0.18`, **slides!**) | **`7.41 rad/s`** (**`roll = 0.84`, rolls!**) |
| **Firm `Ø600 mm` PVC gym ball (`μ = 0.80`, `0.022 N·m` diff)** | `0.85 rad/s` (`0.86 mm` indent) | **`9.75 rad/s`** (`11.5×`, `0.0 N` lip) | **`10.93 rad/s`** (`12.9×`, `0.0 N` lip) |
| **Soft under-inflated `Ø600 mm` PVC (`> 2.8 mm` indent)** | — | Physically detects housing-lip contact (`~1.2 N`) | Physically detects housing-lip contact (`~1.8 N`) |

---

## 4. Usage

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
