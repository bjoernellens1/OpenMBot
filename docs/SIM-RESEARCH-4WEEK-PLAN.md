# 4-Week Simulation Research & Sim-to-Real Uncertainty Plan

> **Scope and safety boundary:** Strictly **simulation-only** research while physical mBot2 hardware is unavailable until mid-January (~4 weeks). **Zero physical balancing claims, zero hardware validation claims, and zero physical actuation authorization** are made or implied by any simulation result in this plan. All safety boundaries in [SECURITY.md](../SECURITY.md) remain in force; any future powered hardware trial requires separate qualification and approval after passive bench validation.

## 1. Objective & Current Maturity Snapshot

Physical mBot2 hardware is unavailable for approximately four weeks (mid-December to mid-January). Rather than pausing progress or extrapolating unverified simulation numbers into physical claims, this plan coordinates two simulation workstreams to maximize scientific leverage while explicitly quantifying, bounding, and prioritizing sim-to-real uncertainty for immediate mid-January bench collapse.

### Accurate Maturity Snapshot (as of `main` @ `426ca56`, Milestone 4 Frozen)

| Component | Status | Repo Evidence / Modules |
|---|---|---|
| Passive real-ball measurement & system ID protocol (P0) | **Implemented in code** (bench capture pending mid-Jan) | [BALL-PASSIVE-MEASUREMENT.md](BALL-PASSIVE-MEASUREMENT.md), [`sim/mujoco/ball_sysid.py`](../sim/mujoco/ball_sysid.py) |
| Coupled 5-mode elastic inflatable-ball model (P1a) | **Implemented & merged** (parameters `assumed` / calibration-pending) | [`sim/mujoco/ball_elastic.py`](../sim/mujoco/ball_elastic.py), [`sim/mujoco/ball_profiles.py`](../sim/mujoco/ball_profiles.py), [`sim/mujoco/ball_compliance.py`](../sim/mujoco/ball_compliance.py) |
| Zero-assistance virtual-hand release & paired controls (P1b) | **Implemented & merged** | [`sim/mujoco/ball_release.py`](../sim/mujoco/ball_release.py) |
| Body-fixed ribs, asphericity, valve imbalance, anisotropic friction & coherent randomization (P2a) | **Implemented & merged** (PR #195) | [`sim/mujoco/ball_surface.py`](../sim/mujoco/ball_surface.py), [`sim/mujoco/ball_randomization.py`](../sim/mujoco/ball_randomization.py) |
| Pressurized spherical shell reference in MuJoCo Flex (P2b) | **Implemented & merged** (PR #196) | [`sim/mujoco/ball_flex_reference.py`](../sim/mujoco/ball_flex_reference.py) |
| MAP-Elites dynamic bouncing strategy search & fine-step held-out validation (P3) | **Frozen (M4)** (16-worker archive + `dt = 0.5 ms` finalists) | [`sim/mujoco/ball_map_elites.py`](../sim/mujoco/ball_map_elites.py), [`docs/evidence/2026-12-19-m4-freeze/ball_map_elites.json`](evidence/2026-12-19-m4-freeze/ball_map_elites.json) |
| B5 closed-loop distillation, symbolic regression & C99 FP32 kernel (P4, PRs #198–#199) | **Frozen (M4)** (26-candidate ablation + exported C99 header) | [`sim/mujoco/ball_distill.py`](../sim/mujoco/ball_distill.py), [`firmware/core/ball_policy_fp32.{c,h}`](../firmware/core/ball_policy_fp32.c), [`docs/evidence/2026-12-19-m4-freeze/ball_distill_b5_summary.json`](evidence/2026-12-19-m4-freeze/ball_distill_b5_summary.json) |
| Sim-to-real uncertainty, cross-physics & sensitivity audit harness (PR #201) | **Frozen (M4)** (`0.055%` dt convergence; #1 risk = rib anisotropy) | [`sim/mujoco/sim_to_real_audit.py`](../sim/mujoco/sim_to_real_audit.py), [`docs/evidence/2026-12-19-m4-freeze/ball_cross_physics_audit.json`](evidence/2026-12-19-m4-freeze/ball_cross_physics_audit.json) |
| Matched multi-seed `B0–B3` impact-aware ball ablation (PRs #203, #209) | **Frozen (M4)** (`B0` leads multi-seed; `B3` privileged upper bound) | [`sim/mujoco/ball_impact_ablation.py`](../sim/mujoco/ball_impact_ablation.py), [`docs/evidence/2026-12-19-m4-freeze/ball_b0_b3_multiseed_summary.json`](evidence/2026-12-19-m4-freeze/ball_b0_b3_multiseed_summary.json) |
| 6D multimodal impact sensing, `H0.1–H0.4`, `N=1,000` MuJoCo scaling & `H7` ESKF/SLAM (PRs #200, #202, #204, #207, #208, #210) | **Frozen (M4)** (`H0.1–H0.4` FPR `17.7%–19.6%`, `4.44 cm` loc, `31.9°` dir, `0.022–0.026` ECE) | [`openmbot/impact_h0_variants.py`](../openmbot/impact_h0_variants.py), [`sim/mujoco/impact_scaling_benchmark.py`](../sim/mujoco/impact_scaling_benchmark.py), [`openmbot/ground_eskf.py`](../openmbot/ground_eskf.py), [`openmbot/slam.py`](../openmbot/slam.py) |
| Native C99 FP32 `H0` kernel, `±8 g` IMU range support & real Xtensa LX6 static ELF audit (PRs #205, #206) | **Frozen (M4)** (`impact_h0_fp32.o`: `13.2 KiB` Flash `-Os`, `5.7 KiB` RAM; `ball_policy_fp32.o`: `1.28 KiB` Flash `-Os`) | [`firmware/core/impact_h0_fp32.{c,h}`](../firmware/core/impact_h0_fp32.c), [`firmware/core/drivers/imu_range.h`](../firmware/core/drivers/imu_range.h), [`scripts/audit_xtensa_fp32.py`](../scripts/audit_xtensa_fp32.py), [`docs/evidence/2026-12-19-m4-freeze/xtensa_lx6_footprint.json`](evidence/2026-12-19-m4-freeze/xtensa_lx6_footprint.json) |
| Physical contact & braking direct-register IMU recordings | **Measured on hardware** (Dec 16 bench) | [`docs/evidence/2026-12-16/`](evidence/2026-12-16/README.md), [`scripts/replay_impacts.py`](../scripts/replay_impacts.py) |
| Deformable ball physics calibration | **Calibration-pending** (`assumed` / Flex-`fitted` only) | Awaits mid-Jan P0 passive bench captures |
| Real-world autonomous ball balancing | **Unvalidated** (no actuation authorization) | Deferred to post-bench hardware qualification |
| Original CyberPi ESP32 LX6 runtime cycle profiling | **Pending hardware** (`pending_disarmed_board_replay_chassis_off_mocked_motors`) | Static Xtensa ELF measured; runtime cycles require physical board |

---

## 2. Issue Consolidation & Coordinated Workstreams

To avoid duplicate simulation stacks or parallel runtimes (per [ROADMAP.md](../ROADMAP.md) and [CONTRIBUTING.md](../CONTRIBUTING.md)), all 4-week simulation work is consolidated under two tracked issues sharing one robot model, motor plant, sensor noise model, and evidence schema:

- **Stream A — Issue `#151` (Ball Balance & Elastic Control):**
  Elastic inflatable-ball physics, MuJoCo Flex cross-solver verification, MAP-Elites dynamic strategy discovery across 4 strategy families, B5 native FP32 distillation (`CompactMlpStudent` / `SymbolicLawStudent` / linear baselines), and cross-physics sim-to-real sensitivity auditing (`sim/mujoco/sim_to_real_audit.py`).
- **Stream B — Issue `#127` (Adaptive Multimodal Fusion & 6D Impact Sensing):**
  Measurement-conditioned MuJoCo 6D impact simulation grounded in `docs/evidence/2026-12-16/`, procedural impact playground (walls, corners, oblique strikes, caster bumps, hard braking negative controls), classical/learned/hybrid estimator ablations, and sparse-sensing SLAM integration prep (`openmbot/ground_eskf.py`, `openmbot/slam.py`).
- **Shared infrastructure (no duplication):**
  Canonical stock geometry and mass reconstruction (`openmbot/model/mbot2_spec.py`, `openmbot/model/mass_properties.py`), 50 Hz / 1 kHz motor plant (`sim/mujoco/drive.py`), direct-register IMU recording schema (`docs/evidence/2026-12-16/`), and C99/QEMU verification tooling (`scripts/qemu_*`).

---

## 3. Proposed 5-Milestone Timeline (Weeks 1–4 + Hardware Re-Entry)

> **Note:** The dates below are **proposed research milestones**, not hard schedule commitments. Progression between milestones is gated by verification evidence and stopping criteria rather than calendar dates.

### Milestone 1 (Proposed: 19–23 Dec) — Physics & Pipeline Qualification
- **Stream A (`#151`):**
  - Extract any available reference measurements from existing bench videos and `docs/evidence/2026-12-16/` recordings (IMU noise floor, braking pitch-rate dynamics, sampling jitter).
  - Verify contact dynamics, energy passivity (`ElasticTrial.elastic_energy_j()`), and timestep convergence (`dt = 1.0 ms` vs `0.5 ms`) across `soft` / `nominal` / `firm` profiles.
  - Cross-check reduced 5-mode elastic responses against `PressurizedFlexBall` (`ball_flex_reference.py`) for unilateral wheel-to-wheel coupling and top indentation stiffening.
  - Confirm end-to-end MAP-Elites -> B5 distillation pipeline (already landed in PR #199, `5196add`) and establish cross-physics + sensitivity baselines using `sim/mujoco/sim_to_real_audit.py`.
- **Stream B (`#127`):**
  - Condition MuJoCo impact contact parameters and sensor-rate/jitter models against the Dec 16 physical captures (`front.npz`, `front-oblique.npz`, `rear.npz`, `rear-turning-8g.npz`, `brake-forward-8g.npz`, `brake-reverse-8g.npz`, `rest.npz`).
  - Verify that simulated braking vs. wall-strike pulse widths reproduce the measured Dec 16 separation (1-sample turning-impact half-peak vs. 11–17 samples for hard braking at ~85–90 Hz).

### Milestone 2 (Proposed: 24–30 Dec) — Large-Scale Strategy Discovery & Procedural Impact Playground
- **Stream A (`#151`):**
  - Run large-scale MAP-Elites discovery across coherent ball-property distributions (`BallInstanceSampler` `train` split) while explicitly preserving and comparing **four distinct strategy families**:
    1. **Static equilibrium / low-excursion damping** (minimal vertical `az_rms`, low wheel reversals),
    2. **Periodic balancing** (sustained low-amplitude limit-cycle rocking / micro-oscillation),
    3. **Bounce synchronization** (phase-locked motor modulation exploiting compression/rebound authority),
    4. **Dynamic steering & capture** (non-zero yaw excursion, recovery from asymmetric hand release and lateral disturbance).
  - **Selection principle:** Prefer **robust multi-model / cross-physics strategies** (strong worst-group recovery across `rigid`, `compliant`, `elastic`, and `flex_calibrated` tiers + inflation/damping shifts) over nominal-only high scorers.
- **Stream B (`#127`):**
  - Build and run the procedural 6D impact playground with disjoint train/val/held-out obstacle geometries, approach velocities, oblique angles, and matched hard-braking / abrupt-turn negative controls.
  - Generate reproducible, seeded synthetic datasets labeled with exact contact wrench/location truth (for offline evaluation only) and realistic stock-sensor streams.

### Milestone 3 (Proposed: 31 Dec – 7 Jan) — Distillation, Observability & Estimator Ablations
- **Stream A (`#151`):**
  - Distill validated cross-physics MAP-Elites finalists into compact native C99 FP32 policies (`ball_distill.py`), comparing temporal MLP (`history_len` 20–200 ms), linear baselines, and sparse symbolic feedback laws (`SymbolicLawStudent`).
  - Run full sensor-group (`no_vertical_accel`, `no_gyro_roll_pitch`, `no_wheel_accel`, `no_prev_cmd`, `no_phase_contact`), temporal-window, and parameter-complexity ablations under the PR #189 B5 budgets (`<16 KiB` params, `<8 KiB` working RAM, `<=5 pp` recovery loss, zero new critical failures).
  - Evaluate **impact-aware / contact-phase balancing features** using **ONLY estimated stock-sensor contact features** (IMU vertical acceleration `az`, `d_az`, gyro rates, encoder slip/acceleration, and onboard `contact_ema` / estimated contact cues) — **never privileged MuJoCo contact forces, truth poses, or external computation at deployment**.
- **Stream B (`#127`):**
  - Run controlled ablations comparing classical (physics/threshold/matched-filter), learned (compact FP32), and hybrid 6D impact estimators at matched onboard sensor rates (~85–90 Hz IMU, 50 Hz encoders) with jitter, clipping, and dropouts.
  - Prototype sparse-sensing SLAM integration prep (marking wheel travel suspect on confirmed impacts, feeding bounded contact priors into `openmbot/ground_eskf.py` and `openmbot/slam.py` in simulation).

### Milestone 4 (Proposed: 8–14 Jan) — Hardware Preparation & Experiment Freeze
- **Freeze candidate pack:** Pin commit hashes, frozen MAP-Elites finalist archives, smallest qualified distilled B5 C99 headers (`ball_policy_fp32`), frozen 6D impact estimators, and full `sim_to_real_audit.py` JSON reports (including `cross_physics_matrix` and `sensitivity_ranking`).
- **Finalize passive calibration & synchronized recording tools:** Dry-run `sim/mujoco/ball_sysid.py` (IMU `.npz` + video marker CSV), `scripts/core_recording.py`, and `scripts/replay_impacts.py` on synthetic and Dec 16 captures so mid-January data collection requires zero ad-hoc scripting.
- **Host & QEMU validation:** Verify C99 host parity (`tests/test_ball_policy_c.py`), bounded RAM/stack budgets, and QEMU emulator smoke suites (`scripts/qemu_core_recording.py`, `scripts/qemu_managed_motion.py`) without altering the safety authority.

### Milestone 5 (Proposed: From mid-Jan) — Physical Qualification (Hardware Available)
- **Step 5.1 — Passive-first zero-actuation metrology & ball system ID:** Execute the sensitivity-ranked passive bench protocol ([Section 7](#7-mid-january-hardware-re-entry-checklist-passive-first)) with chassis power off or motion authority disarmed. Measure actual robot mass/CoM (`sim/mujoco/PHYSICAL.md`) and actual ball geometry, static sag, ringdown frequency/damping, unilateral coupling, rolling decay, and motors-off fallout (`docs/BALL-PASSIVE-MEASUREMENT.md`).
- **Step 5.2 — Sim-to-real prediction error audit:** Fit `measured`/`fitted` profiles via `ball_sysid.py`, measure open-loop passive trace errors (`compare_passive_traces`), and re-run `sim_to_real_audit.py` on the frozen candidate pack to quantify prediction error before any policy retraining.
- **Step 5.3 — Disarmed CyberPi ESP32 LX6 board benchmarks:** Run the exported C99 FP32 kernel on the physical ESP32 LX6 with **chassis power off and motor outputs mocked**, measuring actual board cycles, p99/max latency (`<1 ms`), stack/heap (`<8 KiB`), flash delta, and missed deadlines under concurrent acquisition/telemetry services.
- **Step 5.4 — Gate before supervised trials:** Only after passive errors are bounded, ESP32 LX6 budgets pass, and existing Core motion safety gates (`H2` in [ROADMAP.md](../ROADMAP.md)) are separately qualified and approved may any supervised raised-wheel or controlled balancing trial be scheduled.

---

## 4. Provisional Compute Allocation (Strix Halo / ROCm) & Stopping Criteria

| Workstream Bucket | Provisional Share | Primary Workload |
|---|---:|---|
| Ball strategy discovery (`#151`) | **40%** | MAP-Elites archive search across 4 strategy families, coherent domain randomization, parallel CPU/MJX rollouts |
| Physics & robustness (`#151`) | **25%** | MuJoCo Flex shell reference runs, cross-physics matrix (`rigid`/`compliant`/`elastic`/`flex_calibrated`), timestep & sensitivity sweeps |
| Impact sensing (`#127`) | **20%** | Procedural 6D impact playground generation, classical/learned/hybrid estimator ablations, SLAM replay |
| Distillation & ablation (`#151`) | **15%** | Closed-loop DAgger distillation, sensor/history/symbolic ablations, C99 host parity & audit sweeps |

### Verification Cadence & Explicit Stopping Criteria
- **Periodic native MuJoCo verification:** Any candidate discovered on accelerated/batched backends (e.g., MJX or coarse `dt = 1.0 ms` screens) MUST be re-verified in native CPU MuJoCo at `dt = 0.5 ms` on disjoint `held_out_instances` + `held_out_releases` before promotion.
- **Stop a discovery or ablation campaign when ANY of the following holds:**
  1. **Worst-group plateau:** Held-out worst-group `mean_hold_s` improves by `<2%` and `capture_rate` improves by `<2 pp` across two consecutive compute rounds.
  2. **Cross-physics rank inversion:** Top candidates on one tier fail to transfer to `flex_calibrated` or `compliant` tiers (signal to fix physics/randomization rather than burn more search compute).
  3. **B5 budget saturation:** A student already satisfies all simulation acceptance gates (`<=5 pp` recovery loss, zero new critical failures, `<16 KiB` params, `<8 KiB` RAM) and further sweeps only trade nominal score for complexity.
  4. **Compute budget ceiling:** Allocated bucket share is exhausted; log findings and freeze the best cross-physics robust candidate rather than overfitting to uncalibrated ball parameters.

---

## 5. Sim-to-Real Risk Register

Every modeled parameter is explicitly classified as **`measured`** (grounded in physical recordings), **`cad_derived`** (geometric/mass reconstruction awaiting bench metrology), or **`assumed` / `fitted`** (simulation-only approximation).

| Parameter / Subsystem | Provenance | Current Value / Basis | Risk if Wrong | Audit Stress Axis (`sim_to_real_audit.py`) | Mid-Jan Passive Experiment to Collapse Risk |
|---|---|---|---|---|---|
| Wheel track & yaw scale | **`measured`** | 116.6 mm track, 0.9596 yaw scale (`docs/evidence/2026-12-16/calibrated-odometry.json`) | Low (unit-calibrated) | Baseline fixed | Re-verify only if tires/chassis reassembled |
| Direct-register IMU rate, ranges & noise | **`measured`** | 90.5 Hz rest / 85.6 Hz impact; ±2 g (16384 cnt/g) & ±8 g (4096 cnt/g); braking ±4.6 m/s², 170°/s reverse pitch; turning impact 3.63 g (`docs/evidence/2026-12-16/`) | Medium (vibration coupling on elastic ball unmeasured; bias drift over longer runs) | `imu_noise_2.5x_bias_drift` | Passive rest + ball-mounted depress-and-release IMU capture |
| Low-duty lifted-wheel motor response | **`measured`** | 216.01 / 224.21 rpm & 24.01 / 16.45 ms voltage lag below 23% duty; 0 / 10 ms delay (`sim/mujoco/drive.py`, lifted stand) | Medium (unloaded only) | `control_delay_plus_40ms` | Lifted-wheel step check after re-entry (separate from passive bench) |
| Raised-wheel stop latencies | **`measured`** | 122 ms explicit stop, 175–532 ms link/lease stops (`docs/evidence/2026-12-16/raised-wheel-stop.json`) | Low for safety authority | — | Re-confirm under H2 before floor motion |
| Robot mass, CoM & inertia tensor | **`cad_derived`** | 502.123 g total, axle CoM (20.56, -0.02, 14.44) mm, `I_yy = 9.69e-4 kg·m²` (`docs/ROBOT-MODEL.md`) | High (ball balance equilibrium & pitch lever arm are CoM-sensitive) | Covered in instance/CoM sensitivity | Passive scale + tilt-fixture CoM measurement (`sim/mujoco/PHYSICAL.md`) |
| `imu_link` & `cyberpi_microphone` frames | **`cad_derived`** | Provisional housing coordinates (`docs/ROBOT-MODEL.md`), PCB orientation unverified | High for 6D impact localization & lever-arm compensation | Impact ablation sensitivity | Passive static gravity-axis alignment & tap-test registration |
| Inflatable ball stiffness (`k1`, `k3`, pressure) | **`assumed` / `fitted`** | Provisional `soft`/`nominal`/`firm` (`k1 = 680/1250/2250 N/m`, `P = 1.8/3.2/5.2 kPa`) or Flex-fitted (`ball_profiles.py`, `ball_flex_reference.py`) | **Critical** (shifts heave/tilt eigenfrequencies and contact patch width) | `inflation_soft`, `inflation_firm`, `cross_physics_matrix` | P0 Exp 2–3: static loaded sag & 5–10 mm vertical depress-and-release |
| Ball viscoelastic damping & hysteresis | **`assumed`** | Provisional `c_floor = 10.5–17.5 N·s/m`, `recovery_tau_s = 32–65 ms` | **Critical** (controls bounce decay and whether pumping/damping policies destabilize) | `damping_low_0.5x`, `damping_high_1.8x` | P0 Exp 3 & 6: ringdown log-decrement & unloaded rolling decay |
| Wheel-to-wheel & caster membrane coupling | **`assumed` / `fitted`** | 5-mode off-diagonal `K` matrix (`ball_elastic.py`) cross-checked with `PressurizedFlexBall` | High (alters roll-heave coupling and caster load transfer) | `cross_physics_matrix` (`compliant` vs `elastic` vs `flex_calibrated`) | P0 Exp 4–5: unilateral wheel depress & caster-end depress |
| Rib geometry, asphericity & traction anisotropy | **`assumed`** | `rib_amp = 0.5–2.0 mm`, `18–32` ribs, `mu_along / mu_across` ratio, valve CoM offset (`ball_surface.py`) | High (induces directional drift, rocking, and slip when crossing ribs) | `rib_anisotropy_2x` | P0 Exp 1 & 6: caliper rib/axis metrology & rolling settling orientation |
| Loaded motor torque, voltage sag & >23% duty | **`assumed`** | Nameplate 350 rpm, `stall_torque_nm = 0.145 N·m`, `coast_damping = 0.002` (`sim/mujoco/drive.py`) | High (commanded torque asymmetry or sag breaks recovery) | `motor_gain_asymmetry_15pct` | Preserved <=23% duty cap; loaded torque check deferred to H2 bench |
| Encoder quantization / gear backlash | **`assumed`** | 1° integer quantization (`SHIELD_DT` / 50 Hz) with zero modeled backlash | Medium (corrupts `wheel_accel` derivative at low speeds) | `encoder_quant_3deg` | Passive hand-rolled wheel backlash & deadband measurement |
| Onboard CyberPi MEMS mic structural coupling | **`assumed`** | Only external webcam audio exists in Dec 16 (`contact-acoustic.json`, separate clock) | High for acoustic impact corroboration | Stream B `#127` modality ablation | Passive tap test recording synchronized CyberPi mic + IMU (`<=20 ms` clock uncertainty) |

---

## 6. Anti-Overfitting & Anti-Shortcut Rules

Every simulation experiment under `#151` and `#127` must enforce these invariants:

1. **Disjoint held-out instances and releases:** Never train, search, or tune hyperparameters on `BallInstanceSampler` splits `"held_out_instances"` or `"held_out_releases"`. Keep a reserved untouched final slice for Milestone 4 freeze evaluation.
2. **Cross-physics / cross-solver verification:** Every finalist controller must be evaluated across matched scenarios on all four physics tiers (`rigid`, `compliant`, `elastic`, `flex_calibrated`) via `sim/mujoco/sim_to_real_audit.py`. Reject controllers that succeed only on one contact model.
3. **Timestep convergence:** Every promoted finalist must survive `dt = 0.5 ms` fine-step replay alongside `dt = 1.0 ms` (`ball_map_elites.py` `finalist_validation` and `sim_to_real_audit.py` `timestep_fine_0.5ms`), catching numerical contact-energy artifacts.
4. **Negative controls (motors-off, open-loop, flat-floor / hard-braking):**
   - Ball balance (`#151`): Pair `motors_off`, `open_loop`, and `feedback` rollouts from the exact same `ReleaseSnapshot` (`compare_release_modes`) so passive cradling or lucky releases cannot masquerade as active stabilization.
   - Impact sensing (`#127`): Include matched clear-floor hard braking, abrupt turns, and floor seams in every evaluation split to cap false positives.
5. **Zero-assistance release proof:** Assert `np.all(data.xfrc_applied == 0.0)` on every autonomous physics tick post-release and log virtual-hand `hand_work_j`, `peak_hand_force_n`, and `peak_hand_torque_nm`.
6. **Strict stock-sensor observability:** Deployment policies and estimators may consume **only** timestamped onboard stock signals (IMU, wheel encoders, previous commands, sonar/RGB where applicable, and purely sensor-derived contact/phase estimates). Privileged MuJoCo contact forces, sphere world pose, modal coordinates, or external computation are strictly forbidden as policy inputs.
7. **Host vs. ESP32 LX6 separation:** Host x86/ARM C99 benchmarks (`benchmark_student_c99_host`) verify functional bit-exact parity and sanity only. Reports must always preserve `esp32_lx6_status: "pending_disarmed_board_replay_chassis_off_mocked_motors"` and `physical_validation_status: "deferred_until_mid_january_hardware_available"` until measured on physical hardware.

---

## 7. Mid-January Hardware Re-Entry Checklist (Passive-First)

When the physical mBot2 becomes available in mid-January, **do not run powered ball trials first**. Collapse the highest-leverage sim-to-real uncertainties passively in the exact priority order emitted by `sim/mujoco/sim_to_real_audit.py` (`sim_to_real_readiness.priority_mid_january_bench_order`):

### Pre-Flight Safety Gate (Mandatory Before Any Hardware Session)
- [ ] Verify retained factory and pre-install 8 MiB flash recovery archives are intact ([ROADMAP.md](../ROADMAP.md#recovery-gate), [SECURITY.md](../SECURITY.md)).
- [ ] Keep chassis power **OFF** (or motion authority strictly disarmed) throughout all passive metrology, ball P0 captures, and ESP32 LX6 inference benchmarks.

### Passive Zero-Actuation Bench Sequence (Re-Ordered Automatically by Audit Sensitivity Ranking)
1. **Ball P0 Geometry & Inflation Baseline (`docs/BALL-PASSIVE-MEASUREMENT.md` Exp 1–2):** Measure unloaded diameters (pole, equatorial, rib crest/trough), ball mass, valve location, and static loaded indentation $\Delta z_{\mathrm{load}}$ at `soft`, `nominal`, `firm`.
2. **Ball P0 Vertical Ringdown & Hysteresis (`Exp 3`):** 5–10 mm gentle vertical depress-and-release with 120–240 fps tripod video + passive onboard IMU; run `python3 -m sim.mujoco.ball_sysid` to identify natural frequency $f_n$, damping ratio $\zeta$, and nonlinear $(k_1, k_3, c)$.
3. **Ball P0 Unilateral & Caster Membrane Coupling (`Exp 4–5`):** Side-wheel and caster-end 5–8 mm depress-and-release at aligned and cross-rib orientations to measure off-diagonal roll/pitch coupling.
4. **Ball P0 Rolling Decay & Motors-Off Fallout (`Exp 6–7`):** Unloaded ball rolling decay / valve resting angle, plus safe hand-caught motors-off robot release to validate passive instability time and direction via `compare_passive_traces`.
5. **Stock Robot Passive Metrology (`sim/mujoco/PHYSICAL.md`):** 3x repeated scale mass, level caster reaction, tilted caster reaction for exact `(x, z)` CoM, first chassis contact angle, and passive hand-rotated encoder backlash check.
6. **Passive IMU / Acoustic Tap Registration (`#127`):** Static gravity alignment of `imu_link` and gentle chassis tap tests with synchronized IMU + CyberPi microphone (`<=20 ms` clock mapping) — zero wheel motion.
7. **Model Update & Re-Audit:** Replace `assumed` fields with `measured`/`fitted` values, re-run `sim/mujoco/sim_to_real_audit.py` on the frozen Milestone 4 candidates, and record sim-to-real prediction errors.
8. **Disarmed ESP32 LX6 Inference Benchmark:** Run exported `firmware/core/ball_policy_fp32.c` on the real CyberPi with chassis power off and mocked motor outputs to measure p99/max latency (`<1 ms`), working RAM (`<8 KiB`), flash delta, and concurrent deadline margins.

---

## 8. 11-Item Mid-January Readiness Checklist

| # | Readiness Item | Stream | Current Status (as of `426ca56`, M4 Frozen) | Evidence / Artifact |
|---:|---|---|---|---|
| 1 | Physics & contact qualification (coupled 5-mode elastic, Flex shell reference, energy passivity, timestep convergence) | `#151` | **Complete & frozen (M4)** (`0.055%` dt convergence) | `ball_elastic.py`, `ball_flex_reference.py`, [`ball_cross_physics_audit.json`](evidence/2026-12-19-m4-freeze/ball_cross_physics_audit.json) |
| 2 | Zero-assistance virtual-hand release & paired motors-off / open-loop controls | `#151` | **Complete & frozen (M4)** (`zero_assistance_verified_all: true`) | `ball_release.py`, `tests/test_ball_release.py` |
| 3 | Coherent domain randomization with disjoint `held_out_instances` and `held_out_releases` | `#151` | **Complete & frozen (M4)** | `ball_randomization.py`, `tests/test_ball_surface.py` |
| 4 | MAP-Elites 4-family dynamic strategy discovery & fine-step held-out finalist validation | `#151` | **Complete & frozen (M4)** (16-worker archive, 3 fine-step finalists) | `ball_map_elites.py`, [`ball_map_elites.json`](evidence/2026-12-19-m4-freeze/ball_map_elites.json) |
| 5 | MAP-Elites -> B5 closed-loop native C99 FP32 distillation & acceptance gates (PRs #198–#199) | `#151` | **Complete & frozen (M4)** (`48 B` symbolic / `120 B` linear / `3.9 KiB` 100 ms MLP) | `ball_distill.py`, `ball_policy_fp32.{c,h}`, [`ball_distill_b5_summary.json`](evidence/2026-12-19-m4-freeze/ball_distill_b5_summary.json) |
| 6 | Cross-physics generalization (`rigid`/`compliant`/`elastic`/`flex_calibrated`) & sensitivity audit | `#151` | **Complete & frozen (M4)** (#1 risk = rib anisotropy `-22.1%`) | `sim_to_real_audit.py`, [`ball_cross_physics_audit.json`](evidence/2026-12-19-m4-freeze/ball_cross_physics_audit.json) |
| 7 | Impact-aware balancing features (`B0–B3` multi-seed ablation using ONLY stock-sensor signals) | `#151` / `#127` | **Complete & frozen (M4)** (honest multi-seed result: `B0` leads `B1/B2/B3`) | `ball_impact_ablation.py`, [`ball_b0_b3_multiseed_summary.json`](evidence/2026-12-19-m4-freeze/ball_b0_b3_multiseed_summary.json) |
| 8 | Measurement-conditioned 6D impact simulation, `N=1,000` continuous-contact scaling, `H0.1–H0.4`, C99 kernel & `H7` ESKF/SLAM | `#127` | **Complete & frozen (M4)** (`17.7%–19.6%` FPR, `4.44 cm`, `31.9°`, `13.2 KiB` Xtensa `-Os`) | `impact_h0_variants.py`, `impact_scaling_benchmark.py`, `impact_h0_fp32.{c,h}`, [`impact_scaling_m2_m4.json`](evidence/2026-12-19-m4-freeze/impact_scaling_m2_m4.json) |
| 9 | Milestone 4 experiment freeze pack (pinned SHA, C99 headers, Xtensa LX6 ELF audit, scaled JSONs) | `#151` / `#127` | **Complete & frozen (M4)** | [`docs/evidence/2026-12-19-m4-freeze/`](evidence/2026-12-19-m4-freeze/README.md) |
| 10 | Passive bench calibration, `±8 g` IMU range support & synchronized recording workflow ready | `#151` / `#127` | **Complete in code (M4)** (bench capture pending mid-Jan) | `BALL-PASSIVE-MEASUREMENT.md`, `PHYSICAL.md`, `ball_sysid.py`, `imu_range.h`, `imu.c` |
| 11 | Physical metrology, sim-to-real error verification & disarmed ESP32 LX6 runtime cycle profiling | `#151` / `#127` | **Pending hardware** (`deferred_until_mid_january_hardware_available`) | Scheduled for Milestone 5 (from mid-Jan) |

---

## 9. Quick-Start Audit Command

Run the sim-to-real cross-physics and sensitivity audit against a validated MAP-Elites finalist report (or an explicit seed fallback for smoke checks):

```bash
# Audit a validated MAP-Elites finalist across physics tiers and reality-gap perturbations:
python3 -m sim.mujoco.sim_to_real_audit \
  --map-elites-report /tmp/ball_map_elites.json \
  --scenarios 4 \
  --duration-s 1.2 \
  --json-out /tmp/sim_to_real_audit.json

# Fast smoke audit using an explicit seed fallback policy:
python3 -m sim.mujoco.sim_to_real_audit \
  --seed-index 1 \
  --fast \
  --json-out /tmp/sim_to_real_audit_smoke.json
```
