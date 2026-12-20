# Bounded Real-World Validation & Production Rollout (`#127`, `#151`)

This runbook governs the bounded physical bench validation of everything developed
on `main` during the December 18–20 simulation & firmware sprint (PRs `#195–#219`)
before promoting any capability into the default production path.

- **Safety contract:** All rules in [SECURITY.md](../SECURITY.md) apply without exception:
  verified local flash backup + recovery before first flash, OTA rollback slot armed,
  supervised motion with real stop/power-off path, `150 ms` motion lease expiry, and
  **zero physical actuation** during Gates `G0`, `G1`, `G2`, and `G5`.
- **Gate harness:** [`scripts/validate_rollout.py`](../scripts/validate_rollout.py) enforces
  every pass/fail threshold fail-closed and writes a versioned ledger JSON.
- **Independent promotion tracks:** Per `AGENTS.md`, a failed or deferred ball-balancing
  gate (`G5`) never blocks promoting validated sonar (`Track 1`) or virtual-bumper SLAM
  (`Track 2`).

---

## Gate Summary & Bounded Limits

| Gate | Scope | Motion / Power State | Bounded Trial Caps | Exact Pass Criteria |
|---|---|---|---|---|
| **G0** | Repo freeze + device backup & canary flash | Chassis OFF / wheels lifted | 1 backup + 1 OTA rollback check | All 16 M4–Dec 20 evidence files present, experimental C flags still opt-in, backup & OTA rollback verified, battery `>= 3.6 V` |
| **G1** | ESP32 LX6 runtime profiling (`H0.4`, `ball_policy_fp32`, `slam_feed_impact`, `±8 g` IMU) | **Disarmed / motors OFF** | Deterministic vector replay only | `imu_accel_fs_g == 8`, `H0.4 p99 <= 1.0 ms` (`max <= 2.0 ms`), `ball p99 <= 0.5 ms`, host FP32 parity `<= 1e-4`, zero heap allocs, `0` SLAM ring drops |
| **G2** | Passive `±8 g` 200 Hz IMU + 16 kHz mic chassis tap bench (`H0.4` virtual bumper) | **Disarmed / motors OFF** | `>= 12` gentle hand taps (6 regions × 2–3) + `>= 8` distractors (audio claps, external pushes) | `0%` IMU clipping, onboard mic median SNR `>= 8 dB`, distractor FPR `<= 10%`, **`0` phantoms** on audio-only or external pushes, contact region accuracy `>= 75%` |
| **G3** | Bounded floor sonar sweep, drive-by & hard-brake check (`slam_pipeline.c`, `SparseMap.tuned()`, `ForwardModelEMMap`, `PolarClearPathView`) | **Supervised bounded box** | `v <= 0.18 m/s`, travel `<= 1.25 m`, 1× 360° sweep (`60–90°/s`), 1× `0.8 m` drive-by past 1 small object, 1× open-space hard brake | **`0` hard-brake phantom obstacles**, doorway clear-path horizon `>= 80%` of measured corridor, zero `NaN`/singular SLAM faults |
| **G4** | Bounded low-speed tactile bumper & wait-free C SLAM (`SLAM_FREC_IMPACT`, `SLAM_MAX_TACTILE`, `300 ms` jolt gate) | **Supervised crawl** | `v <= 0.14 m/s`, trial travel `<= 0.65 m`, `3×` gentle soft low-curb bumps (`3–4 cm` tall) + `3×` gentle external nudges | `3/3` low-curb bumps stamped within `<= 12 cm` with jolt gate active, **`0/3` external-nudge phantoms** with `SLAM_FLAG_WANTED` set, lease stop `<= 150 ms` |
| **G5** | Passive real-ball sysid ([BALL-PASSIVE-MEASUREMENT.md](BALL-PASSIVE-MEASUREMENT.md)) | **Strictly passive / motors OFF** | Rib caliper/friction + static sag + `5–10 mm` ringdowns + hand-caught motors-off fallout | Critical params (`rib_geometry_friction_anisotropy`, `ball_viscoelastic_damping`, `ball_inflation_stiffness`) `measured`/`fitted`, ringdown freq error `<= 15%`, damping rel error `<= 30%`, fallout trace compared |

---

## Step-by-Step Execution Commands

### 1. Initialize Ledger & Run Host Preflight (G0)

```bash
python3 scripts/validate_rollout.py init-ledger --out /tmp/rollout-ledger.json
python3 scripts/validate_rollout.py preflight --ledger /tmp/rollout-ledger.json
```

Once hardware is on the bench (after verified local flash backup + OTA rollback slot check):

```bash
# Build opt-in canary image (keeps default production build untouched)
OPENMBOT_SLAM=1 OPENMBOT_IMU_ACCEL_FS_G=8 OPENMBOT_IMPACT_H0=1 OPENMBOT_BALL_POLICY=1 \
  ./scripts/build_firmware.sh

# Record device preflight into ledger (after backup & OTA rollback test)
python3 scripts/validate_rollout.py preflight \
  --backup-verified --ota-rollback-verified --battery-v 4.05 \
  --ledger /tmp/rollout-ledger.json
```

### 2. Disarmed Bench Gates (G1 & G2 — Zero Motor Actuation)

```bash
# G1: Score disarmed ESP32 LX6 runtime profile JSON
python3 scripts/validate_rollout.py profile-check \
  --in /tmp/g1-esp32-profile.json --ledger /tmp/rollout-ledger.json

# G2: Score disarmed 6-region hand-tap + audio/external-push distractor capture
python3 scripts/validate_rollout.py tap-bench \
  --in /tmp/g2-tap-capture.json --ledger /tmp/rollout-ledger.json
```

### 3. Bounded Supervised Floor Gates (G3 & G4 — `<= 0.18 m/s`, `<= 1.25 m` Box)

```bash
# G3: Replay bounded sweep + 0.8 m drive-by + hard-brake floor recording
python3 scripts/validate_rollout.py sonar-bench \
  --in /tmp/g3-sonar-floor.json --ledger /tmp/rollout-ledger.json

# G4: Score bounded <= 0.14 m/s low-curb bump vs external-nudge crawl trials
python3 scripts/validate_rollout.py tactile-crawl \
  --in /tmp/g4-tactile-crawl.json --ledger /tmp/rollout-ledger.json
```

### 4. Passive Real-Ball Identification Gate (G5 — Strictly Motors OFF)

Follow [BALL-PASSIVE-MEASUREMENT.md](BALL-PASSIVE-MEASUREMENT.md) (Priority #1 rib anisotropy,
Priority #2 viscoelastic damping, Priority #3 inflation stiffness), then score:

```bash
python3 -m sim.mujoco.ball_sysid --imu /tmp/ball-ringdown.npz --out /tmp/g5-ball-sysid.json
python3 scripts/validate_rollout.py ball-passive \
  --in /tmp/g5-ball-sysid.json --ledger /tmp/rollout-ledger.json
```

### 5. Check Independent Track Promotion Readiness

```bash
python3 scripts/validate_rollout.py promote-check --ledger /tmp/rollout-ledger.json
```

---

## Production Path Cutover Checklist (Only After Track Gates Pass)

1. **Track 1 (`G0 + G3` PASS) — Host Probabilistic Sonar & Clear-Path View:**
   - Enable `ForwardModelEMMap` (with selectable `near_far_stratified` mode for wide-open cluttered vs tight walled rooms) and `SparseMap.tuned()` as the default host/NavStack mapper profile in `openmbot/nav/stack.py`.
   - Expose `extract_clear_path_view()` (`PolarClearPathView`) and `localize_echo_on_map()` in the dashboard / navigation telemetry stream.
2. **Track 2 (`G0 + G1 + G2 + G3 + G4` PASS) — Firmware `±8 g` IMU + `H0.4` Virtual Bumper + Wait-Free C SLAM:**
   - Flip `esp32_lx6_runtime_cycles_measured: true` in `docs/evidence/2026-12-19-m4-freeze/xtensa_lx6_footprint.json` with measured p50/p99/max cycles.
   - Promote `OPENMBOT_IMU_ACCEL_FS_G=8` and `OPENMBOT_IMPACT_H0=1` from opt-in canary to default `OPENMBOT_SLAM=1` firmware builds in `firmware/core/micropython.cmake` (keeping a kill-switch override).
   - Recalibrate `impact_h0_weights_default.h` via `scripts/export_impact_h04_weights.py` if G2 shows onboard 16 kHz mic spectral shift relative to the external 48 kHz calibration.
3. **Track 3 (`G0 + G1 + G5` PASS) — Ball-Balance Passive Qualification:**
   - Replace `assumed` parameters in `sim/mujoco/ball_profiles.py` with measured G5 ranges and re-run `ball_distill.py` + `ball_cross_physics_audit` for the compact `B0` FP32 policy.
   - Active ball balancing remains gated behind a **separate supervised physical-actuation plan** after G5 passes.
