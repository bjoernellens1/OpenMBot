# Safe Active Exploration (`EXPLORE` Mode)

OpenMBot includes a zero-NumPy, single-threaded autonomous room-first active exploration controller ([firmware/core/explore.py](../firmware/core/explore.py)) integrated directly into the CyberPi on-device menu ([firmware/core/device_menu.py](../firmware/core/device_menu.py)) and validated in 3D rigid-body MuJoCo multi-room overhang worlds ([sim/mujoco/active_explore.py](../sim/mujoco/active_explore.py)).

> **Hardware safety boundary (`SECURITY.md`):** All results below are from 3D MuJoCo physics simulations and host unit tests. **No physical robot actuation has been performed.** Before running `EXPLORE` near real stairs or tabletops, verify quad-color overhang detection and floor contrast passively (motors disarmed) per [docs/EDGE.md](EDGE.md).

## 1. On-Device Menu Usage

1. Press **HOME** (or **MID**) on CyberPi → select **`DRIVE`** → **`EXPLORE`**.
2. Review the 1-tap safety confirmation (`START EXPLORE? / AUTO ROOM MAP. / KEEP CLEAR!`) and press **A** to start (or **B** to cancel).
3. On start, firmware automatically:
   - Enables the C edge guard (`edge_policy(True, 1)`) and switches the downward quad-color sensor to **40 Hz (`25 ms`)** push cadence (`configure_explore_sensors(True)`).
   - Arms motion (`motion_arm()`) only if no foreign owner (Link TCP or armed PS gamepad) holds control and `OP MODE != SAFELOCK`.
   - Steps `SafeActiveExplorer` cooperatively at ~20 Hz using bounded **250 ms** motion leases (`motion_drive(v, w, 250)`).
4. **Instant stop from anywhere:** Press **B**, **MID**, or short/long **HOME** to immediately call `motion_stop()`, restore default sensor cadence, and return to the Status screen.

## 2. Key 3D MuJoCo Physics Findings (Why Overhangs Tip mBot2)

3D rigid-body simulations of the stock mBot2 (`stock_model`) on finite elevated slabs with 45 cm sheer cliffs revealed two critical physical effects missed by 1D axle-based models:

1. **Caster margin (not axle margin) sets the fall limit:** Because mBot2's center of mass sits `+1.96 cm` ahead of the drive axle, the chassis tips nose-down (`0° → -42.5°` in `130 ms`) the instant the front caster (`+6.01 cm`) leaves a sheer ledge. The downward quad-color sensor (`+7.76 cm`) sits only **`1.75 cm`** ahead of the caster. At `0.15 m/s` with `160 ms` shield lag, the robot travels `2.4 cm` before braking and falls off the ledge.
2. **Hard immediate reverse worsens nose-down tipping:** Applying full reverse wheel torque while the caster is already unsupported exerts a nose-down chassis reaction torque (`-τ_wheel`) that accelerates the pitch dip.

### Resulting Safety Architecture

- **40 Hz (`25 ms`) quad-color push + 100 Hz C edge/pitch reflex** paired with an independent IMU pitch-dip (`-3.2°`), pitch-rate (`-22°/s`), and roll-tilt (`±6.5°`) guard.
- **Two-speed adaptive envelope:**
  - `v_cautious = 0.075 m/s` whenever driving over unverified/frontier floor (guarantees positive caster stopping margin -> `0.0°–0.1°` max dip, **0 falls** across all worlds).
  - `v_cruise = 0.180 m/s` only over floor cells already verified flat under the drive wheels (`visited == 1`).
- **Brake-first (`120 ms` zero-velocity stop), then gentle reverse (`-0.10 m/s`, `0.22 m`) recovery**, plus a `PHASE_FAULT` safe stop if a color-blind drop hooks the caster past `-12°` with zero reverse progress.
- **Permanent `CELL_HAZARD` keep-out barrier** (`0.24 m` inflated clearance) stamped ahead of (or beside, on roll-tilt) every overhang event and **never erased** by subsequent sonar rays.

## 3. Room-First Doorway-Gated Exploration

- **Compact MicroPython grid:** `96 × 96` cells at `0.06 m/cell` (`5.76 m × 5.76 m`, `27 KiB` across three `bytearray` buffers, zero NumPy, zero extra `_thread` stacks).
- **Wide-cone sonar doorway un-smearing:** mBot2's `±13°` sonar cone can smear doorway jambs inward; direct central free rays decrement `hits[i]` ahead of the beam endpoint to cleanly re-open true doorways without erasing `CELL_HAZARD`.
- **4-axis doorway chokepoint mask (`detect_doorway_mask`) & 2-tier frontier gating:**
  - **Tier 1 (`IN_ROOM`):** Reachable frontiers inside the current room (BFS cannot cross doorway chokepoint cells). Always exhausted first so the current room is mapped thoroughly before leaving.
  - **Tier 2 (`PORTAL`):** Frontiers reachable only across a doorway chokepoint. Unlocked only once no reachable `IN_ROOM` frontiers remain, targeting the deepest cell across the doorway to pull the robot cleanly into the next room.

## 4. MuJoCo Experiment Summary (Round 4 — 46 Episodes)

Run via:

```bash
python3 -m sim.mujoco.active_explore --duration 80 --out /tmp/active_explore.json
```

All episodes simulate the full 3D rigid-body stock mBot2, calibrated drivetrain PD torque limits, `160 ms` shield lag, `±13°` 5-ray sonar, 40 Hz quad-color floor spots, noisy encoder+gyro odometry, and real 45 cm drop-offs across **4 training worlds** (`train_2room_south_balcony`, `train_2room_north_cliff`, `train_2room_stairwell_and_pillar`, `train_3room_l_floorplan`) and **3 disjoint unseen held-out worlds** (`heldout_2room_asymmetric_cliff`, `heldout_3room_dual_overhang`, `heldout_2room_cutout_clutter`).

### Training Suite (4 Multi-Room Overhang Worlds, 80 s each)

| Policy | Falls | Overhang Recoveries | Hazard Re-entries | Room 1 Cov @ Exit | Total Floor Cov | Rooms ≥ 80% | Max Nose Dip | Score |
|---|---:|---:|---:|---:|---:|---:|---:|---:|
| `P0_random_bounce_no_rev` | **1** | 2029 | 0 | 50.3% | 47.3% | 0.50 | 42.2° | -151.65 |
| `P1_nearest_frontier` | 0 | 3 | 1 | 93.2% | 70.1% | 1.25 | 0.1° | 179.89 |
| `P2_info_gain_no_room_gate` | 0 | 7 | 0 | 92.7% | 78.1% | 1.25 | 0.1° | 192.88 |
| `P4_rf_fast_cruise` | 0 | 7 | 0 | **94.5%** | **86.1%** | 1.75 | 0.2° | 213.89 |
| **`P8_rf_no_verify` (default)** | **0** | **6** | **0** | **93.2%** | **83.2%** | **2.00** | **0.1°** | **214.40** |

### Disjoint Held-Out Suite (3 Unseen Worlds, 80 s each) & `dt = 0.001 s` Convergence

| Policy / Split | Falls | Overhang Recoveries | Hazard Re-entries | Room 1 Cov @ Exit | Total Floor Cov | Max Nose Dip |
|---|---:|---:|---:|---:|---:|---:|
| `P0_random_bounce_no_rev` (held-out) | **3 / 3** | 1283 | 0 | 17.2% | 7.9% | 42.6° |
| `P2_info_gain_no_room_gate` (held-out) | 0 / 3 | 3 | 0 | 97.9% | 66.8% | 0.1° |
| **`P8_rf_no_verify` (held-out)** | **0 / 3** | **3** | **0** | **98.4%** | **62.1%** | **0.1°** |
| **`P8_rf_no_verify` (`dt = 0.001 s`, 55 s)** | **0 / 1** | **1** | **0** | **96.0%** | **57.4%** | **0.0°** |
