# Sparse-sensing SLAM

The simulator has ground-truth tests, and an opt-in dashboard preview processes
live CyberPi sonar and odometry. The wall-line C pipeline is available for
host-side qualification. See the [roadmap](../ROADMAP.md) for the full
localization and mapping goals.

## Live robot preview

Start the real dashboard with `python scripts/teleop_web.py --host ROBOT_IP --slam-preview`. **Debug** shows the processed sample and scan counts, and how far the SLAM pose differs from the display pose. The `slam` object in `/telemetry` carries the candidate pose, spread, sample age, scan processing time and dropped-input count. The dashboard host runs the filter on a bounded queue. Drive and turn manually so the filter sees obstacles from different directions. The normal pose and map remain the source for the 3D view while the candidate is evaluated.

The host interpolates fused pose to the CyberPi's sonar timestamp. It skips saturation at the firmware's 3 m ceiling, samples without a nearby position on the same clock, and samples flagged as wheel slip or stand use. During a gap in echoes, the reported candidate applies the last correction to current odometry. `stamp_us` records the last processed sonar sample, while `pose_t_us` dates the current candidate pose. Clearing the map, switching robot or backend, or observing a device clock restart resets the candidate.

The preview uses eight particles, 6 cm cells, a 65° in-place scan threshold and a narrower motion-noise model for already-fused odometry. In replay of three real drives (5,262 timestamped sonar readings), scan processing p95 was 1.0, 5.6 and 6.6 ms on the dashboard host. Compared with an odometry-only version of the same mapper, mean next-echo prediction error on paired readings was 11→11 cm, 26→24 cm and 57→39 cm. The third recording's median error rose from 15 to 26 cm. This checks how well the existing map predicts subsequent echoes. Pose and wall accuracy still need a floor drive with independent position and heading references.

## Method

Sensors used: fused odometry (wheels + gyro) as the backbone, the single forward ultrasonic cone (15 deg half angle, 3 m), optionally the quad colour sensor. A lone echo carries little geometry, so the robot gathers it in sweeps (in the spirit of Beevers and Huang, *SLAM with sparse sensing*, ICRA 2006):

1. **Sweep planner** (`SweepPlanner`): a 360 deg turn in place about every 1 m travelled, or earlier (after >= 0.3 m) when the particle cloud spreads over 6 cm or 3 deg. The turn profile is a trapezoid at 55 deg/s (ramps 0.3 s, 6 deg overlap): at 32 Hz that is 0.58 samples per degree; rates above 60 deg/s are refused.
2. **Multi-scan** (`GridSlam.add_sample`): every echo is stored with the odometry pose of its own timestamp, expressed in the frame of the scan start and decimated to one beam per 3 deg (or 4 cm while driving). A sweep closes into one scan; driving closes a small scan every 0.5 m.
3. **Rao-Blackwellised grid particle filter** (`GridSlam`): N particles (default 100, the demo uses 60), each a pose, an odometry error model (wheel scale and gyro bias, estimated per particle) and its own log-odds map (4 cm cells).
   - Motion: odometry delta as rot1, trans, rot2 with noise proportional to the motion plus a yaw random walk of 0.01 rad/sqrt(s); the particle's own scale and gyro-bias state (prior 3 % / 0.003 rad/s, roughened at every resample) is removed from the delta, so systematic drift is learned instead of only being diffused.
   - Scan matching, improved proposal (`_match_scan`): before a sweep or a driving scan weighs the particles, every particle runs a coarse-to-fine correlative search (+-3 cm x/y, +-6 deg yaw, 0.5 cm / 1 deg at the end) of the scan's echo arcs against the likelihood field of its OWN map (occupied cells, weighted by evidence, smoothed over 6 cm). The matched pose replaces the odometry pose only where it raises that particle's scan likelihood, and the particle's current pose follows rigidly.
   - Measurement: for every beam the particle's map predicts the echo (nearest occupied cell inside the +-15 deg cone, the same rule the sonar obeys); the scan likelihood is a Gaussian on measured minus predicted range (sigma 4 cm + 3 %) mixed with an outlier floor. Beams over unmapped space are neutral. The scan is tempered by at most 0.3 and the temperature is lowered until at least 30 % of the particles stay effective (beams are correlated and the likelihood is very peaked; without this every sweep collapsed the cloud onto one ancestor).
   - Map update: wide-beam inverse sensor model as in `sparse_map` (free evidence inside the cone weighted by angle, occupied arc at the range weighted by a Gaussian in angle), vectorised over particles and beams, clipped per scan, log-odds clamp +-4.
   - Resampling: systematic, when N_eff < N/2, with 8 mm / 0.2 deg roughening. Recovery rule: a collapse (N_eff < N/10) triples the roughening for that resample (`recoveries` counts them).
4. **Colour loop closure** (`FloorMarks`, off by default, `--loop-closure`): at 10 Hz each particle predicts the four floor colours under the quad spots from a known floor layout (sim: `sim_arena.floor_rgb`). The prior is conservative and gated: it acts only when at least one spot sees a mark (a colour away from the plain floor, so "no mark" never penalises), all marks seen share one colour (identity unambiguous), the cloud is compact (position std <= 0.35 m) and at least 5 % of it already predicts exactly the observed colours (the mark is within reach). Otherwise it is silent. When it acts, each mismatching spot costs a particle 0.8 in log weight.
5. **Output**: `GridSlam.to_sparse_map()` hands the best particle's blocks to a `sparse_map.SparseMap` (same 16x16 blocks, NMS and `snapshot()` / `take_diff()` encoding).

## Memory

The map is a pool of 16 x 16 cell float32 blocks (1 kB). A particle holds only a table of block slots (`nbx x nby` int32, 660 B at 7 x 9 m); the table slot 0 is a shared, never written empty block. Resampling copies the survivors' tables and recounts the references (`refs`), so descendants share every block; a particle that writes into a block with more than one reference first copies it (copy-on-write, `_own`). Memory therefore grows with the area that was seen and with the places where the particles' histories really differ, not with the window (`GridSlam.memory()`; the table window itself is still fixed by `bounds`).

| 7 x 9 m window, 4 cm cells, 60 particles | per particle | total |
|---|---|---|
| v1, dense float32 grid per particle | 159 kB | 9.5 MB |
| v2 blocks, copy-on-write (8 runs below: min / mean / max) | 9 / 40 / 63 kB | 0.5 / 2.4 / 3.8 MB |

An empty filter costs about 0.8 kB per particle (tables and poses). The low end (9 kB) is a run whose cloud collapsed onto few ancestors that share most history, the high end (63 kB) a run whose cloud stayed diverse; even that is 40 % of the dense grid.

## Results (simulator)

`python3 scripts/slam_sim.py [--seed S] [--loop-closure] [--steer own|truth]`: 9-waypoint loop through the default arena (4-5 min), injected odometry error of 3 % wheel scale and 0.0015 rad/s gyro bias (about 5 deg/min; the arena's own drift is 0.7 deg/min), 60 particles. Position error vs ground truth over every sonar sample; map precision/recall as in `tests/test_sparse_map_quality.py` (occupied cell within 5 cm of a true surface / observed surface cells recovered), 4 cm cells. Odometry-only is the same mapper with one noiseless particle and no matching. The drive depends on the filter's own sweep triggers, so the odometry rows differ slightly per run. Pass = SLAM precision >= odometry precision and RMS <= 0.15 m (marked *, fail).

Steering by the simulator's ground truth (`--steer truth`, what the tests use); all 9 waypoints reached, no collisions:

| seed | LC | odometry RMS / max [m] | odometry heading | SLAM RMS / max [m] | SLAM heading | precision odo / SLAM | recall odo / SLAM |
|---|---|---|---|---|---|---|---|
| 0 | no | 0.54 / 0.95 | 24.7 deg | 0.24 / 0.43 * | 5.1 deg | 0.55 / 0.47 * | 0.23 / 0.20 |
| 1 | no | 0.48 / 0.93 | 21.8 deg | 0.22 / 0.34 * | 3.3 deg | 0.63 / 0.58 * | 0.24 / 0.34 |
| 2 | no | 0.54 / 0.95 | 24.7 deg | 0.08 / 0.15 | 1.4 deg | 0.57 / 0.79 | 0.24 / 0.76 |
| 3 | no | 0.54 / 0.95 | 24.7 deg | 0.11 / 0.21 | 3.8 deg | 0.58 / 0.51 * | 0.24 / 0.32 |
| 0 | yes | 0.50 / 0.95 | 22.9 deg | 0.15 / 0.27 | 4.3 deg | 0.61 / 0.64 | 0.24 / 0.61 |
| 1 | yes | 0.52 / 0.94 | 23.5 deg | 0.17 / 0.28 * | 1.7 deg | 0.60 / 0.57 * | 0.23 / 0.32 |
| 2 | yes | 0.50 / 0.95 | 22.9 deg | 0.08 / 0.15 | 3.5 deg | 0.61 / 0.72 | 0.23 / 0.61 |
| 3 | yes | 0.50 / 0.95 | 22.9 deg | 0.19 / 0.36 * | 0.5 deg | 0.61 / 0.54 * | 0.23 / 0.29 |

Steering by the filter's own pose (`--steer own`, default of the script; stop, sweep and back off 0.8 s when the sonar sees < 0.25 m, which never triggered); all 9 waypoints reached, 0 collisions:

| seed | LC | odometry RMS / max [m] | odometry heading | SLAM RMS / max [m] | SLAM heading | precision odo / SLAM | recall odo / SLAM |
|---|---|---|---|---|---|---|---|
| 0 | no | 0.58 / 1.03 | 26.0 deg | 0.21 / 0.39 * | 2.1 deg | 0.61 / 0.62 | 0.25 / 0.34 |
| 1 | no | 0.57 / 1.02 | 25.4 deg | 0.22 / 0.38 * | 3.3 deg | 0.61 / 0.53 * | 0.25 / 0.36 |
| 2 | no | 0.54 / 1.00 | 24.2 deg | 0.17 / 0.34 * | 0.4 deg | 0.62 / 0.62 | 0.28 / 0.42 |
| 3 | no | 0.54 / 0.97 | 24.8 deg | 0.07 / 0.11 | 6.3 deg | 0.61 / 0.74 | 0.26 / 0.68 |
| 0 | yes | 0.51 / 0.95 | 22.5 deg | 0.09 / 0.17 * | 5.3 deg | 0.62 / 0.61 * | 0.25 / 0.48 |
| 1 | yes | 0.49 / 0.89 | 22.5 deg | 0.07 / 0.16 | 3.4 deg | 0.59 / 0.83 | 0.27 / 0.69 |
| 2 | yes | 0.53 / 1.01 | 23.7 deg | 0.25 / 0.42 * | 0.2 deg | 0.60 / 0.54 * | 0.27 / 0.29 |
| 3 | yes | 0.54 / 1.05 | 24.2 deg | 0.26 / 0.41 * | 1.3 deg | 0.64 / 0.53 * | 0.23 / 0.25 |

Reading. The pose still beats the odometry by a factor 2-8 in every run (RMS 0.07-0.26 m against 0.5-0.6 m, final heading 0.2-6 deg against 22-26 deg), but the v2 targets are only partly met: 3 of 8 combinations pass the strict criterion with ground-truth steering (RMS <= 0.15 m and precision >= odometry), 2 of 8 with own-pose steering, and in the failing runs the map is as wrong as the odometry map (precision 0.47-0.58 against 0.55-0.63). Steering by the filter's own pose costs nothing systematic: it reaches the same waypoints without collisions and its results are in the same spread as with ground truth. Findings of the v2 work:
- Results are chaotic: any small change of a parameter or random draw moves a run from 0.07 to 0.3 m, so a 12-run test over seeds 0-5 with and without LC is the smallest set that still ranks variants; 100 or 200 particles did not change the failure rate, so the failures are not sampling noise but ambiguous or unmodelled situations. In the logs the cloud spreads to 10-18 cm at a corner turn near the south wall, then collapses onto a wrong mode, and the error stays until the next overlap. Most sweeps see mostly unmapped walls (best per-beam log-likelihood -1 to -2.4 against -0.2 for a perfect fit), i.e. little overlap with the map.
- Scan matching helps only in a narrow window. A +-12 cm x/y search (the first version) lowered precision in most runs, even when a shift was accepted only if it raised the likelihood: the likelihood field of a wide-beam map rewards snapping onto smeared arcs, and a translation along a wall is unobservable. +-3 cm and +-6 deg keeps the yaw correction (the dominant drift) and is roughly neutral for position; with perfect odometry and low motion noise the matcher is still slightly worse than none (RMS 0.067 vs 0.025 m).
- Temperature and N_eff: the old 0.3 temperature collapsed the cloud at every sweep (a resample after every scan); keeping 30 % effective particles together with learning wheel scale and gyro bias per particle was the most useful change (failures on seeds 0-5 with and without LC fell from about 8 of 12 to 4-6 of 12 in my sweeps, which is within the run-to-run noise of a single sweep).
- Colour loop closure with the gate is silent in most scans. It is not guaranteed to help: in 4 of 8 runs (both steering modes) RMS is better with it and in 4 worse; because every changed weight changes the whole run these single-seed differences cannot be attributed to the mark.

Wall accuracy is only measured through the precision column (cells within 5 cm of a true surface). PNGs (truth / odometry-only map / SLAM map) are written to the `--out` directory.

`tests/test_slam.py` uses a shorter drive with a stronger injected drift (5 %, 0.004 rad/s) and 40 particles (about 7 s for the file).

## Limits

- Long featureless corridors: a wall seen only from one side fixes the distance but not the position along it; the cloud elongates and odometry error along the corridor is not corrected. Use the colour marks or a sweep near a corner.
- Clutter and thin objects: the wide beam returns the nearest surface in 30 degrees, so small obstacles smear into arcs until other poses carve them; the likelihood is only as good as the early, smeared map.
- Sonar-blind surfaces: smooth walls can reflect sound away at oblique angles. Turn the front sensor toward the wall and repeat from separated positions. Use the resulting echoes as wall evidence and treat missed returns as ambiguous.
- Fixed window: the block table is bounded by `bounds` (default the arena plus margin); a real home needs a hashed table so the window can grow.
- Sweeps cost time (about 6.6 s per metre of driving at the default); the planner is open loop and does not yet pick informative places to sweep.
- The live preview is experimental. The injected simulator drift is a model, and there is no measured pose or wall error for the live preview yet.

## Map adapter for future use

`GridSlam.to_sparse_map()` returns a `SparseMap`, i.e. what the 3D view already consumes. Integration needs three lines where the teleop server handles sensor events (names are the existing `sync_events` kinds):

```python
slam = GridSlam(particles=100); planner = SweepPlanner()          # once
# on each "sonar" event ev, with od = the device odometry pose (x, y, yaw):
slam.add_sample(ev["t_us"] * 1e-6, od, ev["range_m"]); sparse_map_view = slam.to_sparse_map()   # throttle to ~1 Hz / on scan close
# on each "color" event: slam.update_colors(ev["colors"])           # only with floor_marks=FloorMarks(...)
```

Then publish `sparse_map_view.snapshot()` (first time) and `.take_diff()` (afterwards) through the existing map transport instead of the odometry-fed `SparseMap`. Sweeps are driven by `SweepPlanner.update(od, *slam.spread())` and `profile()`; call `slam.begin_sweep()` / `slam.end_sweep()` around the turn. The SLAM pose is `slam.pose()` (map frame = odometry frame at start).

## Wall-line SLAM in simulation

**Why the grid failed and what to do instead.** v2 matched a single wide-beam echo (30 deg) against a dense map: one sweep overlaps little with a smeared grid, a translation along a wall is unobservable, and the particle cloud locks onto wrong modes at corners. The same wide beam is, however, an excellent *wall sensor*: when the wall normal lies inside the 15 deg half-angle the echo is the perpendicular distance, so a 360 deg sweep gives each planar wall a plateau of equal ranges with 1/cos shoulders (a "region of constant depth", Leonard and Durrant-Whyte). Fitting that model to the sweep gives the normal bearing to about 0.2-1 deg and the offset to about 2-3 mm, from *one* sweep. Indoors, walls are mostly axis-aligned, so v3 stores **Manhattan wall lines** as landmarks and runs a small EKF over them instead of a map.

**State** `x = [px, py, theta, kappa, bias, c_0 .. c_(n-1)]`: pose in the building frame, wheel scale error `kappa` and gyro bias `bias` (self-calibration, `LineSlam.calibration()` feeds the robot's wheel calibration), and one scalar offset `c_i` per wall. A wall is `n_i . p = c_i` with the normal `n_i = k_i * 90 deg`, so a landmark has **one** degree of freedom (the Manhattan prior replaces the direction state; the wall angle is not a state but a *heading measurement*). The building frame is fixed by the first sweep (weighted median of the wall bearings mod 90 deg); the start pose is origin. The state is at most 5 + 64 floats; P is 69 x 69.

**Pipeline per sweep** (`LineSlam._process_sweep`):
1. *Odometry* (every sample, 32 Hz sonar / 100 Hz odometry): `ekf_predict` with the wheel scale and gyro bias states; process noise from distance and rotation plus random walks of `kappa` and `bias`.
2. *RCD extraction* (`extract_walls`): every echo of the sweep is placed with the corrected pose of its own timestamp (the turn is integrated backward from the end pose, so the sweep is a rigid scan). Start values come from a Hough vote on `r cos(offset past the cone edge)` around the expected Manhattan bearings (after the first sweep) or from a ring of bearings (first sweep). Each candidate is fitted by robust Gauss-Newton (`fit_wall`: `r = D / cos(max(|beta - al| - 15 deg, 0))`, gate 3 sigma / 12 mm), refitted on the contiguous run in bearing around the normal (so a second surface at a similar range is not absorbed), and kept only with a plateau, shoulders and an rms residual below 1.6 sigma. Walls that end at the foot of the perpendicular (box edges, `edge` flag) give a biased bearing and are used for the distance only.
3. *Manhattan heading*: every fitted bearing minus the nearest multiple of 90 deg is a direct heading measurement (joint EKF update with the offset, `H = [dtheta, c, p]`); with a large heading uncertainty (after a blind drive) the sweep's walls must first agree on one offset (consensus within 2.5 deg), then each is applied.
4. *Data association = loop closure*: a fitted wall matches a landmark of the same side `k` whose along-wall extent overlaps (0.3 m), by Mahalanobis gate (chi2 <= 9, 2 dof). A match against a landmark not observed for 2.5 m of travel is a **revisit**; if it moves the pose (>2 cm / 0.7 deg) it is logged as a **loop closure event**. The EKF update is the correction: pose, bias, scale and *all* landmarks sharing covariance with it move together (no separate optimisation), so the trajectory and the map are corrected at once.
5. *False closures*: a wall that fails the gate while the pose is well known (< 12 cm) or whose residual is below 12 cm is **rejected**, not matched and not added (it would only make a duplicate); a wall that fails with an uncertain pose becomes a new landmark. Two similar-looking corners therefore never pull the pose onto each other (the gate sees the offset contradict the pose, test `test_false_closure_two_similar_corners_is_rejected`), and a wall with no extent overlap cannot match at all. Landmarks of one side with equal offset (3 sigma + 2 cm) and touching extents are merged by an equality update (`merged`), so a closure leaves no duplicate walls.
6. *Between sweeps*, a forward echo whose axis is within 9 deg of a wall normal is the perpendicular distance and updates the pose against the associated landmark (a 1-D update, `fwd_updates`).
7. *Colour marks* (optional, `--loop-closure` in the table: "colour marks"): painted lines of unique colour bound the across-line coordinate of a spot (1-D update, only when the colour is unambiguous). They add little here because the walls already close the loop; they are the fallback in featureless corridors.

**Active sensing.** The existing `SweepPlanner` is used unchanged (a sweep per metre, earlier when the filter's position/heading spread exceeds 6 cm / 3 deg; the spread now comes from the EKF covariance). A sweep takes 7 s at 55 deg/s (0.58 samples per degree; plateau extraction needs about 6 plateau samples = 10 deg, so the rate is sufficient; do not go faster than 60 deg/s). Wiggle scans (+-30 deg while driving) were not needed: a full sweep per metre already gave 2-3 cm RMS; they stay an option to save time.

**6D pose input.** `add_sample(t, odo, range, att=(roll, pitch, z, jolt))` / `add_odometry6(t, x, y, z, quat, range, jolt)` take the fused 6D pose (MAVLink ODOMETRY: x, y, z, quaternion, ZYX with yaw CCW; pitch > 0 nose up). (1) A pitched beam's slant range is projected: horizontal range `r cos(pitch)`, sensor offset `f cos(pitch)`; (2) a *floor echo* is rejected when the beam axis (pitch - 0.5 deg of pitch uncertainty) hits the floor plane (sonar height 6.1 cm above the floor, from `mbot2_spec`) before the measured range; (3) samples at |roll| or |pitch| > 3 deg, with the jolt flag, or with |z - z0| > 5 cm (z is only a consistency check, the 2D map assumes a flat floor) are dropped for the wall map (the pose still predicts). Note: this treats the beam as flat in elevation. A real 15 deg cone from 6 cm height would see the floor at 0.23 m even when level; the sim (and the existing sonar model) does not, so the vertical half-angle used for the floor test is the pitch uncertainty only. Whether the real transducer returns floor echoes when level must be measured on the robot. The sim (`scripts/slam_sim.py: tilted`) adds a pitch/roll wobble, 6 deg bumps with the jolt flag and 15 deg nose-down phases that produce floor echoes at 0.23 m.

**What was dropped from the recommendation, and why.** A pose graph is not needed: the EKF over lines is exact enough for 5-60 landmarks and the closure is just a re-association; a global pose-graph optimisation stays an optional host-side step (dense map, many rooms). Non-Manhattan walls (skewed by more than a gate) are skipped (`skipped`), not mapped; a non-orthogonal room needs a per-wall angle state (the update is the same with `H` extended by 1 column).

### Results (simulator)

`python3 scripts/slam_sim.py --scenario S --steer truth|own --table` (seeds 0-3, without and with colour marks = the 8 runs per steering mode). Odometry error injected: 3 % wheel scale and 0.0015 rad/s gyro bias (scenario `arena`), 5 % and 0.004 rad/s (`laps`, `sparse`, `tilt` has the arena drift). Columns: pose RMS / max vs ground truth over every sonar sample, final heading error; **wall precision** = share of the mapped wall *length* within 5 cm of a true surface; **wall recall** = share of the true surface (cells the sonar ever echoed from) within 5 cm (+ half a cell) of a mapped wall; closures detected / walls rejected / duplicates merged; pose error at the closure events before -> after (mean); waypoints reached, collisions. Result = pose RMS <= 0.10 m, max <= 0.20 m, heading <= 3 deg, precision >= 0.9, recall >= 0.7, no duplicate wall, no collision. The drive is steered by the truth or by the filter's own pose (stop and back off below 0.25 m). Seeds change the sonar noise stream.

Scenarios: `arena` the default arena, 9 waypoints; `laps` three laps of it with the strong drift (odometry 1.4 m RMS, 84 deg heading at the end); `sparse` three laps with a sweep only every 2 m and no uncertainty trigger (stress for closure: odometry off 1 m before a wall is seen again); `lroom` the **harder L-shaped room**: a 2.5 x 2.5 m block fills the upper right corner and four furniture boxes (`L_ROOM_BOXES`), 11 waypoints round the L; `tilt` the arena with the 6D disturbances above.

#### arena, steered by truth
| seed | colour marks | odometry RMS / max [m] / heading [deg] | SLAM RMS / max [m] / heading [deg] | wall precision | wall recall | closures / rejected / merged | closure error before -> after [m] | waypoints, collisions | result |
|---|---|---|---|---|---|---|---|---|---|
| 0 | no | 0.24 / 0.39 / 10 | 0.034 / 0.063 / 1.23 | 0.94 | 0.93 | 0 / 0 / 0 | 0.000 -> 0.000 | 9/9, 0 | pass |
| 1 | no | 0.24 / 0.39 / 11 | 0.018 / 0.052 / 0.11 | 0.96 | 0.93 | 0 / 0 / 0 | 0.000 -> 0.000 | 9/9, 0 | pass |
| 2 | no | 0.24 / 0.39 / 10 | 0.028 / 0.063 / 1.60 | 0.93 | 0.93 | 0 / 0 / 0 | 0.000 -> 0.000 | 9/9, 0 | pass |
| 3 | no | 0.25 / 0.40 / 11 | 0.033 / 0.127 / 0.46 | 0.95 | 0.92 | 0 / 0 / 0 | 0.000 -> 0.000 | 9/9, 0 | pass |
| 0 | yes | 0.24 / 0.39 / 10 | 0.021 / 0.051 / 1.23 | 0.94 | 0.93 | 0 / 0 / 0 | 0.000 -> 0.000 | 9/9, 0 | pass |
| 1 | yes | 0.24 / 0.39 / 11 | 0.022 / 0.036 / 0.12 | 0.96 | 0.93 | 0 / 0 / 0 | 0.000 -> 0.000 | 9/9, 0 | pass |
| 2 | yes | 0.24 / 0.39 / 10 | 0.018 / 0.053 / 1.60 | 0.93 | 0.93 | 0 / 0 / 0 | 0.000 -> 0.000 | 9/9, 0 | pass |
| 3 | yes | 0.24 / 0.39 / 10 | 0.026 / 0.061 / 1.80 | 0.95 | 0.93 | 0 / 0 / 0 | 0.000 -> 0.000 | 9/9, 0 | pass |

#### arena, steered by own pose
| seed | colour marks | odometry RMS / max [m] / heading [deg] | SLAM RMS / max [m] / heading [deg] | wall precision | wall recall | closures / rejected / merged | closure error before -> after [m] | waypoints, collisions | result |
|---|---|---|---|---|---|---|---|---|---|
| 0 | no | 0.24 / 0.38 / 10 | 0.027 / 0.067 / 1.51 | 0.94 | 0.93 | 0 / 0 / 0 | 0.000 -> 0.000 | 9/9, 0 | pass |
| 1 | no | 0.24 / 0.39 / 11 | 0.015 / 0.036 / 0.06 | 0.94 | 0.93 | 0 / 0 / 0 | 0.000 -> 0.000 | 9/9, 0 | pass |
| 2 | no | 0.24 / 0.39 / 10 | 0.022 / 0.057 / 1.45 | 0.93 | 0.94 | 0 / 0 / 0 | 0.000 -> 0.000 | 9/9, 0 | pass |
| 3 | no | 0.24 / 0.38 / 10 | 0.029 / 0.074 / 1.43 | 0.95 | 0.91 | 1 / 0 / 0 | 0.023 -> 0.010 | 9/9, 0 | pass |
| 0 | yes | 0.24 / 0.39 / 10 | 0.019 / 0.070 / 2.29 | 0.93 | 0.94 | 0 / 0 / 0 | 0.000 -> 0.000 | 9/9, 0 | pass |
| 1 | yes | 0.24 / 0.39 / 11 | 0.015 / 0.032 / 0.02 | 0.94 | 0.93 | 0 / 0 / 0 | 0.000 -> 0.000 | 9/9, 0 | pass |
| 2 | yes | 0.24 / 0.38 / 10 | 0.013 / 0.049 / 1.37 | 0.94 | 0.94 | 0 / 1 / 0 | 0.000 -> 0.000 | 9/9, 0 | pass |
| 3 | yes | 0.24 / 0.38 / 10 | 0.021 / 0.054 / 1.42 | 0.95 | 0.91 | 0 / 0 / 0 | 0.000 -> 0.000 | 9/9, 0 | pass |

#### laps (3 laps, strong drift), truth
| seed | colour marks | odometry RMS / max [m] / heading [deg] | SLAM RMS / max [m] / heading [deg] | wall precision | wall recall | closures / rejected / merged | closure error before -> after [m] | waypoints, collisions | result |
|---|---|---|---|---|---|---|---|---|---|
| 0 | no | 1.42 / 2.93 / 82 | 0.026 / 0.065 / 1.34 | 0.91 | 0.93 | 3 / 0 / 0 | 0.023 -> 0.022 | 27/27, 0 | pass |
| 1 | no | 1.42 / 2.93 / 82 | 0.030 / 0.073 / 1.25 | 0.91 | 0.92 | 3 / 0 / 0 | 0.026 -> 0.022 | 27/27, 0 | pass |
| 2 | no | 1.42 / 2.93 / 82 | 0.024 / 0.059 / 1.40 | 0.91 | 0.93 | 2 / 0 / 0 | 0.019 -> 0.028 | 27/27, 0 | pass |
| 3 | no | 1.44 / 2.96 / 84 | 0.028 / 0.125 / 0.47 | 0.88 | 0.92 | 3 / 0 / 1 | 0.039 -> 0.015 | 27/27, 0 | FAIL |
| 0 | yes | 1.42 / 2.93 / 82 | 0.024 / 0.074 / 1.35 | 0.91 | 0.93 | 2 / 1 / 0 | 0.004 -> 0.021 | 27/27, 0 | pass |
| 1 | yes | 1.42 / 2.93 / 82 | 0.028 / 0.081 / 1.22 | 0.90 | 0.93 | 4 / 2 / 0 | 0.011 -> 0.018 | 27/27, 0 | pass |
| 2 | yes | 1.42 / 2.93 / 82 | 0.025 / 0.071 / 1.41 | 0.91 | 0.93 | 3 / 1 / 0 | 0.016 -> 0.017 | 27/27, 0 | pass |
| 3 | yes | 1.42 / 2.93 / 82 | 0.030 / 0.085 / 1.42 | 0.91 | 0.93 | 1 / 0 / 0 | 0.004 -> 0.024 | 27/27, 0 | pass |

#### laps, own pose
| seed | colour marks | odometry RMS / max [m] / heading [deg] | SLAM RMS / max [m] / heading [deg] | wall precision | wall recall | closures / rejected / merged | closure error before -> after [m] | waypoints, collisions | result |
|---|---|---|---|---|---|---|---|---|---|
| 0 | no | 1.42 / 2.92 / 82 | 0.026 / 0.062 / 1.44 | 0.92 | 0.91 | 3 / 1 / 0 | 0.026 -> 0.024 | 27/27, 0 | pass |
| 1 | no | 1.42 / 2.93 / 82 | 0.032 / 0.073 / 1.53 | 0.92 | 0.92 | 3 / 1 / 0 | 0.030 -> 0.027 | 27/27, 0 | pass |
| 2 | no | 1.42 / 2.91 / 82 | 0.023 / 0.052 / 0.01 | 0.93 | 0.91 | 0 / 2 / 0 | 0.000 -> 0.000 | 27/27, 0 | pass |
| 3 | no | 1.44 / 2.95 / 84 | 0.024 / 0.102 / 0.13 | 0.90 | 0.94 | 4 / 1 / 1 | 0.018 -> 0.018 | 27/27, 0 | FAIL |
| 0 | yes | 1.41 / 2.88 / 82 | 0.025 / 0.067 / 0.24 | 0.92 | 0.92 | 1 / 3 / 1 | 0.018 -> 0.013 | 27/27, 0 | pass |
| 1 | yes | 1.41 / 2.90 / 82 | 0.024 / 0.073 / 0.82 | 0.91 | 0.92 | 2 / 3 / 1 | 0.011 -> 0.015 | 27/27, 0 | pass |
| 2 | yes | 1.41 / 2.89 / 82 | 0.026 / 0.067 / 0.09 | 0.92 | 0.92 | 1 / 3 / 1 | 0.025 -> 0.011 | 27/27, 0 | pass |
| 3 | yes | 1.41 / 2.88 / 82 | 0.029 / 0.080 / 0.23 | 0.93 | 0.93 | 1 / 2 / 1 | 0.027 -> 0.028 | 27/27, 0 | pass |

#### L-shaped room with furniture, truth
| seed | colour marks | odometry RMS / max [m] / heading [deg] | SLAM RMS / max [m] / heading [deg] | wall precision | wall recall | closures / rejected / merged | closure error before -> after [m] | waypoints, collisions | result |
|---|---|---|---|---|---|---|---|---|---|
| 0 | no | 0.47 / 0.85 / 15 | 0.027 / 0.074 / 0.26 | 0.94 | 0.89 | 1 / 2 / 0 | 0.074 -> 0.019 | 11/11, 0 | pass |
| 1 | no | 0.47 / 0.85 / 15 | 0.030 / 0.070 / 0.26 | 0.95 | 0.90 | 1 / 1 / 0 | 0.066 -> 0.017 | 11/11, 0 | pass |
| 2 | no | 0.47 / 0.85 / 15 | 0.031 / 0.074 / 0.35 | 0.95 | 0.90 | 1 / 2 / 0 | 0.074 -> 0.021 | 11/11, 0 | pass |
| 3 | no | 0.47 / 0.85 / 15 | 0.020 / 0.034 / 0.12 | 0.97 | 0.90 | 0 / 1 / 0 | 0.000 -> 0.000 | 11/11, 0 | pass |
| 0 | yes | 0.47 / 0.85 / 15 | 0.023 / 0.073 / 0.31 | 0.96 | 0.90 | 0 / 2 / 0 | 0.000 -> 0.000 | 11/11, 0 | pass |
| 1 | yes | 0.47 / 0.85 / 15 | 0.030 / 0.075 / 0.26 | 0.95 | 0.90 | 1 / 1 / 0 | 0.035 -> 0.023 | 11/11, 0 | pass |
| 2 | yes | 0.47 / 0.85 / 15 | 0.027 / 0.073 / 0.33 | 0.95 | 0.90 | 0 / 2 / 0 | 0.000 -> 0.000 | 11/11, 0 | pass |
| 3 | yes | 0.47 / 0.85 / 15 | 0.021 / 0.038 / 0.13 | 0.97 | 0.90 | 0 / 1 / 0 | 0.000 -> 0.000 | 11/11, 0 | pass |

#### L-shaped room, own pose
| seed | colour marks | odometry RMS / max [m] / heading [deg] | SLAM RMS / max [m] / heading [deg] | wall precision | wall recall | closures / rejected / merged | closure error before -> after [m] | waypoints, collisions | result |
|---|---|---|---|---|---|---|---|---|---|
| 0 | no | 0.47 / 0.86 / 15 | 0.031 / 0.084 / 0.02 | 0.93 | 0.89 | 1 / 3 / 0 | 0.070 -> 0.069 | 11/11, 0 | pass |
| 1 | no | 0.47 / 0.86 / 15 | 0.033 / 0.086 / 0.05 | 0.93 | 0.88 | 0 / 3 / 0 | 0.000 -> 0.000 | 11/11, 0 | pass |
| 2 | no | 0.47 / 0.87 / 15 | 0.018 / 0.033 / 0.19 | 0.93 | 0.89 | 0 / 2 / 0 | 0.000 -> 0.000 | 11/11, 0 | pass |
| 3 | no | 0.47 / 0.86 / 15 | 0.022 / 0.058 / 0.03 | 0.96 | 0.91 | 1 / 1 / 0 | 0.056 -> 0.016 | 11/11, 0 | pass |
| 0 | yes | 0.47 / 0.86 / 15 | 0.018 / 0.037 / 0.23 | 0.97 | 0.91 | 0 / 1 / 0 | 0.000 -> 0.000 | 11/11, 0 | pass |
| 1 | yes | 0.47 / 0.86 / 15 | 0.025 / 0.075 / 0.12 | 0.95 | 0.90 | 2 / 2 / 0 | 0.056 -> 0.049 | 11/11, 0 | pass |
| 2 | yes | 0.47 / 0.86 / 15 | 0.030 / 0.088 / 0.12 | 0.95 | 0.92 | 1 / 2 / 0 | 0.045 -> 0.030 | 11/11, 0 | pass |
| 3 | yes | 0.47 / 0.86 / 15 | 0.023 / 0.070 / 0.22 | 0.95 | 0.91 | 2 / 2 / 0 | 0.051 -> 0.046 | 11/11, 0 | pass |

#### sparse sweeps every 2 m (closure stress), truth
| seed | colour marks | odometry RMS / max [m] / heading [deg] | SLAM RMS / max [m] / heading [deg] | wall precision | wall recall | closures / rejected / merged | closure error before -> after [m] | waypoints, collisions | result |
|---|---|---|---|---|---|---|---|---|---|
| 0 | no | 0.99 / 2.05 / 56 | 0.031 / 0.153 / 0.54 | 0.94 | 0.93 | 1 / 0 / 0 | 0.038 -> 0.001 | 27/27, 0 | pass |
| 1 | no | 0.99 / 2.05 / 56 | 0.028 / 0.157 / 0.61 | 0.94 | 0.93 | 0 / 0 / 0 | 0.000 -> 0.000 | 27/27, 0 | pass |
| 2 | no | 0.99 / 2.05 / 56 | 0.025 / 0.129 / 0.90 | 0.95 | 0.93 | 0 / 0 / 0 | 0.000 -> 0.000 | 27/27, 0 | pass |
| 3 | no | 0.99 / 2.05 / 56 | 0.028 / 0.134 / 0.22 | 0.94 | 0.93 | 0 / 0 / 0 | 0.000 -> 0.000 | 27/27, 0 | pass |
| 0 | yes | 0.99 / 2.05 / 56 | 0.026 / 0.096 / 0.51 | 0.95 | 0.93 | 1 / 0 / 0 | 0.016 -> 0.013 | 27/27, 0 | pass |
| 1 | yes | 0.99 / 2.05 / 56 | 0.025 / 0.094 / 0.68 | 0.94 | 0.93 | 0 / 0 / 0 | 0.000 -> 0.000 | 27/27, 0 | pass |
| 2 | yes | 0.99 / 2.05 / 56 | 0.023 / 0.069 / 0.89 | 0.95 | 0.93 | 2 / 0 / 0 | 0.019 -> 0.009 | 27/27, 0 | pass |
| 3 | yes | 0.99 / 2.05 / 56 | 0.028 / 0.075 / 0.20 | 0.94 | 0.93 | 0 / 0 / 0 | 0.000 -> 0.000 | 27/27, 0 | pass |

#### sparse sweeps, own pose
| seed | colour marks | odometry RMS / max [m] / heading [deg] | SLAM RMS / max [m] / heading [deg] | wall precision | wall recall | closures / rejected / merged | closure error before -> after [m] | waypoints, collisions | result |
|---|---|---|---|---|---|---|---|---|---|
| 0 | no | 0.98 / 2.02 / 56 | 0.032 / 0.151 / 0.10 | 0.92 | 0.93 | 2 / 0 / 1 | 0.023 -> 0.008 | 27/27, 0 | pass |
| 1 | no | 0.99 / 2.04 / 56 | 0.029 / 0.138 / 0.45 | 0.90 | 0.94 | 2 / 0 / 1 | 0.021 -> 0.005 | 27/27, 0 | pass |
| 2 | no | 0.99 / 2.03 / 56 | 0.028 / 0.130 / 0.31 | 0.95 | 0.93 | 0 / 0 / 1 | 0.000 -> 0.000 | 27/27, 0 | pass |
| 3 | no | 0.98 / 2.04 / 56 | 0.030 / 0.135 / 0.20 | 0.94 | 0.92 | 1 / 0 / 1 | 0.011 -> 0.011 | 27/27, 0 | pass |
| 0 | yes | 0.98 / 2.03 / 56 | 0.028 / 0.108 / 0.28 | 0.94 | 0.92 | 1 / 0 / 1 | 0.018 -> 0.007 | 27/27, 0 | pass |
| 1 | yes | 0.99 / 2.02 / 56 | 0.029 / 0.104 / 0.03 | 0.93 | 0.93 | 1 / 1 / 1 | 0.023 -> 0.011 | 27/27, 0 | pass |
| 2 | yes | 0.98 / 2.02 / 56 | 0.022 / 0.067 / 0.31 | 0.92 | 0.93 | 1 / 0 / 1 | 0.019 -> 0.013 | 27/27, 0 | pass |
| 3 | yes | 0.97 / 2.02 / 55 | 0.028 / 0.077 / 0.20 | 0.95 | 0.92 | 0 / 0 / 1 | 0.000 -> 0.000 | 27/27, 0 | pass |

#### 6D disturbances (pitch wobble, bumps, floor echoes), truth
| seed | colour marks | odometry RMS / max [m] / heading [deg] | SLAM RMS / max [m] / heading [deg] | wall precision | wall recall | closures / rejected / merged | closure error before -> after [m] | waypoints, collisions | result |
|---|---|---|---|---|---|---|---|---|---|
| 0 | no | 0.26 / 0.42 / 12 | 0.021 / 0.053 / 0.07 | 0.95 | 0.77 | 0 / 0 / 0 | 0.000 -> 0.000 | 9/9, 0 | pass |
| 1 | no | 0.29 / 0.50 / 13 | 0.037 / 0.073 / 0.32 | 0.94 | 0.74 | 0 / 0 / 1 | 0.000 -> 0.000 | 9/9, 0 | pass |
| 2 | no | 0.29 / 0.48 / 13 | 0.016 / 0.036 / 0.81 | 0.95 | 0.79 | 0 / 0 / 0 | 0.000 -> 0.000 | 9/9, 0 | pass |
| 3 | no | 0.27 / 0.44 / 12 | 0.017 / 0.038 / 1.30 | 0.94 | 0.71 | 0 / 0 / 0 | 0.000 -> 0.000 | 9/9, 0 | pass |
| 0 | yes | 0.26 / 0.41 / 12 | 0.030 / 0.052 / 1.37 | 0.93 | 0.73 | 0 / 0 / 1 | 0.000 -> 0.000 | 9/9, 0 | pass |
| 1 | yes | 0.29 / 0.50 / 13 | 0.037 / 0.073 / 0.32 | 0.94 | 0.74 | 0 / 0 / 1 | 0.000 -> 0.000 | 9/9, 0 | pass |
| 2 | yes | 0.29 / 0.48 / 13 | 0.016 / 0.036 / 0.81 | 0.95 | 0.79 | 0 / 0 / 0 | 0.000 -> 0.000 | 9/9, 0 | pass |
| 3 | yes | 0.27 / 0.44 / 12 | 0.017 / 0.038 / 1.30 | 0.94 | 0.71 | 0 / 0 / 0 | 0.000 -> 0.000 | 9/9, 0 | pass |

#### 6D disturbances, own pose
| seed | colour marks | odometry RMS / max [m] / heading [deg] | SLAM RMS / max [m] / heading [deg] | wall precision | wall recall | closures / rejected / merged | closure error before -> after [m] | waypoints, collisions | result |
|---|---|---|---|---|---|---|---|---|---|
| 0 | no | 0.28 / 0.45 / 13 | 0.022 / 0.049 / 0.49 | 0.94 | 0.76 | 1 / 0 / 1 | 0.011 -> 0.018 | 9/9, 0 | pass |
| 1 | no | 0.28 / 0.46 / 13 | 0.020 / 0.037 / 1.06 | 0.93 | 0.79 | 0 / 0 / 0 | 0.000 -> 0.000 | 9/9, 0 | pass |
| 2 | no | 0.28 / 0.46 / 13 | 0.017 / 0.042 / 1.07 | 0.96 | 0.79 | 0 / 0 / 0 | 0.000 -> 0.000 | 9/9, 0 | pass |
| 3 | no | 0.28 / 0.46 / 13 | 0.015 / 0.036 / 0.84 | 0.94 | 0.74 | 0 / 0 / 0 | 0.000 -> 0.000 | 9/9, 0 | pass |
| 0 | yes | 0.28 / 0.45 / 14 | 0.023 / 0.049 / 1.29 | 0.94 | 0.87 | 1 / 0 / 1 | 0.007 -> 0.019 | 9/9, 0 | pass |
| 1 | yes | 0.28 / 0.46 / 13 | 0.019 / 0.036 / 0.29 | 0.92 | 0.76 | 1 / 0 / 0 | 0.032 -> 0.009 | 9/9, 0 | pass |
| 2 | yes | 0.27 / 0.44 / 12 | 0.014 / 0.036 / 0.44 | 0.96 | 0.69 | 0 / 0 / 0 | 0.000 -> 0.000 | 9/9, 0 | FAIL |
| 3 | yes | 0.28 / 0.45 / 13 | 0.015 / 0.036 / 0.20 | 0.95 | 0.72 | 1 / 0 / 0 | 0.019 -> 0.042 | 9/9, 0 | pass |

Reading. All pose targets are met in all 80 runs (10 tables x 8): RMS 1.3-3.7 cm, max 3-16 cm (target <= 10 / 20 cm), final heading <= 2.3 deg (target 3), no collision with own-pose steering, against odometry RMS 0.24 m (arena), 1.4 m (laps), 0.47 m (L-room) and v2's 0.07-0.26 m. Of the 80 runs 3 are marked `FAIL`, all map-quality edges, not pose: wall precision 0.88 / 0.90 (rounded; just under 0.9) in two runs (laps seed 3 without marks, truth and own steering: short stubs 1-2 cm too far from the surface) and one `tilt` run (seed 2 with marks, own steering): recall 0.69 against 0.7 (the samples gated by tilt and floor echoes are missing; recall in `tilt` is 0.69-0.87 against 0.88-0.95 without disturbances). Recall of 0.88-0.95 elsewhere means the mapped walls cover almost everything the sonar echoed from. Loop closure: 0-7 events per run in `laps` (21 / 15 over 8 runs), 4-8 in `sparse` and 4-7 in the L-room; the pose error at the event is 1-6 cm before and 0.4-4 cm after (6-13 cm -> 2-4 cm in the L-room), because the heading is corrected by every wall, so a loop is nearly closed before it is recognised; the odometry alone is 1-3 m off by then (`laps`, 82 deg heading), final pose error is the RMS column. Walls that contradict the pose are rejected (3-10 per run in `laps`) and merges (0-1) leave no duplicate wall (`duplicates` is 0 in every run). Colour marks make no systematic difference (the walls already close the loop). Limits found while tuning: after a blind drive with the heading uncertain by more than about 35 deg the 90 deg ambiguity is lost (sweeps every 2.5 m with 5 % / 0.004 rad/s drift broke seeds 0 and 1 in an earlier iteration; every 2 m is the stress case reported); a box corner or the end of a surface next to the robot biases the fitted bearing by 3-5 deg and must not be used as a heading measurement (`edge` flag, this alone took the L-room from 5 failing runs of 8 to none).

### Per-update cost and the ESP32

Python/numpy on the host (x86): `ekf_update` 16-18 us (N = 17-69, dominated by numpy overhead), `ekf_predict` 6 us, one `fit_wall` of 63 samples 0.12 ms, a whole sweep (`_process_sweep`, extraction of 4-9 walls plus updates) 2.8 ms mean / 4.6 ms max. The C kernels (`slam_core.c`, gcc -O2 on x86): update N = 17 0.41 us, N = 69 2.8 us, predict 0.04-0.1 us.

ESP32 estimate (assumption: 10-50 MFLOP/s for scalar float32 on the 240 MHz Xtensa LX6 with FPU, `sinf`/`cosf`/`atan2f` about 100 FLOP-equivalents each since they are software):
- `slam_predict` at 100 Hz: about 25 N FLOP = 0.4 kFLOP (N = 17) to 1.7 kFLOP (N = 69) = 10-170 us per call, 0.1-1.7 % of one core.
- `slam_update` (m = 2, k = 4): N x m x k + N^2/2 x m MAC = 0.6 k (N = 17) to 5.4 k MAC (N = 69) = about 1.2-11 kFLOP = 25 us - 1.1 ms. A sweep applies 4-9 of them plus gating (about 5-10 ms worst case at 64 lines).
- `fit_wall`: per iteration about 50 FLOP + 3 trig per sample = 350 FLOP-equivalents x 200 samples = 70 kFLOP; 4 iterations x about 10 starts = 2.8 MFLOP-equivalents per sweep = 55-280 ms once per sweep (7-10 s apart, so under 4 % duty; it can run in a low-priority task and the update waits for it).
- Memory: P is 69 x 69 x 4 = 19 kB, x 276 B, sweep buffer 220 samples x 24 B = 5 kB, landmark meta 64 x 24 B = 1.5 kB: about 26 kB RAM, no allocation in the update.
The split: on the device run odometry, sweep scheduling, 6D gating, RCD/line extraction (fit_wall), the EKF and calibration; optional on the host: dense occupancy rendering (`LineSlam.to_sparse_map()` draws the wall lines into the `SparseMap` block format) and global pose-graph optimisation over many sessions.

### C core

`firmware/core/slam/slam_core.c` implements `slam_predict`, `slam_update` (m = 1 or 2 measurements over k <= 4 state entries) and `slam_fit_wall` in float32 on fixed arrays (no malloc, only `math.h`). `tests/test_slam_core_c.py` compiles it with gcc (`-Wall -Werror`) and checks it against the Python reference on identical input (state within 1e-4, covariance 1e-4, fitted wall 2e-4 rad / 2 mm). `firmware/core/slam/slam_pipeline.c` (API in `slam.h`) ports the rest of `LineSlam` (sweep assembly, `extract_walls`, association, merge, 6D gates, forward update, sweep scheduler) as a time-sliced state machine driven by `slam_step()`. The current integration runs the pipeline through the host harness.

### C pipeline qualification

Scope: the C port of the whole `LineSlam` pipeline against `openmbot/slam_lines.py` on identical inputs (same float32 poses / quaternions / ranges, same microsecond stamps). Replay results were produced on x86-64 with GCC 16.2. The ESP32 toolchain was used for the object-size check below.

Commands (from the repository root):
- `python3 -m pytest -q tests/test_slam_core_c.py tests/test_slam_pipeline_c.py tests/test_slam_lines.py` (about 15 s).
- `python3 scripts/slam_c_qualify.py --seeds 5 --replay laps:0 laps:3 lroom tilt sparse:0` prints the held-out comparison table (about 20 s).
- Build: `slam_core.c` + `slam_pipeline.c` are compiled with `-std=c11 -O2 -Wall -Wextra -Werror -Wshadow -Wconversion -Wdouble-promotion -Wfloat-equal -Wvla` plus `-Wstack-usage=2048` with GCC. The objects link to `tests/slam_pipeline_harness.c`, which replays a text stream (`B`/`E` sweep markers, `O` odometry, `S` sonar) through the public API and drains `slam_step()` after every line. The sanitizer build adds `-g -fsanitize=address,undefined,float-cast-overflow -fno-sanitize-recover=all`; where the ASan/UBSan runtime is not in the default linker path (this host: `libasan.so.8.0.0` missing from `/usr/lib64`) point `SLAM_SAN_LIBDIR` at a directory with `libasan.so` / `libubsan.so` symlinks, otherwise those tests skip.

What the qualification changed in C (the WIP otherwise compiled and agreed with Python from the first run):
- two `-Wfloat-equal` errors (plateau test `e == 0`, tie in the frame-offset sort) rewritten without `==`;
- every float-to-int cast is clamped in float first (Hough bin count and bin index: both sides, NaN-safe; `kof`, the quarter-turn index); an odometry pose with NaN / inf / |value| >= 1e5 (corrupt frame) is dropped and counted in `gated` (found by the sanitizer fuzz: NaN reached `(int)rintf(NaN)`);
- a `BEGIN` marker dropped from a full ring no longer leaves `begin_pending` set (that blocked the planner for good).

Single wall, analytic ranges (15 deg beam, 1/cos shoulders, no echo beyond 38 deg past the cone edge, noise 3 mm + 0.5 %, wall at 1.0 m, 229 samples over 366 deg = the real 32 Hz at 55 deg/s, 20 seeds each; "heading" = the building-frame heading that the fitted wall bearing sets, truth `366 deg - wall offset mod 90`):

| wall bearing / start heading (deg) | walls C / Py | offset error vs truth, max mm | heading error vs truth, max deg | C - Python offset, max mm | C - Python heading, max deg |
|---|---|---|---|---|---|
| 25 / 0 | 1 / 1 | 1.93 | 0.27 | 0.0012 | 0.0004 |
| -40 / 0 | 1 / 1 | 2.06 | 0.30 | 0.0004 | 0.0005 |
| 0 / 0 (plateau cut at the sweep start and end) | 1 / 1 | 1.93 | 0.31 | 0.0009 | 0.0005 |
| 180 / 180 (the same, quaternion yaw wraps inside the plateau) | 1 / 1 | 1.93 | 0.31 | 0.0005 | 0.0004 |
| 90 / 90 | 1 / 1 | 1.93 | 0.31 | 0.0015 | 0.0006 |
| 3 / -3 | 1 / 1 | 1.92 | 0.29 | 0.0009 | 0.0005 |
| 186 / 0 (plateau straddles the +-180 deg wrap of the fitted bearing) | 1 / 1 | 2.11 | 0.30 | 0.0001 | 0.0007 |
| -174 / 0 | 1 / 1 | 2.11 | 0.30 | 0.0001 | 0.0007 |

The 2 mm / 0.5 deg bounds hold in the committed tests (seeds 0-2); over 20 seeds the offset reaches 2.1 mm in two rows, which is the sensor noise (8 mm per sample at 1 m, about 65 echo samples) and identical in Python, not a port error. A wall is only extracted when at least 60 samples carry an echo (`_process_sweep`); one wall alone gives about 66 at the nominal rate, so the single-wall case sits just above that minimum in both implementations.

Held-out rooms (not used when v3 was tuned): a rectangular room 5.5 x 6 m with one box, and an L-shaped room (5.5 x 5 m, a 2 x 1.6 m block in one corner and a box), driven through 5 stops with a sweep at each (3 % wheel-scale error, 0.002 rad/s gyro bias, sonar noise seed 0-4). Truth = true wall faces in the start frame; "matched" = C line paired with the Python line of the same side within 25 cm. Numbers are the worst of the 5 seeds per room, C against Python (`max d` in mm):

| case | walls C / Py | matched | max d offset | max d extent | EKF pose d | yaw d | truth offset error C / Py (max mm) | lines with no truth face |
|---|---|---|---|---|---|---|---|---|
| rect + box, 5 seeds | 6 / 6 in all 5 | 6 of 6 | 0.0026 | 0.041 | 0.0013 | 0.0001 deg | 53.2 / 53.2 | 0 / 0 |
| L-shape, 5 seeds | 8 / 8 in all 5 | 8 of 8 | 0.0069 | 0.045 | 0.0057 | 0.0001 deg | 10.3 / 10.3 | 0 / 0 |

(The 43-53 mm truth error of the rectangular room is on a wall of the 0.6 x 0.4 m box, the box-edge / perpendicular-foot case of the method, not investigated further; Python gives the same value, so it is a limit of the method, not of the port.) All counters (sweeps, closures 1-2, rejected 0-1, skipped 0-2, forward updates 34-65, merged 0) are equal in all 10 runs; the final calibration differs by <= 8e-7 (wheel scale) and <= 6e-7 rad/s (gyro bias); the final EKF position is 0-4 mm from the truth for both.

Recorded sim drives (`scripts/slam_sim.py` scenarios recorded sample by sample from `LineSlam` and replayed into C and into a fresh `LineSlam`; the C scheduler is bypassed so the sweeps start and end where Python's did). These scenarios were used in tuning, so they show parity, not generalisation:

| scenario | samples / sweeps | walls C / Py | matched | max d offset mm | max d extent mm | pose d mm (end) / max over sweep ends | yaw d deg | closures / rejected / merged / fwd updates (C = Py) | truth pos error C / Py mm |
|---|---|---|---|---|---|---|---|---|---|
| laps seed 0 | 11920 / 34 | 12 / 12 | 12 | 0.0056 | 0.15 | 0.007 / 0.018 | 0.0007 | 3 / 0 / 0 / 1482 | 52.2 / 52.2 |
| laps seed 3 (a duplicate merge) | - / - | 11 / 11 | 11 | 0.0062 | 0.11 | 0.043 / - | 0.0022 | equal, merged 1 = 1 | 22.0 / 22.1 (map) |
| lroom (own-pose steering) | 5917 / 17 | 17 / 17 | 17 | 0.0045 | 0.055 | 0.004 / 0.009 | 0.0002 | 1 / 3 / 0 / 662 | 84.1 / 84.1 |
| sparse seed 0 (sweeps every 2 m) | - / - | 12 / 12 | 12 | 0.0050 | 0.068 | 0.025 / - | 0.0012 | 1 / 0 / 0, equal | 27.6 / 27.6 (map) |
| tilt (6D: wobble, bumps, floor echoes) | 4597 / 14 | 12 / 12 | 12 | 0.12 | 222 (one wall, see below) | 0.13 / 0.12 | 0.0014 | 0 / 0 / 0 / 183; gated 34 = 34, floor rejects 1466 = 1466 | 31.2 / 31.2 |

Parity gaps (everything else agrees to float32 rounding; no association, merge, rejection or calibration decision differed in any run):
1. `tilt`: one of 12 walls has a different extent (0.947 m against 0.725 m at the upper end) while its offset agrees to 0.12 mm. It is a borderline float32 / float64 decision in the contiguous-run test (5 deg gap) on one sweep; the pose and map offsets are unaffected (0.13 mm).
2. Bounded buffers that Python does not have: at most 320 echo samples per sweep (the rest are dropped and counted in `overflow`), 16 walls and 72 candidates / start values per sweep, 256 Hough bins (a 7.7 m depth spread), 64 landmarks. None was reached by any case above (a 600-sample sweep in the fuzz test does overflow, safely).
3. Hough peak ties (`np.argsort` is unspecified, the C picks the lowest bin) and the histogram edge convention (numpy `[lo, hi)` bins against `floor`) can differ for samples exactly on a bin edge; not seen.
4. C additionally ignores a corrupt odometry pose (see above); Python would propagate the NaN.
5. Merge parity rests on one duplicate (laps seed 3); the 1-3 other merges per hundred runs mentioned under Results were not replayed.
6. The sweep scheduler (`slam_sweep_request`) is checked only against `SweepPlanner` in one straight-drive case (first request within 2 planner ticks); the C version ticks per sonar sample (32 Hz) instead of every 0.1 s.

Host sizes and stack (GCC 16.2, x86-64, `-O2`):
- `sizeof`: `slam_stats_t` 56 B, `slam_wall_t` 24 B, `slam_turn_t` 12 B, `slam_fit_t` 128 B.
- Static RAM 53.7 kB (`size`: bss 52,548 B in `slam_pipeline.o` + 1,128 B in `slam_core.o`; no data section, no heap). The state `G` is 26,244 B (P 19,044 B, x 276 B, landmark meta, a 128-entry sonar ring), the rest is sweep scratch: 6 raw sample arrays 7.7 kB (assembled in place), 4 compacted-run arrays 5.1 kB, candidate list 4.3 kB, start list 0.9 kB, 7 more 320-entry work arrays and masks about 5 kB. Text 20.7 kB + 6.3 kB (x86 -O2).
- Stack per public call (`-fstack-usage -fcallgraph-info=su`, deepest path through callees): `slam_step` 528 B own frame, 704 B worst chain (`slam_step` -> `slam_fit_run` / `slam_update` / `slam_predict` 112 / 56 / 176 B); `slam_get_walls` 64 B; every other call <= 16 B; `slam_fit_wall` (core test entry) 160 B. `-Wstack-usage=2048` passes everywhere, so no call comes near 2 KB. There is no recursion and no VLA.
- Work per `slam_step`: at most `STEP_BUDGET` = 256 sample visits (about 3 trig calls each) or one EKF update, at most 4 queued sonar records when idle. A whole sweep needed up to 177 `slam_step` calls after the end marker in the replays (147 / 81 / 177 for laps seed 3 / tilt / lroom); the 128-record ring holds about 4 s of 32 Hz sonar, so the step rate must stay above about 45 calls/s while a sweep is processed (else `dropped` counts), or the ring must grow.

The ESP-IDF 5.5.6 toolchain also builds both files as standalone Xtensa
objects with `-Os -Werror -fstack-usage -ffunction-sections -fdata-sections`.
Their combined static RAM is 53,624 B and their combined text is 13,738 B.
`slam_step` has a 384 B own stack frame on Xtensa. These measurements cover
the objects before firmware linking. The 53,624 B static allocation exceeds
the 32 KiB budget. Compacting overlapping sweep scratch arrays and reducing
or packing the landmark covariance are possible ways to close the gap.

Firmware integration still needs timing under normal task scheduling, a short
critical section for concurrent producers, and a replay of real sonar data. The full planner
is checked by a straight-drive spot test, while the recorded-drive comparison
uses identical sweep boundaries in C and Python. The three sanitizer tests
passed in the Jazzy container with its bundled GCC 13 runtime.


### Host workload profiles

Fast Anything 3.0.0 profiled the Python `laps` simulator run at seed 0
(session `mxp6lfpd-2a1d07a2c3`). It took 2.81 s and produced identical stdout
under profiling. The largest sampled self-time shares were `ekf_update`
(11.1%), simulator ray intersections (10.2%) and `ekf_predict` (5.6%).

The prebuilt C harness processed a frozen 1.06 MB trace from the same
scenario in about 10.8 ms per invocation on x86-64, including process
startup and text parsing (session `mxp6mg7l-941f92b8d5`). The batch timed
300 replays plus one output-digest run. Twelve independent replays
reproduced the digest `237f4699c0b8ba8a3d463c8845d52025`. The two workloads
cover different work. The Python run includes the simulated sensor
raycasts and generates the trajectory, while the C run reads the recorded
samples. The on-device timing below uses a separate frozen sweep fixture.


### ESP32 replay timing

An app-only build from benchmark commit `18f9856` ran once on the CyberPi
from a pending OTA slot. The build used the standard connected profile,
the verified MicroPython source tree and the bench-only PSRAM settings.
The replay used 810 frozen records, including three simulated sonar sweeps.
The CPU ran at 160 MHz on core 1. Cycle timing excluded logging and task
preemption inside each call. The median timer overhead was two cycles.

| Measured work | Calls | Median | p95 | Maximum |
| --- | ---: | ---: | ---: | ---: |
| `slam_step`, all phases | 1,366 | 116 µs | 904 µs | 3.49 ms |
| Fit phase of `slam_step` | 478 | 590 µs | 1.13 ms | 1.70 ms |

The start-candidate search produced the slowest step. Measured calls totalled
413.4 ms, including input ingestion. The sweep windows contributed 306.3,
45.7 and 46.0 ms. No timing samples or sonar records were dropped. The wall
digest was `7e71abfc`. Three walls, three sweeps and 61 forward updates
matched the host reference, and the final pose differed by less than 0.1 mm
and 0.0001 rad. The largest free internal heap block remained 76 KiB, and
the bench task had 3,480 bytes of its 6,144-byte stack free at its low-water
mark.

The benchmark covers frozen-input execution with PSRAM-backed state.
Live scheduling and real sonar remain separate qualification steps. After
the result was saved, the robot rebooted into its original confirmed OTA
slot and dashboard telemetry resumed with the chassis off.

### Host cost attribution

`firmware/core/slam/slam_attr.h` adds exclusive phase and operation counts on Linux x86-64. It is compiled in
only with `-DSLAM_ATTR` (every macro is empty otherwise: `slam_core.o`, `slam_pipeline.o` and the harness object are byte-identical to the
tree before the change, sha256 `e55d5031...`, `9d8f2c3f...`, `3de2603d...`, and `tests/test_slam_attr.py` checks that no instrumentation
token survives preprocessing). `scripts/slam_attr.py report` replays the frozen fixture (`tests/slam_attr_host.c`, 300 replays, pinned core)
and records, per sweep window and per kind of `slam_step`: exclusive rdtsc time of nested sections (lfence-ordered, mark overhead
subtracted), operation counters, and the number of libm calls (`sinf cosf atan2f asinf floorf ceilf rintf sqrtf hypotf`, which are software
routines on the ESP32). Host time does not transfer (the host runs a whole idle step in about 0.1-0.3 us, the device in 72 us, and the
marks cost as much as the smaller sections); the counts do. `scripts/slam_attr.py parity SRC_DIR` compares x and the whole P matrix of
a modified `slam_core.c` / `slam_pipeline.c` bit for bit on the fixture and on the `laps` and `lroom` replays.

**The `PH_IDLE` steps are record processing, not polling.** Of 813 idle steps 810 consume exactly one record (the drain stops after the
step, because the second poll inside the step finds the ring empty and `idle_step` returns 0): 3 steps poll an empty ring, 6 are sweep
markers, 279 are no-echo samples, 442 are sweep samples, 22 stop at the forward gates and 61 run a forward update. The sub-paths of a
record step, with the exclusive host time per step and the libm calls:

| Sub-path | per record | host ns (excl.) | libm calls |
| --- | --- | ---: | --- |
| ring pop, hit + the failing second poll | 1 + 1 | < 10 | - |
| quaternion to yaw / pitch / roll | 1 | 18 | 2 `atan2f`, 1 `asinf` |
| odometry to forward/yaw increment (`odo_predict`) | 1 | 20 | `sinf`, `cosf`, `floorf` |
| `slam_predict` (row/column update of 5 + N rows) | 1 | 34 | `sinf`, `cosf`, `floorf` |
| cross-block mirror inside it | 1 | 1-2 | - |
| planner | 1 | 0-11 | `hypotf`, `sqrtf` when no sweep is running |
| attitude gates and sweep store (`consume_sonar` self) | 1 | 6 | `cosf`, `sinf` (floor-echo test) |
| forward gating and scan (`forward`) | 83 of 810 | 16-24 | 2-3 `sinf`, 2 `cosf`, `floorf`, `rintf` |
| forward measurement update | 61 of 810 | 70 | `floorf`; 88 MAC, 36 P elements |

A sweep-sample step issues 9 sin/cos/atan2/asin calls and 2 `floorf`; the no-echo step 7 and 2; a forward update 14 and 4. The matrix
work is tiny at the bench size (N = 8): `slam_predict` touches 8 + 5 rows/columns and the mirror 5 x n = 15 elements (none before the first
landmark), the forward update 88 multiply-adds. On the device the idle median of 11.5 k cycles is about 9 trig calls at roughly 0.9 k
cycles plus ring and PSRAM traffic, so the idle cost is libm-bound (this unit cost is inferred from the fit phase below, not measured).

**Sweep 0 against sweeps 1 and 2.** Counts per sweep window of the fixture:

| Count | sweep 0 | sweep 1 | sweep 2 |
| --- | ---: | ---: | ---: |
| samples stored / start candidates (`start_add`) | 174 / 53 | 138 / 3 | 130 / 2 |
| bearing visits of the start search (`starts_visit`) | 12,528 | 552 | 520 |
| fits begun (`slam_fit_begin`) / failed | 121 / 13 | 9 / 0 | 6 / 0 |
| Gauss-Newton iterations / sample visits in them | 450 / 57,353 | 13 / 1,346 | 10 / 1,040 |
| sample visits of the final inlier masks | 10,144 | 794 | 520 |
| refits / candidates tested / accepted / selected walls | 74 / 40 / 25 / 3 | 6 / 3 / 3 / 2 | 4 / 2 / 2 / 2 |
| landmark initialisations / association tests | 3 / 0 | 0 / 2 | 0 / 2 |
| insertion-sort moves (`contiguous`, medians) | 48,105 | 8,205 | 4,867 |
| libm trig-class calls, extraction only | 41,144 | 3,013 | 2,438 |
| libm floor-class calls, extraction only | 87,088 | 3,923 | 3,053 |

Sweep 0 has no Manhattan frame, so the start search is a ring of 72 bearings (a median per bearing, 53 usable) and each start runs its
own fit (3.7 iterations per fit begun, refits included) from a poor start; many starts converge to the same wall and only 25 candidates
survive into 3 selected walls. Sweeps 1 and 2 know the frame: a four-side Hough vote gives 2-3 starts that begin at the wall and converge
in about one iteration (1.4 per fit). The extraction work therefore differs by 13x in fits, 14x in trig-class calls, 22x in floor-class
calls and 28x in sample visits. The measured 6.7x is smaller only because every sweep window also contains its ~240 records (about 2 k
trig-class calls, roughly 4 M cycles at the idle mean of 17 k cycles per step). Without that fixed part the device figures are about 45 M
against 3 M cycles, 14x, which matches the trig-class ratio (13.7x) and the number of fits (13.4x). The fit phase is 478 steps x 94.6 k =
45 M cycles of the 66 M total and one fit step issues 93 sin/cos and 166 `floorf` calls, consistent with 0.9 k cycles per trig call and
60 per `floorf`. Cold caches are not needed to explain the difference.

Two device numbers are not explained by counts alone. The `starts` p95/max of 559 k cycles is one 12-bearing step (2,088 bearing visits
with a `floorf` each, plus the medians; about 270 cycles per visit), so it is work. The idle p95 of 44 k and maximum of 176 k cycles are
not: the heaviest idle step has 14 trig calls (about 13 k cycles), so those outliers point to cache or PSRAM effects that the host cannot
show.

**Candidates checked, none applied.** (1) Mirroring only rows 0-2 of the cross block in `slam_predict`: the mirror has one caller,
`slam_predict`, which `odo_predict` and `tests/test_slam_core_c.py` call (that test with a symmetric P). Predict changes rows 0-2 of the
cross block only, but the pose block is not symmetric after a predict (`laps` and `lroom` end with an asymmetric P), so rows 3-4 would
rely on the writers keeping the cross block symmetric (`slam_update`, landmark initialisation, `remove_line` and the mirror itself write
both triangles; this was argued, not asserted at run time). It saves 6 of 15 element copies per record for 1-2 ns host time (0.1 %) and is not worth the
coupling. (2) No quaternion pitch/roll for no-echo and jolt records (34 % of the fixture) and no `sinf(-low)` when `range * -low` is
already below the floor-echo threshold (`sinf(x) <= x`): both are exact reorderings (bit-identical x and full P after the fixture, `laps`
and `lroom`) and remove about 1.3 of 9 libm calls per record, but the host replay of the idle path shows no gain (98.5-99.9 ns per record
before, 100-102 ns after; libm is fast on the host) and the device cannot be measured in this pass, so they are not applied. The largest lever by the
counts is not in the record path but in the fit phase (sample visits x `cosf`/`floorf`), where any change is new maths or a changed
candidate set and needs its own parity trade-off.

The final covariance was exactly symmetric on the frozen fixture. On the
`laps` and `lroom` traces, the largest element differences between the
triangles were 8.7 × 10⁻¹¹ and 5.8 × 10⁻¹¹ respectively, with relative
matrix asymmetry below 10⁻⁷. The symmetric part was positive definite at
the end of all three runs. These are endpoint observations at float32
rounding scale.

### Offline integration checklist
1. Run the C pipeline (`slam_pipeline.c`, ported and qualified above) in the estimator task fed by the existing fused odometry (100 Hz) and the sonar (32 Hz); call `slam_step()` from a low-priority task. Time-stamp each sonar sample with the odometry pose and 6D attitude of the same instant (needs the sonar pose history, as `PoseTrack` does).
2. Schedule sweeps with `SweepPlanner` semantics: a 7 s 55 deg/s turn in place per metre or when `spread()` exceeds 6 cm / 3 deg; the turn must be the only motion (the sweep buffer assumes in-place rotation within a few mm).
3. Read the floor test and tilt gates against the real transducer (height, vertical beam, floor echoes when level) and the real attitude filter noise; the sim only models what is in `tilted`.
4. Feed `calibration()` (wheel scale, gyro bias) back into the robot's wheel calibration once it has converged (a few sweeps); publish `segments()` (building-frame wall lines) over the link for the 3D view as walls, and `to_sparse_map()` for the existing map transport.
5. Validate on the real robot in a rectangular room first: real walls are rougher than the sim's (sonar at 6 cm height sees skirting boards, furniture legs) and the 5 cm surface tolerance and the 3 sigma / 12 mm gates were set with sim noise (3 mm + 0.5 %).

### Limits
- Manhattan: non-orthogonal walls are skipped, curved or cluttered walls give no plateau (the beam returns the nearest surface in 30 deg).
- A blind drive that leaves the heading uncertain by more than about 35 deg loses the 90 deg ambiguity; the planner's uncertainty trigger keeps sweeps frequent enough.
- Long featureless corridors: only the two side walls are seen; the position along the corridor is unobservable (colour marks or a corner help).
- Floor echo and tilt handling are modelled in the simulator only.

The wall-line method is a simulator and portable-kernel experiment. The live dashboard preview uses the grid particle filter described above.


## Firmware test release

Build the opt-in profile with `OPENMBOT_SLAM=1 scripts/build_firmware.sh --work ~/.cache/openmbot-slam-test`. A standard build excludes the SLAM task and telemetry. The test image starts with SLAM disabled and requires a signed `OPENMBOT_SLAM_CONTROL` command to enable it. The dashboard sends these commands from its **Onboard SLAM preview** card. Start and end a manual sweep around one full turn. The device ends the sweep near 320 paired sonar samples if it reaches its buffer limit. It can suggest a sweep and never issues a drive command.

The estimator feeds raw timestamped sonar and the fused quaternion from its pose stream to a bounded, non-blocking ring. An independent lower-priority task processes that stream and publishes the latest correction at the processed odometry timestamp. `OPENMBOT_SLAM_STATE` (42260) reports pose, uncertainty and telemetry counters. `OPENMBOT_SLAM_WALL` (42261) sends a frozen wall set over multiple datagrams. The host replaces a wall set only after every packet of the same generation, cycle and snapshot timestamp arrives. MAVLink `TIMESYNC` detects clock restarts. Standard ODOMETRY remains the local motion estimate.

### Gazebo sensor replay

Gazebo Harmonic seed 42120 recorded a flat route with three sweeps, a forward displacement and a return. Adaptive 6D odometry consumed Gazebo wheel encoder and IMU samples. The native C SLAM pipeline also consumed the noisy 20 Hz sonar proxy. Gazebo truth was used for scoring. The replay matched four room boundaries and produced no input overflow. A second replay of the same capture added a 5% wheel distance error and 0.004 rad/s yaw gyro bias.

| Replay | Fused odometry final XY / yaw error | With C SLAM final XY / yaw error |
| --- | ---: | ---: |
| Recorded sensors | 2.0 cm / 1.28° | 1.0 cm / 0.45° |
| Injected wheel scale and gyro bias | 7.8 cm / 9.83° | 1.5 cm / 0.60° |

The C and Python pipelines found four matching walls in both replays. Their terminal positions agreed within 1 µm. This single route exercises simulated direct echoes, including missed returns. It leaves Gazebo multipath, real sonar, slip during sweeps and the installed firmware unqualified.

The next localization step is to apply a quality-gated, timestamp-matched map-to-odometry transform to the global map. The controller and local obstacle map should retain continuous fused odometry. Feeding SLAM corrections back into the onboard estimate needs separate validation of innovations, dropouts, false wall matches and relocalization against independent pose truth.

## Firmware test release

An opt-in, passive test image of the C SLAM pipeline. It is not part of the standard build, the SLAM code is never linked unless the build flag is set, and even then SLAM is off until a signed command enables it. SLAM never commands motion: the planner's sweep request is only the advisory `sweep_wanted` flag in the state message, and sweeps are delimited by an operator with signed `SWEEP_BEGIN` / `SWEEP_END` commands while the robot is turned in place by hand or by the normal teleop.

### Build

```
OPENMBOT_SLAM=1 scripts/build_firmware.sh --work ~/.cache/openmbot-build-slam --out out/openmbot-slam.bin
```

`OPENMBOT_SLAM=1` (default off) is passed into the container by `scripts/build_firmware.sh` only behind that option and adds `firmware/core/sdkconfig.slam` (`CONFIG_SPIRAM_ALLOW_BSS_SEG_EXTERNAL_MEMORY=y`) to the MicroPython tree, so the roughly 64 kB of SLAM state (`SLAM_BSS`, `EXT_RAM_BSS_ATTR`) lives in PSRAM. Use a separate `--work` directory: the tree stamp includes the fragment. `firmware/core/micropython.cmake` adds `slam/slam_core.c`, `slam_pipeline.c`, `slam_feed.c`, `slam_svc.c`, `slam_task.c` and the definitions `OPENMBOT_SLAM=1`, `SLAM_STATE_IN_PSRAM=1` only inside its last block, which needs the connected profile (physical motion, estimator, Link TCP, MAVLink). The result is an app-only image (`micropython.bin`, about 1.4 MB, slot size 3 MB) for the inactive OTA slot; there is no bootloader or partition table in it.

Standard build stays off (`tests/test_slam_firmware.py`): with `OPENMBOT_SLAM` unset `test_default_build_has_no_slam_sources_or_definitions` configures `micropython.cmake` with CMake and finds no SLAM source and no SLAM definition; `test_firmware_sources_mention_slam_only_inside_the_flag` (estimation.c, native_mavlink.c, native_mavlink_cmd.c, native_core.c), `test_cmake_slam_block_is_the_only_slam_reference` and `test_build_script_passes_the_flag_only_behind_the_option` show that every SLAM reference sits behind `#if OPENMBOT_SLAM` / the cmake block. In that build command 42120 answers `COMMAND_ACK` UNSUPPORTED (`test_default_build_answers_unsupported_and_sends_no_slam_traffic`) and nothing sends 42260 / 42261.

### Enable, sweep, disable

A signed `COMMAND_LONG` with `command = 42120` (`OPENMBOT_SLAM_CONTROL`, the next free id in the command namespace, a `MAV_CMD`; `MAV_CMD_USER_1..5` are untouched). `param1` = action: 1 ENABLE, 2 DISABLE, 3 RESET, 4 SWEEP_BEGIN, 5 SWEEP_END. `param2` = the `map_generation` the sweep command is meant for (0 = any; honoured for BEGIN / END). `param3..7` must be 0. With the host library:

```python
robot.slam_control(1)                                  # enable (fresh map, map_generation + 1)
robot.wait_slam_applied(lambda s: s["enabled"])        # applied = visible in the worker's STATE
robot.slam_control(4); robot.wait_slam_applied(lambda s: s["sweep_active"])
# ... turn the robot once around in place (about 7 s, at most 312 samples) ...
robot.slam_control(5); robot.wait_slam_applied(lambda s: not s["sweep_active"])
robot.slam_control(2)                                  # disable: roll back to the normal behaviour, map stays frozen
```

The acknowledgement says only that the request was queued ("acceptance"). A repeated identical request (same action and guard, still queued or already applied) is answered ACCEPTED with `result_param2 = 20` (duplicate); RESET is never a duplicate. Reasons in `result_param2`: 0 ok, 1 unsigned, 2 bad parameters, 3 mailbox full, 11 no signing key, 14 unsupported (firmware without the flag), 17 SLAM not enabled, 19 map generation mismatch, 20 duplicate. Only the worker-published STATE flags and `map_generation` count as applied. ENABLE from disabled starts a new map (`map_generation` + 1); the state is never persisted: after a reboot SLAM is off. A sweep that reaches the pipeline buffer (312 samples, about 10 s at 32 Hz) is closed automatically (`sweep_auto_ended`); the operator's END then only clears the flag. Passive in-place detection is not implemented (it would need its own validation).

### What is published

| Id | Name | Rate | Content |
|---|---|---|---|
| 42260 | `OPENMBOT_SLAM_STATE` | 2 Hz (0.5 Hz while disabled), at once on enable / sweep / generation change (at most 10 Hz) | device time `time_us`, `pose_time_us` (the odometry instant of the SLAM pose), corrected pose x y yaw, covariance diagonal, wheel scale, gyro bias, counters (sweeps, closures, rejected, ring drops, bracket rejects), `map_generation`, `walls`, `wall_cycle`, `stack_free_bytes`, `cpu_us_per_s`, `frame_id`, flags (enabled, sweep active, sweep wanted, pose valid, ring full, sweep auto-ended) |
| 42261 | `OPENMBOT_SLAM_WALL` | at most 5 Hz, one wall per packet, round-robin | `time_us` of the snapshot, `last_obs_us`, segment x0 y0 x1 y1, `k` (normal = k * 90 deg), `obs`, `map_generation`, `cycle`, `wall_index`, `wall_count`, `frame_id` |

Both are skipped for a tick when the datagram already holds half a batch. The ids sit in `firmware/core/mavlink/openmbot.xml` (42260..42279; 42240..42259 stay free); the generated C headers are `mavlink/mavlink_msg_openmbot_slam_{state,wall}.h`, the Python dialect `openmbot/mavlink_openmbot.py`. All times are the device clock (esp_timer, microseconds). `frame_id` 1 is the SLAM map frame of `map_generation` (origin at the robot position when the generation started, x forward at the start, y left, metres, yaw counter-clockwise). The fused ODOMETRY stream stays the authoritative pose; the host computes map-from-odom at `pose_time_us`.

Wall lists: every worker snapshot has its own `wall_cycle` (a cycle number is never reused with other contents; an empty map gets a new `wall_cycle` per snapshot with `walls == 0` and no WALL packets). A transmit pass sends one frozen snapshot. A client assembles by `(map_generation, cycle, time_us)` and replaces its set only when all `wall_count` indices of one cycle have arrived; a wall missing from a complete cycle is removed; indices are not stable across cycles (`last_obs_us` is the age).

### Decoder

`openmbot/slam_wire.py` decodes the two messages; `MavlinkRobot` (openmbot/mavlink_robot.py) keeps the result:

- `robot.slam_snapshot() -> (state, walls)`: the coherent read, taken under the receiver lock. `state` is a copied dict of the latest `OPENMBOT_SLAM_STATE` (keys as in the table, plus decoded flags `enabled`, `sweep_active`, `sweep_wanted`, `pose_valid`, `ring_full`, `sweep_auto_ended`) or None; `walls` is an immutable `SlamWalls(map_generation, cycle, time_us, rows)` of the last complete cycle with `rows` a tuple of `SlamWall(index, k, x0, y0, x1, y1, obs, last_obs_us)`, or None. Walls of another generation than the state are never returned. Clients must still compare `map_generation` with what they hold.
- `robot.slam_state`, `robot.slam_walls`: copies of the same (use `slam_snapshot()` for a coherent read).
- `robot.slam_control(action, generation=0) -> {"accepted", "duplicate", "reason", "result"}`; `robot.wait_slam_applied(predicate, timeout=2.0)`.

Reboot and reordering: within one boot a STATE older than the last applied one (or of an older generation) is ignored. A device clock that goes back by more than 1 s (a reboot) or a restart seen by the clock estimator (`ClockSync.restarts`) starts a new epoch: state, walls and the assembler are reset and generation numbering starts over. In the assembler a packet of an older snapshot than the newest seen in its generation is ignored, a new `time_us` within a cycle number resets the partial buffer (`tests/test_slam_wire.py`: `test_late_older_state_is_ignored`, `test_reboot_restarts_epoch_and_new_walls_assemble`, `test_reboot_seen_first_in_wall_packets`, `test_clock_sync_restart_resets_slam_state`, `test_mixed_passes_with_packet_loss_never_mix`, `test_same_cycle_number_with_new_time_resets_the_partial`, `test_order_change_between_passes_gives_a_clean_new_cycle`, `test_partial_cycle_is_not_published_until_complete`, `test_wall_removed_by_a_complete_cycle_and_empty_map_replaces`, `test_concurrent_updates_never_yield_a_mixed_cycle_or_generation`). The teleop GUI and `sparse_map` are not changed by this release.

### Data path and threading

- One true producer: the estimator task (core 0, priority 4). At every published pair it calls `slam_feed_pose()` with the 6D fused position and the attitude quaternion that ODOMETRY carries; at every new sonar sample `slam_feed_sonar()` with the sample's own acquisition stamp. Disabled: one atomic load. No lock, allocation, log or wait on the tick (`test_tick_side_feed_code_calls_nothing_blocking`, `test_estimator_tick_slam_hooks_call_only_the_wait_free_feed`).
- Each sonar sample is paired with the linear interpolation of the two fused poses that bracket its stamp (at most 150 ms apart); a sample with no bracket is rejected and counted (`bracket_rejects`). A pose gap above 2 s or device time going backwards (sleep / wake, estimator restart) bumps `map_generation` and resets the pairing.
- The feed ring (128 records, 8 slots reserved for control records) is single-producer / single-consumer with release/acquire publication and drops the NEW record when full (`ring_drops`), so the worker never reads a record being rewritten. Requests from the command task (reset, sweep markers) travel through a small ordered mailbox into the same ring, so markers stay in sequence with samples; a marker waits until older pending samples are in the ring.
- The worker task `slam` (core 1, priority 1, below estimation 4, MAVLink 3, Link 4 and motion 6; stack 6144 bytes allocated from the internal heap) owns all SLAM state and every `slam_get_*` call: one bounded `slam_step()` per pass, 1 tick sleep while work is pending, 5 ticks when idle. It publishes `slam_snap_t` (state plus up to 64 walls) in a release/acquire double buffer with a per-buffer sequence check; the MAVLink sender only reads that snapshot (`slam_svc_read`, bounded retries, skipped tick on collision).
- Stack: 6144 bytes (the bench measured 2.7 kB used of 6 kB); the integrated high-water mark is reported live as `stack_free_bytes` and has not been measured on the robot yet.

### Verification

Host (`tests/test_slam_firmware.py`, `tests/test_slam_wire.py`): command semantics against the real `native_mavlink_cmd.c`; pairing, drop-new, ordering and session resets of the feed; a threaded simulation (`tests/slam_feed_sim.c`: producer at 50 Hz poses and the fixture's 32 Hz sonar into the ring, worker and reader threads) against the existing harness on the frozen bench fixture: same 3 walls, 3 sweeps and 61 forward updates, pose within 0.06 mm / 0.22 degrees. The micro-benchmark `tests/slam_feed_bench.c` measures the tick-side cost on the x86 host (about 2 ns disabled, 3 ns per `slam_feed_pose`, 18 ns per bracketed `slam_feed_sonar`); the Xtensa cost is not measured. At 10 Hz sonar (every third fixture sample) the pipeline finds no sweep (a sweep needs 60 echo samples), so the real sonar rate matters (open gap).

### Roll back and open gaps

Disable with `robot.slam_control(2)`, or reboot: SLAM starts disabled, nothing is persisted. To remove the image, OTA the standard build into the inactive slot as usual (the test image is app-only and goes to the inactive slot).

Open gaps: not run on the robot (no bench or rollout in this release); stack high-water, task CPU use and sonar sample rate in the integrated image are unmeasured; the option `CONFIG_SPIRAM_ALLOW_BSS_SEG_EXTERNAL_MEMORY` also moves about 8.6 kB of Wi-Fi and lwIP BSS into PSRAM (internal BSS shrinks by about 10 kB) which could slow those paths slightly; ThreadSanitizer is not available on the development host (the test skips); the yaw of the SLAM pose differs from the harness by 3.8 mrad on the fixture because of the 50 Hz interpolation; wall indices are not stable across cycles; CPU time per second is wall time of the worker passes (includes preemption); no passive in-place detection; the planner request is advisory only.
