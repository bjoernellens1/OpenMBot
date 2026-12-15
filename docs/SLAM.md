# Sparse-sensing SLAM

The simulator has ground-truth tests, and an opt-in dashboard preview processes live CyberPi sonar and odometry. See the [roadmap](../ROADMAP.md) for the full localization and mapping goals.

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
