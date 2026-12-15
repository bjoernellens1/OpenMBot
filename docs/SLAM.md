# Sparse-sensing SLAM prototype (simulator)

Status: simulator prototype, not on the robot. Code: `openmbot/slam.py`, drive and metrics: `scripts/slam_sim.py`, tests: `tests/test_slam.py`. Roadmap item: "sparse-sensing SLAM" in [ROADMAP.md](../ROADMAP.md).

## Method

Sensors used: fused odometry (wheels + gyro) as the backbone, the single forward ultrasonic cone (15 deg half angle, 3 m), optionally the quad colour sensor. A lone echo carries little geometry, so the robot gathers it in sweeps (in the spirit of Beevers and Huang, *SLAM with sparse sensing*, ICRA 2006):

1. **Sweep planner** (`SweepPlanner`): a 360 deg turn in place about every 1 m travelled, or earlier (after >= 0.3 m) when the particle cloud spreads over 6 cm or 3 deg. The turn profile is a trapezoid at 55 deg/s (ramps 0.3 s, 6 deg overlap): at 32 Hz that is 0.58 samples per degree; rates above 60 deg/s are refused.
2. **Multi-scan** (`GridSlam.add_sample`): every echo is stored with the odometry pose of its own timestamp, expressed in the frame of the scan start and decimated to one beam per 3 deg (or 4 cm while driving). A sweep closes into one scan; driving closes a small scan every 0.5 m.
3. **Rao-Blackwellised grid particle filter** (`GridSlam`): N particles (default 100), each a pose and its own log-odds grid (4 cm cells, fixed window).
   - Motion: odometry delta as rot1, trans, rot2 with noise proportional to the motion plus a yaw random walk of 0.01 rad/sqrt(s) that lets the cloud follow a gyro bias.
   - Measurement: for every beam the particle's map predicts the echo (nearest occupied cell inside the +-15 deg cone, the same rule the sonar obeys); the scan likelihood is a Gaussian on measured minus predicted range (sigma 4 cm + 3 %) mixed with an outlier floor, tempered by 0.3 because beams are correlated. Beams over unmapped space are neutral.
   - Map update: wide-beam inverse sensor model as in `sparse_map` (free evidence inside the cone weighted by angle, occupied arc at the range weighted by a Gaussian in angle, other poses carve the false arc cells free), vectorised over particles and beams, clipped per scan, log-odds clamp +-4.
   - Resampling: systematic, when N_eff < N/2, with 8 mm / 0.2 deg roughening.
4. **Colour loop closure** (`FloorMarks`, off by default, `--loop-closure`): at 10 Hz each particle predicts the four floor colours under the quad spots from a known floor layout (sim: `sim_arena.floor_rgb`) and loses weight per mismatching spot. No data association: a known mark simply pins the pose.
5. **Output**: `GridSlam.to_sparse_map()` copies the best particle's grid into a `sparse_map.SparseMap` (same 16x16 blocks, NMS and `snapshot()` / `take_diff()` encoding).

Memory is bounded by construction: one dense float32 window per particle (`bytes_per_particle` = 159 kB for 7 x 9 m at 4 cm, 16 MB for 100 particles) and a resample copies the survivors' grids, so nothing grows with the drive. A block-sparse copy-on-write grid is the way to larger areas (see limits).

## Results (simulator)

`python3 scripts/slam_sim.py [--seed S] [--loop-closure]`: 9-waypoint loop through the default arena (about 5 min), injected odometry error of 3 % wheel scale and 0.0015 rad/s gyro bias (about 5 deg/min; the arena's own drift is 0.7 deg/min), 100 particles. Position error vs ground truth over every sonar sample; map precision/recall as in `tests/test_sparse_map_quality.py` (occupied cell within 5 cm of a true surface / observed surface cells recovered), 4 cm cells. Odometry-only is the same mapper with one noiseless particle. The drive depends on the filter's own sweep triggers, so the odometry rows differ slightly per run.

| seed | LC | odometry RMS / max [m] | odometry heading | SLAM RMS / max [m] | SLAM heading | precision odo / SLAM | recall odo / SLAM |
|---|---|---|---|---|---|---|---|
| 0 | no | 0.50 / 0.92 | 23.0 deg | 0.14 / 0.31 | 0.7 deg | 0.60 / 0.64 | 0.24 / 0.54 |
| 1 | no | 0.45 / 0.77 | 21.2 deg | 0.24 / 0.39 | 2.4 deg | 0.62 / 0.55 | 0.25 / 0.26 |
| 2 | no | 0.44 / 0.81 | 20.6 deg | 0.13 / 0.20 | 1.0 deg | 0.59 / 0.72 | 0.27 / 0.45 |
| 3 | no | 0.48 / 0.85 | 21.8 deg | 0.21 / 0.36 | 6.7 deg | 0.59 / 0.56 | 0.24 / 0.30 |
| 0 | yes | 0.42 / 0.78 | 18.9 deg | 0.08 / 0.17 | 3.4 deg | 0.62 / 0.78 | 0.24 / 0.63 |
| 1 | yes | 0.44 / 0.86 | 19.5 deg | 0.17 / 0.28 | 3.0 deg | 0.66 / 0.62 | 0.24 / 0.41 |
| 2 | yes | 0.44 / 0.84 | 20.0 deg | 0.26 / 0.53 | 5.7 deg | 0.68 / 0.53 | 0.24 / 0.26 |
| 3 | yes | 0.39 / 0.69 | 17.7 deg | 0.23 / 0.37 | 10.1 deg | 0.61 / 0.49 | 0.27 / 0.26 |

Reading: the pose is consistently 2-5 times better than the drifting odometry (RMS 0.08-0.26 m against 0.4-0.5 m, final heading 1-10 deg against 18-23 deg), but this is a particle filter on a 3 m wide-beam sonar and it is not robust yet: some seeds lock onto a wrong alignment (seed 1 without, seeds 2 and 3 with loop closure) and then precision falls below the odometry map. Recall improves in most runs because the map stays self-consistent. Colour loop closure helps in half the seeds and hurts in the others (a 6 cm line is a thin constraint, and a wrong prior pulls the cloud off); treat it as experimental. Wall accuracy is only measured through the precision column (cells within 5 cm of a true surface), not separately. PNGs (truth / odometry-only map / SLAM map) are written to the `--out` directory.

`tests/test_slam.py` uses a shorter drive with a stronger injected drift (5 %, 0.004 rad/s) and 60 particles (about 2 s).

## Limits

- Long featureless corridors: a wall seen only from one side fixes the distance but not the position along it; the cloud elongates and odometry error along the corridor is not corrected. Use the colour marks or a sweep near a corner.
- Clutter and thin objects: the wide beam returns the nearest surface in 30 degrees, so small obstacles smear into arcs until other poses carve them; the likelihood is only as good as the early, smeared map.
- Sonar-blind surfaces: incidence above about 38 deg returns nothing; glass and soft furniture are unreliable.
- Fixed window: the dense grid is bounded by `bounds` (default the arena plus margin). A real home needs a block-sparse, copy-on-write grid (shared ancestors per resample).
- Sweeps cost time (about 6.6 s per metre of driving at the default); the planner is open loop and does not yet pick informative places to sweep.
- Only simulation: the injected drift is a model, the real encoder/gyro error and sonar multipath are unmeasured.

## Wiring into the teleop map view (adapter, for the integration session)

`GridSlam.to_sparse_map()` returns a `SparseMap`, i.e. what the 3D view already consumes. Integration needs three lines where the teleop server handles sensor events (names are the existing `sync_events` kinds):

```python
slam = GridSlam(particles=100); planner = SweepPlanner()          # once
# on each "sonar" event ev, with od = the device odometry pose (x, y, yaw):
slam.add_sample(ev["t_us"] * 1e-6, od, ev["range_m"]); sparse_map_view = slam.to_sparse_map()   # throttle to ~1 Hz / on scan close
# on each "color" event: slam.update_colors(ev["colors"])           # only with floor_marks=FloorMarks(...)
```

Then publish `sparse_map_view.snapshot()` (first time) and `.take_diff()` (afterwards) through the existing map transport instead of the odometry-fed `SparseMap`. Sweeps are driven by `SweepPlanner.update(od, *slam.spread())` and `profile()`; call `slam.begin_sweep()` / `slam.end_sweep()` around the turn. The SLAM pose is `slam.pose()` (map frame = odometry frame at start).
