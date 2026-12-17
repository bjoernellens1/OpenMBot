# Terrain map (2.5D)

`openmbot/terrain_map.py` builds a height/slope/roughness/floor-type/traversability map from the fused 6D pose, IMU vibration and the quad colour sensor. `openmbot/sim_terrain.py` is the deterministic simulator used by `tests/test_terrain_map.py`. The code is host-side numpy; it needs no robot access and does not modify `sparse_map.py`, `telemetry.py` or the web UI.

## Method

Cells are 5 cm (configurable) in the odom frame (x forward, y left, z up) and stored in the same 16x16 blocks as `sparse_map.py` (block key = `cell // 16`).

Inputs, all on one host time base (seconds; use the device timestamps):

| call | source | fields |
|---|---|---|
| `add_pose(t, x, y, z, q)` / `add_odometry(t, x, y, z_down, q_frd)` | MAVLink `ODOMETRY` | position, quaternion `w x y z`. `add_odometry` converts FRD to the map frame (y, z flip; `q -> (w, x, -y, -z)`) |
| `add_imu(t, acc_g, gyro_rad_s)` | `SCALED_IMU` | accel in g (body), gyro in rad/s; gyro y is the pitch rate |
| `add_state(t, colour, v_left, v_right, flags, carried)` | `OPENMBOT_STATE` | 4 colour bytes, wheel speeds (m/s), flag bits 5 (stuck) and 6 (lifted) |
| `mark_edge(x, y, radius)` | edge guard | cell becomes non-traversable |

Gating: a pose step is integrated only when not stuck/lifted/carried, `|v| >= 4 cm/s` (wheel speed, else pose differencing), tilt below 35 degrees and not within 0.2 s of a pitch jolt (`|gyro y| > 0.5 rad/s`). Rotation on the spot is skipped for the same reason (v ~ 0).

Per cell:

- **Height.** Contact points in `base_link` come from `model/mbot2_spec.py`: both wheels, the axle midpoint (WHEEL_RADIUS_M below the axle along body -z) and the caster ball bottom (CASTER_X_M ahead). Each is mapped through the pose and written into its cell as a robust running mean (gain `max(1/n, 0.1)`, innovation clipped to 1 cm, samples more than 3 cm off an established cell rejected). Heights are relative to the first ground contact. The pitch/roll from the quaternion therefore moves the contact points, so a ramp gives the ground height and not the axle height.
- **Slope.** Mean body tilt (`acos(R_zz)`) while traversing the cell; the central-difference gradient of neighbouring heights where the cell has fewer than two tilt samples (flat-floor noise of that fallback is about 1 degree).
- **Roughness.** First difference of the accel vector over the last 0.2 s (a high-pass that removes gravity and ramps), RMS minus the rest noise floor (`imu_noise_g`), divided by speed: g per m/s. At 50 Hz this covers up to 25 Hz; with the native 200 Hz IMU use a 20-80 Hz band-pass here instead.
- **Bump/threshold events** (point features, `events` list). A *step* is a z change over 3 cm of travel that the pitch does not explain (`|dz - ds sin(pitch)| >= 4 mm`; the position is the middle of the window, `mag` the peak residual and a lower bound of the step height). A *jolt* is a pitch rate spike, positioned at the caster contact; a jolt followed by a step within 6 cm and 1 s merges into one `step` event at the caster position. The cell gets flag bit0 and `step` height.
- **Floor type.** Gaussian naive Bayes over the 3x3-cell neighbourhood (so 15 cm of travel) of log roughness, roughness spread (coefficient of variation over the samples) and mean reflectance (mean of the 4 colour bytes). Classes `smooth`, `tile`, `carpet`, else `unknown` (fewer than 3 vibration samples or confidence below 0.5). Prototypes (`FLOOR_PROTOTYPES`) are tuned on the simulator; they must be calibrated on the real floors (record a drive per floor, then set mean and sigma). Colour reflectance is weak evidence on its own and is only used with roughness.
- **Traversability.** 0 unknown, 1 blocked (edge mark, slope >= 15 degrees, step >= 2 cm), else 2-255 (higher is better): `255 * (1 - 0.6 slope/limit - 0.3 step/limit - 0.1 rough/0.3)`.

Derived planes are recomputed lazily (`refresh()`) only for changed blocks and their neighbours. A full 6.5 m drive (1600 poses) integrates in about 0.1 s of host time.

## Transport and the 3D view adapter

`TerrainMap` mirrors the `SparseMap` transport: `snapshot()`, `take_diff()`, `encode_block(key)` and `decode_block()`. Each block entry is `{"b": [bx, by], "d": base64}`; the raw bytes are the planes in this order, 256 cells each in row-major order (`index = (cy % 16) * 16 + cx % 16`):

| plane | type | meaning |
|---|---|---|
| height | int16 little endian (512 bytes) | mm above the first contact; -32768 unknown |
| slope | uint8 | degrees * 4 |
| rough | uint8 | g per m/s * 500 |
| floor | uint8 | 0 unknown, 1 smooth, 2 tile, 3 carpet |
| conf | uint8 | floor confidence * 255 |
| trav | uint8 | 0 unknown, 1 blocked, 2-255 score |
| flags | uint8 | bit0 step/jolt event in the cell, bit1 edge mark |

`snapshot()` adds `kind: "terrain"`, `epoch`, `rev`, `res`, `block` and the `events` list. `take_events()` drains events created or updated since the last call (an updated event keeps its `id`). `layer_description()` is a static JSON description for the 3D view: plane order and scales, `render.height_mesh` (mesh from `height`, vertical exaggeration 3, vertex colour from `floor` via `render.floor_colors`, tint by `trav`, skip unknown), `render.bump_markers` (events, colour by kind, size by `mag` in metres) and the limits used for the blocked colour.

Events: `{"id", "t", "x", "y", "kind": "step"|"jolt", "mag"}` in odom coordinates (float values may be numpy scalars; cast before `json.dumps`).

Wiring for the live host (integration session): create one `TerrainMap` next to the `SparseMap`, call `add_odometry`/`add_pose` for each `ODOMETRY`, `add_imu` for each `SCALED_IMU` (convert raw units to g and rad/s), `add_state` for each `OPENMBOT_STATE`, and `mark_edge` from edge-guard events. Send `layer_description()` once and `snapshot()` on a new client or epoch change, then `take_diff()` and `take_events()` on the existing map push.

## Validation (simulator)

`reference_world()` drives 6.5 m at 0.2 m/s: flat, a 5 degree ramp up and down, an 8 mm cosine threshold at 3.0 m, tiles (grout pulses every 15 cm) and carpet (5x vibration, reflectance 85 against 205). Tests check ramp slope within 1 degree, ramp heights within 8 mm of truth, the threshold within 3 cm, at least 85 % of carpet cells classified carpet, and at most 5 mm height error over 3 m of flat floor (pose noise 0.7 mm). The simulator is not hardware proof: real vibration spectra, pose drift and sensor placement (the colour spots sit under the chassis, `QUAD_SPOT_*`) are not modelled.

## Host versus device

Everything above runs on the host from the streams the robot already sends. Later on the device: the high-rate part, meaning the 200 Hz IMU band power and crest per 100 ms and the z-step/pitch-jolt detector (small fixed memory, no map), sent as extra `OPENMBOT_STATE` fields so the host no longer depends on the 50 Hz `SCALED_IMU`. Cell storage, classification and traversability stay on the host (the map is unbounded and needs the odometry history).
