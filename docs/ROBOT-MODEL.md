# Robot model

One description, every format derived. [`openmbot/model/mbot2_spec.py`](../openmbot/model/mbot2_spec.py) holds the kinematic tree, wheel radius, width and track, masses, every named frame, the materials and the part geometry recipe. Nothing else hand-maintains a dimension or a frame. `python3 scripts/gen_robot_model.py` (deterministic, needs `trimesh`) writes everything below; `--check` fails when a committed file is stale, and `tests/test_robot_model.py` enforces that.

| Output | Consumer |
|---|---|
| `ros/openmbot_ros/meshes/mbot2_body.glb`, `mbot2_wheel.glb` (PBR) | dashboard `/robot_model` scene for Lichtblick, three.js web app |
| `meshes/mbot2_body.dae`, `mbot2_wheel.dae` (Collada, Z-up, Phong colours) | URDF visuals: RViz, Gazebo |
| `urdf/mbot2.urdf.xacro` (generated, plain URDF; mesh visuals, primitive collisions, all frames) | ROS twin (`robot_state_publisher`), dashboard `/mbot2.urdf` |
| `urdf/mbot2_simple.urdf` (primitives only) | lightweight consumers, dashboard `/robot_description` topic |
| `frames.json` (every frame in `base_link`: xyz, rpy, quaternion; screen, LED, eye, colour-spot groups) | web app, dashboard `GET /frames.json` |
| `WHEEL_RADIUS_M`, `HALF_TRACK_M` | `twin_core`, URDF; `NOMINAL_*` and `BODY_RADIUS_M` feed `openmbot/sim.py` and `Calibration` |

Meshes are in the robot frame (X forward, Y left, Z up, metres, origin at the axle centre); the GLB nodes carry the glTF Y-up conversion. The two wheel joints use axis +Y. Fixed frames, all children of `base_link`:

- `sonar_link` (ROS range frame, kept for compatibility), `sonar_left`, `sonar_right` (transducer faces, +X out), `sonar_eye_0..7` (eye LEDs; 0-3 the robot's right eye, 4-7 the left, clockwise seen from the front starting upper-left, as `EYE_SEGMENTS` in `firmware/core/lights.py`).
- `cyberpi_screen`: 128x128 px, 30 mm square, centre of the visible area. x is screen right (robot -Y), y is screen up (robot +X), z out of the screen; pixel (col, row) maps to `x = (col + 0.5 - 64) * pitch`, `y = (64 - row - 0.5) * pitch`. `cyberpi_led_0..4` (dome base, +Z; a row along the rear long edge of the crosswise CyberPi), `cyberpi_speaker` (position estimated), `imu_link`, `caster_link`.
- `quad_color_link`, `quad_spot_0..3` on the underside, z pointing down at the floor.

![RViz with the Collada meshes and TF frames](img/rviz-robot-model.png)

## Measured reference (2026-12-15)

Dimensions were measured from a reference mesh of the real robot whose licence is unknown, so the mesh itself is NOT in the repository and must never be added; only the numbers below are used, in our own procedural model. Product photos were used only for the look (colours, hole patterns, the transparent shell).

Renders of our procedural meshes (front, side, top, iso) used for the side-by-side check against the reference; the reference render itself stays out of the repository.

![Our model, front, side, top and iso](img/robot-model-vs-reference.png)

| Item | Value (base_link frame, metres) | Note |
|---|---|---|
| wheel radius | 0.0319 | |
| wheel width | 0.0168 | |
| half track (wheel centre to centreline) | 0.053 | measured track 0.106 m; the simulator still uses the nominal 0.12 m until the bench wheel calibration |
| ball caster | x +0.063 | under the front, ahead of the axle; radius 0.008 |
| ultrasonic housing | x +0.086 … +0.1065 | dark housing 37–74 mm above ground, two tubes (radius 11 mm, centres y ±0.016, 60.5 mm above ground) with a blue LED ring each; transducer front face at +0.1065; eye centres 0.0286 above base_link |
| quad colour sensor | x +0.070 … +0.094 | centre +0.082, 11–19.5 mm above ground |
| blue chassis | x −0.066 … +0.110, y ±0.046 | U-shaped bent bracket: two 2 mm side plates with rows of round holes, a round front ear and an angled rear ear (up to 60 mm above ground), a bottom plate and a front web with the smile mark |
| transparent shell | x −0.029 … +0.079, y ±0.042 | 50–88 mm above ground, smoked clear plastic |
| CyberPi | x −0.028 … +0.006, y −0.044 … +0.042 | dark bar mounted crosswise at the rear-top, 76–91 mm above ground (joystick to 94): buttons at the robot-right end, screen, five LEDs along the rear long edge, joystick at the robot-left end |
| overall size | 175 × 127 × 94 mm | |

The frame convention is base_link at the wheel axle midpoint at wheel-radius height, +x forward, +y left, +z up (REP-103).

## ROS mesh format

The URDF uses Collada. In the ROS 2 Jazzy image RViz loads both formats without log errors, but the GLB renders rotated by 90 degrees (assimp does not apply the glTF Y-up convention for URDF meshes), while the DAE renders upright with its colours. Collada therefore ships for ROS and GLB stays for web viewers. Lichtblick's URDF layer ignores mesh colours, so the dashboard embeds the GLBs in a SceneUpdate instead.

## Changing the model

Edit the spec (dimensions, a frame, a part), run `python3 scripts/gen_robot_model.py` and commit the regenerated files; link names and frame origins are a contract with the web and ROS consumers, so change them deliberately. The simulator and `Calibration` still use nominal wheel values (track 0.12 m, radius 0.03 m) that differ from the geometry by 7 and 8 percent; `test_robot_model.py` bounds that gap until bench calibration picks one value.
