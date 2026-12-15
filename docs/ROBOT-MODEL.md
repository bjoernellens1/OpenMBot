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
- `cyberpi_screen`: 128x128 px, 30 mm square, centre of the visible area. x is screen right (robot -Y), y is screen up (robot +X), z out of the screen; pixel (col, row) maps to `x = (col + 0.5 - 64) * pitch`, `y = (64 - row - 0.5) * pitch`. `cyberpi_led_0..4` (dome base, +Z), `cyberpi_speaker` (position estimated), `imu_link`, `caster_link`.
- `quad_color_link`, `quad_spot_0..3` on the underside, z pointing down at the floor.

![RViz with the Collada meshes and TF frames](img/rviz-robot-model.png)

## ROS mesh format

The URDF uses Collada. In the ROS 2 Jazzy image RViz loads both formats without log errors, but the GLB renders rotated by 90 degrees (assimp does not apply the glTF Y-up convention for URDF meshes), while the DAE renders upright with its colours. Collada therefore ships for ROS and GLB stays for web viewers. Lichtblick's URDF layer ignores mesh colours, so the dashboard embeds the GLBs in a SceneUpdate instead.

## Changing the model

Edit the spec (dimensions, a frame, a part), run `python3 scripts/gen_robot_model.py` and commit the regenerated files; link names and frame origins are a contract with the web and ROS consumers, so change them deliberately. The simulator and `Calibration` still use nominal wheel values (track 0.12 m, radius 0.03 m) that differ from the geometry by 7 and 8 percent; `test_robot_model.py` bounds that gap until bench calibration picks one value.
