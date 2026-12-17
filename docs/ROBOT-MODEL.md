# Robot model

[`openmbot/model/mbot2_spec.py`](../openmbot/model/mbot2_spec.py) holds the kinematic tree, dimensions, masses, frames, materials and part geometry. Run `python3 scripts/gen_robot_model.py` with `trimesh==4.12.2` to reproduce the committed GLB node layout. The `--check` option and `tests/test_robot_model.py` verify the generated files.

| Output | Consumer |
|---|---|
| `ros/openmbot_ros/meshes/mbot2_body.glb`, `mbot2_wheel.glb` (PBR) | dashboard `/robot_model` scene for Lichtblick, three.js web app |
| `meshes/mbot2_body.dae`, `mbot2_wheel.dae` (Collada, Z-up, Phong colours) | URDF visuals: RViz, Gazebo |
| `urdf/mbot2.urdf.xacro` (generated, plain URDF; mesh visuals, primitive collisions, all frames) | ROS twin (`robot_state_publisher`), dashboard `/mbot2.urdf` |
| `urdf/mbot2_simple.urdf` (primitives only) | lightweight consumers, dashboard `/robot_description` topic |
| `frames.json` (every frame in `base_link`: xyz, rpy, quaternion; screen, LED, eye, colour-spot groups) | web app, dashboard `GET /frames.json` |
| `firmware/core/slam/mbot2_sonar_geometry.h` (forward offset and floor height from the transducer frame) | native SLAM |
| `WHEEL_RADIUS_M`, `HALF_TRACK_M` | `twin_core`, URDF; `NOMINAL_*` and `BODY_RADIUS_M` feed `openmbot/sim.py` and `Calibration` |

Meshes are in the robot frame (X forward, Y left, Z up, metres, origin at the axle centre); the GLB nodes carry the glTF Y-up conversion. The two wheel joints use axis +Y. Fixed frames, all children of `base_link`:

- `sonar_link` (ROS range frame, kept for compatibility), `sonar_left`, `sonar_right` (transducer faces, +X out), `sonar_eye_0..7` (eye LEDs; 0-3 the robot's right eye, 4-7 the left, clockwise seen from the front starting upper-left, as `EYE_SEGMENTS` in `firmware/core/lights.py`).
- `cyberpi_screen`: 128x128 px, 30 mm square, centre of the visible area. x is screen right (robot -Y), y is screen up (robot +X), z out of the screen; pixel (col, row) maps to `x = (col + 0.5 - 64) * pitch`, `y = (64 - row - 0.5) * pitch`. `cyberpi_led_0..4` (dome base, +Z; a row along the rear long edge of the crosswise CyberPi), `cyberpi_speaker` (position estimated), `imu_link`, `caster_link`.
- `quad_color_link`, `quad_spot_0..3` on the underside, z pointing down at the floor.

![RViz with the Collada meshes and TF frames](img/rviz-robot-model.png)

## Third-party STEP reference (2026-12-17)

Original procedural geometry remains the canonical model; the third-party STEP is **not**
redistributed (licence unverified). The supplied `MBOT2.STEP` (SHA-256
`419bac6533b72846408eb2593de0ea8f302d7e73ab5decfa9fc5fa781675b332`)
was imported as an AP214 assembly with all component placements applied. Dimensions are
derived from placed solid bounds and transducer cylinder axes; they are not metrology
on the physical robot.

Registration in millimetres: `(x,y,z)_base = (20 - Z_step, -108.49539 - X_step,
Y_step - 15.79719)`. The origin is at the driven axle midpoint, axes FLU.

| Component | CAD geometry in base_link (mm) |
|---|---|
| Overall envelope | x -68..108, y -65..65, z -32.25..62.68 |
| Tire centres / radius / width | y ±57, r 32.25, width 16 |
| Whole wheel assembly | bbox centre y ±55, width 20 (inboard rim extension omitted by shared symmetric tire mesh) |
| Chassis | x -68..108, y ±46, z -13.25..25.68 |
| Shield | x -33..77, y -42..42.96, z 17.68..56.68 |
| CyberPi | x -31.5..3.5, y -42.5..42, z 43.68..62.68 including joystick |
| Joystick axis | x -14, y +28 |
| Transducer faces | x 104, y ±16, z 26.75; radius 11 |
| RGB module | x 65.64..89.64, y ±40, z -22.32..-12.07 |
| Caster centre | x 60.14, y -0.05, z -22.32; radius 8 |
| Motor bbox centres | left (-11, 19.75, 0), right (11, -19.75, 0) |

The CAD caster is a lateral roller whose bottom is 1.93 mm above the nominal tire ground
plane. Retain the ground-tangent spherical simulation proxy pending physical measurement.
The visual meshes retain original stylized rounded features; do not infer structural
vibration transfer or exact surface contact from these meshes.

The CyberPi housing is a single solid. `imu_link` is a provisional body-aligned frame
at (-26, -2, 50.68) mm; its physical orientation is unverified.
`cyberpi_microphone` denotes an estimated exterior port (-2, 22, 57.68) mm,
not the MEMS die. Speaker and optical sensing offsets are also provisional.
Use physical PCB registration and calibration before quantitative contact inference.

For C5 (#127), `CONTACT_BOUNDS_M` / `frames.json:contact_bounds_m` records
component-specific conservative CAD AABBs in base_link. These are candidate contact
regions (not validated collision surfaces); do not infer an exact point or height
from a bounding box. Keep nominal simulator kinematics (120 mm track, 30 mm radius)
and existing experimental firmware calibration independent of the CAD tire geometry.
No contact classifier or firmware algorithm is added by this model refinement. The host and native
SLAM use the resulting sonar origin of 104 mm forward of the axle and 59 mm above
the floor. These are CAD-derived defaults. Historical benchmarks retain their
original transducer placement when replaying published results.

## Stock mass and inertia estimates

The nominal component reconstruction supplied as `OpenMBot_mass.py` has SHA-256
`b7c501ad2d3e4c4fa14df4c55eb144d96f8cf59a1c0142b4c0dc3777e985cb39`. The
registered STEP assembly has 52 solid instances. The reconstruction includes the
41 largest solids and two non-CAD proxies for the battery and wiring. The 11
omitted solids are 0.4084 mm³ pins in the left half of the sonar. Even at a
steel density of 7.8 g/cm³ they would total about 0.035 g. The model uses the
source's 502.123 g estimate without adjusting its density assumptions.

The source assigns nominal masses to functional assemblies and apportions them
among their solids by volume. It estimates chassis aluminium at 2.7 g/cm³ and
fastener steel at 7.8 g/cm³. It uses Makeblock's 44.6 g battery specification and
uses nominal mass priors for the other groups.

| Component | Nominal mass (g) |
| --- | ---: |
| Aluminium chassis | 118.031 |
| Shield without battery | 70.000 |
| CyberPi | 38.000 |
| Battery proxy | 44.600 |
| Gearboxes | 36.000 |
| Motor cans | 64.000 |
| Left rim, tire and hub screw | 25.692 |
| Right rim, tire and hub screw | 25.692 |
| Sonar | 20.000 |
| Quad RGB | 16.000 |
| Rotating caster proxy | 6.993 |
| Caster mount | 3.007 |
| Fasteners excluding hub screws | 25.108 |
| Wiring proxy | 9.000 |

MuJoCo, Gazebo and the URDF generator use the named SI component properties in
[`mass_properties.py`](../openmbot/model/mass_properties.py). The mass, first moment,
and axle-frame inertia of the ground-tangent 8 mm rotating caster are transferred
to its own link. The caster mount belongs to the base.

| Assembly | Mass (g) | Axle-frame centre (mm) | Centroidal pitch inertia (kg·m²) |
| --- | ---: | --- | ---: |
| Whole robot | 502.123 | (20.5567, -0.0172, 14.4403) | 0.0009692 |
| Fixed base | 443.746 | (22.3133, -0.0190, 16.7224) | 0.0008793 |

The assembled centroidal tensor in kg·m² is

```text
 [ 0.0006797753   0.0000253860   0.0000277175 ]
 [ 0.0000253860   0.0009692240  -0.0000004518 ]
 [ 0.0000277175  -0.0000004518   0.0012061504 ]
```

The nominal gravity balance point is 54.91° nose-up, beyond the rear strike
angle. The nominal level caster reaction is 171.63 g at 60.14 mm horizontal
support spacing. Both values are predictions from the reconstructed mass
distribution. The prior detailed MuJoCo base already had 0.873 × 10⁻³ kg·m²
centroidal pitch inertia. The current base has 0.879 × 10⁻³ kg·m². The reconstructed fixed assembly with the caster included has 0.901 × 10⁻³ kg·m²
centroidal pitch inertia, about 31% below the previous URDF uniform-box estimate.

## ROS mesh format

The URDF uses Collada. In the ROS 2 Jazzy image RViz loads both formats without log errors, but the GLB renders rotated by 90 degrees (assimp does not apply the glTF Y-up convention for URDF meshes), while the DAE renders upright with its colours. Collada therefore ships for ROS and GLB stays for web viewers. Lichtblick's URDF layer ignores mesh colours, so the dashboard embeds the GLBs in a SceneUpdate instead.

## Changing the model

Edit the spec (dimensions, a frame, a part), run `python3 scripts/gen_robot_model.py` and commit the regenerated files; link names and frame origins are a contract with the web and ROS consumers, so change them deliberately. The simulator and `Calibration` still use nominal wheel values (track 0.12 m, radius 0.03 m) that differ from the geometry by about 5 and 7 percent; `test_robot_model.py` bounds that gap until bench calibration picks one value.

