# OpenMBot in Gazebo Harmonic

This optional physics bench uses DART rigid-body dynamics and the procedural mBot2
model from `openmbot/model/mbot2_spec.py`. The two driven wheel joints apply
bounded torque, and the caster rolls in a ball joint. The world has a flat lane,
colour stripes, an 8° ramp, a low-friction lane and an angled reflector. There
are no robot network or USB dependencies.

## Run

From the repository root, build and start the Jazzy container. The Linux example
uses the local GPU render node through Podman. Adjust the device path to match
your system.

```bash
podman build -t openmbot-gazebo:jazzy -f sim/gazebo/Containerfile sim/gazebo
mkdir -p "$HOME/.cache/openmbot-gazebo"
podman run --name openmbot-gazebo -d --device /dev/dri/renderD128 \
  --security-opt label=disable --env GZ_PARTITION=openmbot-gazebo --env ROS_DOMAIN_ID=73 \
  -v "$PWD:/work:ro" -v "$HOME/.cache/openmbot-gazebo:/data" -w /work \
  localhost/openmbot-gazebo:jazzy bash -c '
    source /opt/ros/jazzy/setup.bash
    python3 -m sim.gazebo.generate /data/bench.sdf &&
    gz sdf -k /data/bench.sdf &&
    exec gz sim -s -r --headless-rendering --seed 42 /data/bench.sdf'
```

With a native Harmonic installation, including the Gazebo Python bindings and
NumPy, set a private `GZ_PARTITION` and generate the SDF from the repository root.
Run `gz sim -r --seed 42 /path/to/bench.sdf` for the desktop view. Paths to the
shared meshes are resolved when the SDF is generated. The verified runtime was
Gazebo Sim 8.15.0 in the Jazzy container.

This sequence exercises straight motion, the colour stripe, front-wall range,
turn-in-place and ramp motion. Use fresh trace filenames. Start the flat check
with the robot at the spawn position. It sends its final zero command even if
the check fails.

```bash
podman exec openmbot-gazebo bash -c '
  source /opt/ros/jazzy/setup.bash
  python3 -m sim.gazebo.bench --out /data/flat.jsonl &&
  python3 -m sim.gazebo.bench --ramp --out /data/ramp.jsonl &&
  python3 -m sim.gazebo.replay /data/ramp.jsonl'
```

The optional ROS bridge publishes the simulation clock, IMU, wheel joints and
overview image on the isolated ROS domain.

```bash
podman exec openmbot-gazebo bash -c '
  source /opt/ros/jazzy/setup.bash
  ros2 run ros_gz_bridge parameter_bridge --ros-args \
    -p config_file:=/work/sim/gazebo/bridge.yaml'
```

## Model and calibration

| Signal | Model and evidence |
| --- | --- |
| Wheel drive | CAD radius 31.9 mm and track 106 mm. The fitted low-speed command response uses a 100 ms time constant and 0.9885 gain. On 15 held-out physical intervals the wheel-speed fit reduced RMS error from 35.7 to 33.0 mm/s. The archive used encoder distance encoded at the firmware nominal radius, so the fit converts it back to angular motion first. |
| Encoders | Joint angles and speeds at 50 Hz in simulation time, independent of the 1 kHz dynamics. The angles are ideal at this stage. |
| IMU | 200 Hz, Gazebo body axes forward/left/up. The noise prior is based on two quiet archived telemetry windows with constant encoders. Use 0.017/0.017/0.025 m/s² acceleration noise, 0.0006/0.0005/0.0003 rad/s gyro noise and a 0.0065 rad/s X gyro offset. The firmware telemetry is downsampled and its yaw rate is bias-corrected. |
| Sonar | 20 Hz. A geometric cone generates potential reflections. The proxy estimates local surface normals, discards oblique returns and reports one slant range or a missing echo. It uses a 15° half-angle acceptance, 7 mm Gaussian noise and 1 cm reporting resolution. The quiet physical windows had 6.8 and 20.5 mm range standard deviations against different targets. |
| Ground colour | Four downward RGB spots at 25 Hz. They respond to the rendered surface and illumination. A separate bench calibration would map their output to the Makeblock sensor bytes. |
| Pose | Gazebo truth is recorded separately from IMU, encoder, range and RGB observations. The fixed and adaptive host ESKFs consume the same wheel and IMU samples. Only initial alignment and scoring use the true pose. |

The retained setpoints were nearly straight and between 0.055 and 0.18 m/s.
The fit estimates effective response seen through telemetry, including any
acquisition and transport effects. A zero best-fit delay does not establish zero
physical latency. The chassis mass, inertia, friction and motor torque limit are
simulation priors. An independent ground trajectory is needed to calibrate
traction and absolute wheel scale. The ultrasonic proxy models direct echoes.
Its incidence threshold is provisional and multipath is outside this model.

Refit with separate train and held-out teleop captures.

```bash
python3 -m sim.gazebo.fit_drive --train train-a.jsonl train-b.jsonl \
  --holdout holdout.jsonl > drive-fit.json
```

Use `--drive-fit` on the simulation bench to load a fit. The bench otherwise
uses the defaults above. When qualifying an estimator beyond these two lanes,
derive noise and repeatability from stationary segments, then use independent
motion-capture runs for bias drift, contact and slip. Preserve timing gaps,
repeated readings and echo outliers as stress cases. Record the seeds and
keep the physical data used to choose parameters outside the held-out runs.
