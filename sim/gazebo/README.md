# OpenMBot in Gazebo Harmonic

This optional physics bench uses DART rigid-body dynamics and the procedural mBot2
model from `openmbot/model/mbot2_spec.py`. A sampled motor controller
applies torque to the two driven wheel joints, and the caster rolls in a ball joint. The world has a flat lane,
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

For a native Harmonic installation, build the wheel-drive plugin with
`cmake -S sim/gazebo -B /tmp/openmbot-gazebo-build -DCMAKE_BUILD_TYPE=Release`
and `cmake --build /tmp/openmbot-gazebo-build`. Add the build directory to
`GZ_SIM_SYSTEM_PLUGIN_PATH`, set a private `GZ_PARTITION` and generate the SDF
from the repository root. Run `gz sim -r --seed 42 /path/to/bench.sdf` for the
desktop view. The bench and replay commands also use NumPy and the Gazebo Python
transport bindings. Paths to shared meshes are resolved when the SDF is generated.
The verified runtime was Gazebo Sim 8.15.0 in the Jazzy container.

This sequence exercises straight motion, the colour stripe, front-wall range,
turn-in-place and ramp motion. Use fresh trace filenames. Start the flat check
with the robot at the spawn position. It sends its final zero command even if
the check fails.

```bash
podman exec openmbot-gazebo bash -c '
  source /opt/ros/jazzy/setup.bash
  python3 -m sim.gazebo.bench --out /data/flat.jsonl &&
  python3 -m sim.gazebo.bench --ramp --out /data/ramp.jsonl &&
  python3 -m sim.gazebo.replay /data/ramp.jsonl &&
  python3 -m sim.gazebo.bench --transients --out /data/transients.jsonl'
```

The optional ROS bridge publishes the simulation clock, IMU, wheel joints and
overview image on the isolated ROS domain.

```bash
podman exec openmbot-gazebo bash -c '
  source /opt/ros/jazzy/setup.bash
  ros2 run ros_gz_bridge parameter_bridge --ros-args \
    -p config_file:=/work/sim/gazebo/bridge.yaml'
```

## Mass and transient drive physics

The model weighs **552 g assembled**, with two 31 g wheels and a 482 g chassis
assembly. The component masses come from an [assembled mBot2
teardown](https://www.gadgetexplained.com/2021/05/makeblock-mbot2-review-arduino.html).
The 154 g shield includes the [44.6 g
battery](https://support.makeblock.com/hc/en-us/articles/12739821665687-About-mBot2-Neo-Shield).
The assembled envelope agrees with the [Makeblock product
dimensions](https://www.makeblock.com/pages/mbot2-coding-robot) to within a few
millimetres. The 8 g caster and remaining 4 g of fittings are estimated.
Component positions use the procedural geometry. Summing the component box
inertias with the parallel-axis theorem gives a center of mass about 18 mm
forward of the axle and 44 mm above the floor, with chassis pitch inertia
about 8.9 × 10⁻⁴ kg·m² about the chassis center of mass. These are geometry-based
estimates from a reference unit. Measuring axle and caster loads on this robot
would constrain the longitudinal center of mass.

The native Gazebo plugin updates two wheel-speed PID loops every 5 ms, latches
changed commands at 20 ms intervals and expires a command after 150 ms. The
cadence and expiry come from `firmware/core/drivers/shield_motor.h`.
The controller has anti-windup, finite torque rise time, speed-dependent drive
torque and an active stop whose braking torque opposes the instantaneous wheel
speed. The 0.145 N·m drive limit uses [Makeblock's 5 V motor
specification](https://support.makeblock.com/hc/en-us/articles/12544873173783-About-180-Optical-Encoder-Motor)
as a starting point. The shield's internal gains, current limits and braking
mode remain estimates. Tune `--kp`, `--ki`, `--kd`, `--drive-torque`,
`--brake-torque` and `--wheel-slip` when generating a world.

`--transients` runs step acceleration, hard braking, backward-to-forward
reversal and loss of setpoints on both level surfaces. The trace stores each
motor's applied target, filtered speed and torque on the simulation clock.
The summary measures longitudinal tread slip against axle motion, counts time
with the caster clear of the ground, and separately checks drive-wheel and
whole-body clearance. The report uses 2 mm clearance for all three checks.
Pitch and lift come from the chassis dynamics and contact geometry. The two
lanes start at separate poses, so split the trace at the lane reset for estimator replay.

In the Jazzy/Harmonic bench the tuned 0.12 m/s step reached 63% of its steady
wheel speed in 56–77 ms across two runs, compared with the archived fit's 100 ms time
constant. The steady wheel speed was 0.118 m/s. In the 0.60 m/s stop test,
chassis travel after the stop command was about 52 mm on the normal lane and
201–205 mm on the slick lane. A hard reverse-to-forward command lifted the caster
about 31 mm on the normal lane and produced greater tread slip on the slick
lane. The normal-lane reversal briefly cleared both driven wheels while
another part still provided contact. The bench detected no full-body airtime.
The simulated shield stopped accepting the last moving target about 150 ms
after the command stream ended. These results belong to the simulation model
and its current surface parameters.

## Sensor model and drive calibration

| Signal | Model and evidence |
| --- | --- |
| Wheel drive | CAD radius 31.9 mm and track 106 mm. The physical low-speed telemetry fit gave a 100 ms time constant and 0.9885 gain. On 15 held-out physical intervals the wheel-speed fit reduced RMS error from 35.7 to 33.0 mm/s. The archive used encoder distance encoded at the firmware nominal radius, so the fit converts it back to angular motion first. |
| Encoders | Joint angles and speeds at 50 Hz in simulation time, independent of the 1 kHz dynamics. The angles are ideal at this stage. |
| IMU | 200 Hz, Gazebo body axes forward/left/up. The noise prior is based on two quiet archived telemetry windows with constant encoders. Use 0.017/0.017/0.025 m/s² acceleration noise, 0.0006/0.0005/0.0003 rad/s gyro noise and a 0.0065 rad/s X gyro offset. The firmware telemetry is downsampled and its yaw rate is bias-corrected. |
| Sonar | 20 Hz. A geometric cone generates potential reflections. The proxy estimates local surface normals, discards oblique returns and reports one slant range or a missing echo. It uses a 15° half-angle acceptance, 7 mm Gaussian noise and 1 cm reporting resolution. The quiet physical windows had 6.8 and 20.5 mm range standard deviations against different targets. |
| Ground colour | Four downward RGB spots at 25 Hz. They respond to the rendered surface and illumination. A separate bench calibration would map their output to the Makeblock sensor bytes. |
| Pose | Gazebo truth is recorded separately from IMU, encoder, range and RGB observations. The fixed and adaptive host ESKFs consume the same wheel and IMU samples. Only initial alignment and scoring use the true pose. |

The retained setpoints were nearly straight and between 0.055 and 0.18 m/s.
The fit estimates effective response seen through telemetry, including any
acquisition and transport effects. A zero best-fit delay does not establish zero
physical latency. An independent ground trajectory is needed to calibrate
traction and absolute wheel scale. The ultrasonic proxy models direct echoes.
Its incidence threshold is provisional and multipath is outside this model.

Refit with separate train and held-out teleop captures.

```bash
python3 -m sim.gazebo.fit_drive --train train-a.jsonl train-b.jsonl \
  --holdout holdout.jsonl > drive-fit.json
```

The fit is an external reference for the model's low-speed response.
The Gazebo bench sends speed steps by default so the simulated controller
determines the response. `--drive-fit` adds optional host-side command shaping
for the flat or ramp bench. When qualifying an estimator beyond these two lanes,
derive noise and repeatability from stationary segments, then use independent
motion-capture runs for bias drift, contact and slip. Preserve timing gaps,
repeated readings and echo outliers as stress cases. Record the seeds and
keep the physical data used to choose parameters outside the held-out runs.

## Adaptive pose replay

`replay` compares the fixed reference, the existing adaptive reference and
a simulator-tuned variant on the same IMU and encoder samples. Wheels are
replayed from completed encoder intervals, without interpolating future wheel
samples. Initial pose alignment and scoring use the Gazebo truth. The sensor
streams alone supply travel during the replay.

The simulator profile starts to reduce wheel trust at a 0.12 m/s disagreement
between encoder and acceleration-predicted forward speed. It fully discounts that
wheel speed at 0.34 m/s and limits continued inertial travel to 0.44 s since
confirmed agreement. This can catch simultaneous slip on both wheels, where
wheel yaw by itself still agrees with the gyro. A softer yaw rejection and an
80 ms recovery time reduce loss of legitimate travel around normal turns.
Use `replay --wheel-tuning` with a JSON object to check another parameter set.

The initial fit used flat, ramp and two-surface braking and reversal traces, with
an agreement threshold of 0.08 m/s and rejection at 0.30 m/s. With that profile
frozen, the held-out simulation changed the seed (263), slick friction
(0.16), slip compliance (0.020) and transient command scale (0.78). Position
RMS moved from 88 to 25 mm on the normal lane and 93 to 39 mm on the slick
lane. The slick run's final displacement error rose from 84 to 96 mm. This
profile is an offline reference, with a larger motion-capture tuning set
needed for deployment.

A follow-up used the recorded limit runs at seed 509 for selection. Shorter
inertial propagation, pitch-rate wheel compensation and hard inertial or contact
gates all increased mean error in that sweep. Widening the agreement and
rejection thresholds to 0.12 and 0.34 m/s while preserving the original horizon
performed best. A separate set of 28 cases at seed 641 used a 0.132 N·m drive
limit, 0.105 N·m brake limit and 0.14 slick friction. Mean case position RMS
fell from 164 to 113 mm compared with the previous profile, and the worst case
fell from 800 to 324 mm. Mean sand error rose from 87 to 88 mm and the carpet
step case rose from 69 to 112 mm. The tuned profile remains experimental.

## Surface and limit runs

Generate a world with `--limit-fixtures --surface office` (or `gravel`, `sand`,
`carpet`). Office uses the normal rigid calibration floor. Gravel adds fixed
pebbles with up to 7 mm protruding above the supporting plane. Sand combines
lower grip, more slip and higher rotational resistance. Carpet adds grip and
rotational resistance. These are effective contact profiles. The sand and
carpet geometry stay rigid. The slick reference strip remains in every world
for a split-traction crossing.

Run the simulation with `--seed 509` on a private Gazebo partition, then run
`python3 -m sim.gazebo.bench --limits --surface-label office --out limits-office.jsonl`
with the same label as the generator. The suite records full throttle,
a complete spin, tight turns, split traction, 8 mm and 12 mm steps, a
left-wheel chock and hard reversal into a turn. Every lane has a segment
marker. Each trace records commands, motor torque, encoder increments, IMU,
sonar, RGB, contact and separate simulated pose truth. The limit manoeuvres
are designed to expose estimator failures. Snapshot findings from these
traces should preserve the surface, seed and estimator profile.

Use `--manoeuvre left_wheel_chock` to record the sustained jam alone. The fixture
keeps the tyre in its chocks while the opposite wheel is free. The narrow cap
limits tyre climb-out. The small-obstacle run is separate from the constrained-wheel run.

An extreme suite with seed 509 ran all seven manoeuvres on all four surfaces.
The office straight run commanded 0.85 m/s, temporarily reached 0.98 m/s and
produced a 7.0 m/s² 99th-percentile longitudinal acceleration. The spin
completed 366° on the office floor. A hard reverse and turn reached 27° nose-up.
With the capped office chock, the left tyre stayed stalled under commanded
torque for about 0.73 s. These are sim-only measurements. The estimator
profile is useful through many fast manoeuvres but can accumulate extra
position error during tip recovery. The candidate reduced RMS error in the office split-traction case from 399 to
138 mm. On sand, the small-step case rose from 117 to 301 mm and the tip
recovery from 93 to 333 mm. This is a reason to keep the simulator profile
opt-in while developing a separate contact check for low grip and impacts.

## Motor acceleration and adaptive traction

The limit bench accepts `--control-profile direct` (the default), `profile`
(jerk and turn limits), `compensated` (adds IMU, encoder and sonar feedback),
and `adaptive-grip`. It also accepts a JSON tuning file. Traces record the
tuning, operator requests, controller outputs and the native PID's wheel
targets, encoder measurements and applied torques. The control loop uses the
sensor timestamps, encoders, gyro, accelerometer and sonar. It receives
neither terrain labels nor ground-truth positions.

The adaptive profile starts with a 2.6 m/s² acceleration ceiling. It
compares filtered tread acceleration with gravity-corrected chassis
acceleration, and compares encoder-derived yaw rate with the gyro. A positive
longitudinal residual above 0.85 m/s² in the requested direction or a
wheel/gyro yaw mismatch above 0.70 rad/s can reduce the ceiling. Recovery is
limited to 0.90 m/s³. Tip and sonar guards act separately, and explicit
stops bypass the command profile. An acceleration residual catches transient
slip. Persistent wheelspin at steady speed can still require an independent
velocity observation or another contact cue.

Example on a private Gazebo partition using a limit-fixture world:

```bash
python3 -m sim.gazebo.bench --limits --manoeuvre full_throttle \
  --surface-label office --control-profile adaptive-grip --out launch.jsonl
python3 -m sim.gazebo.accel_match launch.jsonl
```

The analysis compares the derivative of the PID wheel-speed target with the
encoder derivative and the forward IMU acceleration over the first second.
It uses Gazebo truth pitch to subtract gravity offline. The live controller
estimates pitch from IMU samples. Offline correlation uses a common 20 ms
grid and centered smoothing. The measured lags are approximate, especially
when gravel impacts dominate the acceleration signal.

At seed 953, wheel/IMU acceleration correlation on the adaptive launch was
0.999 on the office floor, 0.298 on gravel and 0.999 on sand. The
corresponding RMS wheel/IMU differences were 0.038, 3.622 and 0.039 m/s².
Office and sand launches put both acceleration responses about 40 ms behind
the motor target derivative.

To isolate the acceleration ceiling, compare `adaptive-grip` with the JSON
settings below. The comparator retains the same motor plant, yaw and tilt
feedback, and slip-based speed trim.

```json
{"acceleration": 2.6, "yaw_acceleration": 50.0, "yaw_gain": 0.58, "adaptive_grip": true, "grip_reduction": 0.0}
```

| Surface | Flat launch peak speed, both (m/s) | Launch p95 tread slip, fixed → adaptive (m/s) | Split-traction final heading error, fixed → adaptive |
| --- | ---: | ---: | ---: |
| Office | 0.835 | 0.066 → 0.086 | 21.5° → 24.1° |
| Gravel | 0.801 | 0.350 → 0.341 | 19.4° → 18.6° |
| Sand | 0.678 | 0.199 → 0.194 | 30.5° → 19.1° |

The gravel launch travelled 2.6% less and peaked 2.4° higher nose-up with
the adaptive ceiling. The sand split-traction run travelled 6.3% farther
but p95 slip rose from 0.552 to 0.585 m/s. These are individual simulation
trials with estimated ground parameters. The adaptive profile stays opt-in
while its timing and slip response are checked against physical recordings.

## Traction control follow-up: noise, start-up state and a rejected candidate

Independent re-analysis of the seed 953 traces and a repeated comparison (seeds 1301 and
2027, 5 repeats per cell, sequential private servers) found the following. Simulation only.

- **The start-up cap was a race, not a controller property.** In the 953 traces the
  adaptive ceiling at launch was 2.60 m/s² in some runs and about 1.7 m/s² in others, and
  it did not follow the fixed/adaptive pairing (for example sand split traction: fixed 2.60,
  adaptive 1.72; office full throttle: both 1.72). The first controller update can see stale
  IMU or encoder samples, which sets the ceiling to 0.85 m/s² and recovers at 0.9 m/s³.
  Part of the sand split-traction heading gain (30.5° to 19.1°) therefore comes from a lower
  launch ceiling, not from slip detection. `bench --warmup 2.5` runs the controller at zero
  command first, so every run starts from the same state.
- **Gravel mismatch is impact chatter, not sustained traction loss.** Accelerometer
  excursions above 2 m/s² (8 to 13 bursts per launch, 6 to 9 % of the time, vertical range up
  to 190 m/s²) sit between long stretches where encoder and chassis speed agree within
  0.03 m/s. On office and sand the two accelerations agree and the gyro matches the wheel
  differential exactly. During bursts the gravity-corrected body acceleration swings to
  -2 m/s² while the wheels keep accelerating, so the residual reads as slip. The adaptive
  controller then drops the ceiling from 2.6 to 1.3 m/s² and scales the speed command down by
  up to 0.32 (speed dips to 0.59 m/s from 0.85), which explains the lost gravel travel.
- **Split traction is decided in the first 0.4 s.** The wheel differential and the gyro
  disagree in sign while the slick-side wheel spins (wheel yaw rate -0.96 rad/s, gyro
  +1.34 rad/s), the heading reaches 20 to 25° and is not recovered: the correction
  command is within its limit but the wheels are torque-limited, so it has no authority.
- **Single trials are noise.** Repeating the same seed and controller changes office p95
  slip by up to 0.07 m/s and gravel heading by tens of degrees, so differences such as
  office 0.066 to 0.086 m/s are inside the run-to-run spread.

A candidate (`robust-grip`: accelerometer-shock hold on slip evidence, gyro-yaw evidence,
faster attack, nose-up-only tip limit, instant ceiling drop, traction-limited reversal) was
built and evaluated against fixed and adaptive. It did not beat them beyond the spread and
regressed hard reversal on split traction (travel -22 % to -36 %, heading error 50° or more),
gravel launch nose-up (1.7° to 5.3°) and gravel split-traction steady speed (-6 %). It is not
included. Its only clear gains were smaller than the noise elsewhere: office split heading
21.1° to 19.2° and sand 27.0° to 20.0° (fixed to candidate).

```bash
sim/gazebo/grip_matrix.sh "$HOME/.cache/openmbot-gazebo/grip" "1301 2027" "office gravel sand" \
  "fixed1 adaptive1 fixed2 adaptive2" "full_throttle split_traction reversal_split tip_recovery"
python3 -m sim.gazebo.grip_compare "$HOME/.cache/openmbot-gazebo/grip" --candidate adaptive
```

`bench --manoeuvre reverse_split_traction` and `reversal_split` are selectable only by name
and leave the default suite unchanged. Remaining gaps: a better remedy needs a way to cut
the high-grip wheel's torque in the first 100 ms (an impulse estimate rather than feedback),
and a deterministic replay of a recorded launch through the controller, which this bench
cannot yet do because the plant is closed-loop.
