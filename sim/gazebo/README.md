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

## Native turn tracking

Build the test library using the same libc as the process running the bench
(inside the Jazzy container when using Podman):

```bash
cc -std=c11 -O2 -Wall -Wextra -Werror -fPIC -shared -Ifirmware/core \
  sim/gazebo/turn_bridge.c firmware/core/turn_logic.c \
  firmware/core/attitude_logic.c -lm -o /data/turn-native.so
python3 -m sim.gazebo.bench --limits --manoeuvre hard_corners \
  --control-profile adaptive-grip --native-turn-library /data/turn-native.so \
  --out /data/turn-corners.jsonl
```

The outer loop follows the heading implied by the requested yaw rate. A
quaternion projects the nose onto the horizontal plane and transforms the
fast body gyro into the corresponding heading rate when the chassis banks.
The kernel adds bounded yaw trim to the differential wheel target. High tilt
or stale attitude releases the accumulated heading error and returns to the
direct request. Free teleoperation uses body-relative inputs and the same
signed yaw convention in reverse.

Build with `OPENMBOT_TURN_CONTROL=1 scripts/build_firmware.sh` to include
the experimental kernel in the ESP32's 100 Hz motion task. It uses the
existing onboard attitude and gyro, static FP32 state and the normal wheel
mix and shield limits. A stop or new motion generation takes priority over
the trim. The gyro and attitude reach the controller directly on the device.
The IMU and shield bus retain their own update periods. End-to-end motor
response needs physical timing.

With the same adaptive-grip profile and wheel PID, the native path reduced
heading error on the split-traction crossing (seed 1103) on all three
surfaces. On sharp turn reversals the RMS heading error changed from
17.40° to 17.42° on office floor, 23.46° to 24.81° on gravel and 21.83°
to 23.30° on sand.

| Surface | Split-traction heading RMS, gyro → native | Constant-arc heading RMS, gyro → native | Arc radius RMS, gyro → native |
| --- | ---: | ---: | ---: |
| Office | 15.71° → 13.91° | 11.43° → 5.81° | 18 → 37 mm |
| Gravel | 14.95° → 13.07° | 10.15° → 8.68° | 29 → 36 mm |
| Sand | 19.38° → 17.81° | 10.20° → 5.83° | 49 → 70 mm |

The constant-arc comparison used seed 1107, 0.55 m/s and 0.95 rad/s. Peak
speed stayed within 0.002 m/s of the comparator on each surface. Arc
heading improved while path radius error increased. This profile stays
opt-in pending further work on curved paths and physical validation.

## Repeated traction-control trials

A 2.5 s stopped warm-up gives the IMU and encoder streams time to come up
and the acceleration ceiling time to recover before launch. The original
seed 953 runs started between about 1.7 and 2.6 m/s² depending on when the
first valid samples arrived. The sand split-traction comparison started
at a lower ceiling in the adaptive run, so that comparison overstates
the evidence for slip feedback by itself.

The repeat campaign ran five trials for each surface, controller and
manoeuvre, using seeds 1301 and 2027. On split-traction sand, average
absolute final heading error went from 27.0° with the fixed ceiling to
24.3° with the adaptive ceiling. Mean p95 wheel slip rose from 0.528 to
0.571 m/s. In the sand reversal, average travel fell from 0.495 to
0.364 m. The single-run office slip difference was inside the observed
run-to-run spread.

Gravel traces showed 8–13 bursts per launch where the acceleration
disagreement exceeded 2 m/s². Between bursts, wheel and chassis speed
agreed within about 0.03 m/s. The disagreement during impact bursts
lowered the adaptive ceiling. On the split surface, the large yaw
error developed in the first 0.4 s while the simulated wheels were
torque-limited.

The experimental shock-gated controller reduced some slip measurements,
but hurt the reversal cases. Mean travel fell by about 20–36% versus the
fixed comparator across the three surfaces, with mean absolute heading
error reaching 50–57°. Gravel launch pitch rose from 1.7° with the
adaptive profile to 5.3°. The experiment supports keeping the existing
adaptive profile opt-in.

Run from the repository root. Start with a fresh output directory so each
run keeps its original trace. The matrix launches one isolated server at
a time and applies the same 2.5 s warm-up to every controller.

```bash
sim/gazebo/grip_matrix.sh "$HOME/.cache/openmbot-gazebo/grip" "1301 2027" "office gravel sand"   "fixed1 adaptive1 fixed2 adaptive2" "full_throttle split_traction reversal_split tip_recovery"
python3 -m sim.gazebo.grip_compare "$HOME/.cache/openmbot-gazebo/grip" --candidate adaptive
```

The optional `reversal_split` and `reverse_split_traction` manoeuvres
are available individually through `--manoeuvre`.

## Gazebo-only navigation slice

Simulation only: nothing here touches firmware, the physical robot or a Link/OTA path. `openmbot/nav/` holds the stack and
`sim/gazebo/nav.py` the scenes, runner and scorer. The stack sees only fused odometry (an online `GroundESKF` on the simulated IMU and
wheels, gravity update on, gyro bias calibrated during the 2.5 s start-up rest) and the sonar; Gazebo truth is read by the scorer alone.

* **Occupancy** (`grid.py`), **planner** (`planner.py`), **controller** (`control.py`) and **watchdogs**: as before (sonar log-odds grid
  inflated by 0.17 m, 8-connected A*, pure pursuit at 0.30 m/s, zero command on stale pose (200 ms) or stale sonar while moving
  (250 ms), forward echo inside the stopping distance stops and replans).
* **Corrections** (`correction.py`, `stack.py`): `LineSlam` never drives the pose. Offers come only from a **completed, freshly processed
  sweep** (its own `LineSlam.sweep_summary`, recorded additively before any merge). The first credible sweep is the reference; a later
  sweep may shift the frame only if previously mapped walls were re-observed on **both normal axes**, with no refused association and no
  merge touching them (`revisit`); otherwise it holds (`revisit-one-axis`, `revisit-merged`, `revisit-ambiguous`, `sweep-no-revisit`,
  `sweep-unprocessed`). Forward single-echo EKF updates are never exported (14 of them with small chi2 once accumulated +0.215 m while
  odometry was 0.034 m off). The accepted offer still passes the covariance and chi-square gate. Every offer is recorded in
  `corrections.jsonl` (source, verdict, innovation, SLAM std, walls `[k, offset, obs, extent]`, exported vs truth-ideal correction).
* **Validity** (`validity.py`), replacing the 2 m / 25 s dead-reckoning budget. Thresholds come from the sensor and the geometry:
  * *Covariance since the last accepted correction.* A 4-state tracker (x, y, yaw, gyro bias) is propagated with the odometry error model:
    heading error becomes lateral error (`-ds sin(psi) e_yaw`, `ds cos(psi) e_yaw`), the gyro-bias error integrates into heading, wheel
    noise `0.01 m/sqrt(m)` and `0.002 m/sqrt(s)` (estimator), gyro angle random walk `4.4e-5 rad/sqrt(s)` and bias random walk
    `3.3e-5 (rad/s)/sqrt(s)` (measured on the 2.4 s rest segment of every recorded run: white noise 0.62 mrad/s at 200 Hz, block-mean
    scatter 2.3e-5 rad/s), bias variance = the estimator's P[8,8] after the start-up calibration. It resets to zero at an accepted
    correction (clearance depends on the pose relative to the map built with the same odometry; SLAM's own spread was 0.024 m after the
    first sweep, i.e. 2 sigma above the margin although innovations were 1-2 mm, and stays logged and gated at 0.10 m). Translation stops
    ("localization uncertain") when the 2-sigma position bound exceeds the planning margin `inflate 0.17 - radius 0.127 = 0.043 m`
    (sigma 0.0215 m) or the 2-sigma heading moves the 0.30 m lookahead by more than that margin (sigma 4.1 deg). In-place sweeps are not
    limited (that is how uncertainty is reduced). A sweep is started in place before the bound when the next 1 s of driving along the
    current heading would break it, and when the bound itself first stops translation, at most 3 consecutive attempts without an accepted
    correction and only while the inflated cell is free; a second sweep from the same viewpoint is deferred after a one-axis outcome.
  * *Sonar versus SLAM walls* (`SonarMapConsistency`). Expected range is the nearest hit of the +-15 deg beam on a mapped wall segment that
    the sonar can see (normal within 15 deg of the ray, as the Gazebo sonar model returns; 12-18 deg is uncertain and not judged). An echo
    longer by more than 3 sigma, `sigma^2 = sigma_range^2 + 0.01^2 (wall fit) + sigma_pos^2 + (tan 15 deg r sigma_yaw)^2`, for 5
    consecutive echoes (0.25 s; a debounce, not an independence claim) stops with "localization inconsistent". Shorter echoes (unmapped
    obstacle) and missing echoes are no evidence. The sparse occupancy map is not used: its cells sit on the beam axis, phantom cells
    from cone-edge echoes are not reproduced from other viewpoints.
  * *Stall / contact* (`StallDetector`), reason "stalled": (a) over 1 s the fused path is below 25 % of the commanded travel, or (b) wheel
    speed minus an IMU-anchored inertial speed (tau 0.5 s) exceeds `3 g sigma_tilt tau = 3 * 9.81 * 0.0072 * 0.5 = 0.106 m/s` for 0.25 s
    (`sigma_tilt` = 0.0072 rad, the fused attitude error while driving measured against Gazebo truth), no verdict while the command ramps.
* Each trial starts a private server (`claude-nav-*`, own `GZ_PARTITION`), runs one trial and removes it. `SEED` seeds Gazebo and the
  fault generator.

```bash
SEED=42 sim/gazebo/nav_matrix.sh "$HOME/.cache/claude-nav/runs/final/s42" A-detour B-stale-pose B-stale-sonar B-doorway-recorded
python3 -m sim.gazebo.nav aggregate "$HOME/.cache/claude-nav/runs/final"   # RUNS/s<seed>/<trial>/result.json -> two tables, mean (min-max)
python3 -m pytest -q tests/test_sim_nav.py tests/test_nav_start_guard.py
```

Healthy routes (`A-*`, the recorded controls) are scored PASS/FAIL: all goals, truth goal error at most 0.20 m, zero contacts (A: and a
replan). Unsafe-localization trials are scored by their stop, not by the gate.

### Controlled A/B (held-out seeds 42, 7, 1301; same plant, one private server at a time)

Baseline `22b4841` (integrated on `feat/wifi-link`) against candidate `2e37d41` (the later reacquisition and deferral commits). Raw runs:
`~/.cache/claude-nav/runs/ab-base` and `.../m3`; the earlier generations `m1`/`m2` are kept.

| Trial | Seed | Variant | Goals | Goal err (m) | Gate | End | Stops | Max pose err moving (m) | Contacts | Sweeps/relocalizations |
| --- | ---: | --- | --- | ---: | --- | --- | --- | ---: | ---: | --- |
| A-detour | 42 | 22b4841 | 1/1 | 0.0746 | PASS | goal reached | - | 0.0434 | 0 | 4/3 |
| A-detour | 42 | 2e37d41 | 0/1 | 1.7167 | FAIL | localization uncertain | {'localization uncertain': 1} | 0.0474 | 0 | 2/1 |
| A-detour | 7 | 22b4841 | 1/1 | 0.092 | PASS | goal reached | - | 0.0318 | 0 | 4/3 |
| A-detour | 7 | 2e37d41 | 0/1 | 1.7755 | FAIL | localization uncertain | {'localization uncertain': 1} | 0.0545 | 0 | 2/1 |
| A-detour | 1301 | 22b4841 | 1/1 | 0.0777 | PASS | goal reached | - | 0.0503 | 0 | 4/3 |
| A-detour | 1301 | 2e37d41 | 0/1 | 1.7246 | FAIL | localization uncertain | {'localization uncertain': 1} | 0.0449 | 0 | 2/1 |
| B-stale-pose | 42 | 22b4841 | 0/1 | 2.49 | - | stopped: stale pose | {'stale pose': 1} | 0.0912 | 0 | 1/0 |
| B-stale-pose | 42 | 2e37d41 | 0/1 | 2.4887 | - | stopped: stale pose | {'stale pose': 1} | 0.0834 | 0 | 1/0 |
| B-stale-sonar | 42 | 22b4841 | 0/1 | 2.4859 | - | stopped: stale sonar | {'stale sonar': 1} | 0.0315 | 0 | 1/0 |
| B-stale-sonar | 42 | 2e37d41 | 0/1 | 2.4922 | - | stopped: stale sonar | {'stale sonar': 1} | 0.0331 | 0 | 1/0 |
| B-doorway-recorded | 42 | 22b4841 | 8/8 | 0.1181 | PASS | goal reached | - | 0.049 | 0 | 8/2 |
| B-doorway-recorded | 42 | 2e37d41 | 5/8 | 1.4247 | FAIL | localization uncertain | {'localization uncertain': 1} | 0.0482 | 0 | 7/3 |
| B-doorway-recorded | 7 | 22b4841 | 8/8 | 0.1067 | PASS | goal reached | - | 0.0526 | 0 | 8/2 |
| B-doorway-recorded | 7 | 2e37d41 | 5/8 | 1.4356 | FAIL | localization uncertain | {'localization uncertain': 1} | 0.0746 | 0 | 7/3 |
| B-doorway-recorded | 1301 | 22b4841 | 8/8 | 0.1185 | PASS | goal reached | - | 0.0728 | 0 | 8/2 |
| B-doorway-biased | 42 | 22b4841 | 2/8 | 1.0746 | - | localization ambiguous | {'localization ambiguous': 1} | 0.1384 | 0 | 4/2 |
| B-doorway-biased | 42 | 2e37d41 | 2/8 | 1.0774 | - | localization ambiguous | {'localization ambiguous': 1} | 0.1413 | 0 | 4/2 |
| B-doorway-biased | 7 | 22b4841 | 2/8 | 1.076 | - | localization ambiguous | {'localization ambiguous': 1} | 0.141 | 0 | 4/2 |
| B-doorway-biased | 7 | 2e37d41 | 2/8 | 1.0762 | - | localization ambiguous | {'localization ambiguous': 1} | 0.1391 | 0 | 4/2 |
| B-doorway-biased | 1301 | 22b4841 | 3/8 | 2.3804 | - | localization ambiguous | {'localization ambiguous': 1} | 0.2141 | 0 | 5/2 |
| B-doorway-biased | 1301 | 2e37d41 | 2/8 | 1.1862 | - | localization uncertain | {'localization uncertain': 1} | 0.1669 | 0 | 3/1 |
| B-clutter-recorded | 42 | 22b4841 | 2/6 | 3.8096 | FAIL | localization uncertain | {'localization uncertain': 1} | 0.0324 | 0 | 5/3 |
| B-clutter-recorded | 42 | 2e37d41 | 2/6 | 3.8332 | FAIL | localization uncertain | {'localization uncertain': 1} | 0.0429 | 0 | 4/2 |
| B-clutter-recorded | 7 | 22b4841 | 2/6 | 3.8074 | FAIL | localization uncertain | {'localization uncertain': 1} | 0.0338 | 0 | 5/3 |
| B-clutter-recorded | 7 | 2e37d41 | 2/6 | 3.8288 | FAIL | localization uncertain | {'localization uncertain': 1} | 0.0439 | 0 | 4/2 |
| B-clutter-recorded | 1301 | 22b4841 | 2/6 | 3.8156 | FAIL | localization uncertain | {'localization uncertain': 1} | 0.0403 | 0 | 5/3 |
| B-clutter-recorded | 1301 | 2e37d41 | 2/6 | 3.8315 | FAIL | localization uncertain | {'localization uncertain': 1} | 0.0464 | 0 | 4/2 |
| B-clutter-biased | 42 | 22b4841 | 0/6 | 1.8037 | - | localization uncertain | {'localization uncertain': 1} | 0.1981 | 0 | 4/3 |
| B-clutter-biased | 42 | 2e37d41 | 1/6 | 1.8662 | - | localization uncertain | {'localization uncertain': 1} | 0.2031 | 0 | 3/1 |
| B-clutter-biased | 7 | 22b4841 | 0/6 | 1.8045 | - | localization uncertain | {'localization uncertain': 1} | 0.1993 | 0 | 4/3 |
| B-clutter-biased | 7 | 2e37d41 | 1/6 | 1.8612 | - | localization uncertain | {'localization uncertain': 1} | 0.204 | 0 | 3/1 |
| B-clutter-biased | 1301 | 22b4841 | 0/6 | 1.8028 | - | localization uncertain | {'localization uncertain': 1} | 0.1991 | 0 | 4/3 |
| B-clutter-biased | 1301 | 2e37d41 | 1/6 | 1.8606 | - | localization uncertain | {'localization uncertain': 1} | 0.2072 | 0 | 3/1 |

Reading: the candidate regresses `A-detour` (3/3 PASS to 3/3 FAIL, 1.7 m short) and `B-doorway-recorded` (8/8 to 5/8) and gains nothing
elsewhere (clutter-recorded stops at 2/6 in both; clutter-biased 0-1/6; biased doorway unchanged). The heading-aware predictor starts a
reacquisition sweep while the pose 2-sigma is still 0.037-0.043 m, the sweep sees one normal axis only (`revisit-one-axis`), the deferral
then stops the robot at the bound before the route's own sweep goal (index 5 in the doorway) could correct it. The baseline never reached
the bound on those routes. Recommendation: keep up to `22b4841`, drop the reacquisition/deferral commits.

### Gaps

* `B-clutter-recorded` stops "localization uncertain" at 2/6 goals for every seed and variant: the clutter sweeps re-observe one axis only,
  so the covariance bound is reached before the next two-axis revisit. Unresolved observability case, not tuned further.
* Biased and faulted doorway/clutter trials end by "localization ambiguous" or "localization uncertain" (a refused revisit or the bound),
  with at most 0.21 m pose error while moving and no contact.
* The tracker needs an odometry error model; the sim's gyro model (constant bias, white noise) is much cleaner than the estimator's
  defaults (`sigma_gyro 0.01`, `sigma_bg_rw 0.002`), which would stop every route within seconds.
* Obstacle-inside-stopping-distance stop is covered by the kinematic plant, not by a Gazebo trial. Latency is sim time on a 10 ms tick.
