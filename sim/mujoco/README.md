# mBot2 digital twin in MuJoCo

This fixture uses the STEP-refined canonical model for appearance and contacts.
The visible body and wheel meshes come from the ROS/web model generator and
share its axle frame. Ground contact uses separate convex profiles for the six
aluminium pieces, shield and CyberPi shells, crowned tire tread, and joystick.
Sonar and quad-colour contacts use their STEP envelopes. The caster is a free
ball joint. Render meshes carry neither inertia nor contact. The flat floor
and upright start are the same in every episode.

Install NumPy, MuJoCo 4.2.0, Trimesh and SciPy in the optional simulation environment.
Install Gymnasium for the RL adapter and ffmpeg for video export.

## Calibration and limits

| Model input | Evidence |
| --- | --- |
| 64.5 mm tire diameter, 114 mm physical track, 16 mm tires, component locations | STEP-derived geometry. The nominal odometry gains are separate. |
| 0.502123 kg modeled total and full inertia tensor | Shared [component reconstruction](../../docs/ROBOT-MODEL.md#stock-mass-and-inertia-estimates) for MuJoCo, Gazebo and the URDF. The assembled center of mass has yet to be bench measured. |
| Independent motor gains and effective lag | Refitted to the first 20 paired packets of the physical v12 lifted-wheel trace at up to 23% duty. The last 10 samples in the same capture serve as a temporal check. |
| Per-wheel transport lag | Coarse 0/10 ms values from the original stand fit. |
| Raw shield watchdog | 150 ms modeled. The physical PWM cutoff brackets span roughly 140–163 ms across wheels. |
| High-duty response | Makeblock lists 207 RPM at 5 V and 350 RPM at 7.4 V. The transition above 23% is interpolated to the 7.4 V unloaded speed. The 0.145 N·m drive and 0.115 N·m brake limits come from the Gazebo experiment profile. Loaded torque, current limiting, voltage sag and gearbox effects require further identification. |
| Traction, contact compliance, coast damping | Estimated simulation parameters. Loaded torque, current, bounce, center of mass, and floor friction need physical measurements. |

[Motor data sheet](https://support.makeblock.com/hc/en-us/articles/12544873173783-About-180-Optical-Encoder-Motor)

The wheel interface accepts signed commands every 20 ms, slews PWM by at most
five percentage points per millisecond, and uses per-wheel voltage response,
back-EMF, asymmetric drive/brake limits and coast in the 1 kHz plant. Velocity
mode follows the experimental CyberPi raw-speed loop with quantized encoder
angles, feedforward and PI feedback, reversal reset, pivot trim, anti-windup,
25% duty and ±45 RPM limits. An explicit zero-speed request brakes for 120 ms
then releases torque. Raw mode sends direct duty and supports research policies.

Replay or refit from the existing private bench capture.

```sh
python3 -m sim.mujoco.motor_replay physical-v12.json --out /tmp/mbot-stand
python3 -m sim.mujoco.motor_replay physical-v12.json --out /tmp/mbot-stand-fit --fit
```

## Train a motor-only flip policy

```sh
python3 -m sim.mujoco.search --out /tmp/mbot-flip --seed 42
python3 -m sim.mujoco.search --out /tmp/mbot-flip-replay --replay /tmp/mbot-flip/policy.json
python3 -m sim.mujoco.search --out /tmp/mbot-flip-cap --seed 42 --duty-limit .25
```

The included cross-entropy search learns a time-indexed duty policy. It saves
the highest-return policy and, if different, the highest-tilt policy. Their
replays record quaternion, wheel request, applied PWM and torque at each control
step. The reward credits new tilt progress,
a sustained inversion, then an inverted roof contact with low body speeds.
A single impact or a short caster lift does not count as a flip.

Install Gymnasium separately to use the feedback environment with an external
RL trainer. It exposes body-frame gravity and motion, wheel rate, applied duty
and elapsed episode progress. The fused attitude and velocity in this
initial environment come from simulator state. Validate promising maneuvers
with sensor noise and an independently tuned simulator before using this
evidence to support a physical trial.

```python
from sim.mujoco.flip_env import MotorPlant, make_gym_env

env = make_gym_env(plant=MotorPlant(duty_limit=0.25))
obs, info = env.reset(seed=42)
obs, reward, terminated, truncated, info = env.step([0.25, -0.25])
```

Inversion means at least 20 ms within about 11.5° of upside down. Roof success
also requires 200 ms of contact through the upper electronics geoms with linear
speed below 0.08 m/s and angular speed below 0.5 rad/s.

## Train a two-wheel balance policy

```sh
python3 -m sim.mujoco.balance_search --out /tmp/mbot-wheelie --seed 261
python3 -m sim.mujoco.balance_search --out /tmp/mbot-wheelie-speed --motor-mode velocity
MUJOCO_GL=glfw python3 -m sim.mujoco.balance_video /tmp/mbot-wheelie/summary.json /tmp/mbot-wheelie.mp4
```

The cross-entropy search trains a feedback policy on the same flat floor and
stock chassis. It starts every run upright. The policy can back up and lift
the caster, then controls paired wheel duty from simulated pitch, pitch rate
and forward speed at 50 Hz. Ground contact labels score the trials at 1 kHz.
A two-wheel interval requires both tires in contact, the caster and chassis
clear of the floor, and at least 3° of nose-up pitch. The run also reports
the longest interval within 3° of the learned target, and counts chassis
contacts separately. The six held-out trials perturb the policy's sensor
observations with independent seeded noise while leaving physics unchanged.

`episodes.csv` records policy parameters and outcomes for every trial.
`trace.csv.gz` records all trials at 50 Hz and keys them by episode.
`best-replay.csv` contains an exact replay of the best-return policy.
`summary.json` contains the learning curve, benchmark and held-out outcomes.
Use `--duty-limit .25` for the low-duty comparison. Full-duty results use
modeled torque beyond the physically measured motor range.

The renderer verifies that the detailed visual replay reproduces the stored
trial metrics. The pre-STEP flat model and its logs can be replayed with
the MuJoCo code at commit `5fce21f`.

## Stock locomotion screen

Run from the repository root with the simulation dependencies. The recorded
screen used MuJoCo 3.14.0, NumPy 2.4.6, Trimesh 4.12.2, SciPy 1.17.1,
Gymnasium 1.2.3, Stable-Baselines3 2.9.2, and PyTorch 2.14.1 on CPU.

```sh
python -m sim.mujoco.contact_qualification --out /tmp/mbot-contact
python -m sim.mujoco.periodic_screen --out /tmp/mbot-periodic
python -m sim.mujoco.ppo_screen --out /tmp/mbot-ppo
```

Pass `--wheelie` and `--flip` to the contact qualifier with the saved feedback
summary and flip policy. The free replays compare old and reconstructed
inertia on identical corrected geometry, vary the physics step, and keep the
shield at 1 kHz and writes at 50 Hz. The slow pitch replay prescribes axle
height and pitch to locate the first touching surface. The free replays
measure support and impacts with no pose constraints.

The original procedural side plates touched at 28.543° for the nominal
tire radius. Their lower rear profile extended past the registered CAD
edge. The corrected collision geometry uses the registered side-plate
tangencies and two separate rear flange lobes, preserving the centre
opening. The resulting rear strike is at axle-frame X = −42 mm,
Z = −12.75 mm.

| Tire radius | CAD strike | Procedural strike | Slow MuJoCo replay |
| ---: | ---: | ---: | ---: |
| 30.32 mm | 26.805° | 26.805° | 26.810° |
| 31.90 mm | 29.730° | 29.730° | 29.735° |
| 32.25 mm | 30.399° | 30.399° | 30.404° |

The replayed wheelie held both tires for 0.247–0.248 s on the reconstructed
model across the three timesteps. The old inertia held 0.269–0.272 s. The
flip control reached 42.2–43.4° of tilt before returning, with the first strike
at 1.720–1.722 s. The modeled net mechanical-energy loss in the 12 ms window
was 33.6–38.1 mJ for the reconstructed model. The replay input settings,
contact points and angular momentum are in the [contact evidence](../../docs/evidence/2026-12-17/stock-contact.json).

```sh
jq '.policies.wheelie.replay_settings' docs/evidence/2026-12-17/stock-contact.json >/tmp/mbot-wheelie.json
jq '.policies.flip.replay_settings' docs/evidence/2026-12-17/stock-contact.json >/tmp/mbot-flip.json
python -m sim.mujoco.contact_qualification --out /tmp/mbot-contact \
  --wheelie /tmp/mbot-wheelie.json --flip /tmp/mbot-flip.json
```

PPO trains with independent signed duty for the two wheels, using 200 Hz
samples of simulated IMU quantities and quantized encoder differences at
50 Hz. The attitude observation uses a simulated ideal fused gravity vector.
Ground contacts contribute to scoring at every 1 kHz physics step. The PPO
report compares the modeled full-duty runs with 23% direct-duty replays and
the bench velocity mode at ±45 RPM and 25% duty. The checkpoints, worker
trace schemas, reset corpora, detailed replays and episode summaries are
written under the output directory.

The periodic runner searches three periods with eight duty knots per motor,
then repeats the top five for ten cycles with the motor delay state carried
through each boundary. Its report stores per-cycle closure errors and the
first support interruption. The compressed physics trace is keyed by
candidate, stage and cycle.

### Bounded screen results

Each PPO seed completed 200,000 transitions. Ten held-out upright starts and
ten capture starts were evaluated at each checkpoint. The final full-duty
results rank trials by uninterrupted support.

| Full-duty control | Upright median (s) | Upright best (s) | Capture median (s) | Capture best (s) |
| --- | ---: | ---: | ---: | ---: |
| Prior feedback | 0.232 | 0.237 | 0.085 | 0.206 |
| PPO seed 261 | 0.125 | 0.153 | 0.0665 | 0.119 |
| PPO seed 262 | 0.058 | 0.087 | 0.0565 | 0.087 |
| PPO seed 263 | 0.0475 | 0.07 | 0.055 | 0.092 |

The largest capture hold across checkpoints was 0.261 s at 150,000 steps
for seed 263. Zero trials reached 5 s upright and zero seeds reached a
1 s capture median. The screen ended at the registered 200,000-step budget.
The 23% direct-duty and ±45 RPM / 25% velocity replays at the final checkpoint
both produced zero upright support across the three seeds. Capture medians
were 0.085–0.086 s and 0.077–0.079 s, respectively.

The periodic screen tested 720 candidates. Its best uninterrupted hold was
0.283 s for a 0.64 s period. Caster touchdown and loss of left-tire support
ended that interval. None of the five finalists qualified across ten cycles
without a reset. [Checkpoint and periodic evidence](../../docs/evidence/2026-12-17/stock-locomotion-screen.json)

Follow the [passive physical qualification worksheet](PHYSICAL.md) after the
simulation screen.

## Free-sphere ball-balance screen

The [simulation-first roadmap](../../ROADMAP.md#deferred-simulation-research--openmbot-ball-balance)
starts with the stock robot and one freely moving sphere. The MuJoCo experiment
uses the shared tire profiles, caster, chassis, link masses and motor plant.
The robot and sphere each have a free joint. Pose initialization matches the
three support surfaces and aligns the gravity line. It uses no fixture
constraints during replay.

```sh
python -m sim.mujoco.ball_balance --out /tmp/mbot-ball-geometry
python -m sim.mujoco.ball_controls --out /tmp/mbot-ball-controls
```

| Diameter | Minimum chassis gap at start | First support loss, motors off |
| ---: | ---: | ---: |
| 200 mm | 4.209 mm | 1.101 s |
| 250 mm | 7.224 mm | 1.205 s |
| 300 mm | 9.209 mm | 1.317 s |

The 160 mm sphere was nearly tangent to the deck, with only 0.007 mm clearance
in the initialized pose. On the 200 mm sphere the motors-off support loss was
1.100 s at both 0.5 and 0.25 ms physics steps. Both common and differential
motor pulses moved the ball or turned the robot during contact. A ±5° passive
roll disturbance caused support loss by 0.661 s across the three diameters.

Frozen-contact linearization found roll modes growing at 3.12–3.81 s⁻¹ at
the initialized poses, with weak direct motor projection. The poses have
nonzero acceleration residuals. The nonlinear screen compared 80 feedback
gain sets per diameter and 36 periodic probes. Feedback improved transient
recovery. Every held-out feedback trial lost a driven tire before 2 s, even
with the caster allowed to lift. The best roll trial held 0.856 s, the best
pitch trial held 1.475 s and the best periodic probe held 0.720 s. The tested
control and sensing configuration did not open the classical-control or
learning stages. [Ball geometry, contact and control evidence](../../docs/evidence/2026-12-17/stock-ball-balance.json)

### Inflatable sphere

The inflatable-sphere example uses thin-shell inertia and compliant contact
at the tyres, caster, and floor. MuJoCo's contact time constant and damping
ratio approximate local compression and rebound. Inflation pressure and
changes in the shell's overall shape are outside this model.
[MuJoCo contact model](https://mujoco.readthedocs.io/en/3.3.3/modeling.html#solver-parameters)

```sh
/tmp/mbot-mjx/bin/python -m sim.mujoco.ball_compliance
/tmp/mbot-mjx/bin/python -m sim.mujoco.ball_compliance --dt .0005
```

The 450 mm, 1.05 kg example rebounds 3.35–3.40 mm from a 50 mm drop. The
floor contact compresses by about 0.67 mm under the robot, and both driven
tyres remain supported in each 0.7 s load check. The measurements describe
the simulation. A physical ball requires measured load and rebound data
before its contact parameters can be calibrated.

At the same diameter and mass, the table shows how the simulated ball
responds to softer and firmer contacts. Use the same `--contact-time-s`
and `--contact-damping-ratio` with `ball_compliance` and `ball_course`.

| Contact setting | Time constant (s) | Damping ratio | Floor compression under load (mm) | Rebound from 50 mm (mm) |
| --- | ---: | ---: | ---: | ---: |
| Firmer | 0.054 | 0.40 | 0.52 | 2.87–2.92 |
| Nominal | 0.072 | 0.38 | 0.67 | 3.35–3.40 |
| Softer | 0.090 | 0.36 | 0.82 | 3.93–3.94 |

Both turns at 1 ms and 0.5 ms passed at all three settings with the same
controller. Each held contact, traveled 1.11–1.17 m along the sonar heading,
finished within 2.1 degrees of the target yaw, and ended with at least
2.48 seconds of steady balance. The softer ball had the shortest steady
intervals in right turns. Relating these settings to inflation pressure
requires measurements on a physical ball.
[Drop, load and paired course results](../../docs/evidence/2026-12-17/stock-inflatable-contact-envelope.json)

```sh
/tmp/mbot-mjx/bin/python -m sim.mujoco.ball_course --turn right --dt .0005 \
  --contact-time-s .090 --contact-damping-ratio .36 --out /tmp/mbot-ball-soft-course
```

Use the same geometry and contact settings in the training entry point.

```sh
/tmp/mbot-mjx/bin/python -m sim.mujoco.ball_learning \
  --diameter 450 --mass 1.05 --inertia-factor 0.6666666666666666 \
  --contact-time-s .072 --contact-damping-ratio .38 --out /tmp/mbot-inflatable-training
```

The saved checkpoint records the contact settings for native MuJoCo replay.
[Compliance measurements and first recovery screen](../../docs/evidence/2026-12-17/stock-ball-inflatable-contact.json)

For tyre mesh convergence checks, repeat either command with
`--tire-segments 96` or `--tire-segments 192`. The higher resolution adds
circumferential samples to the same tyre profile. The default 48 segments
replay existing checkpoints. New training checkpoints save the chosen
resolution for native replay.

In four post-braking replays, the 192-segment mesh reduced mean RMS yaw
rate from 30.2 to 7.8 degrees per second with the tracking controller.
In seven uninterrupted replays at that resolution, both tested controllers
kept both tyres supported for the course and the 30-second stop window.
The best terminal steady interval was 0.78 seconds.
[Tyre mesh convergence and course results](../../docs/evidence/2026-12-17/stock-ball-tread-convergence.json)

#### Ribbed gym ball and smaller spheres

```sh
python -m sim.mujoco.ball_course --out /tmp/mbot-ribbed-course --turn right \
  --rib-grip-variation .15 --rib-axis-deg 35 --trace
```

In native MuJoCo, the 24 latitude bands vary local sliding friction at the two
tyres, caster and floor. The sphere keeps its smooth collision shape and
compliant contact settings. The 15% variation is an experimental parameter.
The smooth and two rib orientations each traveled 1.17 m along the sonar heading,
turned right and ended with over 29.9 seconds of quiet balance.
[Ribbed course video](../../docs/evidence/2026-12-18/stock-ribbed-gym-ball-course.mp4)

The 160 mm sphere cleared the deck at initialization and touched it within
34 ms of release. In the 350 g passive screen, 161 mm with firm contact and
170 mm with compliant contact retained all three supports without chassis
contact for at least 0.5 s across the tested releases. The 220 mm football and
240 mm basketball proxies cleared the chassis at rest. The transferred
gym-ball controller lost a driven tyre on both within 2.6 s.
[Geometry and course reports](../../docs/evidence/2026-12-18/stock-ribbed-and-small-ball.json)

#### Backflip on the inflatable ball

```sh
PYTHONPATH=. python docs/evidence/2026-12-18/screen_ball_backflip.py \
  --out /tmp/mbot-ball-backflip --objective launch --springier
```

In 4,608 native MuJoCo rollouts, no motor sequence completed an in-place
backflip on the 450 or 600 mm ball. At the 23% duty cap, the best springier-ball
attempt turned 103.5°, including 52.3° after leaving the ball. Full simulated
duty reached an upside-down attitude on the way to the floor. Lower damping
increased rebound in the 50 mm ball drop test from 3–4 mm to 14–21 mm.
The tested contact model approximates local deformation. Landing stability
remains a separate experiment after a full flip.
[Screen results and commands](../../docs/evidence/2026-12-18/stock-ball-backflip-screen.json)
· [Side-by-side replay](../../docs/evidence/2026-12-18/stock-ball-backflip-attempts.mp4)

To search shorter launch windows, run the timing screen and use the case
report to repeat a promising pulse with the same preload and with the pulse
removed.

```sh
PYTHONPATH=. python docs/evidence/2026-12-18/screen_ball_flip_timing.py \
  --out /tmp/mbot-flip-timing
PYTHONPATH=. python docs/evidence/2026-12-18/audit_ball_flip_timing.py \
  --case /tmp/mbot-flip-timing/case-05/timing.json --out /tmp/mbot-flip-audit.json
```

In the timed-hop replay on the low-damping 450 mm model, one final 20 ms
command extended an existing push to 80 ms. The same preload without that
command failed the launch criterion. The fine replay recorded 1.8 mm of
upward center-of-mass travel and 8.3° of backward rotation over 24 ms
airborne. This used the extrapolated full-duty motor model. The robot
subsequently contacted the floor.
[Timing and matched controls](../../docs/evidence/2026-12-18/stock-ball-timed-hop.json)
· [Slow-motion hop](../../docs/evidence/2026-12-18/stock-ball-timed-hop.mp4)

The post-pulse screen credited 84 upward launches in 15,535 rollouts.
Refining the timing around two launch sequences produced hops at an 85%
simulated duty cap on both diameters. The 600 mm leader rose 2.48 mm and turned
7.3° during a 26 ms qualifying flight. Repeated fixed-period pumping did not
produce a qualifying launch in 1,080 rollouts. No full backward flip passed
the screen.
[Post-pulse search and launch refinement](../../docs/evidence/2026-12-18/stock-ball-flip-timing-followup.json)

#### Placement drift and a deformable shell

```sh
python -m sim.mujoco.ball_course --out /tmp/mbot-placement \
  --ball-axis-scale 1.02 1 .980392 --ball-phase-deg 21 56 123 \
  --ball-velocity-xy .020 -.010 --trace
```

The native placement sweep pairs a round ball with a volume-preserving
ellipsoid at the same mass and diameter. It samples a shape orientation and
an independent horizontal rolling velocity. With zero velocity, the
ellipsoid can still roll under gravity because its floor contact sits off
its centerline. The gyro and encoder controller uses the round-ball
reference for both shapes. The semiaxis range is an experimental parameter.
[Unpowered placement replay](../../docs/evidence/2026-12-18/stock-gym-ball-placement-drift.mp4)

The parallel MJX oval-ball experiment uses the same ellipsoid, tyre meshes,
mass and compliant contacts as the native bench. Its convex contact extension
uses a single contact point and a local estimate of the penetration distance.
The native verifier uses MuJoCo's standard collision solver. Both runs
preload contact compression before release and sample ball phase, chassis
lean and rolling speed independently of the policy's observations.

```sh
JAX_PLATFORMS=rocm XLA_PYTHON_CLIENT_PREALLOCATE=false python \
  docs/evidence/2026-12-18/train_oval_ball_mjx.py \
  --domain docs/evidence/2026-12-18/stock-inflatable-material-randomization.json \
  --holdout docs/evidence/2026-12-18/stock-gym-ball-loaded-placement.json \
  --out /tmp/mbot-oval-mjx
```

In six unpowered releases, the MJX and native ball centers agreed within
0.35 mm at 200 ms. The first GPU-trained candidate extended median native
tyre support from 1.69 s to 1.79 s while increasing heading error. All
12 holdouts lost support before the 30 s mark.
[First native transfer and contact measurements](../../docs/evidence/2026-12-18/stock-oval-mjx-first-transfer.json)
· [Matched rolling-release replay](../../docs/evidence/2026-12-18/stock-oval-mjx-first-transfer.mp4)

The five-generation survival-weighted run evaluated 720 GPU rollouts. Its
native finalist lost support in every 30 s holdout. Scoring the same native
candidate trajectories with position, heading and low motion selected a
different controller. Its median peak heading excursion was 27.8° versus
37.4° for the survival-selected controller. All holdouts lost support in
both arms. Use `--pose-reward-fraction .85` to apply the stronger pose score
to GPU training. A 288-rollout continuation with that score reduced the
median native heading excursion from 41.8° to 23.9° relative to the original
initializer. All 12 holdouts lost support before 30 s.
[Reward comparison](../../docs/evidence/2026-12-18/stock-oval-hold-reward-followup.json)
· [Paired GPU policy replay](../../docs/evidence/2026-12-18/stock-oval-mjx-pose-reward.mp4)

A six-second MJX curriculum on 0.05–0.25% semiaxis variation still lost
tyre support on all full-ovality native holdouts. The turn-and-return
controller with pitch duty during the turn retained support in 3 of 12
full-ovality releases for 30 s. All three missed the quiet-stop criterion.
In the matched rolling witness, the ball's median speed over the final
10 s was 0.74 mm/s and final heading was −2.5°, after a peak excursion
of 15.5 cm.
[Curriculum and capture measurements](../../docs/evidence/2026-12-18/stock-oval-curriculum-and-capture.json)
· [Rolling-release recovery replay](../../docs/evidence/2026-12-18/stock-oval-rolling-turn-recovery.mp4)

The pressurized shell fixture in MuJoCo 4.2 resolves deformation under a
50 mm drop and under a separately loaded stock tyre. IPC treats the static
floor. The moving tyre uses the constraint contact solver. Material
stiffness, wall thickness and gauge pressure are assumed for this probe.
[Shell drop video](../../docs/evidence/2026-12-18/stock-pressurized-shell-drop.mp4)
· [Tyre load video](../../docs/evidence/2026-12-18/stock-tyre-loaded-shell.mp4)
· [Solver and placement results](../../docs/evidence/2026-12-18/stock-ball-mujoco-420-placement.json)

The coupled release fixture uses the stock robot and a 600 mm nominal
pressurized shell. It fits the initial support against the settled surface
and removes a virtual placement wrench over 320 ms. At nominal pressure,
both driven tyres and the caster carried load before the release. Both
tyres then stayed supported for the 0.78 s observation with zero fixture
force. Added deformation damping reduced positive shell-to-robot contact
work by 23% at both timesteps in the nominal pulse runs. Net interface work
on the robot remained negative. The soft profile showed greater timestep
sensitivity, and the caster did not carry initial load in every pressure
profile. The pressure and membrane properties are simulated assumptions.

```sh
PYTHONPATH=. python docs/evidence/2026-12-18/release_pressurized_ball.py \
  --pressure-pa 4000 --out /tmp/mbot-shell-release
```

The six-onset pulse screen compares each action against its unpowered
release baseline in both damping arms. The damping-dependent change in
chassis travel stayed below 0.1 mm at both timesteps in this screen.
[Matched releases and timing screen](../../docs/evidence/2026-12-18/stock-pressurized-shell-robot-release.json)
· [Coupled release video](../../docs/evidence/2026-12-18/stock-pressurized-shell-robot-release.mp4)

After the placement wrench was fully removed, the native stock-sensor
controller stayed supported for all four 30 s shell releases, including
rolled starts and lateral disturbances. None met the quiet-hold criterion.
The MJX policy trained on compliant oval balls fell in all four matched
releases. The short pulse search selected a controller that fell in two
holdouts and reached a quiet stop in zero.

Two nominal-shell driving trials used the existing two-speed controller
with signed 12° turns and a braking phase. The left-turn trial fell after
8.23 s and 17.9 cm of shell-center displacement. The right-turn trial kept
both tyres supported for 45 s, but finished at +9.0° for a −12° command and
never met the quiet-hold criterion. The video shows the shell moving on a
fixed floor grid. Each run retained the 23% duty cap.

```sh
PYTHONPATH=. python docs/evidence/2026-12-18/replay_pressurized_balance.py \
  --course --seconds 45 --out /tmp/mbot-shell-course
MUJOCO_GL=egl PYTHONPATH=. python docs/evidence/2026-12-18/render_pressurized_release.py \
  /tmp/mbot-shell-course /tmp/mbot-shell-course.mp4 --course
```

[Closed-loop measurements](../../docs/evidence/2026-12-18/stock-pressurized-shell-closed-loop.json)
· [Matched steering replay](../../docs/evidence/2026-12-18/stock-pressurized-shell-steering.mp4)

A parallel native search tuned the stopped controller's velocity filter,
encoder smoothing, and steering corrections using three 8 s training
releases. The first training finalist retained both tyres across all four
30 s holdouts. Median total time within the speed, heading, and yaw-rate
tolerances increased from 2.50 s to 26.84 s. Those periods were intermittent.
The longest quiet interval at the end of a run was 2.49 s, and peak drift
ranged from 6.3 to 6.9 cm. The required 10 s continuous quiet and 5 cm drift
limits were missed in each holdout.

```sh
PYTHONPATH=. python docs/evidence/2026-12-18/search_pressurized_stop.py \
  --out /tmp/mbot-shell-stop
PYTHONPATH=. python docs/evidence/2026-12-18/replay_pressurized_balance.py \
  --course --seconds 45 --stop-report /tmp/mbot-shell-stop/stop.json \
  --out /tmp/mbot-shell-course-tuned
```

[Gain search and holdouts](../../docs/evidence/2026-12-18/stock-pressurized-shell-stop-gain-search.json)

With these stop gains, both nominal steering replays stayed supported for
45 s at the 0.5 ms step. The left trial finished at +10.6° for a +12° command.
The right trial finished at +3.3° for a −12° command. The magnitudes of the
measured forward speeds on the two plateaus stayed below 1.4 mm/s, versus
commands of 12 and 9 mm/s. Moving the stop controller's position target
also retained support in the two launch screens, with median forward speeds
below 0.14 mm/s in magnitude. These runs did not qualify forward travel.
[Tuned steering measurements](../../docs/evidence/2026-12-18/stock-pressurized-shell-tuned-steering.json)
· [Tuned steering replay](../../docs/evidence/2026-12-18/stock-pressurized-shell-tuned-steering.mp4)
· [Forward launch screens](../../docs/evidence/2026-12-18/stock-pressurized-shell-launch-screen.json)

At a 0.25 ms step, both the original and the tuned controller fell in all
four independent holdouts. Reusing the same loaded state at both timesteps
still produced different nominal and firm outcomes, even with nearly the
same contact loads on the first step after release. A separate preparation
transferred the full robot weight to the shell before removing the position
and attitude guide. The nominal and firm cases then retained support for
eight seconds in all eight combinations of preparation and integration
timestep. The soft, tilted case still fell at both integration timesteps.
Drift in the surviving trials was 11.2–12.0 cm. The fixture applied zero
force after release in every trial.

When preparation and release used the same timestep, the nominal and firm
cases kept both tyres supported for 30 s at both steps. Peak drift still
exceeded 11 cm, and the longest quiet interval at the end of a run was
0.64 s. The soft, tilted case fell again at both steps.

```sh
PYTHONPATH=. python docs/evidence/2026-12-18/compare_pressurized_timesteps.py \
  --stop-report /tmp/mbot-shell-stop/stop.json --transfer-load \
  --out /tmp/mbot-shell-load-transfer
```

[Timestep and placement comparison](../../docs/evidence/2026-12-18/stock-pressurized-shell-timestep-and-load-transfer.json)

After guided weight transfer at nominal pressure, the ball moved about
10.7 cm forward during the release and capture. The signed common-duty
pulses changed the final displacement by at most 0.15 mm relative to the
zero-pulse control at the same timestep. The position-target screen also
showed little movement under a continuing command. In the 600 mm nominal
reference, the common-duty gains on chassis and ball position sum to
0.125 duty per metre. The gains on their forward velocities sum to 12.945
duty per m/s. A launch screen retained the stopped controller's steering
correction and varied a signed common-duty velocity reference. Both training
releases completed with each of the five fractions. Median forward speed
on the scored plateau was below 0.15 mm/s in magnitude.

```sh
PYTHONPATH=. python docs/evidence/2026-12-18/search_pressurized_course.py \
  --velocity --stop-report /tmp/mbot-shell-stop/stop.json \
  --out /tmp/mbot-shell-velocity-launch
```

Increasing the shell mesh from 162 to 642 nodes changed both free rolling
and closed-loop balance. An unloaded nominal shell exposed to a 0.2 N peak
horizontal pulse translated 66.3 mm with 162 nodes and 3.6 mm with 642 nodes
using IPC. The corresponding constraint-contact runs translated 58.5 mm
and 6.7 mm. Mesh resolution affected both contact solvers. Under the robot,
the 642-node shell fell after 5.60 s at a 0.5 ms step and 5.48 s at 0.25 ms,
with peak roll over 45° in both cases. The coarse-shell tuning is sensitive
to contact discretization.

On the supported 162-node shell, full common-duty pulses reached the 23%
limit and raised wheel speeds. One pulse ended about 17 mm ahead of its
starting point, and the surviving runs settled within 0.18 mm of
one another at each timestep. One long negative pulse caused a fall at
the 0.25 ms step. Increasing common duty therefore produced a transient
response without a repeatable step forward.

```sh
PYTHONPATH=. python docs/evidence/2026-12-18/probe_pressurized_floor_mobility.py \
  --out /tmp/mbot-shell-floor
PYTHONPATH=. python docs/evidence/2026-12-18/search_pressurized_longitudinal.py \
  --absolute --pressure-pa 4000 --seed 1 --stop-report /tmp/mbot-shell-stop/stop.json \
  --out /tmp/mbot-shell-absolute-pulses
```

[Floor and motor-pulse measurements](../../docs/evidence/2026-12-18/stock-pressurized-shell-floor-and-duty-probes.json)
· [Traction plots](../../docs/evidence/2026-12-18/stock-pressurized-shell-traction-probes.png)

A speed-scaled lean command tested sustained weight shift with the stock
sensors. A 6° pitch reference reached 2.15 mm/s at a 0.5 ms step. At a
0.25 ms step, that reference caused reverse travel and a fall. The remaining
lean references stayed supported with little forward movement. On the
642-node shell, all six lateral feedback profiles fell in both training
conditions. [Lean screen](../../docs/evidence/2026-12-18/stock-pressurized-shell-launch-screen.json)
· [Fine-mesh feedback search](../../docs/evidence/2026-12-18/stock-pressurized-shell-fine-capture.json)

To improve the fast model, 732 batched MJX rollouts on ROCm fitted rolling
friction and angular damping to the unloaded 642-node shell responses at
0.2 N and 1.8 N. At the held-out 0.8 N force, the rigid proxy's displacement
error dropped from 87.8 to 9.8 mm. Native MuJoCo replayed the same fitted
rigid model within 0.002 mm at that force. The selected rolling coefficient
reached the upper grid boundary. The fit covers unloaded floor motion and
has yet to establish transfer under the robot. The optional `--floor-fit`
argument on the oval-ball learner applies the rolling resistance and angular
damping in both training and native replay, scaled by radius and inertia.

```sh
JAX_PLATFORMS=rocm XLA_PYTHON_CLIENT_PREALLOCATE=false PYTHONPATH=. python \
  docs/evidence/2026-12-18/fit_pressurized_floor_mjx.py \
  --fixture docs/evidence/2026-12-18/stock-pressurized-shell-floor-and-duty-probes.json \
  --out /tmp/mbot-shell-mjx-floor-fit
```

[MJX floor calibration and holdout](../../docs/evidence/2026-12-18/stock-pressurized-mjx-floor-fit.json)

### Stationary balance on the inflatable sphere

The native replay combines 200 Hz simulated IMU readings and quantized
wheel encoders to estimate floor-relative motion. A 50 Hz controller uses
the estimated position, velocity, and attitude to command both stock
motors. The checkpoint holds the contact calibration and feedback gains
for the 450 mm, 1.05 kg sphere.

```sh
/tmp/mbot-mjx/bin/python -m sim.mujoco.ball_stationary --seconds 60 --trace --out /tmp/mbot-stationary
/tmp/mbot-mjx/bin/python -m sim.mujoco.ball_stationary --motor-off --seconds 3 --out /tmp/mbot-stationary-coast
/tmp/mbot-mjx/bin/python -m sim.mujoco.ball_stationary --seconds 20 --tilt .01 -.02 \
  --push .19 0 0 .013 --out /tmp/mbot-stationary-fore-push
```

In the nominal simulation the controller held for 60 s with 1.7 mm peak
drift. With zero duty, a driven tyre lifted at 1.90 s. Brief fore and aft
pushes settled with under 6 mm peak drift. Sideways pushes and the
accelerometer-bias trial kept both tyres supported for 20 s and continued
to roll. The four push inputs are world-frame forces in newtons followed
by torques in newton metres. The pulse starts at 1.6 s and lasts 0.1 s.
[Stationary replay evidence](../../docs/evidence/2026-12-17/stock-inflatable-stationary-replay.json)

For small-push recovery, the optional trained policy adjusts the velocity,
position, and yaw feedback and adds a correction from tilt, angular rates,
and integrated heading. The simulator used the true sphere pose to score
training and evaluation. The controller receives the same stock sensor
signals and uses the same motor cap as the classical replay.

```sh
/tmp/mbot-mjx/bin/python -m sim.mujoco.ball_stationary --recovery --seconds 20 \
  --tilt .01 -.02 --push 0 -.19 -.013 0 --out /tmp/mbot-stationary-side-push
```

In 24 held-out native replays with varied compliance, mass, friction,
motor torque, and sensor bias, both controllers kept both driven tyres
supported for 30 s. The learned correction settled within 5 cm in 12 trials,
up from 3. Median peak drift fell from 51 cm to 2.6 cm. Static 5° roll
releases still lose a driven tyre within about 1 s.
[Learned checkpoint](../../docs/evidence/2026-12-17/stock-inflatable-recovery-policy.json)
and [held-out comparison](../../docs/evidence/2026-12-17/stock-inflatable-recovery-replay.json).

Select `--profile refined` for the calibrated 192-segment tyre mesh. Its
learned correction uses 55% of the original residual duty gains.

```sh
/tmp/mbot-mjx/bin/python -m sim.mujoco.ball_stationary --profile refined --recovery \
  --seconds 12 --tilt .010 -.014 --push 0 -.12 -.007 0 --out /tmp/mbot-refined-side-push
```

In the nominal refined-mesh replay, the classical controller held for 60 s
with less than 1 mm peak drift. In 24 held-out push trials, both controllers
kept both tyres supported for 30 s. The learned correction settled within
5 cm of the starting position in 20 trials. The classical controller did
so in zero trials. Median peak drift fell from 55.7 cm to 3.0 cm.
[Refined checkpoint](../../docs/evidence/2026-12-17/stock-inflatable-refined-stationary-policy.json) ·
[Paired push evidence](../../docs/evidence/2026-12-17/stock-inflatable-refined-push-holdout.json)

A separate simulated roll recovery turns the robot after a sideways release
so the drive wheels can correct the lean. It then returns toward the
initial heading.

```sh
/tmp/mbot-mjx/bin/python -m sim.mujoco.ball_stationary --profile refined --roll-recovery \
  --seconds 20 --tilt 2.45 0 --trace --out /tmp/mbot-refined-roll
```

In the paired holdout, all 16 releases at the tested magnitudes from
1.85° to 2.55° retained support for 30 s and finished with at least 2 s
of quiet balance. Ten of the 16 stayed within 9 cm of their initial ball
position. Heading excursions reached 78°. At 2.75°, one of four releases
retained support. All 3° and 5° releases lost support.
[Roll checkpoint](../../docs/evidence/2026-12-17/stock-inflatable-refined-roll-policy.json) ·
[Paired release evidence](../../docs/evidence/2026-12-17/stock-inflatable-refined-roll-holdout.json)

Stationary traces record per-tyre and caster normal load, body angular
rate, and applied wheel torque. Use `--dt` to change the physics timestep
while keeping the motor and IMU timing fixed.

```sh
/tmp/mbot-mjx/bin/python -m sim.mujoco.ball_stationary --profile refined --roll-recovery \
  --seconds 3 --tilt 5 0 --dt .00025 --trace --out /tmp/mbot-roll-contact-loss
```

At 1, 0.5 and 0.25 ms, both tyres and the caster started loaded at ±5°.
By the time both motors first reached positive 23% duty, pitch had risen
8.3–8.9° above the reference. The caster then unloaded, and the first tyre
lifted at 1.17–1.20 s. The matched ±2.45° releases held for 12 s.
[Contact load and timestep results](../../docs/evidence/2026-12-17/stock-inflatable-roll-contact-loss.json)

To start the refined inflatable sphere and chassis in coherent motion, set
`--inward-rate` for roll toward level and `--yaw-rate` for heading rate.
These flags set the simulated initial velocities. The controller responds
to the simulated IMU and encoders throughout the replay.

```sh
/tmp/mbot-mjx/bin/python -m sim.mujoco.ball_stationary --profile refined --roll-recovery \
  --seconds 60 --tilt 5 0 --inward-rate 9 --trace --out /tmp/mbot-gym-ball-moving-roll
```

The nominal +5° and −5° releases both held for 60 s at 9°/s inward.
In 16 paired cases with varied ball mass, friction, compliance, sensor
bias, and initial yaw rate, 12 held from the moving release and finished
with at least 55.6 s of steady balance. Peak drift in those 12 cases was
5.2–13.2 cm. None of the matched cases without inward roll held, and the
5° static release remains outside the demonstrated recovery range.
[Paired moving release results](../../docs/evidence/2026-12-17/stock-inflatable-moving-roll-capture.json)

### Recovery on the 600 mm inflatable sphere

The `large` profile uses a 600 mm, 1.45 kg hollow sphere and the same
contact parameters, sensor cadence and 23% duty cap. Its balance gain and
contact reference are fitted to the larger sphere. It uses the same learned
recovery correction and turning gains as the refined profile.

```sh
/tmp/mbot-mjx/bin/python -m sim.mujoco.ball_stationary --profile large --roll-recovery \
  --seconds 60 --tilt 5 0 --inward-rate 5.5 --trace --out /tmp/mbot-large-ball-roll
/tmp/mbot-mjx/bin/python -m sim.mujoco.ball_course --diameter 600 --mass 1.45 \
  --turn left --trace --out /tmp/mbot-large-ball-course
```

All six still starts and all 12 fore-aft 5° releases balanced for 60 s
across varied mass, friction, compliance and simulated sensor bias. Fifteen
of 16 moving 5° sideways releases held for 60 s, with 3.6–7.1°/s of initial
inward roll sampled across the trials. The 16 matched runs without inward
roll lost tyre support. All 12 two-speed courses completed, including eight
with a push during steering or after braking. Actual sonar-aligned travel
was 1.11–1.22 m and stopped drift stayed under 9 mm.
[600 mm calibration](../../docs/evidence/2026-12-17/stock-inflatable-large-stationary-policy.json) ·
[Recovery and course results](../../docs/evidence/2026-12-17/stock-inflatable-large-replays.json)

The 600 mm bench also has a learned motor launch for a sideways release
from rest, with a separate pulse profile for each direction of lean.
It uses the sampled IMU and encoder estimate throughout, then transfers to
the existing stopped controller. The stock motor duty cap remains 23%.

```sh
/tmp/mbot-mjx/bin/python -m sim.mujoco.ball_push_recovery --static-roll 2.8 \
  --seconds 30 --trace --out /tmp/mbot-large-ball-static-launch
```

All eight ±2.8° replays held both tyres for 30 s, drifted at most 9.1 cm,
and ended with at least 11.4 s of continuous quiet. At ±2.9°, seven of
eight met the same 10 cm drift and 2 s quiet criteria. The held-out replays
varied mass, contact parameters and timestep and used noise-free simulated
IMU readings. The ±5° static release remains outside the demonstrated range.
[Launch checkpoint](../../docs/evidence/2026-12-17/stock-inflatable-static-roll-launch.json) ·
[Static release results](../../docs/evidence/2026-12-17/stock-inflatable-static-roll-launch-replays.json)

For this 600 mm ball, the firmer, nominal and softer contact settings above
compress 0.49, 0.64 and 0.77 mm against the floor under the robot. From a
50 mm drop, they rebound 2.87–2.92, 3.35–3.40 and 3.94 mm respectively.
The same course controller completed both 90° turns at every setting,
traveled 1.16–1.21 m along the sonar heading and drifted at most 11 mm after
braking. These settings approximate a mildly springy seating ball in simulation.

A lateral push on the sphere can trigger a short turn from the measured
IMU tilt and roll rate. Once roll and motion settle, the stopped controller
uses the same encoder and IMU history to return toward the initial position
and heading. Both controllers retain the stock 23% duty cap.

```sh
/tmp/mbot-mjx/bin/python -m sim.mujoco.ball_push_recovery --force 1.2 \
  --push-at 2.8 --push-duration .15 --dt .0005 --trace --out /tmp/mbot-large-ball-push
```

In 16 paired native replays with varied compliance, mass, friction, IMU
bias and push timing, the one-push controller held tyre support for 32 s in
15 trials and met both the 10 cm peak-drift and 2 s steady-stop criteria
in 14. With `--baseline`, the roll controller held four trials for 32 s
and none met the drift and steady-stop criteria together. A 5° release
from rest is still outside the demonstrated recovery range.
[600 mm contact and paired push results](../../docs/evidence/2026-12-17/stock-inflatable-lateral-push-recovery.json)

For a sequence of pushes, the controller can recover again after settling.
If the recovery turn leaves the robot facing back toward the starting
position, the course controller briefly rolls the ball toward that position
at up to 12 mm/s before restoring the original heading. The return ramps in
and backs off if the roll or roll rate grows.

```sh
/tmp/mbot-mjx/bin/python -m sim.mujoco.ball_push_recovery --force 1.2 \
  --push-at 2.8 --push-again 15 .15 0 1.24 --seconds 40 --dt .0005 \
  --trace --out /tmp/mbot-large-ball-repeat-pushes
```

In 24 paired native replays, the two pulses varied in direction, timing
and strength, with varied ball mass, compliance, friction and accelerometer
bias. The new controller held tyre support for 40 s in 23 trials, finished
with at least 2 s of steady balance in 22, and also stayed within 10 cm of
the starting position in 21. Using `--single-recovery`, the earlier
controller met all three criteria in eight trials. The repeat controller
also passed all 16 cases from the original one-push screen.
[Repeated-push and one-push replays](../../docs/evidence/2026-12-17/stock-inflatable-repeat-push-recovery.json)

To stress the stopped controller with synthetic IMU noise, set the three
standard deviations in degrees, rad/s and m/s². The seed reproduces the
same independent Gaussian samples at the 200 Hz IMU cadence.

```sh
/tmp/mbot-mjx/bin/python -m sim.mujoco.ball_push_recovery --force 1.2 \
  --push-at 2.8 --push-again 15 .15 0 1.24 --seconds 40 --dt .0005 \
  --imu-noise .03 .003 .012 --noise-seed 576451 --trace --out /tmp/mbot-large-ball-noisy-stop
```

In eight matched native replays, six runs without injected noise met the
support, drift and steady-stop criteria. With the three noise sources
applied together, seven held tyre support for 40 s and none finished
with two seconds of steady balance. Applying each noise source in isolation
preserved tyre support in all eight runs. Yaw-rate excursions were the
main reason the steady-stop window reset. The noise values are synthetic
stress settings. Calibration against physical IMU data remains open.
[Seeded IMU-noise replay results](../../docs/evidence/2026-12-17/stock-inflatable-repeat-imu-noise.json)

### Two-speed forward course on the inflatable sphere

The course commands 12 mm/s, turns 90° while moving, changes to 9 mm/s, and
brakes into a 30-second stopped window. A 40-second simulated flat-floor
calibration estimates the accelerometer and gyro offsets before the ball run. The
controller uses stock IMU and encoder signals on the 384-segment simulation
mesh. The report scores ball translation along the sonar heading and tracks
drift after braking.

```sh
/tmp/mbot-mjx/bin/python -m sim.mujoco.ball_course --turn right --trace --out /tmp/mbot-ball-course
```

In 12 fresh native replays with left and right turns, varied ball properties,
motor torque and sensor offsets, each ball traveled more than 1 m along the
sonar heading. Both tyres stayed supported. Each finished within 5° of its
90° heading target, drifted under 13 mm during the stopped window, and held
steady for at least 4.5 terminal seconds. The command records the measured
speed of each plateau and writes a pose trace when requested.
[Course checkpoint](../../docs/evidence/2026-12-17/stock-inflatable-course-policy.json) ·
[Course replays](../../docs/evidence/2026-12-17/stock-inflatable-course-replays.json)

### Continuous steering with alternating turns

Set `--turns` for repeated 90° turns during a single run. The controller
calibrates once and keeps its IMU, encoder, and motor history through every
turn and speed change. It alternates between 12 and 9 mm/s and brakes after
the last turn. The default 30 s stop window can be extended with
`--hold-seconds`. The trace records the measured ball position together
with the commanded route and heading.

```sh
/tmp/mbot-mjx/bin/python -m sim.mujoco.ball_course --diameter 600 --mass 1.45 \
  --turn left --turns 6 --dt .001 --trace --out /tmp/mbot-ball-endurance
```

In four native MuJoCo replays on the 600 mm ball, left-first and right-first
courses completed six turns and the final hold in 9 min 49 s. Both driven
tyres stayed supported. The ball rolled 5.80–5.97 m along the sonar heading,
and stayed within 12 cm of the timed reference throughout the run. The
final drift was at most 8.1 mm, with at least 29.8 s of steady balance.
The runs included changes to ball mass, friction, compliance, physics
timestep and the residual accelerometer offset.

With `--turns 12 --hold-seconds 120`, a nominal run completed 20 min 19 s
and rolled 11.52 m along the sonar heading. Peak timed path error was
3.6 cm and final-hold drift was 5.2 mm, with 119.9 s of steady balance.
The runs used simulated sensor readings with a fixed calibration offset.
[Continuous-course results](../../docs/evidence/2026-12-17/stock-inflatable-endurance-course.json)

Add `--pause-between-turns` to brake, balance in place, and resume the same
route between consecutive turns. The pause duration excludes the braking
and acceleration ramps. The IMU, encoder, and motor history stays live
through the pause and restart. The report records drift and terminal quiet
time for each pause and the final stop.

```sh
/tmp/mbot-mjx/bin/python -m sim.mujoco.ball_course --diameter 600 --mass 1.45 \
  --turn left --turns 3 --pause-between-turns 10 --trace --out /tmp/mbot-ball-pauses
```

Both turn directions completed the three-turn course with nominal simulated
IMU readings. The two 10 s pauses in each run ended with at least 9.88 s of
quiet balance and at most 2.3 mm of drift. The two driven tyres stayed
supported through all pauses, restarts, and the final 30 s hold.
[Pause and restart replays](../../docs/evidence/2026-12-18/stock-inflatable-course-pauses.json)

### Gyro bias during long runs

Before driving on the sphere, the controller subtracts the mean gyro reading
measured during the stationary flat-floor calibration. `--gyro-bias` injects
a constant body-frame offset in radians per second. Add
`--no-gyro-calibration` for the matched comparison with only the accelerometer
calibrated. A constant yaw offset accumulates in the heading estimate as the
robot moves, so its effect increases with the length of the course.

```sh
/tmp/mbot-mjx/bin/python -m sim.mujoco.ball_course --diameter 600 --mass 1.45 \
  --turn left --gyro-bias 0 0 .0008726646 --out /tmp/mbot-ball-gyro-bias
```

With a simulated 0.05°/s yaw offset, both single-turn runs finished within
0.3° of their target and held steady for at least 29.8 s after braking.
With the same offset and accelerometer-only calibration, both finished
roughly 8° off target. On a varied six-turn course with 0.075°/s yaw bias,
gyro calibration cut final heading error from 45.2° to 0.43° and peak timed
path error from 1.80 m to 5.5 cm. On the 20-minute, 12-turn course with the
0.05°/s offset, gyro calibration cut final heading error from 60.8° to 0.16°
and peak path error from 4.45 m to 3.6 cm. The ball drifted 1.3 mm during
the 120-second stop window and met the quiet criteria for the last 45.6 s.
The calibration was performed once before the run and corrects simulated
offsets that stay constant after calibration.
[Matched gyro-calibration replays](../../docs/evidence/2026-12-17/stock-inflatable-gyro-calibration.json)

### Seeded sensor noise on the course

`--imu-noise` takes tilt, gyro and accelerometer standard deviations in
degrees, rad/s and m/s². `--noise-seed` repeats the same independent errors
at the 200 Hz IMU cadence during the ball run. The same noise model is used
by the stationary push bench.

```sh
/tmp/mbot-mjx/bin/python -m sim.mujoco.ball_course --diameter 600 --mass 1.45 \
  --turn left --turns 6 --recover-turns --imu-noise .03 .003 .012 \
  --noise-seed 576529 --out /tmp/mbot-ball-noisy-course
```

The recorded six-turn run completed 9 min 49 s with both tyres supported.
It rolled 5.67 m along the sonar heading, with 12.5 cm peak timed route error
and 4.4 mm of drift after braking. The two shorter left and right courses
also completed. None of the three held the required continuous quiet window.
[Seeded course results](../../docs/evidence/2026-12-17/stock-inflatable-course-imu-noise.json)

### Recover from a lateral push while steering

On the 600 mm sphere, `--recover-turns` enables a brief corrective turn when
the simulated IMU detects a growing sideways lean. Steering returns gradually
to the original heading as balance recovers. The stock motor duty cap stays at
23%. Repeat `--sphere-push` to apply horizontal pulses at specified times.
Each pulse takes a start time and duration in seconds, then its two world-frame
force components in newtons. The replay logs when the recovery controller takes over.

```sh
/tmp/mbot-mjx/bin/python -m sim.mujoco.ball_course --diameter 600 --mass 1.45 \
  --turn left --recover-turns --sphere-push 32.816 .12 -.675 .913 \
  --out /tmp/mbot-ball-recovery
```

With recovery enabled, all 16 single-turn trials kept both tyres supported,
rolled more than 1 m along the sonar heading, stayed within 10 cm of the timed
route, finished within 5° of the target, and drifted under 2 cm after stopping.
Two matched baseline trials met those limits. Both six-turn trials
with one push per turn completed 9 min 49 s, rolled 5.73–5.77 m along the
sonar heading, and held steady for 29.8 s after braking. Peak timed path error
was 9.4–11.8 cm. Both matched baseline trials lost a tyre in the first turn.
The disturbances and sensor measurements were simulated.
[Lateral-push results](../../docs/evidence/2026-12-17/stock-inflatable-turn-recovery.json)

### Steering on other sphere sizes

Set `--diameter` in millimetres and `--mass` in kilograms to replay a
different ball. For a different diameter, setup fits the loaded tyre and
caster contacts and transfers the reference poses to that geometry. The
feedback gains come from the same checkpoint and live feedback uses the
simulated IMU and encoders.

```sh
/tmp/mbot-mjx/bin/python -m sim.mujoco.ball_course --turn right \
  --diameter 430 --mass .84 --dt .0005 --out /tmp/mbot-ball-430
```

The transferred controller passed all 18 courses across 430, 450 and
470 mm diameters and masses from 0.84 to 1.26 kg. It also passed 12 fresh
courses from 424 to 478 mm, including eight with a push during a turn or
after braking. Each of those 12 stayed supported, traveled 1.09–1.25 m
along the sonar heading, and drifted under 16 mm after braking.
[Size and push replays](../../docs/evidence/2026-12-17/stock-inflatable-course-size-replays.json)

## Batched JAX/MJX rollout pilot

The optional pilot runs the detailed stock model through MJX-JAX with the
raw-duty shield state on the same device as physics. It retains the voltage
lag, 1 ms duty slew and delayed commands. Each 50 Hz write runs 20 physics
ticks. Replays use identical native starts and commands to compare coast,
feedback, two-tire capture and chassis strike. These are rollout timings for
fixed commands. Training would additionally run inference, rewards, reset
sampling and policy updates.

The recorded throughput figures below used MuJoCo/MJX 3.14.0. The current
setup uses MuJoCo/MJX 4.2.0 with Python 3.13, JAX/JAXlib 0.10.0 and ROCm 7.14.1.
Create a fresh environment for the split 4.2 packages.

```sh
uv venv --python 3.13 /tmp/mbot-mjx
uv pip install --python /tmp/mbot-mjx/bin/python \
  'jax==0.10.0' 'jaxlib==0.10.0' 'mujoco==4.2.0' 'mujoco-mjx==4.2.0' \
  'trimesh==4.12.2' 'scipy==1.17.1'
uv pip install --python /tmp/mbot-mjx/bin/python \
  --index https://repo.amd.com/rocm/whl-multi-arch/ \
  'rocm[libraries,device-gfx1151]==7.14.1' \
  'jax-rocm7-plugin==0.10.0+rocm7.14.1' 'jax-rocm7-pjrt==0.10.0+rocm7.14.1'
JAX_PLATFORMS=rocm XLA_PYTHON_CLIENT_PREALLOCATE=false /tmp/mbot-mjx/bin/python \
  -m sim.mujoco.mjx_pilot --require-gpu --batch-sizes 4 128 \
  --out /tmp/mbot-mjx-results.json
```

The report separates compile time from warmed throughput and checks support
duration, peak pitch and first strike time. It also reports exact contact-mask
agreement and differences in planar position and wheel torque. MJX warns
about coplanar faces on several stock meshes. Evaluate contact-sensitive
policies against native MuJoCo before using this path as a training substitute.
See the [JAX AMD installation guide](https://docs.jax.dev/en/latest/installation.html#amd-gpu-linux)
and the [ROCm gfx1151 packaging guide](https://rocm.docs.amd.com/en/docs-7.14.1/install/rocm.html).

### Pilot measurements

| Replay workload | Parallel worlds | Controller transitions per second |
| --- | ---: | ---: |
| Native MuJoCo, 100 writes per world | 8 | 3,847 |
| MJX/ROCm, 100 writes per world | 128 | 319 |
| MJX/ROCm, short 10-write batches | 512 | 729 |

Both implementations retained the 1 kHz physics clock and 50 Hz writes.
The CPU count covers 9,600 writes in eight processes, with the original
environment's support scoring and without trace file output. The GPU timings
exclude compilation and transfer to the host. The short 512-world workload
ends before the strike and measures batch capacity rather than long-trajectory
contact behavior.

In the 100-write replays, longest support differed by at most 1 ms, and the
first chassis strike moved from 1.722 s to 1.719 s. In the strike replay,
only 49.45% of individual contact masks agreed, despite the close first
strike and peak pitch. Keep native MuJoCo as the training reference for
the detailed contact-based reward. [Raw timing and replay evidence](../../docs/evidence/2026-12-17/mjx-stock-locomotion.json)

## Parallel ball policy search

The optional MJX learner searches common and differential duty feedback with
a cross-entropy update. Each population member runs on the same initial states
in parallel. The simulator uses the B0 free sphere, stock collision meshes
and raw shield timing. The policy sees sampled ideal fused gravity, gyro and
quantized wheel encoders. It has no ball pose, tire loads or world position
input. It starts from the B2 gains for the registered diameters and keeps
the 23% duty cap.

Use the MJX environment documented above. The short smoke compiles the full
model and checks the training, checkpoint and native runner together.

```sh
JAX_PLATFORMS=rocm XLA_PYTHON_CLIENT_PREALLOCATE=false /tmp/mbot-mjx/bin/python \
  -m sim.mujoco.ball_learning --require-gpu --population 4 --generations 1 \
  --writes 3 --out /tmp/mbot-ball-smoke
```

For a longer search, increase the population, generations and writes.
Use `--diameter` (mm), `--mass` (kg) and `--inertia-factor` to choose
the sphere. The inertia factor is the moment of inertia divided by mass
times radius squared. Use `0.4` for a uniform solid sphere and
`0.6666666666666666` for a thin spherical shell. The default mass is 0.35 kg.
`policy.json` records the seed, sphere, weights and MJX hold per start after
each generation. The final candidate replays on native MuJoCo from rest and
from the four B2 held-out ±5° perturbations. Use `--resume` to seed another
population with saved weights. Add `--select-native` to also replay the
initializer and each distinct generation leader on the training starts at
`--replay-seconds`. Selection prioritizes how many starts complete the
requested replay, then the worst and mean support times, then the smaller
heading excursion. The checkpoint preserves both the selected and the
best MJX weights.

Use `--fast-solver` to cap each MJX solve at five iterations and twelve
line-search iterations while keeping the full collision model. This
option selects among the initializer and generation leaders using the
standard native MuJoCo solver. The checkpoint records the MJX budget
alongside the native replay results.

To evaluate an existing checkpoint on the
same sphere without training or using a GPU, run:

```sh
/tmp/mbot-mjx/bin/python -m sim.mujoco.ball_learning \
  --replay-only /tmp/mbot-ball-smoke/policy.json --replay-seconds 30 \
  --out /tmp/mbot-ball-replay
```

The native replay writes `replay.json` and checks loaded tire contact at
every millisecond. It records the heading change through complete revolutions
so a long balance run also shows whether the robot held its heading.

## Ball capture replays

The capture runner compares the learned balance policy, the learned pitch
correction, and motors off on the same sphere. Roll and pitch are release
offsets from the seated pose. `--inward-rate` sets an initial roll velocity
toward level. The runner matches the initial chassis and sphere velocities,
then integrates the two unconstrained bodies without any external input.

```sh
/tmp/mbot-mjx/bin/python -m sim.mujoco.ball_capture \
  --controller pitch --pitch -5 --seconds 60 --trace --out /tmp/mbot-pitch-capture
/tmp/mbot-mjx/bin/python -m sim.mujoco.ball_capture \
  --controller pitch --roll 0.31 --pitch -5.1 --seconds 60 --out /tmp/mbot-mixed-capture
/tmp/mbot-mjx/bin/python -m sim.mujoco.ball_capture \
  --roll 5 --inward-rate 6 --seconds 60 --out /tmp/mbot-moving-roll
/tmp/mbot-mjx/bin/python -m sim.mujoco.ball_capture \
  --roll 5 --out /tmp/mbot-static-roll
```

In the matched nominal replay the controller keeps support for 60 s with
6°/s of inward motion. The same tilt released at rest loses tire support
after about 1.34 s. The negative-pitch replay holds for 60 s after a
−5° release. The pitch correction runs during the first 2.8 s. A second
correction starts when the measured pitch enters the settling band and
fades out over three seconds. Settling also uses the measured roll rate,
wheel speed difference, and the product of roll and pitch error. Both
stages use the balance controller's sensor features and 23% duty cap.

On 24 matched native replays near −5° pitch with roll offsets up to 0.51°,
the controller kept tire support for 60 s in 22 cases, up from 14.
The cases used a 300 mm sphere, 1.43–1.47 kg mass, 0.67–0.75 tyre friction,
and 1 ms, 0.5 ms, or 0.25 ms physics steps. On another 15 releases, both
controllers held for 60 s in 13 cases and the shortest hold rose from
5.95 s to 11.72 s. The chassis can keep rotating during a supported replay.

[Pitch recovery checkpoint](../../docs/evidence/2026-12-17/stock-ball-pitch-recovery.json)

## Ball navigation replays

The navigation demonstrator uses the saved stock sensor-feedback balance
policy on a free 300 mm, 1.45 kg thin-shell sphere. It adds a learned planar
velocity estimate from simulated onboard IMU and encoder signals, and
modulates the two bounded motor duties as the chassis rotates. The `stop`
demo commands one metre along a single line. The `corner` demo turns the
requested floor direction by 90°, while the chassis continues rotating.

```sh
/tmp/mbot-mjx/bin/python -m sim.mujoco.ball_navigation stop --trace --out /tmp/mbot-ball-stop
/tmp/mbot-mjx/bin/python -m sim.mujoco.ball_navigation corner --out /tmp/mbot-ball-corner
```

`replay.json` includes the measured floor path, support loss, stopping
metrics and estimated endpoint. `--trace` also records 50 Hz model poses
for rendering. Use `--heading`, `--tilt ROLL PITCH` and `--imu-bias X Y Z`
to vary the commanded direction, release angle and simulated accelerometer
bias. The linked checkpoint records the simulation plant and learned weights.
The nominal stop replay kept both drive tires loaded for 65 s and finished
at (1.001, 0.031) m, with 0.021 m/s of residual speed. The corner replay
logged a 91.3° change in travel direction and ended in tire
liftoff at 36.347 s. Seven of eight stop replays with varied release tilt or
simulated accelerometer bias ended in tire liftoff.

[Navigation checkpoint](../../docs/evidence/2026-12-17/stock-ball-navigation-policy.json)

### Forward-facing ball course

A native MuJoCo experiment drives the free sphere with the mBot2 sonar
facing the direction of commanded travel. Its gain-scheduled controller uses
simulated IMU and quantized encoder measurements, with an ideal fused tilt
estimate and a 23% raw motor-duty cap. The simulator scores ball-center
translation, heading, support, and slip.

| Nominal 300 mm, 1.45 kg sphere replay | Measured result |
| --- | --- |
| In-place balance from level | 60 s of support with 1.7 mm maximum sphere drift. |
| Straight forward at 8 and 12.5 mm/s | Median cruise speeds of 7.9 and 12.5 mm/s in separate replays. Both replays finished with more than 4 s below the stop thresholds. |
| Forward turn and stop at 8 mm/s | 0.264 m of floor travel, an 88.5° heading change, and 4.1 s below the stop thresholds. Both drive tyres remained supported for 47.1 s. |
| Speed changes during a forward turn | All 20 attempted routes ended early due to tyre liftoff or chassis contact. |
| Reverse translation check | The ball center moved 1.59 m along the arc and finished 1.33 m from its start. The chassis moved 1.33 m net. Ball rotation accounted for 1.59 m of rolling distance. |

During a turn, the stop window requires the ball to stay below 20 mm/s and
the yaw rate below 4°/s, with heading within 5° of target. The measured
terminal ball speed was 0.25 mm/s in the forward render. The ball center
drifted by at most 0.26 mm in the sampled stop window.

The first speed-conditioned JAX/MJX search ran 144 worlds per generation on
one ROCm GPU. The first generation, including compilation, took 134 s. The
next took 39.7 s. Eight CPU workers running the initial candidates in native
MuJoCo took 10.3 s for the same batch size and horizon. The two solvers and
the actual supported durations differ. The early GPU leaders exceeded the
commanded straight heading by more than 100°.

[Forward turn-and-stop video](../../docs/evidence/2026-12-17/stock-ball-forward-course.mp4)
and [measurements](../../docs/evidence/2026-12-17/stock-ball-forward-course.json)
record this simulation increment.
