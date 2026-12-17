# mBot2 digital twin in MuJoCo

This fixture uses the STEP-refined canonical model for appearance and contacts.
The visible body and wheel meshes come from the ROS/web model generator and
share its axle frame. Ground contact uses separate convex profiles for the six
aluminium pieces, shield and CyberPi shells, crowned tire tread, and joystick.
Sonar and quad-colour contacts use their STEP envelopes. The caster is a free
ball joint. Render meshes carry neither inertia nor contact. The flat floor
and upright start are the same in every episode.

Install NumPy, MuJoCo, Trimesh and SciPy in the optional simulation environment.
Install Gymnasium for the RL adapter and ffmpeg for video export.

## Calibration and limits

| Model input | Evidence |
| --- | --- |
| 64.5 mm tire diameter, 114 mm physical track, 16 mm tires, component locations | STEP-derived geometry. The nominal odometry gains are separate. |
| 0.552 kg modeled total and full inertia tensor | Existing component mass estimates, combined at their axle-frame locations using the parallel-axis theorem. The six structural pieces use volume-weighted mass and the inertia of their convex mesh. The assembled center of mass has yet to be bench measured. |
| Independent motor gains and effective lag | Refitted to the first 20 paired packets of the physical v12 lifted-wheel trace at up to 23% duty. The last 10 samples in the same capture serve as a temporal check. |
| Per-wheel transport lag | Coarse 0/10 ms values from the original stand fit. |
| Raw shield watchdog | 150 ms modeled. The physical PWM cutoff brackets span roughly 140–163 ms across wheels. |
| High-duty response | The manufacturer lists 350 RPM unloaded at 7.4 V. The transition above 23% is interpolated to that prior. The 0.145 N·m drive and 0.115 N·m brake limits come from the Gazebo experiment profile. |
| Traction, contact compliance, coast damping | Estimated simulation parameters. Loaded torque, current, bounce, center of mass, and floor friction need physical measurements. |

[Motor data sheet](https://www.makeblock.com/products/180-optical-encoder-motor-for-mbot2)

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
