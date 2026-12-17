# MuJoCo motor-only flip

The flat-floor fixture uses the existing mBot2 mass, collision envelopes, drive
wheels and spherical caster from the Gazebo model. The robot starts level and
settled on a single plane. There is no ramp, initial push, body actuator, or
change to the stock scene during an episode.

Install NumPy and MuJoCo in a simulation environment. The SDK and ordinary host
tests need neither a MuJoCo install nor a Gymnasium install.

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

The two actions are signed duty fractions. They are latched at 50 Hz, slew at
five percentage points per millisecond, and drive the wheel joints through a
bounded torque and back-EMF model at 1 kHz. The nominal calibration uses the
214.15 rpm effective scale from lifted low-duty tests, with 0.145 N·m modeled
stall torque and 0.115 N·m modeled opposite torque. Full simulated duty
extrapolates beyond the physical 23% measurements. Duty and zero-duty damping
are explicit experiment parameters.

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
also requires 200 ms of contact through the electronics envelope with linear
speed below 0.08 m/s and angular speed below 0.5 rad/s.

### Train a two-wheel balance policy

```sh
python3 -m sim.mujoco.balance_search --out /tmp/mbot-wheelie --seed 2027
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
