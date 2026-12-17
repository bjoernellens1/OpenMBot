"""Flat-floor MuJoCo dynamics for learning a motor-only mBot2 flip."""
from dataclasses import dataclass
import math
import xml.etree.ElementTree as ET

import mujoco
import numpy as np

from openmbot.model import mbot2_spec as spec
from sim.gazebo import mass


PHYSICS_DT = .001
ACTION_DT = .020
STEPS_PER_ACTION = round(ACTION_DT / PHYSICS_DT)
OBSERVATION_SIZE = 14


@dataclass(frozen=True)
class MotorPlant:
    """Measured low-duty speed scale and modeled torque and coast terms."""
    free_speed_rpm: float = 214.15
    stall_torque_nm: float = .145
    brake_torque_nm: float = .115
    torque_rise_s: float = .014
    coast_damping: float = .008
    duty_limit: float = 1.0

    def __post_init__(self):
        positive = (self.free_speed_rpm, self.stall_torque_nm, self.brake_torque_nm, self.torque_rise_s)
        if not all(math.isfinite(x) and x > 0 for x in positive):
            raise ValueError("Motor speed, torque and response time must be positive and finite")
        if not math.isfinite(self.coast_damping) or self.coast_damping < 0 or not 0 < self.duty_limit <= 1:
            raise ValueError("Motor damping must be nonnegative and duty must be in (0, 1]")


def _node(parent, tag, **attrs):
    return ET.SubElement(parent, tag, {
        name: " ".join(str(x) for x in value) if isinstance(value, tuple) else str(value)
        for name, value in attrs.items()
    })


def stock_mjcf():
    """Build the stock rigid geometry from the shared Gazebo model."""
    root = ET.Element("mujoco", model="OpenMBot flat flip")
    _node(root, "compiler", angle="radian", inertiafromgeom="false")
    _node(root, "option", timestep=PHYSICS_DT, integrator="implicitfast")
    defaults = _node(root, "default")
    _node(defaults, "geom", contype=2, conaffinity=1, condim=3, solref=(.006, 1.0))
    world = _node(root, "worldbody")
    _node(world, "light", pos=(0, 0, 2.5), dir=(0, 0, -1), diffuse=(.7, .7, .7))
    _node(world, "geom", name="floor", type="plane", size=(10, 10, .1),
          contype=1, conaffinity=2, friction=(.86, .004, .0001), rgba=(.26, .29, .31, 1))
    radius = spec.WHEEL_RADIUS_M
    body = _node(world, "body", name="chassis", pos=(0, 0, radius + .00005))
    _node(body, "freejoint", name="floating_base")
    body_mass, center, inertia = mass.chassis_properties()
    moments = tuple(inertia[key] for key in ("ixx", "iyy", "izz", "ixy", "ixz", "iyz"))
    _node(body, "inertial", pos=center, mass=body_mass, fullinertia=moments)
    for name, size, x, height in mass.CHASSIS_COLLISIONS:
        _node(body, "geom", name=name, type="box", size=tuple(v/2 for v in size),
              pos=(x, 0, height-radius), friction=(.55, .004, .0001),
              rgba=(.08, .42, .69, 1) if name in ("deck", "rear_bracket") else (.27, .33, .38, 1))

    width = spec.WHEEL_WIDTH_M
    spin = .5 * mass.WHEEL_MASS_KG * (radius**2 + .6 * spec.WHEEL["bore_r"]**2)
    cross = .5 * spin + mass.WHEEL_MASS_KG * width**2 / 12
    motors = _node(root, "actuator")
    for side, sign in (("left", 1), ("right", -1)):
        wheel = _node(body, "body", name=f"{side}_wheel", pos=(0, sign*spec.HALF_TRACK_M, 0))
        _node(wheel, "inertial", pos=(0, 0, 0), mass=mass.WHEEL_MASS_KG, diaginertia=(cross, spin, cross))
        _node(wheel, "joint", name=f"{side}_hinge", type="hinge", axis=(0, 1, 0), damping=.0001)
        _node(wheel, "geom", name=f"{side}_tread", type="cylinder", size=(radius, width/2),
              euler=(math.pi/2, 0, 0), friction=(.86, .004, .0001), rgba=(.1, .1, .12, 1))
        _node(motors, "motor", name=f"{side}_motor", joint=f"{side}_hinge")
    caster_radius = spec.CASTER_RADIUS_M
    caster = _node(body, "body", name="caster", pos=(spec.CASTER_X_M, 0, caster_radius-radius))
    caster_spin = .4*mass.CASTER_MASS_KG*caster_radius**2
    _node(caster, "inertial", pos=(0, 0, 0), mass=mass.CASTER_MASS_KG,
          diaginertia=(caster_spin, caster_spin, caster_spin))
    _node(caster, "joint", name="caster_ball", type="ball", damping=.00001)
    _node(caster, "geom", name="caster_contact", type="sphere", size=caster_radius,
          friction=(.5, .001, .0001), rgba=(.52, .56, .59, 1))
    return ET.tostring(root, encoding="unicode")


class FlipEnv:
    """Headless environment accepting only two signed wheel duty requests."""

    def __init__(self, plant=MotorPlant(), horizon=250):
        if not isinstance(horizon, int) or horizon <= 0:
            raise ValueError("The episode horizon must be a positive number of actions")
        self.plant = plant
        self.horizon = horizon
        self.model = mujoco.MjModel.from_xml_string(stock_mjcf())
        self.data = mujoco.MjData(self.model)
        self.body_id = self.model.body("chassis").id
        self.floor_id = self.model.geom("floor").id
        self.roof_id = self.model.geom("electronics").id
        self.wheel_rates = [self.model.joint(f"{side}_hinge").dofadr[0] for side in ("left", "right")]
        self.duty = np.zeros(2)
        self.torque = np.zeros(2)
        self._velocity = np.zeros(6)
        self._free_speed = plant.free_speed_rpm * math.tau / 60
        self._torque_gain = -math.expm1(-PHYSICS_DT / plant.torque_rise_s)
        self.reset()

    def reset(self):
        mujoco.mj_resetData(self.model, self.data)
        self.duty.fill(0)
        self.torque.fill(0)
        # Settle the modeled tires and caster on the floor with unpowered wheels.
        mujoco.mj_step(self.model, self.data, 200)
        self.data.time = 0.0
        self.count = 0
        self._inverted_run = 0
        self._roof_run = 0
        self._inverted = False
        self._roof_landed = False
        self._lowest_up = min(1., self.up_z)
        return self.observe(), self.info()

    @property
    def up_z(self):
        return float(self.data.xmat[self.body_id, 8])

    def _local_velocity(self):
        mujoco.mj_objectVelocity(self.model, self.data, mujoco.mjtObj.mjOBJ_BODY,
                                 self.body_id, self._velocity, 1)
        return self._velocity

    def observe(self):
        up_in_body = self.data.xmat[self.body_id, 6:9]
        return np.concatenate((
            up_in_body, self._local_velocity(), self.data.qvel[self.wheel_rates],
            self.duty, (self.count/self.horizon,),
        )).astype(np.float32)

    def info(self):
        return {
            "time_s": self.data.time,
            "up_z": self.up_z,
            "peak_tilt_deg": math.degrees(math.acos(max(-1., min(1., self._lowest_up)))),
            "inverted": bool(self._inverted),
            "roof_landed": bool(self._roof_landed),
            "displacement_m": float(np.linalg.norm(self.data.qpos[:2])),
            "applied_duty": self.duty.tolist(),
            "torque_nm": self.torque.tolist(),
        }

    def _observe_flip(self):
        up = self.up_z
        self._lowest_up = min(self._lowest_up, up)
        self._inverted_run = self._inverted_run + 1 if up < -.98 else 0
        self._inverted |= self._inverted_run >= 20
        roof_ground = up < -.98 and any(
            {contact.geom1, contact.geom2} == {self.floor_id, self.roof_id}
            for contact in self.data.contact
        )
        velocity = self._local_velocity()
        still = roof_ground and np.linalg.norm(velocity[:3]) < .5 and np.linalg.norm(velocity[3:]) < .08
        self._roof_run = self._roof_run + 1 if still else 0
        self._roof_landed |= self._roof_run >= 200

    def step(self, action):
        target = np.asarray(action, dtype=np.float64)
        if target.shape != (2,) or not np.isfinite(target).all():
            raise ValueError("Action must have exactly two finite wheel duty requests")
        target = np.clip(target, -self.plant.duty_limit, self.plant.duty_limit)
        previous_up = self._lowest_up
        was_inverted, was_landed = self._inverted, self._roof_landed
        for _ in range(STEPS_PER_ACTION):
            # Match the shield's 5 percentage point/ms duty slew. On zero duty,
            # keep only the chosen coast damping rather than running a speed hold.
            self.duty += np.clip(target-self.duty, -.05, .05)
            speed = self.data.qvel[self.wheel_rates]
            request = self.plant.stall_torque_nm * (self.duty - speed/self._free_speed)
            limit = np.where(request*speed < 0, self.plant.brake_torque_nm, self.plant.stall_torque_nm)
            self.torque += self._torque_gain * (np.clip(request,-limit,limit)-self.torque)
            coast = np.clip(-self.plant.coast_damping*speed,-self.plant.brake_torque_nm,self.plant.brake_torque_nm)
            self.torque[self.duty == 0] = coast[self.duty == 0]
            self.data.ctrl[:] = self.torque
            mujoco.mj_step(self.model, self.data)
            # Refresh post-step geometry and collision detection without another integration.
            mujoco.mj_fwdPosition(self.model, self.data)
            self._observe_flip()
        self.count += 1
        reward = (
            6.0*(previous_up - self._lowest_up)
            + 10.0*(self._inverted and not was_inverted)
            + 20.0*(self._roof_landed and not was_landed)
            - .004*float(target @ target)/self.horizon
        )
        return self.observe(), reward, bool(self._roof_landed), self.count >= self.horizon, self.info()


def make_gym_env(**kwargs):
    """Provide Gymnasium spaces and seeding when the optional adapter is installed."""
    import gymnasium as gym

    class GymFlipEnv(gym.Env):
        def __init__(self):
            self.sim = FlipEnv(**kwargs)
            self.action_space = gym.spaces.Box(-1, 1, shape=(2,), dtype=np.float32)
            self.observation_space = gym.spaces.Box(-np.inf, np.inf, shape=(OBSERVATION_SIZE,), dtype=np.float32)

        def reset(self, *, seed=None, options=None):
            super().reset(seed=seed)
            return self.sim.reset()

        def step(self, action):
            return self.sim.step(action)

    return GymFlipEnv()
