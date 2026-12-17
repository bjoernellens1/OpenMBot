"""Flat-floor MuJoCo dynamics for learning a motor-only mBot2 flip."""
import math

import mujoco
import numpy as np

from sim.mujoco.drive import MotorPlant, ShieldDrive
from sim.mujoco.robot_model import ROOF_GEOMS, stock_model


PHYSICS_DT = .001
ACTION_DT = .020
STEPS_PER_ACTION = round(ACTION_DT / PHYSICS_DT)
OBSERVATION_SIZE = 14


class FlipEnv:
    """Headless environment accepting only two signed wheel duty requests."""

    def __init__(self, plant=MotorPlant(), horizon=250, *, visuals=False, mode="raw"):
        if not isinstance(horizon, int) or horizon <= 0:
            raise ValueError("The episode horizon must be a positive number of actions")
        self.plant = plant
        self.horizon = horizon
        self.model = mujoco.MjModel.from_xml_string(*stock_model(PHYSICS_DT, visuals=visuals))
        self.data = mujoco.MjData(self.model)
        self.body_id = self.model.body("chassis").id
        self.floor_id = self.model.geom("floor").id
        self.roof_ids = {self.model.geom(name).id for name in ROOF_GEOMS}
        self.wheel_rates = [self.model.joint(f"{side}_hinge").dofadr[0] for side in ("left", "right")]
        self.wheel_angles = [self.model.joint(f"{side}_hinge").qposadr[0] for side in ("left", "right")]
        self.drive = ShieldDrive(plant, mode)
        self._velocity = np.zeros(6)
        self.reset()

    @property
    def duty(self):
        return self.drive.duty

    @property
    def torque(self):
        return self.drive.torque

    def reset(self):
        mujoco.mj_resetData(self.model, self.data)
        # Settle the modeled tires and caster on the floor with unpowered wheels.
        mujoco.mj_step(self.model, self.data, 200)
        self.data.time = 0.0
        self.drive.reset(self.data.qpos[self.wheel_angles])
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
            self.floor_id in contact.geom and any(geom in self.roof_ids for geom in contact.geom)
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
        limit = self.plant.duty_limit if self.drive.mode == "raw" else 1.0
        target = np.clip(target, -limit, limit)
        self.drive.command(target, self.data.qpos[self.wheel_angles])
        previous_up = self._lowest_up
        was_inverted, was_landed = self._inverted, self._roof_landed
        for _ in range(STEPS_PER_ACTION):
            self.data.ctrl[:] = self.drive.advance(self.data.qvel[self.wheel_rates])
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
