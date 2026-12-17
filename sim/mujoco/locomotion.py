"""Stock-floor support scoring, sampled observations and complete replay states."""
from dataclasses import dataclass
import math

import mujoco
import numpy as np

from sim.mujoco.balance_search import BalancePolicy
from sim.mujoco.drive import MotorPlant, ShieldDrive
from sim.mujoco.flip_env import ACTION_DT, PHYSICS_DT, STEPS_PER_ACTION
from sim.mujoco.robot_model import stock_model

# Prior 50 Hz feedback controller, fit on the detailed model before this screen.
# openmbot-mujoco-twin.EJx9UV/raw-flat/summary.json, episode 147.
FEEDBACK = BalancePolicy(
    .4725992561491821, .5329673051012991, .5, 4.548805214872723,
    7.455534664919573, .2052999573207251, .5444145237000594,
    .019613870914819878, .0305035459791404,
)
IMU_TICKS = 5
ENCODER_TICKS = STEPS_PER_ACTION
OBSERVATION_SIZE = 13
STATE = mujoco.mjtState.mjSTATE_INTEGRATION
LEFT_TIRE, RIGHT_TIRE, CASTER, CHASSIS = 1, 2, 4, 8
BOTH_TIRES = LEFT_TIRE | RIGHT_TIRE


@dataclass
class Snapshot:
    physics: np.ndarray
    drive: dict
    attitude: np.ndarray
    gyro: np.ndarray
    acceleration: np.ndarray
    last_velocity: np.ndarray
    encoder: np.ndarray
    encoder_rate: np.ndarray


class Locomotion:
    def __init__(self, plant=MotorPlant(), horizon=300, *, mode="raw", visuals=False):
        self.model = mujoco.MjModel.from_xml_string(*stock_model(PHYSICS_DT, visuals=visuals))
        self.data = mujoco.MjData(self.model)
        self.drive = ShieldDrive(plant, mode)
        self.horizon = horizon
        self.body_id = self.model.body("chassis").id
        self.floor = self.model.geom("floor").id
        self.caster = self.model.geom("caster_contact").id
        self.caster_radius = self.model.geom_size[self.caster, 0]
        self.support_geom = np.full(self.model.ngeom, CHASSIS, dtype=np.uint8)
        self.wheel_qpos = []
        self.wheel_qvel = []
        for side, mask in (("left", LEFT_TIRE), ("right", RIGHT_TIRE)):
            self.support_geom[self.model.geom(f"{side}_tread").id] = mask
            joint = self.model.joint(f"{side}_hinge")
            self.wheel_qpos.append(int(joint.qposadr[0]))
            self.wheel_qvel.append(int(joint.dofadr[0]))
        self.support_geom[self.caster] = CASTER
        self.wheel_qpos = slice(self.wheel_qpos[0], self.wheel_qpos[-1] + 1)
        self.wheel_qvel = slice(self.wheel_qvel[0], self.wheel_qvel[-1] + 1)
        self._reset_physics()
        self.upright = self.snapshot()
        self.reset()

    def _reset_physics(self):
        mujoco.mj_resetData(self.model, self.data)
        mujoco.mj_step(self.model, self.data, 200)
        mujoco.mj_forward(self.model, self.data)
        self.data.time = 0.
        self.drive.reset(self.data.qpos[self.wheel_qpos])
        self.last_velocity = self.data.qvel[:3].copy()
        self.encoder = self._encoder_reading()
        self.encoder_rate = np.zeros(2)
        self._sample_imu()

    def _sample_imu(self):
        rotation = self.data.xmat[self.body_id].reshape(3, 3)
        # Sampled ideal fused gravity direction and range-limited gyro/accelerometer.
        # The acceleration is finite-differenced at the axle, where linear qvel is defined.
        self.attitude = rotation[2].copy()
        self.gyro = np.clip(self.data.qvel[3:6], -8.72664626, 8.72664626)
        velocity = self.data.qvel[:3]
        acceleration = (velocity - self.last_velocity) / (IMU_TICKS * PHYSICS_DT)
        acceleration[2] += 9.81
        self.acceleration = np.clip(rotation.T @ acceleration, -39.24, 39.24)
        self.last_velocity = velocity.copy()

    def _encoder_reading(self):
        return np.rint(np.rad2deg(self.data.qpos[self.wheel_qpos]))

    def snapshot(self):
        physics = np.empty(mujoco.mj_stateSize(self.model, STATE))
        mujoco.mj_getState(self.model, self.data, physics, STATE)
        # Preserve calibrated plant configuration on the destination. The snapshot
        # includes every mutable drive field, including pending and applied PWM.
        fields = (
            "target", "duty", "torque", "voltage", "trim", "last_target", "last_encoder",
            "encoder_time", "tick_ms", "last_write_ms", "brake_until", "commands",
        )
        drive = {key: getattr(self.drive, key) for key in fields}
        drive = {key: value.copy() if isinstance(value, np.ndarray) else value
                 for key, value in drive.items()}
        return Snapshot(physics, drive, self.attitude.copy(), self.gyro.copy(),
                        self.acceleration.copy(), self.last_velocity.copy(),
                        self.encoder.copy(), self.encoder_rate.copy())

    def reset(self, rng=None, snapshot=None):
        state = self.upright if snapshot is None else snapshot
        mujoco.mj_resetData(self.model, self.data)
        mujoco.mj_setState(self.model, self.data, state.physics, STATE)
        for key, value in state.drive.items():
            setattr(self.drive, key, value.copy() if isinstance(value, np.ndarray) else value)
        for key in ("attitude", "gyro", "acceleration", "last_velocity", "encoder", "encoder_rate"):
            setattr(self, key, getattr(state, key).copy())
        if rng is not None and snapshot is None:
            # Small reproducible rest-state perturbations, with all supports at floor height.
            self.data.qpos[:2] += rng.uniform(-.002, .002, 2)
            self.data.qvel[:2] += rng.uniform(-.003, .003, 2)
            self.data.qvel[3:6] += rng.uniform(-.01, .01, 3)
        mujoco.mj_forward(self.model, self.data)
        self.origin = self.data.qpos[:2].copy()
        self.longest = self.current = self.ticks = self.writes = self.support_ticks = 0
        self.end_reason = None
        self.contact_bits = np.zeros(STEPS_PER_ACTION, dtype=np.uint8)
        self.contacts = self._contact_mask()
        self.previous_action = self.drive.target.copy()
        return self.observe(), self.info()

    def _contact_mask(self):
        bits = 0
        for contact in self.data.contact:
            if contact.efc_address < 0:
                continue
            if contact.geom1 == self.floor:
                bits |= int(self.support_geom[contact.geom2])
            elif contact.geom2 == self.floor:
                bits |= int(self.support_geom[contact.geom1])
        return bits

    def observe(self):
        return np.concatenate((
            self.attitude, self.gyro / 5., self.acceleration / 9.81,
            self.encoder_rate / 25., self.drive.duty,
        )).astype(np.float32)

    def info(self):
        return {
            "time_s": self.ticks * PHYSICS_DT,
            "longest_support_s": self.longest * PHYSICS_DT,
            "current_support_s": self.current * PHYSICS_DT,
            "support_ticks": self.support_ticks,
            "end_reason": self.end_reason,
            "travel_m": float(np.linalg.norm(self.data.qpos[:2] - self.origin)),
        }

    def _trace(self, requested, trace):
        parts = []
        for contact in self.data.contact:
            if self.floor not in contact.geom or contact.efc_address < 0:
                continue
            moving = contact.geom2 if contact.geom1 == self.floor else contact.geom1
            parts.append({
                "part": self.model.geom(int(moving)).name, "position_m": contact.pos.tolist(),
                "distance_m": float(contact.dist),
            })
        trace({
            "tick": self.ticks, "simulation_time_s": self.data.time,
            "requested": requested.tolist(),
            "duty": self.drive.duty.tolist(), "torque_nm": self.drive.torque.tolist(),
            "position_m": self.data.qpos[:3].tolist(), "quaternion_wxyz": self.data.qpos[3:7].tolist(),
            "velocity": self.data.qvel[:6].tolist(), "wheel_rad_s": self.data.qvel[self.wheel_qvel].tolist(),
            "contacts": parts, "contact_mask": self.contacts, "end_reason": self.end_reason,
        })

    def step(self, action, trace=None, *, stop_on_failure=True):
        requested = np.asarray(action, dtype=np.float64)
        if requested.shape != (2,) or not np.isfinite(requested).all():
            raise ValueError("Action must have exactly two finite wheel requests")
        limit = self.drive.duty_limit if self.drive.mode == "raw" else 1.
        requested = np.clip(requested, -limit, limit)
        self.drive.command(requested, self.data.qpos[self.wheel_qpos])
        reward = 0.
        self.support_ticks = 0
        self.contact_bits.fill(0)
        self.ticks_this_write = 0
        for tick in range(STEPS_PER_ACTION):
            self.data.ctrl[:] = self.drive.advance(self.data.qvel[self.wheel_qvel])
            mujoco.mj_step(self.model, self.data)
            mujoco.mj_fwdPosition(self.model, self.data)
            self.ticks += 1
            self.ticks_this_write = tick + 1
            self.contacts = self._contact_mask()
            self.contact_bits[tick] = self.contacts
            supported = self.contacts == BOTH_TIRES
            self.support_ticks += supported
            self.current = self.current + 1 if supported else 0
            self.longest = max(self.current, self.longest)
            if self.drive.tick_ms % IMU_TICKS == 0:
                self._sample_imu()
            if self.drive.tick_ms % ENCODER_TICKS == 0:
                encoder = self._encoder_reading()
                self.encoder_rate = np.deg2rad(encoder - self.encoder) / ACTION_DT
                self.encoder = encoder
            velocity = self.data.qvel
            speed_squared = velocity[0] ** 2 + velocity[1] ** 2 + velocity[2] ** 2
            angular_squared = velocity[3] ** 2 + velocity[4] ** 2 + velocity[5] ** 2
            clearance = self.data.geom_xpos[self.caster, 2] - self.caster_radius
            reward += (
                supported * (1. + min(self.current * PHYSICS_DT, 1.) + .3 * min(1., max(0., clearance / .025)))
                - .03 * angular_squared - .4 * speed_squared - .06 * float(self.drive.duty @ self.drive.duty)
            )
            if self.end_reason is None:
                up = self.data.xmat[self.body_id, 6:9]
                dx, dy = self.data.qpos[:2] - self.origin
                if self.contacts & CHASSIS:
                    self.end_reason = "chassis_strike"
                elif abs(math.atan2(up[1], up[2])) > math.pi / 4:
                    self.end_reason = "roll_limit"
                elif speed_squared > 1.:
                    self.end_reason = "speed_limit"
                elif dx*dx + dy*dy > 4.:
                    self.end_reason = "travel_limit"
            if trace is not None:
                self._trace(requested, trace)
            if self.end_reason is not None and stop_on_failure:
                break
        self.writes += 1
        terminated = self.end_reason is not None
        truncated = self.writes >= self.horizon
        if truncated and not terminated:
            self.end_reason = "horizon"
        change = requested - self.previous_action
        self.previous_action[:] = requested
        return (self.observe(), float(reward / STEPS_PER_ACTION - .04 * (change @ change)),
                terminated, truncated, self.info())


class FeedbackReplay:
    """The existing reverse / launch / catch control law for a frozen policy."""

    def __init__(self, policy=FEEDBACK):
        self.policy = policy
        self.caught = False

    def __call__(self, env):
        policy = self.policy
        rotation = env.data.xmat[env.body_id].reshape(3, 3)
        pitch = math.atan2(rotation[2, 0], rotation[2, 2])
        rate = -float(env.data.qvel[4])
        speed = float(rotation[:, 0] @ env.data.qvel[:3])
        if env.drive.tick_ms * PHYSICS_DT < policy.reverse_s:
            duty = -policy.reverse_duty
        elif not self.caught and pitch < math.radians(policy.catch_deg):
            duty = policy.launch_duty
        else:
            self.caught = True
            duty = (policy.feedforward + policy.pitch_gain * (math.radians(policy.target_deg) - pitch)
                    - policy.rate_gain * rate + policy.speed_gain * speed)
        return duty, duty


def generate_capture_corpus(env, policy=FEEDBACK, seed=261, count=64, *, per_replay=4, max_start_duty=1.):
    """Replay perturbed feedback starts and collect distinct action-boundary captures."""
    rng = np.random.default_rng(seed)
    captures = []
    for _ in range(160):
        env.reset(rng)
        replay = FeedbackReplay(policy)
        duty_scale = rng.uniform(.87, 1.15)
        trim = rng.uniform(-.01, .01, 2)
        episode = []
        for _ in range(min(env.horizon, 120)):
            action = np.asarray(replay(env)) * duty_scale + trim
            _, _, terminated, truncated, _ = env.step(action)
            if terminated or truncated:
                break
            if env.contacts == BOTH_TIRES and env.current >= STEPS_PER_ACTION:
                recent = np.arange(1, max(env.drive.delay) + 1)
                # Compare the actually pending ring slots. Older writes cannot
                # reach the actuators after capture.
                indices = (env.drive.tick_ms - recent) % len(env.drive.commands)
                pending = env.drive.commands[indices]
                maximum = max(np.abs(env.drive.target).max(), np.abs(env.drive.duty).max(),
                              np.abs(pending).max(initial=0.))
                if maximum <= max_start_duty:
                    episode.append(env.snapshot())
        if episode:
            rng.shuffle(episode)
            captures.extend(episode[:min(per_replay, count-len(captures))])
        if len(captures) == count:
            return captures
    raise RuntimeError(f"Only {len(captures)} valid capture states from feedback replays, need {count}")
