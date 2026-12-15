"""Closed-loop simulation of the motion controller against a realistic motor model.

The firmware controller (firmware/core/control_logic.c, motion_profile.c, control_params.c) is compiled
unchanged for the host through tests/control_host.c and driven tick by tick against `MotorModelRobot`, which wraps
the deterministic differential-drive `openmbot.sim.Robot` (pose integration, walls) and adds what the real
mBot2 shows: a shield speed loop with lag, dead time, scale error and a minimum speed, 1 degree encoder
quantisation with jittered device timestamps, a gyro with bias and noise, wheel mismatch and a slope.
sim_arena.py and sim.py are not modified.
"""

from __future__ import annotations

import ctypes
import math
import pathlib
import random
import shutil
import subprocess
import tempfile
from collections import deque
from dataclasses import dataclass, field

import numpy as np

from .control_id import Trace
from .sim import Robot, Room

ROOT = pathlib.Path(__file__).resolve().parents[1]
CORE = ROOT / "firmware/core"
RPM_TO_DEG_S = 6.0
NOMINAL_RADIUS_M = 0.0325      # legacy conversion of motion.c (control_logic.h CTL_NOMINAL_*)
NOMINAL_HALF_TRACK_M = 0.056
TICK_S = 0.01                  # control task period


@dataclass(frozen=True)
class WheelModel:
    """One wheel of the shield's own speed loop, in encoder rpm per commanded rpm."""
    gain: float = 0.90         # steady-state ratio measured / commanded (observed: ~10 % low)
    tau_s: float = 0.12        # first-order time constant (observed: speed ramps over 0.2-0.3 s)
    dead_s: float = 0.06       # dead time incl. link latency
    min_rpm: float = 4.0       # commanded |rpm| below this does not move the wheel
    rate_up: float = 400.0     # rpm/s slew limit of the shield
    rate_down: float = 600.0


@dataclass(frozen=True)
class RobotModel:
    left: WheelModel = field(default_factory=WheelModel)
    right: WheelModel = field(default_factory=lambda: WheelModel(gain=0.90 * 0.95, tau_s=0.13, dead_s=0.07))
    radius_m: float = 0.0319           # true geometry (measured)
    half_track_m: float = 0.053
    gyro_bias_rps: float = 0.003
    gyro_noise_rps: float = 0.002
    gyro_bias_residual_rps: float = 0.0004   # what the estimator's bias estimate misses
    slope_droop_mps: float = 0.0       # speed lost per unit sin(pitch) (gravity load)
    seed: int = 7


def _wheel_dynamics(model: WheelModel, y: float, cmd: float, dt: float) -> float:
    target = model.gain * cmd if abs(cmd) >= model.min_rpm else 0.0
    rate = (target - y) / model.tau_s
    limit = model.rate_up if (rate * y > 0.0 or y == 0.0) else model.rate_down   # speeding up / slowing down
    return y + max(-limit, min(limit, rate)) * dt


class MotorModelRobot:
    """Plant: wheel commands in rpm (what the shield receives), encoders / gyro / pose out."""

    SUBSTEP_S = 0.0025

    def __init__(self, model: RobotModel | None = None, terrain=None):
        self.model = model or RobotModel()
        self.terrain = terrain or (lambda x: 0.0)   # pitch (rad, nose up) as a function of x
        self.rng = random.Random(self.model.seed)
        self._robot = Robot(room=Room(-20.0, 20.0, -20.0, 20.0))
        self.t = 0.0
        self.y = [0.0, 0.0]                  # wheel rotation speed, rpm (encoder, body-forward)
        self.angle = [0.0, 0.0]              # degrees
        self._queue = [deque(), deque()]     # (time, cmd rpm) pending behind the dead time
        self._applied = [0.0, 0.0]
        self.cmd = [0.0, 0.0]
        self.yaw_meas = 0.0                  # fused yaw (gyro integral), rad
        self.w_gyro = 0.0
        self.next_sample = [0.0, 0.5 * 0.02]
        self.samples: list[list[tuple[float, int]]] = [[], []]
        self.truth_v = 0.0
        self.truth_w = 0.0

    # --- state of the body ---------------------------------------------------------------------------
    @property
    def x(self):
        return self._robot._x

    @property
    def yaw(self):
        return self._robot._yaw

    @property
    def y_pos(self):
        return self._robot._y

    @property
    def pitch(self):
        return self.terrain(self.x)

    def set_command(self, left_rpm: float, right_rpm: float):
        self.cmd = [left_rpm, right_rpm]

    def advance(self, duration_s: float):
        end = self.t + duration_s
        m = self.model
        wheels = (m.left, m.right)
        dt = self.SUBSTEP_S
        while self.t < end - 1e-12:
            step = min(dt, end - self.t)
            for i in (0, 1):
                self._queue[i].append((self.t, self.cmd[i]))
                while self._queue[i] and self._queue[i][0][0] <= self.t - wheels[i].dead_s:
                    self._applied[i] = self._queue[i].popleft()[1]
                cmd = self._applied[i]
                droop = m.slope_droop_mps * math.sin(self.pitch) / m.radius_m * 9.549296585513720
                if droop and abs(cmd) >= wheels[i].min_rpm:
                    cmd_eff = cmd - droop / wheels[i].gain
                else:
                    cmd_eff = cmd
                self.y[i] = _wheel_dynamics(wheels[i], self.y[i], cmd_eff, step)
                self.angle[i] += self.y[i] * RPM_TO_DEG_S * step
            omega = [yi * 0.10471975511965977 for yi in self.y]   # rad/s
            v = 0.5 * m.radius_m * (omega[0] + omega[1])
            w = m.radius_m * (omega[1] - omega[0]) / (2 * m.half_track_m)
            self.truth_v, self.truth_w = v, w
            self._robot.command_velocity(v, w, step)
            self._robot.advance(step)
            self.w_gyro = w + m.gyro_bias_rps + self.rng.gauss(0, m.gyro_noise_rps)
            self.yaw_meas += (self.w_gyro - m.gyro_bias_rps + m.gyro_bias_residual_rps) * step
            self.t += step
            for i in (0, 1):
                while self.t >= self.next_sample[i]:
                    stamp = self.next_sample[i] + self.rng.uniform(-0.002, 0.002)
                    self.samples[i].append((stamp, int(math.floor(self.angle[i]))))
                    self.next_sample[i] += 0.02

    def take_samples(self):
        out, self.samples = self.samples, [[], []]
        return out


# --- the firmware controller on the host --------------------------------------------------------------------
_LIB = None


def load_controller():
    global _LIB
    if _LIB is not None:
        return _LIB
    cc = shutil.which("cc") or shutil.which("gcc")
    if cc is None:
        raise RuntimeError("a host C compiler is needed to run the firmware controller in the simulator")
    out = pathlib.Path(tempfile.mkdtemp(prefix="openmbot-ctl-")) / "control_host.so"
    subprocess.run([cc, "-O2", "-std=gnu11", "-Wall", "-Wextra", "-shared", "-fPIC", "-I", str(CORE), "-o", str(out),
                    str(ROOT / "tests/control_host.c"), str(CORE / "control_logic.c"),
                    str(CORE / "motion_profile.c"), str(CORE / "control_params.c"), "-lm"], check=True)
    lib = ctypes.CDLL(str(out))
    lib.ch_param_set.argtypes = [ctypes.c_char_p, ctypes.c_float]
    lib.ch_param_get.argtypes = [ctypes.c_char_p]
    lib.ch_param_get.restype = ctypes.c_float
    lib.ch_push.argtypes = [ctypes.c_uint, ctypes.c_int64, ctypes.c_int32]
    lib.ch_step.argtypes = ([ctypes.c_float, ctypes.c_int, ctypes.c_float, ctypes.c_float, ctypes.c_int,
                             ctypes.c_float, ctypes.c_float, ctypes.c_int, ctypes.c_float, ctypes.c_int,
                             ctypes.c_float, ctypes.c_float, ctypes.c_int, ctypes.POINTER(ctypes.c_float)])
    lib.ch_bench.argtypes = [ctypes.c_int]
    lib.ch_bench.restype = ctypes.c_double
    _LIB = lib
    return lib


class FirmwareController:
    """The C controller: parameters by name (the same table as PARAM_SET), tick by tick."""

    def __init__(self, params: dict | None = None):
        self.lib = load_controller()
        self.lib.ch_init()
        for name, value in (params or {}).items():
            self.set(name, value)
        self._out = (ctypes.c_float * 16)()

    def set(self, name: str, value: float):
        if not self.lib.ch_param_set(name.encode(), float(value)):
            raise ValueError(f"parameter {name}={value} refused by the firmware table")

    def get(self, name: str) -> float:
        return float(self.lib.ch_param_get(name.encode()))

    def push(self, wheel: int, t_s: float, deg: int):
        self.lib.ch_push(wheel, int(round(t_s * 1e6)), deg)

    def step(self, vt, wt, *, active=True, dt=TICK_S, w_meas=0.0, yaw=0.0, w_valid=True, v_meas=0.0, v_valid=False,
             pitch=0.0, roll=0.0, att_valid=False, inhibit=False):
        self.lib.ch_update_speeds()
        self.lib.ch_step(dt, active, vt, wt, w_valid, w_meas, yaw, v_valid, v_meas, att_valid, pitch, roll,
                         inhibit, self._out)
        o = list(self._out)
        return dict(left_rpm=o[0], right_rpm=o[1], v_out=o[2], w_out=o[3], v_prof=o[4], w_prof=o[5], limited=bool(o[6]),
                    v_left=o[7], v_right=o[8], v_wheel=o[9], w_wheel=o[10], tip=o[11], slope_ff=o[12],
                    iw=o[13], w_corr=o[14], v_corr=o[15])

    def reset(self):
        self.lib.ch_reset()


# --- scenarios and traces -----------------------------------------------------------------------------------
def run_segments(segments, *, model: RobotModel | None = None, controller: FirmwareController | None = None,
                 terrain=None, link_latency_s: float = 0.025) -> Trace:
    """Drive `segments` = [(duration_s, v, w), ...] through the simulated plant (v == w == 0 drops the lease, as
    the robot does). With `controller` the C controller maps the setpoint to wheel rpm every 10 ms, otherwise
    the legacy nominal conversion is used (the firmware before the controller)."""
    plant = MotorModelRobot(model, terrain)
    c = {k: [] for k in ("tw", "ld", "rd", "tp", "x", "y", "yaw", "tg", "g", "tc", "cv", "cw", "tr", "rl", "rr",
                         "tt", "tx", "ty", "tyaw", "tv", "tomega", "tpitch", "ta")}
    pending = deque()
    cur, active = (0.0, 0.0), False
    t_end = sum(d for d, _, _ in segments)
    bounds, edge = [], 0.0
    for d, v, w in segments:
        edge += d
        bounds.append((edge, v, w))
    next_cmd = next_stream = next_gyro = 0.0
    est = [0.0, 0.0, 0.0]            # estimator pose: x, y (nominal wheel geometry), yaw = fused gyro yaw
    last_deg = [0.0, 0.0]
    last_v_wheel, v_ok = 0.0, False
    deg_offset = [0, 0]
    while plant.t < t_end - 1e-9:
        v_set = w_set = 0.0
        for edge, v, w in bounds:
            if plant.t < edge - 1e-9:
                v_set, w_set = v, w
                break
        if plant.t >= next_cmd - 1e-9:
            next_cmd += 0.05
            c["tc"].append(plant.t); c["cv"].append(v_set); c["cw"].append(w_set)
            pending.append((plant.t + link_latency_s, v_set, w_set))
        while pending and pending[0][0] <= plant.t + 1e-9:
            _, vv, ww = pending.popleft()
            cur = (vv, ww)
            active = not (vv == 0.0 and ww == 0.0)
        samples = plant.take_samples()
        w_rate = plant.w_gyro - plant.model.gyro_bias_rps
        if controller is not None:
            for wheel, items in enumerate(samples):
                for stamp, deg in items:
                    controller.push(wheel, stamp, deg)
            out = controller.step(cur[0], cur[1], active=active, w_meas=w_rate, yaw=plant.yaw_meas,
                                  v_meas=last_v_wheel, v_valid=v_ok, pitch=plant.pitch, att_valid=True)
            last_v_wheel, v_ok = out["v_wheel"], True
            plant.set_command(out["left_rpm"], out["right_rpm"])
            c["tr"].append(plant.t); c["rl"].append(out["left_rpm"]); c["rr"].append(out["right_rpm"])
        elif active:
            vl, vr = cur[0] - cur[1] * NOMINAL_HALF_TRACK_M, cur[0] + cur[1] * NOMINAL_HALF_TRACK_M
            plant.set_command(vl / NOMINAL_RADIUS_M * 9.549296585513720, vr / NOMINAL_RADIUS_M * 9.549296585513720)
        else:
            plant.set_command(0.0, 0.0)
        prev_yaw_meas = plant.yaw_meas
        plant.advance(TICK_S)
        # estimator pose: nominal wheel geometry, yaw from the gyro
        dl = (math.floor(plant.angle[0]) - last_deg[0]) * math.pi / 180 * NOMINAL_RADIUS_M
        dr = (math.floor(plant.angle[1]) - last_deg[1]) * math.pi / 180 * NOMINAL_RADIUS_M
        last_deg = [math.floor(plant.angle[0]), math.floor(plant.angle[1])]
        mid = 0.5 * (prev_yaw_meas + plant.yaw_meas)
        est[0] += 0.5 * (dl + dr) * math.cos(mid)
        est[1] += 0.5 * (dl + dr) * math.sin(mid)
        est[2] = plant.yaw_meas
        c["tt"].append(plant.t); c["tx"].append(plant.x); c["ty"].append(plant.y_pos); c["tyaw"].append(plant.yaw)
        c["tv"].append(plant.truth_v); c["tomega"].append(plant.truth_w); c["tpitch"].append(plant.pitch)
        c["ta"].append((plant.angle[0], plant.angle[1]))
        if plant.t >= next_stream - 1e-9:
            next_stream += 0.05
            c["tw"].append(plant.t)
            c["tp"].append(plant.t); c["x"].append(est[0]); c["y"].append(est[1]); c["yaw"].append(est[2])
        if plant.t >= next_gyro - 1e-9:
            next_gyro += 0.02
            c["tg"].append(plant.t); c["g"].append(w_rate)
    a = lambda k: np.array(c[k], dtype=float)
    # Encoder stream: device stamps jitter by +-2 ms around the 20 Hz grid; the angle belongs to the stamp.
    rng = random.Random(model.seed + 1 if model else 8)
    t_wheel = a("tw") + np.array([rng.uniform(-0.002, 0.002) for _ in c["tw"]])
    ang = np.array(c["ta"]).reshape(-1, 2)
    t_wheel = np.clip(t_wheel, a("tt")[0], a("tt")[-1])
    ld = np.floor(np.interp(t_wheel, a("tt"), ang[:, 0]))
    rd = np.floor(np.interp(t_wheel, a("tt"), ang[:, 1]))
    return Trace(t_wheel, ld, rd, a("tp"), a("x"), a("y"), a("yaw"), a("tg"), a("g"), a("tc"), a("cv"),
                 a("cw"), a("tr") if controller else None, a("rl") if controller else None,
                 a("rr") if controller else None, a("tt"), a("tx"), a("ty"), a("tyaw"), a("tv"), a("tomega"),
                 a("tpitch"))
