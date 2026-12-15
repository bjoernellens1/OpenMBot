"""Edge-guard scenarios on top of ArenaRobot (docs/EDGE.md): a robot drives along +x towards a floor feature
(table edge, dark tape, carpet, ramp, bump) and a guard (the host-compiled firmware/core/edge_logic.c, wrapped
by tests/test_edge.py) sees what the device sees: the quad colour sensor (held values, 10 Hz class latency),
the fused pitch / pitch rate (6D pose, 200 Hz, delayed by the attitude window) and the accelerometer, all with
noise. The shield lag between a stop decision and the wheels slowing is modelled (default 0.25 s).

Geometry (mbot2_spec, metres, robot x is the axle): colour sensor +0.082, caster +0.063. The robot is
supported by the wheels (axle) and the caster; it tips over a table edge once the axle passes it. Margins are
reported positive = the part stopped before the edge:
    axle margin   = edge - axle        (the safety margin: the wheels carry the robot)
    caster margin = edge - (axle + 0.063)
    sensor margin = edge - (axle + 0.082)

The guard is any object with `step(now_us, **inputs) -> event` (0 none, 1 pre, 2 at, 3 free fall) and
`forward_blocked() -> bool`; see `tests/test_edge.py` (EdgeGuard) for the ctypes wrapper.
"""

from collections import deque
from dataclasses import dataclass, field
import math
import random

from .model import mbot2_spec
from .sim import Room
from .sim_arena import ArenaRobot

SENSOR_X_M = mbot2_spec.QUAD_X
CASTER_X_M = mbot2_spec.CASTER_X_M
SPOT_Y_M = tuple(mbot2_spec.QUAD_SPOT_Y)
LEVEL_FLOOR = 70.0          # a typical floor reading in 7-bit counts (hardware unverified, docs/EDGE.md)
LEVEL_NOSURF = 0.6          # mean reading with no surface below the spots
LEVEL_NOISE = 1.2           # counts, one sigma
SHIELD_LAG_S = 0.25         # stop decision -> wheels start to slow (measured 0.2 - 0.3 s)
DECEL_MPS2 = 6.0            # wheel deceleration once the lag has elapsed
COLOR_PERIOD_S = 0.10       # module sampling / on-change period
COLOR_UART_S = 0.004        # the pushed frame reaches the core
TICK_S = 0.010              # control tick of the guard
SAMPLE_S = 0.005            # world step (200 Hz IMU)
POSE_DELAY_S = 0.025        # the attitude window
PITCH_NOISE_RAD = math.radians(0.15)
RATE_NOISE_RPS = math.radians(0.6)
ACCEL_NOISE_G = 0.015
DEG = math.pi / 180.0

EVENTS = {0: "none", 1: "pre", 2: "at", 3: "fall"}


def _smooth(u):
    u = min(max(u, 0.0), 1.0)
    return u * u * (3.0 - 2.0 * u)


def _pulse(x, start, rise, hold, fall, amp):
    return amp * (_smooth((x - start) / rise) - _smooth((x - start - rise - hold) / fall))


@dataclass
class Scenario:
    """A floor along +x. `level(px, py)` is the reflected level under a spot at world (px, py);
    `shape(axle_x)` gives (pitch_rad, free_fall) of the chassis for the axle position; `edge_x` is the table
    edge (the axle passing it means the robot tips)."""

    name: str
    level: object
    shape: object
    edge_x: float = None
    color_ok: bool = True
    end_x: float = 0.7           # stop the run when the axle gets here (no edge)
    should_stop: bool = False
    tips: bool = False           # the axle passing edge_x tips the robot over (the run ends: it fell)


def table_edge(x_edge=0.0, angle_deg=0.0, color_ok=True):
    slope = math.tan(angle_deg * DEG)

    def level(px, py):
        return LEVEL_FLOOR if px < x_edge + slope * py else LEVEL_NOSURF

    def shape(ax):
        caster = ax + CASTER_X_M - x_edge
        pitch = -10.0 * DEG * _smooth(caster / 0.012)
        fall = ax > x_edge
        if fall:
            pitch -= 35.0 * DEG * _smooth((ax - x_edge) / 0.03)
        return pitch, fall

    return Scenario("table_edge" if color_ok else "table_edge_blind", level, shape, edge_x=x_edge,
                    color_ok=color_ok, should_stop=True, tips=True)


def tape(x0=0.0, width=0.02, dark=0.12):
    def level(px, py):
        return LEVEL_FLOOR * dark if x0 <= px < x0 + width else LEVEL_FLOOR

    return Scenario(f"tape_{int(width * 1000)}mm", level, lambda ax: (0.0, False))


def floor_change(x0=0.0, factor=0.55):
    return Scenario(f"floor_change_{int(factor * 100)}", lambda px, py: LEVEL_FLOOR * (factor if px >= x0 else 1.0),
                    lambda ax: (0.0, False))


def ramp(angle_deg=-5.0, x0=0.0, length=0.15):
    """Slope change at the axle position x0 (the chassis pitch follows the support points over `length`)."""
    return Scenario(f"ramp_{angle_deg:+.0f}deg", lambda px, py: LEVEL_FLOOR * (0.97 if px >= x0 else 1.0),
                    lambda ax: (angle_deg * DEG * _smooth((ax - x0) / length), False))


def bump(height=0.005, length=0.015, x0=0.0):
    """A ridge across the path: the caster rides over it (nose up), then the wheels (nose down)."""
    tilt = math.atan(height / CASTER_X_M)
    climb = math.sqrt(2.0 * mbot2_spec.WHEEL_RADIUS_M * height)

    def shape(ax):
        return (_pulse(ax + CASTER_X_M, x0, 0.01, length, 0.01, tilt)
                - _pulse(ax, x0, climb, length, climb, tilt)), False

    return Scenario(f"bump_{height * 1000:.0f}mm", lambda px, py: LEVEL_FLOOR, shape)


def freefall(x0=0.0):
    """Lifted off and dropped with the floor reading unchanged: only the accelerometer sees it."""
    return Scenario("freefall", lambda px, py: LEVEL_FLOOR, lambda ax: (0.0, ax > x0), edge_x=x0, should_stop=True)


@dataclass
class Result:
    scenario: str
    speed_mps: float
    lag_s: float
    stopped: bool = False         # the guard fired and the robot came to rest
    event: str = "none"
    fell: bool = False            # the axle passed the edge
    axle_margin_m: float = None
    caster_margin_m: float = None
    sensor_margin_m: float = None
    detect_s: float = None        # edge at the sensor -> guard event
    event_t_s: float = None
    final_x_m: float = None
    latch_after: bool = False
    events: list = field(default_factory=list)

    @property
    def false_stop(self):
        return self.stopped and self.event != "none"


class EdgeRun:
    """One run: robot driving at `speed` from x = -0.6 towards the feature."""

    def __init__(self, scenario, guard, speed, *, lag_s=SHIELD_LAG_S, color_period_s=COLOR_PERIOD_S,
                 seed=1, color_phase=0.0, start_x=-0.6):
        self.scn, self.guard, self.speed, self.lag = scenario, guard, speed, lag_s
        self.rng = random.Random(seed)
        self.period, self.phase = color_period_s, color_phase
        self.arena = ArenaRobot(room=Room(-6.0, 6.0, -4.0, 4.0), boxes=(), sonar_noise=False)
        self.arena._x = start_x
        self.v_act = 0.0
        self.v_cmd = speed
        self.cmd_queue = deque()      # (effective time, commanded v)
        self.t = 0.0
        self.driving = True
        self.color = [0] * 4
        self.color_pending = deque()  # (arrival time, values)
        self.next_color = color_phase * color_period_s
        self.pitch_hist = deque([0.0] * 6, maxlen=6)
        self.pitch_prev = 0.0
        self.sensor_cross_t = None

    def _axle(self):
        return self.arena.pose[0]

    def _sample_color(self):
        ax, ay, yaw = self.arena.pose
        out = []
        for side in SPOT_Y_M:
            px = ax + SENSOR_X_M * math.cos(yaw) - side * math.sin(yaw)
            py = ay + SENSOR_X_M * math.sin(yaw) + side * math.cos(yaw)
            level = self.scn.level(px, py) + self.rng.gauss(0.0, LEVEL_NOISE)
            out.append(int(min(127, max(0, round(level)))))
        return out

    def run(self, *, max_s=14.0, reverse_after=False):
        res = Result(self.scn.name, self.speed, self.lag)
        guard = self.guard
        tick_due, stop_t = 0.0, None
        pitch_filtered, rate = 0.0, 0.0
        while self.t < max_s:
            # Colour module: sample on its period, deliver after the UART time (held values in between).
            if self.t >= self.next_color:
                self.color_pending.append((self.t + COLOR_UART_S, self._sample_color()))
                self.next_color += self.period
            while self.color_pending and self.color_pending[0][0] <= self.t:
                self.color = self.color_pending.popleft()[1]
            # Wheels: the commanded speed reaches them after the shield lag, then a limited deceleration.
            while self.cmd_queue and self.cmd_queue[0][0] <= self.t:
                self.v_cmd = self.cmd_queue.popleft()[1]
            dv = DECEL_MPS2 * SAMPLE_S
            if self.v_act > self.v_cmd:
                self.v_act = max(self.v_cmd, self.v_act - dv)
            elif self.v_act < self.v_cmd:
                self.v_act = min(self.v_cmd, self.v_act + 3 * dv)
            self.arena.command_velocity(self.v_act, 0.0, SAMPLE_S)
            self.arena.advance(SAMPLE_S)
            self.t += SAMPLE_S
            ax = self._axle()
            if self.scn.edge_x is not None and self.sensor_cross_t is None and ax + SENSOR_X_M >= self.scn.edge_x:
                self.sensor_cross_t = self.t
            # Pose: chassis shape, published with the attitude window delay and noise.
            pitch, fall = self.scn.shape(ax)
            self.pitch_hist.append(pitch)
            delayed = self.pitch_hist[0]
            measured = delayed + self.rng.gauss(0.0, PITCH_NOISE_RAD)
            rate = (self.pitch_hist[-1] - self.pitch_hist[-2]) / SAMPLE_S + self.rng.gauss(0.0, RATE_NOISE_RPS)
            accel = (0.2 if fall else 1.0 + 0.4 * abs(rate) * 0.01) + self.rng.gauss(0.0, ACCEL_NOISE_G)
            if self.scn.tips and ax > self.scn.edge_x + 0.01:
                # The axle is over the edge: the robot tips. Free-fall run ends here.
                res.fell = True
                break
            if self.t >= tick_due:
                tick_due += TICK_S
                event = guard.step(int(self.t * 1e6), color_valid=self.scn.color_ok, color=self.color,
                                   pose_valid=True, pitch=measured, rate=rate, accel_valid=True, accel=accel,
                                   v_valid=True, v=self.v_act, driving=self.driving,
                                   cmd_linear=self.v_cmd if self.driving else 0.0)
                if event and self.driving and stop_t is None and (event == 3 or self.v_cmd > 0.0):
                    stop_t = self.t
                    self.driving = False
                    self.cmd_queue.append((self.t + self.lag, 0.0))
                    res.event = EVENTS[event]
                    res.event_t_s = self.t
                    if self.sensor_cross_t is not None:
                        res.detect_s = self.t - self.sensor_cross_t
            if stop_t is None and ax >= self.scn.end_x:
                break
            if stop_t is not None and self.v_act == 0.0 and self.t > stop_t + self.lag + 0.1:
                res.stopped = True
                break
        ax = self._axle()
        res.final_x_m = ax
        res.latch_after = guard.forward_blocked()
        if stop_t is not None and self.v_act == 0.0:
            res.stopped = True
        if self.scn.edge_x is not None:
            res.axle_margin_m = self.scn.edge_x - ax
            res.caster_margin_m = self.scn.edge_x - (ax + CASTER_X_M)
            res.sensor_margin_m = self.scn.edge_x - (ax + SENSOR_X_M)
            res.fell = res.fell or ax > self.scn.edge_x
        return res


def reverse_and_retry(guard, run, *, back_m=0.08, speed=0.1):
    """After a stop: forward must be refused while reverse is allowed; drive back until the latch clears and check
    that forward is accepted again. Returns (forward_refused, reverse_ok, cleared_after_m, forward_ok_after)."""
    refused = guard.forward_blocked()
    t = run.t
    x0 = run._axle()
    ax = x0
    cleared_m = None
    while ax > x0 - back_m - 0.05 and t < run.t + 6.0:
        t += TICK_S
        ax -= speed * TICK_S
        run.arena._x = ax
        guard.step(int(t * 1e6), color_valid=True, color=[int(min(127, max(0, round(
            run.scn.level(ax + SENSOR_X_M, side) + run.rng.gauss(0.0, LEVEL_NOISE)))))
            for side in SPOT_Y_M], pose_valid=True, pitch=0.0, rate=0.0, accel_valid=True, accel=1.0,
            v_valid=True, v=-speed, driving=True, cmd_linear=-speed)
        if cleared_m is None and not guard.forward_blocked():
            cleared_m = x0 - ax
    return refused, True, cleared_m, not guard.forward_blocked()
