"""Before/after evaluation of the motion controller in the simulator (docs/CONTROL.md "Validation").

`before` is the firmware as it was: legacy nominal wheel conversion, no profile, no loops. `after` is the C
controller with the identified parameters. Metrics come from the ground truth of the simulated plant; the
fused-pose variants are what a hardware recording can reproduce.
"""

from __future__ import annotations

import math

import numpy as np

from . import control_id as cid
from .control_sim import FirmwareController, RobotModel, run_segments


def _speed_signal(trace):
    return trace.t_truth, trace.truth_v


def scenario_step(model, controller, v=0.12):
    segs = [(1.0, 0.0, 0.0), (3.0, v, 0.0)]
    tr = run_segments(segs, model=model, controller=controller)
    m = cid.step_metrics(*_speed_signal(tr), 1.0, v, 4.0)
    return m, tr


def scenario_step_down(model, controller, v=0.24):
    segs = [(1.0, 0.0, 0.0), (2.0, v, 0.0), (2.0, v / 2, 0.0)]
    tr = run_segments(segs, model=model, controller=controller)
    # y0 is the speed actually reached before the step down, so a speed-scale error does not count twice.
    y0 = float(np.mean(tr.truth_v[(tr.t_truth > 2.5) & (tr.t_truth < 3.0)]))
    m = cid.step_metrics(*_speed_signal(tr), 3.0, v / 2, 5.0, y0=y0)
    return m, tr


def scenario_straight(model, controller, distance=2.0, v=0.2):
    segs = [(0.5, 0.0, 0.0), (distance / v + 1.5, v, 0.0)]
    tr = run_segments(segs, model=model, controller=controller)
    return cid.straight_metrics(tr, distance), cid.fused_straight_metrics(tr, distance), tr


def scenario_turn(model, controller, rate=1.0, angle=2 * math.pi):
    dur = angle / rate
    segs = [(0.5, 0.0, 0.0), (dur, 0.0, rate), (1.5, 0.0, 0.0)]
    tr = run_segments(segs, model=model, controller=controller)
    return cid.turn_metrics(tr, angle, 0.4, 0.5 + dur + 1.5), tr


def _ramp_terrain(deg, start_x=0.2):
    pitch = math.radians(deg)
    return lambda x: pitch if x >= start_x else 0.0


def scenario_slope(model, controller, deg=7.0, v=0.12):
    """Constant command up a ramp: speed on the slope against the flat speed (both from the ground truth)."""
    segs = [(0.3, 0.0, 0.0), (5.0, v, 0.0)]
    flat = run_segments(segs, model=model, controller=controller)
    ramp = run_segments(segs, model=model, controller=controller, terrain=_ramp_terrain(deg))
    sel = lambda tr: float(np.mean(tr.truth_v[(tr.t_truth > 3.5) & (tr.t_truth < 5.3)]))
    return {"flat_mps": sel(flat), "slope_mps": sel(ramp), "pitch_deg": deg,
            "error_pct": (sel(ramp) / v - 1.0) * 100.0}


def identify_slope_k(model, params, deg=7.0, v=0.12):
    """CTL_SLOPE_K from one flat and one sloped constant-command run with the slope feedforward off."""
    base = dict(params, CTL_SLOPE_K=0.0)
    m = scenario_slope(model, FirmwareController(base), deg, v)
    return cid.fit_slope_droop(m["flat_mps"], m["slope_mps"], math.radians(deg))


def evaluate(model: RobotModel, params: dict | None):
    """All scenarios; params None = the legacy controller (before)."""
    def controller():
        if params is None:
            return None
        return FirmwareController(params)
    out = {}
    m, _ = scenario_step(model, controller())
    out["step_0.12"] = m.__dict__
    m, _ = scenario_step_down(model, controller())
    out["step_down_0.24_to_0.12"] = m.__dict__
    truth, fused, _ = scenario_straight(model, controller())
    out["straight_2m"] = {"truth": truth, "fused": fused}
    out["turn_360"], _ = scenario_turn(model, controller())
    if params is not None:
        out["slope_7deg"] = scenario_slope(model, controller())
    return out


def tune_in_simulator(model: RobotModel | None = None, *, mode: str = "floor", with_slope: bool = False):
    """Record the plan on the plain (legacy) controller, identify, apply, evaluate."""
    model = model or RobotModel()
    plan = cid.make_plan(mode)
    trace = run_segments(cid.plan_setpoints(plan), model=model, controller=None)
    tape = None
    straight = [s for s in plan if s.role == "straight"]
    if straight:
        s = straight[0]
        a, b = s.t0 + 0.4, s.t0 + s.duration + 1.0
        ia, ib = (int(np.searchsorted(trace.t_truth, v)) for v in (a, b))
        tape = float(math.hypot(trace.truth_x[ib] - trace.truth_x[ia], trace.truth_y[ib] - trace.truth_y[ia]))
    ident = cid.identify(trace, plan, tape_m=tape)
    params = ident.to_params()
    if model.slope_droop_mps > 0 or with_slope:
        ident.slope_k = identify_slope_k(model, params)
        params = ident.to_params()
    return {"plan": plan, "trace": trace, "tape_m": tape, "identification": ident, "params": params,
            "before": evaluate(model, None), "after": evaluate(model, params)}
