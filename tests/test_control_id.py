"""System identification (openmbot/control_id.py) on the simulator's motor model: known parameters in, fitted out."""
import math

import numpy as np
import pytest

from openmbot import control_id as cid
from openmbot.control_sim import RobotModel, WheelModel, run_segments

LINK_AND_TICK_S = 0.025 + 0.005   # setpoint link latency and control tick of the simulation, part of the fitted dead time


@pytest.fixture(scope="module")
def recorded():
    model = RobotModel(
        left=WheelModel(gain=0.93, tau_s=0.17, dead_s=0.04, min_rpm=6.0, rate_up=260.0, rate_down=330.0),
        right=WheelModel(gain=0.84, tau_s=0.09, dead_s=0.05, min_rpm=6.0, rate_up=300.0, rate_down=420.0),
        radius_m=0.0321, half_track_m=0.0517, seed=3)
    plan = cid.make_plan("floor")
    trace = run_segments(cid.plan_setpoints(plan), model=model)
    s = [s for s in plan if s.role == "straight"][0]
    a, b = s.t0 + 0.4, s.t0 + s.duration + 1.0
    ia, ib = (int(np.searchsorted(trace.t_truth, v)) for v in (a, b))
    tape = math.hypot(trace.truth_x[ib] - trace.truth_x[ia], trace.truth_y[ib] - trace.truth_y[ia])
    return model, plan, trace, tape


def test_wheel_model_is_recovered_within_5_percent(recorded):
    model, plan, trace, tape = recorded
    ident = cid.identify(trace, plan, tape_m=tape)
    for fit, truth in ((ident.left, model.left), (ident.right, model.right)):
        assert fit.gain == pytest.approx(truth.gain, rel=0.05)
        assert fit.tau_s == pytest.approx(truth.tau_s, rel=0.05)
        assert abs(fit.dead_s - (truth.dead_s + LINK_AND_TICK_S)) < 0.012          # dead time incl. the link
        assert fit.min_rpm == pytest.approx(truth.min_rpm, abs=1.0)
        assert fit.rate_up == pytest.approx(truth.rate_up, rel=0.15)
        assert fit.rate_down == pytest.approx(truth.rate_down, rel=0.15)
        assert fit.rmse_deg < 2.0                                                # quantisation is 0.29 deg rms


def test_body_calibration_from_tape_and_gyro(recorded):
    model, plan, trace, tape = recorded
    body = cid.identify(trace, plan, tape_m=tape).body
    assert body.radius_m == pytest.approx(model.radius_m, rel=0.01)
    assert body.half_track_m == pytest.approx(model.half_track_m, rel=0.01)
    assert len(body.turns) == 4 and body.slip_turn_std < 0.01      # no slip simulated: the four turns agree


def test_no_tape_leaves_the_radius_alone(recorded):
    _, plan, trace, _ = recorded
    ident = cid.identify(trace, plan, tape_m=None)
    assert ident.body.radius_m is None and "CTL_RADIUS_M" not in ident.to_params()
    assert any("tape" in note for note in ident.notes)


def test_parameters_map_onto_the_firmware_table(recorded):
    model, plan, trace, tape = recorded
    params = cid.identify(trace, plan, tape_m=tape).to_params()
    from openmbot.control_sim import FirmwareController
    controller = FirmwareController()
    for name, value in params.items():
        controller.set(name, value)            # every fitted value passes the firmware's own range checks
    assert params["CTL_GAIN_L"] == pytest.approx(0.93, rel=0.05) and params["CTL_GAIN_R"] == pytest.approx(0.84, rel=0.05)


def test_stand_plan_is_wheel_only(recorded):
    model, _, _, _ = recorded
    plan = cid.make_plan("stand")
    assert not any(s.role in ("turn", "straight") for s in plan)
    trace = run_segments(cid.plan_setpoints(plan), model=model)
    ident = cid.identify(trace, plan)
    assert ident.left.gain == pytest.approx(0.93, rel=0.05)
    assert ident.body.radius_m is None and ident.body.half_track_m is None


def test_slip_is_reported_from_the_gyro_against_the_wheels():
    model = RobotModel(seed=5)
    plan = cid.make_plan("floor")
    trace = run_segments(cid.plan_setpoints(plan), model=model)
    # Make the gyro see 10 % less rotation than the wheels on one of the turns: slip on that turn only.
    turn = [s for s in plan if s.role == "turn"][1]
    m = (trace.t_pose > turn.t0 + 0.4) & (trace.t_pose < turn.t0 + turn.duration + 1.2)
    yaw = trace.yaw.copy()
    first = np.nonzero(m)[0][0]
    yaw[first:] -= 0.0
    yaw[m] = yaw[first] + 0.9 * (yaw[m] - yaw[first])
    yaw[np.nonzero(m)[0][-1] + 1:] += yaw[np.nonzero(m)[0][-1]] - trace.yaw[np.nonzero(m)[0][-1]]
    trace.yaw = yaw
    body = cid.identify(trace, plan, tape_m=None).body
    assert body.slip_turn_std > 0.02


def test_slope_droop_fit_and_jitter_report():
    assert cid.fit_slope_droop(0.12, 0.09, math.radians(7)) == pytest.approx(0.03 / math.sin(math.radians(7)))
    t = np.arange(0, 3, 0.02)
    deg = np.floor(215.0 * t + 0.3)
    report = cid.jitter_report(t, deg, 5)
    assert report["ls_cv"] < report["two_sample_cv"]
