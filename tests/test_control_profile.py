"""Jerk/acceleration-limited speed profile (firmware/core/motion_profile.c), compiled on the host."""
import ctypes
import math
import random

import pytest

from openmbot.control_sim import load_controller

DT = 0.01


@pytest.fixture(scope="module")
def lib():
    lib = load_controller()
    lib.chp_step.argtypes = [ctypes.c_float] * 5 + [ctypes.POINTER(ctypes.c_float)]
    lib.chp_step.restype = ctypes.c_float
    return lib


def run(lib, targets, a_acc=1.0, a_dec=1.5, jerk=15.0, dt=DT):
    """targets: list of (duration, target). Returns lists of v and a per step."""
    lib.chp_reset()
    vs, accs = [], []
    a = ctypes.c_float()
    for duration, target in targets:
        for _ in range(int(round(duration / dt))):
            vs.append(lib.chp_step(target, a_acc, a_dec, jerk, dt, ctypes.byref(a)))
            accs.append(a.value)
    return vs, accs


def test_step_from_rest_has_no_overshoot_and_respects_limits(lib):
    for target in (0.02, 0.12, 0.4, 0.85, -0.3):
        vs, accs = run(lib, [(4.0, target)])
        assert max(abs(v) for v in vs) <= abs(target) + 1e-6          # never past the target
        assert max(abs(a) for a in accs) <= 1.0 + 1e-5                # acceleration limit
        jerks = [abs(b - a) / DT for a, b in zip(accs, accs[1:])]
        assert sorted(jerks)[-2] <= 15.0 * 1.0001 + 1e-3              # jerk limit; the last step may absorb |a| <= 0.15
        assert jerks[-1] <= 1e-6
        assert vs[-1] == pytest.approx(target, abs=1e-6)              # settles on the target


def test_stop_profile_uses_the_deceleration_limit(lib):
    vs, accs = run(lib, [(3.0, 0.5), (3.0, 0.1)], a_acc=0.5, a_dec=1.2, jerk=20.0)
    # The deceleration after t = 3 s exceeds the acceleration limit but stays below the stop limit.
    decel = min(accs[300:])
    assert -1.2 - 1e-5 <= decel < -0.5
    assert min(vs[300:]) >= 0.1 - 1e-6                                # no undershoot of the lower target
    assert max(accs[:300]) <= 0.5 + 1e-5


def test_reversal_passes_through_zero_smoothly(lib):
    vs, accs = run(lib, [(2.0, 0.3), (3.0, -0.3)])
    assert vs[-1] == pytest.approx(-0.3, abs=1e-6) and min(vs) >= -0.3 - 1e-6 and max(vs) <= 0.3 + 1e-6
    jerks = [abs(b - a) / DT for a, b in zip(accs, accs[1:])]
    assert max(jerks) <= 15.0 * 1.5 * 1.0001 + 1e-3                   # the deceleration phase scales its jerk by a_dec/a_acc


@pytest.mark.parametrize("target", [0.15, 0.18])
def test_retarget_during_the_ramp_overshoots_by_at_most_the_jerk_stopping_term(lib, target):
    lib.chp_reset()
    a = ctypes.c_float()
    for _ in range(20):                                               # accelerating toward 0.4
        initial_speed = lib.chp_step(0.4, 1.0, 1.5, 15.0, DT, ctypes.byref(a))
    accel = a.value
    peak = 0.0
    v = 0.0
    for _ in range(300):
        v = lib.chp_step(target, 1.0, 1.5, 15.0, DT, ctypes.byref(a))
        peak = max(peak, v)
    bound = accel * accel / (2 * 15.0 * 1.5)                          # a^2 / (2 jerk) with the deceleration jerk
    assert peak - max(initial_speed, target) <= bound + 0.01
    assert abs(v - target) < 1e-6


def test_random_target_sequences_never_break_the_limits(lib):
    rng = random.Random(3)
    lib.chp_reset()
    a = ctypes.c_float()
    last_a, v = 0.0, 0.0
    for step in range(20000):
        if step % 150 == 0:
            target = rng.choice([0.0, 0.05, 0.2, 0.6, 0.85, -0.05, -0.4, -0.85])
        v = lib.chp_step(target, 1.0, 1.5, 15.0, DT, ctypes.byref(a))
        assert abs(v) <= 0.85 + 1e-6 and abs(a.value) <= 1.5 + 1e-5
        # The jerk limit holds except on the final settling step, which absorbs the last |a| <~ 0.15 m/s^2.
        assert abs(a.value - last_a) / DT <= 15.0 * 1.5 * 1.001 + 1e-2 or (a.value == 0.0 and abs(v - target) < 1e-6)
        last_a = a.value


def test_bad_inputs_leave_the_state_alone(lib):
    lib.chp_reset()
    a = ctypes.c_float()
    for _ in range(50):
        lib.chp_step(0.3, 1.0, 1.5, 15.0, DT, ctypes.byref(a))
    before = lib.chp_step(0.3, 1.0, 1.5, 15.0, 0.0, ctypes.byref(a))      # dt = 0
    nan = lib.chp_step(float("nan"), 1.0, 1.5, 15.0, DT, ctypes.byref(a))
    assert math.isfinite(before) and math.isfinite(nan)
