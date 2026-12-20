"""Host tests for the FP32 turn kernel used by motion.c and the Gazebo bench."""

import ctypes as C
import math
from pathlib import Path
import shutil
import subprocess
import sys

import pytest


class Turn(C.Structure):
    _fields_ = [("x", C.c_float), ("y", C.c_float), ("tracking", C.c_bool)]


@pytest.fixture(scope="module")
def native(tmp_path_factory):
    cc = shutil.which("cc") or shutil.which("gcc")
    if cc is None or sys.platform == "win32":
        pytest.skip("uses the POSIX C shared-library harness")
    repo = Path(__file__).resolve().parents[1]
    core = repo / "firmware/core"
    out = tmp_path_factory.mktemp("turn") / "turn.so"
    subprocess.run([cc, "-std=c11", "-O2", "-Wall", "-Wextra", "-Werror", "-fPIC", "-shared",
                    str(core / "turn_logic.c"), "-o", str(out), "-lm"], check=True, timeout=30)
    lib = C.CDLL(str(out))
    lib.openmbot_turn_step.restype = C.c_float
    lib.openmbot_turn_step.argtypes = [C.POINTER(Turn), C.c_float, C.c_float,
                                     C.POINTER(C.c_float), C.c_float, C.c_float, C.c_float]
    lib.openmbot_turn_bound.restype = C.c_float
    lib.openmbot_turn_bound.argtypes = [C.c_float] * 5
    return lib


def pose(roll=0.0, yaw=0.0):
    c, s = math.cos(roll / 2), math.sin(roll / 2)
    a, b = math.cos(yaw / 2), math.sin(yaw / 2)
    return (C.c_float * 4)(a * c, a * s, b * s, b * c)


def test_banked_body_y_and_z_rate_match_the_world_heading_rate(native):
    turn = Turn()
    roll, rate = math.radians(42), 1.6
    age = 0.025
    for i in range(400):  # wraps through +pi and -pi
        yaw = i * 0.01 * rate
        actual = native.openmbot_turn_step(C.byref(turn), rate, 0.01, pose(roll, yaw - age * rate),
                                         rate * math.sin(roll), rate * math.cos(roll), age)
        assert actual == pytest.approx(rate, abs=1e-4)


def test_heading_lag_adds_trim_and_invalid_pose_releases_it(native):
    turn = Turn()
    for _ in range(40):
        result = native.openmbot_turn_step(C.byref(turn), 1.0, 0.01, pose(), 0.0, 1.0, 0.0)
    assert 1.5 < result <= 1.82
    assert native.openmbot_turn_step(C.byref(turn), 1.0, 0.01, pose(), 0.0, 0.0, 0.08) == 1.0
    assert not turn.tracking
    assert native.openmbot_turn_step(C.byref(turn), 1.0, 0.01, pose(math.pi), 0.0, 0.0, 0.0) == 1.0
    assert not turn.tracking
    assert native.openmbot_turn_step(C.byref(turn), 0.0, 0.01, None, 0.0, 0.0, 0.0) == 0.0


def test_trim_preserves_the_watchdog_direction_band(native):
    half, minimum = 0.056, 0.069

    def sign(value):
        return 1 if value >= minimum - 1e-6 else -1 if value <= -minimum + 1e-6 else 0

    for v in (-0.22, -0.07, 0.0, 0.07, 0.22):
        for yaw in (-3.6, -1.0, 0.0, 1.0, 3.6):
            expected = [sign(v + s * half * yaw) for s in (-1, 1)]
            for trim in (-0.82, 0.0, 0.82):
                w = native.openmbot_turn_bound(v, yaw, yaw + trim, half, minimum)
                assert [sign(v + s * half * w) for s in (-1, 1)] == expected
