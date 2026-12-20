"""Host C99 compilation, parity, safety, and budget tests for firmware/core/ball_policy_fp32.c.

Runs in standard Linux Host tests CI with zero optional ML/MuJoCo dependencies.
"""

import ctypes
import math
import pathlib
import random
import shutil
import subprocess
import sys
import tempfile

import pytest

ROOT = pathlib.Path(__file__).resolve().parents[1]
CORE = ROOT / "firmware/core"
CC = shutil.which("cc") or shutil.which("gcc")

OBS_DIM = 11
PHASE_DIM = 3
MAX_HISTORY = 10
MAX_INPUT = MAX_HISTORY * OBS_DIM + PHASE_DIM
MAX_HIDDEN = 24
STOCK_DUTY_CAP = 0.23
BUDGET_PARAM_BYTES = 16384
BUDGET_RAM_BYTES = 8192


class BallPolicyObs(ctypes.Structure):
    _fields_ = [
        ("roll_rad", ctypes.c_float),
        ("pitch_rad", ctypes.c_float),
        ("roll_rate_rad_s", ctypes.c_float),
        ("pitch_rate_rad_s", ctypes.c_float),
        ("yaw_rate_rad_s", ctypes.c_float),
        ("az_centered_mps2", ctypes.c_float),
        ("wheel_mean_rad_s", ctypes.c_float),
        ("wheel_diff_rad_s", ctypes.c_float),
        ("wheel_accel_rad_s2", ctypes.c_float),
        ("prev_common_duty", ctypes.c_float),
        ("prev_diff_duty", ctypes.c_float),
    ]


class BallPolicyModel(ctypes.Structure):
    _fields_ = [
        ("history_len", ctypes.c_uint16),
        ("hidden_dim", ctypes.c_uint16),
        ("use_phase_features", ctypes.c_uint8),
        ("duty_cap", ctypes.c_float),
        ("w1", ctypes.POINTER(ctypes.c_float)),
        ("b1", ctypes.POINTER(ctypes.c_float)),
        ("w2", ctypes.POINTER(ctypes.c_float)),
        ("b2", ctypes.POINTER(ctypes.c_float)),
    ]


class BallPolicyState(ctypes.Structure):
    _fields_ = [
        ("ring", (ctypes.c_float * OBS_DIM) * MAX_HISTORY),
        ("input_scratch", ctypes.c_float * MAX_INPUT),
        ("hidden_scratch", ctypes.c_float * MAX_HIDDEN),
        ("last_az", ctypes.c_float),
        ("az_rms_ema", ctypes.c_float),
        ("contact_ema", ctypes.c_float),
        ("head", ctypes.c_uint16),
        ("filled", ctypes.c_uint16),
    ]


@pytest.fixture(scope="module")
def lib():
    if CC is None:
        pytest.skip("no C compiler")
    if sys.platform == "win32":
        pytest.skip("uses POSIX shared library and clock_gettime host harness")
    out = pathlib.Path(tempfile.mkdtemp()) / "ball_policy.so"
    subprocess.run(
        [
            CC, "-O2", "-std=c99", "-Wall", "-Wextra", "-Werror",
            "-shared", "-fPIC", "-I", str(CORE),
            str(CORE / "ball_policy_fp32.c"),
            str(ROOT / "tests/ball_policy_host.c"),
            "-o", str(out), "-lm",
        ],
        check=True,
        timeout=60,
    )
    so = ctypes.CDLL(str(out))
    so.ball_policy_reset.argtypes = [ctypes.POINTER(BallPolicyState)]
    so.ball_policy_step.argtypes = [
        ctypes.POINTER(BallPolicyState),
        ctypes.POINTER(BallPolicyModel),
        ctypes.POINTER(BallPolicyObs),
        ctypes.POINTER(ctypes.c_float),
    ]
    so.ball_policy_step.restype = ctypes.c_bool
    so.ball_policy_input_dim.argtypes = [ctypes.POINTER(BallPolicyModel)]
    so.ball_policy_input_dim.restype = ctypes.c_size_t
    so.ball_policy_param_bytes.argtypes = [ctypes.POINTER(BallPolicyModel)]
    so.ball_policy_param_bytes.restype = ctypes.c_size_t
    so.ball_policy_working_ram_bytes.argtypes = []
    so.ball_policy_working_ram_bytes.restype = ctypes.c_size_t
    so.ball_policy_bench_ns.argtypes = [ctypes.POINTER(BallPolicyModel), ctypes.c_long]
    so.ball_policy_bench_ns.restype = ctypes.c_double
    return so


def _py_reference_step(py_state, history_len, hidden_dim, use_phase, w1, b1, w2, b2, obs_vals):
    if not py_state["ring"]:
        py_state["ring"] = [list(obs_vals) for _ in range(MAX_HISTORY)]
    else:
        py_state["ring"].insert(0, list(obs_vals))
        py_state["ring"] = py_state["ring"][:MAX_HISTORY]

    az = obs_vals[5]
    d_az = az - py_state["last_az"]
    py_state["last_az"] = az
    norm_q = math.hypot(az, d_az)
    sin_p = d_az / norm_q if norm_q > 1e-4 else 0.0
    cos_p = az / norm_q if norm_q > 1e-4 else 1.0
    c_inst = max(0.0, min(1.0, (az + 6.0) / 6.0))
    py_state["contact_ema"] = 0.70 * py_state["contact_ema"] + 0.30 * c_inst

    x = []
    for k in range(history_len):
        x.extend(py_state["ring"][k])
    if use_phase:
        x.extend([sin_p, cos_p, py_state["contact_ema"]])

    in_dim = len(x)
    if hidden_dim == 0:
        out = [b1[o] + sum(w1[o * in_dim + j] * x[j] for j in range(in_dim)) for o in range(2)]
    else:
        hid = [math.tanh(b1[h] + sum(w1[h * in_dim + j] * x[j] for j in range(in_dim))) for h in range(hidden_dim)]
        out = [b2[o] + sum(w2[o * hidden_dim + h] * hid[h] for h in range(hidden_dim)) for o in range(2)]

    common = max(-STOCK_DUTY_CAP, min(STOCK_DUTY_CAP, out[0]))
    diff = max(-STOCK_DUTY_CAP, min(STOCK_DUTY_CAP, out[1]))
    return (
        max(-STOCK_DUTY_CAP, min(STOCK_DUTY_CAP, common - diff)),
        max(-STOCK_DUTY_CAP, min(STOCK_DUTY_CAP, common + diff)),
    )


def test_c99_mlp_parity_budgets_and_benchmark(lib):
    rng = random.Random(151)
    history_len = 5  # 100 ms window at 50 Hz
    hidden_dim = 24
    in_dim = history_len * OBS_DIM + PHASE_DIM

    w1 = [rng.uniform(-0.15, 0.15) for _ in range(hidden_dim * in_dim)]
    b1 = [rng.uniform(-0.05, 0.05) for _ in range(hidden_dim)]
    w2 = [rng.uniform(-0.15, 0.15) for _ in range(2 * hidden_dim)]
    b2 = [rng.uniform(-0.02, 0.02) for _ in range(2)]

    c_w1 = (ctypes.c_float * len(w1))(*w1)
    c_b1 = (ctypes.c_float * len(b1))(*b1)
    c_w2 = (ctypes.c_float * len(w2))(*w2)
    c_b2 = (ctypes.c_float * len(b2))(*b2)

    model = BallPolicyModel(history_len, hidden_dim, 1, STOCK_DUTY_CAP, c_w1, c_b1, c_w2, c_b2)
    assert lib.ball_policy_input_dim(ctypes.byref(model)) == in_dim
    param_bytes = lib.ball_policy_param_bytes(ctypes.byref(model))
    ram_bytes = lib.ball_policy_working_ram_bytes()
    assert 0 < param_bytes < BUDGET_PARAM_BYTES
    assert 0 < ram_bytes < BUDGET_RAM_BYTES

    state = BallPolicyState()
    lib.ball_policy_reset(ctypes.byref(state))
    py_state = {"ring": [], "last_az": 0.0, "contact_ema": 1.0}
    out = (ctypes.c_float * 2)()

    for step in range(30):
        vals = [math.sin(0.25 * step + 0.3 * i) * (0.2 if i < 5 else 1.2) for i in range(OBS_DIM)]
        obs = BallPolicyObs(*vals)
        ok = lib.ball_policy_step(ctypes.byref(state), ctypes.byref(model), ctypes.byref(obs), out)
        assert ok
        ref_l, ref_r = _py_reference_step(py_state, history_len, hidden_dim, True, w1, b1, w2, b2, vals)
        assert out[0] == pytest.approx(ref_l, abs=2e-5)
        assert out[1] == pytest.approx(ref_r, abs=2e-5)

    avg_ns = lib.ball_policy_bench_ns(ctypes.byref(model), 2000)
    assert avg_ns < 500_000.0  # < 0.5 ms even on slow CI runners


def test_c99_policy_fails_closed_on_nan_and_enforces_stock_duty_cap(lib):
    in_dim = OBS_DIM
    w1 = (ctypes.c_float * (2 * in_dim))(*([100.0] * (2 * in_dim)))
    b1 = (ctypes.c_float * 2)(0.0, 0.0)
    # Deliberately request oversized duty_cap=0.95 -> kernel must clamp to 0.23.
    model = BallPolicyModel(1, 0, 0, 0.95, w1, b1, None, None)
    state = BallPolicyState()
    lib.ball_policy_reset(ctypes.byref(state))
    out = (ctypes.c_float * 2)()

    ok = lib.ball_policy_step(ctypes.byref(state), ctypes.byref(model), ctypes.byref(BallPolicyObs(*([1.0] * OBS_DIM))), out)
    assert ok
    assert abs(out[0]) <= STOCK_DUTY_CAP + 1e-6
    assert abs(out[1]) <= STOCK_DUTY_CAP + 1e-6

    nan_obs = BallPolicyObs(float("nan"), 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0)
    ok_nan = lib.ball_policy_step(ctypes.byref(state), ctypes.byref(model), ctypes.byref(nan_obs), out)
    assert not ok_nan
    assert out[0] == 0.0 and out[1] == 0.0
