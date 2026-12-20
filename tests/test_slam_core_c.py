"""The portable C core (firmware/core/slam) must match the Python reference on the same input."""

import ctypes
import math
import shutil
import subprocess
import sys
from pathlib import Path

import numpy as np
import pytest

from openmbot import slam_lines as L

SRC = Path(__file__).resolve().parent.parent / "firmware" / "core" / "slam"
pytestmark = pytest.mark.skipif(sys.platform == "win32" or shutil.which("gcc") is None,
                                reason="uses the POSIX shared-library GCC harness")
S = 5 + 64


@pytest.fixture(scope="module")
def lib(tmp_path_factory):
    out = tmp_path_factory.mktemp("slamc") / "slam_core.so"
    subprocess.run(["gcc", "-O2", "-Wall", "-Werror", "-shared", "-fPIC", "-o", str(out), str(SRC / "slam_core.c"), "-lm"], check=True)
    return ctypes.CDLL(str(out))


def fptr(a):
    return a.ctypes.data_as(ctypes.POINTER(ctypes.c_float))


def state(n=6, seed=0):
    rng = np.random.default_rng(seed)
    x = np.zeros(S, np.float32)
    x[:5] = [1.0, -0.5, 0.4, 0.01, 0.002]
    x[5:5 + n] = rng.uniform(-3, 3, n)
    M = rng.normal(0, 0.05, (5 + n, 5 + n))
    P = np.zeros((S, S), np.float32)
    P[:5 + n, :5 + n] = M @ M.T + 1e-3 * np.eye(5 + n)
    return x, P


def test_predict_matches_python(lib):
    x, P = state()
    xc, Pc = x.copy(), P.copy()
    q = {"pos": 0.01, "jit": 0.002, "rot": 0.02, "yaw_rw": 0.003, "kappa_rw": 0.003, "bias_rw": 3e-4}
    L.ekf_predict(x, P, 0.03, 0.02, 0.03, q)
    lib.slam_predict(fptr(xc), fptr(Pc), 6, ctypes.c_float(0.03), ctypes.c_float(0.02), ctypes.c_float(0.03), (ctypes.c_float * 6)(*q.values()))
    assert np.allclose(x, xc, atol=1e-5) and np.allclose(P[:11, :11], Pc[:11, :11], atol=1e-5)


@pytest.mark.parametrize("idx,H,y", [
    ([1, 7, 9], [[-0.8, 0.5, 1.0]], [0.03]),                                            # forward range update (k = 3, m = 1)
    ([0, 1, 2, 8], [[0.0, 0.0, -1.0, 0.0], [-0.6, 0.8, 0.0, 1.0]], [0.01, -0.02]),      # wall with heading (k = 4, m = 2)
])
def test_update_matches_python(lib, idx, H, y):
    x, P = state(seed=len(idx))
    xc, Pc = x.copy(), P.copy()
    H, y = np.array(H, np.float32), np.array(y, np.float32)
    Rm = (np.eye(len(y)) * 1e-4).astype(np.float32)
    m2 = L.ekf_update(x, P, idx, H, y, Rm)
    lib.slam_update.restype = ctypes.c_float
    m2c = lib.slam_update(fptr(xc), fptr(Pc), 6, (ctypes.c_int * len(idx))(*idx), len(idx), len(y), fptr(H), fptr(y), fptr(Rm), ctypes.c_float(-1.0))
    assert abs(m2 - m2c) < 1e-3 * max(1.0, m2)
    assert np.allclose(x, xc, atol=1e-4) and np.allclose(P[:11, :11], Pc[:11, :11], atol=1e-4)


def test_fit_wall_matches_python(lib):
    beta = np.radians(np.arange(-180, 180, 1.0))
    off = np.abs(L.wrap_arr(beta - 0.6))
    e = np.maximum(off - L.HALF, 0.0)
    ok = e < L.MAX_INC
    beta = beta[ok]
    r = 1.7 / np.cos(e[ok]) + np.random.default_rng(1).normal(0, 0.003, ok.sum())
    px = py = np.zeros(len(beta))
    al, d, inl, cov = L.fit_wall(0.55, 1.65, beta, r, px, py)
    b32, r32, p32 = (a.astype(np.float32) for a in (beta, r, px))
    ala, da = ctypes.c_float(0.55), ctypes.c_float(1.65)
    cc = (ctypes.c_float * 4)()
    mask = (ctypes.c_ubyte * len(beta))()
    n = lib.slam_fit_wall(ctypes.byref(ala), ctypes.byref(da), fptr(b32), fptr(r32), fptr(p32), fptr(p32), len(beta), 10, cc, mask)
    assert abs(ala.value - al) < 2e-4 and abs(da.value - d) < 2e-3
    assert abs(n - int(inl.sum())) <= 2
    assert abs(math.sqrt(cc[3]) - math.sqrt(cov[1, 1])) < 5e-4
