"""Host-compiled C99 and MuJoCo tests for the distilled FP32 stuck/slip/snag/lift classifier."""
from __future__ import annotations

import ctypes
import pathlib
import shutil
import subprocess
import tempfile

import pytest

ROOT = pathlib.Path(__file__).resolve().parents[1]
CORE = ROOT / "firmware/core"
CC = shutil.which("cc") or shutil.which("gcc")


def _compile_stuck_fp32_probe():
    tmp = pathlib.Path(tempfile.mkdtemp(prefix="stuck_fp32_"))
    c_src = tmp / "probe.c"
    so = tmp / "probe.so"
    c_src.write_text(
        """
#include "stuck_fp32.h"
#include "stuck_logic.h"

int get_params(void) { return STUCK_FP32_PARAMS; }
int get_bytes(void) { return STUCK_FP32_BYTES; }
void eval_fp32(const float *x, float *probs) { stuck_fp32_eval(x, probs); }
void step_with_probs(stuck_t *s, const stuck_in_t *in, float out_probs[4], float *slip_prob) {
    stuck_step(s, in);
    for (int i = 0; i < 4; ++i) out_probs[i] = s->fp32_probs[i];
    *slip_prob = s->slip_prob;
}
""",
        encoding="utf-8",
    )
    subprocess.run(
        [CC, "-O2", "-Wall", "-Wextra", "-Werror", "-shared", "-fPIC",
         f"-I{CORE}", str(c_src), str(CORE / "stuck_logic.c"), "-o", str(so), "-lm"],
        check=True,
        timeout=60,
    )
    lib = ctypes.CDLL(str(so))
    lib.get_params.restype = ctypes.c_int
    lib.get_bytes.restype = ctypes.c_int
    lib.eval_fp32.argtypes = [ctypes.POINTER(ctypes.c_float), ctypes.POINTER(ctypes.c_float)]
    return lib


@pytest.mark.skipif(CC is None, reason="needs a host C compiler")
def test_stuck_fp32_c99_compiles_strict_and_probs_valid():
    lib = _compile_stuck_fp32_probe()
    assert lib.get_params() <= 300
    assert lib.get_bytes() <= 1200

    # Real physics feature profiles: normal cruise, wall-wedged (loaded wheels + chatter + frozen sonar), tilted lift
    f_ok = (ctypes.c_float * 16)(0.70, 0.0, 0.0, 0.0, 0.8, 0.8, 0.65, 1.0, 0.02, 0.02, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0)
    f_stuck = (ctypes.c_float * 16)(0.28, 0.03, 0.0, 0.18, 1.0, 0.75, 0.83, 1.39, 0.07, 0.06, 0.0, 0.75, 0.0, 0.0, 0.0, 0.60)
    f_lift = (ctypes.c_float * 16)(0.70, 0.0, 0.0, 0.0, 0.8, 0.8, 0.01, 0.02, 0.01, 0.85, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0)

    for vec, expected_cls in ((f_ok, 0), (f_stuck, 2), (f_lift, 3)):
        out = (ctypes.c_float * 4)()
        lib.eval_fp32(vec, out)
        vals = [float(out[i]) for i in range(4)]
        assert abs(sum(vals) - 1.0) < 1e-4
        assert all(0.0 <= v <= 1.0 for v in vals)
        assert vals.index(max(vals)) == expected_cls, (expected_cls, vals)


def test_stuck_fp32_header_uses_rodata_const_only():
    text = (CORE / "stuck_fp32.h").read_text(encoding="utf-8")
    assert "static const float STUCK_FP32_W1" in text
    assert "malloc" not in text and "while" not in text


@pytest.mark.skipif(CC is None, reason="needs a host C compiler")
def test_mujoco_stuck_fp32_beats_classical_baseline_smoke():
    pytest.importorskip("mujoco")
    from sim.mujoco.stuck_slip_train import StuckScenario, eval_predictions, simulate_stuck_episode
    import numpy as np

    # Build both classical (-DSTUCK_DISABLE_FP32) and FP32-integrated C binaries
    def build_so(extra):
        out = pathlib.Path(tempfile.mkdtemp()) / "s.so"
        subprocess.run(
            [CC, "-O2", "-Wall", "-Wextra", "-Werror", "-shared", "-fPIC",
             f"-I{CORE}", *extra, str(ROOT / "tests/stuck_host.c"), str(CORE / "stuck_logic.c"), "-o", str(out), "-lm"],
            check=True,
            timeout=60,
        )
        lib = ctypes.CDLL(str(out))
        lib.st_step.argtypes = [ctypes.c_float] * 3 + [ctypes.c_int, ctypes.c_float, ctypes.c_int, ctypes.c_int] + [ctypes.c_float] * 3 + [ctypes.c_int, ctypes.c_float]
        lib.st_step.restype = ctypes.c_int
        return lib

    scs = [
        StuckScenario("ok", "held_out", "ok_straight", 0.24, seed=7101),
        StuckScenario("wall", "held_out", "stuck_wall", 0.24, seed=7102),
        StuckScenario("curb", "held_out", "stuck_curb", 0.22, seed=7103),
        StuckScenario("lift", "held_out", "lift_tilt", 0.24, seed=7104),
    ]
    eps = [simulate_stuck_episode(sc) for sc in scs]

    def score_lib(lib):
        ys, ps, sl = [], [], []
        off = 0
        for sc, (rows, labels) in zip(scs, eps):
            lib.st_reset()
            pr = [lib.st_step(r["dt"], r["dl"], r["dr"], int(r["gyro_ok"]), r["gyro"], int(r["slip"]),
                              int(r["accel_ok"]), r["ax"], r["ay"], r["az"], int(r["sonar_new"]),
                              0.0 if r["sonar"] is None else r["sonar"]) for r in rows]
            ys.append(np.array(labels, dtype=np.int32))
            ps.append(np.array(pr, dtype=np.int32))
            sl.append((sc.name, sc.kind, off, off + len(labels)))
            off += len(labels)
        return eval_predictions(np.concatenate(ys), np.concatenate(ps), sl)

    ev_base = score_lib(build_so(["-DSTUCK_DISABLE_FP32"]))
    ev_fp32 = score_lib(build_so([]))
    assert ev_fp32["ok_false_rate"] == 0.0
    assert ev_fp32["macro_f1"] >= ev_base["macro_f1"]
