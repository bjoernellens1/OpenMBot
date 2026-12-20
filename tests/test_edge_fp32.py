"""Host-compiled C99 and MuJoCo tests for the distilled FP32 cliff vs dark-carpet discriminator."""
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


def _compile_edge_fp32_probe():
    tmp = pathlib.Path(tempfile.mkdtemp(prefix="edge_fp32_"))
    c_src = tmp / "probe.c"
    so = tmp / "probe.so"
    c_src.write_text(
        """
#include "edge_fp32.h"
#include "edge_logic.h"

int get_params(void) { return EDGE_FP32_PARAMS; }
int get_bytes(void) { return EDGE_FP32_BYTES; }
float eval_fp32(const float *x) { return edge_fp32_cliff_prob(x); }
""",
        encoding="utf-8",
    )
    subprocess.run(
        [CC, "-O2", "-Wall", "-Wextra", "-Werror", "-shared", "-fPIC",
         f"-I{CORE}", str(c_src), str(CORE / "edge_logic.c"), "-o", str(so), "-lm"],
        check=True,
        timeout=60,
    )
    lib = ctypes.CDLL(str(so))
    lib.get_params.restype = ctypes.c_int
    lib.get_bytes.restype = ctypes.c_int
    lib.eval_fp32.argtypes = [ctypes.POINTER(ctypes.c_float)]
    lib.eval_fp32.restype = ctypes.c_float
    return lib


@pytest.mark.skipif(CC is None, reason="needs a host C compiler")
def test_edge_fp32_c99_compiles_strict_and_separates_cliff_from_black_carpet():
    lib = _compile_edge_fp32_probe()
    assert lib.get_params() <= 200
    assert lib.get_bytes() <= 800

    # 1. Flat black carpet (level=12..14, rel=0.18, level pitch=0, accel=1g, zero void time)
    f_carpet = (ctypes.c_float * 14)(0.18, 0.19, 0.17, 0.18, 12.0 / 32.0, 0.18, 0.02, 0.0, 0.0, 0.65, 0.0, 0.0, 0.0, 0.40)
    # 2. True sheer cliff (spots dropped to 0..1, rel=0.01, n_lost=1.0, sustained void)
    f_cliff = (ctypes.c_float * 14)(0.01, 0.01, 0.02, 0.01, 0.5 / 32.0, 0.01, 0.01, 1.0, 0.75, 0.0, 0.25, 0.35, 0.05, 0.35)
    # 3. Color-blind cliff tipping nose-down (-8 deg pitch, -70 deg/s pitch rate, clamped min_lv/32=1.5)
    f_blind = (ctypes.c_float * 14)(1.0, 1.0, 1.0, 1.0, 1.5, 1.0, 0.0, 0.0, 0.0, 0.0, 0.85, 0.95, 0.35, 0.30)

    p_carpet = float(lib.eval_fp32(f_carpet))
    p_cliff = float(lib.eval_fp32(f_cliff))
    p_blind = float(lib.eval_fp32(f_blind))

    assert 0.0 <= p_carpet < 0.45, p_carpet
    assert 0.65 < p_cliff <= 1.0, p_cliff
    assert 0.50 < p_blind <= 1.0, p_blind


def test_edge_fp32_header_uses_rodata_const_only():
    text = (CORE / "edge_fp32.h").read_text(encoding="utf-8")
    assert "static const float EDGE_FP32_W1" in text
    assert "malloc" not in text and "while" not in text


@pytest.mark.skipif(CC is None, reason="needs a host C compiler")
def test_mujoco_edge_fp32_preserves_100pct_cliff_recall_and_cuts_carpet_false_stops():
    pytest.importorskip("mujoco")
    from sim.mujoco.edge_cliff_train import EdgeScenario, simulate_edge_episode

    def build_so(extra):
        out = pathlib.Path(tempfile.mkdtemp()) / "edge.so"
        subprocess.run(
            [CC, "-O2", "-Wall", "-Wextra", "-Werror", "-shared", "-fPIC",
             f"-I{CORE}", *extra, str(CORE / "edge_logic.c"), str(ROOT / "tests/edge_bench.c"), "-o", str(out), "-lm"],
            check=True,
            timeout=60,
        )
        lib = ctypes.CDLL(str(out))
        lib.eb_new.restype = ctypes.c_void_p
        lib.eb_new.argtypes = [ctypes.c_int, ctypes.c_int]
        lib.eb_free.argtypes = [ctypes.c_void_p]
        lib.eb_step.restype = ctypes.c_int
        lib.eb_step.argtypes = [ctypes.c_void_p, ctypes.c_longlong, ctypes.c_int, ctypes.c_char_p, ctypes.c_int,
                                ctypes.c_float, ctypes.c_float, ctypes.c_int, ctypes.c_float, ctypes.c_int,
                                ctypes.c_float, ctypes.c_int, ctypes.c_float]
        return lib

    scs = [
        EdgeScenario("cliff_ho", "held_out", "cliff_headon", 0.12, seed=8101),
        EdgeScenario("cliff_ang", "held_out", "cliff_angled", 0.12, approach_deg=25.0, seed=8102),
        EdgeScenario("carpet", "held_out", "neg_black_carpet", 0.16, dark_level=12.0, seed=8103),
        EdgeScenario("grout", "held_out", "neg_dark_grout", 0.16, dark_level=9.0, seed=8104),
    ]
    eps = [simulate_edge_episode(sc) for sc in scs]

    def eval_lib(lib):
        res = {}
        for sc, (_, _, ticks) in zip(scs, eps):
            p = lib.eb_new(1, 2)  # EDGE_SENS_HIGH
            fired = any(
                lib.eb_step(p, tk["now_us"], 1, tk["color"], 1, tk["pitch"], tk["rate"],
                            1, tk["accel"], 1, tk["v"], int(tk["cmd"] > 0.01), tk["cmd"]) != 0
                for tk in ticks
            )
            lib.eb_free(p)
            res[sc.name] = fired
        return res

    r_base = eval_lib(build_so(["-DEDGE_DISABLE_FP32"]))
    r_fp32 = eval_lib(build_so([]))
    # 100% cliff recall preserved, and black carpet false stop eliminated!
    assert r_fp32["cliff_ho"] is True and r_fp32["cliff_ang"] is True
    assert r_base["carpet"] is True and r_fp32["carpet"] is False
