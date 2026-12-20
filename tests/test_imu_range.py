"""Host C99 tests for firmware/core/drivers/imu_range.h, IMU +/-8 g firmware wiring,
micropython.cmake flags, and scripts/audit_xtensa_fp32.py (dry-run + ELF size parsers).

Pure host CI test: requires zero Podman, Docker, ESP-IDF, or MuJoCo dependencies.
"""

from __future__ import annotations

import ctypes
import importlib.util
import json
import math
import os
import pathlib
import re
import shutil
import subprocess
import sys

import pytest

ROOT = pathlib.Path(__file__).resolve().parents[1]
CORE = ROOT / "firmware" / "core"
DRIVERS = CORE / "drivers"
CC = shutil.which("cc") or shutil.which("gcc")


def _load_audit_module():
    spec = importlib.util.spec_from_file_location(
        "audit_xtensa_fp32", ROOT / "scripts" / "audit_xtensa_fp32.py"
    )
    mod = importlib.util.module_from_spec(spec)
    assert spec.loader is not None
    spec.loader.exec_module(mod)
    return mod


@pytest.fixture(scope="module")
def range_lib(tmp_path_factory):
    if CC is None:
        pytest.skip("needs a host C compiler")
    if sys.platform == "win32":
        pytest.skip("builds a POSIX shared library (-fPIC .so)")
    tmp = tmp_path_factory.mktemp("imu_range")
    shim = tmp / "shim.c"
    shim.write_text(
        '#include "imu_range.h"\n'
        "int default_fs_g(void) { return OPENMBOT_IMU_ACCEL_FS_G; }\n"
        "int fs_valid(int fs_g) { return imu_accel_fs_valid(fs_g) ? 1 : 0; }\n"
        "unsigned int fs_to_reg(int fs_g) { return (unsigned int)imu_accel_fs_to_reg(fs_g); }\n"
        "int reg_to_fs_g(unsigned int cfg) { return imu_accel_reg_to_fs_g((uint8_t)cfg); }\n"
        "float reg_to_lsb(unsigned int cfg) { return imu_accel_reg_to_lsb((uint8_t)cfg); }\n"
        "int match_tol(float lsb) { return imu_accel_regs_match_tol_counts(lsb); }\n",
        encoding="utf-8",
    )
    so = tmp / "imu_range.so"
    subprocess.run(
        [
            CC,
            "-std=c99",
            "-Wall",
            "-Wextra",
            "-Werror",
            "-shared",
            "-fPIC",
            "-I",
            str(DRIVERS),
            "-o",
            str(so),
            str(shim),
        ],
        check=True,
        timeout=60,
    )
    dll = ctypes.CDLL(str(so))
    dll.default_fs_g.restype = ctypes.c_int
    dll.fs_valid.argtypes = [ctypes.c_int]
    dll.fs_valid.restype = ctypes.c_int
    dll.fs_to_reg.argtypes = [ctypes.c_int]
    dll.fs_to_reg.restype = ctypes.c_uint
    dll.reg_to_fs_g.argtypes = [ctypes.c_uint]
    dll.reg_to_fs_g.restype = ctypes.c_int
    dll.reg_to_lsb.argtypes = [ctypes.c_uint]
    dll.reg_to_lsb.restype = ctypes.c_float
    dll.match_tol.argtypes = [ctypes.c_float]
    dll.match_tol.restype = ctypes.c_int
    return dll


def test_default_accel_full_scale_is_8g(range_lib):
    assert range_lib.default_fs_g() == 8


@pytest.mark.parametrize("fs_g", [2, 4, 8, 16])
def test_valid_full_scale_ranges_round_trip(range_lib, fs_g):
    expected_reg = {2: 0x00, 4: 0x08, 8: 0x10, 16: 0x18}[fs_g]
    expected_lsb = {2: 16384.0, 4: 8192.0, 8: 4096.0, 16: 2048.0}[fs_g]
    assert range_lib.fs_valid(fs_g) == 1
    reg = range_lib.fs_to_reg(fs_g)
    assert reg == expected_reg
    assert range_lib.reg_to_fs_g(reg) == fs_g
    assert range_lib.reg_to_lsb(reg) == pytest.approx(expected_lsb, abs=1e-6)


@pytest.mark.parametrize("bad_fs_g", [0, 1, 3, 5, 6, 7, 12, 32, 99, -2, -8])
def test_invalid_full_scale_values_fail_closed_to_8g(range_lib, bad_fs_g):
    assert range_lib.fs_valid(bad_fs_g) == 0
    assert range_lib.fs_to_reg(bad_fs_g) == 0x10


def test_reg_decoding_ignores_unrelated_bits(range_lib):
    # AFS_SEL occupies only bits [4:3]; self-test [7:5] and reserved [2:0] are ignored.
    assert range_lib.reg_to_fs_g(0xE0) == 2
    assert range_lib.reg_to_lsb(0xE0) == pytest.approx(16384.0, abs=1e-6)
    assert range_lib.reg_to_fs_g(0xEA) == 4
    assert range_lib.reg_to_lsb(0xEA) == pytest.approx(8192.0, abs=1e-6)
    assert range_lib.reg_to_fs_g(0xF3) == 8
    assert range_lib.reg_to_lsb(0xF3) == pytest.approx(4096.0, abs=1e-6)
    assert range_lib.reg_to_fs_g(0xFF) == 16
    assert range_lib.reg_to_lsb(0xFF) == pytest.approx(2048.0, abs=1e-6)


def test_regs_match_tolerance_scales_with_lsb_and_clamps(range_lib):
    # ~37 mg across all full-scale settings, matching historical ~600 at +/-2 g.
    assert range_lib.match_tol(16384.0) == 606
    assert range_lib.match_tol(8192.0) == 303
    assert range_lib.match_tol(4096.0) == 152
    assert range_lib.match_tol(2048.0) == 76
    # Small, zero, negative, and NaN LSB values clamp safely to >= 40.
    assert range_lib.match_tol(500.0) == 40
    assert range_lib.match_tol(0.0) == 40
    assert range_lib.match_tol(-4096.0) == 40
    assert range_lib.match_tol(float("nan")) == 40
    assert range_lib.match_tol(float("inf")) >= 606


@pytest.mark.parametrize("fs_g", [2, 4, 8, 16])
def test_compile_time_macro_override_compiles_cleanly(tmp_path, fs_g):
    if CC is None:
        pytest.skip("needs a host C compiler")
    src = tmp_path / f"override_{fs_g}.c"
    obj = tmp_path / f"override_{fs_g}.o"
    src.write_text(
        '#include "imu_range.h"\n'
        f"typedef char check_fs[(OPENMBOT_IMU_ACCEL_FS_G == {fs_g}) ? 1 : -1];\n"
        "uint8_t cfg_val(void) { return imu_accel_fs_to_reg(OPENMBOT_IMU_ACCEL_FS_G); }\n",
        encoding="utf-8",
    )
    subprocess.run(
        [
            CC,
            "-std=c99",
            "-Wall",
            "-Wextra",
            "-Werror",
            f"-DOPENMBOT_IMU_ACCEL_FS_G={fs_g}",
            "-I",
            str(DRIVERS),
            "-c",
            str(src),
            "-o",
            str(obj),
        ],
        check=True,
        timeout=60,
    )


def test_imu_driver_wires_range_helper_and_preserves_readback():
    imu_c = re.sub(r"//[^\n]*", "", (DRIVERS / "imu.c").read_text(encoding="utf-8"))
    imu_h = (DRIVERS / "imu.h").read_text(encoding="utf-8")
    assert '#include "imu_range.h"' in imu_c
    assert "write_reg(REG_ACCEL_CONFIG, imu_accel_fs_to_reg(OPENMBOT_IMU_ACCEL_FS_G))" in imu_c
    assert "read_raw(REG_ACCEL_CONFIG, &accel_cfg, 1)" in imu_c
    assert "accel_lsb = imu_accel_reg_to_lsb(accel_cfg);" in imu_c
    assert "const int tol = imu_accel_regs_match_tol_counts(accel_lsb);" in imu_c
    assert "diff > 600" not in imu_c and "diff < -600" not in imu_c
    assert "OPENMBOT_IMU_ACCEL_FS_G" in imu_h
    assert "uint8_t gyro_cfg, accel_cfg;" in imu_h
    assert "float gyro_lsb_per_dps, accel_lsb_per_g;" in imu_h


def test_micropython_cmake_range_and_opt_in_fp32_flags(tmp_path):
    cmake = shutil.which("cmake")
    if cmake is None:
        pytest.skip("no cmake")

    def configure(extra_env):
        work = tmp_path / ("cfg_" + "_".join(f"{k}_{v}" for k, v in sorted(extra_env.items())) or "default")
        work.mkdir(exist_ok=True)
        (work / "CMakeLists.txt").write_text(
            "cmake_minimum_required(VERSION 3.16)\n"
            "project(t C)\n"
            "add_library(usermod INTERFACE)\n"
            f"include({CORE / 'micropython.cmake'})\n"
            "get_target_property(S usermod_openmbot_core INTERFACE_SOURCES)\n"
            "get_target_property(D usermod_openmbot_core INTERFACE_COMPILE_DEFINITIONS)\n"
            'file(WRITE ${CMAKE_BINARY_DIR}/out.txt "SOURCES=${S}\\nDEFS=${D}\\n")\n',
            encoding="utf-8",
        )
        env = dict(os.environ)
        for k in ("OPENMBOT_IMU_ACCEL_FS_G", "OPENMBOT_IMPACT_H0", "OPENMBOT_BALL_POLICY", "OPENMBOT_SLAM"):
            env.pop(k, None)
        env.update({"OPENMBOT_MOTION": "1", "OPENMBOT_LINK_TCP": "1"})
        env.update(extra_env)
        subprocess.run(
            [cmake, "-S", str(work), "-B", str(work / "b")],
            env=env,
            check=True,
            capture_output=True,
            text=True,
            timeout=120,
        )
        return (work / "b" / "out.txt").read_text(encoding="utf-8")

    default_out = configure({})
    assert "OPENMBOT_IMU_ACCEL_FS_G" not in default_out
    assert "OPENMBOT_IMPACT_H0" not in default_out
    assert "impact_h0_fp32.c" not in default_out
    assert "OPENMBOT_BALL_POLICY" not in default_out
    assert "ball_policy_fp32.c" not in default_out

    for valid_g in ("2", "4", "8", "16"):
        out = configure({"OPENMBOT_IMU_ACCEL_FS_G": valid_g})
        assert f"OPENMBOT_IMU_ACCEL_FS_G={valid_g}" in out

    for bad_g in ("3", "12", "32", "abc"):
        with pytest.raises(subprocess.CalledProcessError):
            configure({"OPENMBOT_IMU_ACCEL_FS_G": bad_g})

    h0_out = configure({"OPENMBOT_IMPACT_H0": "1"})
    assert "OPENMBOT_IMPACT_H0=1" in h0_out
    assert "impact_h0_fp32.c" in h0_out
    assert "ball_policy_fp32.c" not in h0_out

    bp_out = configure({"OPENMBOT_BALL_POLICY": "1"})
    assert "OPENMBOT_BALL_POLICY=1" in bp_out
    assert "ball_policy_fp32.c" in bp_out
    assert "impact_h0_fp32.c" not in bp_out


def test_audit_xtensa_fp32_dry_run_and_cli_json(tmp_path):
    out_file = tmp_path / "dry_run_audit.json"
    proc = subprocess.run(
        [
            sys.executable,
            str(ROOT / "scripts" / "audit_xtensa_fp32.py"),
            "--dry-run",
            "--out",
            str(out_file),
        ],
        check=True,
        capture_output=True,
        text=True,
        timeout=30,
    )
    stdout_doc = json.loads(proc.stdout)
    file_doc = json.loads(out_file.read_text(encoding="utf-8"))
    assert stdout_doc == file_doc
    assert stdout_doc["dry_run"] is True
    assert stdout_doc["xtensa_lx6_static_elf_measured"] is False
    assert stdout_doc["esp32_lx6_runtime_cycles_measured"] is False
    assert stdout_doc["esp32_lx6_status"] == "pending_disarmed_board_replay_chassis_off_mocked_motors"
    assert stdout_doc["opt_levels"] == ["-Os", "-O2"]
    assert "-mlongcalls" in stdout_doc["cflags_common"]
    assert "-mfix-esp32-psram-cache-issue" in stdout_doc["cflags_common"]
    assert "-std=c99" in stdout_doc["cflags_common"]
    assert "-Werror" in stdout_doc["cflags_common"]
    targets_seen = {(item["opt"], item["target"]) for item in stdout_doc["compile_plan"]}
    assert targets_seen == {
        ("-Os", "impact_h0_fp32"),
        ("-Os", "ball_policy_fp32"),
        ("-Os", "imu_range_stub"),
        ("-O2", "impact_h0_fp32"),
        ("-O2", "ball_policy_fp32"),
        ("-O2", "imu_range_stub"),
    }


def test_audit_xtensa_fp32_parsers_and_budget_checks():
    audit = _load_audit_module()

    sample_sysv = """\
/work/impact_h0_fp32_Os.o  :
section         size   addr
.literal         620      0
.text           8596      0
.data              0      0
.bss               0      0
.rodata         3996      0
.xtensa.info      56      0
.xt.lit            8      0
.xt.prop        2952      0
.comment          48      0
Total          16276
"""
    sample_berkeley = """\
   text    data     bss     dec     hex filename
  13212       0       0   13212    339c /work/impact_h0_fp32_Os.o
"""
    sections = audit.parse_sysv_size(sample_sysv)
    assert sections[".text"] == 8596
    assert sections[".literal"] == 620
    assert sections[".rodata"] == 3996
    assert sections[".data"] == 0
    assert sections[".bss"] == 0
    assert "Total" not in sections

    berkeley = audit.parse_berkeley_size(sample_berkeley)
    assert berkeley["text"] == 13212
    assert berkeley["data"] == 0
    assert berkeley["bss"] == 0
    assert berkeley["dec"] == 13212

    summary = audit.summarize_elf_sections(sections, berkeley)
    assert summary["text_bytes"] == 8596
    assert summary["literal_bytes"] == 620
    assert summary["code_bytes"] == 9216
    assert summary["rodata_bytes"] == 3996
    assert summary["data_bytes"] == 0
    assert summary["bss_bytes"] == 0
    assert summary["flash_bytes"] == 13212
    assert summary["ram_static_bytes"] == 0
    assert math.isclose(summary["rodata_kib"], 3996 / 1024.0, abs_tol=1e-3)

    ok_budget = audit.check_target_budget("impact_h0_fp32", summary)
    assert ok_budget["passed"] is True
    assert ok_budget["checks"] == {
        "data_zero": True,
        "bss_zero": True,
        "rodata_within_budget": True,
    }

    # Verify budget checks catch static RAM or oversized rodata regressions.
    bad_summary = audit.summarize_elf_sections(
        {".text": 1000, ".rodata.const": 20000, ".data": 4, ".bss": 16}
    )
    bad_budget = audit.check_target_budget("impact_h0_fp32", bad_summary)
    assert bad_budget["passed"] is False
    assert bad_budget["checks"] == {
        "data_zero": False,
        "bss_zero": False,
        "rodata_within_budget": False,
    }
