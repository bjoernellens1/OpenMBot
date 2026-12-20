#!/usr/bin/env python3
"""Cross-compile and audit OpenMBot FP32 C99 kernels and IMU range helpers on real
Xtensa ESP32 LX6 (xtensa-esp32-elf-gcc + xtensa-esp32-elf-size inside Espressif IDF).

Measures static ELF section footprints (.text, .literal, .rodata, .data, .bss) for
both -Os and -O2 with ESP32 production flags (-mlongcalls -mfix-esp32-psram-cache-issue
-std=c99 -Wall -Wextra -Werror), alongside host C99 struct footprint introspection from
impact_h0_get_footprint() and ball_policy_fp32.

This script measures static Xtensa LX6 ELF sizes only; it does NOT claim ESP32 LX6
runtime cycle measurements (which require disarmed board replay with chassis off).
"""

from __future__ import annotations

import argparse
import ctypes
import json
import pathlib
import re
import shlex
import shutil
import subprocess
import sys
import tempfile
from typing import Any

ROOT = pathlib.Path(__file__).resolve().parents[1]
CORE = ROOT / "firmware" / "core"

DEFAULT_IMAGE = "docker.io/espressif/idf:v5.5.6"
OPT_LEVELS = ("Os", "O2")
XTENSA_COMMON_FLAGS = (
    "-mlongcalls",
    "-mfix-esp32-psram-cache-issue",
    "-std=c99",
    "-Wall",
    "-Wextra",
    "-Werror",
)

IMPACT_H0_BUDGET_RODATA_BYTES = 16384
IMPACT_H0_BUDGET_STATE_RAM_BYTES = 8192
BALL_POLICY_BUDGET_PARAM_BYTES = 16384
BALL_POLICY_BUDGET_RAM_BYTES = 8192

HONESTY_FLAGS_BASE = {
    "esp32_lx6_runtime_cycles_measured": False,
    "esp32_lx6_status": "pending_disarmed_board_replay_chassis_off_mocked_motors",
}

IMU_RANGE_STUB_C = """/* Compile-check stub for firmware/core/drivers/imu_range.h on Xtensa ESP32 LX6. */
#include "drivers/imu_range.h"

typedef char openmbot_imu_default_is_8g_check[(OPENMBOT_IMU_ACCEL_FS_G == 8) ? 1 : -1];

int openmbot_imu_range_audit_probe(int fs_g, uint8_t cfg) {
    const uint8_t reg = imu_accel_fs_to_reg(fs_g);
    const int decoded_g = imu_accel_reg_to_fs_g(cfg);
    const float lsb = imu_accel_reg_to_lsb(cfg);
    const int tol = imu_accel_regs_match_tol_counts(lsb);
    return (imu_accel_fs_valid(fs_g) ? 1 : 0) + (int)reg + decoded_g + tol;
}
"""

VIRTUAL_BUMPER_STUB_C = """/* Compile-check & footprint stub for virtual_bumper_logic.h + impact_h0_weights_default.h on Xtensa ESP32 LX6. */
#include "virtual_bumper_logic.h"
#include "impact_h0_weights_default.h"

typedef char openmbot_h04_weights_size_check[(sizeof(impact_h04_weights_t) == 1812u) ? 1 : -1];

void openmbot_vb_audit_init(virtual_bumper_state_t *st) {
    virtual_bumper_init(st, &IMPACT_H04_DEFAULT_MODEL);
}

bool openmbot_vb_audit_step(
    virtual_bumper_state_t *st,
    uint64_t time_us,
    const impact_h0_sample_t *sample,
    virtual_bumper_event_t *ev
) {
    return virtual_bumper_step(st, time_us, sample, ev);
}

bool openmbot_vb_audit_footprint(impact_h0_footprint_t *fp) {
    return impact_h04_get_footprint(&IMPACT_H04_DEFAULT_MODEL, fp);
}

size_t openmbot_vb_audit_state_bytes(void) {
    return sizeof(virtual_bumper_state_t);
}

size_t openmbot_vb_audit_event_bytes(void) {
    return sizeof(virtual_bumper_event_t);
}
"""


def _kib(n_bytes: int) -> float:
    return round(n_bytes / 1024.0, 3)


def parse_sysv_size(output: str) -> dict[str, int]:
    """Parse `xtensa-esp32-elf-size -A` (SysV) output into {section_name: size_bytes}."""
    sections: dict[str, int] = {}
    for raw_line in output.splitlines():
        line = raw_line.strip()
        if not line:
            continue
        if line.endswith(":") or line.startswith("section ") or line.startswith("Total"):
            continue
        parts = line.split()
        if len(parts) >= 2 and parts[0].startswith("."):
            try:
                sections[parts[0]] = int(parts[1], 0)
            except ValueError:
                continue
    return sections


def parse_berkeley_size(output: str) -> dict[str, int]:
    """Parse `xtensa-esp32-elf-size` (Berkeley) output into text/data/bss/dec counts."""
    for raw_line in output.splitlines():
        line = raw_line.strip()
        if not line or line.startswith("text"):
            continue
        m = re.match(r"^(\d+)\s+(\d+)\s+(\d+)\s+(\d+)\s+([0-9a-fA-F]+)\s+(.+)$", line)
        if m:
            return {
                "text": int(m.group(1)),
                "data": int(m.group(2)),
                "bss": int(m.group(3)),
                "dec": int(m.group(4)),
                "hex": m.group(5),
                "filename": m.group(6).strip(),
            }
    raise ValueError(f"Could not parse Berkeley size output:\n{output}")


def _sum_prefix(sections: dict[str, int], prefix: str) -> int:
    return sum(
        size
        for name, size in sections.items()
        if name == prefix or name.startswith(prefix + ".")
    )


def summarize_elf_sections(
    sysv_sections: dict[str, int],
    berkeley: dict[str, int] | None = None,
) -> dict[str, Any]:
    """Aggregate raw SysV section sizes into clean flash/RAM byte and KiB metrics."""
    text_bytes = _sum_prefix(sysv_sections, ".text")
    literal_bytes = _sum_prefix(sysv_sections, ".literal")
    rodata_bytes = _sum_prefix(sysv_sections, ".rodata")
    data_bytes = _sum_prefix(sysv_sections, ".data")
    bss_bytes = _sum_prefix(sysv_sections, ".bss")
    code_bytes = text_bytes + literal_bytes
    flash_bytes = code_bytes + rodata_bytes + data_bytes
    ram_static_bytes = data_bytes + bss_bytes
    summary: dict[str, Any] = {
        "text_bytes": text_bytes,
        "text_kib": _kib(text_bytes),
        "literal_bytes": literal_bytes,
        "literal_kib": _kib(literal_bytes),
        "code_bytes": code_bytes,
        "code_kib": _kib(code_bytes),
        "rodata_bytes": rodata_bytes,
        "rodata_kib": _kib(rodata_bytes),
        "data_bytes": data_bytes,
        "data_kib": _kib(data_bytes),
        "bss_bytes": bss_bytes,
        "bss_kib": _kib(bss_bytes),
        "flash_bytes": flash_bytes,
        "flash_kib": _kib(flash_bytes),
        "ram_static_bytes": ram_static_bytes,
        "ram_static_kib": _kib(ram_static_bytes),
        "sections": dict(sorted(sysv_sections.items())),
    }
    if berkeley is not None:
        summary["berkeley"] = berkeley
    return summary


def check_target_budget(target_name: str, summary: dict[str, Any]) -> dict[str, Any]:
    """Check static ELF section budgets for a compiled target."""
    checks: dict[str, bool] = {
        "data_zero": summary["data_bytes"] == 0,
        "bss_zero": summary["bss_bytes"] == 0,
    }
    rodata_budget: int | None = None
    if target_name in ("impact_h0_fp32", "virtual_bumper_stub"):
        rodata_budget = IMPACT_H0_BUDGET_RODATA_BYTES
        checks["rodata_within_budget"] = summary["rodata_bytes"] <= rodata_budget
    elif target_name == "ball_policy_fp32":
        rodata_budget = BALL_POLICY_BUDGET_PARAM_BYTES
        checks["rodata_within_budget"] = summary["rodata_bytes"] <= rodata_budget
    return {
        "passed": all(checks.values()),
        "rodata_budget_bytes": rodata_budget,
        "checks": checks,
    }


def _detect_runtime(requested: str) -> str:
    if requested != "auto":
        return requested
    for candidate in ("podman", "docker"):
        if shutil.which(candidate):
            return candidate
    return "podman"


def build_compile_plan() -> list[dict[str, Any]]:
    """Return the deterministic target x optimization compilation matrix."""
    targets = [
        {
            "name": "impact_h0_fp32",
            "source_container": "/openmbot/firmware/core/impact_h0_fp32.c",
            "source_repo": "firmware/core/impact_h0_fp32.c",
        },
        {
            "name": "ball_policy_fp32",
            "source_container": "/openmbot/firmware/core/ball_policy_fp32.c",
            "source_repo": "firmware/core/ball_policy_fp32.c",
        },
        {
            "name": "imu_range_stub",
            "source_container": "/work/imu_range_stub.c",
            "source_repo": "firmware/core/drivers/imu_range.h (compile-check stub)",
        },
    ]
    plan: list[dict[str, Any]] = []
    for opt in OPT_LEVELS:
        for t in targets:
            obj = f"/work/{t['name']}_{opt}.o"
            cmd = [
                "xtensa-esp32-elf-gcc",
                f"-{opt}",
                *XTENSA_COMMON_FLAGS,
                "-I/openmbot/firmware/core",
                "-I/openmbot/firmware/core/drivers",
                "-c",
                t["source_container"],
                "-o",
                obj,
            ]
            plan.append(
                {
                    "target": t["name"],
                    "opt": f"-{opt}",
                    "opt_key": opt,
                    "source_repo": t["source_repo"],
                    "object": obj,
                    "compile_cmd": cmd,
                    "size_sysv_cmd": ["xtensa-esp32-elf-size", "-A", obj],
                    "size_berkeley_cmd": ["xtensa-esp32-elf-size", obj],
                }
            )
    return plan


def build_virtual_bumper_compile_plan() -> list[dict[str, Any]]:
    """Return the Xtensa compile plan for virtual_bumper_logic.h + impact_h0_weights_default.h."""
    plan: list[dict[str, Any]] = []
    for opt in OPT_LEVELS:
        obj = f"/work/virtual_bumper_stub_{opt}.o"
        cmd = [
            "xtensa-esp32-elf-gcc",
            f"-{opt}",
            *XTENSA_COMMON_FLAGS,
            "-I/openmbot/firmware/core",
            "-I/openmbot/firmware/core/drivers",
            "-c",
            "/work/virtual_bumper_stub.c",
            "-o",
            obj,
        ]
        plan.append(
            {
                "target": "virtual_bumper_stub",
                "opt": f"-{opt}",
                "opt_key": opt,
                "source_repo": "firmware/core/virtual_bumper_logic.h + impact_h0_weights_default.h (compile-check stub)",
                "object": obj,
                "compile_cmd": cmd,
                "size_sysv_cmd": ["xtensa-esp32-elf-size", "-A", obj],
                "size_berkeley_cmd": ["xtensa-esp32-elf-size", obj],
            }
        )
    return plan


def collect_host_footprints() -> dict[str, Any]:
    """Query exact C99 struct footprints from impact_h0_get_footprint() and ball_policy_fp32."""
    cc = shutil.which("cc") or shutil.which("gcc")
    if cc is None or sys.platform == "win32":
        return {"available": False, "reason": "host POSIX C compiler unavailable"}

    class ImpactH0Model(ctypes.Structure):
        _fields_ = [
            ("weights", ctypes.c_void_p),
            ("surface_nodes", ctypes.c_void_p),
            ("num_surface_nodes", ctypes.c_uint16),
            ("pad", ctypes.c_uint16),
        ]

    class ImpactH0Footprint(ctypes.Structure):
        _fields_ = [
            ("learned_param_bytes", ctypes.c_size_t),
            ("cad_surface_table_bytes", ctypes.c_size_t),
            ("rigid_body_const_bytes", ctypes.c_size_t),
            ("streaming_buffer_bytes", ctypes.c_size_t),
            ("working_scratch_bytes", ctypes.c_size_t),
            ("total_const_rodata_bytes", ctypes.c_size_t),
            ("total_state_ram_bytes", ctypes.c_size_t),
        ]

    class BallPolicyModel(ctypes.Structure):
        _fields_ = [
            ("history_len", ctypes.c_uint16),
            ("hidden_dim", ctypes.c_uint16),
            ("use_phase_features", ctypes.c_uint8),
            ("duty_cap", ctypes.c_float),
            ("w1", ctypes.c_void_p),
            ("b1", ctypes.c_void_p),
            ("w2", ctypes.c_void_p),
            ("b2", ctypes.c_void_p),
        ]

    with tempfile.TemporaryDirectory(prefix="openmbot_host_fp_") as tmp:
        tmp_path = pathlib.Path(tmp)
        h0_so = tmp_path / "impact_h0.so"
        vb_stub_c = tmp_path / "virtual_bumper_stub.c"
        vb_so = tmp_path / "virtual_bumper.so"
        bp_so = tmp_path / "ball_policy.so"
        vb_stub_c.write_text(VIRTUAL_BUMPER_STUB_C, encoding="utf-8")
        subprocess.run(
            [
                cc, "-O2", "-std=c99", "-Wall", "-Wextra", "-Werror",
                "-shared", "-fPIC", "-I", str(CORE),
                str(CORE / "impact_h0_fp32.c"), "-o", str(h0_so), "-lm",
            ],
            check=True,
            capture_output=True,
            text=True,
            timeout=60,
        )
        subprocess.run(
            [
                cc, "-O2", "-std=c99", "-Wall", "-Wextra", "-Werror",
                "-shared", "-fPIC", "-I", str(CORE),
                str(CORE / "impact_h0_fp32.c"),
                str(vb_stub_c),
                "-o", str(vb_so), "-lm",
            ],
            check=True,
            capture_output=True,
            text=True,
            timeout=60,
        )
        subprocess.run(
            [
                cc, "-O2", "-std=c99", "-Wall", "-Wextra", "-Werror",
                "-shared", "-fPIC", "-I", str(CORE),
                str(CORE / "ball_policy_fp32.c"), "-o", str(bp_so), "-lm",
            ],
            check=True,
            capture_output=True,
            text=True,
            timeout=60,
        )
        h0_lib = ctypes.CDLL(str(h0_so))
        h0_lib.impact_h0_default_model.argtypes = [ctypes.POINTER(ImpactH0Model)]
        h0_lib.impact_h0_get_footprint.argtypes = [
            ctypes.POINTER(ImpactH0Model),
            ctypes.POINTER(ImpactH0Footprint),
        ]
        h0_lib.impact_h0_get_footprint.restype = ctypes.c_bool

        model = ImpactH0Model()
        fp = ImpactH0Footprint()
        h0_lib.impact_h0_default_model(ctypes.byref(model))
        ok = bool(h0_lib.impact_h0_get_footprint(ctypes.byref(model), ctypes.byref(fp)))
        if not ok:
            raise RuntimeError("impact_h0_get_footprint returned false")

        vb_lib = ctypes.CDLL(str(vb_so))
        vb_lib.openmbot_vb_audit_footprint.argtypes = [ctypes.POINTER(ImpactH0Footprint)]
        vb_lib.openmbot_vb_audit_footprint.restype = ctypes.c_bool
        vb_lib.openmbot_vb_audit_state_bytes.restype = ctypes.c_size_t
        vb_lib.openmbot_vb_audit_event_bytes.restype = ctypes.c_size_t
        fp4 = ImpactH0Footprint()
        if not bool(vb_lib.openmbot_vb_audit_footprint(ctypes.byref(fp4))):
            raise RuntimeError("impact_h04_get_footprint returned false")
        vb_state_bytes = int(vb_lib.openmbot_vb_audit_state_bytes())
        vb_event_bytes = int(vb_lib.openmbot_vb_audit_event_bytes())

        bp_lib = ctypes.CDLL(str(bp_so))
        bp_lib.ball_policy_input_dim.argtypes = [ctypes.POINTER(BallPolicyModel)]
        bp_lib.ball_policy_input_dim.restype = ctypes.c_size_t
        bp_lib.ball_policy_param_bytes.argtypes = [ctypes.POINTER(BallPolicyModel)]
        bp_lib.ball_policy_param_bytes.restype = ctypes.c_size_t
        bp_lib.ball_policy_working_ram_bytes.argtypes = []
        bp_lib.ball_policy_working_ram_bytes.restype = ctypes.c_size_t

        b5_canonical = BallPolicyModel(5, 24, 1, 0.23, None, None, None, None)
        b5_max = BallPolicyModel(10, 24, 1, 0.23, None, None, None, None)
        bp_ram = int(bp_lib.ball_policy_working_ram_bytes())
        bp_param_canonical = int(bp_lib.ball_policy_param_bytes(ctypes.byref(b5_canonical)))
        bp_param_max = int(bp_lib.ball_policy_param_bytes(ctypes.byref(b5_max)))

        return {
            "available": True,
            "compiler": cc,
            "impact_h0_fp32": {
                "learned_param_bytes": int(fp.learned_param_bytes),
                "cad_surface_table_bytes": int(fp.cad_surface_table_bytes),
                "rigid_body_const_bytes": int(fp.rigid_body_const_bytes),
                "streaming_buffer_bytes": int(fp.streaming_buffer_bytes),
                "working_scratch_bytes": int(fp.working_scratch_bytes),
                "total_const_rodata_bytes": int(fp.total_const_rodata_bytes),
                "total_const_rodata_kib": _kib(int(fp.total_const_rodata_bytes)),
                "total_state_ram_bytes": int(fp.total_state_ram_bytes),
                "total_state_ram_kib": _kib(int(fp.total_state_ram_bytes)),
                "rodata_within_budget": int(fp.total_const_rodata_bytes) <= IMPACT_H0_BUDGET_RODATA_BYTES,
                "state_ram_within_budget": int(fp.total_state_ram_bytes) <= IMPACT_H0_BUDGET_STATE_RAM_BYTES,
            },
            "impact_h04_fp32": {
                "learned_param_bytes": int(fp4.learned_param_bytes),
                "cad_surface_table_bytes": int(fp4.cad_surface_table_bytes),
                "rigid_body_const_bytes": int(fp4.rigid_body_const_bytes),
                "streaming_buffer_bytes": int(fp4.streaming_buffer_bytes),
                "working_scratch_bytes": int(fp4.working_scratch_bytes),
                "total_const_rodata_bytes": int(fp4.total_const_rodata_bytes),
                "total_const_rodata_kib": _kib(int(fp4.total_const_rodata_bytes)),
                "total_state_ram_bytes": int(fp4.total_state_ram_bytes),
                "total_state_ram_kib": _kib(int(fp4.total_state_ram_bytes)),
                "rodata_within_budget": int(fp4.total_const_rodata_bytes) <= IMPACT_H0_BUDGET_RODATA_BYTES,
                "state_ram_within_budget": int(fp4.total_state_ram_bytes) <= IMPACT_H0_BUDGET_STATE_RAM_BYTES,
            },
            "virtual_bumper_logic": {
                "state_struct_bytes": vb_state_bytes,
                "state_struct_kib": _kib(vb_state_bytes),
                "event_struct_bytes": vb_event_bytes,
                "event_ring_slots": 8,
                "esp32_allocation": "psram_single_boot_calloc_zero_internal_dram_arrays",
            },
            "ball_policy_fp32": {
                "working_ram_bytes": bp_ram,
                "working_ram_kib": _kib(bp_ram),
                "canonical_b5_h5_hid24_phase1": {
                    "input_dim": int(bp_lib.ball_policy_input_dim(ctypes.byref(b5_canonical))),
                    "param_bytes": bp_param_canonical,
                    "param_kib": _kib(bp_param_canonical),
                    "within_budget": bp_param_canonical <= BALL_POLICY_BUDGET_PARAM_BYTES,
                },
                "max_b5_h10_hid24_phase1": {
                    "input_dim": int(bp_lib.ball_policy_input_dim(ctypes.byref(b5_max))),
                    "param_bytes": bp_param_max,
                    "param_kib": _kib(bp_param_max),
                    "within_budget": bp_param_max <= BALL_POLICY_BUDGET_PARAM_BYTES,
                },
                "working_ram_within_budget": bp_ram <= BALL_POLICY_BUDGET_RAM_BYTES,
            },
        }


def run_xtensa_audit(
    *,
    image: str,
    runtime: str,
    dry_run: bool,
    include_host_footprints: bool = True,
) -> dict[str, Any]:
    """Run (or dry-run) the Xtensa ESP32 LX6 cross-compilation & section size audit."""
    resolved_runtime = _detect_runtime(runtime)
    plan = build_compile_plan()
    vb_plan = build_virtual_bumper_compile_plan()

    if dry_run:
        container_cmd = [
            resolved_runtime,
            "run",
            "--rm",
            "--userns=keep-id",
            "--security-opt",
            "label=disable",
            "-v",
            "<work>:/work",
            "-v",
            f"{ROOT}:/openmbot:ro",
            image,
            "bash",
            "-lc",
            "<compile-and-size-script>",
        ]
        return {
            "dry_run": True,
            "xtensa_lx6_static_elf_measured": False,
            **HONESTY_FLAGS_BASE,
            "runtime": resolved_runtime,
            "image": image,
            "cflags_common": list(XTENSA_COMMON_FLAGS),
            "opt_levels": [f"-{o}" for o in OPT_LEVELS],
            "container_command_template": container_cmd,
            "compile_plan": plan,
            "virtual_bumper_compile_plan": vb_plan,
            "budgets": {
                "data_bytes_max": 0,
                "bss_bytes_max": 0,
                "impact_h0_rodata_bytes_max": IMPACT_H0_BUDGET_RODATA_BYTES,
                "impact_h0_state_ram_bytes_max": IMPACT_H0_BUDGET_STATE_RAM_BYTES,
                "ball_policy_param_bytes_max": BALL_POLICY_BUDGET_PARAM_BYTES,
                "ball_policy_ram_bytes_max": BALL_POLICY_BUDGET_RAM_BYTES,
            },
        }

    if not shutil.which(resolved_runtime):
        raise RuntimeError(f"Container runtime '{resolved_runtime}' not found on PATH")

    all_steps = plan + vb_plan
    with tempfile.TemporaryDirectory(prefix="openmbot_xtensa_audit_") as tmp:
        work_dir = pathlib.Path(tmp)
        (work_dir / "imu_range_stub.c").write_text(IMU_RANGE_STUB_C, encoding="utf-8")
        (work_dir / "virtual_bumper_stub.c").write_text(VIRTUAL_BUMPER_STUB_C, encoding="utf-8")

        lines = [
            "set -euo pipefail",
            "xtensa-esp32-elf-gcc --version | head -n 1 > /work/gcc_version.txt",
        ]
        for step in all_steps:
            tag = f"{step['target']}_{step['opt_key']}"
            lines.append(shlex.join(step["compile_cmd"]))
            lines.append(f"{shlex.join(step['size_sysv_cmd'])} > /work/{tag}.sysv.txt")
            lines.append(f"{shlex.join(step['size_berkeley_cmd'])} > /work/{tag}.berkeley.txt")

        inner_script = "\n".join(lines) + "\n"
        (work_dir / "run_audit.sh").write_text(inner_script, encoding="utf-8")

        container_cmd = [
            resolved_runtime,
            "run",
            "--rm",
            "--userns=keep-id",
            "--security-opt",
            "label=disable",
            "-v",
            f"{work_dir}:/work",
            "-v",
            f"{ROOT}:/openmbot:ro",
            image,
            "bash",
            "/work/run_audit.sh",
        ]
        proc = subprocess.run(
            container_cmd,
            capture_output=True,
            text=True,
            timeout=300,
        )
        if proc.returncode != 0:
            raise RuntimeError(
                f"Xtensa cross-compile audit failed (exit {proc.returncode}):\n"
                f"STDOUT:\n{proc.stdout}\nSTDERR:\n{proc.stderr}"
            )

        gcc_version = (work_dir / "gcc_version.txt").read_text(encoding="utf-8").strip()
        results: dict[str, dict[str, Any]] = {}
        all_passed = True

        for step in all_steps:
            tag = f"{step['target']}_{step['opt_key']}"
            sysv_txt = (work_dir / f"{tag}.sysv.txt").read_text(encoding="utf-8")
            berk_txt = (work_dir / f"{tag}.berkeley.txt").read_text(encoding="utf-8")
            sysv_sections = parse_sysv_size(sysv_txt)
            berkeley = parse_berkeley_size(berk_txt)
            summary = summarize_elf_sections(sysv_sections, berkeley)
            budget = check_target_budget(step["target"], summary)
            all_passed = all_passed and budget["passed"]
            results.setdefault(step["opt"], {})[step["target"]] = {
                "source": step["source_repo"],
                "compile_cmd": step["compile_cmd"],
                "elf": summary,
                "budget": budget,
            }

        host_footprints = collect_host_footprints() if include_host_footprints else {"available": False}
        if host_footprints.get("available"):
            h0_fp = host_footprints["impact_h0_fp32"]
            h04_fp = host_footprints["impact_h04_fp32"]
            bp_fp = host_footprints["ball_policy_fp32"]
            all_passed = (
                all_passed
                and h0_fp["rodata_within_budget"]
                and h0_fp["state_ram_within_budget"]
                and h04_fp["rodata_within_budget"]
                and h04_fp["state_ram_within_budget"]
                and bp_fp["working_ram_within_budget"]
                and bp_fp["canonical_b5_h5_hid24_phase1"]["within_budget"]
                and bp_fp["max_b5_h10_hid24_phase1"]["within_budget"]
            )

        return {
            "dry_run": False,
            "xtensa_lx6_static_elf_measured": True,
            **HONESTY_FLAGS_BASE,
            "all_budgets_passed": all_passed,
            "runtime": resolved_runtime,
            "image": image,
            "compiler_version": gcc_version,
            "cflags_common": list(XTENSA_COMMON_FLAGS),
            "opt_levels": [f"-{o}" for o in OPT_LEVELS],
            "results": results,
            "host_struct_footprints": host_footprints,
        }


def parse_args(argv: list[str] | None = None) -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description=(
            "Cross-compile OpenMBot FP32 kernels (impact_h0_fp32.c, ball_policy_fp32.c) and "
            "imu_range.h stub with xtensa-esp32-elf-gcc and audit static ELF section footprints."
        )
    )
    parser.add_argument(
        "--image",
        default=DEFAULT_IMAGE,
        help=f"Espressif IDF container image (default: {DEFAULT_IMAGE})",
    )
    parser.add_argument(
        "--runtime",
        choices=("auto", "podman", "docker"),
        default="auto",
        help="Container runtime to use (default: auto, preferring podman)",
    )
    parser.add_argument(
        "--out",
        type=pathlib.Path,
        default=None,
        help="Optional path to write the JSON audit report",
    )
    parser.add_argument(
        "--dry-run",
        action="store_true",
        help="Print the planned cross-compile matrix as JSON without invoking Podman/Docker",
    )
    return parser.parse_args(argv)


def main(argv: list[str] | None = None) -> int:
    args = parse_args(argv)
    report = run_xtensa_audit(
        image=args.image,
        runtime=args.runtime,
        dry_run=args.dry_run,
    )
    payload = json.dumps(report, indent=2, sort_keys=False) + "\n"
    if args.out is not None:
        args.out.parent.mkdir(parents=True, exist_ok=True)
        args.out.write_text(payload, encoding="utf-8")
    sys.stdout.write(payload)
    if not args.dry_run and not report.get("all_budgets_passed", False):
        return 1
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
