#!/usr/bin/env python3
"""Bounded real-world validation & production promotion gate harness (Refs #127, #151).

Evaluates strictly bounded hardware bench captures across six sequential gates (G0..G5)
before promoting the Dec 18-20 simulation/firmware developments into the default production
path:
  * G0 (preflight):     repo freeze pack, opt-in build flag discipline, local backup check
  * G1 (profile-check): disarmed ESP32 LX6 runtime p99/max latency, zero heap, host parity
  * G2 (tap-bench):     disarmed 200 Hz +-8g IMU + 16 kHz mic tap & distractor FPR check
  * G3 (sonar-bench):   bounded floor sweep + 0.8 m drive-by + hard-brake replay via ForwardModelEM
  * G4 (tactile-crawl): bounded <= 0.14 m/s low-curb bump vs external-nudge zero-phantom check
  * G5 (ball-passive):  strictly passive real-ball sysid provenance & ringdown fit check

Independent promotion tracks (per AGENTS.md: safety limits on one stream never block another):
  * Track 1 (Host Probabilistic Sonar & Clear-Path):          requires G0 + G3
  * Track 2 (Firmware +-8g IMU + H0.4 Virtual Bumper + SLAM): requires G0 + G1 + G2 + G3 + G4
  * Track 3 (Ball-Balance Passive Qualification):             requires G0 + G1 + G5

Strictly host-side validation — issues ZERO motor commands and authorizes ZERO physical actuation.
"""
from __future__ import annotations

import argparse
from dataclasses import asdict, dataclass
import datetime as _dt
import json
import math
from pathlib import Path
import sys
from typing import Any, Mapping, Sequence

import numpy as np

REPO_ROOT = Path(__file__).resolve().parents[1]
if str(REPO_ROOT) not in sys.path:
    sys.path.insert(0, str(REPO_ROOT))

from openmbot.probabilistic_map import ForwardModelEMMap, extract_clear_path_view  # noqa: E402
from openmbot.sparse_map import SparseMap  # noqa: E402


SCHEMA_VERSION = "openmbot.real_world_rollout_ledger.v1"
EVIDENCE_DIR = REPO_ROOT / "docs" / "evidence" / "2026-12-19-m4-freeze"

REQUIRED_FROZEN_ARTIFACTS = (
    "README.md",
    "xtensa_lx6_footprint.json",
    "impact_imu_sweep_m1.json",
    "impact_scaling_m2_m4.json",
    "vb_shootout_summary.json",
    "slam_nav_impact_tuning.json",
    "maze_zero_phantom_benchmark.json",
    "probabilistic_mapping_benchmark.json",
    "near_far_clear_path_benchmark.json",
    "mujoco_open_space_clutter_benchmark.json",
    "gazebo_procedural_clutter_xval.json",
    "ball_map_elites.json",
    "ball_distill_b5_summary.json",
    "ball_distill_b5.h",
    "ball_cross_physics_audit.json",
    "ball_b0_b3_multiseed_summary.json",
)

# Bounded physical trial caps enforced by every validator
BOUNDED_LIMITS = {
    "G1_motors_disarmed_required": True,
    "G1_h04_p99_ms_max": 1.0,
    "G1_h04_max_ms_max": 2.0,
    "G1_ball_p99_ms_max": 0.5,
    "G1_host_parity_max_err": 1e-4,
    "G2_motors_disarmed_required": True,
    "G2_min_tap_trials": 12,
    "G2_min_distractor_trials": 8,
    "G2_max_clipping_rate": 0.0,
    "G2_min_mic_snr_db": 8.0,
    "G2_max_distractor_fpr": 0.10,
    "G2_min_region_accuracy": 0.75,
    "G3_max_linear_mps": 0.18,
    "G3_max_travel_m": 1.25,
    "G3_min_doorway_horizon_ratio": 0.80,
    "G3_max_brake_phantoms": 0,
    "G4_max_linear_mps": 0.14,
    "G4_max_travel_m": 0.65,
    "G4_max_lease_stop_ms": 150.0,
    "G4_min_curb_stamp_rate": 1.0,
    "G4_max_curb_err_cm": 12.0,
    "G4_max_external_nudge_phantoms": 0,
    "G5_motors_disarmed_required": True,
    "G5_max_freq_err_pct": 15.0,
    "G5_max_damping_rel_err": 0.30,
}

PROMOTION_TRACKS = {
    "track1_host_probabilistic_sonar": {
        "description": "Host/Python ForwardModelEMMap, PolarClearPathView, and SparseMap.tuned() in NavStack",
        "required_gates": ("G0", "G3"),
        "production_targets": (
            "openmbot/nav/stack.py",
            "openmbot/sparse_map.py",
            "openmbot/probabilistic_map.py",
        ),
    },
    "track2_firmware_virtual_bumper_slam": {
        "description": "ESP32 +-8g IMU default, OPENMBOT_IMPACT_H0=1 H0.4 virtual bumper, and wait-free C SLAM tactile map",
        "required_gates": ("G0", "G1", "G2", "G3", "G4"),
        "production_targets": (
            "firmware/core/micropython.cmake",
            "firmware/core/drivers/imu_range.h",
            "firmware/core/virtual_bumper.c",
            "firmware/core/slam/slam_pipeline.c",
        ),
    },
    "track3_ball_passive_qualification": {
        "description": "Passive real-ball system identification (still requires separate active-motion sign-off before actuation)",
        "required_gates": ("G0", "G1", "G5"),
        "production_targets": (
            "firmware/core/ball_policy_fp32.c",
            "docs/evidence/2026-12-19-m4-freeze/ball_distill_b5.h",
        ),
    },
}


@dataclass(frozen=True)
class GateResult:
    gate: str
    passed: bool
    checks: dict[str, bool]
    metrics: dict[str, Any]
    reasons: tuple[str, ...]

    def to_dict(self) -> dict[str, Any]:
        return {
            "gate": self.gate,
            "status": "pass" if self.passed else "fail",
            "passed": self.passed,
            "checks": dict(self.checks),
            "metrics": dict(self.metrics),
            "reasons": list(self.reasons),
            "checked_at_utc": _dt.datetime.now(_dt.timezone.utc).strftime("%Y-%m-%dT%H:%M:%SZ"),
        }


def _fail_reasons(checks: Mapping[str, bool]) -> tuple[str, ...]:
    return tuple(f"failed:{k}" for k, ok in checks.items() if not ok)


# ------------------------------------------------------------------ Gate Validators (G0..G5)


def check_g0_preflight(
    *,
    repo_root: Path = REPO_ROOT,
    backup_verified: bool = False,
    ota_rollback_verified: bool = False,
    battery_v: float | None = None,
) -> GateResult:
    """G0: Verify frozen evidence artifacts, opt-in firmware defaults, and optional device preflight inputs."""
    ev_dir = repo_root / "docs" / "evidence" / "2026-12-19-m4-freeze"
    missing_artifacts = [name for name in REQUIRED_FROZEN_ARTIFACTS if not (ev_dir / name).is_file()]

    cmake_path = repo_root / "firmware" / "core" / "micropython.cmake"
    cmake_text = cmake_path.read_text(encoding="utf-8") if cmake_path.is_file() else ""
    # Confirm experimental firmware kernels remain strictly opt-in until promoted
    h0_opt_in = 'if("$ENV{OPENMBOT_IMPACT_H0}" STREQUAL "1")' in cmake_text
    ball_opt_in = 'if("$ENV{OPENMBOT_BALL_POLICY}" STREQUAL "1")' in cmake_text

    footprint_path = ev_dir / "xtensa_lx6_footprint.json"
    footprint = json.loads(footprint_path.read_text(encoding="utf-8")) if footprint_path.is_file() else {}
    static_elf_ok = bool(footprint.get("xtensa_lx6_static_elf_measured", False))

    checks: dict[str, bool] = {
        "frozen_evidence_pack_complete": len(missing_artifacts) == 0,
        "firmware_h0_opt_in_guarded": h0_opt_in,
        "firmware_ball_opt_in_guarded": ball_opt_in,
        "xtensa_static_elf_audited": static_elf_ok,
    }
    if battery_v is not None:
        checks["battery_voltage_ge_3_6v"] = math.isfinite(battery_v) and battery_v >= 3.6
        checks["local_flash_backup_verified"] = bool(backup_verified)
        checks["ota_rollback_slot_verified"] = bool(ota_rollback_verified)

    metrics = {
        "missing_artifacts": missing_artifacts,
        "artifact_count": len(REQUIRED_FROZEN_ARTIFACTS) - len(missing_artifacts),
        "esp32_lx6_runtime_cycles_measured": bool(footprint.get("esp32_lx6_runtime_cycles_measured", False)),
        "device_preflight_attached": battery_v is not None,
    }
    return GateResult("G0", all(checks.values()), checks, metrics, _fail_reasons(checks))


def check_g1_profile(record: Mapping[str, Any]) -> GateResult:
    """G1: Validate disarmed ESP32 LX6 runtime latency, memory, and host FP32 parity capture."""
    motors_disarmed = bool(record.get("motors_disarmed", False))
    h04_p99 = float(record.get("h04_p99_ms", math.inf))
    h04_max = float(record.get("h04_max_ms", math.inf))
    ball_p99 = float(record.get("ball_p99_ms", math.inf))
    parity_err = float(record.get("host_parity_max_err", math.inf))
    zero_heap = bool(record.get("zero_heap_allocs", False))
    slam_drops = int(record.get("slam_feed_drops", 1))
    accel_fs_g = int(record.get("imu_accel_fs_g_readback", 0))

    checks = {
        "motors_disarmed": motors_disarmed,
        "imu_8g_readback_confirmed": accel_fs_g == 8,
        "h04_p99_le_1ms": math.isfinite(h04_p99) and 0.0 < h04_p99 <= BOUNDED_LIMITS["G1_h04_p99_ms_max"],
        "h04_max_le_2ms": math.isfinite(h04_max) and 0.0 < h04_max <= BOUNDED_LIMITS["G1_h04_max_ms_max"],
        "ball_p99_le_0_5ms": math.isfinite(ball_p99) and 0.0 < ball_p99 <= BOUNDED_LIMITS["G1_ball_p99_ms_max"],
        "host_fp32_parity_le_1e4": math.isfinite(parity_err) and 0.0 <= parity_err <= BOUNDED_LIMITS["G1_host_parity_max_err"],
        "zero_heap_allocs": zero_heap,
        "slam_feed_zero_drops": slam_drops == 0,
    }
    metrics = {
        "h04_p99_ms": h04_p99,
        "h04_max_ms": h04_max,
        "ball_p99_ms": ball_p99,
        "host_parity_max_err": parity_err,
        "slam_feed_drops": slam_drops,
        "imu_accel_fs_g_readback": accel_fs_g,
    }
    return GateResult("G1", all(checks.values()), checks, metrics, _fail_reasons(checks))


def check_g2_tap_bench(record: Mapping[str, Any]) -> GateResult:
    """G2: Validate disarmed passive chassis hand-tap grid & negative distractor bench capture."""
    motors_disarmed = bool(record.get("motors_disarmed", False))
    taps: Sequence[Mapping[str, Any]] = record.get("tap_trials", ())
    distractors: Sequence[Mapping[str, Any]] = record.get("distractor_trials", ())

    n_taps = len(taps)
    n_dist = len(distractors)
    clipped = sum(1 for t in taps if bool(t.get("imu_clipped", False)))
    clip_rate = clipped / max(n_taps, 1)
    snr_vals = [float(t["mic_snr_db"]) for t in taps if "mic_snr_db" in t and math.isfinite(float(t["mic_snr_db"]))]
    med_snr = float(np.median(snr_vals)) if snr_vals else -math.inf
    region_hits = sum(1 for t in taps if bool(t.get("region_correct", False)) and bool(t.get("detected", False)))
    region_acc = region_hits / max(n_taps, 1)

    dist_fp = sum(1 for d in distractors if bool(d.get("false_static_contact", False)))
    dist_fpr = dist_fp / max(n_dist, 1)
    audio_or_ext_phantoms = sum(
        1
        for d in distractors
        if str(d.get("kind", "")) in ("audio_only", "external_push") and bool(d.get("phantom_tactile_written", False))
    )

    checks = {
        "motors_disarmed": motors_disarmed,
        "sufficient_tap_trials": n_taps >= BOUNDED_LIMITS["G2_min_tap_trials"],
        "sufficient_distractor_trials": n_dist >= BOUNDED_LIMITS["G2_min_distractor_trials"],
        "zero_imu_clipping": clip_rate <= BOUNDED_LIMITS["G2_max_clipping_rate"],
        "onboard_mic_snr_ge_8db": math.isfinite(med_snr) and med_snr >= BOUNDED_LIMITS["G2_min_mic_snr_db"],
        "distractor_fpr_le_10pct": dist_fpr <= BOUNDED_LIMITS["G2_max_distractor_fpr"],
        "zero_audio_or_external_phantoms": audio_or_ext_phantoms == 0,
        "region_accuracy_ge_75pct": region_acc >= BOUNDED_LIMITS["G2_min_region_accuracy"],
    }
    metrics = {
        "n_tap_trials": n_taps,
        "n_distractor_trials": n_dist,
        "clip_rate": round(clip_rate, 4),
        "median_mic_snr_db": round(med_snr, 2) if math.isfinite(med_snr) else None,
        "region_accuracy": round(region_acc, 4),
        "distractor_fpr": round(dist_fpr, 4),
        "audio_or_ext_phantoms": audio_or_ext_phantoms,
    }
    return GateResult("G2", all(checks.values()), checks, metrics, _fail_reasons(checks))


def check_g3_sonar_bench(record: Mapping[str, Any]) -> GateResult:
    """G3: Validate bounded floor sonar sweep + <=1.25 m drive-by + hard-brake distractor replay."""
    max_v = float(record.get("max_linear_mps", math.inf))
    travel_m = float(record.get("total_travel_m", math.inf))
    brake_phantoms = int(record.get("hard_brake_phantom_obstacles", 1))
    true_doorway_m = float(record.get("true_corridor_horizon_m", 2.0))
    bounds = tuple(float(v) for v in record.get("bounds", (-1.0, 3.2, -1.5, 1.5)))
    eval_pose = tuple(float(v) for v in record.get("eval_pose_xyyaw", (0.0, 0.0, 0.0)))
    samples: Sequence[Mapping[str, Any]] = record.get("samples", ())

    em = ForwardModelEMMap(bounds, res=0.04, near_far_stratified=True, kinematic_cone_edge=True)
    sm = SparseMap.tuned(resolution_m=0.04)
    finite_ok = True
    for s in samples:
        t = float(s["t"])
        sx, sy, yaw = float(s["sx"]), float(s["sy"]), float(s["yaw"])
        pv = tuple(float(v) for v in s.get("pivot", (sx, sy)))
        r = s.get("range_m")
        em.add_sample(t, sx, sy, yaw, r, pivot=pv)
        sm.add_sample(t, sx, sy, yaw, r, pivot=pv)

    p = em.solve_em(n_iters=5)
    finite_ok = bool(np.all(np.isfinite(p)))
    view = extract_clear_path_view(em, eval_pose, bounds=bounds, res=0.04, n_bins=72)
    horizon_ratio = min(1.0, view.max_verified_clear_m / max(true_doorway_m, 1e-6))

    checks = {
        "bounded_speed_le_0_18_mps": math.isfinite(max_v) and max_v <= BOUNDED_LIMITS["G3_max_linear_mps"] + 1e-6,
        "bounded_travel_le_1_25m": math.isfinite(travel_m) and travel_m <= BOUNDED_LIMITS["G3_max_travel_m"] + 1e-6,
        "non_empty_samples": len(samples) >= 20,
        "zero_nan_or_singular_faults": finite_ok,
        "zero_hard_brake_phantoms": brake_phantoms <= BOUNDED_LIMITS["G3_max_brake_phantoms"],
        "doorway_clear_horizon_ge_80pct": horizon_ratio >= BOUNDED_LIMITS["G3_min_doorway_horizon_ratio"],
    }
    metrics = {
        "n_samples": len(samples),
        "max_linear_mps": max_v,
        "total_travel_m": travel_m,
        "hard_brake_phantom_obstacles": brake_phantoms,
        "max_verified_clear_m": view.max_verified_clear_m,
        "true_corridor_horizon_m": true_doorway_m,
        "clear_horizon_ratio": round(horizon_ratio, 4),
        "passable_gaps_detected": len(view.passable_gaps),
        "kinematic_events": dict(em.kinematic_events),
        "sparse_tuned_updates": sm.updates,
    }
    return GateResult("G3", all(checks.values()), checks, metrics, _fail_reasons(checks))


def check_g4_tactile_crawl(record: Mapping[str, Any]) -> GateResult:
    """G4: Validate bounded <=0.14 m/s low-curb bump stamping vs external-nudge zero-phantom crawl."""
    max_v = float(record.get("max_linear_mps", math.inf))
    travel_m = float(record.get("max_trial_travel_m", math.inf))
    max_lease_stop_ms = float(record.get("max_lease_stop_ms", math.inf))
    curb_trials: Sequence[Mapping[str, Any]] = record.get("low_curb_trials", ())
    nudge_trials: Sequence[Mapping[str, Any]] = record.get("external_nudge_trials", ())

    n_curb = len(curb_trials)
    n_nudge = len(nudge_trials)
    curb_ok = sum(
        1
        for c in curb_trials
        if bool(c.get("stamped", False))
        and float(c.get("stamp_error_cm", math.inf)) <= BOUNDED_LIMITS["G4_max_curb_err_cm"]
        and bool(c.get("jolt_gate_active", False))
    )
    curb_rate = curb_ok / max(n_curb, 1)
    nudge_phantoms = sum(1 for n in nudge_trials if bool(n.get("phantom_stamped", False)))
    nudge_sweep_flagged = sum(1 for n in nudge_trials if bool(n.get("slam_flag_wanted", False)))

    checks = {
        "bounded_speed_le_0_14_mps": math.isfinite(max_v) and max_v <= BOUNDED_LIMITS["G4_max_linear_mps"] + 1e-6,
        "bounded_travel_le_0_65m": math.isfinite(travel_m) and travel_m <= BOUNDED_LIMITS["G4_max_travel_m"] + 1e-6,
        "lease_stop_le_150ms": math.isfinite(max_lease_stop_ms) and max_lease_stop_ms <= BOUNDED_LIMITS["G4_max_lease_stop_ms"],
        "at_least_3_low_curb_trials": n_curb >= 3,
        "at_least_3_external_nudge_trials": n_nudge >= 3,
        "low_curb_stamp_100pct_within_12cm": curb_rate >= BOUNDED_LIMITS["G4_min_curb_stamp_rate"],
        "zero_external_nudge_phantoms": nudge_phantoms <= BOUNDED_LIMITS["G4_max_external_nudge_phantoms"],
        "external_nudge_flags_slam_sweep": nudge_sweep_flagged == n_nudge and n_nudge > 0,
    }
    metrics = {
        "max_linear_mps": max_v,
        "max_trial_travel_m": travel_m,
        "max_lease_stop_ms": max_lease_stop_ms,
        "low_curb_passed": f"{curb_ok}/{n_curb}",
        "external_nudge_phantoms": nudge_phantoms,
        "external_nudge_sweep_flagged": f"{nudge_sweep_flagged}/{n_nudge}",
    }
    return GateResult("G4", all(checks.values()), checks, metrics, _fail_reasons(checks))


def check_g5_ball_passive(record: Mapping[str, Any]) -> GateResult:
    """G5: Validate strictly passive real-ball sysid provenance and passive sim-to-real ringdown fit."""
    motors_disarmed = bool(record.get("motors_disarmed", False))
    prov: Mapping[str, str] = record.get("parameter_provenance", {})
    critical_keys = ("rib_geometry_friction_anisotropy", "ball_viscoelastic_damping", "ball_inflation_stiffness")
    missing_or_assumed = [k for k in critical_keys if str(prov.get(k, "assumed")) not in ("measured", "fitted")]
    freq_err_pct = float(record.get("ringdown_freq_err_pct", math.inf))
    zeta_rel_err = float(record.get("damping_rel_err", math.inf))
    passive_fallout_ok = bool(record.get("passive_fallout_compared", False))

    checks = {
        "motors_disarmed": motors_disarmed,
        "critical_ball_params_measured_or_fitted": len(missing_or_assumed) == 0,
        "ringdown_freq_err_le_15pct": math.isfinite(freq_err_pct) and 0.0 <= freq_err_pct <= BOUNDED_LIMITS["G5_max_freq_err_pct"],
        "damping_rel_err_le_30pct": math.isfinite(zeta_rel_err) and 0.0 <= zeta_rel_err <= BOUNDED_LIMITS["G5_max_damping_rel_err"],
        "passive_fallout_trace_compared": passive_fallout_ok,
    }
    metrics = {
        "missing_or_assumed_params": missing_or_assumed,
        "ringdown_freq_err_pct": freq_err_pct,
        "damping_rel_err": zeta_rel_err,
        "passive_fallout_compared": passive_fallout_ok,
    }
    return GateResult("G5", all(checks.values()), checks, metrics, _fail_reasons(checks))


# ------------------------------------------------------------------ Ledger Management & Promotion Evaluation


def init_rollout_ledger(*, repo_root: Path = REPO_ROOT) -> dict[str, Any]:
    """Create a fresh fail-closed rollout ledger with live G0 host preflight and G1..G5 pending."""
    g0 = check_g0_preflight(repo_root=repo_root)
    return {
        "schema_version": SCHEMA_VERSION,
        "created_at_utc": _dt.datetime.now(_dt.timezone.utc).strftime("%Y-%m-%dT%H:%M:%SZ"),
        "physical_actuation_authorized": False,
        "esp32_lx6_runtime_cycles_measured": False,
        "bounded_limits": dict(BOUNDED_LIMITS),
        "gates": {
            "G0": {
                **g0.to_dict(),
                "status": "host_pass_device_pending",
                "passed": False,  # Requires device backup + rollback + battery >= 3.6 V to close G0 completely
                "device_preflight_required": True,
            },
            "G1": {"gate": "G1", "status": "pending", "passed": False, "checks": {}, "metrics": {}, "reasons": ["pending_hardware"]},
            "G2": {"gate": "G2", "status": "pending", "passed": False, "checks": {}, "metrics": {}, "reasons": ["pending_hardware"]},
            "G3": {"gate": "G3", "status": "pending", "passed": False, "checks": {}, "metrics": {}, "reasons": ["pending_hardware"]},
            "G4": {"gate": "G4", "status": "pending", "passed": False, "checks": {}, "metrics": {}, "reasons": ["pending_hardware"]},
            "G5": {"gate": "G5", "status": "pending", "passed": False, "checks": {}, "metrics": {}, "reasons": ["pending_hardware"]},
        },
    }


def evaluate_promotion(ledger: Mapping[str, Any]) -> dict[str, Any]:
    """Determine fail-closed production promotion readiness per independent track."""
    gates = ledger.get("gates", {})
    tracks_out: dict[str, Any] = {}
    for tid, spec in PROMOTION_TRACKS.items():
        req = spec["required_gates"]
        blocking = [g for g in req if not bool(gates.get(g, {}).get("passed", False))]
        tracks_out[tid] = {
            "description": spec["description"],
            "required_gates": list(req),
            "ready_for_production_integration": len(blocking) == 0,
            "blocking_gates": blocking,
            "production_targets": list(spec["production_targets"]),
        }
    return {
        "schema_version": "openmbot.promotion_readiness.v1",
        "esp32_lx6_runtime_cycles_measured": bool(gates.get("G1", {}).get("passed", False)),
        "all_tracks_ready": all(t["ready_for_production_integration"] for t in tracks_out.values()),
        "tracks": tracks_out,
    }


def _update_ledger(ledger_path: Path | None, result: GateResult) -> None:
    if ledger_path is None:
        return
    if ledger_path.is_file():
        ledger = json.loads(ledger_path.read_text(encoding="utf-8"))
    else:
        ledger = init_rollout_ledger()
    ledger["gates"][result.gate] = result.to_dict()
    if result.gate == "G1" and result.passed:
        ledger["esp32_lx6_runtime_cycles_measured"] = True
    ledger_path.parent.mkdir(parents=True, exist_ok=True)
    ledger_path.write_text(json.dumps(ledger, indent=2) + "\n", encoding="utf-8")


def main(argv: Sequence[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description=__doc__)
    sub = ap.add_subparsers(dest="cmd", required=True)

    p_init = sub.add_parser("init-ledger", help="initialize a fresh fail-closed rollout gate ledger JSON")
    p_init.add_argument("--out", type=Path, required=True)

    p_g0 = sub.add_parser("preflight", help="run G0 host & optional device preflight checks")
    p_g0.add_argument("--backup-verified", action="store_true")
    p_g0.add_argument("--ota-rollback-verified", action="store_true")
    p_g0.add_argument("--battery-v", type=float, default=None)
    p_g0.add_argument("--ledger", type=Path, default=None)

    for cmd_name, help_txt in (
        ("profile-check", "evaluate G1 disarmed ESP32 LX6 runtime profile JSON"),
        ("tap-bench", "evaluate G2 disarmed IMU+mic tap & distractor JSON"),
        ("sonar-bench", "evaluate G3 bounded floor sonar sweep/drive-by/brake JSON"),
        ("tactile-crawl", "evaluate G4 bounded <=0.14 m/s low-curb vs external-nudge JSON"),
        ("ball-passive", "evaluate G5 strictly passive real-ball sysid JSON"),
    ):
        p = sub.add_parser(cmd_name, help=help_txt)
        p.add_argument("--in", dest="input_path", type=Path, required=True)
        p.add_argument("--ledger", type=Path, default=None)

    p_prom = sub.add_parser("promote-check", help="evaluate per-track production promotion readiness from a ledger")
    p_prom.add_argument("--ledger", type=Path, required=True)

    args = ap.parse_args(argv)
    if args.cmd == "init-ledger":
        ledger = init_rollout_ledger()
        args.out.parent.mkdir(parents=True, exist_ok=True)
        args.out.write_text(json.dumps(ledger, indent=2) + "\n", encoding="utf-8")
        print(json.dumps(ledger, indent=2))
        return 0

    if args.cmd == "preflight":
        res = check_g0_preflight(
            backup_verified=args.backup_verified,
            ota_rollback_verified=args.ota_rollback_verified,
            battery_v=args.battery_v,
        )
        _update_ledger(args.ledger, res)
        print(json.dumps(res.to_dict(), indent=2))
        return 0 if res.passed else 1

    if args.cmd == "promote-check":
        ledger = json.loads(args.ledger.read_text(encoding="utf-8"))
        out = evaluate_promotion(ledger)
        print(json.dumps(out, indent=2))
        return 0 if out["all_tracks_ready"] else 1

    payload = json.loads(args.input_path.read_text(encoding="utf-8"))
    dispatch = {
        "profile-check": check_g1_profile,
        "tap-bench": check_g2_tap_bench,
        "sonar-bench": check_g3_sonar_bench,
        "tactile-crawl": check_g4_tactile_crawl,
        "ball-passive": check_g5_ball_passive,
    }
    res = dispatch[args.cmd](payload)
    _update_ledger(args.ledger, res)
    print(json.dumps(res.to_dict(), indent=2))
    return 0 if res.passed else 1


if __name__ == "__main__":
    raise SystemExit(main())
