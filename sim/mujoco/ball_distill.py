"""B5 distillation, sensor/temporal ablations, symbolic regression, and ESP32 export (P4).

Ingests a validated finalist teacher from a saved MAP-Elites report (or an
explicit opt-in seed fallback for smoke runs), collects closed-loop DAgger
rollouts on the coupled elastic ball with realistic releases, and compares:
1. Compact native FP32 temporal MLP students (20-200 ms observation history)
   across sensor-group and phase/contact ablations,
2. Sparse symbolic / polynomial feedback laws (via orthogonal matching pursuit),
3. Linear onboard baselines (hidden_dim=0),

enforces explicit PR #189 B5 acceptance criteria (<16 KiB params, <8 KiB working
RAM, <=5 pp recovery loss, no new critical failures, strict separation of Host
CPU benchmarks from pending ESP32 LX6 disarmed board measurements), selects the
smallest qualified student by parameter bytes, and exports its ready-to-compile
C99 header for `firmware/core/ball_policy_fp32.c`. No physical actuation.
"""

import argparse
import atexit
import ctypes
from dataclasses import asdict, dataclass
import json
import math
from pathlib import Path
import shutil
import subprocess
import sys
import tempfile

import mujoco
import numpy as np

from sim.mujoco.ball_balance import SHIELD_DT, WRITE_DT
from sim.mujoco.ball_controls import support_signature
from sim.mujoco.ball_map_elites import (
    DUTY_CAP,
    ElasticBouncePolicy,
    N_FEATURES,
    seed_policies,
)
from sim.mujoco.ball_randomization import BallInstanceSampler
from sim.mujoco.ball_release import TICKS_PER_WRITE, VirtualHandRelease


OBS_NAMES = (
    "roll_rad",
    "pitch_rad",
    "roll_rate_rad_s",
    "pitch_rate_rad_s",
    "yaw_rate_rad_s",
    "az_centered_mps2",
    "wheel_mean_rad_s",
    "wheel_diff_rad_s",
    "wheel_accel_rad_s2",
    "prev_common_duty",
    "prev_diff_duty",
)
OBS_DIM = len(OBS_NAMES)
PHASE_DIM = 3
MAX_HISTORY = 10
MAX_HIDDEN = 24
BUDGET_PARAM_BYTES = 16384
BUDGET_RAM_BYTES = 8192
# Exact sizeof(ball_policy_state_t) in firmware/core/ball_policy_fp32.h:
# ring[10][11] + input_scratch[113] + hidden_scratch[24] + 3 floats + 2 uint16_t
C99_STATE_RAM_BYTES = (MAX_HISTORY * OBS_DIM + (MAX_HISTORY * OBS_DIM + PHASE_DIM) + MAX_HIDDEN + 3) * 4 + 4
SYMBOLIC_WORKING_RAM_BYTES = (OBS_DIM + 16 + 2) * 4

DEFAULT_HISTORY_LENGTHS = (1, 3, 5, 10)  # 20, 60, 100, 200 ms at 50 Hz
DEFAULT_ABLATIONS = (
    "full",
    "no_vertical_accel",
    "no_gyro_roll_pitch",
    "no_wheel_accel",
    "no_prev_cmd",
    "no_phase_contact",
)

SENSOR_ABLATION_MASKS = {
    "full": np.ones(OBS_DIM, dtype=np.float32),
    "no_vertical_accel": np.array([1, 1, 1, 1, 1, 0, 1, 1, 1, 1, 1], dtype=np.float32),
    "no_gyro_roll_pitch": np.array([1, 1, 0, 0, 1, 1, 1, 1, 1, 1, 1], dtype=np.float32),
    "no_wheel_accel": np.array([1, 1, 1, 1, 1, 1, 1, 1, 0, 1, 1], dtype=np.float32),
    "no_prev_cmd": np.array([1, 1, 1, 1, 1, 1, 1, 1, 1, 0, 0], dtype=np.float32),
    "no_phase_contact": np.ones(OBS_DIM, dtype=np.float32),
}

ESP32_PENDING_STATUS = "pending_disarmed_board_replay_chassis_off_mocked_motors"


@dataclass(frozen=True)
class B5AcceptanceConfig:
    """Explicit PR #189 B5 acceptance thresholds for autonomous ESP32 distillation."""

    max_recovery_loss_pp: float = 5.0
    no_new_critical_failures: bool = True
    critical_failure_hold_fraction: float = 0.25
    max_param_bytes: int = BUDGET_PARAM_BYTES
    max_working_ram_bytes: int = BUDGET_RAM_BYTES
    target_control_hz: int = 50
    max_p99_inference_ms: float = 1.0
    max_core_cpu_pct: float = 5.0


def load_validated_teacher(
    report_path: Path | str,
    *,
    min_held_out_hold_s: float = 0.0,
    min_held_out_min_hold_s: float = 0.0,
    min_held_out_capture_rate: float = 0.0,
    max_fine_dt_s: float = 0.0005,
) -> tuple[ElasticBouncePolicy, dict]:
    """Load the best finalist backed by fine-step held-out `finalist_validation`."""
    path = Path(report_path)
    payload = json.loads(path.read_text())

    validations = payload.get("finalist_validation")
    if not isinstance(validations, list) or not validations:
        raise ValueError(
            f"MAP-Elites report {path} has no non-empty 'finalist_validation' entries."
        )

    elites = payload.get("archive", {}).get("elites", [])
    by_origin_cell: dict[tuple[str, tuple[int, ...]], dict] = {}
    by_origin: dict[str, dict] = {}
    for elite in elites:
        if "origin" not in elite or "weights" not in elite:
            continue
        origin = str(elite["origin"])
        cell = tuple(int(c) for c in elite.get("cell", ()))
        by_origin_cell[(origin, cell)] = elite
        by_origin.setdefault(origin, elite)

    qualified: list[tuple[tuple[float, float, float, float], dict, np.ndarray]] = []
    rejected_reasons: list[str] = []

    for idx, val in enumerate(validations):
        origin = str(val.get("origin", f"finalist_{idx}"))
        cell_raw = val.get("cell")
        if not isinstance(cell_raw, list):
            rejected_reasons.append(f"{origin}: missing cell")
            continue
        cell = tuple(int(c) for c in cell_raw)

        fine_dt = val.get("held_out_fine_dt_s")
        if fine_dt is None or not math.isfinite(float(fine_dt)) or float(fine_dt) > max_fine_dt_s + 1e-9:
            rejected_reasons.append(f"{origin}: fine_dt={fine_dt} exceeds {max_fine_dt_s}")
            continue

        try:
            mean_hold = float(val["held_out_mean_hold_s"])
            min_hold = float(val["held_out_min_hold_s"])
            cap_rate = float(val["held_out_capture_rate"])
            train_fit = float(val["train_fitness"])
        except (KeyError, TypeError, ValueError):
            rejected_reasons.append(f"{origin}: missing required held-out validation metrics")
            continue

        if not all(math.isfinite(v) for v in (mean_hold, min_hold, cap_rate, train_fit)):
            rejected_reasons.append(f"{origin}: non-finite validation metrics")
            continue
        if mean_hold < min_held_out_hold_s - 1e-12:
            rejected_reasons.append(
                f"{origin}: held_out_mean_hold_s={mean_hold:.3f} < {min_held_out_hold_s:.3f}"
            )
            continue
        if min_hold < min_held_out_min_hold_s - 1e-12:
            rejected_reasons.append(
                f"{origin}: held_out_min_hold_s={min_hold:.3f} < {min_held_out_min_hold_s:.3f}"
            )
            continue
        if cap_rate < min_held_out_capture_rate - 1e-12:
            rejected_reasons.append(
                f"{origin}: held_out_capture_rate={cap_rate:.3f} < {min_held_out_capture_rate:.3f}"
            )
            continue

        weights_raw = val.get("weights")
        if weights_raw is None:
            matched = by_origin_cell.get((origin, cell)) or by_origin.get(origin)
            weights_raw = matched.get("weights") if matched is not None else None
        if weights_raw is None:
            rejected_reasons.append(f"{origin}: weights not found in archive.elites")
            continue

        weights = np.asarray(weights_raw, dtype=np.float64)
        if weights.shape != (2, N_FEATURES) or not np.all(np.isfinite(weights)):
            rejected_reasons.append(f"{origin}: invalid weight shape/values {weights.shape}")
            continue

        rank_key = (cap_rate, min_hold, mean_hold, train_fit)
        qualified.append((rank_key, val, weights))

    if not qualified:
        detail = "; ".join(rejected_reasons[:5]) if rejected_reasons else "no candidates"
        raise ValueError(
            f"No validated MAP-Elites finalist in {path} met selection thresholds ({detail})."
        )

    qualified.sort(key=lambda item: item[0], reverse=True)
    _, best_val, best_weights = qualified[0]
    teacher = ElasticBouncePolicy(best_weights)
    provenance = {
        "teacher_kind": "validated_map_elites_finalist",
        "origin": str(best_val["origin"]),
        "cell": [int(c) for c in best_val["cell"]],
        "train_fitness": float(best_val["train_fitness"]),
        "held_out_fine_dt_s": float(best_val["held_out_fine_dt_s"]),
        "held_out_mean_hold_s": float(best_val["held_out_mean_hold_s"]),
        "held_out_min_hold_s": float(best_val["held_out_min_hold_s"]),
        "held_out_capture_rate": float(best_val["held_out_capture_rate"]),
        "source_report": str(path),
        "selection_thresholds": {
            "min_held_out_hold_s": float(min_held_out_hold_s),
            "min_held_out_min_hold_s": float(min_held_out_min_hold_s),
            "min_held_out_capture_rate": float(min_held_out_capture_rate),
            "max_fine_dt_s": float(max_fine_dt_s),
        },
        "candidates_considered": len(validations),
        "candidates_qualified": len(qualified),
    }
    return teacher, provenance


def load_seed_fallback_teacher(seed_index: int = 1) -> tuple[ElasticBouncePolicy, dict]:
    """Explicit opt-in seed teacher for smoke runs when no MAP-Elites report is provided."""
    seeds = seed_policies()
    if not 0 <= seed_index < len(seeds):
        raise ValueError(f"seed_index must be in [0, {len(seeds) - 1}], got {seed_index}")
    name, weights = seeds[seed_index]
    teacher = ElasticBouncePolicy(weights)
    provenance = {
        "teacher_kind": "seed_fallback",
        "origin": name,
        "cell": None,
        "train_fitness": None,
        "held_out_fine_dt_s": None,
        "held_out_mean_hold_s": None,
        "held_out_min_hold_s": None,
        "held_out_capture_rate": None,
        "source_report": None,
    }
    return teacher, provenance


class TemporalFeatureBuffer:
    """Bit-exact Python mirror of firmware/core/ball_policy_fp32.c ring buffer & phase estimator."""

    def __init__(self, history_len: int = 5, *, use_phase_features: bool = True,
                 ablation: str = "full"):
        if not 1 <= history_len <= MAX_HISTORY:
            raise ValueError("history_len must lie in [1, 10] (20-200 ms at 50 Hz)")
        if ablation not in SENSOR_ABLATION_MASKS:
            raise ValueError(f"Unknown ablation {ablation!r}; expected one of {tuple(SENSOR_ABLATION_MASKS)}")
        self.history_len = int(history_len)
        self.ablation = ablation
        self.use_phase_features = bool(use_phase_features) and (ablation != "no_phase_contact")
        self.mask = SENSOR_ABLATION_MASKS[ablation].copy()
        self.reset()

    @property
    def input_dim(self) -> int:
        return self.history_len * OBS_DIM + (PHASE_DIM if self.use_phase_features else 0)

    def reset(self):
        self.ring: list[np.ndarray] = []
        self.last_az = np.float32(0.0)
        self.contact_ema = np.float32(1.0)

    def push(self, obs11: np.ndarray) -> np.ndarray:
        cur = (np.asarray(obs11, dtype=np.float32) * self.mask).astype(np.float32)
        if not self.ring:
            self.ring = [cur.copy() for _ in range(MAX_HISTORY)]
        else:
            self.ring.insert(0, cur.copy())
            self.ring = self.ring[:MAX_HISTORY]

        az = np.float32(cur[5])
        d_az = np.float32(az - self.last_az)
        self.last_az = az
        norm_q = np.float32(math.hypot(float(az), float(d_az)))
        sin_p = np.float32(d_az / norm_q) if norm_q > 1e-4 else np.float32(0.0)
        cos_p = np.float32(az / norm_q) if norm_q > 1e-4 else np.float32(1.0)
        c_inst = np.float32(min(1.0, max(0.0, (float(az) + 6.0) / 6.0)))
        self.contact_ema = np.float32(0.70 * float(self.contact_ema) + 0.30 * float(c_inst))

        parts = self.ring[:self.history_len]
        if self.use_phase_features:
            parts = [*parts, np.array((sin_p, cos_p, self.contact_ema), dtype=np.float32)]
        return np.concatenate(parts).astype(np.float32)


def extract_onboard_obs11(trial, last_enc_deg, last_wheel_mean, prev_common, prev_diff,
                          *, rng=None, imu_noise_sd=(0.0, 0.0, 0.0)):
    data = trial.data
    w, x, y, z = data.qpos[trial.base_qpos + 3:trial.base_qpos + 7]
    up_x = 2.0 * (x * z - w * y)
    up_y = 2.0 * (y * z + w * x)
    up_z = 1.0 - 2.0 * (x * x + y * y)
    roll = math.atan2(up_y, up_z)
    pitch = math.atan2(up_x, math.hypot(up_y, up_z))
    base_dof = int(trial.model.joint("floating_base").dofadr[0])
    gx, gy, gz = (float(v) for v in data.qvel[base_dof + 3:base_dof + 6])
    az = float(data.qacc[base_dof + 2])

    if rng is not None and any(imu_noise_sd):
        n = rng.standard_normal(6)
        roll += math.radians(imu_noise_sd[0]) * n[0]
        pitch += math.radians(imu_noise_sd[0]) * n[1]
        gx += imu_noise_sd[1] * n[2]
        gy += imu_noise_sd[1] * n[3]
        gz += imu_noise_sd[1] * n[4]
        az += imu_noise_sd[2] * n[5]

    enc = np.rint(np.rad2deg(data.qpos[trial.wheel_angles]))
    rates = np.deg2rad(enc - last_enc_deg) / WRITE_DT
    w_mean = 0.5 * float(rates[0] + rates[1])
    w_diff = 0.5 * float(rates[1] - rates[0])
    w_acc = (w_mean - last_wheel_mean) / WRITE_DT
    obs = np.array(
        (roll, pitch, gx, -gy, gz, az, w_mean, w_diff, w_acc, prev_common, prev_diff),
        dtype=np.float32,
    )
    return obs, enc, w_mean


class CompactMlpStudent:
    """Fixed-size FP32 2-layer tanh MLP (or linear when hidden_dim=0) for ball_policy_fp32.c."""

    def __init__(self, history_len: int = 5, hidden_dim: int = 16, *,
                 use_phase_features: bool = True, ablation: str = "full", seed: int = 151):
        if not 1 <= history_len <= MAX_HISTORY:
            raise ValueError("history_len must lie in [1, 10] (20-200 ms at 50 Hz)")
        if ablation not in SENSOR_ABLATION_MASKS:
            raise ValueError(f"Unknown ablation {ablation!r}")
        self.history_len = int(history_len)
        self.hidden_dim = int(hidden_dim)
        self.ablation = ablation
        self.use_phase_features = bool(use_phase_features) and (ablation != "no_phase_contact")
        self.in_dim = self.history_len * OBS_DIM + (PHASE_DIM if self.use_phase_features else 0)
        rng = np.random.default_rng(seed)
        if self.hidden_dim == 0:
            self.w1 = np.zeros((2, self.in_dim), dtype=np.float32)
            self.b1 = np.zeros(2, dtype=np.float32)
            self.w2 = None
            self.b2 = None
        else:
            s1 = math.sqrt(1.0 / max(self.in_dim, 1))
            s2 = math.sqrt(1.0 / max(self.hidden_dim, 1))
            self.w1 = rng.normal(0.0, s1, size=(self.hidden_dim, self.in_dim)).astype(np.float32)
            self.b1 = np.zeros(self.hidden_dim, dtype=np.float32)
            self.w2 = rng.normal(0.0, s2, size=(2, self.hidden_dim)).astype(np.float32)
            self.b2 = np.zeros(2, dtype=np.float32)

    @property
    def param_bytes(self) -> int:
        if self.hidden_dim == 0:
            floats = self.w1.size + self.b1.size
        else:
            floats = self.w1.size + self.b1.size + self.w2.size + self.b2.size
        return int(floats * 4)

    @property
    def working_ram_bytes(self) -> int:
        return C99_STATE_RAM_BYTES

    def predict_common_diff(self, x: np.ndarray) -> np.ndarray:
        x32 = np.asarray(x, dtype=np.float32)
        if self.hidden_dim == 0:
            return x32 @ self.w1.T + self.b1
        h = np.tanh(x32 @ self.w1.T + self.b1)
        return h @ self.w2.T + self.b2

    def act_lr(self, x_vec: np.ndarray) -> tuple[np.ndarray, float, float]:
        cd = self.predict_common_diff(x_vec)
        common = float(np.clip(cd[0], -DUTY_CAP, DUTY_CAP))
        diff = float(np.clip(cd[1], -DUTY_CAP, DUTY_CAP))
        lr = np.clip(np.array((common - diff, common + diff), dtype=np.float32), -DUTY_CAP, DUTY_CAP)
        return lr, common, diff

    def fit(self, X: np.ndarray, Y_cd: np.ndarray, *, epochs: int = 120, lr: float = 0.02,
            l2: float = 1e-4) -> float:
        """Fit FP32 weights to teacher (common, diff) commands via ridge (hidden=0) or Adam."""
        X64 = np.asarray(X, dtype=np.float64)
        Y64 = np.asarray(Y_cd, dtype=np.float64)
        if self.hidden_dim == 0:
            aug = np.hstack((X64, np.ones((len(X64), 1))))
            reg = l2 * np.eye(aug.shape[1])
            reg[-1, -1] = 0.0
            sol = np.linalg.solve(aug.T @ aug + reg, aug.T @ Y64)
            self.w1 = sol[:-1].T.astype(np.float32)
            self.b1 = sol[-1].astype(np.float32)
            pred = self.predict_common_diff(X)
            return float(np.sqrt(np.mean((pred - Y_cd) ** 2)))

        params = [self.w1.astype(np.float64), self.b1.astype(np.float64),
                  self.w2.astype(np.float64), self.b2.astype(np.float64)]
        m = [np.zeros_like(p) for p in params]
        v = [np.zeros_like(p) for p in params]
        n = max(len(X64), 1)
        for step in range(1, epochs + 1):
            z1 = X64 @ params[0].T + params[1]
            h = np.tanh(z1)
            out = h @ params[2].T + params[3]
            err = (out - Y64) * (2.0 / n)

            gw2 = err.T @ h + l2 * params[2]
            gb2 = np.sum(err, axis=0)
            dh = (err @ params[2]) * (1.0 - h * h)
            gw1 = dh.T @ X64 + l2 * params[0]
            gb1 = np.sum(dh, axis=0)

            for idx, g in enumerate((gw1, gb1, gw2, gb2)):
                m[idx] = 0.9 * m[idx] + 0.1 * g
                v[idx] = 0.999 * v[idx] + 0.001 * (g * g)
                m_hat = m[idx] / (1.0 - 0.9**step)
                v_hat = v[idx] / (1.0 - 0.999**step)
                params[idx] -= lr * m_hat / (np.sqrt(v_hat) + 1e-8)

        self.w1, self.b1, self.w2, self.b2 = (p.astype(np.float32) for p in params)
        pred = self.predict_common_diff(X)
        return float(np.sqrt(np.mean((pred - Y_cd) ** 2)))

    def export_c_header(self, symbol_prefix: str = "ball_student") -> str:
        """Emit a ready-to-compile C99 static const header for ball_policy_fp32.h."""
        def _fmt(arr):
            return ", ".join(f"{float(v):.7e}f" for v in np.ravel(arr))

        lines = [
            "/* Auto-generated B5 native FP32 student weights (simulation/disarmed replay only). */",
            '#include "ball_policy_fp32.h"',
            f"static const float {symbol_prefix}_w1[{self.w1.size}] = {{{_fmt(self.w1)}}};",
            f"static const float {symbol_prefix}_b1[{self.b1.size}] = {{{_fmt(self.b1)}}};",
        ]
        if self.hidden_dim > 0:
            lines.append(f"static const float {symbol_prefix}_w2[{self.w2.size}] = {{{_fmt(self.w2)}}};")
            lines.append(f"static const float {symbol_prefix}_b2[{self.b2.size}] = {{{_fmt(self.b2)}}};")
            w2_ref, b2_ref = f"{symbol_prefix}_w2", f"{symbol_prefix}_b2"
        else:
            w2_ref, b2_ref = "NULL", "NULL"
        lines.extend([
            f"static const ball_policy_model_t {symbol_prefix}_model = {{",
            f"    .history_len = {self.history_len}u,",
            f"    .hidden_dim = {self.hidden_dim}u,",
            f"    .use_phase_features = {1 if self.use_phase_features else 0}u,",
            f"    .duty_cap = {DUTY_CAP:.4f}f,",
            f"    .w1 = {symbol_prefix}_w1,",
            f"    .b1 = {symbol_prefix}_b1,",
            f"    .w2 = {w2_ref},",
            f"    .b2 = {b2_ref},",
            "};",
            "",
        ])
        return "\n".join(lines)


class SymbolicLawStudent:
    """Sparse symbolic/polynomial feedback law fitted via Orthogonal Matching Pursuit."""

    def __init__(self, max_terms: int = 6):
        self.max_terms = int(max_terms)
        self.term_names: list[str] = []
        self.coeffs = np.zeros((2, 1), dtype=np.float32)

    @staticmethod
    def _basis(obs11: np.ndarray) -> tuple[list[str], np.ndarray]:
        o = np.asarray(obs11, dtype=np.float64)
        roll, pitch, gx, gy, gz, az, wm, wd, wa, pc, pd = (o[:, i] for i in range(OBS_DIM))
        names = [
            "1", "roll", "pitch", "gx", "gy", "gz", "az", "w_mean", "w_diff", "w_acc",
            "prev_common", "prev_diff", "w_mean*roll", "az*roll", "az*pitch", "roll*pitch",
        ]
        mat = np.column_stack((
            np.ones_like(roll), roll, pitch, gx, gy, gz, az, wm, wd, wa,
            pc, pd, wm * roll, az * roll, az * pitch, roll * pitch,
        ))
        return names, mat

    def fit(self, obs11_batch: np.ndarray, Y_cd: np.ndarray) -> float:
        names, Phi = self._basis(obs11_batch)
        self.term_names = names
        self.coeffs = np.zeros((2, Phi.shape[1]), dtype=np.float32)
        col_norms = np.linalg.norm(Phi, axis=0) + 1e-12
        Phi_norm = Phi / col_norms

        for out_idx in range(2):
            y = np.asarray(Y_cd[:, out_idx], dtype=np.float64)
            selected: list[int] = []
            residual = y.copy()
            for _ in range(min(self.max_terms, Phi.shape[1])):
                corr = np.abs(Phi_norm.T @ residual)
                for s in selected:
                    corr[s] = -1.0
                best = int(np.argmax(corr))
                if corr[best] <= 1e-9:
                    break
                selected.append(best)
                sub = Phi[:, selected]
                w_sub, *_ = np.linalg.lstsq(sub, y, rcond=None)
                residual = y - sub @ w_sub
            if selected:
                sub = Phi[:, selected]
                w_sub, *_ = np.linalg.lstsq(sub, y, rcond=None)
                for k, idx in enumerate(selected):
                    self.coeffs[out_idx, idx] = np.float32(w_sub[k])

        pred = (Phi @ self.coeffs.T).astype(np.float32)
        return float(np.sqrt(np.mean((pred - Y_cd) ** 2)))

    def act_lr(self, obs11: np.ndarray) -> tuple[np.ndarray, float, float]:
        _, phi = self._basis(np.asarray(obs11, dtype=np.float64).reshape(1, OBS_DIM))
        cd = (phi @ self.coeffs.T)[0]
        common = float(np.clip(cd[0], -DUTY_CAP, DUTY_CAP))
        diff = float(np.clip(cd[1], -DUTY_CAP, DUTY_CAP))
        lr = np.clip(np.array((common - diff, common + diff), dtype=np.float32), -DUTY_CAP, DUTY_CAP)
        return lr, common, diff

    def formula_strings(self) -> dict[str, str]:
        out = {}
        for idx, ch in enumerate(("common", "differential")):
            terms = [
                f"{float(self.coeffs[idx, j]):+.4f}*{name}"
                for j, name in enumerate(self.term_names)
                if abs(float(self.coeffs[idx, j])) > 1e-4
            ]
            out[ch] = " ".join(terms) if terms else "0.0"
        return out

    @property
    def param_bytes(self) -> int:
        return int(np.count_nonzero(np.abs(self.coeffs) > 1e-7) * 4)

    @property
    def working_ram_bytes(self) -> int:
        return SYMBOLIC_WORKING_RAM_BYTES

    def export_c_header(self, symbol_prefix: str = "ball_symbolic_student") -> str:
        """Emit a ready-to-compile, fail-closed C99 inline header for the sparse symbolic law."""
        def _c_expr(out_idx: int) -> str:
            parts = []
            for j, name in enumerate(self.term_names):
                c = float(self.coeffs[out_idx, j])
                if abs(c) <= 1e-7:
                    continue
                term = "1.0f" if name == "1" else f"({name})"
                parts.append(f"({c:.7e}f * {term})")
            return " + ".join(parts) if parts else "0.0f"

        lines = [
            "/* Auto-generated B5 native C99 sparse symbolic student law (simulation/disarmed replay only). */",
            "#include <math.h>",
            "#include <stdbool.h>",
            '#include "ball_policy_fp32.h"',
            "",
            f"static inline float {symbol_prefix}_clampf(float x, float lo, float hi) {{",
            "    return (x < lo) ? lo : ((x > hi) ? hi : x);",
            "}",
            "",
            f"static inline bool {symbol_prefix}_step(",
            "    const ball_policy_obs_t *obs,",
            "    float out_duty_lr[BALL_POLICY_OUT_DIM]",
            ") {",
            "    if (out_duty_lr == NULL) {",
            "        return false;",
            "    }",
            "    out_duty_lr[0] = 0.0f;",
            "    out_duty_lr[1] = 0.0f;",
            "    if (obs == NULL) {",
            "        return false;",
            "    }",
            "    const float roll = obs->roll_rad;",
            "    const float pitch = obs->pitch_rad;",
            "    const float gx = obs->roll_rate_rad_s;",
            "    const float gy = obs->pitch_rate_rad_s;",
            "    const float gz = obs->yaw_rate_rad_s;",
            "    const float az = obs->az_centered_mps2;",
            "    const float w_mean = obs->wheel_mean_rad_s;",
            "    const float w_diff = obs->wheel_diff_rad_s;",
            "    const float w_acc = obs->wheel_accel_rad_s2;",
            "    const float prev_common = obs->prev_common_duty;",
            "    const float prev_diff = obs->prev_diff_duty;",
            "    if (!isfinite(roll) || !isfinite(pitch) || !isfinite(gx) || !isfinite(gy) ||",
            "        !isfinite(gz) || !isfinite(az) || !isfinite(w_mean) || !isfinite(w_diff) ||",
            "        !isfinite(w_acc) || !isfinite(prev_common) || !isfinite(prev_diff)) {",
            "        return false;",
            "    }",
            "    (void)roll; (void)pitch; (void)gx; (void)gy; (void)gz; (void)az;",
            "    (void)w_mean; (void)w_diff; (void)w_acc; (void)prev_common; (void)prev_diff;",
            f"    const float common_raw = {_c_expr(0)};",
            f"    const float diff_raw = {_c_expr(1)};",
            "    if (!isfinite(common_raw) || !isfinite(diff_raw)) {",
            "        return false;",
            "    }",
            "    const float cap = BALL_POLICY_STOCK_DUTY_CAP;",
            f"    const float common = {symbol_prefix}_clampf(common_raw, -cap, cap);",
            f"    const float diff = {symbol_prefix}_clampf(diff_raw, -cap, cap);",
            f"    out_duty_lr[0] = {symbol_prefix}_clampf(common - diff, -cap, cap);",
            f"    out_duty_lr[1] = {symbol_prefix}_clampf(common + diff, -cap, cap);",
            "    return true;",
            "}",
            "",
        ]
        return "\n".join(lines)


class _C99BallPolicyModel(ctypes.Structure):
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


_C99_HOST_LIB_CACHE: dict[str, object] = {}


def _load_c99_host_lib() -> tuple[ctypes.CDLL | None, str | None, str | None]:
    """Compile firmware/core/ball_policy_fp32.c + tests/ball_policy_host.c once per process."""
    if "loaded" in _C99_HOST_LIB_CACHE:
        return (
            _C99_HOST_LIB_CACHE["so"],  # type: ignore[return-value]
            _C99_HOST_LIB_CACHE["compiler"],  # type: ignore[return-value]
            _C99_HOST_LIB_CACHE["error"],  # type: ignore[return-value]
        )

    cc = shutil.which("cc") or shutil.which("gcc")
    if cc is None:
        res = (None, None, "no C compiler (cc/gcc) found on PATH")
    elif sys.platform == "win32":
        res = (None, Path(cc).name, "host C99 shared-library benchmark requires POSIX clock_gettime")
    else:
        root = Path(__file__).resolve().parents[2]
        core = root / "firmware/core"
        host_c = root / "tests/ball_policy_host.c"
        if not (core / "ball_policy_fp32.c").exists() or not host_c.exists():
            res = (None, Path(cc).name, "ball_policy_fp32.c or tests/ball_policy_host.c not found")
        else:
            tmpdir = Path(tempfile.mkdtemp(prefix="openmbot_b5_host_"))
            atexit.register(shutil.rmtree, tmpdir, True)
            out_so = tmpdir / "ball_policy_host.so"
            try:
                subprocess.run(
                    [
                        cc, "-O2", "-std=c99", "-Wall", "-Wextra", "-Werror",
                        "-shared", "-fPIC", "-I", str(core),
                        str(core / "ball_policy_fp32.c"),
                        str(host_c),
                        "-o", str(out_so), "-lm",
                    ],
                    check=True,
                    capture_output=True,
                    text=True,
                    timeout=60,
                )
                so = ctypes.CDLL(str(out_so))
                so.ball_policy_param_bytes.argtypes = [ctypes.POINTER(_C99BallPolicyModel)]
                so.ball_policy_param_bytes.restype = ctypes.c_size_t
                so.ball_policy_working_ram_bytes.argtypes = []
                so.ball_policy_working_ram_bytes.restype = ctypes.c_size_t
                so.ball_policy_bench_ns.argtypes = [ctypes.POINTER(_C99BallPolicyModel), ctypes.c_long]
                so.ball_policy_bench_ns.restype = ctypes.c_double
                res = (so, Path(cc).name, None)
            except (subprocess.SubprocessError, OSError) as exc:
                res = (None, Path(cc).name, f"host C99 compile failed: {exc}")

    _C99_HOST_LIB_CACHE["loaded"] = True
    _C99_HOST_LIB_CACHE["so"], _C99_HOST_LIB_CACHE["compiler"], _C99_HOST_LIB_CACHE["error"] = res
    return res


def benchmark_student_c99_host(
    student: CompactMlpStudent,
    *,
    iterations: int = 2000,
    target_control_hz: int = 50,
) -> dict:
    """Benchmark a CompactMlpStudent on the Host CPU via firmware/core/ball_policy_fp32.c.

    Explicitly tagged `measured_on: "host_cpu"` and `satisfies_esp32_hw_gate: False`.
    Host timings are strictly separate from ESP32 LX6 board measurements.
    """
    if not isinstance(student, CompactMlpStudent):
        return {
            "available": False,
            "measured_on": "host_cpu",
            "satisfies_esp32_hw_gate": False,
            "reason": "student does not target ball_policy_fp32.c kernel",
            "mean_us": None,
            "est_50hz_cpu_pct": None,
            "c99_param_bytes": None,
            "c99_working_ram_bytes": None,
        }
    if student.hidden_dim > MAX_HIDDEN or not (1 <= student.history_len <= MAX_HISTORY):
        return {
            "available": False,
            "measured_on": "host_cpu",
            "satisfies_esp32_hw_gate": False,
            "reason": f"dimensions exceed C99 kernel limits (history={student.history_len}, hidden={student.hidden_dim})",
            "mean_us": None,
            "est_50hz_cpu_pct": None,
            "c99_param_bytes": None,
            "c99_working_ram_bytes": None,
        }

    so, compiler, err = _load_c99_host_lib()
    if so is None:
        return {
            "available": False,
            "measured_on": "host_cpu",
            "compiler": compiler,
            "satisfies_esp32_hw_gate": False,
            "reason": err,
            "mean_us": None,
            "est_50hz_cpu_pct": None,
            "c99_param_bytes": None,
            "c99_working_ram_bytes": None,
        }

    w1_flat = np.ascontiguousarray(student.w1, dtype=np.float32).ravel()
    b1_flat = np.ascontiguousarray(student.b1, dtype=np.float32).ravel()
    c_w1 = (ctypes.c_float * w1_flat.size)(*w1_flat.tolist())
    c_b1 = (ctypes.c_float * b1_flat.size)(*b1_flat.tolist())
    if student.hidden_dim > 0:
        w2_flat = np.ascontiguousarray(student.w2, dtype=np.float32).ravel()
        b2_flat = np.ascontiguousarray(student.b2, dtype=np.float32).ravel()
        c_w2 = (ctypes.c_float * w2_flat.size)(*w2_flat.tolist())
        c_b2 = (ctypes.c_float * b2_flat.size)(*b2_flat.tolist())
    else:
        c_w2 = None
        c_b2 = None

    model = _C99BallPolicyModel(
        student.history_len,
        student.hidden_dim,
        1 if student.use_phase_features else 0,
        float(DUTY_CAP),
        c_w1,
        c_b1,
        c_w2,
        c_b2,
    )
    c99_param_bytes = int(so.ball_policy_param_bytes(ctypes.byref(model)))
    c99_ram_bytes = int(so.ball_policy_working_ram_bytes())
    avg_ns = float(so.ball_policy_bench_ns(ctypes.byref(model), max(1, int(iterations))))
    mean_us = avg_ns / 1000.0
    period_us = 1_000_000.0 / float(max(1, target_control_hz))
    est_cpu_pct = (mean_us / period_us) * 100.0
    return {
        "available": True,
        "measured_on": "host_cpu",
        "compiler": compiler,
        "iterations": int(iterations),
        "mean_us": float(mean_us),
        "est_50hz_cpu_pct": float(est_cpu_pct),
        "c99_param_bytes": c99_param_bytes,
        "c99_working_ram_bytes": c99_ram_bytes,
        "satisfies_esp32_hw_gate": False,
        "note": "Host CPU timing is informative only and does NOT satisfy the ESP32 LX6 hardware profiling gate.",
    }


def pending_esp32_lx6_measurement(config: B5AcceptanceConfig) -> dict:
    """Explicit placeholder for unmeasured ESP32 LX6 disarmed board profiling."""
    return {
        "measured_on_esp32": False,
        "status": ESP32_PENDING_STATUS,
        "target_mcu": "ESP32-LX6",
        "target_control_hz": int(config.target_control_hz),
        "max_p99_inference_ms": float(config.max_p99_inference_ms),
        "p99_inference_ms": None,
        "max_inference_ms": None,
        "core_cpu_pct_at_50hz": None,
        "missed_deadlines": None,
        "flash_delta_bytes": None,
        "stack_heap_bytes": None,
        "note": (
            "Requires disarmed CyberPi ESP32 LX6 board replay with chassis power off "
            "and motor outputs mocked; host CPU benchmarks cannot satisfy this gate."
        ),
    }


def evaluate_b5_acceptance(
    teacher_eval: dict,
    student_eval: dict,
    *,
    param_bytes: int,
    working_ram_bytes: int,
    config: B5AcceptanceConfig | None = None,
    host_benchmark: dict | None = None,
    esp32_measurement: dict | None = None,
) -> dict:
    """Evaluate PR #189 B5 acceptance criteria with strict Host vs. ESP32 LX6 separation."""
    cfg = config if config is not None else B5AcceptanceConfig()

    teacher_cap = float(teacher_eval["capture_rate"])
    student_cap = float(student_eval["capture_rate"])
    recovery_loss_pp = float((teacher_cap - student_cap) * 100.0)

    duration_s = float(
        student_eval.get(
            "duration_s",
            teacher_eval.get("duration_s", max(float(teacher_eval.get("mean_hold_s", 1.0)), 1e-6)),
        )
    )
    crit_thresh_s = float(cfg.critical_failure_hold_fraction * duration_s)

    t_holds = teacher_eval.get("scenario_holds_s")
    s_holds = student_eval.get("scenario_holds_s")
    t_caps = teacher_eval.get("scenario_captured")
    s_caps = student_eval.get("scenario_captured")

    new_crit_indices: list[int] = []
    if isinstance(t_holds, list) and isinstance(s_holds, list) and len(t_holds) == len(s_holds) and len(t_holds) > 0:
        for idx, (th, sh) in enumerate(zip(t_holds, s_holds)):
            th_f, sh_f = float(th), float(sh)
            t_cap_i = bool(t_caps[idx]) if isinstance(t_caps, list) and idx < len(t_caps) else (th_f >= crit_thresh_s)
            s_cap_i = bool(s_caps[idx]) if isinstance(s_caps, list) and idx < len(s_caps) else (sh_f >= crit_thresh_s)
            teacher_held = t_cap_i or (th_f >= crit_thresh_s)
            student_critical = (not math.isfinite(sh_f)) or ((not s_cap_i) and (sh_f < crit_thresh_s - 1e-9))
            if teacher_held and student_critical:
                new_crit_indices.append(idx)
    else:
        t_min = float(teacher_eval.get("min_hold_s", 0.0))
        s_min = float(student_eval.get("min_hold_s", 0.0))
        if (not math.isfinite(s_min)) or (t_min >= crit_thresh_s and s_min < crit_thresh_s - 1e-9):
            new_crit_indices.append(0)

    rec_ok = bool(math.isfinite(recovery_loss_pp) and recovery_loss_pp <= cfg.max_recovery_loss_pp + 1e-9)
    crit_ok = bool((len(new_crit_indices) == 0) if cfg.no_new_critical_failures else True)
    param_ok = bool(0 <= int(param_bytes) <= cfg.max_param_bytes)
    ram_ok = bool(0 <= int(working_ram_bytes) <= cfg.max_working_ram_bytes)
    sim_passed = bool(rec_ok and crit_ok and param_ok and ram_ok)

    # Host CPU benchmark is always stored separately and NEVER satisfies ESP32 LX6 gates.
    if host_benchmark is None:
        host_bench_out = {
            "available": False,
            "measured_on": "host_cpu",
            "satisfies_esp32_hw_gate": False,
            "mean_us": None,
            "est_50hz_cpu_pct": None,
        }
    else:
        host_bench_out = dict(host_benchmark)
        host_bench_out["measured_on"] = "host_cpu"
        host_bench_out["satisfies_esp32_hw_gate"] = False

    # ESP32 LX6 hardware profiling gate requires explicit real-board measurement.
    if esp32_measurement is not None and esp32_measurement.get("measured_on_esp32") is True:
        esp32_out = dict(esp32_measurement)
        p99_ms = esp32_out.get("p99_inference_ms")
        cpu_pct = esp32_out.get("core_cpu_pct_at_50hz")
        missed = esp32_out.get("missed_deadlines")
        p99_ok = bool(p99_ms is not None and math.isfinite(float(p99_ms)) and float(p99_ms) <= cfg.max_p99_inference_ms)
        cpu_ok = bool(cpu_pct is not None and math.isfinite(float(cpu_pct)) and float(cpu_pct) <= cfg.max_core_cpu_pct)
        deadlines_ok = bool(missed is not None and int(missed) == 0)
        hw_passed = bool(p99_ok and cpu_ok and deadlines_ok)
    else:
        esp32_out = pending_esp32_lx6_measurement(cfg)
        p99_ok = None
        cpu_ok = None
        deadlines_ok = None
        hw_passed = False

    return {
        "config": asdict(cfg),
        "recovery_loss_pp": recovery_loss_pp,
        "critical_failure_threshold_s": crit_thresh_s,
        "new_critical_failure_count": len(new_crit_indices),
        "new_critical_failure_indices": new_crit_indices,
        "param_bytes": int(param_bytes),
        "working_ram_bytes": int(working_ram_bytes),
        "gates": {
            "recovery_loss_within_5pp": rec_ok,
            "no_new_critical_failures": crit_ok,
            "param_bytes_within_budget": param_ok,
            "working_ram_within_budget": ram_ok,
            "esp32_p99_inference_within_budget": p99_ok,
            "esp32_cpu_within_budget": cpu_ok,
            "esp32_no_missed_deadlines": deadlines_ok,
        },
        "simulation_gates_passed": sim_passed,
        "hardware_profiling_gate_passed": hw_passed,
        "overall_b5_passed": bool(sim_passed and hw_passed),
        "host_benchmark": host_bench_out,
        "esp32_lx6_board_measurement": esp32_out,
    }


def _build_temporal_features_from_episodes(
    obs_episodes: list[np.ndarray],
    *,
    history_len: int,
    use_phase_features: bool = True,
    ablation: str = "full",
) -> np.ndarray:
    buf = TemporalFeatureBuffer(history_len, use_phase_features=use_phase_features, ablation=ablation)
    xs = []
    for ep_obs in obs_episodes:
        buf.reset()
        for obs11 in ep_obs:
            xs.append(buf.push(obs11))
    return np.asarray(xs, dtype=np.float32)


def _collect_dagger_rollouts(
    teacher: ElasticBouncePolicy,
    sampler: BallInstanceSampler,
    *,
    split: str = "train",
    scenario_count: int = 3,
    duration_s: float = 0.8,
    history_len: int = 5,
    use_phase_features: bool = True,
    ablation: str = "full",
    student: CompactMlpStudent | SymbolicLawStudent | None = None,
    student_mix: float = 0.0,
    release_scale: float = 0.4,
) -> tuple[np.ndarray, np.ndarray, np.ndarray, list[np.ndarray]]:
    xs, obs_list, ys = [], [], []
    obs_episodes: list[np.ndarray] = []
    buf = TemporalFeatureBuffer(history_len, use_phase_features=use_phase_features, ablation=ablation)

    for idx in range(scenario_count):
        inst = sampler.sample(split, idx)
        rel = sampler.sample_release(split, idx, scale=release_scale)
        rng = np.random.default_rng(inst.seed + 900 + idx)

        with inst.make_trial(dt=0.001) as trial:
            snap = VirtualHandRelease(trial, rel).execute()
            model, data = trial.model, trial.data
            mujoco.mj_resetData(model, data)
            data.qpos[:] = snap.qpos
            data.qvel[:] = snap.qvel
            data.xfrc_applied[:] = 0.0
            trial.drive.reset(data.qpos[trial.wheel_angles])
            mujoco.mj_forward(model, data)

            enc = np.rint(np.rad2deg(data.qpos[trial.wheel_angles]))
            teacher.reset(enc)
            buf.reset()
            last_wm = 0.0
            prev_c, prev_d = 0.0, 0.0
            n_ticks = max(1, round(duration_s / SHIELD_DT))
            ep_obs = []

            for tick in range(n_ticks):
                if tick % TICKS_PER_WRITE == 0:
                    obs11, enc, last_wm = extract_onboard_obs11(
                        trial, enc, last_wm, prev_c, prev_d, rng=rng, imu_noise_sd=inst.imu_noise_sd
                    )
                    x_vec = buf.push(obs11)
                    t_feats = teacher.extract_features(trial, rng=rng, imu_noise_sd=inst.imu_noise_sd)
                    t_lr = teacher.act(t_feats)
                    t_cd = np.array((0.5 * (t_lr[0] + t_lr[1]), 0.5 * (t_lr[1] - t_lr[0])), dtype=np.float32)

                    xs.append(x_vec)
                    obs_list.append(obs11)
                    ep_obs.append(obs11)
                    ys.append(t_cd)

                    if student is not None and rng.random() < student_mix:
                        if isinstance(student, SymbolicLawStudent):
                            cmd_lr, prev_c, prev_d = student.act_lr(obs11)
                        else:
                            cmd_lr, prev_c, prev_d = student.act_lr(x_vec)
                    else:
                        cmd_lr = t_lr
                        prev_c, prev_d = float(t_cd[0]), float(t_cd[1])
                    trial.drive.command(cmd_lr, data.qpos[trial.wheel_angles])

                data.ctrl[:] = trial.drive.advance(data.qvel[trial.wheel_rates])
                assert np.all(data.xfrc_applied == 0.0)
                mujoco.mj_step(model, data, trial.physics_per_tick)
                mujoco.mj_forward(model, data)

            obs_episodes.append(np.asarray(ep_obs, dtype=np.float32))

    return (
        np.asarray(xs, dtype=np.float32),
        np.asarray(obs_list, dtype=np.float32),
        np.asarray(ys, dtype=np.float32),
        obs_episodes,
    )


def collect_dagger_dataset(
    teacher: ElasticBouncePolicy,
    sampler: BallInstanceSampler,
    *,
    split: str = "train",
    scenario_count: int = 3,
    duration_s: float = 0.8,
    history_len: int = 5,
    use_phase_features: bool = True,
    ablation: str = "full",
    student: CompactMlpStudent | SymbolicLawStudent | None = None,
    student_mix: float = 0.0,
    release_scale: float = 0.4,
) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    """Collect (temporal_X, raw_obs11, teacher_common_diff) trajectories with optional DAgger mix."""
    xs, obs, ys, _ = _collect_dagger_rollouts(
        teacher,
        sampler,
        split=split,
        scenario_count=scenario_count,
        duration_s=duration_s,
        history_len=history_len,
        use_phase_features=use_phase_features,
        ablation=ablation,
        student=student,
        student_mix=student_mix,
        release_scale=release_scale,
    )
    return xs, obs, ys


def evaluate_closed_loop(
    actor,
    sampler: BallInstanceSampler,
    *,
    split_instances: str = "held_out_instances",
    split_releases: str = "held_out_releases",
    scenario_count: int = 3,
    duration_s: float = 1.0,
    dt: float = 0.001,
    release_scale: float = 0.4,
    history_len: int = 5,
    use_phase_features: bool = True,
    ablation: str = "full",
) -> dict:
    """Evaluate teacher, CompactMlpStudent, or SymbolicLawStudent closed-loop on held-out physics."""
    holds, captured = [], []
    force_buf = np.zeros(6)
    buf = TemporalFeatureBuffer(history_len, use_phase_features=use_phase_features, ablation=ablation)

    for idx in range(scenario_count):
        inst = sampler.sample(split_instances, idx)
        rel = sampler.sample_release(split_releases, idx, scale=release_scale)
        rng = np.random.default_rng(inst.seed + 1200 + idx)
        with inst.make_trial(dt=dt) as trial:
            snap = VirtualHandRelease(trial, rel).execute()
            model, data = trial.model, trial.data
            mujoco.mj_resetData(model, data)
            data.qpos[:] = snap.qpos
            data.qvel[:] = snap.qvel
            data.xfrc_applied[:] = 0.0
            trial.drive.reset(data.qpos[trial.wheel_angles])
            mujoco.mj_forward(model, data)

            enc = np.rint(np.rad2deg(data.qpos[trial.wheel_angles]))
            if isinstance(actor, ElasticBouncePolicy):
                actor.reset(enc)
            buf.reset()
            last_wm, prev_c, prev_d = 0.0, 0.0, 0.0
            cmd_lr = np.zeros(2)
            sup_ticks = 0
            lost = False
            n_ticks = max(1, round(duration_s / SHIELD_DT))

            for tick in range(n_ticks):
                if tick % TICKS_PER_WRITE == 0:
                    if isinstance(actor, ElasticBouncePolicy):
                        feats = actor.extract_features(trial, rng=rng, imu_noise_sd=inst.imu_noise_sd)
                        cmd_lr = actor.act(feats)
                    else:
                        obs11, enc, last_wm = extract_onboard_obs11(
                            trial, enc, last_wm, prev_c, prev_d, rng=rng, imu_noise_sd=inst.imu_noise_sd
                        )
                        if isinstance(actor, SymbolicLawStudent):
                            cmd_lr, prev_c, prev_d = actor.act_lr(obs11)
                        else:
                            x_vec = buf.push(obs11)
                            cmd_lr, prev_c, prev_d = actor.act_lr(x_vec)
                    trial.drive.command(cmd_lr, data.qpos[trial.wheel_angles])

                data.ctrl[:] = trial.drive.advance(data.qvel[trial.wheel_rates])
                assert np.all(data.xfrc_applied == 0.0)
                mujoco.mj_step(model, data, trial.physics_per_tick)
                mujoco.mj_forward(model, data)

                sig = support_signature(trial, force_buf)
                both = sig >= 0 and (sig & 3) == 3
                if both and not lost:
                    sup_ticks += 1
                elif not both:
                    lost = True

            holds.append(sup_ticks * SHIELD_DT)
            captured.append(0.0 if lost else 1.0)

    return {
        "duration_s": float(duration_s),
        "dt_s": float(dt),
        "mean_hold_s": float(np.mean(holds)),
        "min_hold_s": float(np.min(holds)),
        "capture_rate": float(np.mean(captured)),
        "scenario_holds_s": [float(h) for h in holds],
        "scenario_captured": [bool(c > 0.5) for c in captured],
    }


def select_smallest_qualified(candidates: list[dict]) -> dict | None:
    """Pick the smallest student (by param_bytes) meeting all simulation B5 gates."""
    qualified = [
        c for c in candidates
        if c.get("b5_acceptance", {}).get("simulation_gates_passed") is True
    ]
    if not qualified:
        return None
    qualified.sort(
        key=lambda c: (
            int(c["param_bytes"]),
            int(c["working_ram_bytes"]),
            -float(c["closed_loop"]["capture_rate"]),
            -float(c["closed_loop"]["mean_hold_s"]),
            float(c["b5_acceptance"]["recovery_loss_pp"]),
            str(c["name"]),
        )
    )
    return qualified[0]


def compare_student_families(
    teacher: ElasticBouncePolicy,
    *,
    teacher_provenance: dict | None = None,
    seed: int = 151,
    train_scenarios: int = 2,
    held_out_scenarios: int = 2,
    duration_s: float = 0.6,
    eval_dt: float = 0.001,
    release_scale: float = 0.4,
    history_lengths: tuple[int, ...] = DEFAULT_HISTORY_LENGTHS,
    ablations: tuple[str, ...] = DEFAULT_ABLATIONS,
    hidden_dim: int = 16,
    linear_history_lengths: tuple[int, ...] = (1,),
    symbolic_max_terms: int = 6,
    epochs: int = 80,
    acceptance_config: B5AcceptanceConfig | None = None,
    run_host_c99_benchmark: bool = True,
    host_benchmark_iterations: int = 1000,
) -> dict:
    """Compare temporal FP32 MLPs, symbolic laws, and linear baselines under B5 gates."""
    cfg = acceptance_config if acceptance_config is not None else B5AcceptanceConfig()
    sampler = BallInstanceSampler(base_seed=seed)

    teacher_eval = evaluate_closed_loop(
        teacher,
        sampler,
        scenario_count=held_out_scenarios,
        duration_s=duration_s,
        dt=eval_dt,
        release_scale=release_scale,
    )

    # Collect initial pure-teacher trajectories once and slice across history/ablation views.
    _, obs_raw0, Y0, obs_episodes = _collect_dagger_rollouts(
        teacher,
        sampler,
        scenario_count=train_scenarios,
        duration_s=duration_s,
        history_len=1,
        release_scale=release_scale,
    )

    mlp_results: list[dict] = []
    linear_results: list[dict] = []
    all_candidates: list[dict] = []
    candidate_headers: dict[str, str] = {}
    best_c99_student: CompactMlpStudent | None = None
    best_c99_hold = -1.0

    def _fit_and_eval_c99_student(
        student: CompactMlpStudent, *, name: str, family: str, fit_epochs: int
    ) -> dict:
        X0 = _build_temporal_features_from_episodes(
            obs_episodes,
            history_len=student.history_len,
            use_phase_features=student.use_phase_features,
            ablation=student.ablation,
        )
        rmse0 = student.fit(X0, Y0, epochs=fit_epochs)
        X1, _, Y1 = collect_dagger_dataset(
            teacher,
            sampler,
            scenario_count=train_scenarios,
            duration_s=duration_s,
            history_len=student.history_len,
            use_phase_features=student.use_phase_features,
            ablation=student.ablation,
            student=student,
            student_mix=0.5,
            release_scale=release_scale,
        )
        rmse1 = student.fit(np.vstack((X0, X1)), np.vstack((Y0, Y1)), epochs=fit_epochs)
        ev = evaluate_closed_loop(
            student,
            sampler,
            scenario_count=held_out_scenarios,
            duration_s=duration_s,
            dt=eval_dt,
            release_scale=release_scale,
            history_len=student.history_len,
            use_phase_features=student.use_phase_features,
            ablation=student.ablation,
        )
        host_bench = (
            benchmark_student_c99_host(
                student,
                iterations=host_benchmark_iterations,
                target_control_hz=cfg.target_control_hz,
            )
            if run_host_c99_benchmark
            else None
        )
        ram_bytes = (
            int(host_bench["c99_working_ram_bytes"])
            if host_bench and host_bench.get("c99_working_ram_bytes") is not None
            else student.working_ram_bytes
        )
        b5_acc = evaluate_b5_acceptance(
            teacher_eval,
            ev,
            param_bytes=student.param_bytes,
            working_ram_bytes=ram_bytes,
            config=cfg,
            host_benchmark=host_bench,
        )
        return {
            "name": name,
            "family": family,
            "history_len": student.history_len,
            "history_ms": student.history_len * 20,
            "ablation": student.ablation,
            "use_phase_features": student.use_phase_features,
            "hidden_dim": student.hidden_dim,
            "param_bytes": student.param_bytes,
            "working_ram_bytes": ram_bytes,
            "within_param_budget": b5_acc["gates"]["param_bytes_within_budget"],
            "dagger_rmse_before": rmse0,
            "dagger_rmse_after": rmse1,
            "closed_loop": ev,
            "recovery_loss_pp": b5_acc["recovery_loss_pp"],
            "meets_5pp_gate": b5_acc["gates"]["recovery_loss_within_5pp"],
            "b5_acceptance": b5_acc,
        }

    # 1. Compact temporal FP32 MLPs across history windows and sensor/phase ablations.
    for h_len in history_lengths:
        for abl in ablations:
            student = CompactMlpStudent(history_len=h_len, hidden_dim=hidden_dim, ablation=abl, seed=seed)
            name = f"mlp_h{h_len}_d{hidden_dim}_{abl}"
            row = _fit_and_eval_c99_student(student, name=name, family="temporal_mlp", fit_epochs=epochs)
            mlp_results.append(row)
            all_candidates.append(row)
            candidate_headers[name] = student.export_c_header(symbol_prefix="ball_student")
            if row["closed_loop"]["mean_hold_s"] > best_c99_hold:
                best_c99_hold = row["closed_loop"]["mean_hold_s"]
                best_c99_student = student

    # 2. Linear onboard baselines (hidden_dim=0).
    for h_len in linear_history_lengths:
        linear = CompactMlpStudent(history_len=h_len, hidden_dim=0, ablation="full", seed=seed)
        name = f"linear_h{h_len}_full"
        row = _fit_and_eval_c99_student(linear, name=name, family="linear_baseline", fit_epochs=1)
        linear_results.append(row)
        all_candidates.append(row)
        candidate_headers[name] = linear.export_c_header(symbol_prefix="ball_student")
        if best_c99_student is None:
            best_c99_student = linear

    # 3. Sparse symbolic polynomial law (OMP with closed-loop DAgger aggregation).
    symbolic = SymbolicLawStudent(max_terms=symbolic_max_terms)
    sym_rmse0 = symbolic.fit(obs_raw0, Y0)
    _, obs_raw1, Y_sym1 = collect_dagger_dataset(
        teacher,
        sampler,
        scenario_count=train_scenarios,
        duration_s=duration_s,
        history_len=1,
        student=symbolic,
        student_mix=0.5,
        release_scale=release_scale,
    )
    sym_rmse1 = symbolic.fit(np.vstack((obs_raw0, obs_raw1)), np.vstack((Y0, Y_sym1)))
    sym_eval = evaluate_closed_loop(
        symbolic,
        sampler,
        scenario_count=held_out_scenarios,
        duration_s=duration_s,
        dt=eval_dt,
        release_scale=release_scale,
    )
    sym_b5 = evaluate_b5_acceptance(
        teacher_eval,
        sym_eval,
        param_bytes=symbolic.param_bytes,
        working_ram_bytes=symbolic.working_ram_bytes,
        config=cfg,
        host_benchmark={
            "available": False,
            "measured_on": "host_cpu",
            "satisfies_esp32_hw_gate": False,
            "reason": "symbolic_law_exports_inline_c99_step_not_ball_policy_fp32_c",
            "mean_us": None,
            "est_50hz_cpu_pct": None,
        },
    )
    sym_name = f"symbolic_omp_k{symbolic_max_terms}"
    symbolic_row = {
        "name": sym_name,
        "family": "symbolic_law",
        "max_terms": symbolic_max_terms,
        "rmse": sym_rmse1,
        "dagger_rmse_before": sym_rmse0,
        "dagger_rmse_after": sym_rmse1,
        "param_bytes": symbolic.param_bytes,
        "working_ram_bytes": symbolic.working_ram_bytes,
        "within_param_budget": sym_b5["gates"]["param_bytes_within_budget"],
        "formulas": symbolic.formula_strings(),
        "closed_loop": sym_eval,
        "recovery_loss_pp": sym_b5["recovery_loss_pp"],
        "meets_5pp_gate": sym_b5["gates"]["recovery_loss_within_5pp"],
        "b5_acceptance": sym_b5,
    }
    all_candidates.append(symbolic_row)
    candidate_headers[sym_name] = symbolic.export_c_header(symbol_prefix="ball_symbolic_student")

    selected = select_smallest_qualified(all_candidates)
    selected_header = candidate_headers[selected["name"]] if selected is not None else ""
    best_c_header = best_c99_student.export_c_header() if best_c99_student is not None else ""

    return {
        "teacher_provenance": teacher_provenance,
        "teacher_closed_loop": teacher_eval,
        "acceptance_config": asdict(cfg),
        "candidates": all_candidates,
        "mlp_ablations": mlp_results,
        "linear_baselines": linear_results,
        "symbolic_law": symbolic_row,
        "selected_smallest_qualified": (
            {
                "name": selected["name"],
                "family": selected["family"],
                "param_bytes": selected["param_bytes"],
                "working_ram_bytes": selected["working_ram_bytes"],
                "recovery_loss_pp": selected["recovery_loss_pp"],
                "closed_loop": selected["closed_loop"],
                "b5_acceptance": selected["b5_acceptance"],
            }
            if selected is not None
            else None
        ),
        "selected_c_header": selected_header,
        "best_c_header": best_c_header,
        "esp32_lx6_board_measurement": pending_esp32_lx6_measurement(cfg),
    }


def run_b5_ablation_suite(
    teacher: ElasticBouncePolicy,
    *,
    teacher_provenance: dict | None = None,
    seed: int = 151,
    train_scenarios: int = 2,
    held_out_scenarios: int = 2,
    duration_s: float = 0.6,
    history_lengths: tuple[int, ...] = (1, 5),
    ablations: tuple[str, ...] = ("full", "no_vertical_accel"),
    hidden_dim: int = 16,
    epochs: int = 80,
    acceptance_config: B5AcceptanceConfig | None = None,
    run_host_c99_benchmark: bool = True,
) -> dict:
    """Run closed-loop DAgger distillation across history windows, ablations, linear, and symbolic law."""
    return compare_student_families(
        teacher,
        teacher_provenance=teacher_provenance,
        seed=seed,
        train_scenarios=train_scenarios,
        held_out_scenarios=held_out_scenarios,
        duration_s=duration_s,
        history_lengths=history_lengths,
        ablations=ablations,
        hidden_dim=hidden_dim,
        epochs=epochs,
        acceptance_config=acceptance_config,
        run_host_c99_benchmark=run_host_c99_benchmark,
    )


def _parse_int_csv(raw: str) -> tuple[int, ...]:
    vals = tuple(int(tok.strip()) for tok in raw.split(",") if tok.strip())
    if not vals:
        raise ValueError("Expected at least one integer value")
    return vals


def _parse_str_csv(raw: str) -> tuple[str, ...]:
    vals = tuple(tok.strip() for tok in raw.split(",") if tok.strip())
    if not vals:
        raise ValueError("Expected at least one ablation name")
    return vals


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    source_group = parser.add_mutually_exclusive_group(required=True)
    source_group.add_argument(
        "--elites-report",
        type=Path,
        help="Saved MAP-Elites JSON report containing archive + finalist_validation.",
    )
    source_group.add_argument(
        "--seed-fallback",
        action="store_true",
        help="Explicit opt-in seed teacher for smoke runs without a MAP-Elites report.",
    )
    parser.add_argument("--seed-index", type=int, default=1)
    parser.add_argument("--min-held-out-hold-s", type=float, default=0.0)
    parser.add_argument("--min-held-out-min-hold-s", type=float, default=0.0)
    parser.add_argument("--min-held-out-capture-rate", type=float, default=0.0)
    parser.add_argument("--max-fine-dt-s", type=float, default=0.0005)
    parser.add_argument("--seed", type=int, default=151)
    parser.add_argument("--train-scenarios", type=int, default=2)
    parser.add_argument("--held-out-scenarios", type=int, default=2)
    parser.add_argument("--duration-s", type=float, default=0.8)
    parser.add_argument("--eval-dt", type=float, default=0.001)
    parser.add_argument("--release-scale", type=float, default=0.4)
    parser.add_argument("--history-lengths", type=str, default="1,3,5,10")
    parser.add_argument("--ablations", type=str, default=",".join(DEFAULT_ABLATIONS))
    parser.add_argument("--hidden-dim", type=int, default=16)
    parser.add_argument("--epochs", type=int, default=80)
    parser.add_argument("--symbolic-max-terms", type=int, default=6)
    parser.add_argument("--no-host-benchmark", action="store_true")
    parser.add_argument("--out", type=Path, required=True)
    args = parser.parse_args()

    if args.elites_report is not None:
        teacher, provenance = load_validated_teacher(
            args.elites_report,
            min_held_out_hold_s=args.min_held_out_hold_s,
            min_held_out_min_hold_s=args.min_held_out_min_hold_s,
            min_held_out_capture_rate=args.min_held_out_capture_rate,
            max_fine_dt_s=args.max_fine_dt_s,
        )
    else:
        teacher, provenance = load_seed_fallback_teacher(args.seed_index)

    report = compare_student_families(
        teacher,
        teacher_provenance=provenance,
        seed=args.seed,
        train_scenarios=args.train_scenarios,
        held_out_scenarios=args.held_out_scenarios,
        duration_s=args.duration_s,
        eval_dt=args.eval_dt,
        release_scale=args.release_scale,
        history_lengths=_parse_int_csv(args.history_lengths),
        ablations=_parse_str_csv(args.ablations),
        hidden_dim=args.hidden_dim,
        symbolic_max_terms=args.symbolic_max_terms,
        epochs=args.epochs,
        run_host_c99_benchmark=not args.no_host_benchmark,
    )

    args.out.parent.mkdir(parents=True, exist_ok=True)
    selected = report["selected_smallest_qualified"]
    header_path: Path | None = None
    if selected is not None and report["selected_c_header"]:
        header_path = args.out.with_suffix(".h")
        header_path.write_text(report["selected_c_header"])

    summary = {
        k: v for k, v in report.items()
        if k not in ("selected_c_header", "best_c_header")
    }
    summary["exported_header"] = str(header_path) if header_path is not None else None
    summary["exported_header_qualified"] = header_path is not None
    args.out.write_text(json.dumps(summary, indent=2, allow_nan=False) + "\n")
    print(json.dumps(summary, indent=2))


if __name__ == "__main__":
    main()
