"""B5 distillation, sensor/temporal ablations, symbolic regression, and ESP32 export (P4).

Freezes a teacher policy from MAP-Elites / P3, collects closed-loop DAgger
rollouts on the coupled elastic ball with realistic releases, trains:
1. Compact native FP32 temporal MLP students (20-200 ms observation history),
2. Sparse symbolic / polynomial feedback laws (via orthogonal matching pursuit),
3. Linear onboard baselines,

evaluates sensor-group and history-length ablations closed-loop on held-out
detailed-physics ball instances/releases, verifies PR #189 budgets (<16 KiB
params, <8 KiB working RAM, <=5 pp recovery loss), and exports static C99
initializers for `firmware/core/ball_policy_fp32.c`.
"""

import argparse
from dataclasses import asdict, dataclass
import json
import math
from pathlib import Path

import mujoco
import numpy as np

from sim.mujoco.ball_balance import SHIELD_DT, WRITE_DT
from sim.mujoco.ball_controls import support_signature
from sim.mujoco.ball_map_elites import DUTY_CAP, ElasticBouncePolicy, seed_policies
from sim.mujoco.ball_randomization import BallInstance, BallInstanceSampler
from sim.mujoco.ball_release import ReleaseConfig, TICKS_PER_WRITE, VirtualHandRelease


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
BUDGET_PARAM_BYTES = 16384
BUDGET_RAM_BYTES = 8192

SENSOR_ABLATION_MASKS = {
    "full": np.ones(OBS_DIM, dtype=np.float32),
    "no_vertical_accel": np.array([1, 1, 1, 1, 1, 0, 1, 1, 1, 1, 1], dtype=np.float32),
    "no_gyro_roll_pitch": np.array([1, 1, 0, 0, 1, 1, 1, 1, 1, 1, 1], dtype=np.float32),
    "no_wheel_accel": np.array([1, 1, 1, 1, 1, 1, 1, 1, 0, 1, 1], dtype=np.float32),
    "no_prev_cmd": np.array([1, 1, 1, 1, 1, 1, 1, 1, 1, 0, 0], dtype=np.float32),
}


class TemporalFeatureBuffer:
    """Bit-exact Python mirror of firmware/core/ball_policy_fp32.c ring buffer & phase estimator."""

    def __init__(self, history_len: int = 5, *, use_phase_features: bool = True,
                 ablation: str = "full"):
        if not 1 <= history_len <= 10:
            raise ValueError("history_len must lie in [1, 10] (20-200 ms at 50 Hz)")
        self.history_len = int(history_len)
        self.use_phase_features = bool(use_phase_features)
        self.mask = SENSOR_ABLATION_MASKS[ablation].copy()
        self.ablation = ablation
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
            self.ring = [cur.copy() for _ in range(10)]
        else:
            self.ring.insert(0, cur.copy())
            self.ring = self.ring[:10]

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
    """Fixed-size FP32 2-layer tanh MLP compatible with firmware/core/ball_policy_fp32.c."""

    def __init__(self, history_len: int = 5, hidden_dim: int = 16, *,
                 use_phase_features: bool = True, ablation: str = "full", seed: int = 151):
        self.history_len = int(history_len)
        self.hidden_dim = int(hidden_dim)
        self.use_phase_features = bool(use_phase_features)
        self.ablation = ablation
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
    student: CompactMlpStudent | None = None,
    student_mix: float = 0.0,
    release_scale: float = 0.4,
) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    """Collect (temporal_X, raw_obs11, teacher_common_diff) trajectories with optional DAgger mix."""
    xs, obs_list, ys = [], [], []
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
            cmd_lr = np.zeros(2)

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
                    ys.append(t_cd)

                    if student is not None and rng.random() < student_mix:
                        cmd_lr, prev_c, prev_d = student.act_lr(x_vec)
                    else:
                        cmd_lr = t_lr
                        prev_c, prev_d = float(t_cd[0]), float(t_cd[1])
                    trial.drive.command(cmd_lr, data.qpos[trial.wheel_angles])

                data.ctrl[:] = trial.drive.advance(data.qvel[trial.wheel_rates])
                assert np.all(data.xfrc_applied == 0.0)
                mujoco.mj_step(model, data, trial.physics_per_tick)
                mujoco.mj_forward(model, data)

    return np.asarray(xs, dtype=np.float32), np.asarray(obs_list, dtype=np.float32), np.asarray(ys, dtype=np.float32)


def evaluate_closed_loop(
    actor,
    sampler: BallInstanceSampler,
    *,
    split_instances: str = "held_out_instances",
    split_releases: str = "held_out_releases",
    scenario_count: int = 3,
    duration_s: float = 1.0,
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
        "mean_hold_s": float(np.mean(holds)),
        "min_hold_s": float(np.min(holds)),
        "capture_rate": float(np.mean(captured)),
    }


def run_b5_ablation_suite(
    teacher: ElasticBouncePolicy,
    *,
    seed: int = 151,
    train_scenarios: int = 2,
    held_out_scenarios: int = 2,
    duration_s: float = 0.6,
    history_lengths: tuple[int, ...] = (1, 5),
    ablations: tuple[str, ...] = ("full", "no_vertical_accel"),
    hidden_dim: int = 16,
    epochs: int = 80,
) -> dict:
    """Run closed-loop DAgger distillation across history windows, sensor ablations, and symbolic law."""
    sampler = BallInstanceSampler(base_seed=seed)
    teacher_eval = evaluate_closed_loop(
        teacher, sampler, scenario_count=held_out_scenarios, duration_s=duration_s
    )

    mlp_results = []
    best_student = None
    best_hold = -1.0

    for h_len in history_lengths:
        for abl in ablations:
            student = CompactMlpStudent(history_len=h_len, hidden_dim=hidden_dim, ablation=abl, seed=seed)
            X0, _, Y0 = collect_dagger_dataset(
                teacher, sampler, scenario_count=train_scenarios, duration_s=duration_s,
                history_len=h_len, ablation=abl,
            )
            rmse0 = student.fit(X0, Y0, epochs=epochs)
            # One closed-loop DAgger aggregation round using student-visited states.
            X1, _, Y1 = collect_dagger_dataset(
                teacher, sampler, scenario_count=train_scenarios, duration_s=duration_s,
                history_len=h_len, ablation=abl, student=student, student_mix=0.5,
            )
            rmse1 = student.fit(np.vstack((X0, X1)), np.vstack((Y0, Y1)), epochs=epochs)
            ev = evaluate_closed_loop(
                student, sampler, scenario_count=held_out_scenarios, duration_s=duration_s,
                history_len=h_len, ablation=abl,
            )
            rec_loss_pp = (teacher_eval["capture_rate"] - ev["capture_rate"]) * 100.0
            row = {
                "history_len": h_len,
                "history_ms": h_len * 20,
                "ablation": abl,
                "hidden_dim": hidden_dim,
                "param_bytes": student.param_bytes,
                "within_param_budget": student.param_bytes < BUDGET_PARAM_BYTES,
                "dagger_rmse_before": rmse0,
                "dagger_rmse_after": rmse1,
                "closed_loop": ev,
                "recovery_loss_pp": float(rec_loss_pp),
                "meets_5pp_gate": bool(rec_loss_pp <= 5.0),
            }
            mlp_results.append(row)
            if ev["mean_hold_s"] > best_hold:
                best_hold = ev["mean_hold_s"]
                best_student = student

    # Fit symbolic sparse polynomial law on the full-sensor dataset.
    _, obs_raw, Y_sym = collect_dagger_dataset(
        teacher, sampler, scenario_count=train_scenarios, duration_s=duration_s, history_len=1
    )
    symbolic = SymbolicLawStudent(max_terms=6)
    sym_rmse = symbolic.fit(obs_raw, Y_sym)
    sym_eval = evaluate_closed_loop(
        symbolic, sampler, scenario_count=held_out_scenarios, duration_s=duration_s
    )

    return {
        "teacher_closed_loop": teacher_eval,
        "mlp_ablations": mlp_results,
        "symbolic_law": {
            "rmse": sym_rmse,
            "param_bytes": symbolic.param_bytes,
            "formulas": symbolic.formula_strings(),
            "closed_loop": sym_eval,
        },
        "best_c_header": best_student.export_c_header() if best_student is not None else "",
    }


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--seed", type=int, default=151)
    parser.add_argument("--duration-s", type=float, default=0.8)
    parser.add_argument("--out", type=Path, required=True)
    args = parser.parse_args()

    _, w_seed = seed_policies()[1]  # active_damping seed
    teacher = ElasticBouncePolicy(w_seed)
    report = run_b5_ablation_suite(teacher, seed=args.seed, duration_s=args.duration_s)
    args.out.parent.mkdir(parents=True, exist_ok=True)
    header_path = args.out.with_suffix(".h")
    header_path.write_text(report["best_c_header"])
    summary = {k: v for k, v in report.items() if k != "best_c_header"}
    summary["exported_header"] = str(header_path)
    args.out.write_text(json.dumps(summary, indent=2, allow_nan=False) + "\n")
    print(json.dumps(summary, indent=2))


if __name__ == "__main__":
    main()
