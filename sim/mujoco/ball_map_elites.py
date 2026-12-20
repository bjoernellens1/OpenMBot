"""MAP-Elites discovery of dynamic bouncing, damping, and steering strategies (P3).

Preserves behavioral diversity across vertical bounce amplitude, control
frequency, contact duty cycle, motor-to-bounce phase, L/R command asymmetry,
energy, ball displacement, yaw excursion, and wheel reversals — without heavy
anti-bounce penalties during discovery. Finalists are promoted only after
surviving finer timesteps and held-out ball instances and releases.
"""

import argparse
from concurrent.futures import ProcessPoolExecutor
from dataclasses import asdict, dataclass
import json
import math
from pathlib import Path

import mujoco
import numpy as np

from sim.mujoco.ball_balance import SHIELD_DT, WRITE_DT
from sim.mujoco.ball_controls import support_signature
from sim.mujoco.ball_elastic import ElasticTrial
from sim.mujoco.ball_randomization import BallInstance, BallInstanceSampler
from sim.mujoco.ball_release import ReleaseConfig, ReleaseSnapshot, TICKS_PER_WRITE, VirtualHandRelease


DUTY_CAP = 0.23
GRAVITY = 9.80665

ONBOARD_FEATURE_NAMES = (
    "bias",
    "roll_rad",
    "pitch_rad",
    "roll_rate_rad_s",
    "pitch_rate_rad_s",
    "yaw_rate_rad_s",
    "az_centered_mps2",
    "d_az_mps2",
    "wheel_mean_rad_s",
    "wheel_diff_rad_s",
    "wheel_accel_rad_s2",
    "prev_common_duty",
    "prev_diff_duty",
    "wheel_mean_x_roll",
    "az_x_roll",
    "az_x_pitch",
)
FEATURE_SCALE = np.array(
    (1.0, 6.0, 6.0, 1.0, 1.0, 1.0, 0.25, 0.25, 0.08, 0.08, 0.01, 4.0, 4.0, 0.5, 1.5, 1.5),
    dtype=np.float64,
)
N_FEATURES = len(ONBOARD_FEATURE_NAMES)
N_PARAMS = 2 * N_FEATURES


@dataclass(frozen=True)
class EpisodeDescriptors:
    vertical_accel_rms_mps2: float
    dominant_control_freq_hz: float
    wheel_contact_duty_cycle: float
    cmd_bounce_phase_rad: float
    lr_command_asymmetry: float
    electrical_energy_j: float
    ball_displacement_m: float
    accumulated_yaw_deg: float
    wheel_reversals: int


@dataclass(frozen=True)
class ArchiveAxis:
    name: str
    low: float
    high: float
    bins: int

    def bin_index(self, value: float) -> int:
        if self.bins <= 1 or self.high <= self.low:
            return 0
        frac = (value - self.low) / (self.high - self.low)
        return int(np.clip(math.floor(frac * self.bins), 0, self.bins - 1))


DEFAULT_AXES = (
    ArchiveAxis("vertical_accel_rms_mps2", 0.0, 3.0, 6),
    ArchiveAxis("cmd_bounce_phase_rad", -math.pi, math.pi, 6),
)


class ElasticBouncePolicy:
    """Compact onboard-only controller able to express damping, pumping, and steering."""

    def __init__(self, weights: np.ndarray, *, duty_cap: float = DUTY_CAP):
        w = np.asarray(weights, dtype=np.float64).reshape(2, N_FEATURES)
        self.weights = w
        self.duty_cap = float(duty_cap)
        self.reset()

    def reset(self, initial_encoder_deg: np.ndarray | None = None):
        self.last_encoder_deg = (
            np.zeros(2, dtype=np.float64) if initial_encoder_deg is None else initial_encoder_deg.copy()
        )
        self.last_wheel_mean = 0.0
        self.last_az = 0.0
        self.prev_common = 0.0
        self.prev_diff = 0.0

    def extract_features(self, trial: ElasticTrial, *, rng: np.random.Generator | None = None,
                         imu_noise_sd: tuple[float, float, float] = (0.0, 0.0, 0.0)) -> np.ndarray:
        data = trial.data
        w, x, y, z = data.qpos[trial.base_qpos + 3:trial.base_qpos + 7]
        up_x = 2.0 * (x * z - w * y)
        up_y = 2.0 * (y * z + w * x)
        up_z = 1.0 - 2.0 * (x * x + y * y)
        roll = math.atan2(up_y, up_z)
        pitch = math.atan2(up_x, math.hypot(up_y, up_z))

        base_dof = int(trial.model.joint("floating_base").dofadr[0])
        gx, gy, gz = (float(v) for v in data.qvel[base_dof + 3:base_dof + 6])
        az_centered = float(data.qacc[base_dof + 2])

        if rng is not None and any(imu_noise_sd):
            n = rng.standard_normal(6)
            roll += math.radians(imu_noise_sd[0]) * n[0]
            pitch += math.radians(imu_noise_sd[0]) * n[1]
            gx += imu_noise_sd[1] * n[2]
            gy += imu_noise_sd[1] * n[3]
            gz += imu_noise_sd[1] * n[4]
            az_centered += imu_noise_sd[2] * n[5]

        enc = np.rint(np.rad2deg(data.qpos[trial.wheel_angles]))
        rates = np.deg2rad(enc - self.last_encoder_deg) / WRITE_DT
        self.last_encoder_deg = enc
        wheel_mean = 0.5 * float(rates[0] + rates[1])
        wheel_diff = 0.5 * float(rates[1] - rates[0])
        wheel_accel = (wheel_mean - self.last_wheel_mean) / WRITE_DT
        self.last_wheel_mean = wheel_mean

        d_az = az_centered - self.last_az
        self.last_az = az_centered

        raw = np.array(
            (
                1.0,
                roll,
                pitch,
                gx,
                -gy,
                gz,
                az_centered,
                d_az,
                wheel_mean,
                wheel_diff,
                wheel_accel,
                self.prev_common,
                self.prev_diff,
                wheel_mean * roll,
                az_centered * roll,
                az_centered * pitch,
            ),
            dtype=np.float64,
        )
        return raw * FEATURE_SCALE

    def act(self, features: np.ndarray) -> np.ndarray:
        common, diff = self.weights @ features
        common = float(np.clip(common, -self.duty_cap, self.duty_cap))
        diff = float(np.clip(diff, -self.duty_cap, self.duty_cap))
        self.prev_common = common
        self.prev_diff = diff
        return np.clip(np.array((common - diff, common + diff), dtype=np.float64), -self.duty_cap, self.duty_cap)


def compute_descriptors(
    az_series: np.ndarray,
    cmd_lr_series: np.ndarray,
    wheel_rate_series: np.ndarray,
    both_wheels_series: np.ndarray,
    yaw_series_rad: np.ndarray,
    ball_displacement_m: float,
    *,
    control_dt_s: float = WRITE_DT,
) -> EpisodeDescriptors:
    """Compute all 7 dynamic descriptors + B4.4 yaw excursion and wheel reversals."""
    az = np.asarray(az_series, dtype=np.float64)
    cmds = np.asarray(cmd_lr_series, dtype=np.float64).reshape(-1, 2)
    wr = np.asarray(wheel_rate_series, dtype=np.float64).reshape(-1, 2)
    contact = np.asarray(both_wheels_series, dtype=np.float64)
    yaw = np.asarray(yaw_series_rad, dtype=np.float64)

    n = len(cmds)
    if n == 0:
        return EpisodeDescriptors(0.0, 0.0, 0.0, 0.0, 0.0, 0.0, float(ball_displacement_m), 0.0, 0)

    az_c = az - np.mean(az)
    az_rms = float(np.sqrt(np.mean(az_c**2)))

    # Dominant motor command frequency via rFFT on common-mode command.
    common = 0.5 * (cmds[:, 0] + cmds[:, 1])
    diff = 0.5 * (cmds[:, 1] - cmds[:, 0])
    if n >= 4:
        spec = np.abs(np.fft.rfft(common - np.mean(common)))
        freqs = np.fft.rfftfreq(n, d=control_dt_s)
        spec[0] = 0.0
        dom_freq = float(freqs[int(np.argmax(spec))]) if np.max(spec) > 1e-9 else 0.0
    else:
        dom_freq = 0.0

    # Relative phase between common motor command and vertical bounce acceleration at peak bounce frequency.
    phase_rad = 0.0
    if n >= 6 and np.std(az_c) > 1e-6 and np.std(common) > 1e-6:
        az_fft = np.fft.rfft(az_c)
        cmd_fft = np.fft.rfft(common - np.mean(common))
        az_fft[0] = 0.0
        k_peak = int(np.argmax(np.abs(az_fft)))
        if abs(az_fft[k_peak]) > 1e-9 and abs(cmd_fft[k_peak]) > 1e-9:
            cross = cmd_fft[k_peak] * np.conj(az_fft[k_peak])
            phase_rad = float(math.atan2(cross.imag, cross.real))

    duty_cycle = float(np.mean(contact)) if len(contact) else 0.0
    asym = float(np.mean(np.abs(diff)) / (np.mean(np.abs(cmds)) + 1e-6))

    # Proxy electrical energy: resistive loss + mechanical shaft work.
    energy_j = float(np.sum((np.sum(cmds**2, axis=1) * 2.5 + np.sum(np.abs(cmds * wr) * 0.145, axis=1)) * control_dt_s))

    # B4.4 descriptors: accumulated yaw excursion and sign reversals of driven wheels.
    if len(yaw) >= 2:
        dyaw = np.arctan2(np.sin(np.diff(yaw)), np.cos(np.diff(yaw)))
        acc_yaw_deg = float(np.rad2deg(np.sum(np.abs(dyaw))))
    else:
        acc_yaw_deg = 0.0

    reversals = 0
    for col in range(2):
        signs = np.sign(wr[:, col])
        nz = signs[np.abs(wr[:, col]) > 0.25]
        if len(nz) >= 2:
            reversals += int(np.sum(nz[1:] * nz[:-1] < 0))

    return EpisodeDescriptors(
        vertical_accel_rms_mps2=az_rms,
        dominant_control_freq_hz=dom_freq,
        wheel_contact_duty_cycle=duty_cycle,
        cmd_bounce_phase_rad=phase_rad,
        lr_command_asymmetry=asym,
        electrical_energy_j=energy_j,
        ball_displacement_m=float(ball_displacement_m),
        accumulated_yaw_deg=acc_yaw_deg,
        wheel_reversals=reversals,
    )


def evaluate_policy_on_scenario(
    weights: np.ndarray,
    instance: BallInstance,
    release_cfg: ReleaseConfig,
    *,
    duration_s: float = 2.0,
    dt: float = 0.001,
    snapshot: ReleaseSnapshot | None = None,
) -> dict:
    """Run one zero-assistance realistic-release episode and score without anti-bounce penalties."""
    policy = ElasticBouncePolicy(weights)
    rng = np.random.default_rng(instance.seed + 777)

    with instance.make_trial(dt=dt) as trial:
        snap = snapshot if snapshot is not None else VirtualHandRelease(trial, release_cfg).execute()
        model, data = trial.model, trial.data
        mujoco.mj_resetData(model, data)
        data.qpos[:] = snap.qpos
        data.qvel[:] = snap.qvel
        data.xfrc_applied[:] = 0.0
        data.ctrl[:] = 0.0
        trial.drive.reset(data.qpos[trial.wheel_angles])
        mujoco.mj_forward(model, data)

        policy.reset(np.rint(np.rad2deg(data.qpos[trial.wheel_angles])))
        start_ball_xy = data.xpos[trial.sphere][:2].copy()
        force_buf = np.zeros(6)
        n_ticks = max(1, round(duration_s / SHIELD_DT))
        delay_s = release_cfg.controller_delay_s + instance.control_delay_s
        base_dof = int(model.joint("floating_base").dofadr[0])

        az_log, cmd_log, wr_log, contact_log, yaw_log = [], [], [], [], []
        command = np.zeros(2)
        supported_ticks = 0
        lost = False

        for tick in range(n_ticks):
            t = tick * SHIELD_DT
            if tick % TICKS_PER_WRITE == 0:
                if t < delay_s - 1e-9:
                    command = np.zeros(2)
                else:
                    feats = policy.extract_features(trial, rng=rng, imu_noise_sd=instance.imu_noise_sd)
                    command = policy.act(feats)
                trial.drive.command(command, data.qpos[trial.wheel_angles])
                az_log.append(float(data.qacc[base_dof + 2]))
                cmd_log.append(command.copy())
                wr_log.append(data.qvel[trial.wheel_rates].copy())
                rot = data.xmat[trial.chassis].reshape(3, 3)
                yaw_log.append(math.atan2(rot[1, 0], rot[0, 0]))

            data.ctrl[:] = trial.drive.advance(data.qvel[trial.wheel_rates])
            assert np.all(data.xfrc_applied == 0.0)
            mujoco.mj_step(model, data, trial.physics_per_tick)
            mujoco.mj_forward(model, data)

            sig = support_signature(trial, force_buf)
            both = sig >= 0 and (sig & 3) == 3
            if tick % TICKS_PER_WRITE == 0:
                contact_log.append(1.0 if both else 0.0)
            if both and not lost:
                supported_ticks += 1
            elif not both:
                lost = True

        disp_m = float(np.linalg.norm(data.xpos[trial.sphere][:2] - start_ball_xy))
        desc = compute_descriptors(
            np.asarray(az_log),
            np.asarray(cmd_log),
            np.asarray(wr_log),
            np.asarray(contact_log),
            np.asarray(yaw_log),
            disp_m,
        )
        hold_s = supported_ticks * SHIELD_DT
        captured = not lost
        # Fitness intentionally omits anti-bounce / accel / rate penalties so dynamic strategies emerge.
        fitness = hold_s + (1.0 if captured else 0.0) - 0.15 * min(disp_m, 2.0)
        return {
            "fitness": float(fitness),
            "hold_s": float(hold_s),
            "captured": captured,
            "descriptors": asdict(desc),
        }


def seed_policies() -> list[tuple[str, np.ndarray]]:
    """Provide diverse initial seeds: classical PD, active heave-damping, and phase-pumping."""
    seeds = []

    # 1. Classical stabilizing PD seed (B2/B3 style).
    w_pd = np.zeros((2, N_FEATURES), dtype=np.float64)
    w_pd[0, 2] = -0.55   # pitch -> common
    w_pd[0, 4] = -0.18   # pitch_rate -> common
    w_pd[0, 8] = -0.06   # wheel_mean -> common
    w_pd[1, 1] = 0.50    # roll -> diff
    w_pd[1, 3] = 0.15    # roll_rate -> diff
    w_pd[1, 5] = -0.05   # yaw_rate -> diff
    seeds.append(("classical_pd", w_pd))

    # 2. Active bounce-damping seed (uses az & d_az to counter vertical oscillation).
    w_damp = w_pd.copy()
    w_damp[0, 6] = -0.12
    w_damp[0, 7] = -0.10
    w_damp[0, 15] = -0.15
    w_damp[1, 14] = 0.15
    seeds.append(("active_damping", w_damp))

    # 3. Phase-synchronized traction / pumping seed (modulates authority during compression).
    w_pump = w_pd.copy()
    w_pump[0, 6] = 0.14
    w_pump[0, 15] = 0.22
    w_pump[1, 14] = -0.18
    w_pump[0, 11] = 0.08
    seeds.append(("phase_pump", w_pump))

    return seeds


@dataclass
class EliteEntry:
    cell: tuple[int, ...]
    fitness: float
    mean_hold_s: float
    capture_rate: float
    weights: np.ndarray
    descriptors: dict
    origin: str


class MapElitesArchive:
    """Grid-based MAP-Elites archive tracking elites across chosen descriptor axes."""

    def __init__(self, axes: tuple[ArchiveAxis, ...] = DEFAULT_AXES):
        self.axes = axes
        self.cells: dict[tuple[int, ...], EliteEntry] = {}

    def cell_for(self, descriptors: dict) -> tuple[int, ...]:
        return tuple(axis.bin_index(float(descriptors[axis.name])) for axis in self.axes)

    def try_insert(self, entry: EliteEntry) -> bool:
        existing = self.cells.get(entry.cell)
        if existing is None or entry.fitness > existing.fitness:
            self.cells[entry.cell] = entry
            return True
        return False

    def best(self) -> EliteEntry | None:
        return max(self.cells.values(), key=lambda e: e.fitness) if self.cells else None

    def top_k(self, k: int = 5) -> list[EliteEntry]:
        return sorted(self.cells.values(), key=lambda e: e.fitness, reverse=True)[:k]

    @property
    def coverage(self) -> float:
        total = 1
        for axis in self.axes:
            total *= axis.bins
        return len(self.cells) / max(total, 1)

    def to_dict(self) -> dict:
        return {
            "axes": [asdict(a) for a in self.axes],
            "num_elites": len(self.cells),
            "coverage": self.coverage,
            "elites": [
                {
                    "cell": list(e.cell),
                    "fitness": e.fitness,
                    "mean_hold_s": e.mean_hold_s,
                    "capture_rate": e.capture_rate,
                    "origin": e.origin,
                    "descriptors": e.descriptors,
                    "weights": e.weights.tolist(),
                }
                for e in self.top_k(len(self.cells))
            ],
        }


def _eval_candidate_worker(args):
    weights, base_seed, split, indices, duration_s, dt, release_scale = args
    sampler = BallInstanceSampler(base_seed=base_seed)
    outcomes = []
    for idx in indices:
        inst = sampler.sample(split, idx)
        rel = sampler.sample_release(split, idx, scale=release_scale)
        outcomes.append(evaluate_policy_on_scenario(weights, inst, rel, duration_s=duration_s, dt=dt))
    fitness = float(0.6 * min(o["fitness"] for o in outcomes) + 0.4 * np.mean([o["fitness"] for o in outcomes]))
    mean_hold = float(np.mean([o["hold_s"] for o in outcomes]))
    cap_rate = float(np.mean([1.0 if o["captured"] else 0.0 for o in outcomes]))
    keys = outcomes[0]["descriptors"].keys()
    mean_desc = {k: float(np.mean([o["descriptors"][k] for o in outcomes])) for k in keys}
    return fitness, mean_hold, cap_rate, mean_desc


def run_map_elites(
    *,
    seed: int = 151,
    generations: int = 4,
    batch_size: int = 4,
    scenario_count: int = 2,
    duration_s: float = 1.5,
    dt: float = 0.001,
    release_scale: float = 0.5,
    mutation_sigma: float = 0.08,
    workers: int = 1,
    axes: tuple[ArchiveAxis, ...] = DEFAULT_AXES,
) -> MapElitesArchive:
    """Run seeded MAP-Elites search on coupled elastic ball + realistic release scenarios."""
    rng = np.random.default_rng(seed)
    archive = MapElitesArchive(axes=axes)
    indices = tuple(range(scenario_count))

    def eval_batch(candidates: list[tuple[str, np.ndarray]]):
        tasks = [(w, seed, "train", indices, duration_s, dt, release_scale) for _, w in candidates]
        if workers > 1 and len(tasks) > 1:
            with ProcessPoolExecutor(max_workers=workers) as pool:
                results = list(pool.map(_eval_candidate_worker, tasks))
        else:
            results = [_eval_candidate_worker(t) for t in tasks]
        for (origin, w), (fit, hold, cap, desc) in zip(candidates, results, strict=True):
            cell = archive.cell_for(desc)
            archive.try_insert(EliteEntry(cell, fit, hold, cap, w.copy(), desc, origin))

    eval_batch(seed_policies())

    for gen in range(generations):
        elites = list(archive.cells.values())
        proposals = []
        for b in range(batch_size):
            parent = elites[int(rng.integers(0, len(elites)))]
            child = parent.weights.copy()
            if len(elites) >= 2 and rng.random() < 0.35:
                other = elites[int(rng.integers(0, len(elites)))]
                mask = rng.random(child.shape) < 0.5
                child = np.where(mask, child, other.weights)
            child += rng.normal(0.0, mutation_sigma, size=child.shape)
            proposals.append((f"gen{gen}_cand{b}", child))
        eval_batch(proposals)

    return archive


def validate_finalists(
    archive: MapElitesArchive,
    *,
    base_seed: int = 151,
    top_k: int = 3,
    held_out_count: int = 2,
    duration_s: float = 1.5,
    fine_dt: float = 0.0005,
    release_scale: float = 0.5,
) -> list[dict]:
    """Cross-check finalists on finer timestep, held-out ball instances, and held-out releases."""
    sampler = BallInstanceSampler(base_seed=base_seed)
    reports = []
    for entry in archive.top_k(top_k):
        fine_runs = []
        for idx in range(held_out_count):
            inst = sampler.sample("held_out_instances", idx)
            rel = sampler.sample_release("held_out_releases", idx, scale=release_scale)
            fine_runs.append(
                evaluate_policy_on_scenario(entry.weights, inst, rel, duration_s=duration_s, dt=fine_dt)
            )
        reports.append({
            "origin": entry.origin,
            "cell": list(entry.cell),
            "train_fitness": entry.fitness,
            "held_out_fine_dt_s": fine_dt,
            "held_out_min_hold_s": float(min(r["hold_s"] for r in fine_runs)),
            "held_out_mean_hold_s": float(np.mean([r["hold_s"] for r in fine_runs])),
            "held_out_capture_rate": float(np.mean([1.0 if r["captured"] else 0.0 for r in fine_runs])),
            "runs": fine_runs,
        })
    return reports


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--seed", type=int, default=151)
    parser.add_argument("--generations", type=int, default=4)
    parser.add_argument("--batch-size", type=int, default=4)
    parser.add_argument("--scenarios", type=int, default=2)
    parser.add_argument("--duration-s", type=float, default=1.5)
    parser.add_argument("--workers", type=int, default=1)
    parser.add_argument("--out", type=Path, required=True)
    args = parser.parse_args()

    archive = run_map_elites(
        seed=args.seed,
        generations=args.generations,
        batch_size=args.batch_size,
        scenario_count=args.scenarios,
        duration_s=args.duration_s,
        workers=args.workers,
    )
    validation = validate_finalists(archive, base_seed=args.seed, duration_s=args.duration_s)
    report = {"archive": archive.to_dict(), "finalist_validation": validation}
    args.out.parent.mkdir(parents=True, exist_ok=True)
    args.out.write_text(json.dumps(report, indent=2, allow_nan=False) + "\n")
    print(json.dumps({"num_elites": len(archive.cells), "coverage": archive.coverage}, indent=2))


if __name__ == "__main__":
    main()
