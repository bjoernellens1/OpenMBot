"""6D impact sensing, probabilistic CAD surface localization, and A0-A5 ablation evaluator.

Consolidates simulation-first 6D contact estimation under OpenMBot C5 (Refs #127)
using only the stock mBot2 sensors (6-axis IMU, wheel encoders, commands, CyberPi
microphone, and optional SLAM map obstacle priors) and the canonical CAD/mass model
in :mod:`openmbot.model.mbot2_spec` and :mod:`openmbot.model.mass_properties`.

Key capabilities:
  * Exact Newton-Euler 6D wrench and impulse reconstruction with IMU-to-CoM lever-arm
    compensation (:data:`openmbot.model.mbot2_spec.IMU_XYZ` vs
    :data:`openmbot.model.mass_properties.ASSEMBLED`).
  * Motion-residual isolation (``a_residual = a_measured - a_predicted``,
    ``alpha_residual = alpha_measured - alpha_predicted``) over configurable rolling
    pre/impact/post temporal windows.
  * Explicit impact-origin classification (``self_induced`` vs ``externally_induced`` vs
    ``no_contact``) via the work-energy impulse invariant so thrown objects or external
    pushes on stationary/retreating faces are never wrongly forced onto the leading face.
  * Probabilistic contact reconstruction over discretized CAD outer chassis surface
    points ``(r_p, n_p, sector)`` combining impulse moment residual ``L = r_p x J``,
    unilateral compression, conditioned local surface velocity soft prior, Level 1/2
    acoustic location signature, and optional SLAM map obstacle priors.
  * H3 acoustic response model: Level 1 damped multi-mode impulse synthesis and Level 2
    measured impulse-response convolution hook (:func:`convolve_measured_ir`).
  * H5 A0-A5 ablation benchmark and noise-sensitivity evaluator.

Simulation demonstrates the estimator and ablations only; physical hardware claims
require independently labelled real-world impact recordings. Fundamental observability
limit: rigid-body impulse measures net momentum transfer to the robot (``J = delta_p``),
so external object mass, object velocity, and object identity remain fundamentally
ambiguous from onboard impulse alone.

numpy is optional for importing this module; calling estimation/evaluation functions
requires numpy (matching :mod:`openmbot.ground_eskf`).
"""
from __future__ import annotations

from dataclasses import asdict, dataclass, field
import math
import time
from typing import Iterable, Mapping, Sequence

from openmbot.model import mbot2_spec as spec
from openmbot.model.mass_properties import ASSEMBLED, MassProperties

try:  # numpy is optional at import time; required when running math routines
    import numpy as np
except ImportError:  # pragma: no cover - exercised only without numpy
    np = None


GRAVITY_M_S2 = 9.80665
ACCEL_SCALE_2G = 16384.0
ACCEL_SCALE_8G = 4096.0
GYRO_SCALE_500DPS = 65.5

SECTORS = (
    "front",
    "front_left",
    "left",
    "rear_left",
    "rear",
    "rear_right",
    "right",
    "front_right",
    "top",
    "bottom",
)

ABLATION_MODES = ("A0", "A1", "A2", "A3", "A4", "A5")

HYPOTHESES = (
    "stationary_obstacle",
    "moving_external_object",
    "sustained_external_push",
    "ground_disturbance",
    "internal_disturbance",
    "unknown",
)

SLAM_ACTIONS = (
    "update_static_map_and_uncertainty",
    "inflate_pose_uncertainty_only",
    "none",
)

OBSERVABILITY_LIMITS = (
    "External object mass, object velocity, and object identity are fundamentally ambiguous from onboard rigid-body impulse alone.",
    "Simulation benchmarks demonstrate estimator structure and sensor ablations only; hardware claims require independently labelled real-world impacts.",
    "Per-event compute timings are measured on host Python/NumPy FP64 and are not ESP32 LX6 measurements.",
)


def _require_numpy():
    if np is None:  # pragma: no cover
        raise ImportError("numpy is required for openmbot.impact_6d numerical routines")
    return np


def ring_dtype():
    """Return OpenMBot's canonical pickle-free ``ring`` structured dtype."""
    np_ = _require_numpy()
    return np_.dtype([
        ("t_us", "<i8"),
        ("a", "<i2", (3,)),
        ("g", "<i2", (3,)),
        ("cmd_v", "<i2"),
        ("cmd_w", "<i2"),
        ("wheel_v", "<i2"),
        ("wheel_w", "<i2"),
        ("sonar_mm", "<u2"),
        ("sonar_age_ms", "<u2"),
        ("up", "<i2", (3,)),
        ("flags", "u1"),
        ("kind", "u1"),
    ])


def inertia_matrix(props: MassProperties):
    """Expand a packed 6-tuple symmetric inertia tensor into a 3x3 ndarray."""
    np_ = _require_numpy()
    ixx, iyy, izz, ixy, ixz, iyz = props.tensor_kg_m2
    return np_.array(
        [[ixx, ixy, ixz], [ixy, iyy, iyz], [ixz, iyz, izz]],
        dtype=np_.float64,
    )


@dataclass(frozen=True)
class WindowConfig:
    """Configurable rolling temporal windows for impact analysis (milliseconds).

    Recommended exploration ranges:
      * ``pre_window_ms``: 100-500 ms (movement history, commands, pre-impact twist)
      * ``impact_window_ms``: 5-50 ms (IMU + acoustic peak impulse integration)
      * ``post_window_ms``: 50-200 ms (rebound, slip, settling)
    """

    pre_window_ms: float = 200.0
    impact_window_ms: float = 20.0
    post_window_ms: float = 100.0

    def __post_init__(self):
        for name in ("pre_window_ms", "impact_window_ms", "post_window_ms"):
            val = getattr(self, name)
            if not math.isfinite(val) or val <= 0.0:
                raise ValueError(f"{name} must be finite and positive, got {val}")


@dataclass(frozen=True)
class AblationConfig:
    """Feature flags defining one A0-A5 ablation configuration."""

    name: str
    description: str
    use_mic: bool
    use_motion_history: bool
    use_cad: bool
    use_slam_prior: bool


ABLATION_CONFIGS: dict[str, AblationConfig] = {
    "A0": AblationConfig("A0", "IMU only", False, False, False, False),
    "A1": AblationConfig("A1", "IMU + microphone", True, False, False, False),
    "A2": AblationConfig("A2", "IMU + movement history", False, True, False, False),
    "A3": AblationConfig("A3", "IMU + movement history + CAD", False, True, True, False),
    "A4": AblationConfig("A4", "IMU + microphone + movement history + CAD", True, True, True, False),
    "A5": AblationConfig("A5", "Full fusion (+ SLAM map priors)", True, True, True, True),
}


@dataclass(frozen=True)
class MBot2RigidBody:
    """Canonical mBot2 rigid-body inertial and sensor-extrinsic parameters in base_link."""

    mass_kg: float
    com_m: tuple[float, float, float]
    tensor_kg_m2: tuple[float, float, float, float, float, float]
    imu_xyz_m: tuple[float, float, float]
    mic_xyz_m: tuple[float, float, float]
    hull_min_m: tuple[float, float, float]
    hull_max_m: tuple[float, float, float]

    @classmethod
    def stock(cls) -> "MBot2RigidBody":
        cx, cy, cz = spec.BODY_BOX_CENTER_M
        sx, sy, sz = spec.BODY_BOX_M
        return cls(
            mass_kg=ASSEMBLED.mass_kg,
            com_m=ASSEMBLED.centroid_m,
            tensor_kg_m2=ASSEMBLED.tensor_kg_m2,
            imu_xyz_m=spec.IMU_XYZ,
            mic_xyz_m=spec.MIC_PORT_XYZ,
            hull_min_m=(cx - sx / 2.0, cy - sy / 2.0, cz - sz / 2.0),
            hull_max_m=(cx + sx / 2.0, cy + sy / 2.0, cz + sz / 2.0),
        )

    @property
    def com_vec(self):
        return _require_numpy().asarray(self.com_m, dtype=float)

    @property
    def imu_vec(self):
        return _require_numpy().asarray(self.imu_xyz_m, dtype=float)

    @property
    def mic_vec(self):
        return _require_numpy().asarray(self.mic_xyz_m, dtype=float)

    @property
    def imu_lever_arm_vec(self):
        """Vector d = r_imu - r_com from CoM to IMU in base_link frame (m)."""
        return self.imu_vec - self.com_vec

    @property
    def inertia_mat(self):
        return inertia_matrix(MassProperties(self.mass_kg, self.com_m, self.tensor_kg_m2))


def classify_sector(
    point_m: Sequence[float],
    normal: Sequence[float] | None = None,
    *,
    center_m: Sequence[float] = spec.BODY_BOX_CENTER_M,
) -> str:
    """Map a 3D body-frame point (and optional outward normal) to a canonical sector."""
    if normal is not None:
        nx, ny, nz = float(normal[0]), float(normal[1]), float(normal[2])
        norm = math.sqrt(nx * nx + ny * ny + nz * nz)
        if norm > 1e-9:
            nz_u = nz / norm
            if nz_u > 0.75:
                return "top"
            if nz_u < -0.75:
                return "bottom"
    dx = float(point_m[0]) - float(center_m[0])
    dy = float(point_m[1]) - float(center_m[1])
    deg = math.degrees(math.atan2(dy, dx))
    if -25.0 <= deg <= 25.0:
        return "front"
    if 25.0 < deg < 65.0:
        return "front_left"
    if 65.0 <= deg <= 115.0:
        return "left"
    if 115.0 < deg < 155.0:
        return "rear_left"
    if deg >= 155.0 or deg <= -155.0:
        return "rear"
    if -155.0 < deg < -115.0:
        return "rear_right"
    if -115.0 <= deg <= -65.0:
        return "right"
    return "front_right"


@dataclass(frozen=True)
class ChassisSurfaceGrid:
    """Discretized outer chassis surface points ``(r_p, n_p, sector, component)``."""

    points_m: object      # ndarray (M, 3)
    normals: object       # ndarray (M, 3) unit outward normals
    sectors: tuple[str, ...]
    components: tuple[str, ...]
    is_cad: bool


def _box_face_samples(low, high, step_m: float, component: str):
    np_ = _require_numpy()
    pts = []
    nrms = []
    comps = []
    axes = (
        (0, 1, 2, high[0], (1.0, 0.0, 0.0)),
        (0, 1, 2, low[0], (-1.0, 0.0, 0.0)),
        (1, 0, 2, high[1], (0.0, 1.0, 0.0)),
        (1, 0, 2, low[1], (0.0, -1.0, 0.0)),
        (2, 0, 1, high[2], (0.0, 0.0, 1.0)),
        (2, 0, 1, low[2], (0.0, 0.0, -1.0)),
    )
    for fixed_ax, u_ax, v_ax, fixed_val, normal in axes:
        u_span = max(high[u_ax] - low[u_ax], 1e-6)
        v_span = max(high[v_ax] - low[v_ax], 1e-6)
        nu = max(2, int(round(u_span / step_m)))
        nv = max(2, int(round(v_span / step_m)))
        du = u_span / nu
        dv = v_span / nv
        us = low[u_ax] + (np_.arange(nu) + 0.5) * du
        vs = low[v_ax] + (np_.arange(nv) + 0.5) * dv
        uu, vv = np_.meshgrid(us, vs, indexing="ij")
        p = np_.zeros((uu.size, 3), dtype=np_.float64)
        p[:, fixed_ax] = fixed_val
        p[:, u_ax] = uu.ravel()
        p[:, v_ax] = vv.ravel()
        n = np_.broadcast_to(np_.asarray(normal, dtype=np_.float64), p.shape).copy()
        pts.append(p)
        nrms.append(n)
        comps.extend([component] * p.shape[0])
    return np_.vstack(pts), np_.vstack(nrms), comps


def _ray_hits_box(origins, dirs, low, high, *, t_min: float = 0.002):
    """Vectorized axis-aligned ray-box intersection test for outward visibility culling."""
    np_ = _require_numpy()
    # Since dirs are axis-aligned unit normals, slab test is exact and trivial.
    n = len(origins)
    t_enter = np_.full(n, t_min, dtype=np_.float64)
    t_exit = np_.full(n, np_.inf, dtype=np_.float64)
    for ax in range(3):
        d = dirs[:, ax]
        o = origins[:, ax]
        parallel = np_.abs(d) < 1e-9
        # Parallel rays must lie within slab [low[ax], high[ax]]
        out_of_slab = parallel & ((o < low[ax] + 1e-5) | (o > high[ax] - 1e-5))
        t_enter = np_.where(out_of_slab, np_.inf, t_enter)
        safe_d = np_.where(parallel, 1.0, d)
        t1 = (low[ax] - o) / safe_d
        t2 = (high[ax] - o) / safe_d
        t_lo = np_.minimum(t1, t2)
        t_hi = np_.maximum(t1, t2)
        t_enter = np_.where(parallel, t_enter, np_.maximum(t_enter, t_lo))
        t_exit = np_.where(parallel, t_exit, np_.minimum(t_exit, t_hi))
    return t_exit >= t_enter


def build_cad_surface_grid(
    step_m: float = 0.014,
    *,
    include_bottom: bool = False,
    contact_bounds: Mapping[str, tuple[tuple[float, float, float], tuple[float, float, float]]] | None = None,
) -> ChassisSurfaceGrid:
    """Discretize the canonical mBot2 outer CAD hull from ``CONTACT_BOUNDS_M``.

    Uses face patch centers and outward ray-visibility culling so interior faces
    (such as inner tire sidewalls facing the chassis or the recessed back face of
    the sonar module) cannot be selected as external contact surfaces.
    """
    np_ = _require_numpy()
    bounds = spec.CONTACT_BOUNDS_M if contact_bounds is None else contact_bounds
    all_pts = []
    all_nrms = []
    all_comps = []
    for name, (low, high) in bounds.items():
        pts, nrms, comps = _box_face_samples(low, high, step_m, name)
        all_pts.append(pts)
        all_nrms.append(nrms)
        all_comps.extend(comps)
    pts = np_.vstack(all_pts)
    nrms = np_.vstack(all_nrms)

    keep = np_.ones(len(pts), dtype=bool)
    if not include_bottom:
        keep &= nrms[:, 2] > -0.75
    for name, (low, high) in bounds.items():
        lo = np_.asarray(low, dtype=np_.float64)
        hi = np_.asarray(high, dtype=np_.float64)
        # Cull any patch whose outward normal ray hits another component box
        occluded = _ray_hits_box(pts, nrms, lo, hi, t_min=0.0015)
        keep &= ~occluded

    pts = pts[keep]
    nrms = nrms[keep]
    comps = tuple(c for c, k in zip(all_comps, keep) if k)
    sectors = tuple(classify_sector(p, n) for p, n in zip(pts, nrms))
    return ChassisSurfaceGrid(pts, nrms, sectors, comps, is_cad=True)


def build_coarse_surface_grid(step_m: float = 0.016) -> ChassisSurfaceGrid:
    """Coarse origin-centered cylindrical proxy (no CAD asymmetry, for A0-A2)."""
    np_ = _require_numpy()
    radius = spec.BODY_RADIUS_M
    z_min = -spec.WHEEL_RADIUS_M + 0.010
    z_max = z_min + spec.BODY_BOX_M[2] - 0.010
    n_theta = max(24, int(round(math.tau * radius / step_m)))
    n_z = max(4, int(round((z_max - z_min) / step_m)) + 1)
    thetas = np_.linspace(-math.pi, math.pi, n_theta, endpoint=False)
    zs = np_.linspace(z_min, z_max, n_z)
    pts = []
    nrms = []
    for z in zs:
        for th in thetas:
            c, s = math.cos(th), math.sin(th)
            pts.append((radius * c, radius * s, float(z)))
            nrms.append((c, s, 0.0))
    # Top cap
    for r in np_.linspace(0.0, radius, max(3, int(round(radius / step_m)))):
        n_ring = 1 if r < 1e-6 else max(8, int(round(math.tau * r / step_m)))
        for k in range(n_ring):
            th = math.tau * k / n_ring
            pts.append((float(r * math.cos(th)), float(r * math.sin(th)), float(z_max)))
            nrms.append((0.0, 0.0, 1.0))
    pts_arr = np_.asarray(pts, dtype=np_.float64)
    nrms_arr = np_.asarray(nrms, dtype=np_.float64)
    # Coarse model assumes origin-centered symmetry (center=(0,0,0))
    sectors = tuple(classify_sector(p, n, center_m=(0.0, 0.0, 0.0)) for p, n in zip(pts_arr, nrms_arr))
    comps = ("coarse_cylinder",) * len(pts_arr)
    return ChassisSurfaceGrid(pts_arr, nrms_arr, sectors, comps, is_cad=False)


# ------------------------------------------------------------------ H2: Newton-Euler


def reconstruct_wrench_trace(
    t_s,
    accel_imu,
    gyro,
    *,
    up=None,
    body: MBot2RigidBody | None = None,
    use_lever_arm: bool = True,
    gravity_m_s2: float = GRAVITY_M_S2,
) -> dict[str, object]:
    """Reconstruct instantaneous 6D body-frame wrench via Newton-Euler dynamics.

    Equations in ``base_link`` body frame (X forward, Y left, Z up):
      * ``a_com - g_b = a_imu - alpha x d - omega x (omega x d)``
      * ``f_b = m * (a_com_dyn)``
      * ``tau_b = I_com * alpha + omega x (I_com * omega)``
    where ``d = r_imu - r_com`` is the IMU-to-CoM lever arm.
    """
    np_ = _require_numpy()
    body = MBot2RigidBody.stock() if body is None else body
    t = np_.asarray(t_s, dtype=np_.float64)
    a_imu = np_.asarray(accel_imu, dtype=np_.float64)
    omega = np_.asarray(gyro, dtype=np_.float64)
    if t.ndim != 1 or len(t) < 2:
        raise ValueError("t_s must be a 1D array with at least 2 samples")
    if a_imu.shape != (len(t), 3) or omega.shape != (len(t), 3):
        raise ValueError("accel_imu and gyro must have shape (N, 3)")
    if np_.any(np_.diff(t) <= 0.0):
        raise ValueError("t_s must be strictly increasing")

    alpha = np_.gradient(omega, t, axis=0, edge_order=2 if len(t) >= 3 else 1)

    if up is not None:
        up_arr = np_.asarray(up, dtype=np_.float64)
        if up_arr.ndim == 1:
            up_arr = np_.broadcast_to(up_arr, (len(t), 3))
        norms = np_.linalg.norm(up_arr, axis=1, keepdims=True)
        unit_up = np_.where(norms > 1e-6, up_arr / np_.maximum(norms, 1e-6), np_.array([0.0, 0.0, 1.0]))
        grav_spec = gravity_m_s2 * unit_up
    else:
        grav_spec = np_.broadcast_to(np_.array([0.0, 0.0, gravity_m_s2]), (len(t), 3))

    d = body.imu_lever_arm_vec
    if use_lever_arm:
        tangential = np_.cross(alpha, d)
        centripetal = np_.cross(omega, np_.cross(omega, d))
        a_com_dyn = a_imu - grav_spec - tangential - centripetal
    else:
        a_com_dyn = a_imu - grav_spec

    inertia = body.inertia_mat
    force_n = body.mass_kg * a_com_dyn
    i_omega = omega @ inertia.T
    torque_nm = alpha @ inertia.T + np_.cross(omega, i_omega)
    wrench_6d = np_.hstack((force_n, torque_nm))
    return {
        "force_body_n": force_n,
        "torque_body_nm": torque_nm,
        "wrench_6d": wrench_6d,
        "a_com_dyn_m_s2": a_com_dyn,
        "alpha_rad_s2": alpha,
    }


@dataclass(frozen=True)
class MotionHistory:
    """Summary of pre/impact/post motion & command residuals."""

    v_pre_m_s: float
    omega_pre_rad_s: float
    cmd_v_pre_m_s: float
    cmd_w_pre_rad_s: float
    cmd_delta_v_m_s: float
    cmd_delta_w_rad_s: float
    wheel_decel_m_s2: float
    peak_a_residual_m_s2: float
    peak_alpha_residual_rad_s2: float
    peak_jerk_m_s3: float
    pulse_duration_ms: float
    wheel_imu_mismatch_m_s2: float
    a_predicted_trace: object
    alpha_predicted_trace: object
    a_residual_trace: object
    alpha_residual_trace: object


def compute_motion_residuals(
    t_s,
    accel_imu,
    gyro,
    cmd_v_m_s,
    cmd_w_rad_s,
    wheel_v_m_s,
    wheel_w_rad_s,
    *,
    up=None,
    body: MBot2RigidBody | None = None,
    use_lever_arm: bool = True,
    tau_drive_s: float = 0.085,
    tau_yaw_s: float = 0.070,
    max_traction_accel_m_s2: float = 5.5,
    max_yaw_accel_rad_s2: float = 18.0,
) -> dict[str, object]:
    """Predict expected body acceleration from wheel/command motion and isolate residuals.

    Returns ``a_predicted``, ``alpha_predicted``, ``a_residual``, ``alpha_residual``,
    and the underlying lever-arm-compensated wrench trace.
    """
    np_ = _require_numpy()
    body = MBot2RigidBody.stock() if body is None else body
    t = np_.asarray(t_s, dtype=np_.float64)
    cv = np_.asarray(cmd_v_m_s, dtype=np_.float64)
    cw = np_.asarray(cmd_w_rad_s, dtype=np_.float64)
    wv = np_.asarray(wheel_v_m_s, dtype=np_.float64)
    ww = np_.asarray(wheel_w_rad_s, dtype=np_.float64)

    wrench = reconstruct_wrench_trace(t, accel_imu, gyro, up=up, body=body, use_lever_arm=use_lever_arm)
    a_meas = wrench["a_com_dyn_m_s2"]
    alpha_meas = wrench["alpha_rad_s2"]

    # Commanded drive / braking expectation (traction-limited first-order response).
    # Smooth wheel derivative captures sustained traction braking while ignoring single-step spikes.
    wheel_dv_dt = np_.gradient(wv, t)
    wheel_dw_dt = np_.gradient(ww, t)
    cmd_ax = np_.clip((cv - wv) / tau_drive_s, -max_traction_accel_m_s2, max_traction_accel_m_s2)
    cmd_aw = np_.clip((cw - ww) / tau_yaw_s, -max_yaw_accel_rad_s2, max_yaw_accel_rad_s2)

    # When command actively changes (braking/reversal/accel), trust the smaller-magnitude
    # consistent blend of command expectation and wheel deceleration so wheelspin doesn't
    # masquerade as real acceleration, while braking deceleration is cleanly cancelled.
    same_sign_x = (cmd_ax * wheel_dv_dt) > 0.0
    ax_pred = np_.where(
        same_sign_x,
        np_.sign(cmd_ax) * np_.minimum(np_.abs(cmd_ax), np_.maximum(np_.abs(wheel_dv_dt), 0.75 * np_.abs(cmd_ax))),
        0.55 * cmd_ax,
    )
    # Lateral centripetal acceleration during steady turns: a_y = v * omega
    ay_pred = wv * ww
    az_pred = np_.zeros_like(ax_pred)
    a_pred = np_.column_stack((ax_pred, ay_pred, az_pred))

    # Braking/drive traction acts at ground plane (z = -WHEEL_RADIUS_M), pitching chassis slightly:
    # I_yy * alpha_pitch ~= -m * ax_pred * (z_com + WHEEL_RADIUS_M) * coupling
    pitch_lever = body.com_m[2] + spec.WHEEL_RADIUS_M
    iyy = body.inertia_mat[1, 1]
    pitch_coupling = 0.22  # suspension/tire compliance fraction observed in physical braking captures
    alpha_pitch_pred = np_.clip(
        -pitch_coupling * body.mass_kg * ax_pred * pitch_lever / max(iyy, 1e-6),
        -25.0,
        25.0,
    )
    same_sign_w = (cmd_aw * wheel_dw_dt) > 0.0
    alpha_yaw_pred = np_.where(
        same_sign_w,
        np_.sign(cmd_aw) * np_.minimum(np_.abs(cmd_aw), np_.maximum(np_.abs(wheel_dw_dt), 0.75 * np_.abs(cmd_aw))),
        0.55 * cmd_aw,
    )
    alpha_pred = np_.column_stack((np_.zeros_like(ax_pred), alpha_pitch_pred, alpha_yaw_pred))

    a_res = a_meas - a_pred
    alpha_res = alpha_meas - alpha_pred
    return {
        "a_predicted": a_pred,
        "alpha_predicted": alpha_pred,
        "a_residual": a_res,
        "alpha_residual": alpha_res,
        "wrench": wrench,
    }


def _trapezoid(y, x):
    np_ = _require_numpy()
    if hasattr(np_, "trapezoid"):
        return np_.trapezoid(y, x, axis=0)
    return np_.trapz(y, x, axis=0)


def reconstruct_impact_impulse(
    t_s,
    accel_imu,
    gyro,
    onset_s: float,
    impact_window_ms: float = 20.0,
    *,
    up=None,
    body: MBot2RigidBody | None = None,
    a_predicted=None,
    alpha_predicted=None,
    use_lever_arm: bool = True,
    gravity_m_s2: float = GRAVITY_M_S2,
) -> dict[str, object]:
    """Integrate exact 6D linear and angular impulse over ``[onset_s, onset_s + impact_window_ms]``.

    Uses the differentiation-free lever-arm integral identity:
      ``Delta v_com = int (a_imu - grav_spec - omega x (omega x d)) dt - (Delta omega) x d``
      ``J = m * Delta v_com``
      ``L = I_com * Delta omega + int (omega x (I_com * omega)) dt``
    """
    np_ = _require_numpy()
    body = MBot2RigidBody.stock() if body is None else body
    t = np_.asarray(t_s, dtype=np_.float64)
    a_imu = np_.asarray(accel_imu, dtype=np_.float64)
    omega = np_.asarray(gyro, dtype=np_.float64)

    t_end = onset_s + impact_window_ms * 1e-3
    i0 = max(0, int(np_.searchsorted(t, onset_s, side="left")) - 1)
    i1 = min(len(t) - 1, int(np_.searchsorted(t, t_end, side="right")))
    if i1 <= i0:
        i1 = min(len(t) - 1, i0 + 1)

    tw = t[i0:i1 + 1]
    aw = a_imu[i0:i1 + 1]
    ow = omega[i0:i1 + 1]

    if up is not None:
        up_arr = np_.asarray(up, dtype=np_.float64)
        uw = up_arr[i0:i1 + 1] if up_arr.ndim == 2 else np_.broadcast_to(up_arr, (len(tw), 3))
        norms = np_.linalg.norm(uw, axis=1, keepdims=True)
        unit_up = np_.where(norms > 1e-6, uw / np_.maximum(norms, 1e-6), np_.array([0.0, 0.0, 1.0]))
        grav_spec = gravity_m_s2 * unit_up
    else:
        grav_spec = np_.broadcast_to(np_.array([0.0, 0.0, gravity_m_s2]), (len(tw), 3))

    d = body.imu_lever_arm_vec
    delta_omega = ow[-1] - ow[0]
    if use_lever_arm:
        centripetal = np_.cross(ow, np_.cross(ow, d))
        dv_com = _trapezoid(aw - grav_spec - centripetal, tw) - np_.cross(delta_omega, d)
    else:
        dv_com = _trapezoid(aw - grav_spec, tw)

    if a_predicted is not None:
        ap = np_.asarray(a_predicted, dtype=np_.float64)[i0:i1 + 1]
        dv_com = dv_com - _trapezoid(ap, tw)

    inertia = body.inertia_mat
    if alpha_predicted is not None:
        alp = np_.asarray(alpha_predicted, dtype=np_.float64)[i0:i1 + 1]
        delta_omega_res = delta_omega - _trapezoid(alp, tw)
    else:
        delta_omega_res = delta_omega

    gyro_cross = np_.cross(ow, ow @ inertia.T)
    impulse_linear = body.mass_kg * dv_com
    impulse_angular = inertia @ delta_omega_res + _trapezoid(gyro_cross, tw)

    # Peak wrench inside impact window
    w_trace = reconstruct_wrench_trace(
        t, a_imu, omega, up=up, body=body, use_lever_arm=use_lever_arm, gravity_m_s2=gravity_m_s2
    )
    f_win = w_trace["force_body_n"][i0:i1 + 1]
    tau_win = w_trace["torque_body_nm"][i0:i1 + 1]
    if a_predicted is not None:
        f_win = f_win - body.mass_kg * np_.asarray(a_predicted, dtype=np_.float64)[i0:i1 + 1]
    if alpha_predicted is not None:
        tau_win = tau_win - np_.asarray(alpha_predicted, dtype=np_.float64)[i0:i1 + 1] @ inertia.T
    peak_idx = int(np_.argmax(np_.linalg.norm(f_win, axis=1)))
    peak_force = f_win[peak_idx]
    peak_torque = tau_win[peak_idx]

    return {
        "linear_impulse_ns": impulse_linear,
        "angular_impulse_nms": impulse_angular,
        "impulse_6d": np_.concatenate((impulse_linear, impulse_angular)),
        "peak_force_n": peak_force,
        "peak_torque_nm": peak_torque,
        "peak_wrench_6d": np_.concatenate((peak_force, peak_torque)),
        "delta_v_com_m_s": dv_com,
        "delta_omega_rad_s": delta_omega_res,
        "window_indices": (i0, i1),
        "window_time_s": (float(tw[0]), float(tw[-1])),
    }


# ------------------------------------------------------------------ H3: Acoustic model


@dataclass(frozen=True)
class AcousticChannelConfig:
    """Level 1 synthetic acoustic propagation & CyberPi microphone parameters."""

    sample_rate_hz: float = 16000.0
    structural_speed_m_s: float = 420.0
    base_noise_std: float = 0.008
    motor_whine_gain: float = 0.015
    hf_attenuation_per_m: float = 9.5
    distance_decay_per_m: float = 6.0


MATERIAL_ACOUSTICS: dict[str, tuple[float, float, float]] = {
    # material -> (brightness_scale, decay_ms, gain_scale)
    "metal": (1.35, 11.0, 1.30),
    "wood": (1.00, 14.0, 1.00),
    "drywall": (0.85, 18.0, 0.90),
    "plastic": (1.15, 12.5, 1.05),
    "foam": (0.45, 26.0, 0.50),
}


def convolve_measured_ir(
    force_trace,
    location_ir,
    *,
    force_rate_hz: float | None = None,
    audio_rate_hz: float = 16000.0,
    gain: float = 1.0,
    noise_std: float = 0.0,
    rng=None,
):
    """Level 2 acoustic hook: convolve a contact force trace with a measured CyberPi IR.

    Designed so H4 physical tap-test impulse responses plug directly into the
    exact same acoustic pipeline without changing downstream feature extraction
    or fusion code.
    """
    np_ = _require_numpy()
    f = np_.asarray(force_trace, dtype=np_.float64).ravel()
    ir = np_.asarray(location_ir, dtype=np_.float64).ravel()
    if len(f) == 0 or len(ir) == 0:
        raise ValueError("force_trace and location_ir must be non-empty")
    if force_rate_hz is not None and abs(force_rate_hz - audio_rate_hz) > 1e-6:
        duration_s = (len(f) - 1) / float(force_rate_hz) if len(f) > 1 else 0.0
        n_audio = max(1, int(round(duration_s * audio_rate_hz)) + 1)
        t_src = np_.linspace(0.0, duration_s, len(f))
        t_dst = np_.linspace(0.0, duration_s, n_audio)
        f = np_.interp(t_dst, t_src, f)
    # Excitation follows the shock rate + contact force envelope
    out = gain * np_.convolve(f, ir, mode="full")[:len(f)]
    if noise_std > 0.0:
        gen = np_.random.default_rng(0) if rng is None else rng
        out = out + gen.normal(0.0, noise_std, size=len(out))
    return out.astype(np_.float32)


def synthesize_location_ir(
    contact_point_body_m: Sequence[float],
    *,
    material: str = "wood",
    body: MBot2RigidBody | None = None,
    config: AcousticChannelConfig = AcousticChannelConfig(),
    ir_duration_ms: float = 45.0,
    rng=None,
):
    """Synthesize a Level 1 damped multi-mode structural IR from contact point to mic.

    When ``rng`` is provided, modal frequencies (±18%), decay times (±30%), and
    per-mode gains are randomized across overlapping distributions so neural or
    hybrid models cannot exploit a deterministic region-to-tone shortcut.
    """
    np_ = _require_numpy()
    body = MBot2RigidBody.stock() if body is None else body
    p = np_.asarray(contact_point_body_m, dtype=np_.float64)
    d_mic = float(np_.linalg.norm(p - body.mic_vec))
    brightness, decay_ms, mat_gain = MATERIAL_ACOUSTICS.get(material, MATERIAL_ACOUSTICS["wood"])

    if rng is not None:
        f1 = 950.0 * float(rng.uniform(0.82, 1.18))
        f2 = 2250.0 * float(rng.uniform(0.82, 1.18))
        f3 = 4400.0 * float(rng.uniform(0.82, 1.18))
        decay_ms = decay_ms * float(rng.uniform(0.70, 1.30))
        mat_gain = mat_gain * float(rng.uniform(0.75, 1.25))
        brightness = brightness * float(rng.uniform(0.75, 1.25))
    else:
        f1, f2, f3 = 950.0, 2250.0, 4400.0

    fs = config.sample_rate_hz
    n = max(16, int(round(ir_duration_ms * 1e-3 * fs)))
    t = np_.arange(n, dtype=np_.float64) / fs
    delay_s = d_mic / max(config.structural_speed_m_s, 1.0)
    tau = np_.maximum(0.0, t - delay_s)
    active = t >= delay_s

    amp_dist = mat_gain / (1.0 + config.distance_decay_per_m * d_mic)
    hf_atten = math.exp(-config.hf_attenuation_per_m * d_mic)
    decay_s = decay_ms * 1e-3

    m1 = 0.55 * np_.exp(-tau / (1.25 * decay_s)) * np_.sin(math.tau * f1 * tau)
    m2 = 0.45 * brightness * (0.4 + 0.6 * hf_atten) * np_.exp(-tau / (0.85 * decay_s)) * np_.sin(math.tau * f2 * tau)
    m3 = 0.70 * brightness * hf_atten * np_.exp(-tau / (0.50 * decay_s)) * np_.sin(math.tau * f3 * tau)
    ir = np_.where(active, amp_dist * (m1 + m2 + m3), 0.0)
    return (ir * 0.08).astype(np_.float64)


def simulate_acoustic_level1(
    t_s,
    force_mag_n,
    contact_point_body_m: Sequence[float] | None,
    *,
    wheel_v_m_s=None,
    material: str = "wood",
    body: MBot2RigidBody | None = None,
    config: AcousticChannelConfig = AcousticChannelConfig(),
    non_contact_burst_s: float | None = None,
    non_contact_burst_amp: float = 0.65,
    rng=None,
    measured_ir=None,
):
    """Generate a Level 1 (or Level 2 IR-convolved) CyberPi microphone waveform."""
    np_ = _require_numpy()
    gen = np_.random.default_rng(0) if rng is None else rng
    t = np_.asarray(t_s, dtype=np_.float64)
    duration_s = float(t[-1] - t[0])
    fs = config.sample_rate_hz
    n_audio = max(16, int(round(duration_s * fs)) + 1)
    t_audio = np_.linspace(float(t[0]), float(t[-1]), n_audio)

    audio = gen.normal(0.0, config.base_noise_std, size=n_audio)

    # Motor / drivetrain whine proportional to wheel speed
    if wheel_v_m_s is not None:
        wv_audio = np_.interp(t_audio, t, np_.abs(np_.asarray(wheel_v_m_s, dtype=np_.float64)))
        audio += config.motor_whine_gain * wv_audio * (
            0.7 * np_.sin(math.tau * 310.0 * t_audio) + 0.3 * np_.sin(math.tau * 620.0 * t_audio)
        )

    # Contact impulse response
    if contact_point_body_m is not None and force_mag_n is not None:
        f_mag = np_.asarray(force_mag_n, dtype=np_.float64)
        if np_.max(f_mag) > 1e-6:
            ir = measured_ir if measured_ir is not None else synthesize_location_ir(
                contact_point_body_m, material=material, body=body, config=config, rng=gen
            )
            f_rate = float((len(t) - 1) / max(duration_s, 1e-6))
            impact_audio = convolve_measured_ir(f_mag, ir, force_rate_hz=f_rate, audio_rate_hz=fs)
            if len(impact_audio) >= n_audio:
                audio += impact_audio[:n_audio]
            else:
                audio[:len(impact_audio)] += impact_audio

    # Loud non-contact environmental distractor (door slam / clap / desk knock)
    if non_contact_burst_s is not None:
        tau = np_.maximum(0.0, t_audio - non_contact_burst_s)
        active = t_audio >= non_contact_burst_s
        burst = np_.where(
            active,
            non_contact_burst_amp * np_.exp(-tau / 0.022) * (
                0.55 * np_.sin(math.tau * 620.0 * tau)
                + 0.35 * np_.sin(math.tau * 1850.0 * tau)
                + 0.25 * gen.normal(0.0, 1.0, size=n_audio)
            ),
            0.0,
        )
        audio += burst

    return np_.clip(audio, -1.0, 1.0).astype(np_.float32)


@dataclass(frozen=True)
class AcousticFeatures:
    """Compact acoustic features extracted around an impact candidate window."""

    rms_pre: float
    rms_impact: float
    peak_amp: float
    snr_db: float
    crest_factor: float
    band_low_ratio: float
    band_mid_ratio: float
    band_high_ratio: float
    high_to_low_ratio: float
    spectral_centroid_hz: float


def extract_acoustic_features(
    audio,
    sample_rate_hz: float,
    onset_s: float,
    t0_s: float = 0.0,
    windows: WindowConfig = WindowConfig(),
) -> AcousticFeatures:
    """Extract pre-window noise floor and impact-window spectral/energy features."""
    np_ = _require_numpy()
    sig = np_.asarray(audio, dtype=np_.float64).ravel()
    fs = float(sample_rate_hz)
    idx_onset = int(round((onset_s - t0_s) * fs))
    pre_n = max(16, int(round(windows.pre_window_ms * 1e-3 * fs)))
    imp_n = max(32, int(round(max(windows.impact_window_ms, 25.0) * 1e-3 * fs)))

    p0 = max(0, idx_onset - pre_n)
    p1 = max(p0 + 1, min(len(sig), idx_onset))
    i0 = max(0, min(len(sig) - 1, idx_onset))
    i1 = min(len(sig), i0 + imp_n)
    pre_seg = sig[p0:p1]
    imp_seg = sig[i0:i1] if i1 > i0 else sig[-min(len(sig), imp_n):]

    rms_pre = float(np_.sqrt(np_.mean(pre_seg * pre_seg))) if len(pre_seg) else 1e-6
    rms_imp = float(np_.sqrt(np_.mean(imp_seg * imp_seg))) if len(imp_seg) else 1e-6
    peak_amp = float(np_.max(np_.abs(imp_seg))) if len(imp_seg) else 0.0
    snr_db = float(20.0 * math.log10(max(rms_imp, 1e-6) / max(rms_pre, 1e-6)))
    crest = float(peak_amp / max(rms_imp, 1e-6))

    # Spectral band energy ratios
    win = np_.hanning(len(imp_seg)) if len(imp_seg) >= 4 else np_.ones(len(imp_seg))
    spec_mag = np_.abs(np_.fft.rfft(imp_seg * win)) ** 2
    freqs = np_.fft.rfftfreq(len(imp_seg), d=1.0 / fs)
    total_e = float(np_.sum(spec_mag)) + 1e-12
    low_e = float(np_.sum(spec_mag[(freqs >= 200.0) & (freqs < 1400.0)]))
    mid_e = float(np_.sum(spec_mag[(freqs >= 1400.0) & (freqs < 3200.0)]))
    high_e = float(np_.sum(spec_mag[(freqs >= 3200.0) & (freqs <= 7500.0)]))
    centroid = float(np_.sum(freqs * spec_mag) / total_e)
    return AcousticFeatures(
        rms_pre=rms_pre,
        rms_impact=rms_imp,
        peak_amp=peak_amp,
        snr_db=snr_db,
        crest_factor=crest,
        band_low_ratio=low_e / total_e,
        band_mid_ratio=mid_e / total_e,
        band_high_ratio=high_e / total_e,
        high_to_low_ratio=(high_e + 1e-9) / (low_e + 1e-9),
        spectral_centroid_hz=centroid,
    )


# ------------------------------------------------------------------ Probabilistic 6D estimator


@dataclass(frozen=True)
class Impact6DEstimate:
    """Probabilistic 6D impact detection, origin classification, and surface localization."""

    mode: str
    is_contact: bool
    contact_probability: float
    impact_origin: str              # "self_induced" | "externally_induced" | "no_contact"
    p_self_induced: float
    p_externally_induced: float
    top_hypothesis: str             # one of HYPOTHESES
    hypothesis_probabilities: dict[str, float]
    slam_action: str                # one of SLAM_ACTIONS
    onset_s: float | None
    detection_time_s: float | None
    detection_latency_ms: float | None
    linear_impulse_ns: tuple[float, float, float]
    angular_impulse_nms: tuple[float, float, float]
    impulse_6d: tuple[float, float, float, float, float, float]
    peak_force_n: tuple[float, float, float]
    peak_torque_nm: tuple[float, float, float]
    peak_wrench_6d: tuple[float, float, float, float, float, float]
    contact_point_map_m: tuple[float, float, float] | None
    contact_point_mean_m: tuple[float, float, float] | None
    contact_normal_map: tuple[float, float, float] | None
    impact_sector: str
    sector_probabilities: dict[str, float]
    surface_entropy_nats: float
    localization_confidence: float
    line_miss_m: float
    energy_ratio_rho: float
    compute_time_ms: float
    surface_probabilities: tuple[float, ...] = field(default=(), repr=False)
    diagnostics: dict[str, float] = field(default_factory=dict)


def _softmax_log(log_weights):
    np_ = _require_numpy()
    shifted = log_weights - float(np_.max(log_weights))
    exp_w = np_.exp(shifted)
    return exp_w / float(np_.sum(exp_w))


def _sigmoid(x: float) -> float:
    if x >= 0.0:
        z = math.exp(-min(x, 60.0))
        return 1.0 / (1.0 + z)
    z = math.exp(max(x, -60.0))
    return z / (1.0 + z)


def _find_candidate_onset(
    t,
    a_signal,
    alpha_signal,
    windows: WindowConfig,
    *,
    a_threshold: float = 5.5,
    alpha_threshold: float = 35.0,
):
    """Locate the strongest transient shock window and causal trigger timestamp."""
    np_ = _require_numpy()
    a_horiz = np_.linalg.norm(a_signal[:, :2], axis=1)
    a_mag = np_.linalg.norm(a_signal, axis=1)
    alpha_mag = np_.linalg.norm(alpha_signal, axis=1)
    # Combined dimensionless shock score
    score = np_.maximum(a_mag / a_threshold, alpha_mag / alpha_threshold)
    peak_idx = int(np_.argmax(score))
    peak_score = float(score[peak_idx])

    # Walk backward from peak up to impact_window_ms to find onset where shock rises above 25% of peak
    max_lookback_s = max(windows.impact_window_ms * 1e-3, 0.015)
    onset_floor = max(0.25 * peak_score, 0.45)
    onset_idx = peak_idx
    while onset_idx > 0 and (t[peak_idx] - t[onset_idx - 1]) <= max_lookback_s:
        if score[onset_idx - 1] >= onset_floor:
            onset_idx -= 1
        else:
            break

    # Causal detection index: first sample >= onset_idx crossing threshold (score >= 1.0)
    detect_idx = None
    for idx in range(onset_idx, min(len(t), peak_idx + 2)):
        if score[idx] >= 1.0:
            detect_idx = idx
            break

    # Estimate half-peak pulse width (ms) around peak
    half_peak = 0.5 * max(float(a_mag[peak_idx]), 1e-6)
    left = peak_idx
    while left > 0 and a_mag[left - 1] >= half_peak:
        left -= 1
    right = peak_idx
    while right + 1 < len(t) and a_mag[right + 1] >= half_peak:
        right += 1
    pulse_ms = float((t[right] - t[left]) * 1e3)
    # Minimum 1-sample span
    if right == left and len(t) > 1:
        pulse_ms = float(np_.median(np_.diff(t)) * 1e3)

    # Jerk magnitude around peak
    da_dt = np_.linalg.norm(np_.gradient(a_signal, t, axis=0), axis=1)
    win_start = max(0, onset_idx - 1)
    win_end = min(len(t), right + 2)
    peak_jerk = float(np_.max(da_dt[win_start:win_end]))
    return {
        "peak_idx": peak_idx,
        "onset_idx": onset_idx,
        "detect_idx": detect_idx,
        "onset_s": float(t[onset_idx]),
        "detect_s": float(t[detect_idx]) if detect_idx is not None else None,
        "peak_score": peak_score,
        "peak_a_mag": float(a_mag[peak_idx]),
        "peak_a_horiz": float(a_horiz[peak_idx]),
        "peak_a_vert": float(abs(a_signal[peak_idx, 2])),
        "peak_alpha_mag": float(alpha_mag[peak_idx]),
        "pulse_ms": pulse_ms,
        "peak_jerk": peak_jerk,
    }


def estimate_impact_6d(
    t_s,
    accel_imu,
    gyro,
    *,
    cmd_v_m_s=None,
    cmd_w_rad_s=None,
    wheel_v_m_s=None,
    wheel_w_rad_s=None,
    up=None,
    audio=None,
    audio_rate_hz: float = 16000.0,
    slam_obstacles_body=None,
    mode: str = "A4",
    windows: WindowConfig = WindowConfig(),
    body: MBot2RigidBody | None = None,
    surface_grid: ChassisSurfaceGrid | None = None,
    use_lever_arm: bool = True,
    true_onset_s: float | None = None,
) -> Impact6DEstimate:
    """Run probabilistic 6D impact detection, origin classification, and localization.

    Supports ablation modes ``A0``..``A5`` (see :data:`ABLATION_CONFIGS`).
    """
    np_ = _require_numpy()
    t_wall_start = time.perf_counter()
    if mode not in ABLATION_CONFIGS:
        raise ValueError(f"Unknown ablation mode {mode!r}; expected one of {ABLATION_MODES}")
    cfg = ABLATION_CONFIGS[mode]
    body = MBot2RigidBody.stock() if body is None else body

    t = np_.asarray(t_s, dtype=np_.float64)
    a_imu = np_.asarray(accel_imu, dtype=np_.float64)
    omega = np_.asarray(gyro, dtype=np_.float64)
    n = len(t)

    zeros = np_.zeros(n, dtype=np_.float64)
    cv = zeros if cmd_v_m_s is None else np_.asarray(cmd_v_m_s, dtype=np_.float64)
    cw = zeros if cmd_w_rad_s is None else np_.asarray(cmd_w_rad_s, dtype=np_.float64)
    wv = zeros if wheel_v_m_s is None else np_.asarray(wheel_v_m_s, dtype=np_.float64)
    ww = zeros if wheel_w_rad_s is None else np_.asarray(wheel_w_rad_s, dtype=np_.float64)

    # 1. Motion-residual isolation (active when use_motion_history=True)
    if cfg.use_motion_history:
        res = compute_motion_residuals(
            t, a_imu, omega, cv, cw, wv, ww, up=up, body=body, use_lever_arm=use_lever_arm
        )
        a_sig = res["a_residual"]
        alpha_sig = res["alpha_residual"]
        a_pred = res["a_predicted"]
        alpha_pred = res["alpha_predicted"]
    else:
        wrench_raw = reconstruct_wrench_trace(t, a_imu, omega, up=up, body=body, use_lever_arm=use_lever_arm)
        a_sig = wrench_raw["a_com_dyn_m_s2"]
        alpha_sig = wrench_raw["alpha_rad_s2"]
        a_pred = None
        alpha_pred = None

    # 2. Candidate transient shock detection
    cand = _find_candidate_onset(t, a_sig, alpha_sig, windows)
    onset_s = cand["onset_s"]

    # Pre-window and post-window slices
    pre_mask = (t >= onset_s - windows.pre_window_ms * 1e-3) & (t <= onset_s)
    if not np_.any(pre_mask):
        pre_mask[max(0, cand["onset_idx"] - 1)] = True
    post_start = onset_s + windows.impact_window_ms * 1e-3
    post_mask = (t >= post_start) & (t <= post_start + windows.post_window_ms * 1e-3)

    v_pre = float(np_.median(wv[pre_mask])) if cfg.use_motion_history else 0.0
    omega_pre = float(np_.median(ww[pre_mask])) if cfg.use_motion_history else float(np_.median(omega[pre_mask, 2]))
    cmd_v_pre = float(np_.median(cv[pre_mask]))
    cmd_w_pre = float(np_.median(cw[pre_mask]))
    cmd_span_mask = (t >= onset_s - 0.06) & (t <= onset_s + 0.06)
    cmd_step_v = float(np_.max(cv[cmd_span_mask]) - np_.min(cv[cmd_span_mask])) if np_.any(cmd_span_mask) else 0.0
    cmd_step_w = float(np_.max(cw[cmd_span_mask]) - np_.min(cw[cmd_span_mask])) if np_.any(cmd_span_mask) else 0.0

    # 3. Exact impulse reconstruction over impact_window_ms
    imp = reconstruct_impact_impulse(
        t, a_imu, omega, onset_s, windows.impact_window_ms,
        up=up, body=body, a_predicted=a_pred, alpha_predicted=alpha_pred,
        use_lever_arm=use_lever_arm,
    )
    J = imp["linear_impulse_ns"]
    L = imp["angular_impulse_nms"]
    j_mag = float(np_.linalg.norm(J))
    l_mag = float(np_.linalg.norm(L))

    # 4. Acoustic feature extraction (when microphone enabled and waveform available)
    ac_feat = None
    if cfg.use_mic and audio is not None:
        ac_feat = extract_acoustic_features(audio, audio_rate_hz, onset_s, t0_s=float(t[0]), windows=windows)

    # 5. Contact vs non-contact classification & 6-hypothesis physical posterior
    # Competing physical hypotheses (normalized posterior over HYPOTHESES):
    #   - stationary_obstacle: short self-induced static collision (delta_K <= 0, approach > 0)
    #   - moving_external_object: short dynamic/thrown external strike (delta_K > 0 or top hit or stationary)
    #   - sustained_external_push: longer continuous external force (external energy + longer duration > 45 ms)
    #   - ground_disturbance: uneven floor / bump / ramp (upward J_z dominant, low jerk)
    #   - internal_disturbance: hard braking / wheel slip / motor reversal / quiet or command-explained
    #   - unknown: ambiguous / low-confidence / unmodeled (incl. acoustic-only non-contact events)
    j_horiz = float(math.hypot(J[0], J[1]))
    j_vert = float(abs(J[2]))
    # Floor bumps / ramps push UP (+Z) with vertical impulse dominating horizontal;
    # top chassis strikes push DOWN (-Z).
    is_floor_bump_like = (J[2] > 0.0) and (j_vert > 1.25 * max(j_horiz, 1e-6))
    is_top_hit_like = (J[2] < -0.015) and (j_vert > 0.9 * max(j_horiz, 1e-6))

    # Work-energy impulse invariant (computed before hypothesis scoring)
    v_pre_vec = np_.array([v_pre, 0.0, 0.0], dtype=np_.float64)
    omega_pre_vec = np_.array([0.0, 0.0, omega_pre], dtype=np_.float64)
    inv_I = np_.linalg.inv(body.inertia_mat)
    k_imp = 0.5 * float(np_.dot(J, J)) / body.mass_kg + 0.5 * float(L @ inv_I @ L)
    delta_k = float(np_.dot(v_pre_vec, J)) + float(np_.dot(omega_pre_vec, L)) + k_imp
    rho_k = delta_k / max(k_imp, 1e-9)
    pre_speed = abs(v_pre) + spec.BODY_RADIUS_M * abs(omega_pre)
    post_sustained_a = float(np_.mean(np_.linalg.norm(a_sig[post_mask], axis=1))) if np_.any(post_mask) else 0.0
    is_sustained_force = (cand["pulse_ms"] >= 42.0) or (post_sustained_a >= 2.2 and cand["pulse_ms"] >= 28.0)

    # Sustained external push has significant impulse over a longer window without motor command change.
    no_cmd_change = (cmd_step_v < 0.08) and (cmd_step_w < 0.3) and (abs(cmd_v_pre) < 0.06) and (abs(cmd_w_pre) < 0.2)
    # Require minimum kinematic impulse so loud non-contact sounds NEVER trigger alone
    imp_score = (j_mag - 0.032) / 0.014
    peak_score = (cand["peak_a_mag"] - 5.2) / 1.8
    jerk_score = (cand["peak_jerk"] - 260.0) / 140.0
    # Do NOT penalize duration if this looks like an uncommanded sustained external push on a quiet robot
    duration_penalty = 0.0 if (cfg.use_motion_history and no_cmd_change and j_mag >= 0.045) else max(
        0.0, (cand["pulse_ms"] - 55.0) / 22.0
    )

    log_odds = 0.9 * imp_score + 0.7 * peak_score + 0.65 * jerk_score - 1.35 * duration_penalty
    if cfg.use_motion_history and no_cmd_change and j_mag >= 0.045 and cand["peak_a_mag"] >= 2.8:
        # Uncommanded external push / strike when motor commands are zero
        log_odds = max(log_odds, 1.6 + (j_mag - 0.045) / 0.02)
    if is_floor_bump_like:
        log_odds -= 5.0

    if cfg.use_motion_history:
        wheel_drop_s = abs(float(np_.mean(wv[post_mask])) - v_pre) if np_.any(post_mask) else 0.0
        if cmd_step_v > 0.15 and cand["pulse_ms"] > 45.0 and cand["peak_a_mag"] < 8.0:
            log_odds -= 2.8
        if cmd_step_w > 0.8 and cand["pulse_ms"] > 45.0 and cand["peak_a_mag"] < 7.0:
            log_odds -= 2.4
        if wheel_drop_s < 0.02 and j_mag < 0.045 and cand["peak_jerk"] < 250.0:
            log_odds -= 1.8

    if ac_feat is not None:
        # Acoustic corroboration boosts genuine impacts and penalizes quiet braking/slip,
        # while NEVER overriding near-zero IMU kinematic impulse (loud non-contact sounds stay rejected).
        if j_mag >= 0.028 and (cand["peak_a_mag"] >= 4.0 or (cfg.use_motion_history and no_cmd_change and cand["peak_a_mag"] >= 2.8)):
            if ac_feat.snr_db >= 8.0:
                log_odds += min(2.2, 0.18 * (ac_feat.snr_db - 6.0))
            elif ac_feat.snr_db < 3.5 and not (cfg.use_motion_history and no_cmd_change and is_sustained_force):
                # Sustained soft hand push can be acoustically quiet; do not veto uncommanded push.
                log_odds -= 1.6
        else:
            log_odds = min(log_odds, -3.5)

    p_contact = _sigmoid(log_odds)
    is_contact = bool(p_contact >= 0.5 and j_mag >= 0.022)

    # 6. Work-energy impact origin classification (self_induced vs externally_induced)
    if not is_contact:
        p_self = 0.0
        p_ext = 0.0
        impact_origin = "no_contact"
    elif not cfg.use_motion_history:
        # Without pre-impact velocity history, linear kinetic energy change is unobservable;
        # only downward top-of-chassis impacts can be clearly attributed as external.
        if is_top_hit_like:
            p_ext = 0.88
        else:
            p_ext = 0.35
        p_self = 1.0 - p_ext
        impact_origin = "self_induced" if p_self >= 0.5 else "externally_induced"
    else:
        if is_top_hit_like:
            p_ext = 0.95
        elif pre_speed < 0.045:
            p_ext = max(_sigmoid((j_mag - 0.02) / 0.015), 0.92)
        else:
            p_ext = _sigmoid((rho_k - 0.18) / 0.24)
        p_self = 1.0 - p_ext
        impact_origin = "externally_induced" if p_ext >= 0.5 else "self_induced"

    # Compute normalized 6-hypothesis posterior + SLAM action recommendation
    def _build_hypothesis_posterior(line_miss: float = 0.02) -> tuple[dict[str, float], str, str]:
        # Log-scores across HYPOTHESES
        scores = {h: -4.0 for h in HYPOTHESES}
        if not is_contact:
            if is_floor_bump_like:
                scores["ground_disturbance"] = 2.6
                scores["internal_disturbance"] = -1.2
                scores["unknown"] = -0.8
            elif (cmd_step_v > 0.10 or cmd_step_w > 0.40 or cand["peak_a_mag"] > 1.5):
                scores["internal_disturbance"] = 2.4
                scores["unknown"] = -0.4
                scores["ground_disturbance"] = -1.6
            else:
                # Quiet baseline or loud acoustic distractor with no kinematic event
                scores["unknown"] = 1.8
                scores["internal_disturbance"] = 0.2
        else:
            # Contact event: distribute across stationary_obstacle, moving_external_object, sustained_external_push
            # plus small residual mass on unknown if line-of-action residual is poor (e.g. multi-contact)
            multi_or_poor = max(0.0, (line_miss - 0.025) / 0.015)
            scores["stationary_obstacle"] = 2.6 * p_self - 2.2 * p_ext - (1.8 if is_sustained_force else 0.0) - 0.5 * multi_or_poor
            scores["moving_external_object"] = (
                2.6 * p_ext - 1.8 * p_self + (1.2 if is_top_hit_like else 0.0)
                - (2.6 if is_sustained_force else 0.0) - 0.4 * multi_or_poor
            )
            scores["sustained_external_push"] = (
                2.6 * p_ext - 1.8 * p_self
                + (2.4 if is_sustained_force else -2.8)
                - (1.4 if is_top_hit_like else 0.0)
            )
            scores["ground_disturbance"] = 1.5 if is_floor_bump_like else -3.5
            scores["internal_disturbance"] = -2.8 - 1.5 * max(0.0, p_contact - 0.5)
            scores["unknown"] = -1.2 + 1.1 * multi_or_poor + (0.8 if (not cfg.use_motion_history and not is_top_hit_like) else 0.0)

        vals = np_.array([scores[h] for h in HYPOTHESES], dtype=np_.float64)
        probs_h = _softmax_log(vals)
        post = {h: round(float(p), 6) for h, p in zip(HYPOTHESES, probs_h)}
        top_h = max(post.items(), key=lambda kv: kv[1])[0]

        if not is_contact or top_h == "internal_disturbance":
            action = "none"
        elif post["stationary_obstacle"] >= 0.55:
            action = "update_static_map_and_uncertainty"
        elif (post["moving_external_object"] + post["sustained_external_push"] + post["ground_disturbance"] + post["unknown"]) >= 0.45:
            action = "inflate_pose_uncertainty_only"
        else:
            action = "inflate_pose_uncertainty_only"
        return post, top_h, action

    # 7. Probabilistic contact surface localization over CAD or coarse hull points
    if surface_grid is None:
        surface_grid = build_cad_surface_grid() if cfg.use_cad else build_coarse_surface_grid()

    pts = surface_grid.points_m
    nrms = surface_grid.normals
    m_pts = len(pts)

    if not is_contact or j_mag < 1e-6:
        hyp_post, top_hyp, slam_act = _build_hypothesis_posterior(0.0)
        compute_ms = (time.perf_counter() - t_wall_start) * 1e3
        return Impact6DEstimate(
            mode=mode,
            is_contact=False,
            contact_probability=float(p_contact),
            impact_origin="no_contact",
            p_self_induced=0.0,
            p_externally_induced=0.0,
            top_hypothesis=top_hyp,
            hypothesis_probabilities=hyp_post,
            slam_action=slam_act,
            onset_s=None,
            detection_time_s=None,
            detection_latency_ms=None,
            linear_impulse_ns=tuple(float(x) for x in J),
            angular_impulse_nms=tuple(float(x) for x in L),
            impulse_6d=tuple(float(x) for x in imp["impulse_6d"]),
            peak_force_n=tuple(float(x) for x in imp["peak_force_n"]),
            peak_torque_nm=tuple(float(x) for x in imp["peak_torque_nm"]),
            peak_wrench_6d=tuple(float(x) for x in imp["peak_wrench_6d"]),
            contact_point_map_m=None,
            contact_point_mean_m=None,
            contact_normal_map=None,
            impact_sector="none",
            sector_probabilities={"none": 1.0},
            surface_entropy_nats=math.log(max(m_pts, 1)),
            localization_confidence=0.0,
            line_miss_m=float("nan"),
            energy_ratio_rho=float(rho_k),
            compute_time_ms=float(compute_ms),
            surface_probabilities=(),
            diagnostics={
                "j_mag_ns": j_mag,
                "l_mag_nms": l_mag,
                "peak_a_m_s2": cand["peak_a_mag"],
                "peak_jerk_m_s3": cand["peak_jerk"],
                "pulse_ms": cand["pulse_ms"],
            },
        )

    j_hat = J / j_mag
    r_rel = pts - body.com_vec[None, :]

    # Term 1: Linear/angular impulse moment residual L = r_rel x J (in effective lever-arm metres)
    l_pred = np_.cross(r_rel, J[None, :])
    moment_err_m = np_.linalg.norm(l_pred - L[None, :], axis=1) / max(j_mag, 1e-6)
    sigma_moment_m = 0.012
    log_like = -0.5 * (moment_err_m / sigma_moment_m) ** 2

    # Term 2: Unilateral compression (external contact pushes INWARD: -J_hat . n_p > 0)
    compression = -(nrms @ j_hat)
    # Soft penalty for pulling faces (compression < 0), mild preference for normal alignment
    sigma_comp = 0.16
    log_like += -0.5 * (np_.maximum(0.0, 0.15 - compression) / sigma_comp) ** 2 + 1.8 * compression

    # Term 3: Conditioned pre-impact local surface velocity soft prior (NEVER a hard zero mask!)
    # Relaxed automatically by w_self = p_self_induced when externally induced impact is detected.
    if cfg.use_motion_history:
        v_point = v_pre_vec[None, :] + np_.cross(omega_pre_vec[None, :], pts)
        v_approach = np_.sum(v_point * nrms, axis=1)        # > 0 means surface moving into obstacle
        v_oppose = -(v_point @ j_hat)                       # > 0 means impulse opposes surface motion
        v_scale = max(0.08, abs(v_pre) + spec.BODY_RADIUS_M * abs(omega_pre))
        w_self = float(p_self)
        log_like += w_self * (
            2.4 * np_.tanh(v_approach / v_scale)
            + 1.2 * np_.tanh(v_oppose / v_scale)
        )

    # Term 4: Acoustic spatial location likelihood from CyberPi mic (MIC_PORT_XYZ)
    # Material stiffness also shifts high-to-low ratio, so use an honest broad sigma (1.8)
    # that breaks kinematic symmetries without overriding crisp L = r x J moment constraints.
    if ac_feat is not None:
        d_mic = np_.linalg.norm(pts - body.mic_vec[None, :], axis=1)
        expected_h2l = 1.6 * np_.exp(-14.0 * d_mic)
        obs_h2l = min(ac_feat.high_to_low_ratio, 3.0)
        log_h2l_err = np_.log((obs_h2l + 0.08) / (expected_h2l + 0.08))
        log_like += -0.5 * (log_h2l_err / 1.80) ** 2

    # Term 5: Optional SLAM map obstacle prior (A5), conditioned on w_self
    if cfg.use_slam_prior and slam_obstacles_body is not None and len(slam_obstacles_body) > 0:
        obs_pts = np_.asarray(slam_obstacles_body, dtype=np_.float64)
        if obs_pts.ndim == 2 and obs_pts.shape[1] >= 2:
            if obs_pts.shape[1] == 2:
                # 2D planar SLAM walls/occupied cells (x, y) -> measure horizontal distance to hull points
                diff_xy = pts[:, None, :2] - obs_pts[None, :, :2]
                min_dist = np_.min(np_.linalg.norm(diff_xy, axis=2), axis=1)
            else:
                diff_3d = pts[:, None, :3] - obs_pts[None, :, :3]
                min_dist = np_.min(np_.linalg.norm(diff_3d, axis=2), axis=1)
            sigma_map = 0.030
            w_self = float(p_self) if cfg.use_motion_history else 0.7
            log_like += -w_self * 0.5 * (np_.minimum(min_dist, 0.15) / sigma_map) ** 2

    probs = _softmax_log(log_like)
    best_idx = int(np_.argmax(probs))
    map_pt = pts[best_idx]
    map_nrm = nrms[best_idx]
    mean_pt = probs @ pts
    line_miss_m = float(moment_err_m[best_idx])

    entropy = float(-np_.sum(probs * np_.log(np_.maximum(probs, 1e-15))))
    max_entropy = math.log(max(m_pts, 2))
    confidence = float(max(0.0, min(1.0, 1.0 - entropy / max_entropy)))

    sector_probs: dict[str, float] = {}
    for sec, pr in zip(surface_grid.sectors, probs):
        sector_probs[sec] = sector_probs.get(sec, 0.0) + float(pr)
    best_sector = max(sector_probs.items(), key=lambda kv: kv[1])[0]

    ref_onset = onset_s if true_onset_s is None else true_onset_s
    detect_s = cand["detect_s"] if cand["detect_s"] is not None else onset_s
    latency_ms = float(max(0.0, (detect_s - ref_onset) * 1e3))
    hyp_post, top_hyp, slam_act = _build_hypothesis_posterior(line_miss_m)
    compute_ms = (time.perf_counter() - t_wall_start) * 1e3

    return Impact6DEstimate(
        mode=mode,
        is_contact=True,
        contact_probability=float(p_contact),
        impact_origin=impact_origin,
        p_self_induced=float(p_self),
        p_externally_induced=float(p_ext),
        top_hypothesis=top_hyp,
        hypothesis_probabilities=hyp_post,
        slam_action=slam_act,
        onset_s=float(onset_s),
        detection_time_s=float(detect_s),
        detection_latency_ms=latency_ms,
        linear_impulse_ns=tuple(float(x) for x in J),
        angular_impulse_nms=tuple(float(x) for x in L),
        impulse_6d=tuple(float(x) for x in imp["impulse_6d"]),
        peak_force_n=tuple(float(x) for x in imp["peak_force_n"]),
        peak_torque_nm=tuple(float(x) for x in imp["peak_torque_nm"]),
        peak_wrench_6d=tuple(float(x) for x in imp["peak_wrench_6d"]),
        contact_point_map_m=tuple(float(x) for x in map_pt),
        contact_point_mean_m=tuple(float(x) for x in mean_pt),
        contact_normal_map=tuple(float(x) for x in map_nrm),
        impact_sector=best_sector,
        sector_probabilities={k: round(v, 6) for k, v in sorted(sector_probs.items())},
        surface_entropy_nats=entropy,
        localization_confidence=confidence,
        line_miss_m=line_miss_m,
        energy_ratio_rho=float(rho_k),
        compute_time_ms=float(compute_ms),
        surface_probabilities=tuple(float(x) for x in probs),
        diagnostics={
            "j_mag_ns": j_mag,
            "l_mag_nms": l_mag,
            "peak_a_m_s2": cand["peak_a_mag"],
            "peak_jerk_m_s3": cand["peak_jerk"],
            "pulse_ms": cand["pulse_ms"],
            "acoustic_snr_db": float(ac_feat.snr_db) if ac_feat is not None else float("nan"),
        },
    )


# ------------------------------------------------------------------ H5: A0-A5 Ablation Evaluator


def _angle_deg(v1, v2) -> float:
    np_ = _require_numpy()
    a = np_.asarray(v1, dtype=np_.float64)
    b = np_.asarray(v2, dtype=np_.float64)
    na = float(np_.linalg.norm(a))
    nb = float(np_.linalg.norm(b))
    if na < 1e-9 or nb < 1e-9:
        return 180.0
    cos_a = max(-1.0, min(1.0, float(np_.dot(a, b) / (na * nb))))
    return float(math.degrees(math.acos(cos_a)))


def evaluate_ablation_suite(
    trials: Sequence[Mapping[str, object]],
    *,
    modes: Sequence[str] = ABLATION_MODES,
    windows: WindowConfig = WindowConfig(),
    body: MBot2RigidBody | None = None,
) -> dict[str, object]:
    """Evaluate A0-A5 ablation configurations on matched positive and negative trials.

    Each trial mapping provides time-series arrays (``t_s``, ``accel_imu``, ``gyro``,
    ``cmd_v_m_s``, ``cmd_w_rad_s``, ``wheel_v_m_s``, ``wheel_w_rad_s``, optional ``up``,
    ``audio``, ``audio_rate_hz``, ``slam_obstacles_body``) and ground-truth labels
    (``is_contact``, ``impact_origin``, ``scenario_kind``, ``contact_point_body_m``,
    ``force_body_n``, ``torque_body_nm``, ``impulse_6d``, ``impact_sector``,
    ``impact_time_s``, ``source_backend``).
    """
    np_ = _require_numpy()
    body = MBot2RigidBody.stock() if body is None else body
    cad_grid = build_cad_surface_grid()
    coarse_grid = build_coarse_surface_grid()

    results_by_mode: dict[str, dict[str, object]] = {}
    backends = sorted({str(tr.get("source_backend", "unknown")) for tr in trials})

    for mode in modes:
        cfg = ABLATION_CONFIGS[mode]
        grid = cad_grid if cfg.use_cad else coarse_grid

        tp = fp = tn = fn = 0
        origin_correct = 0
        hyp_correct = 0
        hyp_total = 0
        slam_action_correct = 0
        slam_action_total = 0
        loc_errors_cm = []
        dir_errors_deg = []
        force_errors = []
        torque_errors = []
        lin_imp_errors = []
        ang_imp_errors = []
        sector_hits = 0
        sector_total = 0
        latencies_ms = []
        compute_times_ms = []
        neg_by_kind: dict[str, list[int]] = {}
        origin_breakdown: dict[str, list[int]] = {}

        for tr in trials:
            est = estimate_impact_6d(
                tr["t_s"],
                tr["accel_imu"],
                tr["gyro"],
                cmd_v_m_s=tr.get("cmd_v_m_s"),
                cmd_w_rad_s=tr.get("cmd_w_rad_s"),
                wheel_v_m_s=tr.get("wheel_v_m_s"),
                wheel_w_rad_s=tr.get("wheel_w_rad_s"),
                up=tr.get("up"),
                audio=tr.get("audio"),
                audio_rate_hz=float(tr.get("audio_rate_hz", 16000.0)),
                slam_obstacles_body=tr.get("slam_obstacles_body"),
                mode=mode,
                windows=windows,
                body=body,
                surface_grid=grid,
                true_onset_s=tr.get("impact_time_s") if tr.get("is_contact") else None,
            )
            compute_times_ms.append(est.compute_time_ms)
            gt_contact = bool(tr["is_contact"])
            gt_origin = str(tr.get("impact_origin", "self_induced" if gt_contact else "no_contact"))
            kind = str(tr.get("scenario_kind", "unknown"))

            is_origin_ok = int(est.impact_origin == gt_origin)
            origin_correct += is_origin_ok
            origin_breakdown.setdefault(gt_origin, []).append(is_origin_ok)
            if "expected_hypothesis" in tr and tr["expected_hypothesis"] is not None:
                hyp_total += 1
                if est.top_hypothesis == tr["expected_hypothesis"]:
                    hyp_correct += 1
            if "expected_slam_action" in tr and tr["expected_slam_action"] is not None:
                slam_action_total += 1
                if est.slam_action == tr["expected_slam_action"]:
                    slam_action_correct += 1

            if gt_contact:
                if est.is_contact:
                    tp += 1
                    gt_pt = np_.asarray(tr["contact_point_body_m"], dtype=np_.float64)
                    est_pt = np_.asarray(est.contact_point_map_m, dtype=np_.float64)
                    loc_errors_cm.append(float(np_.linalg.norm(est_pt - gt_pt) * 100.0))

                    gt_imp = np_.asarray(tr["impulse_6d"], dtype=np_.float64)
                    est_imp = np_.asarray(est.impulse_6d, dtype=np_.float64)
                    dir_errors_deg.append(_angle_deg(est_imp[:3], gt_imp[:3]))
                    lin_imp_errors.append(est_imp[:3] - gt_imp[:3])
                    ang_imp_errors.append(est_imp[3:] - gt_imp[3:])

                    if "force_body_n" in tr and tr["force_body_n"] is not None:
                        force_errors.append(
                            np_.asarray(est.peak_force_n, dtype=np_.float64)
                            - np_.asarray(tr["force_body_n"], dtype=np_.float64)
                        )
                    if "torque_body_nm" in tr and tr["torque_body_nm"] is not None:
                        torque_errors.append(
                            np_.asarray(est.peak_torque_nm, dtype=np_.float64)
                            - np_.asarray(tr["torque_body_nm"], dtype=np_.float64)
                        )

                    sector_total += 1
                    if est.impact_sector == tr.get("impact_sector"):
                        sector_hits += 1
                    if est.detection_latency_ms is not None:
                        latencies_ms.append(est.detection_latency_ms)
                else:
                    fn += 1
            else:
                neg_by_kind.setdefault(kind, []).append(int(est.is_contact))
                if est.is_contact:
                    fp += 1
                else:
                    tn += 1

        pos_total = tp + fn
        neg_total = fp + tn
        tpr = tp / pos_total if pos_total else 0.0
        fpr = fp / neg_total if neg_total else 0.0
        precision = tp / (tp + fp) if (tp + fp) else 0.0
        f1 = (2 * precision * tpr / (precision + tpr)) if (precision + tpr) else 0.0

        def _rmse(errs):
            if not errs:
                return float("nan")
            arr = np_.asarray(errs, dtype=np_.float64)
            return float(np_.sqrt(np_.mean(arr * arr)))

        def _mae(errs):
            if not errs:
                return float("nan")
            arr = np_.asarray(errs, dtype=np_.float64)
            return float(np_.mean(np_.abs(arr)))

        results_by_mode[mode] = {
            "description": cfg.description,
            "tp": tp,
            "fp": fp,
            "tn": tn,
            "fn": fn,
            "tpr": round(tpr, 4),
            "fpr": round(fpr, 4),
            "precision": round(precision, 4),
            "f1": round(f1, 4),
            "origin_accuracy": round(origin_correct / max(len(trials), 1), 4),
            "origin_accuracy_by_class": {
                k: round(sum(v) / len(v), 4) for k, v in sorted(origin_breakdown.items())
            },
            "hypothesis_accuracy": round(hyp_correct / hyp_total, 4) if hyp_total else None,
            "slam_action_accuracy": round(slam_action_correct / slam_action_total, 4) if slam_action_total else None,
            "fpr_by_negative_scenario": {
                k: round(sum(v) / len(v), 4) for k, v in sorted(neg_by_kind.items())
            },
            "contact_loc_mean_cm": round(float(np_.mean(loc_errors_cm)), 3) if loc_errors_cm else None,
            "contact_loc_median_cm": round(float(np_.median(loc_errors_cm)), 3) if loc_errors_cm else None,
            "contact_loc_mean_mm": round(float(np_.mean(loc_errors_cm)) * 10.0, 2) if loc_errors_cm else None,
            "direction_error_mean_deg": round(float(np_.mean(dir_errors_deg)), 3) if dir_errors_deg else None,
            "linear_impulse_rmse_ns": round(_rmse(lin_imp_errors), 5) if lin_imp_errors else None,
            "linear_impulse_mae_ns": round(_mae(lin_imp_errors), 5) if lin_imp_errors else None,
            "angular_impulse_rmse_nms": round(_rmse(ang_imp_errors), 6) if ang_imp_errors else None,
            "force_rmse_n": round(_rmse(force_errors), 4) if force_errors else None,
            "force_mae_n": round(_mae(force_errors), 4) if force_errors else None,
            "torque_rmse_nm": round(_rmse(torque_errors), 5) if torque_errors else None,
            "torque_mae_nm": round(_mae(torque_errors), 5) if torque_errors else None,
            "sector_accuracy": round(sector_hits / sector_total, 4) if sector_total else None,
            "detection_latency_mean_ms": round(float(np_.mean(latencies_ms)), 3) if latencies_ms else None,
            "compute_time_mean_ms_host": round(float(np_.mean(compute_times_ms)), 3) if compute_times_ms else None,
        }

    return {
        "schema_version": "openmbot.impact_6d.ablation.v1",
        "trial_count": len(trials),
        "positive_count": sum(1 for tr in trials if tr["is_contact"]),
        "negative_count": sum(1 for tr in trials if not tr["is_contact"]),
        "source_backends": backends,
        "window_config": asdict(windows),
        "compute_platform": "host_python_numpy_fp64",
        "esp32_lx6_measured": False,
        "observability_limits": list(OBSERVABILITY_LIMITS),
        "modes": results_by_mode,
    }
