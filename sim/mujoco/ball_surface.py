"""Rotating body-fixed ball surface geometry, ribs, valve asymmetry, and anisotropic friction (P2a).

Defines the ball radius in the rotating ball's material frame:
    r(theta_b, phi_b, t) = R0 + dr_shape + dr_ribs + dr_valve + dr_seam (+ dr_elastic)

Crucially, every surface feature rotates strictly with the ball quaternion
so no world-fixed disturbance pattern can leak into controller training.
"""

from dataclasses import dataclass
import math

import mujoco
import numpy as np


def _unit(vec) -> np.ndarray:
    arr = np.asarray(vec, dtype=np.float64)
    norm = float(np.linalg.norm(arr))
    if norm <= 1e-12:
        raise ValueError("Direction vector must have positive norm")
    return arr / norm


@dataclass(frozen=True)
class SurfaceProfile:
    """Body-fixed imperfections, circumferential ribs, and directional friction."""

    radius_m: float = 0.300
    ellipticity_xyz: tuple[float, float, float] = (0.008, -0.004, -0.004)
    rib_amplitude_m: float = 0.0012
    rib_count: int = 24
    rib_axis_b: tuple[float, float, float] = (0.0, 0.0, 1.0)
    valve_dir_b: tuple[float, float, float] = (0.0, 0.0, -1.0)
    valve_bump_m: float = -0.0015
    valve_width_rad: float = 0.14
    seam_amplitude_m: float = 0.0004
    seam_width_rad: float = 0.035
    mu_along_rib: float = 0.62
    mu_across_rib: float = 0.84
    normal_tilt_gain: float = 1.0
    anisotropy_drag_gain: float = 1.0
    slip_scale_mps: float = 0.025


class BodyFixedSurface:
    """Evaluates rotating surface height, perturbed normals, and rib-anisotropic friction."""

    def __init__(self, profile: SurfaceProfile):
        self.profile = profile
        self._ell = np.asarray(profile.ellipticity_xyz, dtype=np.float64)
        self._rib_axis_b = _unit(profile.rib_axis_b)
        self._valve_dir_b = _unit(profile.valve_dir_b)
        self._zero_torque = np.zeros(3, dtype=np.float64)

    def radial_offset_body(self, u_b: np.ndarray) -> float:
        """Compute dr_shape + dr_ribs + dr_valve + dr_seam at body-frame unit vector u_b."""
        u = u_b / max(float(np.linalg.norm(u_b)), 1e-12)
        p = self.profile

        # 1. Triaxial ellipticity: R0 * sum_i e_i * u_i^2
        dr_shape = p.radius_m * float(np.dot(self._ell, u * u))

        # 2. Circumferential ribs along polar angle theta_b from rib_axis_b.
        cos_theta = float(np.clip(np.dot(u, self._rib_axis_b), -1.0, 1.0))
        theta = math.acos(cos_theta)
        dr_ribs = p.rib_amplitude_m * math.cos(p.rib_count * theta)

        # 3. Localized valve dimple/bump.
        cos_v = float(np.clip(np.dot(u, self._valve_dir_b), -1.0, 1.0))
        ang_v = math.acos(cos_v)
        dr_valve = p.valve_bump_m * math.exp(-0.5 * (ang_v / max(p.valve_width_rad, 1e-4)) ** 2)

        # 4. Mold seam along equator (theta = pi/2).
        d_eq = theta - 0.5 * math.pi
        dr_seam = p.seam_amplitude_m * math.exp(-0.5 * (d_eq / max(p.seam_width_rad, 1e-4)) ** 2)

        return float(dr_shape + dr_ribs + dr_valve + dr_seam)

    def surface_normal_body(self, u_b: np.ndarray, eps: float = 1e-4) -> np.ndarray:
        """Return body-frame perturbed unit surface normal via tangential finite difference."""
        u = u_b / max(float(np.linalg.norm(u_b)), 1e-12)
        # Orthonormal tangent basis (e1, e2) at u on S^2.
        ref = np.array((1.0, 0.0, 0.0)) if abs(u[0]) < 0.9 else np.array((0.0, 1.0, 0.0))
        e1 = np.cross(u, ref)
        e1 /= np.linalg.norm(e1)
        e2 = np.cross(u, e1)

        dr1 = (self.radial_offset_body(u + eps * e1) - self.radial_offset_body(u - eps * e1)) / (2.0 * eps)
        dr2 = (self.radial_offset_body(u + eps * e2) - self.radial_offset_body(u - eps * e2)) / (2.0 * eps)
        grad_tan = (dr1 * e1 + dr2 * e2) / max(self.profile.radius_m, 1e-4)
        n_b = u - grad_tan
        return n_b / max(float(np.linalg.norm(n_b)), 1e-12)

    def rib_tangent_body(self, u_b: np.ndarray) -> np.ndarray:
        """Return body-frame unit tangent vector running along the circumferential rib."""
        t_b = np.cross(self._rib_axis_b, u_b)
        norm = float(np.linalg.norm(t_b))
        if norm <= 1e-9:
            ref = np.array((1.0, 0.0, 0.0)) if abs(self._rib_axis_b[0]) < 0.9 else np.array((0.0, 1.0, 0.0))
            t_b = np.cross(self._rib_axis_b, ref)
            norm = float(np.linalg.norm(t_b))
        return t_b / norm

    def directional_friction(self, u_b: np.ndarray, tangent_dir_b: np.ndarray) -> float:
        """Interpolate friction mu(psi) = mu_along*cos^2(psi) + mu_across*sin^2(psi)."""
        t_rib = self.rib_tangent_body(u_b)
        v = tangent_dir_b - float(np.dot(tangent_dir_b, u_b)) * u_b
        v_norm = float(np.linalg.norm(v))
        if v_norm <= 1e-12:
            return 0.5 * (self.profile.mu_along_rib + self.profile.mu_across_rib)
        v_hat = v / v_norm
        cos_psi = float(np.clip(np.dot(v_hat, t_rib), -1.0, 1.0))
        cos2 = cos_psi * cos_psi
        return float(self.profile.mu_along_rib * cos2 + self.profile.mu_across_rib * (1.0 - cos2))

    def radial_offset_world(self, data, sphere_body_id: int, point_world: np.ndarray) -> float:
        """Transform world contact point into rotating ball frame and evaluate radial offset."""
        ball_pos = data.xpos[sphere_body_id]
        ball_rot = data.xmat[sphere_body_id].reshape(3, 3)
        d_w = point_world - ball_pos
        norm = float(np.linalg.norm(d_w))
        if norm <= 1e-9:
            return 0.0
        u_b = ball_rot.T @ (d_w / norm)
        return self.radial_offset_body(u_b)

    def surface_normal_world(self, data, sphere_body_id: int, point_world: np.ndarray) -> np.ndarray:
        """Return world-frame perturbed surface normal rotated with the ball."""
        ball_pos = data.xpos[sphere_body_id]
        ball_rot = data.xmat[sphere_body_id].reshape(3, 3)
        d_w = point_world - ball_pos
        norm = float(np.linalg.norm(d_w))
        if norm <= 1e-9:
            return np.array((0.0, 0.0, 1.0))
        u_b = ball_rot.T @ (d_w / norm)
        return ball_rot @ self.surface_normal_body(u_b)

    def apply_passive(self, model, data, trial) -> None:
        """Apply conservative normal-slope tilt and dissipative rib-anisotropic traction forces."""
        ball_pos = data.xpos[trial.sphere]
        ball_rot = data.xmat[trial.sphere].reshape(3, 3)
        ball_lin = data.qvel[trial.ball_dof:trial.ball_dof + 3]
        ball_ang_w = ball_rot @ data.qvel[trial.ball_dof + 3:trial.ball_dof + 6]
        mu_mean = 0.5 * (self.profile.mu_along_rib + self.profile.mu_across_rib)
        q = data.qpos[trial.mode_qpos]

        for idx, (geom_id, body_id) in enumerate(zip(trial.supports, trial.support_bodies, strict=True)):
            p_sup = data.geom_xpos[geom_id]
            d_w = p_sup - ball_pos
            dist = float(np.linalg.norm(d_w))
            if dist <= 1e-9:
                continue
            u_w = d_w / dist
            u_b = ball_rot.T @ u_w
            dr = self.radial_offset_body(u_b)
            delta_i = trial._support_touch_dist[idx] + dr - dist
            if delta_i <= 0.0:
                continue

            # Approximate normal load from patch indentation for tangential slope & anisotropy terms.
            f_n = max(0.0, float(trial._k_patch[idx] * max(0.0, delta_i - float(q[0]))))
            if f_n <= 1e-6:
                continue

            # 1. Surface slope tilt force: redirects normal along perturbed surface normal n_w.
            n_w = ball_rot @ self.surface_normal_body(u_b)
            n_tan = n_w - float(np.dot(n_w, u_w)) * u_w
            f_slope = self.profile.normal_tilt_gain * f_n * n_tan

            # 2. Direction-dependent rib friction delta (extra drag across ribs, lower along ribs).
            mujoco.mj_jac(model, data, trial._jac_sup, None, p_sup, body_id)
            v_sup = trial._jac_sup @ data.qvel
            v_ball_pt = ball_lin + np.cross(ball_ang_w, d_w)
            v_rel = v_sup - v_ball_pt
            v_tan = v_rel - float(np.dot(v_rel, u_w)) * u_w
            speed = float(np.linalg.norm(v_tan))
            f_aniso = np.zeros(3)
            if speed > 1e-6:
                v_tan_b = ball_rot.T @ (v_tan / speed)
                mu_dir = self.directional_friction(u_b, v_tan_b)
                delta_mu = max(0.0, mu_dir - mu_mean)
                # Strictly dissipative drag opposing relative tangential slip across ribs.
                f_mag = self.profile.anisotropy_drag_gain * delta_mu * f_n * math.tanh(
                    speed / max(self.profile.slip_scale_mps, 1e-4)
                )
                f_aniso = -f_mag * (v_tan / speed)

            total_f = f_slope + f_aniso
            if np.any(total_f != 0.0):
                mujoco.mj_applyFT(model, data, total_f, self._zero_torque, p_sup, body_id, data.qfrc_passive)
                mujoco.mj_applyFT(model, data, -total_f, self._zero_torque, p_sup, trial.sphere, data.qfrc_passive)

    def build_perturbed_mesh(self, subdivisions: int = 3):
        """Build a trimesh icosphere deformed by r(theta_b, phi_b) for geometric cross-checks."""
        import trimesh

        mesh = trimesh.creation.icosphere(subdivisions=subdivisions, radius=1.0)
        verts = np.asarray(mesh.vertices, dtype=np.float64)
        radii = np.array([self.profile.radius_m + self.radial_offset_body(v) for v in verts])
        mesh.vertices = verts * radii[:, None]
        return mesh
