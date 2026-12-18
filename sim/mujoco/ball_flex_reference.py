"""Pressurized triangulated spherical shell reference in MuJoCo Flex (P2b Tier 2A).

Models the inflatable gym ball as a deformable 2D shell mesh (`flexcomp dim=2`)
with PVC membrane elasticity plus conservative polytropic internal air pressure:

    P_abs * V^gamma = P_abs_0 * V_0^gamma

Used to identify dominant deformation modes, verify wheel-to-wheel membrane
coupling, calibrate the fast P1a reduced modal model, and cross-check
controllers on selected cases without adding external solver dependencies.
"""

from dataclasses import asdict, dataclass, replace
import math
import xml.etree.ElementTree as ET

import mujoco
import numpy as np
import trimesh

from openmbot.model.mass_properties import ASSEMBLED
from sim.mujoco.ball_profiles import BallCalibrationProfile, ProvenanceField, provisional_profiles
from sim.mujoco.robot_model import stock_model


P_ATM_PA = 101_325.0


@dataclass(frozen=True)
class FlexBallConfig:
    radius_m: float = 0.300
    mass_kg: float = 1.45
    subdivisions: int = 2
    young_pa: float = 1.8e7
    poisson: float = 0.42
    thickness_m: float = 0.0025
    shell_damping: float = 0.08
    vertex_viscous_damping: float = 0.35
    pressure_gauge_pa: float = 3200.0
    gamma_polytropic: float = 1.22
    p_atm_pa: float = P_ATM_PA
    vertex_radius_m: float = 0.004
    dt: float = 0.0005
    include_robot: bool = False

    def __post_init__(self):
        if not (1.0 <= self.gamma_polytropic <= 1.5):
            raise ValueError("Polytropic exponent gamma must lie in [1.0, 1.5]")
        if self.pressure_gauge_pa < 0.0 or self.radius_m <= 0.0 or self.mass_kg <= 0.0:
            raise ValueError("Radius, mass, and gauge pressure must be nonnegative/positive")


def enclosed_volume_and_area_vectors(vertices: np.ndarray, faces: np.ndarray) -> tuple[float, np.ndarray]:
    """Compute exact enclosed volume V and outward triangle area vectors A_f."""
    v0 = vertices[faces[:, 0]]
    v1 = vertices[faces[:, 1]]
    v2 = vertices[faces[:, 2]]
    cross = np.cross(v1 - v0, v2 - v0)
    area_vecs = 0.5 * cross
    volume = float(np.sum(np.einsum("ij,ij->i", v0, np.cross(v1, v2))) / 6.0)
    return volume, area_vecs


def polytropic_pressure_forces(
    vertices: np.ndarray,
    faces: np.ndarray,
    *,
    v0_m3: float,
    p_abs_0_pa: float,
    gamma: float,
    p_atm_pa: float = P_ATM_PA,
) -> tuple[np.ndarray, float, float]:
    """Compute exact conservative vertex pressure forces f_v = (P_gauge / 3) * sum_{f ni v} A_f."""
    vol, area_vecs = enclosed_volume_and_area_vectors(vertices, faces)
    safe_vol = max(vol, 0.25 * v0_m3)
    p_abs = p_abs_0_pa * ((v0_m3 / safe_vol) ** gamma)
    p_gauge = p_abs - p_atm_pa
    face_forces = (p_gauge / 3.0) * area_vecs
    vert_forces = np.zeros_like(vertices)
    np.add.at(vert_forces, faces[:, 0], face_forces)
    np.add.at(vert_forces, faces[:, 1], face_forces)
    np.add.at(vert_forces, faces[:, 2], face_forces)
    return vert_forces, vol, float(p_gauge)


class PressurizedFlexBall:
    """Context-managed MuJoCo Flex pressurized spherical shell reference."""

    def __init__(self, config: FlexBallConfig):
        self.config = config
        mesh = trimesh.creation.icosphere(subdivisions=config.subdivisions, radius=config.radius_m)
        verts = np.asarray(mesh.vertices, dtype=np.float64)
        faces = np.asarray(mesh.faces, dtype=np.int32)
        vol, _ = enclosed_volume_and_area_vectors(verts, faces)
        if vol < 0.0:
            faces = faces[:, [0, 2, 1]]
            vol = -vol
        self.rest_vertices = verts
        self.faces = faces
        # Account for equilibrium hoop pre-stretch so V_ref matches inflated equilibrium at P_gauge_0.
        hoop_strain = (
            config.pressure_gauge_pa * config.radius_m * (1.0 - config.poisson)
            / max(2.0 * config.young_pa * config.thickness_m, 1.0)
        )
        self.v0_m3 = float(vol * ((1.0 + hoop_strain) ** 3))
        self.p_abs_0_pa = float(config.p_atm_pa + config.pressure_gauge_pa)
        self.model = self._build_model()
        self.data = mujoco.MjData(self.model)
        self.vert_dof = np.asarray(self.model.body_dofadr[self.model.flex_vertbodyid], dtype=int)
        self._callback_active = False
        self.last_volume_m3 = self.v0_m3
        self.last_gauge_pressure_pa = float(config.pressure_gauge_pa)
        mujoco.mj_forward(self.model, self.data)

    def _build_model(self):
        cfg = self.config
        pts = " ".join(f"{x:.6f} {y:.6f} {z:.6f}" for x, y, z in self.rest_vertices)
        els = " ".join(f"{int(a)} {int(b)} {int(c)}" for a, b, c in self.faces)
        shell_z = cfg.radius_m + cfg.vertex_radius_m + 0.002

        if cfg.include_robot:
            stock_xml, assets = stock_model(dt=cfg.dt, visuals=False, tire_segments=48)
            root = ET.fromstring(stock_xml)
            opt = root.find("option")
            if opt is not None:
                opt.set("integrator", "discrete")
                opt.set("timestep", f"{cfg.dt:g}")
            world = root.find("worldbody")
        else:
            assets = None
            root = ET.fromstring(
                f'<mujoco><option timestep="{cfg.dt:g}" integrator="discrete" gravity="0 0 -9.81"/>'
                f'<worldbody><geom name="floor" type="plane" size="5 5 .1" friction="0.7 0.005 0.0001"/></worldbody>'
                f"</mujoco>"
            )
            world = root.find("worldbody")

        flex = ET.SubElement(
            world,
            "flexcomp",
            name="ball_shell",
            type="direct",
            dim="2",
            pos=f"0 0 {shell_z:.6f}",
            mass=f"{cfg.mass_kg:.6f}",
            point=pts,
            element=els,
            radius=f"{cfg.vertex_radius_m:.6f}",
        )
        ET.SubElement(
            flex,
            "elasticity",
            young=f"{cfg.young_pa:g}",
            poisson=f"{cfg.poisson:g}",
            thickness=f"{cfg.thickness_m:g}",
            damping=f"{cfg.shell_damping:g}",
            elastic2d="both",
        )
        ET.SubElement(flex, "contact", condim="3", selfcollide="none", internal="false")
        return mujoco.MjModel.from_xml_string(ET.tostring(root, encoding="unicode"), assets)

    def _passive_callback(self, model, data):
        if model is not self.model:
            return
        verts = data.flexvert_xpos
        forces, vol, p_gauge = polytropic_pressure_forces(
            verts,
            self.faces,
            v0_m3=self.v0_m3,
            p_abs_0_pa=self.p_abs_0_pa,
            gamma=self.config.gamma_polytropic,
            p_atm_pa=self.config.p_atm_pa,
        )
        self.last_volume_m3 = vol
        self.last_gauge_pressure_pa = p_gauge
        visc = self.config.vertex_viscous_damping
        for idx, dof in enumerate(self.vert_dof):
            data.qfrc_passive[dof:dof + 3] += forces[idx] - visc * data.qvel[dof:dof + 3]

    def attach(self):
        mujoco.set_mjcb_passive(self._passive_callback)
        self._callback_active = True
        return self

    def detach(self):
        if self._callback_active:
            mujoco.set_mjcb_passive(None)
            self._callback_active = False

    def __enter__(self):
        return self.attach()

    def __exit__(self, exc_type, exc, tb):
        self.detach()
        return False

    def reset(self):
        mujoco.mj_resetData(self.model, self.data)
        if self.config.include_robot:
            base_qpos = int(self.model.joint("floating_base").qposadr[0])
            self.data.qpos[base_qpos:base_qpos + 3] = (0.0, 0.0, 2.0 * self.config.radius_m + 0.045)
        mujoco.mj_forward(self.model, self.data)

    def step(self, steps: int = 1):
        mujoco.mj_step(self.model, self.data, steps)

    def shell_metrics(self) -> dict:
        verts = self.data.flexvert_xpos
        z_min = float(verts[:, 2].min())
        z_max = float(verts[:, 2].max())
        eq_span_x = float(verts[:, 0].max() - verts[:, 0].min())
        eq_span_y = float(verts[:, 1].max() - verts[:, 1].min())
        return {
            "z_min_m": z_min,
            "z_max_m": z_max,
            "vertical_height_m": z_max - z_min,
            "equatorial_span_m": 0.5 * (eq_span_x + eq_span_y),
            "volume_m3": self.last_volume_m3,
            "volume_ratio": self.last_volume_m3 / self.v0_m3,
            "gauge_pressure_pa": self.last_gauge_pressure_pa,
        }

    def measure_top_indentation(
        self,
        load_n: float = ASSEMBLED.mass_kg * 9.81,
        *,
        settle_s: float = 0.25,
        load_s: float = 0.25,
        patch_radius_m: float = 0.08,
    ) -> dict:
        """Settle shell under gravity, then smoothly apply distributed top load and measure indentation."""
        self.reset()
        dt = self.config.dt
        self.step(max(1, round(settle_s / dt)))
        before = self.shell_metrics()
        verts = self.data.flexvert_xpos
        z_top = float(verts[:, 2].max())
        top_mask = (verts[:, 2] >= z_top - 0.05) & (np.hypot(verts[:, 0], verts[:, 1]) <= patch_radius_m)
        top_indices = np.flatnonzero(top_mask)
        if len(top_indices) == 0:
            top_indices = np.array([int(np.argmax(verts[:, 2]))])
        top_bodies = self.model.flex_vertbodyid[top_indices]
        n_load = max(1, round(load_s / dt))
        ramp_steps = max(1, n_load // 3)

        for step in range(n_load):
            frac = min(1.0, (step + 1) / ramp_steps)
            self.data.xfrc_applied[top_bodies, 2] = -(frac * load_n / len(top_bodies))
            mujoco.mj_step(self.model, self.data)
        self.data.xfrc_applied[top_bodies, 2] = 0.0
        after = self.shell_metrics()
        indent_m = max(0.0, before["z_max_m"] - after["z_max_m"])
        return {
            "load_n": float(load_n),
            "unloaded_height_m": before["vertical_height_m"],
            "loaded_height_m": after["vertical_height_m"],
            "top_indentation_m": float(indent_m),
            "effective_stiffness_n_m": float(load_n / max(indent_m, 1e-6)),
            "equatorial_bulge_m": float(after["equatorial_span_m"] - before["equatorial_span_m"]),
            "pressure_rise_pa": float(after["gauge_pressure_pa"] - before["gauge_pressure_pa"]),
        }

    def measure_unilateral_coupling(
        self,
        load_n: float = 3.0,
        *,
        settle_s: float = 0.12,
        load_s: float = 0.12,
    ) -> dict:
        """Press left-wheel crown region and measure coupled deflection on opposite side."""
        self.reset()
        dt = self.config.dt
        self.step(max(1, round(settle_s / dt)))
        verts0 = self.data.flexvert_xpos.copy()
        z_top = float(verts0[:, 2].max())
        crown = verts0[:, 2] >= z_top - 0.07
        left_idx = np.flatnonzero(crown & (verts0[:, 1] > 0.02))
        right_idx = np.flatnonzero(crown & (verts0[:, 1] < -0.02))
        if len(left_idx) == 0 or len(right_idx) == 0:
            raise RuntimeError("Insufficient crown vertices for unilateral coupling test")

        left_bodies = self.model.flex_vertbodyid[left_idx]
        per_vert_f = load_n / len(left_bodies)
        for _ in range(max(1, round(load_s / dt))):
            self.data.xfrc_applied[left_bodies, 2] = -per_vert_f
            mujoco.mj_step(self.model, self.data)
        self.data.xfrc_applied[left_bodies, 2] = 0.0

        verts1 = self.data.flexvert_xpos
        left_drop = float(np.mean(verts0[left_idx, 2] - verts1[left_idx, 2]))
        right_drop = float(np.mean(verts0[right_idx, 2] - verts1[right_idx, 2]))
        return {
            "left_drop_m": left_drop,
            "right_drop_m": right_drop,
            "cross_coupling_ratio": float(right_drop / max(abs(left_drop), 1e-9)),
        }


def calibrate_profile_from_flex(
    config: FlexBallConfig,
    base_profile: BallCalibrationProfile | None = None,
) -> tuple[BallCalibrationProfile, dict]:
    """Fit P1a reduced k1/k3 floor stiffness from two Flex load levels."""
    base = base_profile or provisional_profiles()["nominal"]
    f_low = 0.6 * ASSEMBLED.mass_kg * 9.81
    f_high = 1.4 * ASSEMBLED.mass_kg * 9.81
    with PressurizedFlexBall(config) as flex:
        r_low = flex.measure_top_indentation(f_low, settle_s=0.20, load_s=0.20)
        r_high = flex.measure_top_indentation(f_high, settle_s=0.20, load_s=0.20)
        coupling = flex.measure_unilateral_coupling(3.0, settle_s=0.15, load_s=0.15)

    d1, d2 = max(r_low["top_indentation_m"], 1e-5), max(r_high["top_indentation_m"], 2e-5)
    design = np.array([[d1, d1**3], [d2, d2**3]], dtype=np.float64)
    loads = np.array([f_low, f_high], dtype=np.float64)
    if abs(np.linalg.det(design)) > 1e-18:
        coeff = np.linalg.solve(design, loads)
        k1 = max(100.0, float(coeff[0]))
        k3 = max(0.0, float(coeff[1]))
    else:
        k1 = max(100.0, float(f_high / d2))
        k3 = 0.0

    updated = replace(
        base,
        pressure_gauge_pa=ProvenanceField(config.pressure_gauge_pa, "fitted", "MuJoCo Flex reference"),
        gamma_polytropic=ProvenanceField(config.gamma_polytropic, "fitted", "MuJoCo Flex reference"),
        k1_floor_n_m=ProvenanceField(k1, "fitted", "fitted from MuJoCo Flex two-load indentation"),
        k3_floor_n_m3=ProvenanceField(k3, "fitted", "fitted from MuJoCo Flex two-load indentation"),
        floor_solref=(-k1, base.floor_solref[1]),
        tire_solref=(-0.92 * k1, base.tire_solref[1]),
        caster_solref=(-0.75 * k1, base.caster_solref[1]),
    )
    return updated, {"low_load": r_low, "high_load": r_high, "unilateral_coupling": coupling}
