"""Coupled elastic inflatable-ball model in MuJoCo (P1a).

Combines:
1. Independent negative-solref contact calibration per support pair.
2. Nonlinear global floor compression F_n = max(0, k1*d + k3*d^3 + c*d_dot).
3. A 5-mode coupled membrane system M*qdd + C*qd + K*q = B*F integrated inside
   MuJoCo's generalized coordinates via an exact holonomic potential and
   equal-and-opposite action-reaction wrenches (strict momentum conservation
   and energy passivity).
"""

from dataclasses import asdict, dataclass
import math
import xml.etree.ElementTree as ET

import mujoco
import numpy as np

from openmbot.model.ball_caster_physics import (
    HOUSING_COLLISION_BOXES,
    BallCasterPhysicsParams,
    ball_caster_assembled,
    normalize_caster_profile,
)
from openmbot.model.mass_properties import ASSEMBLED
from sim.mujoco.ball_balance import Ball, CONTACT_GAP, SHIELD_DT, SUPPORTS, Trial, WRITE_DT
from sim.mujoco.ball_profiles import BallCalibrationProfile, ModalParameters, provisional_profiles
from sim.mujoco.robot_model import node, stock_model


MODE_NAMES = ("heave", "tilt_x", "tilt_y", "global_flat", "local_recovery")
REF_SPAN_M = 0.057  # half physical wheel track (114 mm / 2)


@dataclass(frozen=True)
class ElasticBallConfig:
    """Parameters governing nonlinear floor flattening and coupled 5-mode membrane."""

    k3_floor_n_m3: float = 4.5e5
    k_flat_coupling_n_m: float = 950.0
    c_flat_coupling_ns_m: float = 9.0
    k_patch_tire_n_m: float = 1100.0
    c_patch_tire_ns_m: float = 11.0
    k_patch_caster_n_m: float = 820.0
    c_patch_caster_ns_m: float = 8.5
    alpha_flat_to_top: float = 0.35
    alpha_recovery_to_top: float = 0.55
    modal: ModalParameters = provisional_profiles()["nominal"].modal
    valve_com_offset_b: tuple[float, float, float] = (0.0, 0.0, 0.0)
    provenance: str = "assumed"

    @classmethod
    def from_profile(cls, profile: BallCalibrationProfile, *, include_valve_offset: bool = False):
        k_ref = max(profile.k1_floor_n_m.value, 100.0)
        c_ref = max(profile.c_floor_ns_m.value, 1.0)
        valve = (0.0, 0.0, -profile.valve_mass_offset_m.value) if include_valve_offset else (0.0, 0.0, 0.0)
        return cls(
            k3_floor_n_m3=profile.k3_floor_n_m3.value,
            k_flat_coupling_n_m=0.75 * k_ref,
            c_flat_coupling_ns_m=0.65 * c_ref,
            k_patch_tire_n_m=0.88 * k_ref,
            c_patch_tire_ns_m=0.80 * c_ref,
            k_patch_caster_n_m=0.68 * k_ref,
            c_patch_caster_ns_m=0.62 * c_ref,
            modal=profile.modal,
            valve_com_offset_b=valve,
            provenance=profile.k1_floor_n_m.provenance,
        )


def ball_from_profile(profile: BallCalibrationProfile, *, tire_segments: int = 48) -> Ball:
    """Create a Ball dataclass calibrated with direct negative solref from a profile."""
    return Ball(
        diameter_mm=round(profile.diameter_mm),
        mass_kg=profile.mass_kg,
        inertia_factor=profile.inertia_factor,
        tire_friction=profile.tire_friction,
        caster_friction=profile.caster_friction,
        ground_friction=profile.ground_friction,
        contact_time_s=0.072,
        contact_damping_ratio=0.38,
        tire_segments=tire_segments,
        floor_solref=profile.floor_solref,
        tire_solref=profile.tire_solref,
        caster_solref=profile.caster_solref,
    )


def build_modal_matrices(modal: ModalParameters) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    """Build symmetric positive-definite K and positive-semidefinite C matrices."""
    m_vec = np.asarray(modal.masses, dtype=np.float64)
    K = np.diag(np.asarray(modal.stiffness_diag, dtype=np.float64))
    C = np.diag(np.asarray(modal.damping_diag, dtype=np.float64))

    # Symmetric off-diagonal couplings between heave (0), tilt_x (1), tilt_y (2), flat (3), rec (4).
    pairs = (
        (0, 1, modal.heave_pitch_coupling),
        (0, 2, modal.heave_roll_coupling),
        (1, 2, modal.roll_pitch_coupling),
        (0, 3, modal.heave_flat_coupling),
    )
    for i, j, val in pairs:
        K[i, j] = K[j, i] = float(val)

    # Ensure viscoelastic recovery mode damping matches recovery_tau_s * K_44 at minimum.
    C[4, 4] = max(C[4, 4], modal.recovery_tau_s * K[4, 4])

    eig_k = np.linalg.eigvalsh(K)
    eig_c = np.linalg.eigvalsh(C)
    if eig_k.min() <= 0.0:
        raise ValueError(f"Modal stiffness matrix K must be positive definite (min eig={eig_k.min():.3g})")
    if eig_c.min() < -1e-12:
        raise ValueError(f"Modal damping matrix C must be positive semidefinite (min eig={eig_c.min():.3g})")
    return m_vec, K, C


def elastic_sphere_model(
    ball: Ball,
    elastic: ElasticBallConfig,
    dt: float = 0.001,
    *,
    visuals: bool = False,
    caster_profile: str = "stock",
):
    """Build a MuJoCo model with the free sphere and 5 gravity-neutral modal DOFs."""
    profile = normalize_caster_profile(caster_profile)
    stock_xml, assets = stock_model(
        dt=dt, visuals=visuals, tire_segments=ball.tire_segments, caster_profile=profile,
    )
    root = ET.fromstring(stock_xml)
    world = root.find("worldbody")
    radius = ball.radius

    body = node(world, "body", name="sphere", pos=(0, 0, radius))
    node(body, "freejoint", name="sphere_free")
    inertia = ball.inertia_factor * ball.mass_kg * radius**2
    node(
        body,
        "inertial",
        pos=elastic.valve_com_offset_b,
        mass=ball.mass_kg,
        diaginertia=(inertia,) * 3,
    )
    node(
        body,
        "geom",
        type="sphere",
        name="ball",
        size=radius,
        contype=4,
        conaffinity=2,
        group=0,
        rgba=(0.73, 0.32, 0.13, 1.0),
    )

    # 5 horizontal slide DOFs orthogonal to gravity -> zero gravity bias, integrated implicitly by MuJoCo.
    _, K_mat, C_mat = build_modal_matrices(elastic.modal)
    for idx, (mode_name, modal_mass) in enumerate(zip(MODE_NAMES, elastic.modal.masses, strict=True)):
        m_body = node(world, "body", name=f"membrane_{mode_name}", pos=(0, 0, 0))
        node(
            m_body,
            "joint",
            name=f"mode_{mode_name}",
            type="slide",
            axis=(1, 0, 0),
            stiffness=float(K_mat[idx, idx]),
            damping=float(C_mat[idx, idx]),
        )
        node(m_body, "inertial", pos=(0, 0, 0), mass=modal_mass, diaginertia=(1e-6, 1e-6, 1e-6))

    pairs = node(root, "contact")
    default_solref = (ball.contact_time_s, ball.contact_damping_ratio)
    solrefs = (
        ball.tire_solref or default_solref,
        ball.tire_solref or default_solref,
        ball.caster_solref or default_solref,
        ball.floor_solref or default_solref,
    )
    for geom, friction, solref in zip(
        (*SUPPORTS, "floor"),
        (ball.tire_friction, ball.tire_friction, ball.caster_friction, ball.ground_friction),
        solrefs,
        strict=True,
    ):
        node(
            pairs,
            "pair",
            geom1="ball",
            geom2=geom,
            condim=6,
            friction=(friction, friction, 0.001, 0.00005, 0.00005),
            solref=solref,
        )
    if profile == "pom25_ball":
        for h_name, _, _ in HOUSING_COLLISION_BOXES:
            node(
                pairs,
                "pair",
                geom1="ball",
                geom2=h_name,
                condim=4,
                friction=(0.55, 0.55, 0.001, 0.00005, 0.00005),
                solref=ball.caster_solref or default_solref,
            )
    return mujoco.MjModel.from_xml_string(ET.tostring(root, encoding="unicode"), assets)


class ElasticTrial(Trial):
    """Trial subclass coupling MuJoCo contacts with nonlinear floor + 5-mode membrane dynamics."""

    def __init__(
        self,
        ball: Ball,
        elastic: ElasticBallConfig | None = None,
        dt: float = 0.001,
        *,
        visuals: bool = False,
        surface_hook=None,
        caster_profile: str = "stock",
        cup_preset: str = "dry_petg_pom",
    ):
        self.elastic = elastic or ElasticBallConfig()
        self.surface_hook = surface_hook
        self.caster_profile = normalize_caster_profile(caster_profile)
        self.cup_preset = cup_preset
        self.assembled_props = ball_caster_assembled() if self.caster_profile == "pom25_ball" else ASSEMBLED
        self._m_modal, self._K, self._C = build_modal_matrices(self.elastic.modal)
        self._K_off = self._K - np.diag(np.diag(self._K))
        self._C_off = self._C - np.diag(np.diag(self._C))
        self.ball = ball
        self.model = elastic_sphere_model(
            ball, self.elastic, dt, visuals=visuals, caster_profile=self.caster_profile,
        )
        self.data = mujoco.MjData(self.model)
        self.cup_physics = None
        if self.caster_profile == "pom25_ball":
            from sim.mujoco.ball_caster_sim import BallCasterCupPhysics
            self.cup_physics = BallCasterCupPhysics(self.model, BallCasterPhysicsParams.preset(cup_preset))
        self.chassis = self.model.body("chassis").id
        self.sphere = self.model.body("sphere").id
        self.floor = self.model.geom("floor").id
        self.ball_geom = self.model.geom("ball").id
        self.supports = tuple(self.model.geom(name).id for name in SUPPORTS)
        self.support_bodies = tuple(int(self.model.geom_bodyid[g]) for g in self.supports)
        self.chassis_geoms = tuple(
            g for g in range(self.model.ngeom)
            if self.model.geom_contype[g] == 2 and g not in self.supports
        )
        self.wheels = [self.model.joint(f"{side}_hinge") for side in ("left", "right")]
        self.wheel_angles = [int(joint.qposadr[0]) for joint in self.wheels]
        self.wheel_rates = [int(joint.dofadr[0]) for joint in self.wheels]
        self.base_qpos = int(self.model.joint("floating_base").qposadr[0])
        self.ball_qpos = int(self.model.joint("sphere_free").qposadr[0])
        self.ball_dof = int(self.model.joint("sphere_free").dofadr[0])
        self.mode_qpos = np.array(
            [int(self.model.joint(f"mode_{name}").qposadr[0]) for name in MODE_NAMES],
            dtype=int,
        )
        self.mode_dof = np.array(
            [int(self.model.joint(f"mode_{name}").dofadr[0]) for name in MODE_NAMES],
            dtype=int,
        )
        self._k_patch = np.array(
            (self.elastic.k_patch_tire_n_m, self.elastic.k_patch_tire_n_m, self.elastic.k_patch_caster_n_m),
            dtype=np.float64,
        )
        self._c_patch = np.array(
            (self.elastic.c_patch_tire_ns_m, self.elastic.c_patch_tire_ns_m, self.elastic.c_patch_caster_ns_m),
            dtype=np.float64,
        )
        self._jac_sup = np.zeros((3, self.model.nv), dtype=np.float64)
        self._jac_ball = np.zeros((3, self.model.nv), dtype=np.float64)
        self._zero_torque = np.zeros(3, dtype=np.float64)
        self._callback_active = False

        from sim.mujoco.drive import MotorPlant, ShieldDrive

        self.plant = MotorPlant(duty_limit=0.23)
        self.drive = ShieldDrive(self.plant)
        self.physics_per_tick = round(SHIELD_DT / dt)
        self.sphere_in_axle, self.stationary = self._find_start()
        # Calibrate exact touching center-to-support-geom distances at stationary pose.
        self.data.qpos[:] = self.stationary
        mujoco.mj_kinematics(self.model, self.data)
        ball_pos = self.data.xpos[self.sphere]
        self._support_touch_dist = np.array(
            [float(np.linalg.norm(self.data.geom_xpos[g] - ball_pos)) for g in self.supports],
            dtype=np.float64,
        )
        self.reset()

    def _passive_callback(self, model, data):
        if model is not self.model:
            return
        q = data.qpos[self.mode_qpos]
        qd = data.qvel[self.mode_dof]

        # 1. Off-diagonal symmetric modal couplings (diagonal K and C are handled implicitly by MuJoCo joints).
        qfrc_modes = -(self._K_off @ q) - (self._C_off @ qd)

        # 2. Global floor nonlinear cubic stiffening + flattening mode coupling.
        ball_pos = data.xpos[self.sphere]
        ball_vz = float(data.qvel[self.ball_dof + 2])
        delta_floor = max(0.0, self.ball.radius - float(ball_pos[2]))
        if delta_floor > 0.0:
            f_cubic = self.elastic.k3_floor_n_m3 * (delta_floor**3)
            data.qfrc_passive[self.ball_dof + 2] += f_cubic
            e_flat = delta_floor - float(q[3])
            if e_flat > 0.0:
                edot_flat = -ball_vz - float(qd[3])
                f_flat = max(
                    0.0,
                    self.elastic.k_flat_coupling_n_m * e_flat
                    + self.elastic.c_flat_coupling_ns_m * edot_flat,
                )
                data.qfrc_passive[self.ball_dof + 2] += f_flat
                qfrc_modes[3] += f_flat

        # 3. Coupled wheel/caster local membrane indentation (exact holonomic gradient -> passive & momentum-conserving).
        ball_vel = data.qvel[self.ball_dof:self.ball_dof + 3]
        for idx, (geom_id, body_id) in enumerate(zip(self.supports, self.support_bodies, strict=True)):
            p_sup = data.geom_xpos[geom_id]
            d_vec = p_sup - ball_pos
            dist = float(np.linalg.norm(d_vec))
            if dist <= 1e-9:
                continue
            n_hat = d_vec / dist

            # Optional body-fixed surface height offset from Slice 4 (ball_surface.py).
            surface_dr = 0.0
            if self.surface_hook is not None:
                surface_dr = float(self.surface_hook.radial_offset_world(data, self.sphere, p_sup))

            delta_i = self._support_touch_dist[idx] + surface_dr - dist
            if delta_i <= -0.015:
                continue
            b_i = np.array(
                (
                    1.0,
                    d_vec[0] / REF_SPAN_M,
                    d_vec[1] / REF_SPAN_M,
                    self.elastic.alpha_flat_to_top,
                    self.elastic.alpha_recovery_to_top,
                ),
                dtype=np.float64,
            )
            e_i = delta_i - float(b_i @ q)
            if e_i <= 0.0:
                continue

            # Exact point velocity of support geom and ball center.
            mujoco.mj_jac(model, data, self._jac_sup, None, p_sup, body_id)
            v_sup = self._jac_sup @ data.qvel
            v_rel = v_sup - ball_vel

            # Exact gradient g_i = -grad_{p_sup}(e_i) so d(e_i)/dt = -g_i . v_rel - b_i . qd.
            g_i = n_hat.copy()
            g_i[0] += float(q[1]) / REF_SPAN_M
            g_i[1] += float(q[2]) / REF_SPAN_M
            edot_i = -float(g_i @ v_rel) - float(b_i @ qd)

            f_mag = max(0.0, self._k_patch[idx] * e_i + self._c_patch[idx] * edot_i)
            if f_mag > 0.0:
                force_vec = f_mag * g_i
                mujoco.mj_applyFT(model, data, force_vec, self._zero_torque, p_sup, body_id, data.qfrc_passive)
                mujoco.mj_applyFT(model, data, -force_vec, self._zero_torque, p_sup, self.sphere, data.qfrc_passive)
                qfrc_modes += f_mag * b_i

        # 4. Optional body-fixed rib/anisotropy tangential/normal hook (Slice 4).
        if self.surface_hook is not None:
            self.surface_hook.apply_passive(model, data, self)
        if self.cup_physics is not None:
            self.cup_physics.add_passive_qfrc(data)

        data.qfrc_passive[self.mode_dof] += qfrc_modes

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

    def reset(self, *, roll_deg: float = 0.0, pitch_deg: float = 0.0, modal_q=None, modal_qd=None):
        super().reset(roll_deg=roll_deg, pitch_deg=pitch_deg)
        if modal_q is not None:
            self.data.qpos[self.mode_qpos] = np.asarray(modal_q, dtype=np.float64)
        else:
            self.data.qpos[self.mode_qpos] = 0.0
        if modal_qd is not None:
            self.data.qvel[self.mode_dof] = np.asarray(modal_qd, dtype=np.float64)
        else:
            self.data.qvel[self.mode_dof] = 0.0
        mujoco.mj_forward(self.model, self.data)

    def modal_state(self) -> dict:
        q = self.data.qpos[self.mode_qpos].copy()
        qd = self.data.qvel[self.mode_dof].copy()
        # Project world tilt modes (tilt_x, tilt_y) into chassis pitch/roll frame for telemetry.
        rot = self.data.xmat[self.chassis].reshape(3, 3)
        yaw = math.atan2(rot[1, 0], rot[0, 0])
        c, s = math.cos(yaw), math.sin(yaw)
        pitch_mode = c * q[1] + s * q[2]
        roll_mode = -s * q[1] + c * q[2]
        return {
            "q": q.tolist(),
            "qd": qd.tolist(),
            "heave_m": float(q[0]),
            "roll_mode_m": float(roll_mode),
            "pitch_mode_m": float(pitch_mode),
            "global_flat_m": float(q[3]),
            "local_recovery_m": float(q[4]),
        }

    def elastic_energy_j(self) -> dict:
        """Compute exact kinetic + gravitational + custom elastic potential energy."""
        # Enable MuJoCo energy computation temporarily or compute manually.
        prev_flags = int(self.model.opt.enableflags)
        self.model.opt.enableflags = prev_flags | int(mujoco.mjtEnableBit.mjENBL_ENERGY)
        mujoco.mj_energyPos(self.model, self.data)
        mujoco.mj_energyVel(self.model, self.data)
        self.model.opt.enableflags = prev_flags

        pe_mj = float(self.data.energy[0])
        ke_mj = float(self.data.energy[1])

        q = self.data.qpos[self.mode_qpos]
        # Diagonal modal spring energy 0.5 * sum(K_ii * q_i^2) is already included in MuJoCo's pe_mj.
        pe_modal = 0.5 * float(q @ self._K_off @ q)

        ball_pos = self.data.xpos[self.sphere]
        delta_floor = max(0.0, self.ball.radius - float(ball_pos[2]))
        pe_floor = 0.25 * self.elastic.k3_floor_n_m3 * (delta_floor**4)
        e_flat = max(0.0, delta_floor - float(q[3]))
        pe_floor += 0.5 * self.elastic.k_flat_coupling_n_m * (e_flat**2)

        pe_patch = 0.0
        for idx, geom_id in enumerate(self.supports):
            p_sup = self.data.geom_xpos[geom_id]
            d_vec = p_sup - ball_pos
            dist = float(np.linalg.norm(d_vec))
            surface_dr = (
                0.0 if self.surface_hook is None
                else float(self.surface_hook.radial_offset_world(self.data, self.sphere, p_sup))
            )
            delta_i = self._support_touch_dist[idx] + surface_dr - dist
            b_i = np.array(
                (1.0, d_vec[0] / REF_SPAN_M, d_vec[1] / REF_SPAN_M,
                 self.elastic.alpha_flat_to_top, self.elastic.alpha_recovery_to_top),
                dtype=np.float64,
            )
            e_i = max(0.0, delta_i - float(b_i @ q))
            pe_patch += 0.5 * self._k_patch[idx] * (e_i**2)

        total = pe_mj + ke_mj + pe_modal + pe_floor + pe_patch
        return {
            "kinetic_j": ke_mj,
            "mujoco_potential_j": pe_mj,
            "modal_potential_j": pe_modal,
            "floor_nonlinear_potential_j": pe_floor,
            "patch_potential_j": pe_patch,
            "total_mechanical_j": total,
        }

    def trace(self, request):
        row = super().trace(request)
        row["modal"] = self.modal_state()
        row["energy"] = self.elastic_energy_j()
        return row
