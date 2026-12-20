"""Release the stock robot onto a pressurized shell under matched damping arms."""

import argparse
from concurrent.futures import ProcessPoolExecutor
from itertools import product
import json
from pathlib import Path

import mujoco
import numpy as np
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation

from drop_pressurized_ball_shell import (
    AMBIENT_PA,
    CONTACT_RADIUS_M,
    GAMMA,
    apply_pressure,
    shell,
    volumes_and_areas,
)
from sim.mujoco.ball_balance import Ball, Trial
from sim.mujoco.drive import MotorPlant, ShieldDrive

RADIUS_M = 0.30
PRESSURE_PA = 4000.0
RELEASE_S = 0.32
HOLD_S = 1.1
DAMPING_S = 360.0
PULSE = (0.18, 0.28, 0.10)
SUPPORTS = ("left_tread", "right_tread", "caster_contact")
STATE = mujoco.mjtState.mjSTATE_INTEGRATION


def smoothstep(fraction):
    u = float(np.clip(fraction, 0.0, 1.0))
    return u**3 * (10.0 - 15.0 * u + 6.0 * u * u)


def deformation_damper(points, velocities, mass, rate):
    """Damp deformation in the instantaneous mass-weighted rigid frame."""
    center = np.average(points, weights=mass, axis=0)
    offset = points - center
    translation = np.average(velocities, weights=mass, axis=0)
    relative = velocities - translation
    gram = np.einsum("ni,n,nj->ij", offset, mass, offset)
    inertia = np.trace(gram) * np.eye(3) - gram
    angular = np.linalg.solve(
        inertia, np.sum(mass[:, None] * np.cross(offset, relative), axis=0)
    )
    return -rate * mass[:, None] * (relative - np.cross(angular, offset))


def gas_energy(volume, reference, gauge_pressure_pa=PRESSURE_PA):
    """Potential of the closed polytropic gas including ambient-pressure work."""
    p0 = AMBIENT_PA + gauge_pressure_pa
    d = (reference / volume) ** (GAMMA - 1.0) - 1.0
    return p0 * reference * d / (GAMMA - 1.0) + AMBIENT_PA * (volume - reference)


class ReleaseRig:
    def __init__(self, dt, subdivision, *, pressure_pa=PRESSURE_PA, visuals=False):
        self.model, self.data, self.nodes, self.node_qpos, self.faces, self.volume0 = (
            shell(
                dt,
                subdivision,
                pressure_pa,
                True,
                robot=True,
                visuals=visuals,
                radius=RADIUS_M,
                reference_gauge_pa=PRESSURE_PA,
            )
        )
        m = self.model
        self.dt = dt
        self.pressure_pa = pressure_pa
        self.node_dof = m.jnt_dofadr[m.body_jntadr[self.nodes], None] + np.arange(3)
        self.node_mass = m.body_mass[self.nodes]
        self.chassis = m.body("chassis").id
        self.base = int(m.joint("floating_base").qposadr[0])
        self.base_dof = int(m.joint("floating_base").dofadr[0])
        self.wheels = np.array(
            [int(m.joint(f"{side}_hinge").dofadr[0]) for side in ("left", "right")]
        )
        self.wheel_angles = np.array(
            [int(m.joint(f"{side}_hinge").qposadr[0]) for side in ("left", "right")]
        )
        self.robot_mass = float(m.body_subtreemass[self.chassis])
        self.support_geom = tuple(m.geom(name).id for name in SUPPORTS)
        self.robot_geoms = tuple(
            g for g in range(m.ngeom) if m.geom_bodyid[g] and m.geom_contype[g]
        )
        self.fixture = np.zeros(m.nv)
        self.guided_load_work_j = 0.0
        self.jacp = np.zeros((3, m.nv))
        self.jacr = np.zeros((3, m.nv))
        self.contact_force = np.zeros(6)
        self.drive = ShieldDrive(MotorPlant(duty_limit=0.23))

    def pose(self, position, attitude):
        self.data.qpos[self.base : self.base + 3] = position
        self.data.qpos[self.base + 3 : self.base + 7] = attitude.as_quat(
            scalar_first=True
        )
        self.data.qvel[: self.node_dof[0, 0]] = 0.0
        mujoco.mj_forward(self.model, self.data)

    def support(self, position, attitude, scale, vertical_scale=1.0):
        """Apply and return the wrench of a removable, instrumented support."""
        self.fixture.fill(0.0)
        if scale:
            d = self.data
            current = Rotation.from_quat(
                d.qpos[self.base + 3 : self.base + 7], scalar_first=True
            )
            velocity = d.qvel[self.base_dof : self.base_dof + 3]
            spin = current.apply(d.qvel[self.base_dof + 3 : self.base_dof + 6])
            point = d.xpos[self.chassis]
            force = scale * (
                1600.0 * (position - point)
                - 48.0 * velocity
                - self.robot_mass * self.model.opt.gravity
            )
            force[2] *= vertical_scale
            torque = scale * (
                10.0 * (attitude * current.inv()).as_rotvec() - 0.28 * spin
            )
            mujoco.mj_applyFT(
                self.model, d, force, torque, point, self.chassis, self.fixture
            )
        self.data.qfrc_applied[:] = self.fixture

    def contact_wrench(self):
        """Sum shell contact work at the rigid robot's individual contact points."""
        d, m = self.data, self.model
        load = np.zeros(3)
        wrench = np.zeros(m.nv)
        chassis_contact = False
        for index, contact in enumerate(d.contact):
            if contact.efc_address < 0:
                continue
            geoms = tuple(map(int, contact.geom))
            if not any(f == 0 for f in contact.flex):
                continue
            side = next((i for i, g in enumerate(geoms) if g in self.robot_geoms), None)
            if side is None:
                continue
            geom = geoms[side]
            mujoco.mj_contactForce(m, d, index, self.contact_force)
            normal = float(self.contact_force[0])
            if geom in self.support_geom:
                load[self.support_geom.index(geom)] += normal
            else:
                chassis_contact |= normal > 0.01
            frame = np.asarray(contact.frame).reshape(3, 3)
            force = (2 * side - 1) * (frame.T @ self.contact_force[:3])
            torque = (2 * side - 1) * (frame.T @ self.contact_force[3:])
            mujoco.mj_jac(m, d, self.jacp, self.jacr, contact.pos, m.geom_bodyid[geom])
            wrench += force @ self.jacp + torque @ self.jacr
        return load, wrench, chassis_contact

    def step(
        self,
        position,
        attitude,
        support_fraction,
        damping=0.0,
        *,
        audit=False,
        shell_push=None,
        vertical_scale=1.0,
    ):
        d, m = self.data, self.model
        self.support(position, attitude, support_fraction, vertical_scale)
        volume, gauge = apply_pressure(
            d, self.nodes, self.faces, self.volume0, self.pressure_pa
        )
        pressure_force = d.xfrc_applied[self.nodes, :3].copy() if audit else None
        damping_force = (
            deformation_damper(
                d.flexvert_xpos, d.qvel[self.node_dof], self.node_mass, damping
            )
            if damping
            else np.zeros((len(self.nodes), 3))
        )
        d.xfrc_applied[self.nodes, :3] += damping_force
        if shell_push is not None:
            # Weight by shell mass to apply translation without a direct applied moment.
            d.xfrc_applied[self.nodes, :3] += (
                self.node_mass[:, None] / self.node_mass.sum() * shell_push
            )
        if audit:
            old_qpos = d.qpos.copy()
            old_points = d.flexvert_xpos.copy()
        mujoco.mj_step(m, d)
        if audit:
            # The discrete solver sets constraint force during its position step.
            load, contact, collision = self.contact_wrench()
            actuator = d.qfrc_actuator.copy()
        mujoco.mj_fwdPosition(m, d)
        if not audit:
            return None
        advance = np.zeros(m.nv)
        mujoco.mj_differentiatePos(m, advance, 1.0, old_qpos, d.qpos)
        displacement = d.flexvert_xpos - old_points
        return dict(
            load=load,
            collision=collision,
            volume=volume,
            gauge=gauge,
            support_work=float(self.fixture @ advance),
            motor_work=float(actuator @ advance),
            pressure_work=float(np.sum(pressure_force * displacement)),
            damping_work=float(np.sum(damping_force * displacement)),
            shell_on_robot_work=float(contact @ advance),
        )

    def fit_placement(self, reference, orientation):
        """Locate the original two tyres and caster against the settled surface."""
        m, d = self.model, self.data
        geom = list(self.support_geom)
        old_margin = m.geom_margin[geom].copy()
        old_flex_margin = float(m.flex_margin[0])
        base_state = d.qpos.copy()
        margin = 0.04

        def pose(offset):
            position = reference + offset[:3] * 0.01
            rotation = (
                Rotation.from_rotvec((offset[3] * 0.05, offset[4] * 0.10, 0.0))
                * orientation
            )
            return position, rotation

        def residual(offset):
            position, rotation = pose(offset)
            d.qpos[self.base : self.base + 3] = position
            d.qpos[self.base + 3 : self.base + 7] = rotation.as_quat(scalar_first=True)
            mujoco.mj_fwdPosition(m, d)
            gaps = [
                min(
                    (c.dist for c in d.contact if g in c.geom and 0 in c.flex),
                    default=margin,
                )
                for g in geom
            ]
            return np.r_[np.asarray(gaps) + 0.002, offset * 0.0003]

        try:
            m.geom_margin[geom] = margin
            m.flex_margin[0] = margin
            lower = (-3.0, -1.6, -4.0, -1.4, -3.0)
            upper = (3.0, 1.6, 2.0, 1.4, 2.0)
            fit = least_squares(
                residual,
                np.zeros(5),
                bounds=(lower, upper),
                jac="3-point",
                max_nfev=100,
            )
            if np.linalg.norm(residual(fit.x)[:3], ord=np.inf) > 0.001:
                raise RuntimeError(
                    "Could not fit the three stock contacts to the settled shell."
                )
            return pose(fit.x)
        finally:
            m.geom_margin[geom] = old_margin
            m.flex_margin[0] = old_flex_margin
            d.qpos[:] = base_state
            mujoco.mj_fwdPosition(m, d)

    def prepare(self):
        """Settle the unloaded shell, lower the stock robot, and hold it for release."""
        nominal = Trial(Ball(diameter_mm=round(RADIUS_M * 2000))).stationary[:7]
        attitude = Rotation.from_quat(nominal[3:7], scalar_first=True)
        high = nominal[:3].copy()
        high[2] += 0.15
        self.pose(high, attitude)
        for _ in range(round(1.0 / self.dt)):
            self.step(high, attitude, 1.0)
        self.data.qpos[self.node_qpos[:, 2]] += (
            CONTACT_RADIUS_M + 0.002 - self.data.flexvert_xpos[:, 2].min()
        )
        self.data.qvel.fill(0.0)
        self.model.opt.gravity[2] = -9.81
        mujoco.mj_forward(self.model, self.data)
        for _ in range(round(0.8 / self.dt)):
            self.step(high, attitude, 1.0)

        low = nominal[:3].copy()
        low[2] += float(self.data.flexvert_xpos[:, 2].max()) - 2 * RADIUS_M
        low, landing = self.fit_placement(low, attitude)
        align = (landing * attitude.inv()).as_rotvec()
        for k in range(round(1.7 / self.dt)):
            u = smoothstep(k * self.dt / 0.80)
            self.step(
                high + u * (low - high), Rotation.from_rotvec(u * align) * attitude, 1.0
            )
        settled = self.step(low, landing, 1.0, audit=True)
        support, collision = settled["load"], settled["collision"]
        state = np.empty(mujoco.mj_stateSize(self.model, STATE))
        mujoco.mj_getState(self.model, self.data, state, STATE)
        return state, low, landing, support, collision

    def release(self, prepared, damping, motor_pulse, trace, *, pulse=PULSE):
        state, target, attitude, loaded, collision = prepared
        m, d = self.model, self.data
        mujoco.mj_setState(m, d, state, STATE)
        mujoco.mj_forward(m, d)
        self.drive.reset(d.qpos[self.wheel_angles])
        start = d.xpos[self.chassis].copy()
        v0 = volumes_and_areas(d.flexvert_xpos, self.faces)[0]
        work_keys = (
            "support_work",
            "motor_work",
            "pressure_work",
            "damping_work",
            "shell_on_robot_work",
        )
        work = {key: 0.0 for key in work_keys}
        support_abs_work = shell_positive_work = shell_after_release_positive = 0.0
        post_release_force = 0.0
        driven_contact_s = 0.0
        any_chassis_contact = bool(collision)
        stride = max(1, round(0.01 / self.dt))
        for tick in range(round(HOLD_S / self.dt)):
            t = tick * self.dt
            fraction = 1.0 - smoothstep(t / RELEASE_S)
            motor_tick = max(1, round(0.001 / self.dt))
            if tick % motor_tick == 0:
                if round(t * 1000) % 20 == 0:
                    lo, hi, duty = pulse
                    signal = duty if motor_pulse and lo <= t - RELEASE_S < hi else 0.0
                    self.drive.command(np.full(2, signal), d.qpos[self.wheel_angles])
                d.ctrl[:] = self.drive.advance(d.qvel[self.wheels])
            sample = self.step(
                target,
                attitude,
                fraction,
                damping if fraction == 0.0 else 0.0,
                audit=True,
            )
            for key in work:
                work[key] += sample[key]
            support_abs_work += abs(sample["support_work"])
            shell_positive_work += max(sample["shell_on_robot_work"], 0.0)
            any_chassis_contact |= sample["collision"]
            if fraction == 0.0:
                post_release_force = max(
                    post_release_force, float(np.linalg.norm(self.fixture[:3]))
                )
                shell_after_release_positive += max(sample["shell_on_robot_work"], 0.0)
                driven_contact_s += self.dt * bool(np.min(sample["load"][:2]) > 0.01)
            if trace is not None and tick % stride == 0:
                trace.write(
                    json.dumps(
                        dict(
                            time_s=t,
                            qpos=d.qpos.tolist(),
                            loads_n=sample["load"].tolist(),
                            support_fraction=fraction,
                            support_force_n=float(np.linalg.norm(self.fixture[:3])),
                            cumulative_work_j=work,
                            shell_positive_post_release_j=shell_after_release_positive,
                        )
                    )
                    + "\n"
                )
        v1 = volumes_and_areas(d.flexvert_xpos, self.faces)[0]
        return dict(
            dt_s=self.dt,
            damp_rate_per_s=damping,
            motor_pulse=motor_pulse,
            loaded_contact_n=loaded.tolist(),
            max_post_release_fixture_force_n=post_release_force,
            support_absolute_work_j=support_abs_work,
            final_ball_center_xyz_m=np.average(
                d.flexvert_xpos, axis=0, weights=self.node_mass
            ).tolist(),
            chassis_displacement_xyz_m=(d.xpos[self.chassis] - start).tolist(),
            driven_contact_s_after_release=driven_contact_s,
            chassis_contact=any_chassis_contact,
            shell_positive_work_j=shell_positive_work,
            shell_positive_work_after_release_j=shell_after_release_positive,
            gas_potential_change_j=gas_energy(v1, self.volume0, self.pressure_pa)
            - gas_energy(v0, self.volume0, self.pressure_pa),
            numerical_warnings=int(sum(w.number for w in d.warning)),
            **work,
        )


def run_group(task):
    dt, subdivision, directory, full, pressure = task
    rig = ReleaseRig(dt, subdivision, pressure_pa=pressure)
    prepared = rig.prepare()
    rows = []
    for damping, pulse in product((0.0, DAMPING_S), (False, True) if full else (True,)):
        name = f"{dt:g}-{subdivision}-{'damped' if damping else 'reference'}-{'pulse' if pulse else 'coast'}"
        with (directory / f"{name}.jsonl").open("w") as trace:
            result = rig.release(prepared, damping, pulse, trace)
        rows.append(dict(name=name, subdivision=subdivision, **result))
        print(json.dumps(rows[-1]), flush=True)
    return rows


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out", type=Path, required=True)
    parser.add_argument(
        "--pressure-pa",
        type=float,
        default=PRESSURE_PA,
        help="assumed simulated gauge pressure in pascals",
    )
    args = parser.parse_args()
    if not np.isfinite(args.pressure_pa) or args.pressure_pa <= 0.0:
        parser.error("Use a finite positive simulated gauge pressure.")
    args.out.mkdir(parents=True, exist_ok=False)
    groups = (
        (0.0005, 2, args.out, True, args.pressure_pa),
        (0.00025, 2, args.out, False, args.pressure_pa),
    )
    with ProcessPoolExecutor(max_workers=len(groups)) as pool:
        rows = [row for group in pool.map(run_group, groups) for row in group]
    (args.out / "release.json").write_text(
        json.dumps(
            dict(
                mujoco=mujoco.__version__,
                radius_m=RADIUS_M,
                gauge_pressure_pa=args.pressure_pa,
                relaxed_shell_reference_gauge_pa=PRESSURE_PA,
                release_s=RELEASE_S,
                pulse_s_after_release_and_duty=list(PULSE),
                support_order=list(SUPPORTS),
                results=rows,
            ),
            indent=2,
        )
        + "\n"
    )


if __name__ == "__main__":
    main()
