"""Optional SOFA FEM pressurized spherical membrane reference (P2b Tier 2B).

This script is intentionally standalone and NEVER imported by OpenMBot Core or
required CI Host tests. Run it inside an external SOFA Python3 environment to
cross-check MuJoCo Flex and the fast P1a reduced modal model on selected
validation cases (static indentation, internal PV^gamma stiffening, unilateral
load coupling, and passive bounce ring-down).
"""

import argparse
import json
from pathlib import Path
import sys

import numpy as np


def _require_sofa():
    try:
        import Sofa
        import Sofa.Core
    except ImportError as exc:
        raise SystemExit(
            "SOFA Python3 ('Sofa') is not installed in this environment. "
            "Use sim/mujoco/ball_flex_reference.py for the in-repo Tier-2A deformable shell, "
            "or run this script inside a dedicated SOFA Python3 installation."
        ) from exc
    return Sofa


def build_sofa_ball_scene(
    root,
    *,
    radius_m: float = 0.300,
    mass_kg: float = 1.45,
    young_pa: float = 2.8e6,
    poisson: float = 0.42,
    pressure_gauge_pa: float = 3200.0,
    gamma: float = 1.22,
    dt: float = 0.001,
    subdivisions: int = 2,
):
    """Construct a hyperelastic/linear-FEM triangulated spherical membrane with PV^gamma pressure."""
    import trimesh

    Sofa = _require_sofa()
    mesh = trimesh.creation.icosphere(subdivisions=subdivisions, radius=radius_m)
    verts = np.asarray(mesh.vertices, dtype=np.float64)
    faces = np.asarray(mesh.faces, dtype=np.int32)
    verts[:, 2] += radius_m + 0.002

    root.dt = dt
    root.gravity = [0.0, 0.0, -9.81]
    root.addObject("DefaultAnimationLoop")
    root.addObject("DefaultVisualManagerLoop")

    ball = root.addChild("PressurizedBall")
    ball.addObject("EulerImplicitSolver", rayleighStiffness=0.02, rayleighMass=0.05)
    ball.addObject("CGLinearSolver", iterations=40, tolerance=1e-6, threshold=1e-6)
    ball.addObject("TriangleSetTopologyContainer", name="topo", triangles=faces.tolist(), position=verts.tolist())
    ball.addObject("MechanicalObject", name="dofs", template="Vec3d", position=verts.tolist())
    ball.addObject("UniformMass", totalMass=mass_kg)
    ball.addObject("TriangularFEMForceField", youngModulus=young_pa, poissonRatio=poisson, method="large")
    pressure_ff = ball.addObject("SurfacePressureForceField", name="gas_pressure", pressure=pressure_gauge_pa)
    ball.addObject("PlaneForceField", normal=[0.0, 0.0, 1.0], d=0.0, stiffness=5000.0, damping=30.0)

    v0 = float(abs(mesh.volume))
    p_atm = 101_325.0
    p_abs_0 = p_atm + pressure_gauge_pa

    class PolytropicPressureController(Sofa.Core.Controller):
        def onAnimateBeginEvent(self, _event):
            pos = np.asarray(ball.dofs.position.array(), dtype=np.float64)
            v_cur = float(
                np.sum(np.einsum("ij,ij->i", pos[faces[:, 0]], np.cross(pos[faces[:, 1]], pos[faces[:, 2]]))) / 6.0
            )
            safe_v = max(abs(v_cur), 0.25 * v0)
            pressure_ff.pressure.value = p_abs_0 * ((v0 / safe_v) ** gamma) - p_atm

    ball.addObject(PolytropicPressureController())
    return ball


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--radius-m", type=float, default=0.300)
    parser.add_argument("--mass-kg", type=float, default=1.45)
    parser.add_argument("--pressure-pa", type=float, default=3200.0)
    parser.add_argument("--gamma", type=float, default=1.22)
    parser.add_argument("--steps", type=int, default=200)
    parser.add_argument("--dt", type=float, default=0.001)
    parser.add_argument("--out", type=Path, required=True)
    args = parser.parse_args()

    Sofa = _require_sofa()
    root = Sofa.Core.Node("root")
    ball = build_sofa_ball_scene(
        root,
        radius_m=args.radius_m,
        mass_kg=args.mass_kg,
        pressure_gauge_pa=args.pressure_pa,
        gamma=args.gamma,
        dt=args.dt,
    )
    Sofa.Simulation.init(root)
    z_top_trace = []
    for _ in range(args.steps):
        Sofa.Simulation.animate(root, args.dt)
        pos = np.asarray(ball.dofs.position.array(), dtype=np.float64)
        z_top_trace.append(float(pos[:, 2].max()))

    report = {
        "solver": "SOFA",
        "radius_m": args.radius_m,
        "mass_kg": args.mass_kg,
        "pressure_gauge_pa": args.pressure_pa,
        "gamma": args.gamma,
        "dt": args.dt,
        "steps": args.steps,
        "final_z_top_m": z_top_trace[-1],
        "z_top_trace_m": z_top_trace,
    }
    args.out.parent.mkdir(parents=True, exist_ok=True)
    args.out.write_text(json.dumps(report, indent=2) + "\n")
    print(json.dumps({"final_z_top_m": report["final_z_top_m"]}, indent=2))


if __name__ == "__main__":
    main()
