"""One pressure-shell drop using NVIDIA Newton's VBD CPU backend."""

import argparse
import json
from pathlib import Path
import newton
import numpy as np
import trimesh
import warp as wp

parser = argparse.ArgumentParser(description=__doc__)
parser.add_argument("--out", type=Path, required=True)
out = parser.parse_args().out
out.parent.mkdir(parents=True, exist_ok=True)
wp.init()
mesh = trimesh.creation.icosphere(subdivisions=1, radius=0.225)
faces = np.asarray(mesh.faces)
vertices = np.asarray(mesh.vertices)
air, pressure, young, thickness, poisson = 101325.0, 4000.0, 8.0e6, 0.0018, 0.45
strain = pressure * 0.225 * (1.0 - poisson) / (2.0 * thickness * young)
relaxed = vertices / (1.0 + strain)
builder = newton.ModelBuilder(gravity=(0.0, 0.0, 0.0))
builder.add_cloth_mesh(
    pos=wp.vec3(0.0, 0.0, 0.40),
    rot=wp.quat_identity(),
    scale=1.0,
    vel=wp.vec3(0.0),
    vertices=relaxed.tolist(),
    indices=faces.ravel().tolist(),
    density=1.05 / (mesh.area / (1.0 + strain) ** 2),
    tri_ke=young * thickness / (2.0 * (1.0 + poisson)),
    tri_ka=young * thickness / (1.0 - poisson**2),
    tri_kd=0.003,
    edge_ke=young * thickness**3 / (12.0 * (1.0 - poisson**2)),
    edge_kd=0.003,
    particle_radius=0.001,
    validate_mesh=True,
)
builder.add_ground_plane()
builder.color(include_bending=True)
model = builder.finalize(device="cpu")
model.soft_contact_ke = 2.0e4
model.soft_contact_kd = 12.0
model.soft_contact_mu = 0.70
pipeline = newton.CollisionPipeline(model, soft_contact_gap=0.004)
contacts = pipeline.contacts()
solver = newton.solvers.SolverVBD(
    model, iterations=12, particle_enable_tile_solve=False
)
current, new = model.state(), model.state()
control = model.control()
current.particle_q.assign(np.asarray(vertices + [0.0, 0.0, 0.40], dtype=np.float32))
DT = 0.0005


def measure():
    q = current.particle_q.numpy()
    tri = q[faces] - q.mean(axis=0)
    areas = 0.5 * np.cross(tri[:, 1] - tri[:, 0], tri[:, 2] - tri[:, 0])
    volume = float(np.einsum("ij,ij->", tri[:, 0], areas) / 3.0)
    if not np.isfinite(volume) or volume <= 0.0:
        raise RuntimeError(f"VBD shell invalid volume {volume}")
    return q, volume, areas


def advance():
    global current, new
    _, volume, areas = measure()
    gauge = (air + pressure) * (mesh.volume / volume) ** 1.4 - air
    forces = np.zeros((len(vertices), 3), dtype=np.float32)
    np.add.at(forces, faces.ravel(), np.repeat(gauge * areas / 3.0, 3, axis=0))
    current.clear_forces()
    current.particle_f.assign(forces)
    pipeline.collide(current, contacts)
    solver.step(current, new, control, contacts, DT)
    current, new = new, current


for _ in range(round(1.0 / DT)):
    advance()
q, v, _ = measure()
height = float(np.ptp(q[:, 2]))
equivalent_floor_center = float(q[:, 2].mean() - q[:, 2].min() + 0.001)
q[:, 2] += 0.051 - q[:, 2].min()
current.particle_q.assign(q)
current.particle_qd.zero_()
model.set_gravity((0.0, 0.0, -9.81))
previous = float(q[:, 2].mean())
impact = rebound = None
min_clearance, flattening = 0.050, 0.0
for tick in range(round(0.8 / DT)):
    advance()
    q, _, _ = measure()
    z = q[:, 2]
    com = float(z.mean())
    t = (tick + 1) * DT
    min_clearance = min(min_clearance, float(z.min() - 0.001))
    flattening = max(flattening, height - float(np.ptp(z)))
    if impact is None and t > 0.09 and com > previous:
        impact = t
    elif impact is not None and com < previous:
        rebound = max(0.0, previous - equivalent_floor_center)
        break
    previous = com

stats = dict(
    newton=newton.__version__,
    solver="VBD",
    device=str(current.particle_q.device),
    nodes=len(vertices),
    actual_particle_mass_kg=float(model.particle_mass.numpy().sum()),
    dt_s=DT,
    test_drop_m=0.050,
    gauge_pressure_nominal_pa=pressure,
    inflated_volume_m3=v,
    max_height_reduction_m=flattening,
    minimum_floor_clearance_m=min_clearance,
    first_upward_motion_s=impact,
    first_rebound_height_m=rebound,
)
out.write_text(json.dumps(stats, indent=2) + "\n")
print(json.dumps(stats), flush=True)
