#!/usr/bin/env python3
"""Generate the procedural mBot2 digital-twin meshes (GLB) for the URDF visuals.

Original, stylised geometry built from trimesh primitives and hand-made
surfaces of revolution (no vendor CAD). Output is deterministic:

  ros/openmbot_ros/meshes/mbot2_body.glb   chassis, battery box, CyberPi-style
                                           controller, ultrasonic module, colour
                                           sensor board, motors, caster
                                           (base_link frame)
  ros/openmbot_ros/meshes/mbot2_wheel.glb  one wheel, axis along +Y, centred on
                                           the wheel frame (used for both sides)

Axes: X forward, Y left, Z up, metres; the origin is the axle centre. The GLB nodes carry the
standard glTF Y-up conversion, so loaders that map Y-up to Z-up give the robot frame.
Run:  python3 scripts/gen_robot_mesh.py
"""
import math
from pathlib import Path

import numpy as np
import trimesh
from trimesh.visual.material import PBRMaterial

OUT_DIR = Path(__file__).resolve().parents[1] / "ros" / "openmbot_ros" / "meshes"

WHEEL_R = 0.0325
WHEEL_W = 0.02

MATERIALS = {
    "alu_blue": dict(color=(0.07, 0.30, 0.78), metallic=0.65, rough=0.34),
    "alu_edge": dict(color=(0.10, 0.38, 0.88), metallic=0.7, rough=0.28),
    "plastic": dict(color=(0.045, 0.05, 0.06), metallic=0.0, rough=0.5),
    "pcb": dict(color=(0.03, 0.034, 0.042), metallic=0.1, rough=0.38),
    "rubber": dict(color=(0.025, 0.025, 0.028), metallic=0.0, rough=0.92),
    "hub": dict(color=(0.86, 0.88, 0.9), metallic=0.0, rough=0.4),
    "steel": dict(color=(0.78, 0.8, 0.83), metallic=1.0, rough=0.28),
    "mesh": dict(color=(0.08, 0.085, 0.09), metallic=0.8, rough=0.55),
    "sonar_pcb": dict(color=(0.1, 0.34, 0.8), metallic=0.1, rough=0.45),
    "white": dict(color=(0.9, 0.92, 0.95), metallic=0.0, rough=0.45),
    "hole": dict(color=(0.01, 0.012, 0.015), metallic=0.0, rough=0.8),
    "screen_bg": dict(color=(0.01, 0.02, 0.035), metallic=0.0, rough=0.2,
                      emissive=(0.02, 0.1, 0.2)),
    "screen_ui": dict(color=(0.1, 0.5, 0.8), metallic=0.0, rough=0.2,
                      emissive=(0.25, 0.85, 1.0)),
    "screen_ui2": dict(color=(0.9, 0.55, 0.1), metallic=0.0, rough=0.2,
                       emissive=(1.0, 0.65, 0.15)),
    "led_red": dict(color=(1, 0.1, 0.1), metallic=0, rough=0.3, emissive=(1.0, 0.1, 0.1)),
    "led_orange": dict(color=(1, 0.5, 0.1), metallic=0, rough=0.3, emissive=(1.0, 0.5, 0.05)),
    "led_green": dict(color=(0.1, 1, 0.3), metallic=0, rough=0.3, emissive=(0.1, 1.0, 0.3)),
    "led_cyan": dict(color=(0.1, 0.9, 1), metallic=0, rough=0.3, emissive=(0.1, 0.9, 1.0)),
    "led_purple": dict(color=(0.7, 0.2, 1), metallic=0, rough=0.3, emissive=(0.7, 0.2, 1.0)),
    "button": dict(color=(0.75, 0.78, 0.82), metallic=0.3, rough=0.4),
}


# ---------------------------------------------------------------- geometry

def _mesh(vertices, faces, normals):
    return trimesh.Trimesh(vertices=vertices, faces=faces, vertex_normals=normals,
                           process=False)


def rbox(size, radius, center=(0, 0, 0), n=3):
    """Box with rounded edges and smooth normals (a cube surface pushed onto an inner box)."""
    half = np.asarray(size, float) / 2
    radius = min(radius, *half)
    inner = half - radius
    # 1-D sample positions: clustered inside the corner zone so the bevel is round.
    t = np.linspace(0, 1, n + 1)
    arc = (1 - np.cos(t * math.pi / 2))  # 0..1 dense near the face plane
    ticks = np.concatenate([-half[:, None] + radius * arc[None, :],
                            (half[:, None] - radius * arc[None, :])[:, ::-1]], axis=1)
    verts, faces, norms, off = [], [], [], 0
    rows = cols = len(ticks[0])
    grid = np.arange(rows * cols).reshape(rows, cols)
    quad = []
    for i in range(rows - 1):
        for j in range(cols - 1):
            a, b, c, d = grid[i, j], grid[i + 1, j], grid[i + 1, j + 1], grid[i, j + 1]
            quad += [(a, b, c), (a, c, d)]
    quad = np.array(quad)
    for axis in range(3):
        u, v = [a for a in range(3) if a != axis]
        for sign in (-1, 1):
            gu, gv = np.meshgrid(ticks[u], ticks[v], indexing="ij")
            pts = np.zeros(gu.shape + (3,))
            pts[..., axis] = sign * half[axis]
            pts[..., u] = gu
            pts[..., v] = gv
            clamp = np.clip(pts, -inner, inner)
            d = pts - clamp
            nrm = d / np.maximum(np.linalg.norm(d, axis=-1, keepdims=True), 1e-12)
            pos = (clamp + nrm * radius).reshape(-1, 3)
            nrm = nrm.reshape(-1, 3)
            f = quad
            tri = np.cross(pos[f[:, 1]] - pos[f[:, 0]], pos[f[:, 2]] - pos[f[:, 0]])
            if np.mean(np.einsum("ij,ij->i", tri, nrm[f[:, 0]])) < 0:
                f = f[:, ::-1]
            verts.append(pos)
            norms.append(nrm)
            faces.append(f + off)
            off += len(pos)
    m = _mesh(np.vstack(verts), np.vstack(faces), np.vstack(norms))
    m.apply_translation(center)
    return m


def revolve(chains, segs=48, deform=None):
    """Surface of revolution about +Y; each chain is a list of (r, y) points.

    Chains are separate smooth strips so rims stay hard. deform(theta, r, y) may
    return a modified radius (used for tyre tread).
    """
    verts, faces, norms, off = [], [], [], 0
    theta = np.arange(segs) * 2 * math.pi / segs
    for chain in chains:
        chain = np.asarray(chain, float)
        k = len(chain)
        pts = np.zeros((k, segs, 3))
        for i, (r, y) in enumerate(chain):
            rr = np.array([deform(t, r, y) if deform else r for t in theta])
            pts[i, :, 0] = rr * np.cos(theta)
            pts[i, :, 1] = y
            pts[i, :, 2] = rr * np.sin(theta)
        idx = np.arange(k * segs).reshape(k, segs)
        f = []
        for i in range(k - 1):
            for j in range(segs):
                j2 = (j + 1) % segs
                a, b, c, d = idx[i, j], idx[i, j2], idx[i + 1, j2], idx[i + 1, j]
                f += [(a, b, c), (a, c, d)]
        f = np.array(f)
        v = pts.reshape(-1, 3)
        m = trimesh.Trimesh(v, f, process=False)
        keep = m.area_faces > 1e-14
        f = f[keep]
        m = trimesh.Trimesh(v, f, process=False)
        n = m.vertex_normals.copy()
        verts.append(v)
        faces.append(f + off)
        norms.append(n)
        off += len(v)
    m = _mesh(np.vstack(verts), np.vstack(faces), np.vstack(norms))
    # orient outward: the summed signed volume must be positive
    tri = m.vertices[m.faces]
    if np.einsum('ij,ij->i', tri[:, 0], np.cross(tri[:, 1], tri[:, 2])).sum() < 0:
        m = _mesh(m.vertices, m.faces[:, ::-1], -np.asarray(m.vertex_normals))
    return m


def cylinder(radius, length, segs=32, bevel=0.0):
    """Cylinder along Y centred at the origin with optional rim bevel."""
    h = length / 2
    b = min(bevel, radius * 0.9, h * 0.9)
    if b > 0:
        chains = [[(0, -h), (radius - b, -h)], [(radius - b, -h), (radius, -h + b),
                                                (radius, h - b), (radius - b, h)],
                  [(radius - b, h), (0, h)]]
    else:
        chains = [[(0, -h), (radius, -h)], [(radius, -h), (radius, h)], [(radius, h), (0, h)]]
    return revolve(chains, segs)


def place(mesh, translation=(0, 0, 0), rotation=None):
    """Return a transformed copy (rotation is a 3x3 matrix); normals follow."""
    m = mesh.copy()
    t = np.eye(4)
    if rotation is not None:
        t[:3, :3] = rotation
    t[:3, 3] = translation
    nrm = np.asarray(m.vertex_normals) @ t[:3, :3].T
    m.apply_transform(t)
    m = _mesh(m.vertices, m.faces, nrm)
    return m


def rot_z(deg):
    a = math.radians(deg)
    return np.array([[math.cos(a), -math.sin(a), 0], [math.sin(a), math.cos(a), 0], [0, 0, 1]])


def rot_y(deg):
    a = math.radians(deg)
    return np.array([[math.cos(a), 0, math.sin(a)], [0, 1, 0], [-math.sin(a), 0, math.cos(a)]])


# Axis conversions: revolve() builds along Y. To point a cylinder along X: rotate about Z by -90.
ALONG_X = rot_z(-90)
ALONG_Z = np.array([[1, 0, 0], [0, 0, -1], [0, 1, 0]], float)  # Y -> Z


def rounded_rect_poly(x0, x1, y0, y1, r, arc=6):
    pts = []
    for cx, cy, a0 in ((x1 - r, y1 - r, 0), (x0 + r, y1 - r, 90),
                       (x0 + r, y0 + r, 180), (x1 - r, y0 + r, 270)):
        for k in range(arc + 1):
            a = math.radians(a0 + 90 * k / arc)
            pts.append((cx + r * math.cos(a), cy + r * math.sin(a)))
    return np.array(pts)


def prism(poly, z0, z1, smooth_wall=True):
    """Extrude a convex polygon between z0..z1 (fan caps, smooth radial wall normals)."""
    p = np.asarray(poly, float)
    n = len(p)
    c = p.mean(axis=0)
    verts, faces, norms = [], [], []
    # top cap
    top = np.vstack([[c[0], c[1], z1]] + [[x, y, z1] for x, y in p])
    verts.append(top)
    norms.append(np.tile([0, 0, 1.0], (n + 1, 1)))
    faces.append(np.array([(0, 1 + i, 1 + (i + 1) % n) for i in range(n)]))
    off = n + 1
    bot = np.vstack([[c[0], c[1], z0]] + [[x, y, z0] for x, y in p])
    verts.append(bot)
    norms.append(np.tile([0, 0, -1.0], (n + 1, 1)))
    faces.append(np.array([(0, 1 + (i + 1) % n, 1 + i) for i in range(n)]) + off)
    off += n + 1
    wall = np.vstack([[x, y, z0] for x, y in p] + [[x, y, z1] for x, y in p])
    d = p - c
    radial = d / np.linalg.norm(d, axis=1, keepdims=True)
    wn = np.vstack([np.c_[radial, np.zeros(n)]] * 2)
    verts.append(wall)
    norms.append(wn)
    f = []
    for i in range(n):
        j = (i + 1) % n
        f += [(i, j, n + j), (i, n + j, n + i)]
    faces.append(np.array(f) + off)
    return _mesh(np.vstack(verts), np.vstack(faces), np.vstack(norms))


def concat(meshes):
    """Concatenate meshes keeping explicit vertex normals."""
    meshes = [m for m in meshes]
    verts, faces, norms, off = [], [], [], 0
    for m in meshes:
        verts.append(m.vertices)
        faces.append(m.faces + off)
        norms.append(np.asarray(m.vertex_normals))
        off += len(m.vertices)
    return _mesh(np.vstack(verts), np.vstack(faces), np.vstack(norms))


def with_material(mesh, key):
    spec = MATERIALS[key]
    mat = PBRMaterial(
        name=key,
        baseColorFactor=[int(round(c * 255)) for c in spec["color"]] + [255],
        metallicFactor=spec["metallic"], roughnessFactor=spec["rough"],
        emissiveFactor=spec.get("emissive"))
    mesh.visual = trimesh.visual.TextureVisuals(material=mat)
    return mesh


def build_scene(parts):
    """parts: {material_key: [mesh, ...]} -> trimesh.Scene, one geometry per material."""
    scene = trimesh.Scene()
    for key in sorted(parts):
        m = concat(parts[key])
        scene.add_geometry(with_material(m, key), geom_name=key, node_name=key)
    return scene


# ------------------------------------------------------------------- wheel

def build_wheel():
    parts = {"rubber": [], "hub": [], "steel": [], "plastic": []}
    R, h = WHEEL_R, WHEEL_W / 2
    r_in = 0.0215
    lugs = 30
    seg_per_lug = 4
    segs = lugs * seg_per_lug
    depth = 0.0014

    def tread(theta, r, y):
        if r < R - 1e-6 or abs(y) > h * 0.78:
            return r
        phase = (theta / (2 * math.pi) * lugs) % 1.0
        groove = 1.0 if 0.42 < phase < 0.58 else 0.0  # narrow transverse groove
        # centre rib stays solid, grooves run to the shoulders
        rib = 1.0 - min(1.0, max(0.0, (0.0022 - abs(y)) / 0.0006))
        return r - depth * groove * rib

    # closed cross-section; points on the tread get dense in y so grooves have crisp ends
    ys = [-0.0078, -0.0066, -0.0030, -0.0022, 0.0022, 0.0030, 0.0066, 0.0078]
    tread_chain = [(R - 0.0016, -h + 0.0006), (R - 0.0006, -0.0088)] \
        + [(R, y) for y in ys] + [(R - 0.0006, 0.0088), (R - 0.0016, h - 0.0006)]
    chains = [
        [(r_in, -h), (r_in + 0.0012, -h), (R - 0.0035, -h + 0.0004)],           # side wall -
        tread_chain,
        [(R - 0.0035, h - 0.0004), (r_in + 0.0012, h), (r_in, h)],              # side wall +
        [(r_in, h), (r_in, -h)],                                               # bore
    ]
    parts["rubber"].append(revolve(chains, segs, tread))
    # hub: rim ring, centre cap, five spokes, thin inner web
    hub_chains = [
        [(0.0158, -0.0072), (0.0214, -0.0072), (0.0214, -0.0050), (0.0158, -0.0050)],
        [(0.0158, 0.0050), (0.0214, 0.0050), (0.0214, 0.0072), (0.0158, 0.0072)],
        [(0.0158, -0.0050), (0.0158, 0.0050)],
        [(0.0214, -0.0050), (0.0214, 0.0050)],
        [(0.0, -0.0090), (0.0050, -0.0090), (0.0064, -0.0076), (0.0072, -0.0050)],
        [(0.0072, 0.0050), (0.0064, 0.0076), (0.0050, 0.0090), (0.0, 0.0090)],
        [(0.0072, -0.0050), (0.0072, 0.0050)],
    ]
    parts["hub"].append(revolve(hub_chains, 64))
    for k in range(5):
        spoke = rbox((0.0125, 0.0080, 0.0058), 0.0016, (0.0118, 0, 0), n=2)
        parts["hub"].append(place(spoke, rotation=rot_y(k * 72 + 18)))
    web = revolve([[(0.0072, -0.0004), (0.0160, -0.0004)],
                   [(0.0160, 0.0004), (0.0072, 0.0004)]], 48)
    parts["plastic"].append(web)
    parts["steel"].append(revolve([[(0.0, 0.0094), (0.0028, 0.0094)],
                                   [(0.0028, 0.0094), (0.0028, 0.0090)]], 24))
    parts["steel"].append(revolve([[(0.0028, -0.0094), (0.0, -0.0094)],
                                   [(0.0028, -0.0090), (0.0028, -0.0094)]], 24))
    return build_scene(parts)


# -------------------------------------------------------------------- body

def build_body():
    P = {k: [] for k in MATERIALS}
    zp0, zp1 = -0.0125, -0.0090  # chassis plate

    # --- anodised chassis plate with bent side rails
    outline = rounded_rect_poly(-0.088, 0.086, -0.044, 0.044, 0.014, arc=6)
    P["alu_blue"].append(prism(outline, zp0, zp1))
    # slots read as dark cut-outs (convex insets just above the surface)
    for sx in (-0.062, -0.02, 0.022):
        for sy in (-0.032, 0.032):
            slot = rounded_rect_poly(sx - 0.0095, sx + 0.0095, sy - 0.0045, sy + 0.0045, 0.0044, arc=4)
            P["hole"].append(prism(slot, zp1, zp1 + 0.0003))
    for hx in (-0.078, -0.052, 0.052, 0.078):
        for hy in (-0.016, 0.016):
            P["hole"].append(place(cylinder(0.0034, 0.0003, 20), (hx, hy, zp1 + 0.00015), ALONG_Z))
    for side in (-1, 1):
        rail = rbox((0.156, 0.0032, 0.0300), 0.0014, (-0.004, side * 0.0425, zp0 + 0.0150), n=2)
        P["alu_edge"].append(rail)
    cross = rbox((0.0032, 0.083, 0.014), 0.0012, (-0.0865, 0, zp0 + 0.0070), n=2)
    P["alu_edge"].append(cross)
    front = rbox((0.0032, 0.083, 0.010), 0.0012, (0.0845, 0, zp0 + 0.0050), n=2)
    P["alu_edge"].append(front)

    # --- motors / gearboxes between rails and wheels, bracket to chassis
    for side in (-1, 1):
        P["plastic"].append(place(cylinder(0.0125, 0.020, 32, 0.0012), (0, side * 0.0385, 0.0)))
        P["steel"].append(place(cylinder(0.0045, 0.0045, 24), (0, side * 0.0470, 0.0)))
        P["steel"].append(place(cylinder(0.0030, 0.006, 24), (-0.0, side * 0.0488, 0.0)))
        P["alu_edge"].append(rbox((0.020, 0.004, 0.012), 0.0012, (0.0, side * 0.0390, -0.0055), n=2))

    # --- battery / shield box under the controller board
    P["plastic"].append(rbox((0.094, 0.066, 0.0345), 0.0035, (-0.008, 0, zp1 + 0.01725), n=3))
    for k in range(7):  # vent ribs on the side
        for side in (-1, 1):
            P["pcb"].append(rbox((0.0045, 0.0010, 0.016), 0.0004, (-0.040 + k * 0.0085, side * 0.0332, 0.0060), n=1))
    # small terminal block at the rear
    P["pcb"].append(rbox((0.012, 0.030, 0.010), 0.0015, (-0.058, 0, 0.0035 + 0.0), n=2))

    # --- CyberPi controller: dark PCB-like body, screen, joystick, buttons, LEDs
    zb = zp1 + 0.0345  # top of box
    P["pcb"].append(rbox((0.084, 0.058, 0.0095), 0.0030, (-0.004, 0, zb + 0.00475), n=3))
    ztop = zb + 0.0095
    P["plastic"].append(rbox((0.040, 0.0345, 0.0016), 0.0020, (0.010, 0, ztop + 0.0004), n=2))   # bezel
    P["screen_bg"].append(prism(rounded_rect_poly(-0.0085, 0.0285, -0.0150, 0.0150, 0.0018, 4),
                                ztop + 0.0012, ztop + 0.0015))
    # stylised UI on the screen: header bar, graph bars, a status dot
    P["screen_ui"].append(prism(rounded_rect_poly(-0.0065, 0.0265, 0.0100, 0.0128, 0.0008, 2),
                                ztop + 0.0015, ztop + 0.0018))
    for k, hgt in enumerate((0.006, 0.010, 0.0075, 0.013, 0.009, 0.0115)):
        bx = -0.0045 + k * 0.0052
        P["screen_ui"].append(prism(rounded_rect_poly(bx, bx + 0.0036, -0.0125, -0.0125 + hgt, 0.0006, 2),
                                    ztop + 0.0015, ztop + 0.0018))
    P["screen_ui2"].append(prism(rounded_rect_poly(0.0215, 0.0255, 0.0040, 0.0080, 0.0019, 6),
                                 ztop + 0.0015, ztop + 0.0018))
    # joystick (left of screen) and two buttons
    P["steel"].append(place(cylinder(0.0070, 0.0016, 28), (-0.0345, 0, ztop + 0.0008), ALONG_Z))
    P["plastic"].append(place(cylinder(0.0026, 0.0045, 20, 0.0008), (-0.0345, 0, ztop + 0.0038), ALONG_Z))
    P["button"].append(place(cylinder(0.0050, 0.0016, 24), (-0.0345, 0, ztop + 0.0062), ALONG_Z))
    for by in (-0.0185, 0.0185):
        P["button"].append(place(cylinder(0.0042, 0.0026, 24, 0.0006), (-0.0345, by, ztop + 0.0013), ALONG_Z))
    for by in (-0.0095, 0.0095):
        P["button"].append(place(cylinder(0.0033, 0.0022, 24, 0.0006), (-0.0425 + 0.0, by, ztop + 0.0011), ALONG_Z))
    # five RGB LEDs along the rear edge
    for k, key in enumerate(("led_red", "led_orange", "led_green", "led_cyan", "led_purple")):
        P[key].append(rbox((0.0034, 0.0042, 0.0020), 0.0008, (-0.0425, -0.0136 + k * 0.0068, ztop + 0.0007), n=2))
    # USB-C port on the edge
    P["steel"].append(rbox((0.0034, 0.0090, 0.0036), 0.0010, (0.0382, 0.0, zb + 0.0035), n=2))

    # --- ultrasonic module (front): blue housing with two silver transducers
    xs = 0.0735
    P["sonar_pcb"].append(rbox((0.0070, 0.0680, 0.0300), 0.0022, (xs, 0, 0.0310), n=3))
    P["white"].append(rbox((0.0020, 0.0300, 0.0040), 0.0008, (xs - 0.0042, 0, 0.0180), n=2))
    for side in (-1, 1):
        ey = side * 0.0170
        ez = 0.0320
        tube = place(cylinder(0.0090, 0.0140, 40, 0.0006), (xs + 0.0130, ey, ez), ALONG_X)
        P["steel"].append(tube)
        P["mesh"].append(place(cylinder(0.0074, 0.0004, 40), (xs + 0.0198, ey, ez), ALONG_X))
        # concentric rings give the mesh a woven look
        for rr in (0.0030, 0.0053):
            P["steel"].append(place(revolve([[(rr - 0.0004, 0.0), (rr, 0.0004), (rr + 0.0004, 0.0)]], 32),
                                    (xs + 0.0202, ey, ez), ALONG_X))
        P["steel"].append(place(cylinder(0.0010, 0.0008, 12), (xs + 0.0204, ey, ez), ALONG_X))
    P["pcb"].append(rbox((0.0050, 0.0100, 0.0050), 0.0010, (xs - 0.0055, 0.0, 0.0300), n=2))
    # mounting posts down to the plate
    for side in (-1, 1):
        P["alu_edge"].append(place(cylinder(0.0035, 0.0250, 20), (xs, side * 0.0280, 0.0035), ALONG_Z))

    # --- quad colour sensor board under the front
    zq = -0.0165
    P["pcb"].append(rbox((0.0300, 0.0620, 0.0030), 0.0010, (0.0630, 0, zq), n=2))
    for ix in (0, 1):
        for iy in range(4):
            P["white"].append(rbox((0.0058, 0.0100, 0.0012), 0.0003,
                                   (0.0560 + ix * 0.0140, -0.0225 + iy * 0.0150, zq - 0.0020), n=1))
    for side in (-1, 1):
        P["steel"].append(place(cylinder(0.0020, 0.0040, 12), (0.0630, side * 0.0285, zq + 0.0035), ALONG_Z))

    # --- ball caster at the rear
    P["steel"].append(rbox((0.0198, 0.0198, 0.0198), 0.0099, (-0.0650, 0, -0.0225), n=6))
    P["alu_edge"].append(place(cylinder(0.0075, 0.0058, 24), (-0.0650, 0, -0.0165), ALONG_Z))
    P["plastic"].append(place(cylinder(0.0050, 0.0045, 20), (-0.0650, 0, -0.0106), ALONG_Z))

    return build_scene({k: v for k, v in P.items() if v})


def export(scene, path):
    path.parent.mkdir(parents=True, exist_ok=True)
    # glTF is Y-up: map the Z-up robot frame (w) to file coordinates (wx, wz, -wy), a node
    # transform, so viewers that convert Y-up to Z-up (Lichtblick/Foxglove default) stand it up.
    scene.apply_transform(np.array([[1, 0, 0, 0], [0, 0, 1, 0], [0, -1, 0, 0], [0, 0, 0, 1.0]]))
    data = scene.export(file_type="glb")
    path.write_bytes(data)
    return len(data)


def main():
    sizes = {}
    for name, builder in (("mbot2_body.glb", build_body), ("mbot2_wheel.glb", build_wheel)):
        sizes[name] = export(builder(), OUT_DIR / name)
        print(f"{name}: {sizes[name] / 1024:.0f} KiB")


if __name__ == "__main__":
    main()
