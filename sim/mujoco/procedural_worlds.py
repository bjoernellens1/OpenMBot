"""Deterministic seeded procedural 3D MuJoCo multi-room floorplan generator.

Generates physically valid :class:`sim.mujoco.explore_policy_train.PolicyWorld` instances across
2-3 rooms (linear, L-shaped, and T-branch layouts), randomized doorway widths (0.46-0.62 m) and
offsets, 1-2 open cliff/overhang edges (balconies or stairwell cutouts), 2-5 cylinder chair/table
legs (r = 0.025-0.042 m), and randomized lag/odometry/gyro/spawn perturbations.

Every generated world passes a strict geometric validity & spawn/doorway clearance validator.
Simulation-only evaluation; zero physical actuation.
"""
from __future__ import annotations

from dataclasses import dataclass
import math
from typing import Iterable

import numpy as np

from sim.mujoco.active_explore import RectBox, _wall_seg
from sim.mujoco.explore_policy_train import CylPost, PolicyWorld

LAYOUT_TYPES = ("linear_2", "linear_3", "L_3", "T_3")

# Hard geometric safety invariants enforced on every generated procedural world
MIN_START_SLAB_MARGIN_M = 0.24
MIN_START_OBSTACLE_CLEARANCE_M = 0.22
MIN_DOORWAY_CYL_CLEARANCE_M = 0.26
MIN_DOOR_WIDTH_M = 0.46
MAX_DOOR_WIDTH_M = 0.62
MAX_GRID_EXTENT_M = 2.72  # 96 x 0.06 m ExploreGrid half-width is 2.88 m


@dataclass(frozen=True)
class DoorwaySpec:
    """Axis-aligned doorway opening between two rooms."""

    orientation: str  # "V" (vertical divider at x=coord) or "H" (horizontal divider at y=coord)
    coord: float
    lo: float
    hi: float

    @property
    def width(self) -> float:
        return self.hi - self.lo

    @property
    def center(self) -> tuple[float, float]:
        mid = 0.5 * (self.lo + self.hi)
        return (self.coord, mid) if self.orientation == "V" else (mid, self.coord)

    def dist_to_point(self, x: float, y: float) -> float:
        """Exact Euclidean distance from (x, y) to the doorway opening line segment."""
        if self.orientation == "V":
            dx = x - self.coord
            dy = 0.0 if self.lo <= y <= self.hi else (self.lo - y if y < self.lo else y - self.hi)
            return math.hypot(dx, dy)
        dy = y - self.coord
        dx = 0.0 if self.lo <= x <= self.hi else (self.lo - x if x < self.lo else x - self.hi)
        return math.hypot(dx, dy)


@dataclass(frozen=True)
class ProceduralWorldMeta:
    """World plus exact structural metadata for testing and auditing."""

    world: PolicyWorld
    layout: str
    doorways: tuple[DoorwaySpec, ...]
    cliff_count: int
    has_cutout: bool


def _point_to_box_dist(x: float, y: float, wall: tuple[float, float, float, float]) -> float:
    cx, cy, hx, hy = wall
    dx = max(0.0, abs(x - cx) - hx)
    dy = max(0.0, abs(y - cy) - hy)
    return math.hypot(dx, dy)


def _infer_doorways_from_walls(
    walls: Iterable[tuple[float, float, float, float]],
    floor_slabs: Iterable[RectBox] | None = None,
) -> list[DoorwaySpec]:
    """Detect adjacent collinear wall pairs separated by a doorway gap (0.40..0.68 m)."""
    wlist = list(walls)
    slabs = list(floor_slabs) if floor_slabs is not None else []
    found: list[DoorwaySpec] = []

    def _has_floor_both_sides(ori: str, coord: float, mid: float) -> bool:
        if not slabs:
            return True
        if ori == "V":
            left = any(s.contains(coord - 0.08, mid) for s in slabs)
            right = any(s.contains(coord + 0.08, mid) for s in slabs)
            return left and right
        below = any(s.contains(mid, coord - 0.08) for s in slabs)
        above = any(s.contains(mid, coord + 0.08) for s in slabs)
        return below and above

    # Group collinear vertical walls by x coordinate
    v_walls = [w for w in wlist if w[2] <= 0.035 and w[3] > 0.04]
    v_groups: list[list[tuple[float, float, float]]] = []
    for cx, cy, _, hy in v_walls:
        placed = False
        for grp in v_groups:
            if abs(grp[0][0] - cx) < 0.015:
                grp.append((cx, cy - hy, cy + hy))
                placed = True
                break
        if not placed:
            v_groups.append([(cx, cy - hy, cy + hy)])
    for grp in v_groups:
        grp.sort(key=lambda t: t[1])
        for a, b in zip(grp, grp[1:]):
            gap_lo, gap_hi = a[2], b[1]
            gap = gap_hi - gap_lo
            if 0.40 <= gap <= 0.68:
                coord = 0.5 * (a[0] + b[0])
                if _has_floor_both_sides("V", coord, 0.5 * (gap_lo + gap_hi)):
                    found.append(DoorwaySpec("V", coord, gap_lo, gap_hi))

    # Group collinear horizontal walls by y coordinate
    h_walls = [w for w in wlist if w[3] <= 0.035 and w[2] > 0.04]
    h_groups: list[list[tuple[float, float, float]]] = []
    for cx, cy, hx, _ in h_walls:
        placed = False
        for grp in h_groups:
            if abs(grp[0][0] - cy) < 0.015:
                grp.append((cy, cx - hx, cx + hx))
                placed = True
                break
        if not placed:
            h_groups.append([(cy, cx - hx, cx + hx)])
    for grp in h_groups:
        grp.sort(key=lambda t: t[1])
        for a, b in zip(grp, grp[1:]):
            gap_lo, gap_hi = a[2], b[1]
            gap = gap_hi - gap_lo
            if 0.40 <= gap <= 0.68:
                coord = 0.5 * (a[0] + b[0])
                if _has_floor_both_sides("H", coord, 0.5 * (gap_lo + gap_hi)):
                    found.append(DoorwaySpec("H", coord, gap_lo, gap_hi))
    return found


def validate_procedural_world(world: PolicyWorld, doorways: Iterable[DoorwaySpec] | None = None) -> None:
    """Enforce hard geometric validity & spawn/doorway clearance invariants.

    Raises ValueError if any invariant is violated:
      1. Start pose is >= 0.24 m inside a floor slab.
      2. Start pose is >= 0.22 m from every wall/pillar and cylinder surface.
      3. Every doorway opening (both explicit and inferred from walls) is clear of cylinders.
      4. Every cylinder sits on a floor slab, clear of walls and other cylinders.
      5. Entire floorplan fits inside the 96x96 (5.76 m) ExploreGrid around start_xy.
    """
    sx, sy, _ = world.start_xyyaw

    # 1. Start pose >= 0.24 m inside a floor slab
    if not any(slab.contains(sx, sy, margin=MIN_START_SLAB_MARGIN_M) for slab in world.floor_slabs):
        raise ValueError(f"{world.name}: start ({sx:.3f}, {sy:.3f}) not >= {MIN_START_SLAB_MARGIN_M} m inside a floor slab")

    # 2. Start pose >= 0.22 m from every wall/pillar and cylinder
    for idx, wall in enumerate(world.walls):
        d = _point_to_box_dist(sx, sy, wall)
        if d < MIN_START_OBSTACLE_CLEARANCE_M - 1e-6:
            raise ValueError(f"{world.name}: start too close to wall[{idx}] ({d:.3f} m < {MIN_START_OBSTACLE_CLEARANCE_M} m)")

    for idx, cyl in enumerate(world.cylinders):
        d = math.hypot(sx - cyl.x, sy - cyl.y) - cyl.radius
        if d < MIN_START_OBSTACLE_CLEARANCE_M - 1e-6:
            raise ValueError(f"{world.name}: start too close to cyl[{idx}] ({d:.3f} m < {MIN_START_OBSTACLE_CLEARANCE_M} m)")

    # 3. Every doorway opening is clear of cylinders
    all_doors = list(doorways) if doorways is not None else _infer_doorways_from_walls(world.walls, world.floor_slabs)
    if not all_doors:
        raise ValueError(f"{world.name}: no doorway openings found")
    for d_idx, door in enumerate(all_doors):
        if not (MIN_DOOR_WIDTH_M - 1e-3 <= door.width <= MAX_DOOR_WIDTH_M + 1e-3):
            raise ValueError(f"{world.name}: doorway[{d_idx}] width {door.width:.3f} m outside [{MIN_DOOR_WIDTH_M}, {MAX_DOOR_WIDTH_M}]")
        for c_idx, cyl in enumerate(world.cylinders):
            dc = door.dist_to_point(cyl.x, cyl.y) - cyl.radius
            if dc < MIN_DOORWAY_CYL_CLEARANCE_M - 1e-6:
                raise ValueError(
                    f"{world.name}: cyl[{c_idx}] intrudes into doorway[{d_idx}] clearance ({dc:.3f} m < {MIN_DOORWAY_CYL_CLEARANCE_M} m)"
                )

    # 4. Cylinders sit inside floor slabs, clear of walls and other cylinders
    for c_idx, cyl in enumerate(world.cylinders):
        if not (0.024 <= cyl.radius <= 0.043):
            raise ValueError(f"{world.name}: cyl[{c_idx}] radius {cyl.radius:.4f} outside [0.025, 0.042]")
        if not any(slab.contains(cyl.x, cyl.y, margin=cyl.radius + 0.06) for slab in world.floor_slabs):
            raise ValueError(f"{world.name}: cyl[{c_idx}] outside floor slab margin")
        for w_idx, wall in enumerate(world.walls):
            if _point_to_box_dist(cyl.x, cyl.y, wall) < cyl.radius + 0.08 - 1e-6:
                raise ValueError(f"{world.name}: cyl[{c_idx}] overlaps wall[{w_idx}]")
        for j in range(c_idx + 1, len(world.cylinders)):
            c2 = world.cylinders[j]
            if math.hypot(cyl.x - c2.x, cyl.y - c2.y) < cyl.radius + c2.radius + 0.14 - 1e-6:
                raise ValueError(f"{world.name}: cyl[{c_idx}] overlaps cyl[{j}]")

    # 5. Entire floorplan fits inside 96x96 ExploreGrid around start_xy
    for slab in world.floor_slabs:
        for px in (slab.x0, slab.x1):
            for py in (slab.y0, slab.y1):
                if abs(px - sx) > MAX_GRID_EXTENT_M or abs(py - sy) > MAX_GRID_EXTENT_M:
                    raise ValueError(
                        f"{world.name}: slab corner ({px:.2f}, {py:.2f}) exceeds grid reach {MAX_GRID_EXTENT_M} m from start ({sx:.2f}, {sy:.2f})"
                    )


def _add_divider_with_door(
    walls: list[tuple[float, float, float, float]],
    doorways: list[DoorwaySpec],
    orientation: str,
    coord: float,
    span_lo: float,
    span_hi: float,
    rng: np.random.Generator,
) -> None:
    """Split a divider boundary into two wall segments leaving a 0.46-0.62 m doorway."""
    span = span_hi - span_lo
    jamb_min = 0.17
    max_w = min(MAX_DOOR_WIDTH_M, span - 2.0 * jamb_min)
    door_w = float(rng.uniform(MIN_DOOR_WIDTH_M, max(MIN_DOOR_WIDTH_M + 0.01, max_w)))
    c_lo = span_lo + jamb_min + 0.5 * door_w
    c_hi = span_hi - jamb_min - 0.5 * door_w
    center = float(rng.uniform(c_lo, c_hi)) if c_hi > c_lo + 1e-4 else 0.5 * (span_lo + span_hi)
    d_lo = round(center - 0.5 * door_w, 4)
    d_hi = round(center + 0.5 * door_w, 4)
    if orientation == "V":
        walls.append(_wall_seg(coord, span_lo, coord, d_lo))
        walls.append(_wall_seg(coord, d_hi, coord, span_hi))
    else:
        walls.append(_wall_seg(span_lo, coord, d_lo, coord))
        walls.append(_wall_seg(d_hi, coord, span_hi, coord))
    doorways.append(DoorwaySpec(orientation, coord, d_lo, d_hi))


def generate_procedural_world_with_meta(
    seed: int,
    split: str = "train",
    duration_s: float = 80.0,
    dt: float = 0.002,
    layout: str | None = None,
) -> ProceduralWorldMeta:
    """Deterministically generate one validated procedural multi-room PolicyWorld + metadata."""
    rng = np.random.default_rng(int(seed))
    chosen_layout = layout if layout is not None else str(LAYOUT_TYPES[int(seed) % len(LAYOUT_TYPES)])
    if chosen_layout not in LAYOUT_TYPES:
        raise ValueError(f"Unknown layout {chosen_layout!r}; expected one of {LAYOUT_TYPES}")

    # Build room rectangles & divider specs per layout archetype
    rooms: list[RectBox] = []
    # Exterior edges per room: list of (room_idx, side, x0, y0, x1, y1)
    # where side in {"N", "S", "E", "W"} can optionally become an open balcony cliff.
    ext_edges: list[tuple[int, str, float, float, float, float]] = []
    fixed_walls: list[tuple[float, float, float, float]] = []
    walls: list[tuple[float, float, float, float]] = []
    doorways: list[DoorwaySpec] = []
    safe_r0_cutout_corners: list[str] = []

    if chosen_layout == "linear_2":
        w0 = round(float(rng.uniform(1.26, 1.48)), 3)
        h0 = round(float(rng.uniform(1.18, 1.46)), 3)
        w1 = round(float(rng.uniform(1.22, 1.46)), 3)
        h1 = round(float(rng.uniform(1.18, 1.46)), 3)
        y_off = round(float(rng.uniform(-0.14, 0.14)), 3)
        x0 = round(-0.55 * w0, 3)
        x1 = round(x0 + w0, 3)
        x2 = round(x1 + w1, 3)
        r0 = RectBox(x0, x1, round(-0.5 * h0, 3), round(0.5 * h0, 3))
        r1 = RectBox(x1, x2, round(-0.5 * h1 + y_off, 3), round(0.5 * h1 + y_off, 3))
        rooms = [r0, r1]

        ov_lo, ov_hi = max(r0.y0, r1.y0), min(r0.y1, r1.y1)
        _add_divider_with_door(walls, doorways, "V", x1, ov_lo, ov_hi, rng)
        # Close any non-overlapping vertical stubs on divider x1
        if r0.y0 < ov_lo - 1e-4:
            fixed_walls.append(_wall_seg(x1, r0.y0, x1, ov_lo))
        if r1.y0 < ov_lo - 1e-4:
            fixed_walls.append(_wall_seg(x1, r1.y0, x1, ov_lo))
        if r0.y1 > ov_hi + 1e-4:
            fixed_walls.append(_wall_seg(x1, ov_hi, x1, r0.y1))
        if r1.y1 > ov_hi + 1e-4:
            fixed_walls.append(_wall_seg(x1, ov_hi, x1, r1.y1))

        ext_edges = [
            (0, "W", r0.x0, r0.y0, r0.x0, r0.y1),
            (0, "S", r0.x0, r0.y0, r0.x1, r0.y0),
            (0, "N", r0.x0, r0.y1, r0.x1, r0.y1),
            (1, "E", r1.x1, r1.y0, r1.x1, r1.y1),
            (1, "S", r1.x0, r1.y0, r1.x1, r1.y0),
            (1, "N", r1.x0, r1.y1, r1.x1, r1.y1),
        ]
        safe_r0_cutout_corners = ["NW", "SW"]

    elif chosen_layout == "linear_3":
        # Compact 3-room linear chain (fits comfortably inside 5.76 m ExploreGrid)
        w0 = round(float(rng.uniform(0.98, 1.08)), 3)
        w1 = round(float(rng.uniform(0.98, 1.08)), 3)
        w2 = round(float(rng.uniform(0.98, 1.08)), 3)
        h = round(float(rng.uniform(1.16, 1.36)), 3)
        x0 = round(-0.55 * w0, 3)
        x1 = round(x0 + w0, 3)
        x2 = round(x1 + w1, 3)
        x3 = round(x2 + w2, 3)
        y0, y1 = round(-0.5 * h, 3), round(0.5 * h, 3)
        r0 = RectBox(x0, x1, y0, y1)
        r1 = RectBox(x1, x2, y0, y1)
        r2 = RectBox(x2, x3, y0, y1)
        rooms = [r0, r1, r2]

        _add_divider_with_door(walls, doorways, "V", x1, y0, y1, rng)
        _add_divider_with_door(walls, doorways, "V", x2, y0, y1, rng)
        ext_edges = [
            (0, "W", r0.x0, y0, r0.x0, y1),
            (0, "S", r0.x0, y0, r0.x1, y0),
            (0, "N", r0.x0, y1, r0.x1, y1),
            (1, "S", r1.x0, y0, r1.x1, y0),
            (1, "N", r1.x0, y1, r1.x1, y1),
            (2, "E", r2.x1, y0, r2.x1, y1),
            (2, "S", r2.x0, y0, r2.x1, y0),
            (2, "N", r2.x0, y1, r2.x1, y1),
        ]
        safe_r0_cutout_corners = []  # keep linear_3 R0 full-width so 3 rooms stay compact & spacious

    elif chosen_layout == "L_3":
        w0 = round(float(rng.uniform(1.22, 1.38)), 3)
        h0 = round(float(rng.uniform(1.16, 1.34)), 3)
        w1 = round(float(rng.uniform(1.16, 1.34)), 3)
        h2 = round(float(rng.uniform(1.10, 1.28)), 3)
        turn_north = bool(int(rng.integers(0, 2)) == 1)
        x0 = round(-0.55 * w0, 3)
        x1 = round(x0 + w0, 3)
        x2 = round(x1 + w1, 3)
        y0, y1 = round(-0.5 * h0, 3), round(0.5 * h0, 3)
        r0 = RectBox(x0, x1, y0, y1)
        r1 = RectBox(x1, x2, y0, y1)
        if turn_north:
            r2 = RectBox(x1, x2, y1, round(y1 + h2, 3))
            _add_divider_with_door(walls, doorways, "V", x1, y0, y1, rng)
            _add_divider_with_door(walls, doorways, "H", y1, x1, x2, rng)
            ext_edges = [
                (0, "W", r0.x0, y0, r0.x0, y1),
                (0, "S", r0.x0, y0, r0.x1, y0),
                (0, "N", r0.x0, y1, r0.x1, y1),
                (1, "S", r1.x0, y0, r1.x1, y0),
                (1, "E", r1.x1, y0, r1.x1, y1),
                (2, "W", r2.x0, r2.y0, r2.x0, r2.y1),
                (2, "E", r2.x1, r2.y0, r2.x1, r2.y1),
                (2, "N", r2.x0, r2.y1, r2.x1, r2.y1),
            ]
        else:
            r2 = RectBox(x1, x2, round(y0 - h2, 3), y0)
            _add_divider_with_door(walls, doorways, "V", x1, y0, y1, rng)
            _add_divider_with_door(walls, doorways, "H", y0, x1, x2, rng)
            ext_edges = [
                (0, "W", r0.x0, y0, r0.x0, y1),
                (0, "S", r0.x0, y0, r0.x1, y0),
                (0, "N", r0.x0, y1, r0.x1, y1),
                (1, "N", r1.x0, y1, r1.x1, y1),
                (1, "E", r1.x1, y0, r1.x1, y1),
                (2, "W", r2.x0, r2.y0, r2.x0, r2.y1),
                (2, "E", r2.x1, r2.y0, r2.x1, r2.y1),
                (2, "S", r2.x0, r2.y0, r2.x1, r2.y0),
            ]
        rooms = [r0, r1, r2]
        safe_r0_cutout_corners = ["NW", "SW"]

    else:  # "T_3": R0 is central T-junction hub with doorways to R1 (+X) and R2 (+Y or -Y stem)
        w0 = round(float(rng.uniform(1.36, 1.54)), 3)
        h0 = round(float(rng.uniform(1.16, 1.32)), 3)
        w1 = round(float(rng.uniform(1.12, 1.30)), 3)
        w2 = round(float(rng.uniform(1.04, 1.18)), 3)
        h2 = round(float(rng.uniform(1.08, 1.26)), 3)
        stem_north = bool(int(rng.integers(0, 2)) == 1)
        x0 = round(-0.62 * w0, 3)
        x1 = round(x0 + w0, 3)
        x2 = round(x1 + w1, 3)
        y0, y1 = round(-0.5 * h0, 3), round(0.5 * h0, 3)
        # Position R2 stem inset from R0 west edge so R0+R1+R2 form a true T-branch
        r2_x0 = round(x0 + float(rng.uniform(0.18, max(0.20, w0 - w2 - 0.04))), 3)
        r2_x1 = round(r2_x0 + w2, 3)
        r0 = RectBox(x0, x1, y0, y1)
        r1 = RectBox(x1, x2, y0, y1)
        if stem_north:
            r2 = RectBox(r2_x0, r2_x1, y1, round(y1 + h2, 3))
            _add_divider_with_door(walls, doorways, "V", x1, y0, y1, rng)
            _add_divider_with_door(walls, doorways, "H", y1, r2_x0, r2_x1, rng)
            if r2_x0 > x0 + 1e-4:
                fixed_walls.append(_wall_seg(x0, y1, r2_x0, y1))
            if r2_x1 < x1 - 1e-4:
                fixed_walls.append(_wall_seg(r2_x1, y1, x1, y1))
            ext_edges = [
                (0, "W", r0.x0, y0, r0.x0, y1),
                (0, "S", r0.x0, y0, r0.x1, y0),
                (1, "E", r1.x1, y0, r1.x1, y1),
                (1, "S", r1.x0, y0, r1.x1, y0),
                (1, "N", r1.x0, y1, r1.x1, y1),
                (2, "W", r2.x0, r2.y0, r2.x0, r2.y1),
                (2, "E", r2.x1, r2.y0, r2.x1, r2.y1),
                (2, "N", r2.x0, r2.y1, r2.x1, r2.y1),
            ]
            safe_r0_cutout_corners = ["SW"]
        else:
            r2 = RectBox(r2_x0, r2_x1, round(y0 - h2, 3), y0)
            _add_divider_with_door(walls, doorways, "V", x1, y0, y1, rng)
            _add_divider_with_door(walls, doorways, "H", y0, r2_x0, r2_x1, rng)
            if r2_x0 > x0 + 1e-4:
                fixed_walls.append(_wall_seg(x0, y0, r2_x0, y0))
            if r2_x1 < x1 - 1e-4:
                fixed_walls.append(_wall_seg(r2_x1, y0, x1, y0))
            ext_edges = [
                (0, "W", r0.x0, y0, r0.x0, y1),
                (0, "N", r0.x0, y1, r0.x1, y1),
                (1, "E", r1.x1, y0, r1.x1, y1),
                (1, "S", r1.x0, y0, r1.x1, y0),
                (1, "N", r1.x0, y1, r1.x1, y1),
                (2, "W", r2.x0, r2.y0, r2.x0, r2.y1),
                (2, "E", r2.x1, r2.y0, r2.x1, r2.y1),
                (2, "S", r2.x0, r2.y0, r2.x1, r2.y0),
            ]
            safe_r0_cutout_corners = ["NW"]
        rooms = [r0, r1, r2]

    # Select 1-2 open cliff/overhang edges (balcony or stairwell cutout)
    n_cliffs = int(rng.choice([1, 2]))
    r0 = rooms[0]
    use_cutout = bool(
        safe_r0_cutout_corners
        and (r0.x1 - r0.x0) >= 1.22
        and (r0.y1 - r0.y0) >= 1.15
        and float(rng.random()) < 0.35
    )

    floor_slabs: list[RectBox] = []
    omitted_edges: set[tuple[int, str]] = set()
    cutout_trimmed: dict[tuple[int, str], tuple[float, float, float, float]] = {}

    if use_cutout:
        corner = str(safe_r0_cutout_corners[int(rng.integers(0, len(safe_r0_cutout_corners)))])
        cw = round(float(rng.uniform(0.36, 0.46)), 3)
        ch = round(float(rng.uniform(0.36, 0.44)), 3)
        if corner == "NW":
            # Missing [x0, x0+cw] x [y1-ch, y1]
            floor_slabs.append(RectBox(r0.x0, r0.x1, r0.y0, round(r0.y1 - ch, 3)))
            floor_slabs.append(RectBox(round(r0.x0 + cw, 3), r0.x1, round(r0.y1 - ch, 3), r0.y1))
            cutout_trimmed[(0, "W")] = (r0.x0, r0.y0, r0.x0, round(r0.y1 - ch, 3))
            cutout_trimmed[(0, "N")] = (round(r0.x0 + cw, 3), r0.y1, r0.x1, r0.y1)
        else:  # "SW"
            # Missing [x0, x0+cw] x [y0, y0+ch]
            floor_slabs.append(RectBox(r0.x0, r0.x1, round(r0.y0 + ch, 3), r0.y1))
            floor_slabs.append(RectBox(round(r0.x0 + cw, 3), r0.x1, r0.y0, round(r0.y0 + ch, 3)))
            cutout_trimmed[(0, "W")] = (r0.x0, round(r0.y0 + ch, 3), r0.x0, r0.y1)
            cutout_trimmed[(0, "S")] = (round(r0.x0 + cw, 3), r0.y0, r0.x1, r0.y0)
    else:
        floor_slabs.append(r0)
        r0_edges = [(ri, side) for ri, side, *_ in ext_edges if ri == 0]
        pick0 = r0_edges[int(rng.integers(0, len(r0_edges)))]
        omitted_edges.add(pick0)

    for r in rooms[1:]:
        floor_slabs.append(r)

    if n_cliffs == 2:
        other_edges = [(ri, side) for ri, side, *_ in ext_edges if ri > 0]
        pick1 = other_edges[int(rng.integers(0, len(other_edges)))]
        omitted_edges.add(pick1)

    # Emit exterior walls (skipping omitted balcony edges and trimming stairwell cutout edges)
    walls.extend(fixed_walls)
    for ri, side, ex0, ey0, ex1, ey1 in ext_edges:
        if (ri, side) in omitted_edges:
            continue
        if (ri, side) in cutout_trimmed:
            tx0, ty0, tx1, ty1 = cutout_trimmed[(ri, side)]
            walls.append(_wall_seg(tx0, ty0, tx1, ty1))
        else:
            walls.append(_wall_seg(ex0, ey0, ex1, ey1))

    # Sample randomized start pose inside R0's primary floor slab (>= 0.24 m slab margin, >= 0.22 m wall clearance)
    primary_r0_slab = floor_slabs[0]
    sx = 0.5 * (primary_r0_slab.x0 + primary_r0_slab.x1)
    sy = 0.5 * (primary_r0_slab.y0 + primary_r0_slab.y1)
    syaw = round(float(rng.uniform(-math.pi, math.pi)), 4)

    # For linear_3, bias start slightly east inside R0 so R2 stays well inside MAX_GRID_EXTENT_M
    x_lo_s = primary_r0_slab.x0 + MIN_START_SLAB_MARGIN_M + 0.02
    x_hi_s = primary_r0_slab.x1 - MIN_START_SLAB_MARGIN_M - 0.02
    y_lo_s = primary_r0_slab.y0 + MIN_START_SLAB_MARGIN_M + 0.02
    y_hi_s = primary_r0_slab.y1 - MIN_START_SLAB_MARGIN_M - 0.02
    max_x_world = max(s.x1 for s in floor_slabs)
    min_x_world = min(s.x0 for s in floor_slabs)
    max_y_world = max(s.y1 for s in floor_slabs)
    min_y_world = min(s.y0 for s in floor_slabs)
    x_lo_s = max(x_lo_s, max_x_world - MAX_GRID_EXTENT_M + 0.04)
    x_hi_s = min(x_hi_s, min_x_world + MAX_GRID_EXTENT_M - 0.04)
    y_lo_s = max(y_lo_s, max_y_world - MAX_GRID_EXTENT_M + 0.04)
    y_hi_s = min(y_hi_s, min_y_world + MAX_GRID_EXTENT_M - 0.04)

    placed_start = False
    for _ in range(120):
        cand_x = round(float(rng.uniform(x_lo_s, x_hi_s)), 4) if x_hi_s > x_lo_s else round(0.5 * (x_lo_s + x_hi_s), 4)
        cand_y = round(float(rng.uniform(y_lo_s, y_hi_s)), 4) if y_hi_s > y_lo_s else round(0.5 * (y_lo_s + y_hi_s), 4)
        if not primary_r0_slab.contains(cand_x, cand_y, margin=MIN_START_SLAB_MARGIN_M):
            continue
        if all(_point_to_box_dist(cand_x, cand_y, w) >= MIN_START_OBSTACLE_CLEARANCE_M + 0.01 for w in walls):
            sx, sy = cand_x, cand_y
            placed_start = True
            break
    if not placed_start:
        sx = round(0.5 * (primary_r0_slab.x0 + primary_r0_slab.x1), 4)
        sy = round(0.5 * (primary_r0_slab.y0 + primary_r0_slab.y1), 4)

    # Sample 2-5 cylinder chair/table legs (r = 0.025-0.042 m) clear of start, walls, slabs, and doorways
    target_cyls = int(rng.integers(2, 6))
    cylinders: list[CylPost] = []
    for _ in range(250):
        if len(cylinders) >= target_cyls:
            break
        slab = floor_slabs[int(rng.integers(0, len(floor_slabs)))]
        rad = round(float(rng.uniform(0.025, 0.042)), 4)
        margin = rad + 0.14
        if (slab.x1 - slab.x0) <= 2.0 * margin or (slab.y1 - slab.y0) <= 2.0 * margin:
            continue
        cx = round(float(rng.uniform(slab.x0 + margin, slab.x1 - margin)), 4)
        cy = round(float(rng.uniform(slab.y0 + margin, slab.y1 - margin)), 4)
        if math.hypot(cx - sx, cy - sy) - rad < MIN_START_OBSTACLE_CLEARANCE_M + 0.04:
            continue
        if any(_point_to_box_dist(cx, cy, w) < rad + 0.12 for w in walls):
            continue
        if any(d.dist_to_point(cx, cy) - rad < MIN_DOORWAY_CYL_CLEARANCE_M + 0.03 for d in doorways):
            continue
        if any(math.hypot(cx - c.x, cy - c.y) < rad + c.radius + 0.22 for c in cylinders):
            continue
        cylinders.append(CylPost(cx, cy, rad))

    room_rects = tuple(
        RectBox(round(r.x0 + 0.05, 4), round(r.x1 - 0.05, 4), round(r.y0 + 0.05, 4), round(r.y1 - 0.05, 4))
        for r in rooms
    )
    shield_lag_s = round(float(rng.uniform(0.12, 0.22)), 4)
    wheel_scale_err = round(float(rng.uniform(0.98, 1.03)), 4)
    gyro_bias_rps = round(float(rng.uniform(-0.005, 0.005)), 5)

    name = f"P{int(seed)}_{chosen_layout}_{len(rooms)}r_{n_cliffs}c_{len(cylinders)}cyl"
    world = PolicyWorld(
        name=name,
        split=split,
        floor_slabs=tuple(floor_slabs),
        walls=tuple(walls),
        room_rects=room_rects,
        cylinders=tuple(cylinders),
        start_xyyaw=(sx, sy, syaw),
        shield_lag_s=shield_lag_s,
        wheel_scale_err=wheel_scale_err,
        gyro_bias_rps=gyro_bias_rps,
        duration_s=float(duration_s),
        dt=float(dt),
        seed=int(seed),
    )
    validate_procedural_world(world, doorways=doorways)
    return ProceduralWorldMeta(
        world=world,
        layout=chosen_layout,
        doorways=tuple(doorways),
        cliff_count=n_cliffs,
        has_cutout=use_cutout,
    )


def generate_procedural_world(
    seed: int,
    split: str = "train",
    duration_s: float = 80.0,
    dt: float = 0.002,
    layout: str | None = None,
) -> PolicyWorld:
    """Deterministically generate one validated procedural PolicyWorld."""
    return generate_procedural_world_with_meta(
        seed=seed, split=split, duration_s=duration_s, dt=dt, layout=layout
    ).world


def build_procedural_suites(
    n_train: int = 32,
    n_held_out: int = 15,
    seed_train: int = 7000,
    seed_held: int = 9800,
    train_duration_s: float = 80.0,
    held_duration_s: float = 80.0,
    dt: float = 0.002,
) -> tuple[tuple[PolicyWorld, ...], tuple[PolicyWorld, ...]]:
    """Build disjoint procedural training and unseen held-out multi-room PolicyWorld suites."""
    train_seeds = [seed_train + i for i in range(n_train)]
    held_seeds = [seed_held + j for j in range(n_held_out)]
    if not set(train_seeds).isdisjoint(held_seeds):
        raise ValueError("Procedural train and held-out seed ranges must be disjoint")

    train_worlds = tuple(
        generate_procedural_world(s, split="train", duration_s=train_duration_s, dt=dt)
        for s in train_seeds
    )
    held_worlds = tuple(
        generate_procedural_world(s, split="held_out", duration_s=held_duration_s, dt=dt)
        for s in held_seeds
    )
    return train_worlds, held_worlds
