# OpenMBot safe autonomous active exploration controller (room-first + overhang/caster-drop recovery).
# Install as /explore.py next to /device_menu.py and /status_display.py.
#
# Runs identically on ESP32 MicroPython (zero NumPy, zero extra _thread stack, compact bytearray grids)
# and inside the 3D MuJoCo active exploration benchmark (sim/mujoco/active_explore.py).
#
# Safety (SECURITY.md):
#   - Two-speed safety envelope: <= 0.075 m/s over unverified/frontier floor (guarantees positive caster
#     stopping margin at 40 Hz quad-color + 160 ms shield lag) and <= 0.18 m/s only over verified flat floor.
#   - Multi-layer overhang / caster-drop / side-tilt detection: hardware edge guard (quad color + C pitch),
#     independent IMU pitch-dip + pitch-rate + roll-tilt guard, and virtual bumper / stuck detection.
#   - Active reverse recovery pulls a dropped caster back onto flat floor and stamps a permanent hazard
#     keep-out barrier so the planner never drives back into that unsafe area.
#   - Doorway-gated room-first frontier exploration maps the entire current room before crossing into
#     the next room through a doorway chokepoint.

import math

# Compact cell states (1 byte per cell)
CELL_UNKNOWN = 0
CELL_FREE = 1
CELL_OCC = 2
CELL_HAZARD = 3  # permanent overhang / cliff keep-out (never erased by sonar)

# Explorer high-level phases (also displayed on CyberPi LCD)
PHASE_IDLE = "IDLE"
PHASE_SWEEP = "SWEEP"
PHASE_FRONTIER = "FRONTIER"
PHASE_DOORWAY = "DOORWAY"
PHASE_RECOVER = "RECOVER"
PHASE_AVOID = "AVOID"
PHASE_DONE = "DONE"
PHASE_FAULT = "FAULT"

_DIRS4 = ((1, 0), (-1, 0), (0, 1), (0, -1))
_DIRS8 = ((1, 0), (-1, 0), (0, 1), (0, -1), (1, 1), (1, -1), (-1, 1), (-1, -1))
_DOOR_AXES = ((1, 0), (0, 1), (1, 1), (1, -1))


def _wrap(angle):
    while angle > math.pi:
        angle -= 2.0 * math.pi
    while angle < -math.pi:
        angle += 2.0 * math.pi
    return angle


def _clamp(val, lo, hi):
    return lo if val < lo else (hi if val > hi else val)


class ExploreConfig:
    """Tunable parameters for safe room-first active exploration (MicroPython-compatible)."""

    def __init__(self, **kw):
        # Policy family: "room_first" | "info_gain" | "nearest_frontier" | "random_bounce"
        self.policy = kw.get("policy", "room_first")
        self.room_first = kw.get("room_first", self.policy == "room_first")
        self.use_hazard_map = kw.get("use_hazard_map", self.policy != "random_bounce")
        self.active_reverse_recovery = kw.get("active_reverse_recovery", self.policy != "random_bounce")

        # Grid geometry (96 x 96 at 0.06 m = 5.76 m x 5.76 m, ~27 KiB total bytearray footprint)
        self.grid_n = int(kw.get("grid_n", 96))
        self.cell_m = float(kw.get("cell_m", 0.06))

        # Two-speed adaptive safety envelope (MuJoCo Round 4 winner P8_rf_no_verify / P4):
        #   v_cautious <= 0.075 m/s over unverified/frontier floor -> stops BEFORE caster drops off cliff (0 falls)
        #   v_cruise   <= 0.180 m/s over already-verified safe flat floor -> brisk multi-room traversal
        self.v_cruise = float(kw.get("v_cruise", 0.18))
        self.v_cautious = float(kw.get("v_cautious", 0.075))
        self.w_turn = float(kw.get("w_turn", 1.35))
        self.w_sweep = float(kw.get("w_sweep", 1.20))

        # Overhang / caster-drop / side-tilt safety thresholds & brake-then-reverse recovery
        self.pitch_dip_deg = float(kw.get("pitch_dip_deg", 3.2))
        self.pitch_rate_dps = float(kw.get("pitch_rate_dps", 22.0))
        self.roll_tilt_deg = float(kw.get("roll_tilt_deg", 6.5))
        self.recover_brake_s = float(kw.get("recover_brake_s", 0.12))  # crisp zero-brake before reverse (no nose-down torque)
        self.recover_speed_mps = float(kw.get("recover_speed_mps", 0.10))
        self.recover_backoff_m = float(kw.get("recover_backoff_m", 0.22))
        self.recover_turn_rad = float(kw.get("recover_turn_rad", 2.15))  # ~123 deg away from hazard
        self.recover_timeout_s = float(kw.get("recover_timeout_s", 3.0))
        self.hazard_stamp_depth_m = float(kw.get("hazard_stamp_depth_m", 0.18))
        self.hazard_stamp_half_w = float(kw.get("hazard_stamp_half_w", 0.18))
        self.hazard_inflate_cells = int(kw.get("hazard_inflate_cells", 4))  # 0.24 m keep-out margin at 0.06 m/cell
        self.wall_inflate_cells = int(kw.get("wall_inflate_cells", 1))      # 0.06 m hard margin (+0.03 half-cell = 0.09 m > 0.068 m)

        # Sonar & obstacle avoidance
        self.sonar_max_m = float(kw.get("sonar_max_m", 2.60))
        self.sonar_max_free_m = float(kw.get("sonar_max_free_m", 2.10))
        self.sonar_stop_m = float(kw.get("sonar_stop_m", 0.20))
        self.sonar_slow_m = float(kw.get("sonar_slow_m", 0.42))
        self.sonar_offset_x = float(kw.get("sonar_offset_x", 0.070))

        # Room-first doorway segmentation & frontier planning (MuJoCo tuned)
        self.doorway_max_gap_m = float(kw.get("doorway_max_gap_m", 0.78))
        self.doorway_min_gap_m = float(kw.get("doorway_min_gap_m", 0.18))
        self.doorway_advance_m = float(kw.get("doorway_advance_m", 0.45))
        self.min_frontier_cells = int(kw.get("min_frontier_cells", 4))
        self.room_verify_sweeps = int(kw.get("room_verify_sweeps", 0))
        self.periodic_sweep_dist_m = float(kw.get("periodic_sweep_dist_m", 2.40))
        # Adaptive 4-layer hybrid map & compact FP32 NBV/sweep policy (100 B, MuJoCo-tuned inside safety shield)
        self.use_hybrid_map = bool(kw.get("use_hybrid_map", True))
        self.use_learned_policy = bool(kw.get("use_learned_policy", self.policy == "room_first"))
        self.goal_reach_m = float(kw.get("goal_reach_m", 0.12))
        self.replan_period_s = float(kw.get("replan_period_s", 0.75))
        self.goal_stall_s = float(kw.get("goal_stall_s", 7.0))


class ExploreGrid:
    """Compact bytearray 2D occupancy + permanent hazard map with doorway-chokepoint detection."""

    def __init__(self, n=80, cell_m=0.08, origin_xy=(0.0, 0.0)):
        self.n = int(n)
        self.cell_m = float(cell_m)
        half = 0.5 * self.n * self.cell_m
        self.x0 = float(origin_xy[0]) - half
        self.y0 = float(origin_xy[1]) - half
        size = self.n * self.n
        self.cells = bytearray(size)
        self.hits = bytearray(size)      # consistent wall hit count
        self.visited = bytearray(size)   # robot actually drove safely over this cell
        self.hazard_count = 0
        self.free_count = 0
        self.occ_count = 0

    def in_bounds(self, gx, gy):
        return 0 <= gx < self.n and 0 <= gy < self.n

    def world_to_cell(self, x, y):
        gx = int(math.floor((x - self.x0) / self.cell_m))
        gy = int(math.floor((y - self.y0) / self.cell_m))
        return gx, gy

    def cell_to_world(self, gx, gy):
        return (self.x0 + (gx + 0.5) * self.cell_m, self.y0 + (gy + 0.5) * self.cell_m)

    def idx(self, gx, gy):
        return gy * self.n + gx

    def get(self, gx, gy):
        if not self.in_bounds(gx, gy):
            return CELL_OCC
        return self.cells[gy * self.n + gx]

    def _set_cell(self, gx, gy, val):
        if not self.in_bounds(gx, gy):
            return
        i = gy * self.n + gx
        old = self.cells[i]
        if old == val:
            return
        # Permanent hazard cells are NEVER downgraded to free or unknown!
        if old == CELL_HAZARD:
            return
        if old == CELL_FREE:
            self.free_count -= 1
        elif old == CELL_OCC:
            self.occ_count -= 1
        self.cells[i] = val
        if val == CELL_FREE:
            self.free_count += 1
        elif val == CELL_OCC:
            self.occ_count += 1
        elif val == CELL_HAZARD:
            self.hazard_count += 1

    def mark_robot_safe(self, x, y, radius_m=0.09):
        """Mark the flat floor currently supporting the robot's drive wheels as verified free."""
        r = max(1, int(round(radius_m / self.cell_m)))
        cx, cy = self.world_to_cell(x, y)
        for dy in range(-r, r + 1):
            for dx in range(-r, r + 1):
                if dx * dx + dy * dy <= r * r:
                    gx, gy = cx + dx, cy + dy
                    if self.in_bounds(gx, gy):
                        i = gy * self.n + gx
                        if self.cells[i] != CELL_HAZARD:
                            self._set_cell(gx, gy, CELL_FREE)
                            self.visited[i] = 1

    def is_verified_safe_floor(self, x, y):
        gx, gy = self.world_to_cell(x, y)
        if not self.in_bounds(gx, gy):
            return False
        return self.visited[gy * self.n + gx] == 1 and self.cells[gy * self.n + gx] == CELL_FREE

    def stamp_hazard_arc(self, x, y, yaw, depth_m=0.16, half_w_m=0.16):
        """Stamp a permanent overhang/cliff keep-out barrier right ahead of the robot."""
        ca, sa = math.cos(yaw), math.sin(yaw)
        step = 0.5 * self.cell_m
        d = 0.05
        stamped = 0
        while d <= depth_m + 1e-6:
            lat = -half_w_m
            while lat <= half_w_m + 1e-6:
                wx = x + d * ca - lat * sa
                wy = y + d * sa + lat * ca
                gx, gy = self.world_to_cell(wx, wy)
                if self.in_bounds(gx, gy):
                    before = self.cells[gy * self.n + gx]
                    self._set_cell(gx, gy, CELL_HAZARD)
                    if before != CELL_HAZARD:
                        stamped += 1
                lat += step
            d += step
        return stamped

    def stamp_obstacle_point(self, x, y, radius_m=0.08):
        r = max(0, int(round(radius_m / self.cell_m)))
        cx, cy = self.world_to_cell(x, y)
        for dy in range(-r, r + 1):
            for dx in range(-r, r + 1):
                if dx * dx + dy * dy <= r * r:
                    gx, gy = cx + dx, cy + dy
                    if self.in_bounds(gx, gy):
                        i = gy * self.n + gx
                        if self.cells[i] != CELL_HAZARD:
                            self.hits[i] = min(255, self.hits[i] + 3)
                            self._set_cell(gx, gy, CELL_OCC)

    def observe_sonar(self, rx, ry, yaw, range_m, cfg):
        """Update occupancy grid from one sonar measurement along the robot's forward ray."""
        ca, sa = math.cos(yaw), math.sin(yaw)
        sx = rx + cfg.sonar_offset_x * ca
        sy = ry + cfg.sonar_offset_x * sa
        has_hit = range_m is not None and 0.03 <= range_m <= cfg.sonar_max_m
        free_len = min(range_m - 0.06, cfg.sonar_max_free_m) if has_hit else cfg.sonar_max_free_m
        if free_len > 0.04:
            step = 0.65 * self.cell_m
            d = 0.02
            while d < free_len:
                wx = sx + d * ca
                wy = sy + d * sa
                gx, gy = self.world_to_cell(wx, wy)
                if not self.in_bounds(gx, gy):
                    break
                i = gy * self.n + gx
                c = self.cells[i]
                if c == CELL_HAZARD:
                    break  # never carve free space past a known overhang!
                if c == CELL_OCC:
                    # A direct central sonar ray passing >= 0.15 m beyond a cell proves it is open
                    # (un-smears wide-cone ±13° doorway jamb artifacts cleanly!).
                    if d < free_len - 0.15:
                        self.hits[i] = max(0, self.hits[i] - 2)
                        if self.hits[i] == 0:
                            self._set_cell(gx, gy, CELL_FREE)
                        else:
                            break
                    else:
                        break
                elif c == CELL_UNKNOWN:
                    self._set_cell(gx, gy, CELL_FREE)
                d += step
        if has_hit:
            hx = sx + range_m * ca
            hy = sy + range_m * sa
            gx, gy = self.world_to_cell(hx, hy)
            if self.in_bounds(gx, gy):
                i = gy * self.n + gx
                if self.cells[i] != CELL_HAZARD:
                    inc = 2 if range_m < 0.55 else 1
                    self.hits[i] = min(4, self.hits[i] + inc)
                    if self.hits[i] >= 2:
                        self._set_cell(gx, gy, CELL_OCC)

    def build_blocked_mask(self, wall_r, haz_r):
        """Return bytearray(n*n): 0=navigable, 1=wall-inflated, 2=hazard-inflated."""
        n = self.n
        mask = bytearray(n * n)
        cells = self.cells
        w2 = wall_r * wall_r
        h2 = haz_r * haz_r
        for gy in range(n):
            row = gy * n
            for gx in range(n):
                c = cells[row + gx]
                if c == CELL_OCC:
                    y0 = max(0, gy - wall_r)
                    y1 = min(n - 1, gy + wall_r)
                    x0 = max(0, gx - wall_r)
                    x1 = min(n - 1, gx + wall_r)
                    for ny in range(y0, y1 + 1):
                        dy2 = (ny - gy) * (ny - gy)
                        nrow = ny * n
                        for nx in range(x0, x1 + 1):
                            if dy2 + (nx - gx) * (nx - gx) <= w2 and mask[nrow + nx] == 0:
                                mask[nrow + nx] = 1
                elif c == CELL_HAZARD:
                    y0 = max(0, gy - haz_r)
                    y1 = min(n - 1, gy + haz_r)
                    x0 = max(0, gx - haz_r)
                    x1 = min(n - 1, gx + haz_r)
                    for ny in range(y0, y1 + 1):
                        dy2 = (ny - gy) * (ny - gy)
                        nrow = ny * n
                        for nx in range(x0, x1 + 1):
                            if dy2 + (nx - gx) * (nx - gx) <= h2:
                                mask[nrow + nx] = 2
        return mask

    def detect_doorway_mask(self, cfg, robot_cell):
        """Classify narrow wall-bounded chokepoints (doorways) on CELL_FREE cells.

        A free cell is a doorway chokepoint when occupied walls bound BOTH opposite sides
        along one of the 4 principal axes within `doorway_max_gap_m` (total wall-to-wall span),
        and it sits outside the robot's immediate personal circle so the robot never traps itself.
        """
        n = self.n
        cells = self.cells
        door = bytearray(n * n)
        max_span = max(2, int(round(cfg.doorway_max_gap_m / self.cell_m)))
        min_span = max(2, int(round(cfg.doorway_min_gap_m / self.cell_m)))
        rcx, rcy = robot_cell
        self_r2 = int(round(0.28 / self.cell_m)) ** 2

        for gy in range(2, n - 2):
            row = gy * n
            for gx in range(2, n - 2):
                if cells[row + gx] != CELL_FREE:
                    continue
                if (gx - rcx) * (gx - rcx) + (gy - rcy) * (gy - rcy) <= self_r2:
                    continue
                # Check if opposite walls pinch this free cell tightly along any axis
                is_choke = False
                for ax, ay in _DOOR_AXES:
                    step_scale = 1.414 if (ax and ay) else 1.0
                    lim = max(2, int(round((max_span / step_scale))))
                    d_pos = 0
                    hit_pos = False
                    for s in range(1, lim + 1):
                        nx, ny = gx + ax * s, gy + ay * s
                        if not self.in_bounds(nx, ny):
                            break
                        c = cells[ny * n + nx]
                        if c == CELL_OCC or c == CELL_HAZARD:
                            d_pos = s
                            hit_pos = True
                            break
                        if c == CELL_UNKNOWN:
                            break
                    if not hit_pos:
                        continue
                    d_neg = 0
                    hit_neg = False
                    for s in range(1, lim + 1):
                        nx, ny = gx - ax * s, gy - ay * s
                        if not self.in_bounds(nx, ny):
                            break
                        c = cells[ny * n + nx]
                        if c == CELL_OCC or c == CELL_HAZARD:
                            d_neg = s
                            hit_neg = True
                            break
                        if c == CELL_UNKNOWN:
                            break
                    if not hit_neg:
                        continue
                    span_cells = (d_pos + d_neg) * step_scale
                    if min_span <= span_cells <= max_span:
                        # Confirm perpendicular direction is passable (not just a narrow dead-end crack)
                        px, py = -ay, ax
                        c1 = self.get(gx + px, gy + py)
                        c2 = self.get(gx - px, gy - py)
                        if c1 in (CELL_FREE, CELL_UNKNOWN) and c2 in (CELL_FREE, CELL_UNKNOWN):
                            is_choke = True
                            break
                if is_choke:
                    door[row + gx] = 1
        return door

    def _bfs_reachable(self, start_cell, blocked, forbid=None):
        """BFS over navigable FREE cells from `start_cell`; returns dist array (-1 = unreachable)."""
        n = self.n
        cells = self.cells
        dist = [-1] * (n * n)
        sx, sy = start_cell
        if not self.in_bounds(sx, sy):
            return dist
        # If robot sits slightly inside inflation, seed from nearest unblocked free cell within 0.35 m
        seed = None
        if cells[sy * n + sx] == CELL_FREE and blocked[sy * n + sx] == 0:
            seed = (sx, sy)
        else:
            best_d2 = 999999
            r = max(2, int(round(0.36 / self.cell_m)))
            for dy in range(-r, r + 1):
                for dx in range(-r, r + 1):
                    nx, ny = sx + dx, sy + dy
                    if self.in_bounds(nx, ny):
                        ni = ny * n + nx
                        if cells[ni] == CELL_FREE and blocked[ni] == 0:
                            d2 = dx * dx + dy * dy
                            if d2 < best_d2:
                                best_d2 = d2
                                seed = (nx, ny)
        if seed is None:
            return dist
        si = seed[1] * n + seed[0]
        dist[si] = 0
        q = [seed]
        head = 0
        while head < len(q):
            cx, cy = q[head]
            head += 1
            cd = dist[cy * n + cx]
            for dx, dy in _DIRS4:
                nx, ny = cx + dx, cy + dy
                if 0 <= nx < n and 0 <= ny < n:
                    ni = ny * n + nx
                    if dist[ni] == -1 and cells[ni] == CELL_FREE and blocked[ni] == 0:
                        if forbid is not None and forbid[ni]:
                            continue
                        dist[ni] = cd + 1
                        q.append((nx, ny))
        return dist

    def find_frontiers(self, robot_xy, cfg):
        """Return (in_room_clusters, portal_clusters, blocked_mask, door_mask).

        Each cluster is a dict:
          {"target_cell": (gx, gy), "target_xy": (wx, wy), "size": int, "dist_cells": int, "is_portal": bool}
        """
        n = self.n
        cells = self.cells
        rcell = self.world_to_cell(robot_xy[0], robot_xy[1])
        haz_r = cfg.hazard_inflate_cells if cfg.use_hazard_map else 0
        blocked = self.build_blocked_mask(cfg.wall_inflate_cells, haz_r)
        door = self.detect_doorway_mask(cfg, rcell) if cfg.room_first else bytearray(n * n)

        dist_all = self._bfs_reachable(rcell, blocked, forbid=None)
        dist_room = self._bfs_reachable(rcell, blocked, forbid=door) if cfg.room_first else dist_all

        # Mark navigable free cells that border at least one UNKNOWN cell
        is_front = bytearray(n * n)
        for gy in range(1, n - 1):
            row = gy * n
            for gx in range(1, n - 1):
                i = row + gx
                if dist_all[i] < 0:
                    continue
                if (cells[i - 1] == CELL_UNKNOWN or cells[i + 1] == CELL_UNKNOWN
                        or cells[i - n] == CELL_UNKNOWN or cells[i + n] == CELL_UNKNOWN):
                    is_front[i] = 1

        # Group frontier cells into 8-connected clusters
        seen = bytearray(n * n)
        in_room = []
        portals = []
        for gy in range(1, n - 1):
            row = gy * n
            for gx in range(1, n - 1):
                i = row + gx
                if not is_front[i] or seen[i]:
                    continue
                comp = [(gx, gy)]
                seen[i] = 1
                head = 0
                while head < len(comp):
                    cx, cy = comp[head]
                    head += 1
                    for dx, dy in _DIRS8:
                        nx, ny = cx + dx, cy + dy
                        if 0 <= nx < n and 0 <= ny < n:
                            ni = ny * n + nx
                            if is_front[ni] and not seen[ni]:
                                seen[ni] = 1
                                comp.append((nx, ny))
                if len(comp) < cfg.min_frontier_cells:
                    continue
                # Classify cluster: if ANY cell is reachable without crossing a doorway, it's IN_ROOM!
                room_cells = [c for c in comp if dist_room[c[1] * n + c[0]] >= 0]
                is_portal = cfg.room_first and len(room_cells) == 0
                cands = room_cells if room_cells else comp
                d_map = dist_room if room_cells else dist_all
                # Pick representative cell: for IN_ROOM pick centroid; for PORTAL pick the cell deepest
                # into the next room (farthest graph distance) so the robot crosses past the doorway throat!
                if is_portal:
                    best = max(cands, key=lambda c: (d_map[c[1] * n + c[0]], -((c[0] - rcell[0]) ** 2 + (c[1] - rcell[1]) ** 2)))
                else:
                    mx = sum(c[0] for c in cands) / float(len(cands))
                    my = sum(c[1] for c in cands) / float(len(cands))
                    best = min(cands, key=lambda c: ((c[0] - mx) ** 2 + (c[1] - my) ** 2, d_map[c[1] * n + c[0]]))
                d_cells = d_map[best[1] * n + best[0]]
                wx, wy = self.cell_to_world(best[0], best[1])
                entry = {
                    "target_cell": best,
                    "target_xy": (wx, wy),
                    "size": len(comp),
                    "dist_cells": d_cells,
                    "is_portal": is_portal,
                }
                if is_portal:
                    portals.append(entry)
                else:
                    in_room.append(entry)
        return in_room, portals, blocked, door

    def plan_path(self, start_xy, goal_cell, blocked, forbid=None):
        """Shortest grid path (BFS on 4-neighbors + line-of-sight pruning) from start_xy to goal_cell."""
        n = self.n
        cells = self.cells
        scell = self.world_to_cell(start_xy[0], start_xy[1])
        sx, sy = scell
        gx, gy = goal_cell
        if not self.in_bounds(sx, sy) or not self.in_bounds(gx, gy):
            return None
        # Find navigable seed near start
        seed = None
        if cells[sy * n + sx] == CELL_FREE and blocked[sy * n + sx] == 0:
            seed = (sx, sy)
        else:
            best_d2 = 999999
            r = max(2, int(round(0.36 / self.cell_m)))
            for dy in range(-r, r + 1):
                for dx in range(-r, r + 1):
                    nx, ny = sx + dx, sy + dy
                    if self.in_bounds(nx, ny):
                        ni = ny * n + nx
                        if cells[ni] == CELL_FREE and blocked[ni] == 0:
                            d2 = dx * dx + dy * dy
                            if d2 < best_d2:
                                best_d2 = d2
                                seed = (nx, ny)
        if seed is None:
            return None
        si = seed[1] * n + seed[0]
        gi = gy * n + gx
        if si == gi:
            return [self.cell_to_world(gx, gy)]

        parent = [-1] * (n * n)
        parent[si] = si
        q = [seed]
        head = 0
        found = False
        while head < len(q):
            cx, cy = q[head]
            head += 1
            ci = cy * n + cx
            if ci == gi:
                found = True
                break
            for dx, dy in _DIRS4:
                nx, ny = cx + dx, cy + dy
                if 0 <= nx < n and 0 <= ny < n:
                    ni = ny * n + nx
                    if parent[ni] == -1 and cells[ni] == CELL_FREE and blocked[ni] == 0:
                        if forbid is not None and forbid[ni] and ni != gi:
                            continue
                        parent[ni] = ci
                        q.append((nx, ny))
        if not found:
            return None

        # Reconstruct path
        raw = []
        cur = gi
        while cur != si:
            raw.append((cur % n, cur // n))
            cur = parent[cur]
        raw.append(seed)
        raw.reverse()

        # Simple line-of-sight pruning (never cuts through blocked cells or hazards)
        pruned = [raw[0]]
        i = 0
        while i < len(raw) - 1:
            j = len(raw) - 1
            while j > i + 1 and not self._line_clear(raw[i], raw[j], blocked, forbid):
                j -= 1
            pruned.append(raw[j])
            i = j
        return [self.cell_to_world(cx, cy) for cx, cy in pruned[1:]]

    def _line_clear(self, a, b, blocked, forbid=None):
        ax, ay = a
        bx, by = b
        steps = max(abs(bx - ax), abs(by - ay), 1)
        n = self.n
        cells = self.cells
        for k in range(steps + 1):
            x = int(round(ax + (bx - ax) * k / float(steps)))
            y = int(round(ay + (by - ay) * k / float(steps)))
            if not self.in_bounds(x, y):
                return False
            i = y * n + x
            if cells[i] != CELL_FREE or blocked[i] != 0:
                return False
            if forbid is not None and forbid[i]:
                return False
        return True

    def is_near_hazard_or_unknown(self, x, y, yaw, lookahead_m=0.34, haz_r=3):
        """True if unverified floor or a known hazard lies within lookahead_m ahead of robot."""
        ca, sa = math.cos(yaw), math.sin(yaw)
        step = self.cell_m
        d = 0.08
        while d <= lookahead_m + 1e-6:
            wx = x + d * ca
            wy = y + d * sa
            gx, gy = self.world_to_cell(wx, wy)
            if not self.in_bounds(gx, gy):
                return True
            i = gy * self.n + gx
            if self.cells[i] != CELL_FREE or self.visited[i] == 0:
                return True
            for dy in range(-haz_r, haz_r + 1):
                for dx in range(-haz_r, haz_r + 1):
                    nx, ny = gx + dx, gy + dy
                    if self.in_bounds(nx, ny) and self.cells[ny * self.n + nx] == CELL_HAZARD:
                        return True
            d += step
        return False

    def best_escape_turn_sign(self, x, y, yaw):
        """Pick +1 (left) or -1 (right) turn direction with higher free-space clearance."""
        left_score = 0
        right_score = 0
        for sign in (1, -1):
            score = 0
            for ang_off in (0.6, 1.1, 1.6, 2.1):
                a = yaw + sign * ang_off
                ca, sa = math.cos(a), math.sin(a)
                for dist_m in (0.20, 0.36, 0.52):
                    c = self.get(*self.world_to_cell(x + dist_m * ca, y + dist_m * sa))
                    if c == CELL_FREE:
                        score += 2
                    elif c == CELL_UNKNOWN:
                        score += 1
                    elif c == CELL_HAZARD:
                        score -= 6
                    else:
                        score -= 2
            if sign > 0:
                left_score = score
            else:
                right_score = score
        return 1.0 if left_score >= right_score else -1.0


class SafeActiveExplorer:
    """Safe room-first active exploration controller shared by MuJoCo experiments & CyberPi firmware."""

    def __init__(self, cfg=None, origin_xy=(0.0, 0.0), policy_model=None, teacher_trace=None, escape_model=None):
        self.cfg = cfg if cfg is not None else ExploreConfig()
        self.policy_model = policy_model
        self.escape_model = escape_model
        if (self.policy_model is None or self.escape_model is None) and self.cfg.use_learned_policy:
            _pm = None
            try:
                import explore_policy_fp32 as _pm
            except ImportError:
                try:
                    from firmware.core import explore_policy_fp32 as _pm
                except ImportError:
                    _pm = None
            if _pm is not None:
                if self.policy_model is None:
                    self.policy_model = _pm.default_distilled_explore_policy()
                if self.escape_model is None:
                    self.escape_model = _pm.default_distilled_escape_policy()
        self.teacher_trace = teacher_trace  # optional dict {"nbv": [], "sweep": [], "local": []} for distillation
        self.grid = ExploreGrid(self.cfg.grid_n, self.cfg.cell_m, origin_xy)
        self.hybrid = None
        if self.cfg.use_hybrid_map:
            _hm = None
            try:
                import hybrid_map as _hm
            except ImportError:
                try:
                    from firmware.core import hybrid_map as _hm
                except ImportError:
                    _hm = None
            if _hm is not None:
                self.hybrid = _hm.AdaptiveHybridMap(_hm.HybridMapConfig(
                    coarse_cell_m=self.cfg.cell_m,
                    sonar_offset_x=self.cfg.sonar_offset_x,
                    sonar_max_m=self.cfg.sonar_max_m,
                    sonar_max_free_m=self.cfg.sonar_max_free_m,
                ))

        self.phase = PHASE_SWEEP
        self.room_id = 1
        self.rooms_completed = 0
        self.overhang_events = 0
        self.bump_events = 0
        self.doorways_crossed = 0

        # Attitude baseline for independent caster-drop / side-overhang guard
        self._pitch_base = 0.0
        self._roll_base = 0.0
        self._att_init = False
        self._last_t = None

        # Sweep state
        self._sweep_accum = 0.0
        self._sweep_target_rad = 2.0 * math.pi + 0.15
        self._sweep_last_yaw = None
        self._sweep_dir = 1.0
        self._sweep_after_room_verify = False
        self._dist_since_sweep = 0.0
        self._last_sweep_t = 0.0
        self._last_bump_t = -10.0
        self._prev_w = 0.0
        self._last_frontier_count = 0
        self._last_xy = None

        # Recovery / obstacle-avoid state
        self._rec_stage = 0          # 0=reverse off hazard, 1=turn away
        self._rec_start_xy = (0.0, 0.0)
        self._rec_start_t = 0.0
        self._rec_turn_accum = 0.0
        self._rec_turn_dir = 1.0
        self._rec_last_yaw = 0.0
        self._rec_is_hazard = False

        # Frontier / doorway navigation state
        self._path = []
        self._target_is_portal = False
        self._doorway_push_start = None
        self._last_plan_t = -10.0
        self._goal_start_t = 0.0
        self._blacklist = {}         # (gx, gy) -> expire_t_s
        self._target_cell = None
        self._last_bump_seq = 0
        self._bounce_seed = 1
        self._verify_sweeps_done = 0

    def status_dict(self):
        d = {
            "phase": self.phase,
            "room_id": self.room_id,
            "rooms_completed": self.rooms_completed,
            "free_cells": self.grid.free_count,
            "occ_cells": self.grid.occ_count,
            "hazard_cells": self.grid.hazard_count,
            "overhang_events": self.overhang_events,
            "bump_events": self.bump_events,
            "doorways_crossed": self.doorways_crossed,
        }
        if self.hybrid is not None:
            hm = self.hybrid.memory_bytes()
            d["wall_count"] = hm["wall_count"]
            d["fine_patches"] = hm["fine_patches"]
            d["tactile_count"] = hm["tactile_count"]
            d["hazard_vecs"] = hm["hazard_count"]
            d["hybrid_bytes"] = hm["total_bytes"]
        if self.policy_model is not None:
            d["policy_name"] = self.policy_model.name
            d["policy_bytes"] = self.policy_model.memory_bytes()
        return d

    def _update_attitude_and_detect_overhang(self, t_s, dt, pitch_deg, roll_deg, pitch_rate_dps,
                                             edge_blocked, stop_reason):
        """Return (is_hazard, reason_str) using hardware edge guard + direct IMU caster-drop/tilt guard."""
        if edge_blocked or stop_reason == 14:
            return True, "edge_guard"
        if pitch_deg is None or roll_deg is None:
            return False, ""
        if not self._att_init:
            self._pitch_base = pitch_deg
            self._roll_base = roll_deg
            self._att_init = True
            return False, ""

        dpitch = pitch_deg - self._pitch_base
        droll = roll_deg - self._roll_base
        # Nose-down caster drop: negative pitch in FRD OR positive nose-down depending on convention.
        # Convention standardized across firmware (attitude_logic.c) & MuJoCo: pitch_deg < 0 = nose down!
        caster_drop = dpitch <= -self.cfg.pitch_dip_deg
        fast_dip = (pitch_rate_dps is not None and pitch_rate_dps <= -self.cfg.pitch_rate_dps
                    and dpitch <= -0.65 * self.cfg.pitch_dip_deg)
        side_overhang = abs(droll) >= self.cfg.roll_tilt_deg
        if caster_drop or fast_dip:
            return True, "caster_drop"
        if side_overhang:
            return True, "side_tilt"

        # Adapt slow floor baseline only when level & quiet (follows gentle floors, never dips!)
        if abs(dpitch) < 2.2 and abs(droll) < 3.0 and (pitch_rate_dps is None or abs(pitch_rate_dps) < 12.0):
            alpha = min(1.0, dt / 2.5)
            self._pitch_base += (pitch_deg - self._pitch_base) * alpha
            self._roll_base += (roll_deg - self._roll_base) * alpha
        return False, ""

    def _enter_recovery(self, t_s, x, y, yaw, is_hazard, reason="", roll_deg=0.0):
        self.phase = PHASE_RECOVER if is_hazard else PHASE_AVOID
        self._rec_is_hazard = is_hazard
        self._rec_start_xy = (x, y)
        self._rec_start_t = t_s
        self._rec_turn_accum = 0.0
        self._rec_last_yaw = yaw
        self._path = []
        self._target_cell = None
        if is_hazard:
            self.overhang_events += 1
            if self.cfg.use_hazard_map:
                if reason == "side_tilt":
                    # Stamp overhang barrier on the dropped wheel's side (left/right of robot)
                    side_yaw = yaw + (-0.5 * math.pi if roll_deg > 0 else 0.5 * math.pi)
                    self.grid.stamp_hazard_arc(
                        x, y, side_yaw,
                        depth_m=self.cfg.hazard_stamp_depth_m,
                        half_w_m=self.cfg.hazard_stamp_half_w,
                    )
                self.grid.stamp_hazard_arc(
                    x, y, yaw,
                    depth_m=self.cfg.hazard_stamp_depth_m,
                    half_w_m=self.cfg.hazard_stamp_half_w,
                )
                if self.hybrid is not None:
                    self.hybrid.observe_hazard_edge(
                        x, y, yaw,
                        depth_m=self.cfg.hazard_stamp_depth_m,
                        half_w_m=self.cfg.hazard_stamp_half_w,
                    )
            self._rec_stage = 0 if self.cfg.active_reverse_recovery else 1
        else:
            self.bump_events += 1
            self._last_bump_t = t_s
            ca, sa = math.cos(yaw), math.sin(yaw)
            self.grid.stamp_obstacle_point(x + 0.14 * ca, y + 0.14 * sa, radius_m=0.08)
            if self.hybrid is not None:
                self.hybrid.observe_tactile(x + 0.11 * ca, y + 0.11 * sa, -ca, -sa, height_band=0)
            self._rec_stage = 0
        self._rec_turn_dir = self.grid.best_escape_turn_sign(x, y, yaw)

    def _start_sweep(self, yaw, verify_room=False, target_rad=None, t_s=None):
        self.phase = PHASE_SWEEP
        self._sweep_accum = 0.0
        self._sweep_target_rad = (2.0 * math.pi + 0.15) if target_rad is None else float(target_rad)
        self._sweep_last_yaw = yaw
        self._sweep_dir = 1.0 if (self.room_id % 2 == 1) else -1.0
        self._sweep_after_room_verify = verify_room
        self._dist_since_sweep = 0.0
        if t_s is not None:
            self._last_sweep_t = t_s
        self._path = []

    def _extract_nbv_features(self, f, x, y, yaw):
        """Extract 10 normalized stock-sensor/map features for one candidate frontier cluster."""
        tx, ty = f["target_xy"]
        dist_m = max(0.08, f["dist_cells"] * self.cfg.cell_m)
        rel_ang = _wrap(math.atan2(ty - y, tx - x) - yaw)
        gx, gy = f["target_cell"]
        g = self.grid
        unk_cnt = 0
        free_cnt = 0
        occ_cnt = 0
        haz_near = 0.0
        # 5x5 coarse neighborhood (~0.30 m x 0.30 m)
        for dy in (-2, -1, 0, 1, 2):
            for dx in (-2, -1, 0, 1, 2):
                c = g.get(gx + dx, gy + dy)
                if c == CELL_UNKNOWN:
                    unk_cnt += 1
                elif c == CELL_FREE:
                    free_cnt += 1
                elif c == CELL_OCC:
                    occ_cnt += 1
                elif c == CELL_HAZARD:
                    haz_near = 1.0
        if haz_near == 0.0 and self.hybrid is not None and self.hybrid.hazards:
            for h in self.hybrid.hazards:
                hd = h.dist_to_point(tx, ty)
                if hd < 1.0:
                    haz_near = max(haz_near, 1.0 - hd)
        corner_jamb = 0.0
        if self.hybrid is not None and self.hybrid.walls:
            if self.hybrid._near_wall_endpoint(tx, ty, 0.28):
                corner_jamb = 1.0
        elif occ_cnt >= 2:
            corner_jamb = 0.5
        pocket = 1.0 if (f["size"] <= 10 and dist_m <= 0.80) else 0.0
        return (
            min(1.0, dist_m / 2.5),
            abs(rel_ang) / math.pi,
            min(1.0, math.sqrt(float(f["size"])) / 6.0),
            unk_cnt / 25.0,
            haz_near,
            corner_jamb,
            free_cnt / 25.0,
            pocket,
            math.cos(rel_ang),
            min(1.0, g.free_count / 450.0),
        )

    def _extract_sweep_features(self, t_s, x, y, sonar_m, just_crossed_doorway):
        """Extract 6 normalized stock-sensor/map features for active perception sweep decisions."""
        g = self.grid
        rx, ry = g.world_to_cell(x, y)
        unk = 0
        tot = 0
        # Ring at ~0.48..0.84 m around robot (12 angular probes)
        for k in range(12):
            a = k * (math.pi / 6.0)
            ca, sa = math.cos(a), math.sin(a)
            for rad in (8, 12):
                tot += 1
                if g.get(rx + int(round(rad * ca)), ry + int(round(rad * sa))) == CELL_UNKNOWN:
                    unk += 1
        s_norm = 1.0 if sonar_m is None else min(1.0, sonar_m / 2.0)
        return (
            min(1.0, self._dist_since_sweep / 2.5),
            unk / float(max(1, tot)),
            min(1.0, self._last_frontier_count / 6.0),
            1.0 if just_crossed_doorway else 0.0,
            s_norm,
            min(1.0, max(0.0, t_s - self._last_sweep_t) / 20.0),
        )

    def _probe_clearance(self, px, py, max_r=0.35):
        if self.hybrid is not None:
            return self.hybrid.local_clearance_m(px, py, max_r=max_r)
        gx, gy = self.grid.world_to_cell(px, py)
        c = self.grid.get(gx, gy)
        return 0.03 if (c == CELL_OCC or c == CELL_HAZARD) else max_r

    def _extract_local_features(self, t_s, x, y, yaw, sonar_m, cautious):
        """Extract 12 normalized local sensor/hybrid-map features for doorway & clutter maneuvering."""
        wx, wy = self._path[0]
        dist_wp = math.hypot(wx - x, wy - y)
        herr = _wrap(math.atan2(wy - y, wx - x) - yaw)
        if len(self._path) >= 2:
            nx, ny = self._path[1]
            nherr = _wrap(math.atan2(ny - y, nx - x) - yaw)
        else:
            nherr = herr
        ca, sa = math.cos(yaw), math.sin(yaw)
        al, ar = yaw + 0.66, yaw - 0.66  # +/-38 deg forward flanks
        l_clr = self._probe_clearance(x + 0.18 * math.cos(al), y + 0.18 * math.sin(al), 0.35)
        r_clr = self._probe_clearance(x + 0.18 * math.cos(ar), y + 0.18 * math.sin(ar), 0.35)
        f_clr = self._probe_clearance(x + 0.17 * ca, y + 0.17 * sa, 0.35)
        s_norm = 1.0 if sonar_m is None else min(1.0, sonar_m / 1.5)
        bump_rec = max(0.0, 1.0 - (t_s - self._last_bump_t) / 3.0)
        return (
            min(1.0, dist_wp / 0.60),
            math.sin(herr),
            math.cos(herr),
            math.sin(nherr),
            s_norm,
            l_clr / 0.35,
            r_clr / 0.35,
            f_clr / 0.35,
            1.0 if cautious else 0.0,
            1.0 if self.phase == PHASE_DOORWAY else 0.0,
            _clamp(self._prev_w / max(0.1, self.cfg.w_turn), -1.0, 1.0),
            bump_rec,
        )

    def _select_frontier(self, t_s, x, y, yaw):
        """Select next frontier target and compute safe collision-/hazard-free path."""
        in_room, portals, blocked, door = self.grid.find_frontiers((x, y), self.cfg)
        # Drop expired blacklist entries
        for k in [c for c, exp in self._blacklist.items() if t_s >= exp]:
            del self._blacklist[k]

        in_room = [f for f in in_room if f["target_cell"] not in self._blacklist]
        portals = [f for f in portals if f["target_cell"] not in self._blacklist]
        self._last_frontier_count = len(in_room) + len(portals)

        use_nbv = self.policy_model is not None and self.policy_model.enable_nbv

        def score_cluster(f):
            if use_nbv:
                feats = self._extract_nbv_features(f, x, y, yaw)
                sc = self.policy_model.score_frontier(feats)
                if self.teacher_trace is not None:
                    self.teacher_trace["nbv"].append((feats, sc))
                return sc
            tx, ty = f["target_xy"]
            dist_m = max(0.08, f["dist_cells"] * self.cfg.cell_m)
            ang = abs(_wrap(math.atan2(ty - y, tx - x) - yaw))
            if self.cfg.policy == "nearest_frontier":
                return -dist_m - 0.12 * ang
            # Information-gain balanced with travel distance & heading alignment
            gain = math.sqrt(float(f["size"]))
            return gain / (dist_m + 0.35) - 0.18 * ang

        if in_room:
            self._verify_sweeps_done = 0
            for f in sorted(in_room, key=score_cluster, reverse=True):
                forbid = door if self.cfg.room_first else None
                path = self.grid.plan_path((x, y), f["target_cell"], blocked, forbid=forbid)
                if path:
                    self._path = path
                    self._target_cell = f["target_cell"]
                    self._target_is_portal = False
                    self._goal_start_t = t_s
                    self.phase = PHASE_FRONTIER
                    return True

        # No reachable in-room frontiers remain!
        if self.cfg.room_first and portals:
            # Verify current room with one quick 360 deg sweep before leaving for the next room
            if self._verify_sweeps_done < self.cfg.room_verify_sweeps and self._dist_since_sweep > 0.25:
                self._verify_sweeps_done += 1
                self._start_sweep(yaw, verify_room=True)
                return True
            for f in sorted(portals, key=score_cluster, reverse=True):
                path = self.grid.plan_path((x, y), f["target_cell"], blocked, forbid=None)
                if path:
                    self._path = path
                    self._target_cell = f["target_cell"]
                    self._target_is_portal = True
                    self._doorway_push_start = None
                    self._goal_start_t = t_s
                    self.rooms_completed += 1
                    self.room_id += 1
                    self.doorways_crossed += 1
                    self._verify_sweeps_done = 0
                    self.phase = PHASE_DOORWAY
                    return True

        # Fallback: try any remaining frontier without doorway filter
        if portals:
            for f in sorted(portals, key=score_cluster, reverse=True):
                path = self.grid.plan_path((x, y), f["target_cell"], blocked, forbid=None)
                if path:
                    self._path = path
                    self._target_cell = f["target_cell"]
                    self._target_is_portal = True
                    self._goal_start_t = t_s
                    self.phase = PHASE_FRONTIER
                    return True

        # Last-resort fallback: if blacklist hid the only remaining frontier, clear blacklist once and retry
        if self._blacklist:
            self._blacklist.clear()
            in_room2, portals2, blocked2, _ = self.grid.find_frontiers((x, y), self.cfg)
            for f in sorted(in_room2 + portals2, key=score_cluster, reverse=True):
                path = self.grid.plan_path((x, y), f["target_cell"], blocked2, forbid=None)
                if path:
                    self._path = path
                    self._target_cell = f["target_cell"]
                    self._target_is_portal = f["is_portal"]
                    self._goal_start_t = t_s
                    self.phase = PHASE_DOORWAY if f["is_portal"] else PHASE_FRONTIER
                    return True

        return False

    def step(self, t_s, x, y, yaw, sonar_m=None, pitch_deg=0.0, roll_deg=0.0, pitch_rate_dps=0.0,
             edge_blocked=False, stop_reason=0, bump_seq=0, bump_kind="", stuck=False, pose_std_m=0.015):
        """Advance exploration by one tick; returns (v_mps, w_rps, status_dict)."""
        dt = 0.05 if self._last_t is None else _clamp(t_s - self._last_t, 0.005, 0.25)
        self._last_t = t_s

        if self._last_xy is not None:
            ds = math.hypot(x - self._last_xy[0], y - self._last_xy[1])
            self._dist_since_sweep += ds
        self._last_xy = (x, y)

        # 1. Check overhang / caster-drop / edge guard FIRST (highest safety priority!)
        is_hazard, haz_reason = self._update_attitude_and_detect_overhang(
            t_s, dt, pitch_deg, roll_deg, pitch_rate_dps, edge_blocked, stop_reason
        )

        # Update map with flat floor under drive wheels (only when NOT tilted/hazard!)
        if not is_hazard:
            self.grid.mark_robot_safe(x, y, radius_m=0.09)
            if self.hybrid is not None:
                self.hybrid.mark_robot_safe(x, y, radius_m=0.09)
        if sonar_m is not None or self.phase in (PHASE_SWEEP, PHASE_FRONTIER, PHASE_DOORWAY):
            self.grid.observe_sonar(x, y, yaw, sonar_m, self.cfg)
            if self.hybrid is not None:
                self.hybrid.observe_sonar(x, y, yaw, sonar_m, pose_std_m=pose_std_m)

        # Detect new static virtual-bumper hit
        static_bump = False
        if bump_seq and bump_seq != self._last_bump_seq:
            self._last_bump_seq = bump_seq
            if str(bump_kind).upper() in ("STATIC", "CONTACT", ""):
                static_bump = True

        # Trigger immediate overhang recovery unless already backing off
        if is_hazard:
            if self.phase != PHASE_RECOVER or self._rec_stage != 0:
                self._enter_recovery(t_s, x, y, yaw, is_hazard=True, reason=haz_reason, roll_deg=roll_deg)

        # 2. Active Overhang / Caster-Drop Recovery (brake first to avoid nose-down reaction torque, then reverse!)
        if self.phase == PHASE_RECOVER:
            elapsed = t_s - self._rec_start_t
            if self._rec_stage == 0:
                if not self.cfg.active_reverse_recovery:
                    return 0.0, 0.0, self.status_dict()
                if elapsed < self.cfg.recover_brake_s:
                    # Crisp zero-brake arrests forward velocity without adding nose-down reverse reaction torque
                    return 0.0, 0.0, self.status_dict()
                backed = math.hypot(x - self._rec_start_xy[0], y - self._rec_start_xy[1])
                level = (abs(pitch_deg - self._pitch_base) < 2.5 and abs(roll_deg - self._roll_base) < 3.5)
                # Fail-safe: if caster is deeply hooked (< -12 deg) and not moving back after 1.5 s, stop safely
                if elapsed > 1.5 and (pitch_deg - self._pitch_base) < -12.0 and backed < 0.03:
                    self.phase = PHASE_FAULT
                    return 0.0, 0.0, self.status_dict()
                if (backed >= self.cfg.recover_backoff_m and level and not edge_blocked) or elapsed >= self.cfg.recover_timeout_s:
                    self._rec_stage = 1
                    self._rec_last_yaw = yaw
                    self._rec_turn_accum = 0.0
                    self._rec_turn_dir = self.grid.best_escape_turn_sign(x, y, yaw)
                    return 0.0, self._rec_turn_dir * self.cfg.w_turn, self.status_dict()
                # Gentle straight reverse (with mild yaw wiggle if dipped on a shallow step)
                w_rec = 0.55 * math.sin(9.0 * elapsed) if (pitch_deg - self._pitch_base) < -4.0 else 0.0
                return -self.cfg.recover_speed_mps, w_rec, self.status_dict()
            # Stage 1: turn away from the stamped hazard barrier
            dyaw = abs(_wrap(yaw - self._rec_last_yaw))
            self._rec_last_yaw = yaw
            self._rec_turn_accum += dyaw
            if self._rec_turn_accum >= self.cfg.recover_turn_rad or elapsed >= self.cfg.recover_timeout_s + 2.5:
                self.phase = PHASE_FRONTIER
                self._last_plan_t = -10.0
                return 0.0, 0.0, self.status_dict()
            return 0.0, self._rec_turn_dir * self.cfg.w_turn, self.status_dict()

        # 3. Reactive obstacle/bump avoidance (closed-loop FP32 escape policy when available, else fixed back+turn)
        if self.phase == PHASE_AVOID:
            elapsed = t_s - self._rec_start_t
            backed = math.hypot(x - self._rec_start_xy[0], y - self._rec_start_xy[1])
            dyaw = abs(_wrap(yaw - self._rec_last_yaw))
            self._rec_last_yaw = yaw
            self._rec_turn_accum += dyaw
            if self.escape_model is not None:
                s_open = sonar_m is None or sonar_m >= 0.42
                if (backed >= 0.18 and s_open and elapsed >= 0.6) or elapsed >= 3.2:
                    self.phase = PHASE_FRONTIER
                    self._last_plan_t = -10.0
                    return 0.0, 0.0, self.status_dict()
                l_clr = self._probe_clearance(x + 0.22 * math.cos(yaw + 1.05), y + 0.22 * math.sin(yaw + 1.05), 0.35)
                r_clr = self._probe_clearance(x + 0.22 * math.cos(yaw - 1.05), y + 0.22 * math.sin(yaw - 1.05), 0.35)
                rear_clr = self._probe_clearance(x - 0.20 * math.cos(yaw), y - 0.20 * math.sin(yaw), 0.35)
                prog_rate = ds / max(0.01, dt) if self._last_xy is not None else 0.0
                s_norm = 1.0 if sonar_m is None else min(1.0, sonar_m / 1.5)
                efeats = (
                    min(1.0, elapsed / 4.0),
                    min(1.0, backed / 0.35),
                    min(1.0, self._rec_turn_accum / 2.4),
                    s_norm,
                    l_clr / 0.35,
                    r_clr / 0.35,
                    rear_clr / 0.35,
                    self._rec_turn_dir,
                    _clamp((pitch_deg - self._pitch_base) / 10.0, -1.0, 1.0),
                    min(1.0, prog_rate / 0.15),
                )
                v_esc, w_esc = self.escape_model.compute_cmd(
                    efeats, v_rev_max=0.14, v_fwd_max=self.cfg.v_cautious, w_max=self.cfg.w_turn
                )
                self._prev_w = w_esc
                return v_esc, w_esc, self.status_dict()
            if self._rec_stage == 0:
                if backed >= 0.12 or elapsed >= 1.2:
                    self._rec_stage = 1
                    self._rec_last_yaw = yaw
                    self._rec_turn_accum = 0.0
                    self._rec_turn_dir = self.grid.best_escape_turn_sign(x, y, yaw)
                    return 0.0, self._rec_turn_dir * self.cfg.w_turn, self.status_dict()
                return -0.11, 0.0, self.status_dict()
            if self._rec_turn_accum >= 1.25 or elapsed >= 3.0:
                self.phase = PHASE_FRONTIER
                self._last_plan_t = -10.0
                return 0.0, 0.0, self.status_dict()
            return 0.0, self._rec_turn_dir * self.cfg.w_turn, self.status_dict()

        if static_bump or stuck:
            if self._target_cell is not None:
                self._blacklist[self._target_cell] = t_s + 12.0
            self._enter_recovery(t_s, x, y, yaw, is_hazard=False)
            return -0.11, 0.0, self.status_dict()

        # 4. Random-bounce baseline policy (for MuJoCo ablation comparison only)
        if self.cfg.policy == "random_bounce":
            if sonar_m is not None and sonar_m < self.cfg.sonar_stop_m:
                self._bounce_seed = (self._bounce_seed * 1103515245 + 12345) & 0x7FFFFFFF
                self._rec_turn_dir = 1.0 if (self._bounce_seed & 1) else -1.0
                self._enter_recovery(t_s, x, y, yaw, is_hazard=False)
                return -0.10, 0.0, self.status_dict()
            return self.cfg.v_cruise, 0.0, self.status_dict()

        # 5. Perception sweep (initial 360 deg, room-entry, or policy-selected partial/full sweep)
        if self.phase == PHASE_SWEEP:
            if self._sweep_last_yaw is None:
                self._sweep_last_yaw = yaw
            self._sweep_accum += abs(_wrap(yaw - self._sweep_last_yaw))
            self._sweep_last_yaw = yaw
            if self._sweep_accum >= self._sweep_target_rad:
                self.phase = PHASE_FRONTIER
                self._last_plan_t = -10.0
                self._last_sweep_t = t_s
                return 0.0, 0.0, self.status_dict()
            w_sw = self._sweep_dir * self.cfg.w_sweep
            self._prev_w = w_sw
            return 0.0, w_sw, self.status_dict()

        if self.phase in (PHASE_DONE, PHASE_FAULT):
            return 0.0, 0.0, self.status_dict()

        # 6. Close sonar obstacle check before driving forward
        if sonar_m is not None and sonar_m < self.cfg.sonar_stop_m:
            ca, sa = math.cos(yaw), math.sin(yaw)
            self.grid.stamp_obstacle_point(x + (sonar_m + 0.06) * ca, y + (sonar_m + 0.06) * sa, radius_m=0.06)
            if self._target_cell is not None:
                self._blacklist[self._target_cell] = t_s + 8.0
            self._enter_recovery(t_s, x, y, yaw, is_hazard=False)
            return -0.10, 0.0, self.status_dict()

        # Active perception sweep check (policy-driven partial/full sweep or classical distance-based 360 sweep)
        if self.phase == PHASE_FRONTIER:
            if self.policy_model is not None and self.policy_model.enable_sweep:
                if (t_s - self._last_sweep_t) >= 3.5 and self._dist_since_sweep >= 0.45:
                    sf = self._extract_sweep_features(t_s, x, y, sonar_m, False)
                    do_sw, arc_rad = self.policy_model.decide_sweep(sf)
                    if self.teacher_trace is not None:
                        self.teacher_trace["sweep"].append((sf, self.policy_model.sweep.forward(sf)))
                    if do_sw:
                        self._start_sweep(yaw, verify_room=False, target_rad=arc_rad, t_s=t_s)
                        w_sw = self._sweep_dir * self.cfg.w_sweep
                        self._prev_w = w_sw
                        return 0.0, w_sw, self.status_dict()
            elif self._dist_since_sweep >= self.cfg.periodic_sweep_dist_m:
                self._start_sweep(yaw, verify_room=False, t_s=t_s)
                w_sw = self._sweep_dir * self.cfg.w_sweep
                self._prev_w = w_sw
                return 0.0, w_sw, self.status_dict()

        # 7. Replan frontier path when empty, stalled, or periodic refresh
        stalled_goal = self._target_cell is not None and (t_s - self._goal_start_t) > self.cfg.goal_stall_s
        if stalled_goal:
            self._blacklist[self._target_cell] = t_s + 14.0
            self._path = []
            self._target_cell = None

        need_plan = (not self._path) or (t_s - self._last_plan_t >= self.cfg.replan_period_s and self.phase != PHASE_DOORWAY)
        if need_plan:
            self._last_plan_t = t_s
            if not self._select_frontier(t_s, x, y, yaw):
                self.rooms_completed = max(self.rooms_completed, self.room_id)
                self.phase = PHASE_DONE
                return 0.0, 0.0, self.status_dict()
            if self.phase == PHASE_SWEEP:
                return 0.0, self._sweep_dir * self.cfg.w_sweep, self.status_dict()

        # 8. Pure-pursuit / waypoint tracking with cautious overhang-safe speed modulation
        while self._path and math.hypot(self._path[0][0] - x, self._path[0][1] - y) <= self.cfg.goal_reach_m:
            self._path.pop(0)

        if not self._path:
            if self._target_is_portal:
                # Just crossed a doorway into a new room: do entry sweep (arc selectable by SweepTriggerFP32!)
                self._target_is_portal = False
                arc_rad = None
                if self.policy_model is not None and self.policy_model.enable_sweep:
                    sf = self._extract_sweep_features(t_s, x, y, sonar_m, True)
                    _, arc_rad = self.policy_model.decide_sweep(sf)
                    if self.teacher_trace is not None:
                        self.teacher_trace["sweep"].append((sf, self.policy_model.sweep.forward(sf)))
                self._start_sweep(yaw, verify_room=False, target_rad=arc_rad, t_s=t_s)
                w_sw = self._sweep_dir * self.cfg.w_sweep
                self._prev_w = w_sw
                return 0.0, w_sw, self.status_dict()
            self._last_plan_t = -10.0
            return 0.0, 0.0, self.status_dict()

        wx, wy = self._path[0]
        dist_wp = math.hypot(wx - x, wy - y)
        heading_err = _wrap(math.atan2(wy - y, wx - x) - yaw)

        # Choose cautious speed near unknown floor / known hazards / close obstacles / fine-detail clutter
        haz_r = self.cfg.hazard_inflate_cells if self.cfg.use_hazard_map else 0
        cautious = self.grid.is_near_hazard_or_unknown(x, y, yaw, lookahead_m=0.36, haz_r=haz_r)
        if not cautious and self.hybrid is not None:
            ca, sa = math.cos(yaw), math.sin(yaw)
            if self.hybrid.local_clearance_m(x + 0.14 * ca, y + 0.14 * sa, max_r=0.20) < 0.13:
                cautious = True
        v_cap = self.cfg.v_cautious if cautious else self.cfg.v_cruise
        if sonar_m is not None and sonar_m < self.cfg.sonar_slow_m:
            v_cap = min(v_cap, self.cfg.v_cautious * 0.75)

        # Optional learned FP32 local doorway/clutter controller strictly bounded inside [0, v_cap] safety shield!
        if self.policy_model is not None and self.policy_model.enable_local:
            lf = self._extract_local_features(t_s, x, y, yaw, sonar_m, cautious)
            v, w = self.policy_model.compute_local_cmd(lf, v_cap, self.cfg.w_turn)
            if self.teacher_trace is not None:
                self.teacher_trace["local"].append((lf, self.policy_model.local.forward(lf)))
            # Hard heading safety gate: if facing nearly opposite (> 95 deg), rotate in place safely
            if abs(heading_err) > 1.65:
                v = 0.0
            self._prev_w = w
            return v, w, self.status_dict()

        # Turn in place first if heading error is large (keeps caster & sonar pointed forward!)
        if abs(heading_err) > 0.42:
            w = _clamp(2.2 * heading_err, -self.cfg.w_turn, self.cfg.w_turn)
            if abs(w) < 0.45:
                w = 0.45 if w >= 0 else -0.45
            self._prev_w = w
            return 0.0, w, self.status_dict()

        v = min(v_cap, 0.65 * dist_wp + 0.05) * max(0.2, math.cos(heading_err))
        w = _clamp(2.0 * heading_err, -self.cfg.w_turn, self.cfg.w_turn)
        self._prev_w = w
        return v, w, self.status_dict()
