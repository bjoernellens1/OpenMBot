"""A* on the inflated grid with line-of-sight smoothing."""

import heapq
import math
from collections import deque

import numpy as np

_STEPS = [(-1, -1), (-1, 0), (-1, 1), (0, -1), (0, 1), (1, -1), (1, 0), (1, 1)]


def nearest_free(grid, cell, limit_m=0.6):
    """Closest unblocked cell to `cell` by breadth-first search, or None."""
    if grid.inside(*cell) and not grid.inflated[cell]:
        return cell
    seen = {cell}
    queue = deque([cell])
    limit = int(limit_m / grid.res)
    while queue:
        iy, ix = queue.popleft()
        for dy, dx in _STEPS:
            n = (iy + dy, ix + dx)
            if n in seen or max(abs(n[0] - cell[0]), abs(n[1] - cell[1])) > limit:
                continue
            seen.add(n)
            if grid.inside(*n) and not grid.inflated[n]:
                return n
            queue.append(n)
    return None


def line_free(grid, a, b):
    n = max(abs(b[0] - a[0]), abs(b[1] - a[1]), 1)
    for i in range(n + 1):
        iy = round(a[0] + (b[0] - a[0]) * i / n)
        ix = round(a[1] + (b[1] - a[1]) * i / n)
        if not grid.inside(iy, ix) or grid.inflated[iy, ix]:
            return False
    return True


def plan(grid, start_xy, goal_xy, soft_cost=3.0, goal_tolerance_m=0.15):
    """Return a list of (x, y) waypoints from start to goal, or None when no route exists.

    A start inside the inflation (an obstacle seen late) is escaped through the nearest free cell. A blocked goal is moved to
    the nearest free cell only if that is within `goal_tolerance_m`; otherwise there is no plan.
    """
    s = nearest_free(grid, grid.cell(*start_xy), 0.5)
    g_raw = grid.cell(*goal_xy)
    g = nearest_free(grid, g_raw, goal_tolerance_m)
    if s is None or g is None:
        return None
    cost = np.where(grid.near, 1.0 + soft_cost, 1.0)
    best = {s: 0.0}
    came = {}
    heap = [(0.0, s)]
    done = set()
    while heap:
        _, cur = heapq.heappop(heap)
        if cur in done:
            continue
        if cur == g:
            break
        done.add(cur)
        for dy, dx in _STEPS:
            n = (cur[0] + dy, cur[1] + dx)
            if not grid.inside(*n) or grid.inflated[n] or n in done:
                continue
            if dy and dx and (grid.inflated[cur[0] + dy, cur[1]] or grid.inflated[cur[0], cur[1] + dx]):
                continue                                           # no corner cutting
            c = best[cur] + math.hypot(dy, dx) * cost[n]
            if c < best.get(n, math.inf):
                best[n] = c
                came[n] = cur
                heapq.heappush(heap, (c + math.hypot(n[0] - g[0], n[1] - g[1]), n))
    if g not in best:
        return None
    cells = [g]
    while cells[-1] != s:
        cells.append(came[cells[-1]])
    cells.reverse()
    # greedy line-of-sight shortcuts
    out = [cells[0]]
    i = 0
    while i < len(cells) - 1:
        j = len(cells) - 1
        while j > i + 1 and not line_free(grid, cells[i], cells[j]):
            j -= 1
        out.append(cells[j])
        i = j
    points = [grid.centre(*c) for c in out]
    points[0] = tuple(start_xy)
    if g == g_raw:
        points[-1] = tuple(goal_xy)
    return points


def path_blocked(grid, points, skip_m=0.3):
    """True when the path ahead crosses an inflated cell. Cells within `skip_m` of the path start are ignored so a robot
    that is already inside an obstacle's inflation can still leave it."""
    x0, y0 = points[0]
    for a, b in zip(points, points[1:]):
        n = max(2, int(math.hypot(b[0] - a[0], b[1] - a[1]) / (0.5 * grid.res)))
        for i in range(n + 1):
            x, y = a[0] + (b[0] - a[0]) * i / n, a[1] + (b[1] - a[1]) * i / n
            if math.hypot(x - x0, y - y0) <= skip_m:
                continue
            iy, ix = grid.cell(x, y)
            if not grid.inside(iy, ix) or grid.inflated[iy, ix]:
                return True
    return False
