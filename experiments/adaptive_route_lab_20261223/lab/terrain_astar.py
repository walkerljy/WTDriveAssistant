"""Terrain-cost A* lateral valley routing for the adaptive-route lab.

Coarse-grid A* uses terrain height as a cost multiplier (high ridges expensive,
valley floors cheap).  The resulting polyline is Chaikin-smoothed and resampled
to the planner's 50 m point spacing.  Vertical altitude/speed planning stays in
planner._altitude_profile/_speed_profile.
"""
import heapq
import math

import numpy as np


class AStarPath:
    def __init__(self, points):
        self.points = points
        self.length = points[-1][3] if points else 0.0


def _wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


def _chaikin(poly, iterations=3):
    pts = [np.asarray(p, dtype=float) for p in poly]
    for _ in range(iterations):
        if len(pts) < 3:
            break
        out = [pts[0]]
        for a, b in zip(pts[:-1], pts[1:]):
            out.append(0.75 * a + 0.25 * b)
            out.append(0.25 * a + 0.75 * b)
        out.append(pts[-1])
        # drop near-duplicates created by the corner cutting
        clean = [out[0]]
        for p in out[1:]:
            if np.linalg.norm(p - clean[-1]) > 1.0:
                clean.append(p)
        pts = clean
    return pts


def _resample(poly, step_m):
    seg = [0.0]
    for a, b in zip(poly[:-1], poly[1:]):
        seg.append(seg[-1] + float(np.linalg.norm(b - a)))
    total = seg[-1]
    if total <= 0:
        return poly
    n = max(1, int(round(total / step_m)))
    out = []
    j = 0
    for k in range(n + 1):
        s = total * k / n
        while j < len(seg) - 2 and seg[j + 1] < s:
            j += 1
        d = max(1e-9, seg[j + 1] - seg[j])
        w = min(1.0, max(0.0, (s - seg[j]) / d))
        out.append(poly[j] * (1 - w) + poly[j + 1] * w)
    return out


def terrain_route(terrain, bounds, start_pose, end_pose, *, cell_m=4096.0,
                  height_weight=4.0, step_m=50.0, smooth_iterations=3):
    """A* path from (east,north,heading_std) to same; returns AStarPath or raises."""
    (lo, hi) = bounds
    se, sn, sth = start_pose
    ee, en, eth = end_pose
    nx = max(3, int(round((hi[0] - lo[0]) / cell_m)) + 1)
    ny = max(3, int(round((hi[1] - lo[1]) / cell_m)) + 1)
    xs = np.linspace(lo[0], hi[0], nx)
    ys = np.linspace(lo[1], hi[1], ny)
    zmin = max(float(terrain.height_min),
               float(terrain.water_level) if terrain.water_level is not None else -1e9)
    zmax = float(terrain.height_min + terrain.height_range)
    zr = max(1.0, zmax - zmin)
    zg = np.zeros((ny, nx), dtype=float)
    for j in range(ny):
        for i in range(nx):
            z = terrain.at(float(xs[i]), float(ys[j]))
            zg[j, i] = z if z is not None else zmax + 500.0
    norm = np.clip((zg - zmin) / zr, 0.0, 1.5)
    factor = 1.0 + height_weight * norm ** 2

    def nearest(e, n):
        i = int(np.argmin(np.abs(xs - e)))
        j = int(np.argmin(np.abs(ys - n)))
        return i, j

    si, sj = nearest(se, sn)
    ei, ej = nearest(ee, en)
    start = (sj, si)
    goal = (ej, ei)
    # 8-neighbour A* (edge cost = distance * terrain height factor).
    dirs = [(-1, 0, 1.0), (1, 0, 1.0), (0, -1, 1.0), (0, 1, 1.0),
            (-1, -1, math.sqrt(2)), (-1, 1, math.sqrt(2)),
            (1, -1, math.sqrt(2)), (1, 1, math.sqrt(2))]
    gscore = {start: 0.0}
    came = {}
    heap = [(0.0, start)]
    closed = set()
    while heap:
        _, cur = heapq.heappop(heap)
        if cur in closed:
            continue
        closed.add(cur)
        if cur == goal:
            break
        cj, ci = cur
        for dj, di, mult in dirs:
            nj, ni = cj + dj, ci + di
            if not (0 <= nj < ny and 0 <= ni < nx):
                continue
            nxt = (nj, ni)
            if nxt in closed:
                continue
            step = cell_m * mult * float(factor[nj, ni])
            ng = gscore[cur] + step
            if ng < gscore.get(nxt, float('inf')):
                gscore[nxt] = ng
                came[nxt] = cur
                h = math.hypot(xs[ni] - ee, ys[nj] - en)
                heapq.heappush(heap, (ng + h, nxt))
    if goal not in came and goal != start:
        raise RuntimeError('terrain A* found no path')
    cells = [goal]
    while cells[-1] != start:
        cells.append(came[cells[-1]])
    cells.reverse()
    poly = [(se, sn)]
    for j, i in cells:
        p = (float(xs[i]), float(ys[j]))
        if math.hypot(p[0] - poly[-1][0], p[1] - poly[-1][1]) > 250.0:
            poly.append(p)
    poly.append((ee, en))
    poly = _chaikin([(p[0], p[1]) for p in poly], iterations=smooth_iterations)
    poly = _resample(poly, step_m)
    # headings from smoothed geometry; exact endpoints keep requested headings.
    n = len(poly)
    th = []
    for i in range(n):
        if i == 0:
            th.append(sth)
        elif i == n - 1:
            th.append(eth)
        else:
            de = poly[i + 1][0] - poly[i - 1][0]
            dn = poly[i + 1][1] - poly[i - 1][1]
            th.append(math.atan2(dn, de))
    # smooth tangent heading a bit to avoid curvature spikes from resampling
    for _ in range(2):
        th = [th[0]] + [_wrap((th[i - 1] + 2 * th[i] + th[i + 1]) / 4.0)
                        for i in range(1, n - 1)] + [th[-1]]
    points = []
    s = 0.0
    for i in range(n):
        if i:
            s += math.hypot(poly[i][0] - poly[i - 1][0], poly[i][1] - poly[i - 1][1])
        if i == 0 or i == n - 1:
            kappa = 0.0
        else:
            ds = max(1.0, math.hypot(poly[i + 1][0] - poly[i - 1][0],
                                      poly[i + 1][1] - poly[i - 1][1]) / 2.0)
            kappa = _wrap(th[i + 1] - th[i - 1]) / (2.0 * ds)
        points.append((float(poly[i][0]), float(poly[i][1]), float(th[i]), float(s), float(kappa)))
    return AStarPath(points)
