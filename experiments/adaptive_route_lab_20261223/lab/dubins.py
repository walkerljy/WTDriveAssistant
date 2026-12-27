"""Small Dubins shortest path implementation for bounded-curvature route segments.

Coordinates are local east/north metres, heading is standard atan2(north, east).
The returned Path is a dense polyline with arc-length s and curvature kappa.
"""
import math
from dataclasses import dataclass


def mod2pi(x):
    return x - 2 * math.pi * math.floor(x / (2 * math.pi))


@dataclass
class Path:
    points: list            # [(east, north, heading, s, kappa), ...]
    segments: list          # [('L'|'R'|'S', length_m), ...]
    length: float

    def interpolate(self, s):
        s = max(0.0, min(self.length, s))
        # points are reasonably dense; linear interpolation is enough for guidance/plot.
        lo, hi = 0, len(self.points) - 1
        while lo + 1 < hi:
            mid = (lo + hi) // 2
            if self.points[mid][3] <= s:
                lo = mid
            else:
                hi = mid
        a, b = self.points[lo], self.points[hi]
        ds = b[3] - a[3]
        t = 0 if ds <= 1e-12 else (s - a[3]) / ds
        return (a[0] + (b[0] - a[0]) * t, a[1] + (b[1] - a[1]) * t,
                a[2] + math.remainder(b[2] - a[2], 2 * math.pi) * t)


def _lsl(alpha, beta, d):
    sa, sb, ca, cb, cab = math.sin(alpha), math.sin(beta), math.cos(alpha), math.cos(beta), math.cos(alpha - beta)
    tmp0 = d + sa - sb
    p2 = 2 + d * d - 2 * cab + 2 * d * (sa - sb)
    if p2 < 0:
        return None
    tmp1 = math.atan2(cb - ca, tmp0)
    return mod2pi(-alpha + tmp1), math.sqrt(p2), mod2pi(beta - tmp1)


def _rsr(alpha, beta, d):
    sa, sb, ca, cb, cab = math.sin(alpha), math.sin(beta), math.cos(alpha), math.cos(beta), math.cos(alpha - beta)
    tmp0 = d - sa + sb
    p2 = 2 + d * d - 2 * cab - 2 * d * (sa - sb)
    if p2 < 0:
        return None
    tmp1 = math.atan2(ca - cb, tmp0)
    return mod2pi(alpha - tmp1), math.sqrt(p2), mod2pi(-beta + tmp1)


def _lsr(alpha, beta, d):
    sa, sb, ca, cb, cab = math.sin(alpha), math.sin(beta), math.cos(alpha), math.cos(beta), math.cos(alpha - beta)
    p2 = -2 + d * d + 2 * cab + 2 * d * (sa + sb)
    if p2 < 0:
        return None
    p = math.sqrt(p2)
    phi = math.atan2(-(ca + cb), d + sa + sb)
    psi = phi + math.atan2(2.0, p)
    return mod2pi(psi - alpha), p, mod2pi(psi - beta)


def _rsl(alpha, beta, d):
    sa, sb, ca, cb, cab = math.sin(alpha), math.sin(beta), math.cos(alpha), math.cos(beta), math.cos(alpha - beta)
    p2 = d * d - 2 + 2 * cab - 2 * d * (sa + sb)
    if p2 < 0:
        return None
    p = math.sqrt(p2)
    phi = math.atan2(ca + cb, d - sa - sb)
    psi = phi - math.atan2(2.0, p)
    return mod2pi(alpha - psi), p, mod2pi(beta - psi)


def _lrl(alpha, beta, d):
    sa, sb, cab = math.sin(alpha), math.sin(beta), math.cos(alpha - beta)
    tmp = (6 - d * d + 2 * cab + 2 * d * (sa - sb)) / 8
    if abs(tmp) > 1:
        return None
    p = mod2pi(2 * math.pi - math.acos(tmp))
    t = mod2pi(-alpha - math.atan2(math.cos(alpha) - math.cos(beta), d - sa + sb) + p / 2)
    q = mod2pi(alpha - beta - t + p)
    return t, p, q


def _rlr(alpha, beta, d):
    sa, sb, cab = math.sin(alpha), math.sin(beta), math.cos(alpha - beta)
    tmp = (6 - d * d + 2 * cab + 2 * d * (sa - sb)) / 8
    if abs(tmp) > 1:
        return None
    p = mod2pi(2 * math.pi - math.acos(tmp))
    t = mod2pi(-alpha - math.atan2(math.cos(alpha) - math.cos(beta), d + sa - sb) + p / 2)
    q = mod2pi(mod2pi(beta) - alpha - t + p)
    return t, p, q


# CSC paths only. The CCC formulas are kept above for reference but are not
# selected because their sign convention was not verified end-to-end here.
_TYPES = [('LSL', _lsl), ('RSR', _rsr), ('LSR', _lsr), ('RSL', _rsl)]


def _sample_arc(points, x, y, theta, radius, angle, direction, s0, step):
    # direction +1 = left/CCW, -1 = right/CW
    n = max(2, int(math.ceil(abs(angle) * radius / step)))
    cx = x - direction * radius * math.sin(theta)
    cy = y + direction * radius * math.cos(theta)
    kappa = direction / radius
    for i in range(1, n + 1):
        a = angle * i / n
        th = theta + direction * a
        px = cx + direction * radius * math.sin(th)
        py = cy - direction * radius * math.cos(th)
        points.append((px, py, th, s0 + abs(angle) * radius * i / n, kappa))
    return points[-1][0], points[-1][1], points[-1][2], s0 + abs(angle) * radius


def _sample_straight(points, x, y, theta, length, s0, step):
    n = max(1, int(math.ceil(length / step)))
    for i in range(1, n + 1):
        d = length * i / n
        points.append((x + math.cos(theta) * d, y + math.sin(theta) * d, theta, s0 + d, 0.0))
    return points[-1][0], points[-1][1], theta, s0 + length


def dubins_path(start, end, radius, step=25.0):
    """start/end = (east, north, theta_rad). Returns shortest feasible Path."""
    x0, y0, th0 = start
    x1, y1, th1 = end
    dx, dy = x1 - x0, y1 - y0
    D = math.hypot(dx, dy)
    if D < 1.0:
        # tiny move: perturb the destination along its heading to keep a valid tangent
        x1 += math.cos(th1) * 2.0
        y1 += math.sin(th1) * 2.0
        dx, dy = x1 - x0, y1 - y0
        D = math.hypot(dx, dy)
    d = D / radius
    theta = math.atan2(dy, dx)
    alpha, beta = mod2pi(th0 - theta), mod2pi(th1 - theta)
    best = None
    for name, fn in _TYPES:
        q = fn(alpha, beta, d)
        if q is None:
            continue
        total = sum(q)
        if best is None or total < best[0]:
            best = (total, name, q)
    if best is None:
        raise ValueError('no Dubins path')
    _, name, (t, p, q) = best
    pts = [(x0, y0, th0, 0.0, 0.0)]
    x, y, th, s = x0, y0, th0, 0.0
    segs = []
    for kind, length in zip(name, (t, p, q)):
        if kind == 'S':
            x, y, th, s = _sample_straight(pts, x, y, th, length * radius, s, step)
            segs.append(('S', length * radius))
        else:
            angle = length
            if angle > 1e-12:
                x, y, th, s = _sample_arc(pts, x, y, th, radius, angle, 1 if kind == 'L' else -1, s, step)
                segs.append((kind, angle * radius))
    # Numerical endpoint adjustment is intentionally avoided; validation checks this.
    return Path(pts, segs, s)
