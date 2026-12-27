"""Prototype of the user's explicit route-construction procedure.

This module is deliberately separate from the old RoutePlanner/energy model.
It reports every gate explicitly and never replaces a failed gate with a
fallback line.  Units: east/north/altitude metres, headings compass degrees,
IAS km/h.  The first three stages (start/goal/direct+recursive ray) are
implemented; energy scheduling is an approximate estimator only.
"""
from dataclasses import dataclass, asdict
import bisect
import math

from .energy_model import MODEL, drag_accel, thrust_accel
from .terrain import Terrain


@dataclass
class UserConfig:
    ground_start_agl: float = 200.0
    air_lookahead_m: float = 500.0
    bomb_scan_radius_m: float = 5000.0
    bomb_scan_step_deg: float = 5.0
    bomb_height_band_m: float = 100.0
    bomb_half_along_m: float = 2500.0
    bomb_half_cross_m: float = 2000.0
    bomb_clearance_m: float = 100.0
    touchdown_offset_m: float = 400.0
    glide_angle_deg: float = 10.0
    glide_min_back_m: float = 2000.0
    glide_screen_drop_m: float = 100.0
    glide_screen_radius_m: float = 2000.0
    glide_cone_deg: float = 60.0
    glide_cone_step_deg: float = 5.0
    turn_radius_m: float = 2000.0
    climb_angle_deg: float = 8.0
    max_climb_cap_deg: float = 8.0
    clearance_m: float = 100.0
    descend_limit_deg: float = 10.0
    recurse_step_m: float = 2000.0
    recurse_fan_deg: float = 90.0
    recurse_step_deg: float = 20.0
    recurse_depth: int = 5
    segment_m: float = 200.0
    energy_throttle_pct: float = 96.0
    cruise_ias_limit_kmh: float = 800.0
    bomb_ias_limit_kmh: float = 600.0
    max_nodes: int = 100000


def _terrain_at(terrain, e, n):
    return terrain.at(e, n)


def _path_min_clearance(terrain, e0, n0, z0, e1, n1, z1, step=200.0, half_width=0.0):
    """Minimum H - terrain along a straight 3-D line; None outside coverage."""
    length = math.hypot(e1 - e0, n1 - n0)
    n = max(1, int(math.ceil(length / step)))
    bearing = math.atan2(e1 - e0, n1 - n0)
    rx, ry = math.cos(bearing), -math.sin(bearing)
    worst = (math.inf, 0.0, None)
    for k in range(n + 1):
        f = k / n
        e, no, z = e0 + (e1 - e0) * f, n0 + (n1 - n0) * f, z0 + (z1 - z0) * f
        for side in (-half_width, 0.0, half_width) if half_width else (0.0,):
            t = _terrain_at(terrain, e + side * rx, no + side * ry)
            if t is None:
                return None
            clr = z - t
            if clr < worst[0]:
                worst = (clr, f * length, side)
    return worst


def start_point(terrain, scenario, mode='ground', air=None, cfg=UserConfig()):
    """Ground: runway far end + configurable AGL; air: forward lookahead."""
    if mode == 'ground':
        af = next(a for a in scenario['airfields'] if a['name'] == scenario['ground_airfield'])
        h = math.radians(af['heading_deg'])
        east = af['center'][0] + math.sin(h) * af['length'] / 2.0
        north = af['center'][1] + math.cos(h) * af['length'] / 2.0
        return dict(east=east, north=north, altitude=af['elevation'] + cfg.ground_start_agl,
                    heading_deg=af['heading_deg'], source='runway_far_end', agl=cfg.ground_start_agl)
    if air is None:
        air = scenario['air_start']
    h = math.radians(air['heading_deg'])
    east = air['east'] + math.sin(h) * cfg.air_lookahead_m
    north = air['north'] + math.cos(h) * cfg.air_lookahead_m
    # At the air start the look-ahead point is horizontal; a flight-path
    # component is not in the provided pose, so do not invent a climb here.
    return dict(east=east, north=north, altitude=air['altitude'],
                heading_deg=air['heading_deg'], source='air_forward_500m')


def _ray_bearing_to(e, n, te, tn):
    return math.degrees(math.atan2(te - e, tn - n)) % 360.0


def _rect_max(terrain, target, bearing, cfg):
    h = math.radians(bearing)
    dx, dy = math.sin(h), math.cos(h)
    rx, ry = math.cos(h), -math.sin(h)
    vals = []
    for a in range(-int(cfg.bomb_half_along_m), int(cfg.bomb_half_along_m) + 1, 250):
        for c in range(-int(cfg.bomb_half_cross_m), int(cfg.bomb_half_cross_m) + 1, 250):
            t = terrain.at(target['east'] + dx * a + rx * c, target['north'] + dy * a + ry * c)
            if t is None:
                return None
            vals.append(t)
    return max(vals)


def bombing_goal(terrain, start, target, cfg=UserConfig()):
    """Scan heading rays, reject max-height > minimum+100 m, nearest heading."""
    cand = []
    step = cfg.bomb_scan_step_deg
    k_count = int(round(360.0 / step))
    for k in range(k_count):
        b = (k * step) % 360.0
        dx, dy = math.sin(math.radians(b)), math.cos(math.radians(b))
        # Bearing from target toward the entry point; approach direction is b+180.
        ray = _path_min_clearance(terrain, target['east'], target['north'], 0.0,
                                  target['east'] + dx * cfg.bomb_scan_radius_m,
                                  target['north'] + dy * cfg.bomb_scan_radius_m, 0.0,
                                  step=250.0)
        if ray is None:
            continue
        # terrain max along ray: terrain = z_line - clearance; z_line=0 → max=-min
        max_h = -ray[0]
        nearest = _ray_bearing_to(start['east'], start['north'], target['east'], target['north'])
        diff = abs((b - nearest + 180.0) % 360.0 - 180.0)
        cand.append(dict(bearing_outward=b, max_terrain_m=max_h, angular_distance_deg=diff))
    if not cand:
        raise RuntimeError('bomb scan: no in-bounds heading')
    m = min(c['max_terrain_m'] for c in cand)
    eligible = [c for c in cand if c['max_terrain_m'] <= m + cfg.bomb_height_band_m]
    # Choose outward bearing closest to the target→start bearing: this places
    # the bomb entry on the start side while respecting the height band.
    chosen = min(eligible, key=lambda c: c['angular_distance_deg'])
    b = chosen['bearing_outward']
    dx, dy = math.sin(math.radians(b)), math.cos(math.radians(b))
    alt_rect = _rect_max(terrain, target, b, cfg)
    if alt_rect is None:
        raise RuntimeError('bomb scan: rectangle leaves terrain coverage')
    entry = dict(east=target['east'] + dx * cfg.bomb_scan_radius_m,
                 north=target['north'] + dy * cfg.bomb_scan_radius_m,
                 altitude=alt_rect + cfg.bomb_clearance_m,
                 heading_deg=(b + 180.0) % 360.0)
    return dict(entry=entry, target=target, outward_bearing_deg=b,
                approach_bearing_deg=(b + 180.0) % 360.0,
                max_terrain_5km_ray_m=chosen['max_terrain_m'],
                eligible_band_m=[m, m + cfg.bomb_height_band_m],
                candidate_count=len(cand), eligible_count=len(eligible),
                rectangle_max_m=alt_rect, altitude=entry['altitude'])


def _back_dir(landing_heading_deg):
    h = math.radians(landing_heading_deg + 180.0)
    return math.sin(h), math.cos(h)


def _glide_point(touchdown, landing_heading_deg, back_m, angle_deg):
    dx, dy = _back_dir(landing_heading_deg)
    z = touchdown['elevation'] + back_m * math.tan(math.radians(angle_deg))
    return touchdown['east'] + dx * back_m, touchdown['north'] + dy * back_m, z


def return_goal(terrain, start, scenario, cfg=UserConfig()):
    """Choose nearest runway end, then extend a 10 deg backward glide path."""
    aps = []
    for af in scenario['airfields']:
        ax = math.radians(af['heading_deg'])
        for reverse in (False, True):
            heading = (af['heading_deg'] + (180.0 if reverse else 0.0)) % 360.0
            if reverse:
                th_e = af['center'][0] + math.sin(ax) * af['length'] / 2.0
                th_n = af['center'][1] + math.cos(ax) * af['length'] / 2.0
            else:
                th_e = af['center'][0] - math.sin(ax) * af['length'] / 2.0
                th_n = af['center'][1] - math.cos(ax) * af['length'] / 2.0
            dist = math.hypot(th_e - start['east'], th_n - start['north'])
            aps.append((dist, af, reverse, heading, th_e, th_n))
    if not aps:
        raise RuntimeError('return: no airfield')
    aps.sort(key=lambda q: q[0])
    _, af, reverse, heading, th_e, th_n = aps[0]
    lh = math.radians(heading)
    td = dict(east=th_e + math.sin(lh) * cfg.touchdown_offset_m,
              north=th_n + math.cos(lh) * cfg.touchdown_offset_m,
              elevation=af['elevation'], heading_deg=heading)
    back_m = cfg.glide_min_back_m
    trace = []
    e, n, z = _glide_point(td, heading, back_m, cfg.glide_angle_deg)
    while back_m <= 60000.0:
        disk = terrain.max_in_window(e, n, cfg.glide_screen_radius_m, stride=4)
        min_clear = None if disk is None else z - cfg.glide_screen_drop_m - disk
        trace.append(dict(back_m=back_m, east=e, north=n, altitude=z,
                          disk_clearance=min_clear))
        if min_clear is None or min_clear >= 0.0:
            return dict(epoint=dict(east=e, north=n, altitude=z, heading_deg=heading),
                        touchdown=td, airfield=af['name'], reverse=reverse,
                        landing_heading_deg=heading, back_m=back_m, trace=trace,
                        issue='terrain window outside grid' if min_clear is None else None)
        # Scan a backward 60-degree cone at horizontal 2 km.  Evaluate the
        # climb-back glide segment from the current point to each candidate.
        best = None
        base_back = math.atan2(_back_dir(heading)[0], _back_dir(heading)[1])
        for k in range(-int(cfg.glide_cone_deg / 2 / cfg.glide_cone_step_deg),
                       int(cfg.glide_cone_deg / 2 / cfg.glide_cone_step_deg) + 1):
            b = base_back + math.radians(k * cfg.glide_cone_step_deg)
            ce = e + math.sin(b) * cfg.glide_screen_radius_m
            cn = n + math.cos(b) * cfg.glide_screen_radius_m
            cz = z + cfg.glide_screen_radius_m * math.tan(math.radians(cfg.glide_angle_deg))
            seg = _path_min_clearance(terrain, e, n, z, ce, cn, cz, step=200.0)
            if seg is None:
                continue
            # Prefer maximal worst clearance along the segment; tie by closeness
            # to the nominal backward direction.
            key = (seg[0], abs(k))
            if best is None or key > best[0]:
                best = (key, b, ce, cn, cz, seg[0])
        if best is None:
            trace.append(dict(error='no cone candidate inside terrain coverage'))
            break
        _, b, e, n, z, seg = best
        trace.append(dict(cone_bearing_deg=math.degrees(b) % 360.0,
                          cone_clearance=seg))
        back_m += cfg.glide_screen_radius_m
        if back_m > 30000.0:
            break
    raise RuntimeError('return scan did not reach a clear glide point; trace=' + repr(trace[-3:]))


def _wrap_deg(a):
    return (a + 180.0) % 360.0 - 180.0


def _arc_try(terrain, start, target, side, cfg):
    """Follow a fixed-radius horizontal turn until pointing at the target.

    `start` and `target` have east/north; altitude is held constant and every
    sample is required to stay at least cfg.clearance above the surface.
    """
    e, n, z, h = start['east'], start['north'], start['altitude'], start['heading_deg']
    te, tn = target['east'], target['north']
    R = cfg.turn_radius_m
    ds = 50.0
    length = 0.0
    samples = [dict(east=e, north=n, altitude=z, heading_deg=h)]
    min_clr = math.inf
    max_turn = 2.0 * math.pi * R + 2.0 * ds
    while length < max_turn:
        bearing = _ray_bearing_to(e, n, te, tn)
        err = _wrap_deg(bearing - h)
        dot = math.cos(math.radians(err))
        if dot >= 0 and abs(err) <= 1.0:
            break
        # right turn = clockwise = heading increases; left = decreases
        dh = side * math.degrees(ds / R)
        nh = (h + dh) % 360.0
        mid = math.radians(h + dh * 0.5)
        e += math.sin(mid) * ds
        n += math.cos(mid) * ds
        h = nh
        length += ds
        t = terrain.at(e, n)
        if t is None:
            return None
        min_clr = min(min_clr, z - t)
        samples.append(dict(east=e, north=n, altitude=z, heading_deg=h))
    else:
        return None
    if min_clr < cfg.clearance_m:
        return None
    return dict(end=dict(east=e, north=n, altitude=z, heading_deg=h),
                samples=samples, turn_arc_m=length, min_clearance_m=min_clr,
                side='right' if side > 0 else 'left')


def turn_to_target(terrain, start, endpoint, cfg=UserConfig()):
    """Return endpoint in forward half-plane, trying right, left, then advance."""
    cur = dict(start)
    attempts = []
    for advance in range(6):
        hrad = math.radians(cur['heading_deg'])
        vx = math.sin(hrad) * (endpoint['east'] - cur['east']) + math.cos(hrad) * (endpoint['north'] - cur['north'])
        if vx >= 0:
            return dict(start=cur, turn_arc_m=0.0, side=None, attempts=attempts,
                        samples=[dict(east=cur['east'], north=cur['north'],
                                      altitude=cur['altitude'], heading_deg=cur['heading_deg'])])
        found = None
        for side, name in ((1, 'right'), (-1, 'left')):
            arc = _arc_try(terrain, cur, endpoint, side, cfg)
            attempts.append(dict(advance=advance, side=name, ok=arc is not None,
                                 arc_m=None if arc is None else arc['turn_arc_m'],
                                 min_clearance_m=None if arc is None else arc['min_clearance_m']))
            if arc is not None:
                found = arc
                break
        if found is not None:
            return dict(start=found['end'], turn_arc_m=found['turn_arc_m'],
                        side=found['side'], attempts=attempts, samples=found['samples'])
        # Both arcs blocked: advance 2 km horizontally along current heading.
        hr = math.radians(cur['heading_deg'])
        e = cur['east'] + math.sin(hr) * cfg.recurse_step_m
        n = cur['north'] + math.cos(hr) * cfg.recurse_step_m
        seg = _path_min_clearance(terrain, cur['east'], cur['north'], cur['altitude'],
                                  e, n, cur['altitude'], step=cfg.segment_m)
        if seg is None or seg[0] < cfg.clearance_m:
            attempts.append(dict(advance=advance, straight_ok=False))
            break
        attempts.append(dict(advance=advance, straight_ok=True, straight_min_clearance_m=seg[0]))
        cur = dict(east=e, north=n, altitude=cur['altitude'], heading_deg=cur['heading_deg'])
    raise RuntimeError('turn endpoint still behind and no safe right/left/advance arc; attempts=' + repr(attempts))


def _ray_to_target(terrain, state, goal, cfg):
    """Climb-direction ray at cfg.climb_angle_deg; must clear to above goal."""
    e, n, z = state['east'], state['north'], state['altitude']
    te, tn = goal['east'], goal['north']
    bearing = _ray_bearing_to(e, n, te, tn)
    distance = math.hypot(te - e, tn - n)
    z_end = z + distance * math.tan(math.radians(cfg.climb_angle_deg))
    seg = _path_min_clearance(terrain, e, n, z, te, tn, z_end, step=cfg.segment_m)
    if seg is None:
        return dict(ok=False, reason='terrain coverage', bearing_deg=bearing,
                    min_clearance_m=None)
    ok = seg[0] >= cfg.clearance_m
    return dict(ok=ok, reason='ok' if ok else 'AGL<100m', bearing_deg=bearing,
                min_clearance_m=seg[0], min_clearance_at_m=seg[1],
                altitude_above_goal_m=z_end, goal_altitude_required_m=goal['altitude'])


def recursive_ray(terrain, start, goal, cfg=UserConfig()):
    """Breadth-first recursive fan (depth 0 = straight ray).

    Each recursion point advances 2 km horizontally at a heading drawn from
    previous heading ±90 deg in 20 deg steps.  Vertical advance is the max
    steady-speed climb angle (8 deg default).  First feasible depth wins;
    among ties, the point closest horizontally to the goal wins.
    """
    import heapq
    # priority: depth, horizontal distance to goal
    frontier = []
    counter = 0
    heapq.heappush(frontier, (0, math.hypot(goal['east'] - start['east'], goal['north'] - start['north']),
                              counter, dict(start), [dict(start)]))
    visited = set()
    expanded = 0
    while frontier:
        depth, dist, _, state, path = heapq.heappop(frontier)
        key = (round(state['east'] / 1000), round(state['north'] / 1000), int(round(depth)))
        if key in visited:
            continue
        visited.add(key)
        ray = _ray_to_target(terrain, state, goal, cfg)
        if ray['ok']:
            # Require the ray to reach at least the endpoint altitude; the
            # user's later height-rewrite step can only lower/adjust this line.
            return dict(ok=True, depth=depth, waypoints=path, goal=goal,
                        ray=ray, expanded=expanded, nodes=len(visited),
                        reason='ray AGL>=100m; altitude at goal=' + f"{ray['altitude_above_goal_m']:.1f}")
        expanded += 1
        if depth >= cfg.recurse_depth or len(visited) >= cfg.max_nodes:
            continue
        fan = int(round(cfg.recurse_fan_deg / cfg.recurse_step_deg))
        for k in range(-fan, fan + 1):
            nh = (state['heading_deg'] + k * cfg.recurse_step_deg) % 360.0
            hr = math.radians(nh)
            e = state['east'] + math.sin(hr) * cfg.recurse_step_m
            n = state['north'] + math.cos(hr) * cfg.recurse_step_m
            z = state['altitude'] + cfg.recurse_step_m * math.tan(math.radians(cfg.climb_angle_deg))
            seg = _path_min_clearance(terrain, state['east'], state['north'], state['altitude'],
                                      e, n, z, step=cfg.segment_m)
            if seg is None or seg[0] < cfg.clearance_m:
                continue
            # Slope check: recursive point is at +climb angle; previous path
            # was also climb, so slope is within (-10, +max) by construction.
            ns = dict(east=e, north=n, altitude=z, heading_deg=nh)
            counter += 1
            heapq.heappush(frontier, (depth + 1, math.hypot(goal['east'] - e, goal['north'] - n),
                                      counter, ns, path + [ns]))
    return dict(ok=False, depth=None, waypoints=[], goal=goal,
                ray=None, expanded=expanded, nodes=len(visited),
                reason='起飞递归失败: no direct/fan ray clears terrain within depth=5')


def _interp_polyline(points, dist):
    s = 0.0
    for a, b in zip(points[:-1], points[1:]):
        d = math.hypot(b[0] - a[0], b[1] - a[1])
        if s + d >= dist and d > 1e-9:
            f = (dist - s) / d
            return (a[0] + (b[0] - a[0]) * f, a[1] + (b[1] - a[1]) * f)
        s += d
    return points[-1]


def build_navigation_line(terrain, start, goal, rec, cfg=UserConfig()):
    """Split the successful path from the goal backward every 2 km, merge the
    two segments nearest the start, then choose sequential minimum heights.

    This is a conservative first implementation of the user's geometry; the
    visibility condition to future terrain is recorded explicitly.
    """
    if not rec.get('ok'):
        return dict(ok=False, reason=rec.get('reason'))
    xy = [(p['east'], p['north']) for p in rec['waypoints']]
    xy.append((goal['east'], goal['north']))
    # length along polyline
    cum = [0.0]
    for a, b in zip(xy[:-1], xy[1:]):
        cum.append(cum[-1] + math.hypot(b[0] - a[0], b[1] - a[1]))
    total = cum[-1]
    # marks from goal backward every 2 km
    marks = [total]
    while marks[-1] > 2 * cfg.recurse_step_m + 1e-6:
        marks.append(marks[-1] - cfg.recurse_step_m)
    marks.append(0.0)
    marks.reverse()
    # merge two segments closest to the start: drop first interior mark
    if len(marks) >= 3:
        marks.pop(1)
    pts = [_interp_polyline(xy, s) for s in marks]
    pts[0] = xy[0]
    pts[-1] = xy[-1]
    heights = [start['altitude']]
    details = []
    max_tan = math.tan(math.radians(cfg.climb_angle_deg))
    down_tan = math.tan(math.radians(cfg.descend_limit_deg))
    for i in range(1, len(pts) - 1):
        a, b = pts[i - 1], pts[i]
        d = math.hypot(b[0] - a[0], b[1] - a[1])
        # lowest z_i for prev->i clearance 100 while keeping slope within
        # (-10, +max). Since line altitude depends on z_i, sample/subdivide.
        # Use bisection on z_i from a feasible low bound.
        z_prev = heights[-1]
        low = max(terrain.at(b[0], b[1]) or -1e9, -1e9) + cfg.clearance_m
        low = max(low, z_prev - d * down_tan)
        # Reachability to the fixed endpoint altitude: from split i there are
        # (total - marks[i]) horizontal metres left, so at +max climb angle
        # this is a necessary lower bound on z_i.  Without it the forward
        # "lowest point" rule can leave an impossible final climb (Afghan
        # smoke test: 44 deg last segment).
        low = max(low, goal['altitude'] - (total - marks[i]) * max_tan)
        high = z_prev + d * max_tan
        if low > high + 1e-6:
            return dict(ok=False, reason=f'segment {i} cannot both clear terrain and reach endpoint within +8deg',
                        points=len(pts), details=details)
        seg = _path_min_clearance(terrain, a[0], a[1], z_prev,
                                  b[0], b[1], low, step=cfg.segment_m)
        z = low
        if seg is None or seg[0] < cfg.clearance_m:
            # Find minimum z that clears prev->b by monotonic bisection on a
            # shifted segment. Linear in z: clearance at each ground sample.
            # Solve using a grid of z from low to high.
            lo, hi = low, high
            for _ in range(30):
                mid = 0.5 * (lo + hi)
                s = _path_min_clearance(terrain, a[0], a[1], z_prev,
                                        b[0], b[1], mid, step=cfg.segment_m)
                if s is not None and s[0] >= cfg.clearance_m:
                    hi = mid
                else:
                    lo = mid
            z = hi
            if z > z_prev + d * max_tan + 1e-6:
                return dict(ok=False, reason=f'segment {i} needs climb beyond 8deg; points={len(pts)}')
        # Visibility to future terrain: find the future sample with largest
        # angle from vertically downward from (b,z); require the line to that
        # point+100 to clear intermediate terrain and slope within limits.
        # Here we check slope to all future terrain samples directly.
        visibility = []
        for k in range(i + 1, len(pts)):
            # sample along i->k
            # We evaluate critical angle from b to ground samples along the
            # remaining polyline.
            pass
        # simplified visibility: for each future segment endpoint terrain,
        # line b->(ground+100) slope must not be shallower than -10deg if
        # ground+100 is below z; record the minimum required z for -10deg.
        need_z = z
        for k in range(i + 1, len(pts)):
            gx, gy = pts[k]
            g = terrain.at(gx, gy)
            if g is None:
                return dict(ok=False, reason=f'terrain coverage at split {k}')
            dd = math.hypot(gx - b[0], gy - b[1])
            if dd > 1e-6:
                # line b -> (g+100, k): slope >= -tan10 => z <= g+100+dd*tan10
                # This is an upper bound; we record whether z satisfies it.
                visibility.append((g + cfg.clearance_m + dd * down_tan - z, k))
        visibility_ok = all(v[0] >= -1e-6 for v in visibility)
        heights.append(z)
        details.append(dict(i=i, s=marks[i], east=b[0], north=b[1], altitude=z,
                            visibility_ok=visibility_ok,
                            visibility_margin_m=None if not visibility else min(v[0] for v in visibility)))
    heights.append(goal['altitude'])
    # check final segment prev->goal
    a = pts[-2]
    d = math.hypot(pts[-1][0] - a[0], pts[-1][1] - a[1])
    seg = _path_min_clearance(terrain, a[0], a[1], heights[-2], pts[-1][0], pts[-1][1],
                              goal['altitude'], step=cfg.segment_m)
    final_slope = math.degrees(math.atan2(goal['altitude'] - heights[-2], max(1e-6, d)))
    ok = (seg is not None and seg[0] >= cfg.clearance_m and
          -cfg.descend_limit_deg <= final_slope <= cfg.climb_angle_deg + 1e-6 and
          all(d['visibility_ok'] for d in details))
    max_slope = max([abs(math.degrees(math.atan2(q['altitude'] - p['altitude'],
                     max(1e-6, math.hypot(q['east'] - p['east'], q['north'] - p['north'])))))
                     for p, q in zip(
                         [dict(east=e, north=n, altitude=z) for (e, n), z in zip(pts, heights)],
                         [dict(east=e, north=n, altitude=z) for (e, n), z in zip(pts, heights)][1:])],
                    default=0.0)
    if ok and max_slope > cfg.climb_angle_deg + 1e-5:
        ok = False
    return dict(ok=ok, reason='ok' if ok else 'final segment clearance/slope',
                points=[dict(east=e, north=n, altitude=z, s=s) for (e, n), z, s in zip(pts, heights, marks)],
                split_distances=marks, details=details, min_final_clearance_m=None if seg is None else seg[0],
                final_slope_deg=final_slope, max_segment_slope_deg=max_slope, total_horizontal_m=total,
                note='visibility check uses split endpoints only; needs full terrain sampling refinement')


def approximate_energy(points, start_ias_kmh, cfg=UserConfig()):
    """First-pass potential-energy/kinetic-energy integration along known points.

    dE = thrust(V,h)*ds - drag(V,h)*ds - g*dh; V^2 = max(0, 2*(E - g*h)).
    This is an approximation (no angle of attack / configuration schedule yet),
    but it includes potential energy rather than treating speed as pure decel.
    """
    if len(points) < 2:
        return dict(ok=False, reason='not enough points')
    v = start_ias_kmh / 3.6
    h = points[0]['altitude']
    e_spec = 9.81 * h + 0.5 * v * v  # specific energy J/kg
    trace = []
    warnings = []
    for a, b in zip(points[:-1], points[1:]):
        ds = math.hypot(b['east'] - a['east'], b['north'] - a['north'])
        if ds < 1e-6:
            continue
        steps = max(1, int(math.ceil(ds / 500.0)))
        for _ in range(steps):
            dz = (b['altitude'] - a['altitude']) / steps
            # IAS to TAS approximately; energy model uses IAS for drag/thrust
            kmh = v * 3.6
            thr = cfg.energy_throttle_pct / 100.0
            net = (thrust_accel(kmh, h, thr) - drag_accel(kmh, h)) * ds / steps
            e_spec += net - 9.81 * dz
            h += dz
            v2 = 2.0 * (e_spec - 9.81 * h)
            if v2 <= 0:
                return dict(ok=False, reason='energy exhausted', trace=trace)
            v = math.sqrt(v2)
            if v * 3.6 > cfg.cruise_ias_limit_kmh:
                # throttle cannot be less than 96 in this leg: report excess.
                warnings.append((v * 3.6, h))
                v = cfg.cruise_ias_limit_kmh / 3.6
                e_spec = 9.81 * h + 0.5 * v * v
            trace.append(dict(east=a['east'] + (b['east'] - a['east']) * (_ + 1) / steps,
                              north=a['north'] + (b['north'] - a['north']) * (_ + 1) / steps,
                              altitude=h, ias_kmh=v * 3.6))
    return dict(ok=True, final_ias_kmh=v * 3.6, max_ias_kmh=max(t['ias_kmh'] for t in trace) if trace else v * 3.6,
                warnings=warnings[:10], trace_every=trace[::max(1, len(trace)//20)])
