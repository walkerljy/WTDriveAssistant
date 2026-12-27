"""Terrain-aware adaptive route planner prototype.

The planner emits:
  * a bounded-curvature (Dubins) horizontal plan from ground/air start through
    a 5 km straight bomb run to a 5 km final approach,
  * a terrain-aware altitude profile (low AGL over flat terrain, larger margins
    over rugged terrain, level bomb run and level landing preparation),
  * a near-full-throttle / low-throttle energy schedule with optional energy
    turns before approach,
  * landmarks and a read-only API-friendly plan structure.

It is intentionally isolated in this experiment folder; no existing flight
code or live-game state is modified by importing it.
"""
import bisect
import hashlib
import json
import math
import random
from dataclasses import dataclass, asdict
from pathlib import Path

import numpy as np
from scipy.ndimage import gaussian_filter1d, maximum_filter1d
from scipy.optimize import linprog
from scipy.sparse import lil_matrix

from .dubins import dubins_path
from .terrain import Terrain

ROOT = Path(__file__).resolve().parents[3]
SCENARIOS = Path(__file__).resolve().parents[1] / 'data' / 'scenarios.json'


@dataclass
class PlanConfig:
    turn_radius: float = 6200.0
    bank_limit_deg: float = 48.0
    # Near-full-throttle cruise cap for this prototype's IL-28 energy fit.
    # Smaller maps get a lower cap in scenario_config() to keep turns in-bounds.
    speed_limit_kmh: float = 900.0
    cruise_throttle: float = 96.0
    approach_speed_kmh: float = 260.0
    landing_speed_kmh: float = 235.0
    glide_angle_deg: float = 5.0
    final_distance: float = 5000.0
    prep_distance: float = 3500.0
    bomb_run_distance: float = 5000.0
    touchdown_offset: float = 300.0
    # Optional ascending candidates for the touchdown aim point (metres past
    # the runway threshold). Empty = use touchdown_offset only. The first
    # feasible candidate for each runway end is kept, so the aim point is only
    # moved farther down the runway when the nearer one cannot be used.
    touchdown_offset_options: tuple = ()
    takeoff_waypoint_agl_m: float = 300.0
    runway_end_margin: float = 150.0
    low_clearance_m: float = 120.0
    high_clearance_m: float = 250.0
    terrain_window_m: float = 1000.0
    flat_relief_m: float = 45.0
    rugged_relief_m: float = 650.0
    min_clearance_m: float = 50.0
    decel_distance_m: float = 12000.0
    max_energy_turns: int = 2
    energy_turn_radius: float = 2000.0
    opposite_turn_straight_m: float = 2200.0
    max_climb_gradient: float = 0.08
    max_descent_gradient: float = 0.085
    # Execution-envelope limits used by PathPilot (defaults preserve the
    # original shallow-glide behaviour; steep terrain approaches can relax them).
    pitch_floor_deg: float = -8.0
    elevation_down_limit: float = 8.0
    flare_descent_lead_s: float = 0.0
    flare_vy_cap: float = 2.6
    # Weight on second-difference (vertical curvature) in the altitude LP.
    # 0 keeps the original minimal-sum-altitude profile; positive values trade
    # a little extra altitude for a smoother vertical profile.
    altitude_smoothing_weight: float = 50.0
    # Climb capability depends on pressure altitude and IAS.  The LP gradient
    # limit is capped by the JS IL-28 thrust/drag model (throttle=climb_throttle,
    # IAS=climb_ias) with a safety margin, and iterated with the solution.
    climb_capability_enabled: bool = True
    climb_ias_kmh: float = 240.0
    climb_throttle_pct: float = 96.0
    climb_capability_margin: float = 0.80
    # Terrain-cost A* lateral routing and valley-aligned bomb runs.
    valley_routing: bool = False
    valley_bombing: bool = False
    a_star_cell_m: float = 4096.0
    a_star_height_weight: float = 4.0
    valley_bomb_weight: float = 20.0
    random_seed: int = 0
    heading_candidates: int = 72
    route_cost_tolerance: float = 0.025
    step_m: float = 50.0

    def __post_init__(self):
        if self.step_m <= 0 or self.turn_radius <= 0:
            raise ValueError('invalid step/radius')
        if not (0.0 < self.glide_angle_deg <= 10.0):
            raise ValueError('glide angle must be in (0, 10] degrees')


def bearing_to_std(bearing_rad):
    """bearing from north clockwise (east=sin, north=cos) -> atan2(north,east)."""
    return math.atan2(math.cos(bearing_rad), math.sin(bearing_rad))


def std_to_bearing(theta):
    v = math.atan2(math.sin(theta), math.cos(theta))
    return (math.pi / 2 - v) % (2 * math.pi)


def bearing_deg_to_std(deg):
    return math.radians(90.0 - deg)


def std_to_bearing_deg(theta):
    return math.degrees(bearing_to_std(theta)) % 360.0


def dir_from_bearing(deg):
    r = math.radians(deg)
    return math.sin(r), math.cos(r)


def pose_std(east, north, bearing_deg):
    return east, north, bearing_deg_to_std(bearing_deg)


def smoothstep(x):
    x = max(0.0, min(1.0, x))
    return x * x * (3 - 2 * x)


def _append_path(points, path, s0, tag, step=50.0):
    """Append a dubins.Path to planner dict points; skip duplicate join point."""
    last_s = points[-1]['s'] if points else -1
    for idx, (x, y, th, s_local, kappa) in enumerate(path.points):
        if points and idx == 0 and abs(x - points[-1]['east']) < 1e-3 and abs(y - points[-1]['north']) < 1e-3:
            continue
        points.append(dict(east=x, north=y, heading_std=th,
                           bearing_deg=math.degrees((math.pi / 2 - th) % (2 * math.pi)),
                           s=s0 + s_local, kappa=kappa, tag=tag, terrain=None, altitude=None,
                           clearance=None, throttle=None, speed_kmh=None))
    return s0 + path.length


def _circle_points(points, east, north, theta, radius, s0, tag='energy_turn', step=50.0, direction=1):
    # Full 360 degree circle, returns to the same pose after 2*pi*radius metres.
    cx = east - direction * radius * math.sin(theta)
    cy = north + direction * radius * math.cos(theta)
    n = max(24, int(math.ceil(2 * math.pi * radius / step)))
    for i in range(1, n + 1):
        a = 2 * math.pi * i / n
        th = theta + direction * a
        points.append(dict(east=cx + direction * radius * math.sin(th),
                           north=cy - direction * radius * math.cos(th),
                           heading_std=th,
                           bearing_deg=math.degrees((math.pi / 2 - th) % (2 * math.pi)),
                           s=s0 + radius * a, kappa=direction / radius, tag=tag, terrain=None,
                           altitude=None, clearance=None, throttle=None, speed_kmh=None))
    return s0 + 2 * math.pi * radius


def _terrain_safe(terrain, east, north, fallback):
    t = terrain.at(east, north)
    return fallback if t is None else t


class RoutePlanner:
    def __init__(self, scenario, terrain=None, config=None):
        self.sc = scenario
        self.terrain = terrain or Terrain(scenario['level'])
        self.cfg = config or PlanConfig()
        self.airfields = {a['name']: a for a in scenario['airfields']}
        self.targets = {t['name']: t for t in scenario['targets']}

    # ---------- geometry pieces ----------
    def _start_poses(self, mode, legacy_departure=False):
        if mode == 'ground':
            st = self.sc['ground_start']
            af = self.airfields[st['airfield']]
            # start at threshold, roll straight along runway to a departure pose
            # The planned route now starts from the horizontal runway end:
            # after liftoff the pilot climbs straight to RWY-END (+300 m AGL
            # navigation point), then follows the route from that point onward.
            # This removes the old kink/loop when rejoining a route that began
            # 800+ m before the runway end.
            takeoff_run = float(af['length'])
            if legacy_departure:
                # small-map fallback: short departure pose keeps the Dubins
                # attack-option network inside the map bounds
                takeoff_run = min(2200.0, max(1300.0, af['length'] - 400.0))
            dx, dy = dir_from_bearing(st['heading_deg'])
            dep_e, dep_n = st['east'] + dx * takeoff_run, st['north'] + dy * takeoff_run
            start = dict(east=st['east'], north=st['north'], altitude=st['altitude'],
                         heading_deg=st['heading_deg'], std=bearing_deg_to_std(st['heading_deg']),
                         airfield=st['airfield'])
            depart = dict(east=dep_e, north=dep_n, altitude=st['altitude'],
                          heading_deg=st['heading_deg'], std=bearing_deg_to_std(st['heading_deg']))
            return start, depart, takeoff_run
        st = self.sc['air_start']
        start = dict(east=st['east'], north=st['north'], altitude=st['altitude'],
                     heading_deg=st['heading_deg'], std=bearing_deg_to_std(st['heading_deg']),
                     ias_kmh=st['ias_kmh'])
        return start, start, 0.0

    def _attack_options(self, dep_pose, target):
        cfg = self.cfg
        name_hash = int(hashlib.md5(target['name'].encode('utf8')).hexdigest()[:8], 16) % 100000
        rng = random.Random(cfg.random_seed + name_hash)
        candidates = []
        for k in range(cfg.heading_candidates):
            bearing = k * 360.0 / cfg.heading_candidates
            dx, dy = dir_from_bearing(bearing)
            entry_e = target['east'] - dx * cfg.bomb_run_distance
            entry_n = target['north'] - dy * cfg.bomb_run_distance
            if not self._inside_bounds(entry_e, entry_n, margin=300):
                continue
            if self.terrain.at(entry_e, entry_n) is None:
                continue
            theta = bearing_deg_to_std(bearing)
            try:
                path = dubins_path(dep_pose, (entry_e, entry_n, theta), cfg.turn_radius, step=200.0)
            except ValueError:
                continue
            if not self._path_inside(path):
                continue
            if not self._turns_are_smooth(path):
                continue
            cost = path.length + cfg.bomb_run_distance
            if cfg.valley_bombing:
                # Prefer a bomb run along low, open valley floor rather than
                # crossing a ridge. Include 2 km pre-entry alignment and
                # sample the terrain surface (water already clamped).
                x0 = entry_e + dx * 2000.0
                y0 = entry_n + dy * 2000.0
                hs = []
                for si in range(25):
                    f = si / 24.0
                    px = x0 + (target['east'] - x0) * f
                    py = y0 + (target['north'] - y0) * f
                    hv = self.terrain.at(px, py)
                    if hv is not None:
                        hs.append(hv)
                if hs:
                    mean_h = sum(hs) / len(hs)
                    relief = max(hs) - min(hs)
                    map_floor = max(float(self.terrain.height_min),
                                    float(self.terrain.water_level)
                                    if self.terrain.water_level is not None else -1e9)
                    cost += cfg.valley_bomb_weight * max(0.0, mean_h - map_floor) + 5.0 * relief
            candidates.append((cost, bearing, entry_e, entry_n))
        if not candidates:
            raise RuntimeError('no attack heading candidate')
        candidates.sort(key=lambda c: c[0])
        best = candidates[0][0]
        near = [c for c in candidates if c[0] <= best * (1 + cfg.route_cost_tolerance)]
        # randomness: among near-optimal headings choose seeded random; still executable.
        chosen = rng.choice(near) if near else candidates[0]
        return chosen, best

    def _inside_bounds(self, east, north, margin=0.0):
        (lo, hi) = self.sc['bounds']
        return lo[0] + margin <= east <= hi[0] - margin and lo[1] + margin <= north <= hi[1] - margin

    def _path_inside(self, path, margin=250.0):
        return all(self._inside_bounds(x, y, margin) for x, y, *_ in path.points)

    def _turns_are_smooth(self, path):
        """Require enough straight distance to roll between opposite-sign arcs."""
        turns = []
        for kind, length in path.segments:
            if kind in ('L', 'R'):
                turns.append([kind, 0.0])
            elif kind == 'S' and turns:
                turns[-1][1] += length
        for i in range(len(turns) - 1):
            if turns[i][0] != turns[i + 1][0] and turns[i][1] < self.cfg.opposite_turn_straight_m:
                return False
        return True

    def _circle_is_safe(self, center, theta, radius, altitude):
        """Energy circles stay at approach altitude; reject if terrain intrudes."""
        margin = self.cfg.min_clearance_m + 50.0
        for k in range(180):
            a = 2 * math.pi * k / 180
            # point on a left/right circle of either turn direction is the same
            # circle geometrically; use the left-circle parametrisation.
            th = theta + a
            cx, cy = center[0] - radius * math.sin(theta), center[1] + radius * math.cos(theta)
            e = cx + radius * math.sin(th)
            n = cy - radius * math.cos(th)
            t = self.terrain.at(e, n)
            if t is not None and t + margin > altitude:
                return False
        return True

    def _approach_candidates(self, target_pose):
        cfg = self.cfg
        candidates = []
        offset_options = tuple(cfg.touchdown_offset_options) or (cfg.touchdown_offset,)
        if cfg.touchdown_offset not in offset_options:
            offset_options = tuple(sorted(set(offset_options) | {cfg.touchdown_offset}))
        for af in self.sc['airfields']:
            dx, dy = dir_from_bearing(af['heading_deg'])
            for reverse in (False, True):
                land_heading = (af['heading_deg'] + (180.0 if reverse else 0.0)) % 360.0
                if reverse:
                    ddx, ddy = -dx, -dy
                    th_e = af['center'][0] + dx * af['length'] / 2
                    th_n = af['center'][1] + dy * af['length'] / 2
                else:
                    ddx, ddy = dx, dy
                    th_e = af['center'][0] - dx * af['length'] / 2
                    th_n = af['center'][1] - dy * af['length'] / 2
                prep_e = th_e - ddx * (cfg.final_distance + cfg.prep_distance)
                prep_n = th_n - ddy * (cfg.final_distance + cfg.prep_distance)
                if not self._inside_bounds(prep_e, prep_n, margin=-500):
                    continue
                theta = bearing_deg_to_std(land_heading)
                # Try aim points from nearest to farthest; keep the first one
                # that gives a terrain-clear approach on this runway end.
                for touchdown_offset in sorted(float(x) for x in offset_options):
                    # never aim so far that a normal landing roll cannot fit
                    # before the runway end margin (synthetic rollout reserve).
                    if touchdown_offset > af['length'] - cfg.runway_end_margin - 800.0:
                        continue
                    aim_e = th_e + ddx * touchdown_offset
                    aim_n = th_n + ddy * touchdown_offset
                    prep_alt = af['elevation'] + (cfg.final_distance + touchdown_offset) * math.tan(math.radians(cfg.glide_angle_deg))
                    # corridor clearance along prep+final straight
                    corridor_ok = True
                    min_margin = 1e9
                    straight_len = cfg.prep_distance + cfg.final_distance + touchdown_offset
                    for k in range(int(straight_len / 200) + 1):
                        dist = k * 200.0
                        e = prep_e + ddx * dist
                        n = prep_n + ddy * dist
                        s_into = dist
                        if s_into <= cfg.prep_distance:
                            z = prep_alt
                        else:
                            rem = (cfg.final_distance + touchdown_offset) - (s_into - cfg.prep_distance)
                            z = af['elevation'] + max(0.0, rem) * math.tan(math.radians(cfg.glide_angle_deg))
                        t = self.terrain.at(e, n)
                        if t is None:
                            continue
                        margin = z - t
                        min_margin = min(min_margin, margin)
                        # required clearance tapers to zero at the touchdown/aim point
                        # (allow ~10 m grid-vs-measured-runway elevation mismatch at touchdown)
                        required_margin = (45.0 * max(0.0, 1.0 - dist / straight_len)
                                           - 10.0 * (dist / straight_len) ** 4)
                        if margin < required_margin:
                            corridor_ok = False
                            break
                    if not corridor_ok:
                        continue
                    try:
                        dub = dubins_path(target_pose, (prep_e, prep_n, theta), cfg.turn_radius, step=200.0)
                    except ValueError:
                        continue
                    if not self._path_inside(dub):
                        continue
                    if not self._turns_are_smooth(dub):
                        continue
                    straight = straight_len
                    cost = dub.length + straight
                    candidates.append(dict(cost=cost, airfield=af, reverse=reverse, land_heading=land_heading,
                                           dir=(ddx, ddy), threshold=(th_e, th_n), prep=(prep_e, prep_n),
                                           aim=(aim_e, aim_n), prep_alt=prep_alt, theta=theta,
                                           touchdown_offset=touchdown_offset,
                                           min_terrain_margin=min_margin))
                    break
        if not candidates:
            # No single approach was safe at the requested angle. Keep the
            # error explicit: callers may re-plan with the other runway end,
            # a longer prep/final distance, or a lower angle; never invent a
            # landing line through terrain.
            raise RuntimeError('no feasible landing approach candidate (all runway ends / directions / touchdown offsets checked)')
        candidates.sort(key=lambda c: c['cost'])
        best = candidates[0]['cost']
        near = [c for c in candidates if c['cost'] <= best * (1 + cfg.route_cost_tolerance * .6)]
        if cfg.valley_bombing:
            # deterministic valley choice (do not randomise into a ridge)
            return candidates[0]
        rng = random.Random(cfg.random_seed * 7 + 11)
        return rng.choice(near) if near else candidates[0]

    # ---------- full plan ----------
    def plan(self, mode='air', active_targets=None, removed_targets=(), override_start=None):
        """Plan once. `override_start` lets an API/telemetry caller replan from a
        current airborne pose: dict(east,north,altitude,heading_deg,ias_kmh)."""
        cfg = self.cfg
        rng = random.Random(cfg.random_seed * 31 + 5)
        kind = 'ground' if mode == 'ground' and override_start is None else 'air'
        start, dep_pose, takeoff_run = self._start_poses(kind)
        if override_start is not None:
            start = dict(east=override_start['east'], north=override_start['north'],
                         altitude=override_start['altitude'],
                         heading_deg=override_start['heading_deg'],
                         std=bearing_deg_to_std(override_start['heading_deg']),
                         ias_kmh=override_start.get('ias_kmh', cfg.approach_speed_kmh))
            dep_pose = start
            takeoff_run = 0.0
        active = [self.targets[t] for t in active_targets] if active_targets is not None else list(self.targets.values())
        active = [t for t in active if t['name'] not in set(removed_targets)]
        if not active:
            raise RuntimeError('no active bombing targets')
        target = min(active, key=lambda t: math.hypot(t['east'] - start['east'], t['north'] - start['north']))
        dep_std = (dep_pose['east'], dep_pose['north'], start['std'])
        try:
            (attack_cost, attack_heading, entry_e, entry_n), _best = self._attack_options(dep_std, target)
        except RuntimeError:
            if kind != 'ground':
                raise
            # Small maps (e.g. Tunisia ground) cannot fit a Dubins attack leg
            # from the runway-end departure point; use the shorter legacy
            # departure pose for the route geometry. The actual takeoff still
            # uses the runway-end RWY-END navigation waypoint.
            start, dep_pose, takeoff_run = self._start_poses(kind, legacy_departure=True)
            dep_std = (dep_pose['east'], dep_pose['north'], start['std'])
            (attack_cost, attack_heading, entry_e, entry_n), _best = self._attack_options(dep_std, target)
        attack_theta = bearing_deg_to_std(attack_heading)
        entry_pose = (entry_e, entry_n, attack_theta)
        target_pose = (target['east'], target['north'], attack_theta)
        landing = self._approach_candidates(target_pose)
        landing_pose = (landing['prep'][0], landing['prep'][1], landing['theta'])
        aim_pose = (landing['aim'][0], landing['aim'][1], landing['theta'])

        path_takeoff = dubins_path(start_std := (start['east'], start['north'], start['std']),
                                   dep_std, cfg.turn_radius, step=cfg.step_m)
        if cfg.valley_routing:
            from lab.terrain_astar import terrain_route
            try:
                path_to_entry = terrain_route(
                    self.terrain, (self.sc['bounds'][0], self.sc['bounds'][1]),
                    dep_std, entry_pose, cell_m=cfg.a_star_cell_m,
                    height_weight=cfg.a_star_height_weight, step_m=cfg.step_m)
            except RuntimeError:
                path_to_entry = dubins_path(dep_std, entry_pose, cfg.turn_radius, step=cfg.step_m)
        else:
            path_to_entry = dubins_path(dep_std, entry_pose, cfg.turn_radius, step=cfg.step_m)
        path_bomb = dubins_path(entry_pose, target_pose, cfg.turn_radius, step=cfg.step_m)
        path_return = dubins_path(target_pose, landing_pose, cfg.turn_radius, step=cfg.step_m)
        last_turn_dir = 1
        for turn_kind, _length in path_return.segments:
            if turn_kind == 'L':
                last_turn_dir = 1
            elif turn_kind == 'R':
                last_turn_dir = -1
        energy_dir = last_turn_dir
        path_land = dubins_path(landing_pose, aim_pose, cfg.turn_radius, step=cfg.step_m)

        def geometry(n_turns, turn_radius):
            pts = []
            s = 0.0
            if takeoff_run > 0:
                s = _append_path(pts, path_takeoff, 0.0, 'takeoff')
                s_takeoff = s
            else:
                s_takeoff = 0.0
                pts.append(dict(east=start['east'], north=start['north'],
                                heading_std=start['std'], bearing_deg=start['heading_deg'],
                                s=0.0, kappa=0.0, tag='climb', terrain=None, altitude=None,
                                clearance=None, throttle=None, speed_kmh=None))
            s = _append_path(pts, path_to_entry, s, 'enroute')
            s_entry = pts[-1]['s']
            s = _append_path(pts, path_bomb, s, 'bomb_run')
            s_target = pts[-1]['s']
            s = _append_path(pts, path_return, s, 'return')
            s_prep_arrival = pts[-1]['s']
            for _ in range(n_turns):
                s = _circle_points(pts, landing['prep'][0], landing['prep'][1], landing['theta'],
                                   turn_radius, s, 'energy_turn', cfg.step_m, energy_dir)
            s_prep_straight = s
            # split the straight into prep and final by s landmark
            path_land_pts = path_land.points
            last = pts[-1]
            for idx, (x, y, th, s_local, kappa) in enumerate(path_land_pts):
                if idx == 0 and abs(x - last['east']) < 1e-3 and abs(y - last['north']) < 1e-3:
                    continue
                s_abs = s + s_local
                tag = 'prep' if s_abs <= s_prep_straight + cfg.prep_distance + 1e-6 else 'final'
                pts.append(dict(east=x, north=y, heading_std=th,
                                bearing_deg=math.degrees((math.pi / 2 - th) % (2 * math.pi)),
                                s=s_abs, kappa=kappa, tag=tag, terrain=None, altitude=None,
                                clearance=None, throttle=None, speed_kmh=None))
            return pts, dict(s_takeoff=s_takeoff, s_entry=s_entry, s_target=s_target,
                             s_prep_arrival=s_prep_arrival, s_prep_straight=s_prep_straight,
                             s_final_fix=s_prep_straight + cfg.prep_distance,
                             s_threshold=s_prep_straight + cfg.prep_distance + cfg.final_distance,
                             s_aim=s_prep_straight + cfg.prep_distance + cfg.final_distance + landing['touchdown_offset'])

        # Auto-insert energy turns if planned idle deceleration still arrives fast.
        n_turns = 0
        energy_radius = cfg.energy_turn_radius
        decel_distance = cfg.decel_distance_m
        loop_guard = 0
        while True:
            loop_guard += 1
            if loop_guard > 30:
                raise RuntimeError('energy/altitude iteration did not converge')
            pts, landmarks = geometry(n_turns, energy_radius)
            self._altitude_profile(pts, landmarks, start, landing, takeoff_run)
            energy = self._speed_profile(pts, landmarks, start, landing, mode=kind,
                                         decel_distance=decel_distance)
            # A turn must be physically followable at the speed at its entry.
            v_entry = energy.get('entry_speed_kmh', cfg.approach_speed_kmh) / 3.6
            # keep energy-turn bank moderate (~25 deg) so the roll dynamics can
            # settle before the circle; tighter circles at 550+ km/h overshoot.
            needed_radius = v_entry * v_entry / (9.81 * math.tan(math.radians(25.0)))
            if n_turns > 0 and needed_radius > energy_radius + 1.0:
                energy_radius = math.ceil(needed_radius / 100.0) * 100.0
                continue
            if energy['prep_speed_kmh'] <= cfg.approach_speed_kmh + 18 or n_turns >= cfg.max_energy_turns:
                if energy['prep_speed_kmh'] <= cfg.approach_speed_kmh + 40:
                    break
            # Prefer an energy orbit near the airport when terrain allows it;
            # otherwise start reducing throttle earlier instead of circling in a mountain.
            circle_ok = (n_turns < cfg.max_energy_turns
                         and self._circle_is_safe(landing['prep'], landing['theta'],
                                                  energy_radius, landing['prep_alt']))
            if circle_ok:
                n_turns += 1
            else:
                decel_distance += 4000.0
                if decel_distance > 80000.0:
                    break
        warnings = list(energy['warnings']) + list(getattr(self, '_altitude_warnings', []))
        if energy['prep_speed_kmh'] > cfg.approach_speed_kmh + 40:
            warnings.append(f"到达准备段时速度仍高 {energy['prep_speed_kmh']:.0f} km/h")
        # finalize altitude metadata
        for p in pts:
            t = self.terrain.at(p['east'], p['north'])
            p['terrain'] = round(t, 1) if t is not None else None
            if p['terrain'] is not None and p['altitude'] is not None:
                p['clearance'] = round(p['altitude'] - p['terrain'], 1)
        # After liftoff: fly straight ahead to the horizontal runway end, at
        # the planned altitude of the route there (one nearby navigation point),
        # then follow the planned route from that point.
        takeoff_waypoint = None
        if takeoff_run > 0:
            s_tk = landmarks.get('s_takeoff', 0.0)
            gs = self.sc.get('ground_start', {}) or {}
            af = next((a for a in self.sc['airfields'] if a['name'] == gs.get('airfield')),
                      self.sc['airfields'][0])
            hdg = math.radians(af['heading_deg'])
            far_e = af['center'][0] + math.sin(hdg) * af['length'] / 2.0
            far_n = af['center'][1] + math.cos(hdg) * af['length'] / 2.0
            early = [q for q in pts if q['s'] <= s_tk + 8000.0] or pts
            wp = min(early, key=lambda q: (q['east'] - far_e) ** 2 + (q['north'] - far_n) ** 2)
            base_elev = float(start.get('altitude', af['elevation']))
            takeoff_waypoint = dict(name='RWY-END', east=round(far_e, 1),
                                    north=round(far_n, 1),
                                    altitude=round(max(wp['altitude'], base_elev + cfg.takeoff_waypoint_agl_m), 1),
                                    heading_deg=round(float(af['heading_deg']), 2),
                                    s=round(wp['s'], 1))
        plan = dict(
            scenario=self.sc['level'], title=self.sc['title'], mode=kind,
            random_seed=cfg.random_seed,
            target=dict(name=target['name'], east=target['east'], north=target['north'],
                        elevation=target.get('elevation'), source=target.get('source')),
            takeoff_waypoint=takeoff_waypoint,
            attack_heading_deg=round(attack_heading, 2),
            bomb_entry=dict(east=round(entry_e, 1), north=round(entry_n, 1)),
            bomb_target=dict(east=target['east'], north=target['north']),
            bomb_run_length=round(cfg.bomb_run_distance, 1),
            landing=dict(airfield=landing['airfield']['name'], reverse=landing['reverse'],
                         heading_deg=round(landing['land_heading'], 1),
                         threshold=[round(landing['threshold'][0], 1), round(landing['threshold'][1], 1)],
                         prep_start=[round(landing['prep'][0], 1), round(landing['prep'][1], 1)],
                         final_fix=[round(landing['prep'][0] + landing['dir'][0] * 3500, 1),
                                    round(landing['prep'][1] + landing['dir'][1] * 3500, 1)],
                         aim=[round(landing['aim'][0], 1), round(landing['aim'][1], 1)],
                         touchdown_offset_m=round(landing['touchdown_offset'], 1),
                         prep_altitude=round(landing['prep_alt'], 1),
                         min_terrain_margin=round(landing['min_terrain_margin'], 1),
                         airfield_elevation=landing['airfield']['elevation']),
            landmarks={k: round(v, 1) for k, v in landmarks.items()},
            config=asdict(cfg),
            path_length_m=round(pts[-1]['s'], 1),
            energy_turns=n_turns,
            energy_turn_radius_used=round(energy_radius, 1),
            decel_distance_used=round(decel_distance, 1),
            energy=energy,
            warnings=warnings,
            points=pts,
        )
        return plan

    def plan_best(self, mode='air', active_targets=None, removed_targets=(), override_start=None):
        """Nearest feasible dynamic target policy.

        Targets are tried in distance order; a target whose plan has an
        infeasible altitude profile or an unsafe/high-energy approach is skipped
        and the next-nearest candidate is tried. The accepted plan records the
        rejected targets and the reason, so the policy is auditable.
        """
        active = ([self.targets[t] for t in active_targets] if active_targets is not None
                  else list(self.targets.values()))
        active = [t for t in active if t['name'] not in set(removed_targets)]
        if override_start is not None:
            ref = override_start
        elif mode == 'ground':
            ref = self.sc['ground_start']
        else:
            ref = self.sc['air_start']
        active.sort(key=lambda t: math.hypot(t['east'] - ref['east'], t['north'] - ref['north']))
        rejected = []
        for target in active:
            try:
                plan = self.plan(mode=mode, active_targets=[target['name']], override_start=override_start)
            except (RuntimeError, ValueError) as exc:
                rejected.append(dict(name=target['name'], error=str(exc)))
                continue
            okay = (not plan['warnings']
                    and plan['energy']['prep_speed_kmh'] <= self.cfg.approach_speed_kmh + 40)
            if okay:
                plan['target_selection'] = dict(
                    policy='nearest feasible target', rejected=rejected,
                    candidate_order=[t['name'] for t in active])
                return plan
            rejected.append(dict(name=target['name'], warnings=plan['warnings'][:4],
                                 prep_speed_kmh=plan['energy']['prep_speed_kmh']))
        raise RuntimeError('no feasible bombing target: ' + json.dumps(rejected, ensure_ascii=False))

    # ---------- altitude ----------
    def _altitude_profile(self, pts, lm, start, landing, takeoff_run):
        cfg = self.cfg
        n = len(pts)
        s_values = np.array([p['s'] for p in pts])
        east = np.array([p['east'] for p in pts])
        north = np.array([p['north'] for p in pts])
        terrain_at = np.array([_terrain_safe(self.terrain, p['east'], p['north'], 0.0) for p in pts])
        alt = np.zeros(n)
        s_air_start = takeoff_run if takeoff_run > 0 else 0.0
        s_prep = lm['s_prep_arrival']
        s_entry = lm['s_entry']
        s_target = lm['s_target']
        h0 = start['altitude']
        # --- ground roll altitude ---
        if takeoff_run > 0:
            ground_mask = s_values <= s_air_start + 1e-6
            alt[ground_mask] = start['altitude']
        # --- airborne cruise floor before the landing approach ---
        pre_mask = (s_values >= s_air_start - 1e-6) & (s_values < s_prep)
        pre_idx = np.flatnonzero(pre_mask)
        floor_full = np.zeros(n)
        for i in pre_idx:
            e, north_i = float(east[i]), float(north[i])
            t_at = terrain_at[i]
            # local roughness / relief around the path point
            win = self.terrain.window(e, north_i, cfg.terrain_window_m, stride=2)
            if win is None or win.size == 0:
                tmax = t_at
                relief = 0.0
            else:
                tmax = float(win.max())
                relief = float(win.max() - win.min())
            frac = max(0.0, min(1.0, (relief - cfg.flat_relief_m) / max(1.0, cfg.rugged_relief_m - cfg.flat_relief_m)))
            clearance = cfg.low_clearance_m + (cfg.high_clearance_m - cfg.low_clearance_m) * smoothstep(frac)
            # near ground start: clearance grows from zero over 5 km; near approach: relax to min clearance
            if takeoff_run > 0:
                start_blend = smoothstep((s_values[i] - s_air_start) / 5000.0)
            else:
                start_blend = 1.0
            approach_blend = smoothstep((s_prep - s_values[i]) / 4000.0)
            eff_clear = clearance * start_blend
            # On the departure runway the logged/measured runway elevation is
            # authoritative; terrain-grid cells there can be a few metres off
            # (e.g. recorded Denmark runway 50 m vs grid ~62 m).
            if takeoff_run > 0 and s_values[i] <= s_air_start + 1000.0:
                base_t = h0
            else:
                base_t = max(t_at, h0) if takeoff_run > 0 else t_at
            # relax window-max to local terrain near endpoints so a low approach is not forced high
            window_weight = start_blend * approach_blend
            tref = base_t + (max(tmax, base_t) - base_t) * window_weight
            eff = eff_clear * approach_blend + (cfg.min_clearance_m + 20.0) * (1 - approach_blend)
            floor_full[i] = max(tref + eff, base_t + cfg.min_clearance_m * start_blend)
        # bomb run must be level: use maximum safe floor along the 5 km run
        run_mask = (s_values >= s_entry - 1e-6) & (s_values <= s_target + 1e-6)
        run_idx = np.flatnonzero(run_mask)
        # include a 2 km buffer around the bomb run so the plateau blends without
        # creating a one-sample step at entry/exit
        buffer_mask = ((s_values >= s_entry - 2000.0) & (s_values <= s_target + 2000.0)
                       & pre_mask)
        buffer_idx = np.flatnonzero(buffer_mask)
        bomb_alt = float(floor_full[buffer_idx].max()) if len(buffer_idx) else 0.0
        # A high air-start needs enough room to descend to the bomb-run altitude,
        # and the run must leave enough room to climb to the landing intercept.
        if takeoff_run == 0:
            reachable_from_start = h0 - cfg.max_descent_gradient * (s_entry - s_air_start)
            bomb_alt = max(bomb_alt, reachable_from_start)
        reachable_to_prep = landing['prep_alt'] - cfg.max_climb_gradient * (s_prep - s_target) - 5.0
        bomb_alt = max(bomb_alt, reachable_to_prep)
        floor_full[run_idx] = bomb_alt
        # --- slope-limited minimal altitude envelope above the floor ---
        # alt[i] >= floor[i]; adjacent profile slopes are bounded by climb/descent
        # gradients.  Raising from the floor propagates backward before a climb and
        # forward before a descent, so no vertical step remains at endpoints/plateau.
        floor_pre = floor_full[pre_idx].copy().astype(float)
        s_pre = s_values[pre_idx]
        climb_grad, descend_grad = cfg.max_climb_gradient, cfg.max_descent_gradient
        run_positions = [pos for pos, i in enumerate(pre_idx)
                         if s_entry - 1e-6 <= s_values[i] <= s_target + 1e-6]
        self._last_alt_debug = dict(s=s_pre.copy(), floor=floor_pre.copy(), h0=h0,
                                    prep_alt=landing['prep_alt'], bomb_alt=bomb_alt,
                                    run_positions=list(run_positions), a_start=s_air_start,
                                    s_entry=s_entry, s_target=s_target, s_prep=s_prep)
        self._altitude_warnings = []
        floor_pre[run_positions] = bomb_alt
        # Linear program: minimal sum altitude subject to floor, fixed endpoints,
        # level bomb run, and bounded climb/descent gradients.
        m = len(pre_idx)
        if m >= 2:
            bounds = [(float(floor_pre[pos]), None) for pos in range(m)]
            bounds[0] = (float(h0), float(h0))
            bounds[-1] = (float(landing['prep_alt']), float(landing['prep_alt']))
            for pos in run_positions:
                bounds[pos] = (float(bomb_alt), float(bomb_alt))
            conflict = [pos for pos, (lo, hi) in enumerate(bounds)
                        if hi is not None and lo > hi + 1e-6]
            if conflict:
                self._altitude_warnings.append(f"高度约束冲突（{len(conflict)} 个点，floor 高于固定高度）")
            smooth_w = float(cfg.altitude_smoothing_weight)
            cg_limits = np.full(m - 1, float(climb_grad))
            if cfg.climb_capability_enabled:
                for p in range(m - 1):
                    z_est = 0.5 * (floor_pre[p] + floor_pre[p + 1])
                    cap = cfg.climb_capability_margin * self.climb_gradient_capability(z_est)
                    cg_limits[p] = max(0.005, min(float(climb_grad), cap))
            res = None
            for _lp_iter in range(4):
                A = lil_matrix((2 * (m - 1), m), dtype=float)
                b_ub = np.zeros(2 * (m - 1))
                for pos in range(m - 1):
                    ds = max(1e-6, s_pre[pos + 1] - s_pre[pos])
                    # climb: alt[i+1] - alt[i] <= cg_limits[pos] * ds
                    A[2 * pos, pos] = -1.0
                    A[2 * pos, pos + 1] = 1.0
                    b_ub[2 * pos] = cg_limits[pos] * ds
                    # descent: alt[i] - alt[i+1] <= descend_grad * ds
                    A[2 * pos + 1, pos] = 1.0
                    A[2 * pos + 1, pos + 1] = -1.0
                    b_ub[2 * pos + 1] = descend_grad * ds
                if smooth_w > 0 and m >= 3:
                    m_u = m - 2
                    nvar = m + m_u
                    A2 = lil_matrix((2 * (m - 1) + 2 * m_u, nvar), dtype=float)
                    b2 = np.zeros(2 * (m - 1) + 2 * m_u)
                    A2[:2 * (m - 1), :m] = A.tocsr()
                    b2[:2 * (m - 1)] = b_ub
                    for i in range(m_u):
                        r = 2 * (m - 1) + 2 * i
                        A2[r, i] = 1.0; A2[r, i + 1] = -2.0; A2[r, i + 2] = 1.0; A2[r, m + i] = -1.0
                        A2[r + 1, i] = -1.0; A2[r + 1, i + 1] = 2.0; A2[r + 1, i + 2] = -1.0; A2[r + 1, m + i] = -1.0
                    c = np.zeros(nvar)
                    c[:m] = 1.0
                    c[m:] = smooth_w
                    res = linprog(c, A_ub=A2.tocsr(), b_ub=b2, bounds=bounds + [(0.0, None)] * m_u,
                                  method='highs')
                else:
                    res = linprog(np.ones(m), A_ub=A.tocsr(), b_ub=b_ub, bounds=bounds, method='highs')
                if not res.success:
                    break
                alt_try = res.x[:m]
                if not cfg.climb_capability_enabled:
                    break
                new_limits = cg_limits.copy()
                for p in range(m - 1):
                    z_est = 0.5 * (alt_try[p] + alt_try[p + 1])
                    cap = cfg.climb_capability_margin * self.climb_gradient_capability(z_est)
                    new_limits[p] = max(0.005, min(float(climb_grad), cap))
                if float(np.max(np.abs(new_limits - cg_limits))) < 5e-4:
                    break
                cg_limits = new_limits
            if res is not None and res.success:
                alt_s = res.x[:m]
            else:
                alt_s = floor_pre.copy()
                alt_s[0] = max(h0, alt_s[0])
                alt_s[-1] = landing['prep_alt']
                self._altitude_warnings.append(f"高度剖面线性规划不可行: {res.message if res is not None else 'no solution'}")
        else:
            alt_s = floor_pre.copy()
        alt[pre_idx] = alt_s
        # --- energy turns + prep + final approach ---
        prep_alt = landing['prep_alt']
        aim_s = lm['s_aim']
        s_straight = lm['s_prep_straight']
        after = s_values >= s_prep - 1e-6
        for i in np.flatnonzero(after):
            s = s_values[i]
            if s <= s_straight + cfg.prep_distance + 1e-6:
                alt[i] = prep_alt
            else:
                alt[i] = landing['airfield']['elevation'] + max(0.0, aim_s - s) * math.tan(math.radians(cfg.glide_angle_deg))
        alt[0] = h0 if takeoff_run == 0 else start['altitude']
        for i, p in enumerate(pts):
            p['altitude'] = float(alt[i])
        self._last_bomb_alt = bomb_alt
        self._last_prep_alt = prep_alt

    # ---------- speed / throttle / energy ----------
    def _speed_profile(self, pts, lm, start, landing, mode='air', decel_distance=None):
        cfg = self.cfg
        model = self._aircraft_model()
        n = len(pts)
        speed = np.zeros(n)       # m/s
        throttle = np.zeros(n)    # percent 0..100
        warnings = []
        s_values = np.array([p['s'] for p in pts])
        alt = np.array([p['altitude'] for p in pts])
        sin_gamma = np.zeros(n)
        for i in range(n):
            if i == 0:
                sin_gamma[i] = 0.0
            else:
                ds = max(1e-6, s_values[i] - s_values[i - 1])
                sin_gamma[i] = max(-.9, min(.9, (alt[i] - alt[i - 1]) / ds))
        takeoff_run = lm['s_takeoff'] if mode == 'ground' else 0.0
        s_entry = lm['s_entry']
        s_target = lm['s_target']
        s_prep_arrival = lm['s_prep_arrival']
        s_prep_straight = lm['s_prep_straight']
        # deceleration starts a fixed distance before prep straight start (after any future circles)
        # with inserted energy turns, start saving energy before the first turn
        decel_distance = cfg.decel_distance_m if decel_distance is None else decel_distance
        decel_start = min(s_prep_straight - decel_distance,
                          s_prep_arrival - decel_distance)
        app_v = cfg.approach_speed_kmh / 3.6
        # ground takeoff plan speed: rough visual schedule only (sim uses native ground roll)
        if mode == 'ground':
            v = 0.0
            for i in range(n):
                if s_values[i] <= takeoff_run + 1e-6:
                    frac = min(1.0, s_values[i] / max(1.0, takeoff_run))
                    v = 238.0 / 3.6 * math.sqrt(max(0.0, frac))
                    speed[i] = v
                    throttle[i] = 96.0
                else:
                    break
            v = speed[np.searchsorted(s_values, takeoff_run, side='left') - 1] if takeoff_run > 0 else v
            v = max(v, 238.0 / 3.6)
        else:
            v = start.get('ias_kmh', 380.0) / 3.6
            speed[0] = v
        def aero(v, z):
            kmh = v * 3.6
            ratio = kmh / model['lift']['referenceKmh']
            drag = 9.81 * (model['drag']['base'] * ratio * ratio + model['drag']['induced'] / max(.05, ratio * ratio))
            avail = (model['thrust']['acceleration'] * math.exp(-max(0.0, z) / model['thrust']['heightScaleM'])
                     * (1 - model['thrust']['speedLoss'] * min(1.0, kmh / model['referenceKmh'])))
            return drag, avail
        for i in range(1, n):
            ds = s_values[i] - s_values[i - 1]
            if ds <= 0:
                speed[i] = v
                throttle[i] = throttle[i - 1]
                continue
            drag, avail = aero(v, alt[i])
            gamma_term = 9.81 * sin_gamma[i]
            phase_decel = s_values[i] >= decel_start
            if phase_decel:
                # Approach configuration drag (gear, then flaps 33/100).  The JS
                # model adds extraDrag inside pressure*drag; the shared energy fit
                # maps that to 9.81*ratio^2*extraDrag of deceleration.
                extra_drag = 0.0
                if s_values[i] >= s_prep_arrival - 1800.0:
                    extra_drag += .06  # gear down
                    if s_values[i] >= lm['s_final_fix']:
                        extra_drag += .12  # flaps 100 on final
                    else:
                        extra_drag += .04  # flaps 33 during preparation
                drag += 9.81 * extra_drag * (v * 3.6 / model['lift']['referenceKmh']) ** 2
                # before landing: low throttle; if below approach speed hold it with a little power
                if v > app_v:
                    thr = 0.0
                else:
                    thr = max(0.0, min(.9, (drag + gamma_term) / max(.1, avail)))
                    # small speed-hold correction
                    thr = max(0.0, min(.9, thr + .12 * (app_v - v)))
                # target landing speed on final: reduce gradually from approach to landing speed by aim
                if s_values[i] >= lm['s_final_fix']:
                    t = max(0.0, min(1.0, (s_values[i] - lm['s_final_fix']) / max(1.0, lm['s_aim'] - lm['s_final_fix'])))
                    target_v = app_v + ((cfg.landing_speed_kmh / 3.6) - app_v) * t
                    if v > target_v:
                        thr = 0.0
                    else:
                        thr = max(0.0, min(.95, (drag + gamma_term) / max(.1, avail) + .15 * (target_v - v)))
            else:
                cap_v = cfg.speed_limit_kmh / 3.6
                if v < cap_v - 4.0:
                    thr = cfg.cruise_throttle / 100.0
                else:
                    # hold speed limit: PD-like throttle around the cap
                    thr = max(0.0, min(cfg.cruise_throttle / 100.0,
                                           (drag + gamma_term + .9 * (cap_v - v)) / max(.1, avail)))
            accel = avail * thr - drag - gamma_term
            # semi-implicit Euler along s: v dv/ds = accel
            v2 = v * v + 2 * accel * ds
            if v2 <= 0:
                v = 0.0
                warnings.append(f'能量模型中速度归零于 s={s_values[i]:.0f} m')
            else:
                v = math.sqrt(v2)
            if v > cfg.speed_limit_kmh / 3.6:
                v = cfg.speed_limit_kmh / 3.6
            if v < 30:
                warnings.append(f'速度过低 {v*3.6:.0f} km/h at s={s_values[i]:.0f} m')
            speed[i] = v
            throttle[i] = thr * 100.0
        # fill any unused initial speed
        if mode == 'air':
            speed[0] = start.get('ias_kmh', 380.0) / 3.6
            throttle[0] = throttle[1] if n > 1 else 96.0
        # prep speed: first point at prep straight (after energy turns)
        idx_prep = int(np.searchsorted(s_values, s_prep_straight - 1e-6))
        prep_speed = float(speed[min(idx_prep, n - 1)] * 3.6)
        idx_entry = int(np.searchsorted(s_values, s_prep_arrival - 1e-6))
        entry_speed = float(speed[min(idx_entry, n - 1)] * 3.6)
        # write to points
        for i, p in enumerate(pts):
            p['speed_kmh'] = round(float(speed[i] * 3.6), 1)
            p['throttle'] = round(float(throttle[i]), 1)
        idxs = np.linspace(0, n - 1, 12).astype(int)
        summary_samples = [dict(t=round(float(s_values[i]), 1), alt=round(float(alt[i]), 1),
                                speed=round(float(speed[i] * 3.6), 1), throttle=round(float(throttle[i]), 1))
                           for i in idxs]
        # stats
        cruise_mask = (s_values >= (takeoff_run + 200 if mode == 'ground' else 0)) & (s_values <= max(0.0, decel_start))
        high_thr = float(np.mean(throttle[cruise_mask] >= 85.0) * 100) if cruise_mask.any() else 0.0
        return dict(prep_speed_kmh=round(prep_speed, 1),
                    entry_speed_kmh=round(entry_speed, 1),
                    max_speed_kmh=round(float(speed.max() * 3.6), 1),
                    max_climb_rate_m_s=round(float(np.max(sin_gamma * speed)), 2),
                    max_descent_rate_m_s=round(float(np.min(sin_gamma * speed)), 2),
                    near_full_throttle_fraction_before_decel=round(high_thr, 1),
                    decel_start_s=round(float(decel_start), 1), samples=summary_samples,
                    warnings=list(dict.fromkeys(warnings)))

    def _aircraft_model(self):
        # aircraft/il28.js starts with 'const IL28 = ' and ends with ';'
        text = (ROOT / 'aircraft' / 'il28.js').read_text(encoding='utf8')
        return json.loads(text.split('=', 1)[1].strip().removesuffix(';'))

    def climb_gradient_capability(self, altitude_m, ias_kmh=None, throttle_pct=None):
        """Max steady climb gradient from the same IL-28 thrust/drag fit.

        Depends on both pressure altitude (density/thrust lapse) and IAS
        (induced drag + thrust speed-loss); the LP uses a safety margin.
        """
        cfg = self.cfg
        model = self._aircraft_model()
        ias = float(cfg.climb_ias_kmh if ias_kmh is None else ias_kmh)
        thr = float(cfg.climb_throttle_pct if throttle_pct is None else throttle_pct) / 100.0
        ratio = ias / model['lift']['referenceKmh']
        drag = 9.81 * (model['drag']['base'] * ratio * ratio
                       + model['drag']['induced'] / max(.05, ratio * ratio))
        avail = (model['thrust']['acceleration']
                 * math.exp(-max(0.0, float(altitude_m)) / model['thrust']['heightScaleM'])
                 * (1 - model['thrust']['speedLoss'] * min(1.0, ias / model['referenceKmh'])))
        return max(0.0, (avail * thr - drag) / 9.81)

    # ---------- API-ish editing helpers ----------
    def plan_edit(self, plan, edits):
        """Return a copy with manual/API edits applied to landmark coordinates.

        edits may contain:
          target: name -> replan to that active target
          altitude_offset_m: additive cruise/bomb clearance shift (not landing)
          preview_waypoints: informational list appended to plan['api_edits']
        For geometric edits, callers should use replan_from_pose from telemetry.
        """
        import copy
        out = copy.deepcopy(plan)
        edited = []
        if 'target' in edits:
            out = self.plan(mode=out['mode'], active_targets=[edits['target']])
            edited.append('target')
        if 'clearance_offset_m' in edits:
            off = float(edits['clearance_offset_m'])
            for p in out['points']:
                if p['tag'] in ('enroute', 'return', 'bomb_run') and p['altitude'] is not None:
                    p['altitude'] += off
                    if p['terrain'] is not None:
                        p['clearance'] = round(p['altitude'] - p['terrain'], 1)
            edited.append('clearance_offset_m')
        out['api_edits'] = out.get('api_edits', []) + edited
        return out


def load_scenarios():
    return json.loads(SCENARIOS.read_text(encoding='utf8'))['scenarios']


def scenario_config(scenario_id, **overrides):
    """Per-scenario planning config with documented map-size/terrain adjustments."""
    kwargs = {}
    if scenario_id == 'air_ladoga_plain':
        # Low-relief map: wide turns keep the high-speed tracker inside bank margin.
        kwargs.update(turn_radius=10000.0)
    elif scenario_id == 'tunisia_plains':
        # 66 km map: wide high-speed Dubins turns would cross the map boundary.
        kwargs.update(turn_radius=4500.0, speed_limit_kmh=680.0)
    elif scenario_id in ('sinai_high_mixed', 'vietnam_valley'):
        # Medium map / mixed relief: keep the turn bank well inside the tracker's
        # roll authority (about 35 deg nominal at cruise).
        kwargs.update(turn_radius=7200.0, speed_limit_kmh=800.0)
    elif scenario_id == 'afghan_mountain':
        # Extreme relief: allow a steeper energy-limited climb/descent envelope.
        # Energy orbits near the airport are rejected on this terrain; use earlier
        # throttle reduction instead. (Terrain under an orbit was too close.)
        kwargs.update(turn_radius=10000.0, speed_limit_kmh=600.0,
                      max_climb_gradient=.10, max_descent_gradient=.15,
                      max_energy_turns=0, bomb_run_distance=8000.0,
                      valley_routing=True, valley_bombing=True,
                      a_star_cell_m=4096.0, a_star_height_weight=4.0,
                      valley_bomb_weight=20.0)
    kwargs.update(overrides)
    return PlanConfig(**kwargs)
