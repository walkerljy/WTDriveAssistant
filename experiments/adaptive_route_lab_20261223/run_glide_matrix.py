"""Glide-slope x IAS x airport-elevation matrix using the project JS flight model.

Each run starts on a 5 km straight final approach, already aligned, with gear
down / flaps 100 (full landing configuration, held constant for the study).
It measures whether the aircraft can hold the chosen
IAS and vertical path, whether it lands/stops without crashing, and how it
tracks the approach.  It is a model study, not real-game flight data.
"""
import argparse
import bisect
import json
import math
import sys
import time
from pathlib import Path

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[1]
sys.path.insert(0, str(HERE))

from lab.terrain import Terrain
from lab.sim_harness import RouteHarness

OUT = HERE / 'out' / 'glide_matrix'
AIRFRAME = json.loads((ROOT / 'aircraft' / 'il28.js').read_text(encoding='utf8').split('=', 1)[1].strip().removesuffix(';'))

# center/elevation/heading/length; elevation is metres MSL.
AIRPORTS = [
    dict(id='ladoga_67', label='Ladoga 67 m', level='air_ladoga',
         center=(-9231.4, -2373.8), elevation=67.0, heading=0.0, length=3200.0),
    dict(id='vietnam_465', label='Vietnam 465 m', level='air_vietnam',
         center=(-48748.6, -53970.0), elevation=465.0, heading=75.0, length=2400.0),
    dict(id='sinai_1029', label='Sinai 1029 m', level='avg_egypt_sinai',
         center=(-39549.6, -53008.8), elevation=1028.7, heading=10.0, length=2800.0),
    dict(id='sinai_1446', label='Sinai 1446 m', level='avg_egypt_sinai',
         center=(-58161.4, -53759.6), elevation=1446.0, heading=60.0, length=2800.0),
    dict(id='afghan_1969', label='Afghan recorded 1969 m', level='air_afghan',
         center=(41714.7, -53387.4), elevation=1969.0, heading=166.2, length=3200.0),
    dict(id='afghan_2220', label='Afghan high 2220 m', level='air_afghan',
         center=(4000.0, -47000.0), elevation=2219.6, heading=110.0, length=2200.0),
]
ANGLES = [3.0, 4.0, 5.0, 6.0, 7.0, 8.0]
SPEEDS = [220.0, 240.0, 260.0, 280.0, 300.0]
FINAL_DISTANCE = 5000.0
TOUCHDOWN_OFFSET = 300.0


def choose_landing_heading(ap, terrain):
    """Pick the clearer of the two runway ends by checking the 5 km final at 5 deg."""
    best = None
    for heading in (ap['heading'] % 360, (ap['heading'] + 180) % 360):
        h = math.radians(heading)
        dx, dy = math.sin(h), math.cos(h)
        cx, cy = ap['center']
        threshold = (cx - dx * ap['length'] / 2, cy - dy * ap['length'] / 2)
        aim = (threshold[0] + dx * TOUCHDOWN_OFFSET, threshold[1] + dy * TOUCHDOWN_OFFSET)
        start = (threshold[0] - dx * FINAL_DISTANCE, threshold[1] - dy * FINAL_DISTANCE)
        total = FINAL_DISTANCE + TOUCHDOWN_OFFSET
        margins = []
        for k in range(0, 51):
            e = start[0] + (aim[0] - start[0]) * k / 50
            n = start[1] + (aim[1] - start[1]) * k / 50
            z = ap['elevation'] + (total - total * k / 50) * math.tan(math.radians(5.0))
            t = terrain.at(e, n)
            if t is not None:
                margins.append(z - t)
        score = min(margins) if margins else -1e9
        if best is None or score > best[0]:
            best = (score, heading)
    return best[1], best[0]


def make_plan(ap, level, heading, angle_deg, speed_kmh, *,
              fixed_throttle=None, pitch_floor_deg=None, elevation_down_limit=None,
              flare_descent_lead_s=None, flare_vy_cap=None,
              max_path_gamma=None, max_vertical_speed=None, steady_throttle=None):
    terrain = Terrain(level)
    h = math.radians(heading)
    dx, dy = math.sin(h), math.cos(h)
    cx, cy = ap['center']
    threshold = (cx - dx * ap['length'] / 2, cy - dy * ap['length'] / 2)
    aim = (threshold[0] + dx * TOUCHDOWN_OFFSET, threshold[1] + dy * TOUCHDOWN_OFFSET)
    start = (threshold[0] - dx * FINAL_DISTANCE, threshold[1] - dy * FINAL_DISTANCE)
    total = FINAL_DISTANCE + TOUCHDOWN_OFFSET
    slope = math.tan(math.radians(angle_deg))
    init_pitch_deg = 0.0
    init_vy_m_s = 0.0
    # Steady-glide throttle baseline from the same IL-28 energy fit used by the
    # planner.  This isolates "can the airframe hold this speed?" from a poor
    # arbitrary baseline in the speed-hold loop.  Feedback still trims around it.
    ratio = speed_kmh / AIRFRAME['lift']['referenceKmh']
    guess_flap = 100.0  # study the final landing configuration at a constant flap setting
    extra = .06 + .12 * guess_flap / 100.0  # gear down + flap drag approximation
    drag = 9.81 * (AIRFRAME['drag']['base'] * ratio * ratio
                   + AIRFRAME['drag']['induced'] / max(.05, ratio * ratio)
                   + extra * ratio * ratio)
    avail = (AIRFRAME['thrust']['acceleration']
             * math.exp(-max(0.0, ap['elevation'] + (total / 2) * slope) / AIRFRAME['thrust']['heightScaleM'])
             * (1 - AIRFRAME['thrust']['speedLoss'] * min(1.0, speed_kmh / AIRFRAME['referenceKmh'])))
    baseline_thr = max(0.0, min(100.0, (drag - 9.81 * math.sin(math.radians(angle_deg)))
                                / max(.1, avail) * 100.0))
    if fixed_throttle is not None:
        baseline_thr = float(fixed_throttle)
    points = []
    s = 0.0
    while s <= total + 1e-6:
        frac = s / total
        e = start[0] + (aim[0] - start[0]) * frac
        n = start[1] + (aim[1] - start[1]) * frac
        z = ap['elevation'] + (total - s) * slope
        points.append(dict(east=e, north=n, s=s, altitude=z, bearing_deg=heading,
                           heading_std=math.radians(90.0 - heading), kappa=0.0,
                           speed_kmh=speed_kmh, throttle=baseline_thr, tag='final',
                           terrain=terrain.at(e, n) or 0.0,
                           clearance=(z - (terrain.at(e, n) or z))))
        s += 50.0
    if points[-1]['s'] < total:
        s = total
        points.append(dict(east=aim[0], north=aim[1], s=s, altitude=ap['elevation'],
                           bearing_deg=heading, heading_std=math.radians(90.0 - heading),
                           kappa=0.0, speed_kmh=speed_kmh, throttle=baseline_thr, tag='final',
                           terrain=terrain.at(aim[0], aim[1]) or 0.0, clearance=0.0))
    airfield = dict(name='GLIDE-WAYPOINT', center=[cx, cy], elevation=ap['elevation'],
                    heading_deg=ap['heading'], length=ap['length'],
                    source='lab airport fixture; runway endpoints synthetic/measured as in REPORT')
    landing = dict(airfield=airfield['name'], reverse=None, heading_deg=heading,
                   threshold=[threshold[0], threshold[1]],
                   prep_start=[start[0], start[1]],
                   final_fix=[start[0], start[1]],
                   aim=[aim[0], aim[1]],
                   prep_altitude=ap['elevation'] + total * slope,
                   min_terrain_margin=min(p['clearance'] for p in points),
                   airfield_elevation=ap['elevation'])
    scenario = dict(
        level=level, title=f'{ap["label"]} · {angle_deg:g}° / {speed_kmh:g} km/h',
        class_='glide-envelope', bounds=[list(terrain.lo), list(terrain.hi)],
        airfields=[airfield],
        targets=[dict(name='APPROACH-ONLY', east=aim[0], north=aim[1],
                      elevation=ap['elevation'], source='dummy for harness')],
        start_mode='air', ground_airfield=airfield['name'],
        ground_start=dict(east=threshold[0], north=threshold[1], altitude=ap['elevation'],
                          heading_deg=heading, ias_kmh=0, airfield=airfield['name']),
        air_start=dict(east=start[0], north=start[1],
                       altitude=ap['elevation'] + total * slope,
                       heading_deg=heading, ias_kmh=speed_kmh),
    )
    if steady_throttle is not None:
        from lab.glide_model import speed_for_throttle, steady
        for p in points:
            v = speed_for_throttle(steady_throttle, p['altitude'], angle_deg)
            if v is not None:
                p['speed_kmh'] = v
                p['throttle'] = steady_throttle * 100.0
        baseline_thr = steady_throttle * 100.0
        st0 = steady(points[0]['speed_kmh'], points[0]['altitude'], angle_deg)
        if st0 is not None:
            init_pitch_deg = -angle_deg + st0['alpha_deg']
        init_vy_m_s = -(points[0]['speed_kmh'] / 3.6) * math.exp(points[0]['altitude'] / 18000.0) * math.sin(math.radians(angle_deg))
    config = dict(turn_radius=2600.0, bank_limit_deg=48.0, speed_limit_kmh=max(600.0, speed_kmh),
                  cruise_throttle=96.0, approach_speed_kmh=speed_kmh,
                  landing_speed_kmh=speed_kmh, decel_distance_m=1000.0,
                  energy_turn_radius=2000.0, energy_turns=0)
    if fixed_throttle is not None:
        config['fixed_throttle'] = float(fixed_throttle)
    if pitch_floor_deg is not None:
        config['pitch_floor_deg'] = float(pitch_floor_deg)
    if elevation_down_limit is not None:
        config['elevation_down_limit'] = float(elevation_down_limit)
    if flare_descent_lead_s is not None:
        config['flare_descent_lead_s'] = float(flare_descent_lead_s)
    if flare_vy_cap is not None:
        config['flare_vy_cap'] = float(flare_vy_cap)
    if max_path_gamma is not None:
        config['max_path_gamma'] = float(max_path_gamma)
    if max_vertical_speed is not None:
        config['max_vertical_speed_m_s'] = float(max_vertical_speed)
    plan = dict(
        scenario=level, title=scenario['title'], mode='air', random_seed=0,
        target=dict(name='APPROACH-ONLY', east=aim[0], north=aim[1],
                    elevation=ap['elevation'], source='dummy'),
        attack_heading_deg=heading, bomb_entry=dict(east=start[0], north=start[1]),
        bomb_target=dict(east=aim[0], north=aim[1]), bomb_run_length=0.0,
        landing=landing,
        landmarks=dict(s_takeoff=0.0, s_entry=1e12, s_target=1e12,
                       s_prep_arrival=0.0, s_prep_straight=0.0,
                       s_final_fix=0.0, s_threshold=FINAL_DISTANCE,
                       s_aim=total),
        config=config,
        path_length_m=total, energy_turns=0,
        energy=dict(prep_speed_kmh=speed_kmh, max_speed_kmh=speed_kmh,
                    near_full_throttle_fraction_before_decel=0.0,
                    max_climb_rate_m_s=0.0, max_descent_rate_m_s=-speed_kmh / 3.6 * math.sin(math.radians(angle_deg))),
        warnings=[], points=points,
        sim_initial=dict(gear=100.0, flaps=100.0, throttle=baseline_thr,
                         pitch_deg=init_pitch_deg, vy_m_s=init_vy_m_s),
        glidestudy=dict(angle_deg=angle_deg, speed_kmh=speed_kmh, airport=ap['id'],
                        elevation_m=ap['elevation'], landing_heading_deg=heading,
                        touchdown_needed_m=total, start_altitude_m=ap['elevation'] + total * slope,
                        baseline_throttle_pct=round(baseline_thr, 1)),
    )
    return scenario, plan


def analyse(plan, result, ap, angle, speed):
    tr = result.get('trace', [])
    final_rows = [r for r in tr if r['phase'] == '五边']
    landing_rows = [r for r in tr if r['phase'] in ('五边', '拉平')]
    speeds = [r['ias'] for r in final_rows]
    # planned target speed at the same progress (constant in the original
    # matrices, altitude-dependent in the steady-formula tests)
    plan_ss = [p['s'] for p in plan['points']]
    plan_vs = [p['speed_kmh'] for p in plan['points']]
    def planned_speed(s):
        if not plan_ss:
            return speed
        j = min(len(plan_ss) - 1, bisect.bisect_left(plan_ss, s))
        if j == 0:
            return plan_vs[0]
        s0, s1 = plan_ss[j - 1], plan_ss[j]
        w = 0.0 if s1 <= s0 else max(0.0, min(1.0, (s - s0) / (s1 - s0)))
        return plan_vs[j - 1] + (plan_vs[j] - plan_vs[j - 1]) * w
    errors = [r['ias'] - planned_speed(r['path_s']) for r in final_rows]
    slope = math.tan(math.radians(angle))
    total = FINAL_DISTANCE + TOUCHDOWN_OFFSET
    vert = []
    for r in final_rows:
        s = max(0.0, min(total, r['path_s']))
        z = ap['elevation'] + (total - s) * slope
        vert.append(r['height'] - z)
    thr = [r['throttle'] for r in final_rows]
    # descent rate from altitude over time
    desc = []
    for a, b in zip(final_rows[-20:-1], final_rows[-19:]):
        dt = b['t'] - a['t']
        if dt > 0:
            desc.append(-(b['height'] - a['height']) / dt)
    thr0 = sum(1 for x in thr if x <= 1.0) / len(thr) * 100 if thr else None
    thr100 = sum(1 for x in thr if x >= 95.0) / len(thr) * 100 if thr else None
    # stop position along the runway direction from threshold
    last = tr[-1] if tr else None
    h = math.radians(plan['landing']['heading_deg'])
    th = plan['landing']['threshold']
    stop_x = ((last['east'] - th[0]) * math.sin(h) + (last['north'] - th[1]) * math.cos(h)) if last else None
    crashed = any(r.get('crashed') for r in tr) or result['reason'] == 'crashed' or result['final_phase'] not in ('刹车', '停稳')
    return dict(
        airport=ap['id'], elevation_m=ap['elevation'], angle_deg=angle, speed_kmh=speed,
        reason=result['reason'], final_phase=result['final_phase'], duration_s=result['duration'],
        crashed=crashed, full_stop=(result['reason'] == 'stopped'),
        min_ias=max(0.0, min(speeds)) if speeds else None,
        max_ias=max(speeds) if speeds else None,
        mean_ias_error_kmh=round(sum(errors) / len(errors), 1) if errors else None,
        mean_abs_ias_error_kmh=round(sum(abs(x) for x in errors) / len(errors), 1) if errors else None,
        max_abs_ias_error_kmh=round(max((abs(x) for x in errors), default=0), 1) if errors else None,
        mean_throttle_pct=round(sum(thr) / len(thr), 1) if thr else None,
        throttle_zero_pct=round(thr0, 1) if thr0 is not None else None,
        throttle_full_pct=round(thr100, 1) if thr100 is not None else None,
        mean_abs_vert_error_m=round(sum(abs(x) for x in vert) / len(vert), 1) if vert else None,
        max_abs_vert_error_m=round(max((abs(x) for x in vert), default=0), 1) if vert else None,
        max_descent_rate_m_s=round(max(desc), 2) if desc else None,
        approach_min_agl_m=round(min(r['agl'] for r in final_rows), 1) if final_rows else None,
        stop_x_from_threshold_m=round(stop_x, 1) if stop_x is not None else None,
        runway_length_m=ap['length'],
        runway_excursion=(stop_x is not None and (stop_x < 0 or stop_x > ap['length'] - 100)),
        glide_start_altitude_m=round(ap['elevation'] + total * slope, 1),
    )


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--only', default='', help='airport ids comma separated, e.g. ladoga_67,afghan_1969')
    ap.add_argument('--angles', default='')
    ap.add_argument('--speeds', default='')
    ap.add_argument('--limit', type=int, default=0)
    ap.add_argument('--tag', default='glide_matrix')
    ap.add_argument('--fixed-throttle', action='store_true')
    ap.add_argument('--pitch-floor', type=float, default=None)
    ap.add_argument('--elevation-down', type=float, default=None)
    ap.add_argument('--flare-lead', type=float, default=None)
    ap.add_argument('--flare-cap', type=float, default=None)
    ap.add_argument('--max-gamma', type=float, default=None)
    ap.add_argument('--max-vs', type=float, default=None)
    ap.add_argument('--steady-u', type=float, default=None)
    args = ap.parse_args()
    out_dir = HERE / 'out' / args.tag
    out_dir.mkdir(parents=True, exist_ok=True)
    angles = [float(x) for x in args.angles.split(',')] if args.angles else ANGLES
    speeds = [float(x) for x in args.speeds.split(',')] if args.speeds else SPEEDS
    only = set(args.only.split(',')) if args.only else None
    results_file = out_dir / 'results.json'
    existing = {}
    if results_file.exists():
        try:
            for r in json.loads(results_file.read_text(encoding='utf8')):
                existing[(r['airport'], r['angle_deg'], r['speed_kmh'])] = r
        except Exception:
            existing = {}
    start_wall = time.time()
    count = 0
    for airport in AIRPORTS:
        if only and airport['id'] not in only:
            continue
        terrain = Terrain(airport['level'])
        heading, corridor_score = choose_landing_heading(airport, terrain)
        print(f"\nAIRPORT {airport['id']} {airport['label']} elev={airport['elevation']} chosen_landing_heading={heading} corridor_min_at_5deg={corridor_score:.1f}m", flush=True)
        for angle in angles:
            line = []
            for speed in speeds:
                key = (airport['id'], angle, speed)
                if key in existing and not args.limit:
                    r = existing[key]
                else:
                    scenario, plan = make_plan(
                        airport, airport['level'], heading, angle, speed,
                        fixed_throttle=(0.0 if args.fixed_throttle else None),
                        pitch_floor_deg=args.pitch_floor,
                        elevation_down_limit=args.elevation_down,
                        flare_descent_lead_s=args.flare_lead,
                        flare_vy_cap=args.flare_cap,
                        max_path_gamma=args.max_gamma,
                        max_vertical_speed=args.max_vs,
                        steady_throttle=args.steady_u)
                    sim = RouteHarness(scenario, plan, terrain, None).run(max_seconds=300.0)
                    r = analyse(plan, sim, airport, angle, speed)
                    r['chosen_landing_heading_deg'] = heading
                    r['corridor_score_at_5deg_m'] = round(corridor_score, 1)
                    existing[key] = r
                    count += 1
                    # incremental save after every combo
                    results_file.write_text(json.dumps(sorted(existing.values(), key=lambda x: (x['airport'], x['angle_deg'], x['speed_kmh'])),
                                                       ensure_ascii=False, indent=2), encoding='utf8')
                ok = 'OK' if r['full_stop'] else 'FAIL'
                line.append(f"{speed:.0f}:{ok} vErr{r['mean_abs_ias_error_kmh']} zErr{r['mean_abs_vert_error_m']} thr{r['mean_throttle_pct']}")
                if args.limit and count >= args.limit:
                    print('limit reached', flush=True)
                    print('elapsed', round(time.time() - start_wall, 1), 's')
                    return
            print(f"  {angle:g}deg | " + ' | '.join(line), flush=True)
    print('\nelapsed wall', round(time.time() - start_wall, 1), 's; combos', len(existing), 'saved', results_file)


if __name__ == '__main__':
    main()
