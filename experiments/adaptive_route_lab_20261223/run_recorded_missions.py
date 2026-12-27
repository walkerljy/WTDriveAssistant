"""Replay real recorded bombing sorties through the adaptive-route lab.

For each selected 8111 flight-log drop event:
  * recover the sortie's ground-start position, takeoff heading, target world
    coordinate and recorded old predicted impact error;
  * build a mission scenario on the terrain map identified for that log;
  * plan it with the new adaptive route planner (and optionally co-simulate).

Map identification was done by matching logged (altitude - radio_altitude)
against all exported terrain grids; see REPORT records section.  Runways are
recovered from the logged ground-roll position/heading; runway length is a
synthetic test value (actual runway endpoints are not in the CSV).
"""
import argparse
import csv
import json
import math
from pathlib import Path

from lab.planner import RoutePlanner, load_scenarios, scenario_config, PlanConfig
from lab.terrain import Terrain
from lab.metrics import compare

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[1]
OUT = HERE / 'out' / 'recorded'

# (file, drop time s, map level)
SELECTED = [
    ('dynamic-11832-16132.csv', 132084.1, 'air_afghan'),
    ('dynamic-11832-16132.csv', 133231.7, 'air_afghan'),
    ('dynamic-3946-10986.csv', 128641.2, 'air_afghan'),
    ('dynamic-10469-516.csv', 140935.0, 'air_vietnam'),
    ('dynamic-26975-16364.csv', 135777.1, 'air_vietnam'),
    ('dynamic-11941-8405.csv', 152639.6, 'air_denmark'),
    ('dynamic-11941-8405.csv', 153854.9, 'air_denmark'),
    ('dynamic-27944-7398.csv', 147158.6, 'air_denmark'),
]

RUNWAYS_EXTRA = {
    'air_denmark': [
        dict(thresh=(-32909, 42106), heading=173.9, elevation=50.0),
        dict(thresh=(-21382, 45439), heading=198.1, elevation=50.0),
    ]
}


def parse_file(name):
    with (ROOT / 'flight_records' / name).open(encoding='utf-8-sig', errors='replace', newline='') as h:
        return list(csv.DictReader(h))


def extract(rows, drop_time):
    idx = next(i for i, r in enumerate(rows)
               if abs(float(r['receive_s']) - drop_time) < .08
               and float(r.get('drop_commands') or 0) > 0)
    drop = rows[idx]
    j = idx
    while j > 0 and rows[j].get('phase') != '启动':
        j -= 1
    k = j
    while k > 0 and rows[k - 1].get('phase') == '启动':
        k -= 1
    seg = rows[k:idx + 1]
    # Ground-roll segment gives takeoff heading and departure point.
    climb = next((i for i, r in enumerate(seg) if r.get('phase') == '爬升'), len(seg) - 1)
    roll = seg[:climb]
    moving = [r for r in roll if r.get('east_m', '') and float(r.get('ias_kmh') or 0) > 5]
    first, last = (moving[0], moving[-1]) if moving else (roll[0], roll[-1])
    e1, n1 = float(first['east_m']), float(first['north_m'])
    e2, n2 = float(last['east_m']), float(last['north_m'])
    heading = math.degrees(math.atan2(e2 - e1, n2 - n1)) % 360
    start = seg[0]
    elevation = float(start['altitude_m']) - float(start['agl_m'])
    # Recover the arrival runway from the recorded approach/rollout geometry
    # (some old sorties returned to a different threshold of the same airfield).
    stop_idx = next((i for i in range(idx, len(rows)) if rows[i].get('phase') == '停稳'), None)
    arrival = None
    landing = None
    if stop_idx is not None:
        stop_row = rows[stop_idx]
        brake_idx = next((i for i in range(idx, stop_idx + 1)
                          if rows[i].get('phase') == '刹车'), None)
        if brake_idx is not None:
            a = rows[brake_idx]
            e1, n1 = float(a['east_m']), float(a['north_m'])
            e2, n2 = float(stop_row['east_m']), float(stop_row['north_m'])
            if math.hypot(e2 - e1, n2 - n1) > 80:
                h = math.degrees(math.atan2(e2 - e1, n2 - n1)) % 360
                elev = float(stop_row['altitude_m']) - float(stop_row['agl_m'])
                landing = dict(landing_heading_deg=round(h, 1),
                               brake_start=[round(e1, 1), round(n1, 1)],
                               stop=[round(e2, 1), round(n2, 1)],
                               rollout_distance_m=round(math.hypot(e2 - e1, n2 - n1), 1),
                               stop_time=float(stop_row['receive_s']), elevation=round(elev, 1))
    return dict(
        drop_time=float(drop['receive_s']),
        start_time=float(start['receive_s']),
        start_east=round(float(start['east_m']), 1),
        start_north=round(float(start['north_m']), 1),
        start_elevation=round(elevation, 1),
        start_altitude=float(start['altitude_m']),
        start_agl=float(start['agl_m']),
        takeoff_heading_deg=round(heading, 1),
        roll_distance_m=round(math.hypot(e2 - e1, n2 - n1), 1),
        target_east=round(float(drop['bomb_east_m']), 1),
        target_north=round(float(drop['bomb_north_m']), 1),
        old_impact_error_m=round(float(drop['impact_error_m']), 1),
        drop_east=round(float(drop['east_m']), 1),
        drop_north=round(float(drop['north_m']), 1),
        drop_altitude_m=round(float(drop['altitude_m']), 1),
        drop_ias_kmh=round(float(drop['ias_kmh']), 1),
        drop_agl_m=round(float(drop['agl_m']), 1),
        old_phase=drop.get('phase'), old_note=drop.get('note'),
        landing=landing,
    )


def runway_from_start(name, start_xy, heading, length, elevation, source):
    h = math.radians(heading)
    dx, dy = math.sin(h), math.cos(h)
    # start_xy is the threshold (where the logged aircraft stood); center lies forward.
    center = [round(start_xy[0] + dx * length / 2, 1), round(start_xy[1] + dy * length / 2, 1)]
    return dict(name=name, center=center, elevation=round(elevation, 1),
                heading_deg=heading, length=length, source=source,
                endpoints=[[start_xy[0], start_xy[1]],
                           [round(start_xy[0] + dx * length, 1), round(start_xy[1] + dy * length, 1)]])


def build_mission(spec, rows, level):
    info = extract(rows, spec[1])
    terrain = Terrain(level)
    file_name = spec[0]
    runways = []
    # Known runways for this map: the logged departure runway plus any
    # additional log-recovered runway on the same map.
    seen = []
    primary_len = 4000 if level == 'air_vietnam' else (3200 if level == 'air_afghan' else 3000)
    primary = runway_from_start(
        level.upper().replace('AIR_', '') + '-REC-DEP',
        (info['start_east'], info['start_north']), info['takeoff_heading_deg'], primary_len,
        info['start_elevation'],
        f'start/elevation/heading from {file_name} @ t={info["start_time"]:.1f}s; length synthetic')
    runways.append(primary)
    seen.append((info['start_east'], info['start_north']))
    if info.get('landing'):
        lh = info['landing']['landing_heading_deg']
        ldir = (math.sin(math.radians(lh)), math.cos(math.radians(lh)))
        b0 = info['landing']['brake_start']
        # threshold ~250 m upwind of the first brake observation
        th = (b0[0] - ldir[0] * 250, b0[1] - ldir[1] * 250)
        arr_len = primary_len
        runways.append(runway_from_start(
            level.upper().replace('AIR_', '') + '-REC-ARR',
            th, lh, arr_len, info['landing']['elevation'],
            f'arrival runway recovered from {file_name} post-drop approach/rollout; threshold ~250m before first brake; length synthetic'))
        seen.append(th)
    for i, rw in enumerate(RUNWAYS_EXTRA.get(level, [])):
        if any(math.hypot(rw['thresh'][0]-p[0], rw['thresh'][1]-p[1]) < 500 for p in seen):
            continue
        runways.append(runway_from_start(
            level.upper().replace('AIR_', '') + f'-REC-RW{len(runways)+1}',
            rw['thresh'], rw['heading'], 3000, rw['elevation'],
            'runway threshold/heading recovered from earlier log sortie; length synthetic'))
        seen.append(rw['thresh'])
    target_name = 'RECORDED-T1'
    target_elev = terrain.at(info['target_east'], info['target_north'])
    lo, hi = terrain.lo, terrain.hi
    mission = dict(
        level=level, title=f'飞行纪录回放 · {file_name} @ {info["drop_time"]:.1f}s',
        class_='recorded-mission', bounds=[list(lo), list(hi)],
        airfields=runways, targets=[dict(
            name=target_name, east=info['target_east'], north=info['target_north'],
            elevation=round(target_elev or 0, 1),
            source=f'actual recorded bomb target from {file_name} @ t={info["drop_time"]:.1f}s')],
        start_mode='ground', ground_airfield=runways[0]['name'],
        ground_start=dict(east=info['start_east'], north=info['start_north'],
                          altitude=info['start_elevation'], heading_deg=info['takeoff_heading_deg'],
                          ias_kmh=0, airfield=runways[0]['name']),
        air_start=dict(east=info['start_east'], north=info['start_north'],
                       altitude=round(info['start_elevation'] + 800, 1),
                       heading_deg=info['takeoff_heading_deg'], ias_kmh=380),
    )
    return mission, info


def mission_config(level):
    if level == 'air_afghan':
        return scenario_config('afghan_mountain')
    if level == 'air_vietnam':
        return scenario_config('vietnam_valley')
    # Denmark: measured flat lowland with long runways; use wider turns than Tunisia.
    return PlanConfig(turn_radius=7200.0, speed_limit_kmh=800.0)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--simulate', action='store_true')
    args = ap.parse_args()
    OUT.mkdir(parents=True, exist_ok=True)
    results = []
    cache = {}
    for spec in SELECTED:
        file_name, drop_t, level = spec
        if file_name not in cache:
            cache[file_name] = parse_file(file_name)
        rows = cache[file_name]
        mission, info = build_mission(spec, rows, level)
        mission_id = f'{level}_{file_name.replace(".csv", "")}_{int(round(drop_t))}'
        planner = RoutePlanner(mission, config=mission_config(level))
        rec = dict(id=mission_id, file=file_name, level=level, info=info)
        try:
            plan = planner.plan_best(mode='ground')
            mission['plan_summary'] = {}
            plan_file = OUT / f'{mission_id}_plan.json'
            plan_file.write_text(json.dumps(plan, ensure_ascii=False), encoding='utf8')
            (OUT / f'{mission_id}_scenario.json').write_text(json.dumps(mission, ensure_ascii=False, indent=2), encoding='utf8')
            rec.update(
                plan=dict(target=plan['target'], length_km=round(plan['path_length_m'] / 1000, 1),
                          energy_turns=plan['energy_turns'], prep_speed_kmh=plan['energy']['prep_speed_kmh'],
                          max_speed_kmh=plan['energy']['max_speed_kmh'],
                          near_full_pct=plan['energy']['near_full_throttle_fraction_before_decel'],
                          landing=plan['landing'], warnings=plan['warnings'],
                          target_selection=plan.get('target_selection', {})),
                status='planned')
            if args.simulate:
                from lab.sim_harness import RouteHarness
                sim = RouteHarness(mission, plan, Terrain(level), OUT / f'{mission_id}_sim.json').run(max_seconds=1800)
                metrics = compare(plan, sim)
                rec.update(status='simulated', metrics=metrics)
                plan['target_selection']['sim_metrics'] = metrics
        except Exception as exc:
            rec.update(status='error', error=str(exc))
        results.append(rec)
        (OUT / 'missions_summary.json').write_text(json.dumps(results, ensure_ascii=False, indent=2), encoding='utf8')
        print('\n', mission_id, rec['status'])
        print('  old:', {k: info[k] for k in ('start_time', 'drop_time', 'start_east', 'start_north',
                                             'start_elevation', 'takeoff_heading_deg', 'target_east',
                                             'target_north', 'drop_altitude_m', 'drop_ias_kmh',
                                             'old_impact_error_m')})
        if 'plan' in rec:
            p = rec['plan']
            print('  new plan:', p['target']['name'], p['length_km'], 'km', 'turns', p['energy_turns'],
                  'prepV', p['prep_speed_kmh'], 'maxV', p['max_speed_kmh'],
                  'nearfull', p['near_full_pct'], 'land', p['landing']['airfield'],
                  p['landing']['reverse'], 'warn', p['warnings'])
            if 'metrics' in rec:
                m = rec['metrics']
                print('  sim:', m['reason'], m['duration'], m['final_phase'], 'avgH', m['horiz_avg_m'],
                      'maxH', m['horiz_max_m'], 'avgZ', m['vert_avg_m'], 'maxZ', m['vert_max_m'],
                      'minAGL', m['sim_min_agl_cruise_m'], 'maxBank', m['sim_max_bank_deg'],
                      'avgThr', m['sim_mean_throttle_pct'], 'stop-aim', m['stop_minus_aim_m'])
        else:
            print('  error:', rec.get('error'))


if __name__ == '__main__':
    main()
