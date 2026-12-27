"""Plan (and optionally simulate) the three recorded Afghan missions with:

* a 10 degree standard glide path;
* full landing configuration and an aim point search (300, 600, ... m past the
  threshold), so the touchdown aim can be moved farther from the runway end
  when the closer one fails terrain/approach checks;
* a terrain-feasible attack-heading search (15 degree candidates): the existing
  planner's shortest Dubins attack heading may demand an impossible initial
  climb out of the Afghan valley, even with a valid 10 degree approach.
  Among zero-warning plans the shortest route is retained.
"""
import argparse
import json
import math
from pathlib import Path

from lab.planner import RoutePlanner, PlanConfig, dir_from_bearing
from lab.terrain import Terrain
from lab.sim_harness import RouteHarness
from lab.metrics import compare
from run_recorded_missions import parse_file, build_mission, SELECTED

HERE = Path(__file__).resolve().parent
OUT = HERE / 'out' / 'afghan10'


def afghan10_config():
    return PlanConfig(
        turn_radius=10000.0, bank_limit_deg=48.0, speed_limit_kmh=600.0,
        cruise_throttle=96.0, approach_speed_kmh=240.0, landing_speed_kmh=220.0,
        glide_angle_deg=10.0, final_distance=5000.0, prep_distance=3500.0,
        bomb_run_distance=8000.0, valley_routing=True, valley_bombing=True,
        a_star_cell_m=4096.0, a_star_height_weight=4.0, valley_bomb_weight=20.0,
        touchdown_offset=300.0,
        touchdown_offset_options=(300.0, 600.0, 900.0, 1200.0, 1500.0),
        runway_end_margin=150.0,
        low_clearance_m=80.0, high_clearance_m=180.0, terrain_window_m=800.0,
        min_clearance_m=50.0, decel_distance_m=12000.0, max_energy_turns=0,
        max_climb_gradient=.18, max_descent_gradient=.30,
        pitch_floor_deg=-25.0, elevation_down_limit=20.0,
        flare_descent_lead_s=4.0, flare_vy_cap=8.0,
        random_seed=0,
    )


def find_terrain_feasible_plan(scenario, *, simulate=False, verbose=True):
    rows, info = None, None
    best = None
    failed = []
    cfg = afghan10_config()
    for bearing in range(0, 360, 15):
        planner = RoutePlanner(scenario, config=cfg)

        def attack(dep, target, b=float(bearing), p=planner):
            dx, dy = dir_from_bearing(b)
            ee = target['east'] - dx * p.cfg.bomb_run_distance
            nn = target['north'] - dy * p.cfg.bomb_run_distance
            if not p._inside_bounds(ee, nn, margin=300) or p.terrain.at(ee, nn) is None:
                raise RuntimeError('no attack heading candidate')
            return (0.0, b, ee, nn), 0.0

        planner._attack_options = attack
        try:
            plan = planner.plan(mode='ground', active_targets=['RECORDED-T1'])
        except Exception as exc:
            failed.append(dict(bearing=bearing, error=str(exc)))
            continue
        ok = (not plan['warnings']
              and plan['energy']['prep_speed_kmh'] <= cfg.approach_speed_kmh + 40.0
              and not getattr(planner, '_altitude_warnings', []))
        if ok:
            plan['attack_search'] = dict(
                policy='shortest zero-warning plan among 15-degree attack headings',
                chosen_attack_heading_deg=float(bearing),
                candidates_checked=bearing // 15 + 1,
                feasible_headings=[bearing],
            )
            if best is None or plan['path_length_m'] < best[0]:
                best = (plan['path_length_m'], bearing, plan, planner)
            if verbose:
                print(f'  heading {bearing:3d}: OK len={plan["path_length_m"]/1000:.1f} km '
                      f'land={plan["landing"]["airfield"]} off={plan["landing"]["touchdown_offset_m"]}', flush=True)
        else:
            failed.append(dict(bearing=bearing, warnings=(plan.get('warnings') or [])[:2],
                               energy_warnings=(plan.get('energy', {}).get('warnings') or [])[:2]))
    if best is None:
        raise RuntimeError('no zero-warning terrain-feasible attack heading: ' + json.dumps(failed[:5], ensure_ascii=False))
    plan = best[2]
    plan['attack_search']['feasible_headings'] = sorted(
        [b for b in range(0, 360, 15) if not any(f.get('bearing') == b for f in failed)])
    plan['attack_search']['rejected_headings'] = failed
    plan['target_selection'] = dict(
        policy='shortest path among zero-warning 10-degree routes (attack heading search)',
    )
    return plan, best[1]


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--simulate', action='store_true')
    args = ap.parse_args()
    OUT.mkdir(parents=True, exist_ok=True)
    cache = {}
    summary = []
    for file_name, drop_t, level in SELECTED[:3]:
        if file_name not in cache:
            cache[file_name] = parse_file(file_name)
        rows = cache[file_name]
        mission, info = build_mission((file_name, drop_t, level), rows, level)
        mission_id = f'afghan10_{file_name.replace(".csv", "")}_{int(round(drop_t))}'
        print('\n###', mission_id, flush=True)
        plan, bearing = find_terrain_feasible_plan(mission)
        plan['afghan10_policy'] = dict(glide_angle_deg=10.0, approach_speed_kmh=240.0,
                                       landing_speed_kmh=220.0,
                                       touchdown_offset_m=plan['landing'].get('touchdown_offset_m'))
        pf = OUT / f'{mission_id}_plan.json'
        sf = OUT / f'{mission_id}_scenario.json'
        pf.write_text(json.dumps(plan, ensure_ascii=False), encoding='utf8')
        sf.write_text(json.dumps(mission, ensure_ascii=False, indent=2), encoding='utf8')
        rec = dict(id=mission_id, file=file_name, level=level, info=info,
                   plan=dict(target=plan['target'], length_km=round(plan['path_length_m'] / 1000, 1),
                             landing=plan['landing'], energy_turns=plan['energy_turns'],
                             warnings=plan['warnings'],
                             attack_heading=plan['attack_heading_deg']),
                   status='planned')
        if args.simulate:
            print('  simulating ...', flush=True)
            sim = RouteHarness(mission, plan, Terrain(level), OUT / f'{mission_id}_sim.json').run(max_seconds=1800)
            metrics = compare(plan, sim)
            rec.update(status='simulated', metrics=metrics)
        summary.append(rec)
        (OUT / 'afghan10_summary.json').write_text(json.dumps(summary, ensure_ascii=False, indent=2), encoding='utf8')
        print('  best heading', bearing, 'len', rec['plan']['length_km'], 'km; landing',
              rec['plan']['landing']['airfield'], rec['plan']['landing']['reverse'],
              'offset', rec['plan']['landing'].get('touchdown_offset_m'), 'status', rec['status'], flush=True)
        if 'metrics' in rec:
            m = rec['metrics']
            print('  sim:', m['reason'], m['duration'], 's', m['final_phase'], 'avgZ', m['vert_avg_m'],
                  'maxZ', m['vert_max_m'], 'stop-aim', m['stop_minus_aim_m'], flush=True)


if __name__ == '__main__':
    main()
