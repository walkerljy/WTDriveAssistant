"""Run reproducible planner + JS-flight co-simulation cases.

Usage:
  python experiments/adaptive_route_lab_20261223/run_experiments.py --air-s1
  python ... --ground-s1
  python ... --air-s2
  python ... --all
"""
import argparse
import json
import math
import pathlib
import sys
import time
import traceback

HERE = pathlib.Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))

from lab.planner import RoutePlanner, load_scenarios, scenario_config
from lab.sim_harness import RouteHarness
from lab.terrain import Terrain
from lab.metrics import compare

OUT = HERE / 'out'
PLANS = OUT / 'plans'
SIMS = OUT / 'sims'


def run_case(sid, mode, seed, max_seconds=1600, force=False):
    PLANS.mkdir(parents=True, exist_ok=True)
    SIMS.mkdir(parents=True, exist_ok=True)
    name = f'{sid}_{mode}_s{seed}'
    plan_file, sim_file = PLANS / f'{name}.json', SIMS / f'{name}.json'
    if not force and plan_file.exists() and sim_file.exists():
        plan = json.loads(plan_file.read_text(encoding='utf8'))
        result = json.loads(sim_file.read_text(encoding='utf8'))
        return plan, result, compare(plan, result), 'cached'
    sc = load_scenarios()[sid]
    cfg = scenario_config(sid, random_seed=seed)
    plan = RoutePlanner(sc, config=cfg).plan_best(mode=mode)
    plan_file.write_text(json.dumps(plan, ensure_ascii=False), encoding='utf8')
    result = RouteHarness(sc, plan, Terrain(sc['level']), sim_file).run(max_seconds=max_seconds)
    return plan, result, compare(plan, result), 'ran'


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--all', action='store_true')
    ap.add_argument('--air-s1', action='store_true')
    ap.add_argument('--ground-s1', action='store_true')
    ap.add_argument('--air-s2', action='store_true')
    ap.add_argument('--force', action='store_true')
    ap.add_argument('--select', default='')
    args = ap.parse_args()
    cases = []
    air_ids = ['air_ladoga_plain', 'tunisia_plains', 'sinai_high_mixed', 'vietnam_valley', 'afghan_mountain']
    ground_ids = ['air_ladoga_plain', 'tunisia_plains', 'sinai_high_mixed', 'vietnam_valley']
    if args.all or args.air_s1:
        cases += [(x, 'air', 1) for x in air_ids]
    if args.all or args.ground_s1:
        cases += [(x, 'ground', 1) for x in ground_ids]
    if args.all or args.air_s2:
        cases += [(x, 'air', 2) for x in air_ids]
    if args.select:
        cases = []
        for item in args.select.split(','):
            sid, mode, seed = item.split(':')
            cases.append((sid, mode, int(seed)))
    if not cases:
        ap.print_help()
        return
    summary = []
    started = time.time()
    for sid, mode, seed in cases:
        name = f'{sid}_{mode}_s{seed}'
        print('\n===', name, flush=True)
        try:
            plan, result, metrics, status = run_case(sid, mode, seed, force=args.force)
            metrics['case'] = name
            metrics['status'] = status
            metrics['target_rejected'] = plan.get('target_selection', {}).get('rejected', [])
            summary.append(metrics)
            print(json.dumps({k: metrics[k] for k in (
                'reason', 'duration', 'final_phase', 'path_length_km', 'energy_turns',
                'sim_min_agl_cruise_m', 'sim_max_bank_deg', 'sim_max_ias_kmh',
                'sim_mean_throttle_pct', 'sim_near_full_throttle_pct',
                'horiz_avg_m', 'horiz_max_m', 'vert_avg_m', 'vert_max_m',
                'stop_minus_aim_m', 'target')}, ensure_ascii=False), flush=True)
        except Exception as exc:
            metrics = dict(case=name, status='ERROR', error=str(exc))
            summary.append(metrics)
            print('ERROR', exc, flush=True)
            traceback.print_exc(limit=2)
    all_path = OUT / 'experiment_runs.json'
    previous = {}
    if all_path.exists():
        try:
            previous = {x['case']: x for x in json.loads(all_path.read_text(encoding='utf8'))}
        except Exception:
            previous = {}
    for m in summary:
        previous[m['case']] = m
    all_path.write_text(json.dumps(sorted(previous.values(), key=lambda x: x['case']),
                                    ensure_ascii=False, indent=2), encoding='utf8')
    print('\nelapsed wall sec', round(time.time()-started, 1), 'wrote', all_path)


if __name__ == '__main__':
    main()
