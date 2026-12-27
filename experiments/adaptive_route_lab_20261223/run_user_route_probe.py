"""Exercise the explicit user-procedure prototype; no existing planner modified."""
import json
import math
from pathlib import Path
import sys
import time

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
from lab.terrain import Terrain
from lab.user_route import (UserConfig, start_point, bombing_goal, return_goal,
                            turn_to_target, recursive_ray, build_navigation_line,
                            approximate_energy)

OUT = HERE / 'out' / 'user_route_probe'


def load_scenario(name):
    if name.startswith('afghan10:'):
        stem = name.split(':', 1)[1]
        base = HERE / 'out' / 'afghan10'
        return (json.loads((base / f'{stem}_scenario.json').read_text(encoding='utf8')),
                json.loads((base / f'{stem}_plan.json').read_text(encoding='utf8')))
    raise ValueError(name)


def run(name, mode, target_index=0):
    sc, plan = load_scenario(name)
    terrain = Terrain(sc['level'])
    cfg = UserConfig()
    rec = dict(case=name, mode=mode, target_index=target_index, steps={})
    t0 = time.time()
    try:
        s = start_point(terrain, sc, mode, cfg=cfg)
        rec['steps']['start'] = s
        tgt = sc['targets'][target_index]
        bomb = bombing_goal(terrain, s, tgt, cfg)
        rec['steps']['bomb_goal'] = bomb
        tg = turn_to_target(terrain, s, bomb['entry'], cfg)
        rec['steps']['turn'] = dict(turn_arc_m=tg['turn_arc_m'], side=tg['side'],
                                    attempts=tg['attempts'], start=tg['start'])
        ray = recursive_ray(terrain, tg['start'], bomb['entry'], cfg)
        rec['steps']['recursive'] = {k: ray.get(k) for k in
                                      ('ok', 'depth', 'reason', 'expanded', 'nodes', 'ray')}
        if ray.get('ok'):
            nav = build_navigation_line(terrain, tg['start'], bomb['entry'], ray, cfg)
            rec['steps']['navigation'] = {k: nav.get(k) for k in
                                           ('ok', 'reason', 'total_horizontal_m', 'final_slope_deg',
                                            'max_segment_slope_deg', 'min_final_clearance_m')}
            if nav.get('ok'):
                rec['steps']['energy'] = approximate_energy(nav['points'], 380, cfg)
        r = return_goal(terrain, s, sc, cfg)
        rec['steps']['return_goal'] = {k: r.get(k) for k in
                                       ('epoint', 'touchdown', 'airfield', 'reverse',
                                        'landing_heading_deg', 'back_m', 'issue')}
    except Exception as exc:
        rec['error'] = str(exc)
    rec['elapsed_s'] = round(time.time() - t0, 2)
    return rec


if __name__ == '__main__':
    OUT.mkdir(parents=True, exist_ok=True)
    cases = [
        ('afghan10:afghan10_dynamic-11832-16132_132084', 'ground'),
        ('afghan10:afghan10_dynamic-11832-16132_132084', 'air'),
    ]
    rows = []
    for name, mode in cases:
        r = run(name, mode)
        rows.append(r)
        print(name, mode, 'elapsed', r['elapsed_s'], 'error', r.get('error'))
        for k in ('start', 'bomb_goal', 'return_goal'):
            print(' ', k, r['steps'].get(k))
        print('  recursive', r['steps'].get('recursive'))
        print('  navigation', r['steps'].get('navigation'))
    (OUT / 'results.json').write_text(json.dumps(rows, ensure_ascii=False, indent=2), encoding='utf8')
