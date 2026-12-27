"""Build a self-contained offline 3D route viewer (Canvas2D, no external JS)."""
import json
import math
from pathlib import Path

import numpy as np
from PIL import Image

from lab.departure_search import terrain_at
from lab.planner import load_scenarios
from lab.terrain import Terrain
from lab.metrics import compare

HERE = Path(__file__).resolve().parent
OUT = HERE / 'out'
PLANS = OUT / 'plans'
SIMS = OUT / 'sims'
GRID = 41


def compact_plan(plan):
    pts = [[round(p['east'], 1), round(p['north'], 1), round(p['altitude'], 1)]
           for p in plan['points'][::2]]
    p = plan['points'][-1]
    if pts[-1] != [round(p['east'], 1), round(p['north'], 1), round(p['altitude'], 1)]:
        pts.append([round(p['east'], 1), round(p['north'], 1), round(p['altitude'], 1)])
    return dict(
        points=pts, target=plan['target'], landing=plan['landing'],
        bomb_entry=plan['bomb_entry'], bomb_target=plan['bomb_target'],
        attack_heading_deg=plan['attack_heading_deg'],
        energy_turns=plan['energy_turns'], path_length_km=round(plan['path_length_m'] / 1000, 2),
        energy=dict(prep_speed_kmh=plan['energy']['prep_speed_kmh'],
                    max_speed_kmh=plan['energy']['max_speed_kmh'],
                    near_full_throttle_fraction_before_decel=plan['energy']['near_full_throttle_fraction_before_decel']),
        glide_angle_deg=plan.get('config', {}).get('glide_angle_deg'),
        approach_speed_kmh=plan.get('config', {}).get('approach_speed_kmh'),
        landing_speed_kmh=plan.get('config', {}).get('landing_speed_kmh'),
        touchdown_offset_m=plan.get('landing', {}).get('touchdown_offset_m'),
        warnings=plan['warnings'], target_selection=plan.get('target_selection', {}),
    )


def compact_sim(result):
    step = max(1, len(result['trace']) // 1300)
    trace = result['trace']
    indices = set(range(0, len(trace), step))
    if trace:
        indices.add(len(trace) - 1)
    indices.update(i for i in range(1, len(trace)) if trace[i]['phase'] != trace[i-1]['phase'])
    pts = [[round(r['east'], 1), round(r['north'], 1), round(r['height'], 1),
            r['phase'], round(r['ias'], 1), round(r['throttle'], 1), round(r['agl'], 1), r['t']]
           for r in (trace[i] for i in sorted(indices))]
    return dict(points=pts, phases=result['phases'], events=result['events'],
                reason=result['reason'], duration=result['duration'],
                final_phase=result['final_phase'])


def terrain_mesh(level, airports=None):
    t = Terrain(level)
    resized = np.asarray(Image.fromarray(t.img).resize((GRID, GRID), Image.Resampling.BILINEAR),
                         dtype=np.float32)
    heights = np.round(t.height_min + resized * t.height_range / 65535.0, 1)
    if t.water_level is not None:
        heights = np.maximum(heights, float(t.water_level))
    # Cut the coarse display mesh down to surveyed runway elevation in an apron
    # around each runway; otherwise ridges interpolated across kilometres bury
    # the airport (Afghanistan appeared ~200 m underground in the display).
    if airports:
        ee = t.lo[0] + np.arange(GRID)[None, :] * (t.hi[0] - t.lo[0]) / (GRID - 1)
        nn = t.lo[1] + np.arange(GRID)[:, None] * (t.hi[1] - t.lo[1]) / (GRID - 1)
        for af in airports:
            cx, cy = af['center']; h = math.radians(af['heading_deg'])
            dx, dy = math.sin(h), math.cos(h); de = ee - cx; dn = nn - cy
            along = de * dx + dn * dy; cross = -de * dy + dn * dx
            a_out = np.maximum(0.0, np.abs(along) - af['length'] / 2.0 - 1200.0)
            c_out = np.maximum(0.0, np.abs(cross) - 1200.0)
            w = np.clip(1.0 - np.hypot(a_out, c_out) / 2500.0, 0.0, 1.0)
            heights = heights - w * np.maximum(0.0, heights - af['elevation'])
    heights = np.round(heights, 1).tolist()
    return dict(bounds=[[t.lo[0], t.lo[1]], [t.hi[0], t.hi[1]]], size=GRID,
                heights=heights, min=round(float(np.min(heights)), 1),
                max=round(float(np.max(heights)), 1), water_level=t.water_level)


def trial_mesh(scenario, cases, size=65):
    """Use a common local frame and sample the original height grid directly."""
    t = Terrain(scenario['level'])
    points = np.array([p[:2] for c in cases for path in (c['plan'], c['sim']) for p in path['points']]
                      + [p for a in scenario['airfields'] for p in a['endpoints']])
    lo = np.maximum(points.min(axis=0) - 3500.0, t.lo)
    hi = np.minimum(points.max(axis=0) + 3500.0, np.array(t.hi) - 1.0)
    e, n = np.meshgrid(np.linspace(lo[0], hi[0], size), np.linspace(lo[1], hi[1], size))
    z = terrain_at(t, e, n)
    if not np.isfinite(z).all():
        return terrain_mesh(scenario['level'], scenario['airfields'])
    # Match the simulator's runway rectangle and blend near its edge. First
    # overlapping runway wins, as in RouteHarness.true_ground.
    applied = np.zeros(z.shape, dtype=bool)
    for rw in scenario['airfields']:
        angle = math.radians(rw['heading_deg'])
        de, dn = e - rw['center'][0], n - rw['center'][1]
        along = np.abs(de * math.sin(angle) + dn * math.cos(angle))
        cross = np.abs(de * math.cos(angle) - dn * math.sin(angle))
        edge = np.maximum(0, np.maximum(along - rw['length']/2 - 300, cross - 80))
        mask = (edge < 300) & ~applied
        z[mask] = rw['elevation'] + (z[mask] - rw['elevation']) * edge[mask] / 300
        applied |= mask
    return dict(bounds=[lo.tolist(), hi.tolist()], size=size, heights=z.round(1).tolist(),
                min=round(float(z.min()), 1), max=round(float(z.max()), 1), water_level=t.water_level)


def build_data():
    scenarios = load_scenarios()
    cases = []
    levels = {}
    # First put the real flight-record replays (new planner + new JS simulation)
    # at the top of the viewer, so opening the HTML directly shows the new results.
    recorded_dir = OUT / 'recorded'
    recorded_cases = []
    trial_dir = OUT / 'flight_trials'
    trial_cases = []
    trial_summary = []
    trial_summary_file = trial_dir / 'summary.json'
    if trial_summary_file.exists() and (trial_dir / 'scenario.json').exists():
        sc = json.loads((trial_dir / 'scenario.json').read_text(encoding='utf8'))
        trial_summary = json.loads(trial_summary_file.read_text(encoding='utf8'))
        trial_summary.sort(key=lambda r: (not r.get('qualified', False), not r.get('complete', False),
                                           'planning_error' in r, r.get('duration_s', math.inf), r['id']))
        tkey = f'trials:{sc["level"]}'
        for trial in trial_summary:
            ident = trial['id']
            pf, sf = trial_dir / f'{ident}_plan.json', trial_dir / f'{ident}_sim.json'
            if 'planning_error' in trial or not (pf.exists() and sf.exists()):
                continue
            plan = json.loads(pf.read_text(encoding='utf8'))
            sim = json.loads(sf.read_text(encoding='utf8'))
            if trial['qualified']:
                status = '达标'
            elif not trial['complete']:
                status = '未完成'
            elif trial['max_ias_kmh'] > trial['ias_limit_kmh']:
                status = '完成但超速'
            else:
                status = '完成但余量不足'
            trial['status'] = status
            trial['viewer_id'] = len(trial_cases)
            trial_cases.append(dict(label=f"阿富汗 · 无武器全流程 {ident.upper()} · {status} · {sim['duration']:.1f}s",
                                    level=tkey, terrain_level=sc['level'], mode='ground', seed=0,
                                    title=sc['title'], flight_trial=trial, plan=compact_plan(plan),
                                    sim=compact_sim(sim), metrics=compare(plan, sim),
                                    airports=sc['airfields'], targets=sc['targets'], exag=4.0,
                                    ground_start=sc['ground_start'], air_start=sc['air_start']))
        if trial_cases:
            levels[tkey] = trial_mesh(sc, trial_cases)
    # Keep previous Afghan 10-degree diagnoses, including traces up to failure.
    afghan10_cases = []
    afghan10_dir = OUT / 'afghan10'
    for pf in sorted(afghan10_dir.glob('*_plan.json')):
        mid = pf.name[:-len('_plan.json')]
        scf = afghan10_dir / f'{mid}_scenario.json'
        sf = afghan10_dir / f'{mid}_sim.json'
        if not scf.exists():
            continue
        plan = json.loads(pf.read_text(encoding='utf8'))
        sc = json.loads(scf.read_text(encoding='utf8'))
        sim = json.loads(sf.read_text(encoding='utf8')) if sf.exists() else None
        # The heading search's raw failed-candidate list is long and technical;
        # the HTML summary only needs the chosen policy/heading.
        plan['target_selection'] = {
            'policy': plan.get('attack_search', {}).get(
                'policy', 'shortest zero-warning 10-degree route')}
        tkey = f'afghan10:{sc["level"]}'
        if tkey not in levels:
            levels[tkey] = terrain_mesh(sc['level'], sc.get('airfields'))
        td = plan.get('landing', {}).get('touchdown_offset_m')
        time_label = sc['title'].split(' · ')[-1]
        label = (f"阿富汗10°旧诊断 · {time_label} · "
                 + (f"联仿 {sim['reason']} / {sim['duration']:.1f}s" if sim else f"接地点+{td:.0f}m（仅规划）"))
        afghan10_cases.append(dict(
            id=len(afghan10_cases), label=label, level=tkey, terrain_level=sc['level'],
            mode='ground', seed=0, title=sc['title'], recorded=True, plan_only=sim is None,
            plan=compact_plan(plan), sim=compact_sim(sim) if sim else None, metrics=compare(plan, sim) if sim else None,
            airports=sc['airfields'], targets=sc['targets'], exag=8.0,
            ground_start=sc['ground_start'], air_start=sc['air_start'],
            rejected=plan.get('attack_search', {}).get('rejected_headings', [])[:6],
        ))
    for pf in sorted(recorded_dir.glob('*_plan.json')):
        mid = pf.name[:-len('_plan.json')]
        sf, scf = recorded_dir / f'{mid}_sim.json', recorded_dir / f'{mid}_scenario.json'
        if not sf.exists() or not scf.exists():
            continue
        plan = json.loads(pf.read_text(encoding='utf8'))
        sim = json.loads(sf.read_text(encoding='utf8'))
        sc = json.loads(scf.read_text(encoding='utf8'))
        tkey = f'rec:{sc["level"]}'
        if tkey not in levels:
            levels[tkey] = terrain_mesh(sc['level'], sc.get('airfields'))
        m = compare(plan, sim)
        label = f"纪录回放 · {sc['level'].replace('air_', '').capitalize()} · {sc['title'].split(' · ')[-1]} · 新规划+新模拟"
        recorded_cases.append(dict(
            id=len(recorded_cases), label=label, level=tkey, terrain_level=sc['level'],
            mode='ground', seed=1, title=sc['title'], recorded=True,
            plan=compact_plan(plan), sim=compact_sim(sim), metrics=m,
            airports=sc['airfields'], targets=sc['targets'], exag=8.0,
            ground_start=sc['ground_start'], air_start=sc['air_start'],
            rejected=plan.get('target_selection', {}).get('rejected', []),
        ))
    selected = []
    for sid in ['air_ladoga_plain', 'tunisia_plains', 'sinai_high_mixed', 'vietnam_valley', 'afghan_mountain']:
        selected.append((sid, 'air', 1))
    for sid in ['air_ladoga_plain', 'tunisia_plains', 'sinai_high_mixed', 'vietnam_valley']:
        selected.append((sid, 'ground', 1))
    for sid in ['air_ladoga_plain', 'tunisia_plains', 'sinai_high_mixed', 'vietnam_valley', 'afghan_mountain']:
        selected.append((sid, 'air', 2))
    for sid, mode, seed in selected:
        name = f'{sid}_{mode}_s{seed}'
        pf, sf = PLANS / f'{name}.json', SIMS / f'{name}.json'
        if not pf.exists() or not sf.exists():
            continue
        plan = json.loads(pf.read_text(encoding='utf8'))
        sim = json.loads(sf.read_text(encoding='utf8'))
        sc = scenarios[sid]
        m = compare(plan, sim)
        levels[sid] = terrain_mesh(sc['level'], sc.get('airfields'))
        label = f"{sc['title'].split(' · ')[0]} · {'空中' if mode == 'air' else '地面'}起点 · seed{seed}"
        cases.append(dict(
            id=len(cases), label=label, level=sid, terrain_level=sc['level'], mode=mode, seed=seed, title=sc['title'],
            plan=compact_plan(plan), sim=compact_sim(sim), metrics=m,
            airports=sc['airfields'], targets=sc['targets'], exag=8.0,
            ground_start=sc['ground_start'], air_start=sc['air_start'],
            rejected=plan.get('target_selection', {}).get('rejected', []),
        ))
    # Put recorded cases first and make their ids contiguous in final order.
    cases = trial_cases + afghan10_cases + recorded_cases + cases
    for i, c in enumerate(cases):
        c['id'] = i
    return dict(generated=__import__('time').strftime('%Y-%m-%d %H:%M:%S'),
                 levels=levels, cases=cases, flight_trials=trial_summary)


def make_html(data):
    tpl = (HERE / 'viewer_template.html').read_text(encoding='utf8')
    payload = json.dumps(data, ensure_ascii=False, separators=(',', ':')).replace('</', '<\\/')
    return tpl.replace('__VIEWER_DATA__', payload)


if __name__ == '__main__':
    data = build_data()
    html = make_html(data)
    target = OUT / 'route_viewer_3d.html'
    target.parent.mkdir(parents=True, exist_ok=True)
    target.write_text(html, encoding='utf8')
    print('wrote', target, 'bytes', target.stat().st_size, 'cases', len(data['cases']),
          'levels', len(data['levels']))
