"""Build the self-contained aircraft-view flight playback HTML.

Payload contains every successfully simulated recorded/lab flight: terrain mesh,
runways, targets, downsampled full-state trace (10-ish Hz => 5 Hz samples),
phase times and bomb events.  Plan-only Afghan10 cases are intentionally not
playable because they have no completed simulation yet.
"""
import json
import math
import time
from pathlib import Path

import numpy as np
from PIL import Image

from lab.planner import load_scenarios
from lab.terrain import Terrain

HERE = Path(__file__).resolve().parent
OUT = HERE / 'out'
GRID = 65
SAMPLE_DT = 0.2
AIRFRAME = json.loads((HERE / 'lab' / 'airframe_il28.json').read_text(encoding='utf8'))


def terrain_mesh(level, airports=None):
    t = Terrain(level)
    resized = np.asarray(Image.fromarray(t.img).resize((GRID, GRID), Image.Resampling.BILINEAR),
                         dtype=np.float32)
    heights = np.round(t.height_min + resized * t.height_range / 65535.0, 1)
    if t.water_level is not None:
        heights = np.maximum(heights, float(t.water_level))
    # A coarse display mesh smears nearby ridges over the runway (Afghanistan
    # was ~200 m wrong over the airport, making the camera look underground).
    # Lower the display mesh around each known runway to its surveyed elevation
    # (blended apron); the simulation itself uses raw Terrain + runway ground.
    lo, hi = t.lo, t.hi
    if airports:
        ee = lo[0] + np.arange(GRID)[None, :] * (hi[0] - lo[0]) / (GRID - 1)
        nn = lo[1] + np.arange(GRID)[:, None] * (hi[1] - lo[1]) / (GRID - 1)
        for af in airports:
            cx, cy = af['center']; h = math.radians(af['heading_deg'])
            dx, dy = math.sin(h), math.cos(h)
            de = ee - cx; dn = nn - cy
            along = de * dx + dn * dy
            cross = -de * dy + dn * dx
            a_out = np.maximum(0.0, np.abs(along) - af['length'] / 2.0 - 1200.0)
            c_out = np.maximum(0.0, np.abs(cross) - 1200.0)
            dist = np.hypot(a_out, c_out)
            w = np.clip(1.0 - dist / 2500.0, 0.0, 1.0)
            # only cut terrain that stands above the runway elevation
            cut = w * np.maximum(0.0, heights - af['elevation'])
            heights = heights - cut
    heights = np.round(heights, 1).tolist()
    return dict(bounds=[[t.lo[0], t.lo[1]], [t.hi[0], t.hi[1]]], size=GRID,
                heights=heights, min=round(float(np.min(heights)), 1),
                max=round(float(np.max(heights)), 1),
                water_level=t.water_level,
                elev30=float(t.at(0.0, 0.0) or 0.0))


def compact_trace(rows):
    """[t,east,north,height,ias,throttle,gear,flaps,pitch,roll,yaw,agl] at ~5 Hz."""
    out = []
    next_t = 0.0
    last_t = rows[-1]['t'] if rows else 0.0
    for r in rows:
        if r['t'] + 1e-6 < next_t:
            continue
        out.append([round(r['t'], 2), round(r['east'], 1), round(r['north'], 1),
                    round(r['height'], 1), round(r['ias'], 1), round(r['throttle'], 1),
                    round(r['gear'], 0), round(r['flaps'], 0),
                    round(r['pitch'], 2), round(r['roll'], 2), round(r['yaw'], 2),
                    round(r['agl'], 1)])
        next_t = r['t'] + SAMPLE_DT
    if rows and (not out or abs(out[-1][0] - last_t) > 1e-3):
        r = rows[-1]
        out.append([round(r['t'], 2), round(r['east'], 1), round(r['north'], 1),
                    round(r['height'], 1), round(r['ias'], 1), round(r['throttle'], 1),
                    round(r['gear'], 0), round(r['flaps'], 0),
                    round(r['pitch'], 2), round(r['roll'], 2), round(r['yaw'], 2),
                    round(r['agl'], 1)])
    return out


def local_patch(level, east, north, radius=9000.0, size=65):
    """Fine terrain patch around a failure/crash point for visual inspection."""
    t = Terrain(level)
    xs = np.linspace(east - radius, east + radius, size)
    ys = np.linspace(north - radius, north + radius, size)
    h = np.zeros((size, size), dtype=float)
    for j, n in enumerate(ys):
        for i, e in enumerate(xs):
            h[j, i] = t.at(float(e), float(n)) or 0.0
    return dict(bounds=[[east - radius, north - radius], [east + radius, north + radius]],
                size=size, heights=np.round(h, 1).tolist(),
                min=round(float(h.min()), 1), max=round(float(h.max()), 1),
                water_level=t.water_level)


def compact_case(case_id, label, title, level, mode, plan, sim, scenario, plan_only=False):
    events = sim.get('events', []) if sim else []
    bombs = []
    for ev in events:
        if ev.get('event') in ('drop_bomb_series', 'drop_bomb', 'bomb_drop'):
            detail = ev.get('detail') if isinstance(ev.get('detail'), dict) else {}
            bombs.append(dict(time=round(ev['time'], 2),
                              east=detail.get('east'), north=detail.get('north'),
                              height=detail.get('height'), ias=detail.get('ias')))
    phases = sim.get('phases', []) if sim else []
    target = plan['target']
    landing = plan.get('landing', {})
    # Designed route (full planned 3D polyline, thinned to roughly 250 m).
    plan_path = [[round(p['east'], 1), round(p['north'], 1), round(p['altitude'], 1)]
                 for p in plan.get('points', [])[::5]]
    if plan.get('points'):
        lastp = plan['points'][-1]
        last = [round(lastp['east'], 1), round(lastp['north'], 1), round(lastp['altitude'], 1)]
        if not plan_path or plan_path[-1] != last:
            plan_path.append(last)
    # Simulated route thinned to ~1 s for the route overlay; actual aircraft
    # position is still taken from the 5 Hz full-state trace.
    sim_path = []
    if sim:
        next_t = 0.0
        for r in sim['trace']:
            if r['t'] + 1e-6 >= next_t:
                sim_path.append([round(r['east'], 1), round(r['north'], 1),
                                 round(r['height'], 1), round(r['t'], 2)])
                next_t = r['t'] + 1.0
        if sim['trace'] and (not sim_path or abs(sim_path[-1][3] - sim['trace'][-1]['t']) > 1e-3):
            r = sim['trace'][-1]
            sim_path.append([round(r['east'], 1), round(r['north'], 1),
                             round(r['height'], 1), round(r['t'], 2)])
    return dict(
        id=case_id, label=label, title=title, level=level, terrain_level=scenario['level'],
        mode=mode, plan_only=plan_only,
        duration=round(float(sim['duration']), 2) if sim else round(float(plan['path_length_m']) / 200.0, 2),
        reason=sim.get('reason') if sim else 'plan-only', final_phase=sim.get('final_phase') if sim else '',
        airports=scenario['airfields'], targets=scenario['targets'], target=target,
        landing=dict(airfield=landing.get('airfield'), reverse=landing.get('reverse'),
                     heading_deg=landing.get('heading_deg'), aim=landing.get('aim'),
                     final_fix=landing.get('final_fix'), prep_start=landing.get('prep_start'),
                     prep_altitude=landing.get('prep_altitude'),
                     touchdown_offset_m=landing.get('touchdown_offset_m'),
                     airfield_elevation=landing.get('airfield_elevation')),
        attack_heading_deg=plan.get('attack_heading_deg'),
        plan_length_km=round(plan['path_length_m'] / 1000.0, 1),
        glide_angle_deg=plan.get('config', {}).get('glide_angle_deg'),
        approach_speed_kmh=plan.get('config', {}).get('approach_speed_kmh'),
        landing_speed_kmh=plan.get('config', {}).get('landing_speed_kmh'),
        trace=compact_trace(sim['trace']) if sim else [],
        plan_path=plan_path,
        sim_path=sim_path,
        phases=[dict(time=round(float(p['time']), 2), phase=p['phase']) for p in phases],
        bombs=bombs,
        energy_turns=plan.get('energy_turns', 0),
        ground_start=scenario.get('ground_start'), air_start=scenario.get('air_start'),
    )


def build_data():
    cases, levels = [], {}
    level_sources = {}
    airports_by_level = {}
    recorded_dir = OUT / 'recorded'
    for pf in sorted(recorded_dir.glob('*_plan.json')):
        mid = pf.name[:-len('_plan.json')]
        sf, scf = recorded_dir / f'{mid}_sim.json', recorded_dir / f'{mid}_scenario.json'
        if not (sf.exists() and scf.exists()):
            continue
        plan = json.loads(pf.read_text(encoding='utf8'))
        sim = json.loads(sf.read_text(encoding='utf8'))
        sc = json.loads(scf.read_text(encoding='utf8'))
        time_label = sc['title'].split(' · ')[-1]
        label = f"纪录回放 · {sc['level'].replace('air_', '').capitalize()} · {time_label} · {plan['target']['name']}"
        cases.append(compact_case(len(cases), label, sc['title'], sc['level'], 'ground',
                                  plan, sim, sc))
        level_sources[sc['level']] = sc['level']
        airports_by_level.setdefault(sc['level'], []).extend(sc.get('airfields', []))
    n_recorded = len(cases)
    scenarios = load_scenarios()
    selected = []
    for sid in ['air_ladoga_plain', 'tunisia_plains', 'sinai_high_mixed', 'vietnam_valley', 'afghan_mountain']:
        selected.append((sid, 'air', 1))
    for sid in ['air_ladoga_plain', 'tunisia_plains', 'sinai_high_mixed', 'vietnam_valley']:
        selected.append((sid, 'ground', 1))
    for sid in ['air_ladoga_plain', 'tunisia_plains', 'sinai_high_mixed', 'vietnam_valley', 'afghan_mountain']:
        selected.append((sid, 'air', 2))
    for sid, mode, seed in selected:
        name = f'{sid}_{mode}_s{seed}'
        pf, sf = OUT / 'plans' / f'{name}.json', OUT / 'sims' / f'{name}.json'
        if not (pf.exists() and sf.exists()):
            continue
        plan = json.loads(pf.read_text(encoding='utf8'))
        sim = json.loads(sf.read_text(encoding='utf8'))
        sc = scenarios[sid]
        label = f"{sc['title'].split(' · ')[0]} · {'空中' if mode == 'air' else '地面'}起点 · {plan['target']['name']} · seed{seed}"
        cases.append(compact_case(len(cases), label, sc['title'], sid, mode, plan, sim, sc))
        level_sources[sid] = sc['level']
        airports_by_level.setdefault(sc['level'], []).extend(sc.get('airfields', []))
    # Afghan 10-degree diagnostic replays: include even if the JS simulation
    # ends in a crash / telemetry release, so the user can inspect the planned
    # route, the flown route and all states up to the failure point.
    afghan_cases = []
    afghan_dir = OUT / 'afghan10'
    if afghan_dir.exists():
        for pf in sorted(afghan_dir.glob('*_plan.json')):
            mid = pf.name[:-len('_plan.json')]
            sf, scf = afghan_dir / f'{mid}_sim.json', afghan_dir / f'{mid}_scenario.json'
            if not (sf.exists() and scf.exists()):
                continue
            plan = json.loads(pf.read_text(encoding='utf8'))
            sim = json.loads(sf.read_text(encoding='utf8'))
            sc = json.loads(scf.read_text(encoding='utf8'))
            time_label = sc['title'].split(' · ')[-1]
            label = (f"阿富汗10°诊断回放 · {time_label} · 联仿止于{sim['duration']:.0f}s"
                     f"（{sim['reason']}）")
            cc = compact_case(0, label, sc['title'], sc['level'], 'ground', plan, sim, sc)
            cc['diagnostic'] = True
            cc['failed'] = sim.get('reason') != 'stopped'
            if cc['failed'] and sim.get('trace'):
                last = sim['trace'][-1]
                cc['patch'] = local_patch(sc['level'], last['east'], last['north'])
            afghan_cases.append(cc)
            level_sources[sc['level']] = sc['level']
            airports_by_level.setdefault(sc['level'], []).extend(sc.get('airfields', []))
    if afghan_cases:
        cases = cases[:n_recorded] + afghan_cases + cases[n_recorded:]
    for key, actual in level_sources.items():
        levels[key] = terrain_mesh(actual, airports_by_level.get(actual))
    for i, c in enumerate(cases):
        c['id'] = i
    return dict(generated=time.strftime('%Y-%m-%d %H:%M:%S'), cases=cases, levels=levels,
                airframe=AIRFRAME,
                sample_dt=SAMPLE_DT)


def make_html(data):
    tpl = (HERE / 'playback_template.html').read_text(encoding='utf8')
    payload = json.dumps(data, ensure_ascii=False, separators=(',', ':')).replace('</', '<\\/')
    return tpl.replace('__PLAYBACK_DATA__', payload)


if __name__ == '__main__':
    data = build_data()
    target = OUT / 'flight_playback.html'
    target.write_text(make_html(data), encoding='utf8')
    print('wrote', target, 'bytes', target.stat().st_size, 'cases', len(data['cases']),
          'levels', len(data['levels']))
    print('case rows', [(c['id'], c['label'].split(' · ')[0], len(c['trace']), c['duration']) for c in data['cases'][:8]])
