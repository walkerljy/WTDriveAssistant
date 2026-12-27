"""Build reproducible terrain fixtures for the adaptive route lab.

Real data:
  * terrain grids in tools/compass/terrain (all maps)
  * measured runway centers/heights in runway-heights.json
  * air_ladoga runway/targets in flight_records/planner/world.json and the
    measured parking elevation 67.0 m (H 69 - radio 1.96 from 8111 snapshot)

Synthetic fixtures (marked explicitly in scenarios.json):
  * runway orientation/length for measured centers that lack endpoints
  * all airfields/targets on air_afghan
  * target positions on tunisia / avg_egypt_sinai / air_vietnam
"""
import hashlib
import json
import math
import random
import time
from pathlib import Path

import numpy as np
from PIL import Image

ROOT = Path(__file__).resolve().parents[2]
OUT = Path(__file__).resolve().parent / 'data' / 'scenarios.json'
TERRAIN = ROOT / 'tools' / 'compass' / 'terrain'
WORLD = json.loads((ROOT / 'flight_records' / 'planner' / 'world.json').read_text(encoding='utf8'))
MEASURED = json.loads((ROOT / 'runway-heights.json').read_text(encoding='utf8'))
MEASURED = {level:[r for r in (group if isinstance(group,list) else group['airfields'])
                   if r.get('height') is not None] for level,group in MEASURED.items()}
BOUNDS = {'air_ladoga': ((-32768.0, -32768.0), (32768.0, 32768.0)),
          'air_afghan': ((-65536.0, -65536.0), (65536.0, 65536.0)),
          'tunisia': ((-32768.0, -32768.0), (32768.0, 32768.0)),
          'avg_egypt_sinai': ((-65536.0, -65536.0), (65536.0, 65536.0)),
          'air_vietnam': ((-65536.0, -65536.0), (65536.0, 65536.0))}


class Terrain:
    def __init__(self, level):
        self.level = level
        self.meta = json.loads((TERRAIN / f'{level}.json').read_text(encoding='utf8'))
        try:
            catalog = json.loads((TERRAIN / 'catalog.json').read_text(encoding='utf8'))
            self.water_level = catalog.get(level, {}).get('water_level')
        except (OSError, ValueError, KeyError):
            self.water_level = None
        self.img = np.asarray(Image.open(TERRAIN / f'{level}.png'), dtype=np.float32)
        self.lo, self.hi = BOUNDS[level]
        self.cell = self.meta['cell_size']

    def at(self, east, north):
        # Matches tools.compass.terrain_data.TerrainGrid.surface_at:
        # col increases east; row (world Z) increases north in the exported PNG.
        col = int((east - self.meta['origin_x']) / self.cell)
        row = int((north - self.meta['origin_z']) / self.cell)
        if not (0 <= col < self.img.shape[1] and 0 <= row < self.img.shape[0]):
            return None
        value = float(self.img[row, col])
        if value == 0 and self.meta.get('covered_fraction', 1.0) != 1.0:
            return None
        elev = self.meta['height_min'] + value * (self.meta['height_max'] - self.meta['height_min']) / 65535.0
        return max(elev, self.water_level) if self.water_level is not None else elev

    def line_stats(self, east, north, heading, length, samples=21):
        vals = []
        for i in range(samples):
            d = (i / (samples - 1) - .5) * length
            h = math.radians(heading)
            v = self.at(east + math.sin(h) * d, north + math.cos(h) * d)
            if v is None:
                return None
            vals.append(v)
        return dict(mean=float(np.mean(vals)), range=float(max(vals) - min(vals)),
                    max_abs_dev=float(max(abs(v - vals[len(vals) // 2]) for v in vals)))


def best_heading(terrain, center, length, step_deg=5):
    best = None
    for heading in range(0, 180, step_deg):
        stats = terrain.line_stats(center[0], center[1], heading, length)
        if stats is None:
            continue
        score = stats['range'] + 2 * stats['max_abs_dev']
        if best is None or score < best[0]:
            best = (score, heading, stats)
    return best


def sample_targets(terrain, rng, count, reference, min_km, max_km, existing=()):
    lo, hi = terrain.lo, terrain.hi
    result = []
    attempts = 0
    while len(result) < count and attempts < 20000:
        attempts += 1
        east = rng.uniform(lo[0] + .12 * (hi[0] - lo[0]), hi[0] - .12 * (hi[0] - lo[0]))
        north = rng.uniform(lo[1] + .12 * (hi[1] - lo[1]), hi[1] - .12 * (hi[1] - lo[1]))
        elevation = terrain.at(east, north)
        if elevation is None:
            continue
        d = math.hypot(east - reference[0], north - reference[1])
        if not min_km <= d / 1000 <= max_km:
            continue
        if any(math.hypot(east - t['east'], north - t['north']) < 6000 for t in list(existing) + result):
            continue
        result.append(dict(east=round(east, 1), north=round(north, 1),
                           elevation=round(elevation, 1), source='synthetic-seeded'))
    if len(result) < count:
        raise RuntimeError(f'could not sample {count} targets for {terrain.level}')
    return result


def runway_from_center(terrain, name, center, elevation, length, source, heading=None):
    if heading is None:
        best = best_heading(terrain, center, length)
        if best is None:
            raise RuntimeError('no runway heading')
        heading = best[1]
    stats = terrain.line_stats(center[0], center[1], heading, length)
    return dict(name=name, center=[round(center[0], 1), round(center[1], 1)],
                elevation=round(float(elevation), 1), heading_deg=round(float(heading), 1),
                length=round(float(length), 1), source=source,
                terrain_range_along_runway=round(stats['range'], 1) if stats else None)


def add_starts(sc, terrain):
    af = next(a for a in sc['airfields'] if a['name'] == sc['ground_airfield'])
    heading = math.radians(af['heading_deg'])
    dx, dy = math.sin(heading), math.cos(heading)
    te = af['center'][0] - dx * af['length'] / 2
    tn = af['center'][1] - dy * af['length'] / 2
    sc['ground_start'] = dict(east=round(te, 1), north=round(tn, 1), altitude=af['elevation'],
                              heading_deg=af['heading_deg'], ias_kmh=0, airfield=af['name'])
    ae, an = te - dx * 6000, tn - dy * 6000
    ground = terrain.at(ae, an)
    if ground is None:
        ground = terrain.at(te, tn) or af['elevation']
    altitude = max(af['elevation'] + 1200, ground + 500)
    sc['air_start'] = dict(east=round(ae, 1), north=round(an, 1), altitude=round(altitude, 1),
                           heading_deg=af['heading_deg'], ias_kmh=380)
    return sc


def find_afghan_site(terrain, approx, box=2400, length=2400):
    # Search a small region of the real terrain for the flattest runway pad.
    best = None
    for de in range(-box, box + 1, 300):
        for dn in range(-box, box + 1, 300):
            e, n = approx[0] + de, approx[1] + dn
            elev = terrain.at(e, n)
            if elev is None:
                continue
            for heading in range(0, 180, 10):
                stats = terrain.line_stats(e, n, heading, length, samples=17)
                if stats is None:
                    continue
                score = stats['range'] + 1.5 * stats['max_abs_dev']
                if best is None or score < best[0]:
                    best = (score, e, n, elev, heading, stats)
    score, e, n, elev, heading, stats = best
    return dict(name=None, center=[round(e, 1), round(n, 1)], elevation=round(elev, 1),
                heading_deg=float(heading), length=float(length), source='synthetic-site-on-real-terrain',
                terrain_range_along_runway=round(stats['range'], 1))


def build():
    scenarios = {}
    rng = random.Random(20261223)

    # --- real runway/target snapshot: air_ladoga ---
    t = Terrain('air_ladoga')
    (lo, hi) = WORLD['bounds']
    strips = []
    for a, b in WORLD['strips']:
        ae, an = lo[0] + a[0] * (hi[0] - lo[0]), hi[1] - a[1] * (hi[1] - lo[1])
        be, bn = lo[0] + b[0] * (hi[0] - lo[0]), hi[1] - b[1] * (hi[1] - lo[1])
        ce, cn = (ae + be) / 2, (an + bn) / 2
        strips.append(dict(center=[round(ce, 1), round(cn, 1)], elevation=67.0,
                           heading_deg=round(math.degrees(math.atan2(be - ae, bn - an)), 1),
                           length=round(math.hypot(be - ae, bn - an), 1),
                           endpoints=[[round(ae, 1), round(an, 1)], [round(be, 1), round(bn, 1)]],
                           source='actual world.json endpoints; elevation 67.0 from 8111 snapshot H69-radio1.96'))
    for i, s in enumerate(strips):
        s['name'] = f'LADOGA-RW{i+1}'
    lad_targets = []
    for i, (x, y) in enumerate(WORLD['targets']):
        e, n = lo[0] + x * (hi[0] - lo[0]), hi[1] - y * (hi[1] - lo[1])
        lad_targets.append(dict(name=f'LADOGA-T{i+1}', east=round(e, 1), north=round(n, 1),
                                elevation=round(t.at(e, n) or 0, 1), source='actual world.json target'))
    scenarios['air_ladoga_plain'] = add_starts(dict(
        level='air_ladoga', title='平原低地 · Ladoga（真实跑道/目标）', class_='plains',
        bounds=[list(lo), list(hi)], airfields=strips, targets=lad_targets,
        start_mode='ground', ground_airfield=strips[0]['name']), t)

    # --- tunisia: low plains / gentle hills, measured runway centers ---
    t = Terrain('tunisia')
    fields = []
    for i, row in enumerate(MEASURED['tunisia']):
        rw = runway_from_center(t, f'TUNISIA-RW{i+1}', row['center'], row['height'], 2600,
                                'center/elevation measured in runway-heights.json; heading/length synthetic')
        fields.append(rw)
    targets = sample_targets(t, rng, 5, fields[0]['center'], 9, 34)
    for i, tg in enumerate(targets): tg['name'] = f'TUNISIA-T{i+1}'
    scenarios['tunisia_plains'] = add_starts(dict(
        level='tunisia', title='平原/浅丘 · Tunisia（实测机场海拔）', class_='plains',
        bounds=[list(t.lo), list(t.hi)], airfields=fields, targets=targets,
        start_mode='ground', ground_airfield=fields[0]['name']), t)

    # --- avg_egypt_sinai: mixed desert/mountain, high airports 1029 / 1446 m ---
    t = Terrain('avg_egypt_sinai')
    fields = []
    for i, row in enumerate(MEASURED['avg_egypt_sinai']):
        fields.append(runway_from_center(t, f'SINAI-RW{i+1}', row['center'], row['height'], 2800,
                                         'center/elevation measured in runway-heights.json; heading/length synthetic'))
    targets = sample_targets(t, rng, 5, fields[0]['center'], 12, 48)
    for i, tg in enumerate(targets): tg['name'] = f'SINAI-T{i+1}'
    scenarios['sinai_high_mixed'] = add_starts(dict(
        level='avg_egypt_sinai', title='山地/平原混合 · Sinai（1029/1446 m 高机场）', class_='mixed-high',
        bounds=[list(t.lo), list(t.hi)], airfields=fields, targets=targets,
        start_mode='air', ground_airfield=fields[0]['name']), t)

    # --- air_vietnam: steep valleys, measured center 465 m ---
    t = Terrain('air_vietnam')
    fields = []
    for i, row in enumerate(MEASURED['air_vietnam']):
        fields.append(runway_from_center(t, f'VIETNAM-RW{i+1}', row['center'], row['height'], 2400,
                                         'center/elevation measured in runway-heights.json; heading/length synthetic'))
    targets = sample_targets(t, rng, 5, fields[0]['center'], 10, 40)
    for i, tg in enumerate(targets): tg['name'] = f'VIETNAM-T{i+1}'
    scenarios['vietnam_valley'] = add_starts(dict(
        level='air_vietnam', title='山地谷地 · Vietnam（实测 465 m 机场）', class_='mountain-valley',
        bounds=[list(t.lo), list(t.hi)], airfields=fields, targets=targets,
        start_mode='air', ground_airfield=fields[0]['name']), t)

    # --- air_afghan: strongly mountainous; no airport data in repo -> synthetic fixtures ---
    t = Terrain('air_afghan')
    low = find_afghan_site(t, (-11200, -33500), length=2400)
    low['name'] = 'AFGHAN-SYN-LOW'
    high = find_afghan_site(t, (5200, -45800), length=2200)
    high['name'] = 'AFGHAN-SYN-HIGH'
    fields = [low, high]
    targets = sample_targets(t, rng, 5, low['center'], 12, 38)
    for i, tg in enumerate(targets): tg['name'] = f'AFGHAN-T{i+1}'
    scenarios['afghan_mountain'] = add_starts(dict(
        level='air_afghan', title='高海拔山地 · Afghanistan（合成机场/目标）', class_='mountain',
        bounds=[list(t.lo), list(t.hi)], airfields=fields, targets=targets,
        start_mode='air', ground_airfield=low['name']), t)

    out = dict(generated_at=time.strftime('%Y-%m-%d %H:%M:%S'),
               notes=dict(terrain='real exported grids', measured='runway-heights.json centers/heights',
                          synthetic='marked per airfield/target in source fields'),
               scenarios=scenarios)
    OUT.parent.mkdir(parents=True, exist_ok=True)
    OUT.write_text(json.dumps(out, ensure_ascii=False, indent=2), encoding='utf8')
    print('wrote', OUT)
    for sid, sc in scenarios.items():
        print(sid, sc['title'], 'airfields', [(a['name'], a['center'], a['elevation'], a['heading_deg'], a['length'], a.get('terrain_range_along_runway')) for a in sc['airfields']], 'targets', len(sc['targets']))


if __name__ == '__main__':
    build()
