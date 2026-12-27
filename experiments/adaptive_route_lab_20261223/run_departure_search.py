"""Compare unarmed departure/climb candidates from one existing game replay."""
import argparse
from dataclasses import asdict, replace
from functools import partial
import json
import math
from pathlib import Path

from lab.departure_search import SearchConfig, search
from lab.path_pilot import PathPilot, clamp
from lab.sim_harness import RouteHarness
from lab.terrain import Terrain

HERE = Path(__file__).resolve().parent
OUT = HERE / 'out' / 'departure_search'
REPLAY = HERE / 'out' / 'afghan10' / 'afghan10_dynamic-11832-16132_132084_sim.json'


class DeparturePilot(PathPilot):
    """Replay the same simulator takeoff, then track just the local climb."""

    def __init__(self, profiles, plan, *, reference, handoff, **kwargs):
        super().__init__(profiles, plan, **kwargs)
        self.reference_rows = reference
        self.handoff = handoff
        self.reference_idx = 0

    def guide(self, sample, x, y, h):
        if sample.at < self.handoff:
            return self._takeoff_waypoint_guide(sample, h)
        self.phase = '离场试飞'
        self.note = 'terrain/energy departure reference'
        self.configure(False, 0)
        self.power(95.0)
        rows = self.reference_rows
        # Search locally and only forward. A loop revisiting the same lat/lon
        # must stay on the correct pass rather than skip to a later lap.
        self.reference_idx = min(range(self.reference_idx, min(len(rows), self.reference_idx + 31)),
            key=lambda i: ((rows[i]['east'] - sample.east)**2 + (rows[i]['north'] - sample.north)**2))
        p = rows[self.reference_idx]
        bearing = math.radians(p['heading'])
        de, dn = sample.east - p['east'], sample.north - p['north']
        right_e, right_n = math.cos(bearing), -math.sin(bearing)
        lateral = de*right_e + dn*right_n
        p0 = self._prev_guide_pos
        if p0 is not None and 0 < sample.at - p0[2] < 1:
            lateral_rate = ((sample.east - p0[0])*right_e + (sample.north - p0[1])*right_n) / (sample.at - p0[2])
            self._lat_rate = .85*self._lat_rate + .15*lateral_rate
        self._prev_guide_pos = sample.east, sample.north, sample.at
        bank = clamp(p['bank'] + math.degrees(math.atan2(-.014*lateral - .35*self._lat_rate, 9.81)), -28, 28)
        vy = (sample.tas / 3.6 * math.sin(math.radians(p['gamma']))
              + clamp((p['height'] - sample.height)/5, -5, 5))
        # Avoid trying to recover altitude by pulling harder if actual IAS falls.
        vy = min(vy, 3 + max(0, sample.ias - 245)*.50)
        _, bank, pitch = self.attitude(sample, sample.yaw + math.radians(bank/1.6), vy, False, h)
        return bearing, bank, pitch


def validate_in_js(terrain, result, handoff, gate):
    stem = REPLAY.name.removesuffix('_sim.json')
    plan = json.loads(REPLAY.with_name(f'{stem}_plan.json').read_text(encoding='utf8'))
    sc = json.loads(REPLAY.with_name(f'{stem}_scenario.json').read_text(encoding='utf8'))
    pilot = partial(DeparturePilot, reference=result['trace'], handoff=handoff)
    e, n, h = gate

    def checkpoint(row):
        return (row['t'] >= handoff and row['height'] >= h and not row['ground']
                and math.hypot(row['east'] - e, row['north'] - n) <= 900)

    sim = RouteHarness(sc, plan, terrain, pilot_factory=pilot).run(
        max_seconds=handoff + result['trace'][-1]['t'] + 30, stop_when=checkpoint)
    rows = [r for r in sim['trace'] if r['t'] >= handoff]
    reached = sim['reason'] == 'checkpoint reached'
    metrics = dict(reached=reached, termination=sim['reason'],
                   hit_s=rows[-1]['t'] if reached else None,
                   departure_s=round(rows[-1]['t'] - handoff, 2) if reached else None,
                   min_agl_m=min((r['agl'] for r in rows), default=None),
                   min_ias_kmh=min((r['ias'] for r in rows), default=None),
                   start_ias_kmh=rows[0]['ias'] if rows else None,
                   max_height_m=max((r['height'] for r in rows), default=None))
    return dict(metrics=metrics, trace=rows)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--validate-js', action='store_true', help='track each feasible candidate in the JS game model')
    parser.add_argument('--higher-gate', action='store_true', help='also test a 4000 m checkpoint at the same location')
    args = parser.parse_args()
    terrain = Terrain('air_afghan')
    trace = json.loads(REPLAY.read_text(encoding='utf8'))['trace']
    idx = min(range(len(trace)), key=lambda i: abs(trace[i]['t'] - 66))
    a, s, b = trace[idx - 10], trace[idx], trace[idx + 10]
    assert not s['ground'] and not s['gear'] and not s['flaps']
    de, dn, dh = b['east'] - a['east'], b['north'] - a['north'], b['height'] - a['height']
    start = (s['east'], s['north'], s['height'], s['tas'] / 3.6, math.atan2(de, dn),
             math.radians(s['roll']), math.atan2(dh, math.hypot(de, dn)))
    cfg = SearchConfig()
    # Common northbound diagnostic gate; does not depend on an attack target.
    e = start[0] + 9000 * math.sin(start[4])
    n = start[1] + 9000 * math.cos(start[4])
    h = max(3200.0, terrain.max_in_window(e, n, 900, stride=1) + 180)
    gate = (e, n, h)
    print('start', s['t'], tuple(round(x, 2) for x in start), 'gate', gate, flush=True)
    cases = [('main', gate, ('straight', 'left', 'right', 'free'))]
    if args.higher_gate:
        cases.append(('higher', (e, n, max(4000.0, h)), ('straight', 'free', 'extended-left', 'extended-right')))
    experiments = {}
    for case, checkpoint, modes in cases:
        results = {}
        for mode in modes:
            if mode.startswith('extended-'):
                base = experiments['main']['candidates']['left']
                if not base['reached']:
                    continue
                result = search(terrain, start, checkpoint, replace(cfg, horizon_seconds=280),
                                mode.removeprefix('extended-'), prefix=base['commands'])
            else:
                result = search(terrain, start, checkpoint, cfg, mode)
            rows = result['trace']
            last = rows[-1]
            result['metrics'] = dict(
                duration_s=last['t'], last_altitude_m=last['height'],
                distance_left_m=round(math.hypot(last['east'] - e, last['north'] - n)),
                min_ias_kmh=min(r['ias'] for r in rows), max_ias_kmh=max(r['ias'] for r in rows),
                min_clearance_m=min(r['corridor_clearance'] for r in rows),
                max_alpha_deg=max(r['alpha'] for r in rows),
                path_m=round(sum(math.hypot(q['east'] - p['east'], q['north'] - p['north'])
                                 for p, q in zip(rows, rows[1:]))))
            results[mode] = result
            print(case, mode, result['reached'], result['metrics'], flush=True)
            if args.validate_js and result['reached']:
                result['js'] = validate_in_js(terrain, result, s['t'], checkpoint)
                print('  JS', result['js']['metrics'], flush=True)
        experiments[case] = dict(gate=dict(east=e, north=n, altitude=checkpoint[2], radius_m=900),
                                 candidates=results)
    OUT.mkdir(parents=True, exist_ok=True)
    data = dict(source=REPLAY.name, start_sim_s=s['t'], start=s, config=asdict(cfg), experiments=experiments)
    (OUT / 'afghan_departure_search.json').write_text(json.dumps(data, ensure_ascii=False,
        allow_nan=False, indent=2), encoding='utf8')


if __name__ == '__main__':
    main()
