"""Offline, no-release flight benchmark: runway → navigation gate → runway."""
from dataclasses import replace
from functools import partial
import json
import math
from pathlib import Path

from lab.path_pilot import PathPilot
from lab.planner import RoutePlanner
from lab.sim_harness import RouteHarness
from lab.terrain import Terrain
from run_afghan10 import afghan10_config
from run_departure_search import DeparturePilot, OUT as DEPARTURE_OUT, REPLAY

OUT = Path(__file__).resolve().parent / 'out' / 'flight_trials'
MAX_IAS = 600.0


class TrialPilot(DeparturePilot):
    def __init__(self, profiles, plan, *, splice_index, **kwargs):
        super().__init__(profiles, plan, **kwargs)
        self.splice_index = splice_index
        self.joined = False

    def guide(self, sample, x, y, h):
        # Stay on the active pass, even when the return leg is geographically close.
        if self.joined:
            return PathPilot.guide(self, sample, x, y, h)
        if sample.at >= self.handoff and self.reference_idx >= len(self.reference_rows) - 3:
            self.joined = self.path_started = True
            self.path_index = self.splice_index
            self.strip = self.landing_strip
            self.phase = '航线'
            self._prev_guide_pos = None
            self._lat_rate = 0.0
            self.joy.event('departure_handoff')
            return PathPilot.guide(self, sample, x, y, h)
        return super().guide(sample, x, y, h)


def stitch(plan, initial_trace, reference, waypoint):
    prefix = []
    s = 0.0
    for row in initial_trace + reference[:-1]:
        e, n, z = row['east'], row['north'], row['height']
        last = prefix[-1] if prefix else None
        ds = math.hypot(e-last['east'], n-last['north']) if last else 0.0
        if last and ds < 1e-4:
            continue
        s += ds
        prefix.append(dict(east=e, north=n, altitude=z, bearing_deg=row.get('heading', row.get('yaw')),
                           speed_kmh=row['ias'], throttle=row['throttle'], s=s, kappa=0.0,
                           tag='departure', clearance=None))
    splice = len(prefix)
    first = plan['points'][0]
    s += math.hypot(first['east']-prefix[-1]['east'], first['north']-prefix[-1]['north'])
    plan['points'] = prefix + [dict(row, s=row['s']+s) for row in plan['points']]
    plan['landmarks'] = {key: val+s for key, val in plan['landmarks'].items()}
    plan['path_length_m'] += s
    plan['takeoff_waypoint'] = waypoint
    plan['mode'] = 'ground'
    plan['flight_only'] = True
    return splice


def trial_metrics(plan, sim, scenario):
    rows = sim['trace']
    last = rows[-1]
    events = {e['event']: e['time'] for e in sim['events']}
    if 'drop_bomb_series' in events:
        raise RuntimeError('no-release trial produced a release event')
    airport = next(a for a in scenario['airfields'] if a['name'] == plan['landing']['airfield'])
    e = last['east'] - airport['center'][0]
    n = last['north'] - airport['center'][1]
    hdg = math.radians(airport['heading_deg'])
    along = e*math.sin(hdg) + n*math.cos(hdg)
    cross = e*math.cos(hdg) - n*math.sin(hdg)
    rollout_left = airport['length']/2 - (along if not plan['landing']['reverse'] else -along)
    cruise_rows = [r for r in rows if not r['ground'] and r['phase'] in ('离场试飞', '航线')]
    agl = min((r['agl'] for r in cruise_rows), default=None)
    max_ias = max(r['ias'] for r in rows)
    gate = plan['target']
    gate_hit = next((r for r in rows if r['phase'] == '航线' and not r['ground']
                     and math.hypot(r['east']-gate['east'], r['north']-gate['north']) <= 400), None)
    complete = (gate_hit is not None and sim['reason'] == 'stopped'
                and last['ground'] and abs(along) <= airport['length']/2 and abs(cross) <= 35)
    qualified = complete and agl is not None and agl >= 80 and rollout_left >= 150 and max_ias <= MAX_IAS
    return dict(checkpoint_s=gate_hit['t'] if gate_hit else None, handoff_s=events.get('departure_handoff'),
                min_enroute_agl_m=agl, runway_remaining_m=round(rollout_left, 1) if complete else None,
                runway_cross_m=round(cross, 1) if complete else None, complete=complete,
                qualified=qualified, max_ias_kmh=max_ias, ias_limit_kmh=MAX_IAS,
                duration_s=sim['duration'], reason=sim['reason'])


def main():
    OUT.mkdir(parents=True, exist_ok=True)
    read = lambda p: json.loads(p.read_text(encoding='utf8'))
    save = lambda p, d: p.write_text(json.dumps(d, ensure_ascii=False, allow_nan=False), encoding='utf8')
    stem = REPLAY.name.removesuffix('_sim.json')
    scenario = read(REPLAY.with_name(f'{stem}_scenario.json'))
    old_plan = read(REPLAY.with_name(f'{stem}_plan.json'))
    departure = read(DEPARTURE_OUT / 'afghan_departure_search.json')
    handoff = departure['start_sim_s']
    initial_trace = [r for r in read(REPLAY)['trace'][::5] if r['t'] < handoff]
    terrain = Terrain(scenario['level'])
    gate_e, gate_n = 38000.0, -35000.0
    scenario['title'] = '阿富汗游戏地图 · 无武器全流程航路试验'
    scenario['targets'] = [dict(name='NAV-01', east=gate_e, north=gate_n, elevation=terrain.at(gate_e, gate_n),
                                source='synthetic navigation checkpoint')]
    summary = []
    for case, dep_mode, glide, offset, cap in (
        ('a', 'free', 10, 900, 500), ('b', 'left', 10, 900, 500),
        ('c', 'right', 10, 900, 500), ('d', 'free', 9, 900, 500),
        ('e', 'free', 11, 900, 500), ('f', 'free', 10, 900, 550),
        ('g', 'free', 10, 900, 575), ('h', 'free', 10, 900, 600),
        ('i', 'free', 9, 900, 575), ('j', 'free', 10, 900, 525),
    ):
        cfg = replace(afghan10_config(), valley_routing=False, valley_bombing=False, glide_angle_deg=glide,
                      touchdown_offset=offset, touchdown_offset_options=(offset,), speed_limit_kmh=cap,
                      route_cost_tolerance=0, turn_radius=6500, heading_candidates=36,
                      max_climb_gradient=.09, max_descent_gradient=.09, low_clearance_m=125,
                      high_clearance_m=215, final_distance=5000, bomb_run_distance=3500,
                      flare_descent_lead_s=3, flare_vy_cap=5, decel_distance_m=12500,
                      step_m=150, altitude_smoothing_weight=0)
        record = dict(id=case, departure=dep_mode, glide_deg=glide, offset_m=offset, speed_cap=cap)
        summary.append(record)
        dep = departure['experiments']['main']['candidates'][dep_mode]['trace']
        row = dep[-1]
        pose = dict(east=row['east'], north=row['north'], altitude=row['height'],
                    heading_deg=row['heading'], ias_kmh=row['ias'])
        try:
            plan = RoutePlanner(scenario, terrain=terrain, config=cfg).plan(mode='air', override_start=pose)
        except (RuntimeError, ValueError) as exc:
            record['planning_error'] = str(exc)
            print(case, record['planning_error'], flush=True)
            continue
        if plan['warnings']:
            record['planning_error'] = plan['warnings'][:3]
            print(case, record['planning_error'], flush=True)
            continue
        splice = stitch(plan, initial_trace, dep, old_plan['takeoff_waypoint'])
        pilot = partial(TrialPilot, reference=dep, handoff=handoff, splice_index=splice)
        sim = RouteHarness(scenario, plan, terrain, pilot_factory=pilot).run(max_seconds=1300)
        record.update(trial_metrics(plan, sim, scenario))
        save(OUT / f'{case}_plan.json', plan)
        save(OUT / f'{case}_sim.json', sim)
        print(case, record, flush=True)
    save(OUT / 'scenario.json', scenario)
    save(OUT / 'summary.json', summary)


if __name__ == '__main__':
    main()
