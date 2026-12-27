"""Run the current modular pilot on recovered sorties without game/vJoy I/O."""
import argparse
from concurrent.futures import Future
import json
import math
from pathlib import Path
import sys

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[1]
OLD = HERE.parent / 'adaptive_route_lab_20261223'
sys.path[:0] = [str(ROOT), str(OLD)]

from run_recorded_missions import SELECTED, build_mission, parse_file
from src.flight_v2.dynamic_flight import DynamicOptions, terrain_elevation
from src.flight_v2.modular_flight import ModularPilot
from src.flight_v2.sim_dynamic import Harness, load_grid
from src.flight_v2.telemetry import Sample

OUT = HERE / 'out' / 'current_recorded'
SPECS = [s for s in SELECTED if s[2] in ('air_vietnam', 'air_denmark')]


class InlineSolver:
    """Same solver and next-frame handoff, without wall-clock timing races."""
    def submit(self, fn, *args):
        result = Future()
        try:
            result.set_result(fn(*args))
        except Exception as error:
            result.set_exception(error)
        return result


class ReplayPilot(ModularPilot):
    def __init__(self, *args, **kwargs):
        super().__init__(*args, **kwargs)
        self.solver = InlineSolver()

    def _reset_dynamic(self):
        self._rng.seed(20261226)
        super()._reset_dynamic()


class ReplayHarness(Harness):
    def record(self, sample, telemetry, controller, simjoystick, output):
        super().record(sample, telemetry, controller, simjoystick, output)
        # The first successful pulse changes phase to RTB within this frame.
        first_pulse = controller.drops == 1 and (len(self.trace) < 2 or self.trace[-2]['drops'] == 0)
        self.trace[-1].update(profile=controller.profile_status,
                              impact=controller.impact_error if first_pulse or (controller.phase == '前往目标' and controller.bomb_run) else None,
                              expected=controller.expected_altitude)


def run(index):
    spec = SPECS[index]
    name, _, level = spec
    mission, *_ = build_mission(spec, parse_file(name), level)
    lo, hi = map(tuple, mission['bounds'])
    bounds = (lo, hi)

    def uv(e, n):
        return (e-lo[0])/(hi[0]-lo[0]), (hi[1]-n)/(hi[1]-lo[1])

    objects = []
    for rw in mission['airfields']:
        (sx, sy), (ex, ey) = [uv(*p) for p in rw['endpoints']]
        objects.append(dict(type='airfield', color='#174DFF', sx=sx, sy=sy, ex=ex, ey=ey))
    obj = mission['targets'][0]
    x, y = uv(obj['east'], obj['north'])
    objects.append(dict(type='bombing_point', x=x, y=y))
    start = mission['ground_start']
    heading = math.radians(start['heading_deg'])
    init = Sample(0, 'il_28_china', heading, 0, 0, 0, 0, start['altitude'],
                  start['east'], start['north'], (*bounds, None, (0, 0)), 0, 100, 0, 0, 0,
                  0, (0, 0, 0), None, None, 1)
    snapshot = {'state': {'throttle 1, %': 0, 'gear, %': 100, 'flaps, %': 0}, 'indicators': {},
                'map_info.json': {'map_min': lo, 'map_max': hi}, 'map_obj.json': objects}
    grid = load_grid(level)
    if grid is None:
        raise RuntimeError(f'missing terrain {level}')
    h = ReplayHarness(snapshot, level, DynamicOptions(), OUT / f'{index+1}-trace.json', initial=init, grid=grid)
    h.ground_offset = 0
    h.runway_surfaces.clear()
    for rw in mission['airfields']:
        (e, n), (x, y) = rw['endpoints']
        length = math.hypot(x-e, y-n)
        h.runway_surfaces.append((e, n, (x-e)/length, (y-n)/length, length, rw['elevation']))
    result = h.run(2400, pilot_factory=ReplayPilot)
    trace = result['trace']
    points = []
    for i, r in enumerate(trace):
        previous = trace[i-1] if i else r
        if i % 10 and i != len(trace)-1 and all(r[k] == previous[k] for k in ('phase','drops','profile','bomb_run')):
            continue
        points.append([round(r[k], 2) for k in ('t','east','north','height','agl','ias')]
                      + [r['phase'], r['profile'], r['drops'], r['bomb_run'],
                         None if r['impact'] is None else round(r['impact'], 1)])
    xs = [p[1] for p in points]+[obj['east']]
    ys = [p[2] for p in points]+[obj['north']]
    for rw in mission['airfields']:
        for e,n in rw['endpoints']:
            xs.append(e); ys.append(n)
    x0, x1 = max(lo[0], min(xs)-4500), min(hi[0], max(xs)+4500)
    y0, y1 = max(lo[1], min(ys)-4500), min(hi[1], max(ys)+4500)
    size = 45
    terrain = [[terrain_elevation(grid, bounds, x0+(x1-x0)*x/(size-1), y0+(y1-y0)*y/(size-1))
                for x in range(size)] for y in range(size)]
    impacts = [r['impact'] for r in trace if r['impact'] is not None]
    region = {'air_vietnam':'越南','air_denmark':'丹麦','air_afghan':'阿富汗','air_ladoga':'拉多加'}[level]
    data = dict(label=f'{region} · {name.split("-")[1]} @ {spec[1]:.1f}s',
                source=name, level=level, reason=result['reason'], phase=result['final_phase'],
                note=result['final_note'], duration=round(result['duration'], 1),
                drops=max(r['drops'] for r in trace), impact=round(min(impacts), 1) if impacts else None,
                points=points, runways=mission['airfields'], target=obj, bounds=[x0,y0,x1,y1], terrain=terrain,
                phases=result['phases'], events=result['events'],
                profile_seconds=round(sum(r['profile']=='绷紧绳' and r['expected'] is not None and r['phase'] in ('前往目标','返航') for r in trace)*.05, 1))
    (OUT / f'{index+1}-view.json').write_text(json.dumps(data, ensure_ascii=False, allow_nan=False), encoding='utf8')
    print(data['label'], data['reason'], data['duration'], 'drops',data['drops'], 'impact',data['impact'], flush=True)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('indices', nargs='*', type=int)
    args = parser.parse_args()
    for index in args.indices or range(1, len(SPECS)+1):
        run(index-1)
