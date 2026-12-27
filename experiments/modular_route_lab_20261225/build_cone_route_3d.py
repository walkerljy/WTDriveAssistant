"""用真实连续JS联仿轨迹生成双锥前半程路线的自包含3D演示。"""
import json
import math
import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[2]
HERE = Path(__file__).resolve().parent
OLD = ROOT / 'experiments' / 'adaptive_route_lab_20261223'
for p in (ROOT, OLD, HERE):
    if str(p) not in sys.path:
        sys.path.insert(0, str(p))

from lab.terrain import Terrain
from lab.departure_search import terrain_at


def build():
    result = json.loads((HERE / 'out' / 'cone_route_test' / 'to_target_v2.json').read_text(encoding='utf8'))
    plan = json.loads((HERE / 'out' / 'cone_route_candidate_v0.json').read_text(encoding='utf8'))
    probe = json.loads((HERE / 'out' / 'departure_direction_probe' / 'gate_mode_cap5_free_b000.json').read_text(encoding='utf8'))
    sc = json.loads((OLD / 'out' / 'afghan10' / 'afghan10_dynamic-11832-16132_132084_scenario.json').read_text(encoding='utf8'))
    terrain = Terrain(sc['level'])
    lo = np.array([33000.0, -59000.0])
    hi = np.array([58000.0, 31000.0])
    cols, rows = 49, 111
    ee, nn = np.meshgrid(np.linspace(lo[0], hi[0], cols), np.linspace(lo[1], hi[1], rows))
    raw = terrain_at(terrain, ee, nn)
    if not np.isfinite(raw).all():
        raise RuntimeError('missing terrain in display grid')
    display = raw.copy()
    af = sc['airfields'][0]
    rh = math.radians(af['heading_deg'])
    sx, sy = math.sin(rh), math.cos(rh)
    de, dn = ee - af['center'][0], nn - af['center'][1]
    along, cross = de * sx + dn * sy, de * sy - dn * sx
    outside = np.hypot(np.maximum(np.abs(along) - af['length'] / 2, 0), np.maximum(np.abs(cross) - 100, 0))
    w = np.clip(1 - outside / 1800.0, 0, 1)
    display -= w * np.maximum(0, display - af['elevation'])
    segmap = {'起飞→P': 0, '拱形爬升 A→M': 2, '拱形下滑 M→B': 3, 'B→目标平飞': 4}
    trace = []
    for x in result['trace']:
        seg = 1 if x['segment'].startswith('西北出口') else segmap[x['segment']]
        trace.append([x['t'], x['east'], x['north'], x['altitude'], x['agl'], x['ias'], x['tas'],
                      x['vertical_speed'], x['gamma_deg'], x['roll_deg'], x['pitch_deg'],
                      x['throttle'], x['gear'], x['flaps'], x['yaw_deg'], seg, 1 if x['ground'] else 0])
    # planned reference: initial P→A low-dimensional corridor + exact two-cone tent + tentative post-B level
    dep = [[x['east'], x['north'], x['height']] for x in probe['trace'] if x['t'] <= 60.0]
    A, B, M = plan['A'], plan['B'], plan['peak']
    ref = [[A['east'], A['north'], A['altitude']], [M['east'], M['north'], M['altitude']],
           [B['east'], B['north'], B['altitude']], [plan['target']['east'], plan['target']['north'], B['altitude']]]
    # summary constants come from the actual JS trace, recomputed here rather than typed from forecasts.
    tr = result['trace']
    def group(prefix):
        return [x for x in tr if (x['segment'].startswith(prefix))]
    groups = {
        'takeoff': group('起飞→P'), 'departure': group('西北出口'), 'climb': group('拱形爬升'),
        'descent': group('拱形下滑'), 'level': group('B→目标平飞'),
    }
    summary = {}
    for k, v in groups.items():
        summary[k] = dict(t0=v[0]['t'], t1=v[-1]['t'], max_ias=max(x['ias'] for x in v),
                          min_ias=min(x['ias'] for x in v), max_alt=max(x['altitude'] for x in v),
                          min_agl=min(x['agl'] for x in v), max_bank=max(abs(x['roll_deg']) for x in v),
                          max_pitch=max(abs(x['pitch_deg']) for x in v))
    peakrow = max(tr, key=lambda x: x['altitude'])
    level_rows = groups['level']
    level_min_alt_row = min(level_rows, key=lambda x: x['altitude'])
    last = tr[-1]
    target = plan['target']
    summary['overall'] = dict(duration=result['duration_s'], max_ias=max(x['ias'] for x in tr),
                              max_alt=peakrow['altitude'], peak_t=peakrow['t'],
                              min_agl_after_100=min(x['agl'] for x in tr if x['t'] >= 100),
                              target_distance_horizontal=math.hypot(last['east'] - target['east'], last['north'] - target['north']),
                              peak_overshoot_vs_sharp=peakrow['altitude'] - plan['peak']['altitude'],
                              level_min_alt=level_min_alt_row['altitude'], level_min_alt_t=level_min_alt_row['t'])
    data = dict(
        title='IL-28 真实JS连续联仿 · 双锥前半程候选路线 v0',
        result=dict(reason=result['reason'], duration=result['duration_s'], captured_at=result['captured_at']),
        airfield=af, target=target, P=plan['P'], A=plan['A'], B=plan['B'], M=plan['peak'], actual_peak=peakrow,
        geometry=plan['geometry'],
        actual=dict(east=last['east'], north=last['north'], altitude=last['altitude'], ias=last['ias'],
                    tas=last['tas'], agl=last['agl'], gamma=last['gamma_deg'], throttle=last['throttle'], t=last['t']),
        phases=[dict(t=x['t'], name=x['segment']) for x in tr if x['t'] == 0.25 or
                (tr[tr.index(x)-1]['segment'] != x['segment'] if tr.index(x) > 0 else False)],
        summary=summary, lossless_20Hz_trace=trace, departure_reference=dep, tent_reference=ref,
        terrain=dict(bounds=[lo.tolist(), hi.tolist()], cols=cols, rows=rows, heights=np.round(display, 1).tolist(),
                     raw_min=round(float(raw.min()), 1), raw_max=round(float(raw.max()), 1), base=round(float(raw.min()), 1), exag=5.0),
        source='simulator/flight.js via dynamic_bridge.js, 20 Hz control / 100 Hz physics; offline, no weapon',
    )
    # phases list construction above is awkward after dict conversion; rebuild explicitly from result phases.
    data['phases'] = result['phases']
    template = (HERE / 'cone_route_3d_template.html').read_text(encoding='utf8')
    html = template.replace('__VIEWER_DATA__', json.dumps(data, ensure_ascii=False, separators=(',', ':')).replace('</', '<\\/'))
    out = HERE / 'out' / 'cone_route_test' / 'cone_route_3d.html'
    out.write_text(html, encoding='utf8')
    print(out, 'bytes=', out.stat().st_size, 'trace rows=', len(trace))
    print('summary', json.dumps(summary, ensure_ascii=False))
    print('terrain raw range', raw.min(), raw.max())


if __name__ == '__main__':
    build()
