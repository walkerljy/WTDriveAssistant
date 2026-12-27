"""生成起飞模块的独立交互式 3D 页面。

地形显示网格来自真实 air_afghan 高程；只把跑道附近的**显示网格**压平到
跑道标高，避免粗网格把跑道埋住。联仿/规划使用的原始高程不被修改。
"""
import json
import math
import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[2]
HERE = Path(__file__).resolve().parent
OLD = ROOT / 'experiments' / 'adaptive_route_lab_20261223'
for p in (ROOT, OLD):
    if str(p) not in sys.path:
        sys.path.insert(0, str(p))

from lab.departure_search import terrain_at
from lab.terrain import Terrain


def build():
    result = json.loads((HERE / 'out' / 'recorded_takeoff' / 'takeoff_P_F1800_H200.json').read_text(encoding='utf8'))
    sc = json.loads((OLD / 'out' / 'afghan10'
                     / 'afghan10_dynamic-11832-16132_132084_scenario.json').read_text(encoding='utf8'))
    terrain = Terrain(sc['level'])
    target = result['target']
    af = result['airfield']
    lo = np.array([37900.0, -57000.0])
    hi = np.array([44500.0, -45900.0])
    cols, rows = 67, 87
    ee, nn = np.meshgrid(np.linspace(lo[0], hi[0], cols), np.linspace(lo[1], hi[1], rows))
    raw = terrain_at(terrain, ee, nn)
    if not np.isfinite(raw).all():
        raise RuntimeError('display terrain grid has missing samples')
    display = raw.copy()
    # 仅用于显示：平整已知跑道周围的粗网格，保持与结果图相同的机场轮廓。
    h = math.radians(af['heading_deg'])
    sx, sy = math.sin(h), math.cos(h)
    for rw in sc['airfields']:
        if not (lo[0] - 3000 < rw['center'][0] < hi[0] + 3000
                and lo[1] - 3000 < rw['center'][1] < hi[1] + 3000):
            continue
        de, dn = ee - rw['center'][0], nn - rw['center'][1]
        along = de * sx + dn * sy
        cross = de * sy - dn * sx
        outside_along = np.maximum(np.abs(along) - rw['length'] / 2, 0)
        outside_cross = np.maximum(np.abs(cross) - 90, 0)
        w = np.clip(1 - np.hypot(outside_along, outside_cross) / 1500.0, 0, 1)
        display -= w * np.maximum(0, display - rw['elevation'])
    # 计算名义参考：实际离地点起，以 5° 直线爬升到目标高度，再平飞到 P。
    lift = result['liftoff']
    s0 = lift['along_from_threshold_m']
    alt0 = af['elevation']
    climb_run = (target['altitude'] - alt0) / math.tan(math.radians(5.0))
    s_capture = s0 + climb_run
    def along_point(s, z):
        h0 = math.radians(af['heading_deg'])
        th = result['phases'][0]
        # threshold from target and its along coordinate
        e0 = target['east'] - math.sin(h0) * target['along_m']
        n0 = target['north'] - math.cos(h0) * target['along_m']
        return [e0 + math.sin(h0) * s, n0 + math.cos(h0) * s, z]
    ref = []
    for i in range(61):
        frac = i / 60
        s = s0 + (min(s_capture, target['along_m']) - s0) * frac
        ref.append(along_point(s, alt0 + (s - s0) * math.tan(math.radians(5.0))))
    if s_capture < target['along_m']:
        for i in range(1, 13):
            frac = i / 12
            s = s_capture + (target['along_m'] - s_capture) * frac
            ref.append(along_point(s, target['altitude']))
    p_ground = terrain.at(target['east'], target['north'])
    data = dict(
        title='IL-28 · AFGHAN-REC-DEP · 起飞到固定点 P',
        source=dict(
            model=result['model'], reason=result['reason'], duration_s=result['duration_s'],
            offline=result['offline'], qualification='通过起飞模块工程检查（非全流程验收）',
            terrain='air_afghan 真实导出高程的局部显示网格；仅跑道周围显示网格压平',
            fixture='AFGHAN-REC-DEP 起点/方向/标高由 dynamic-11832-16132.csv 记录恢复，3200 m 长度为旧场景合成值；目标是该架次真实记录目标',
            captured_at=result['captured_at'],
        ),
        airfield=af, target=target, liftoff=lift, crossing=result['crossing'],
        stats=dict(qualified=result['qualified'], check_count=len(result['checks']),
                   max_altitude_m=result['max_altitude_m'],
                   altitude_overshoot_m=result['altitude_overshoot_m'],
                   climb_gamma_mean_deg=result['climb_gamma_mean_deg'],
                   climb_gamma_min_max_deg=result['climb_gamma_min_max_deg'],
                   max_ias_kmh=result['max_ias_kmh'], min_agl_after_first_second_m=result['min_agl_after_first_second_m']),
        phases=result['phases'],
        terrain=dict(bounds=[lo.tolist(), hi.tolist()], cols=cols, rows=rows,
                     heights=np.round(display, 1).tolist(), raw_min=round(float(raw.min()), 1),
                     raw_max=round(float(raw.max()), 1), p_ground=round(float(p_ground), 1),
                     exag=5.0, base=round(float(raw.min()), 1)),
        reference=ref,
        # 20 Hz actual telemetry from the JS simulator; no invented frames.
        trace=[[x['t'], x['east'], x['north'], x['altitude'], x['agl'], x['ias'], x['tas'],
                x['vertical_speed'], x['gamma_deg'], x['throttle'], x['gear'], x['flaps'],
                x['ground_speed'], x['phase'], x['ground']] for x in result['trace']],
    )
    template = (HERE / 'takeoff_3d_template.html').read_text(encoding='utf8')
    html = template.replace('__VIEWER_DATA__', json.dumps(data, ensure_ascii=False, separators=(',', ':')).replace('</', '<\\/'))
    output = HERE / 'out' / 'recorded_takeoff' / 'takeoff_3d.html'
    output.write_text(html, encoding='utf8')
    print(output, 'bytes=', output.stat().st_size)
    print('display terrain raw range:', round(float(raw.min()), 1), round(float(raw.max()), 1))


if __name__ == '__main__':
    build()
