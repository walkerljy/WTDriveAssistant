"""生成新自动方案（独立轰炸段 + 自动A/B）的交互式3D规划演示。

这是规划轨迹演示，不是JS联仿遥测。P→A用点质量束搜索轨迹到t105；
A→B用双锥几何与低维时间分配；B→C→T是预定轰炸平飞中线。
"""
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
from build_cone_route_candidate import exact_required_apex


def build():
    terrain = Terrain('air_afghan')
    auto = json.loads((HERE / 'out' / 'auto_AB_selection.json').read_text(encoding='utf8'))
    pick = auto['robust_selection']['chosen']
    bomb = json.loads((HERE / 'out' / 'bomb_run_plan_RECORDED_T1.json').read_text(encoding='utf8'))
    probe = json.loads((HERE / 'out' / 'departure_direction_probe' / 'gate_mode_cap5_free_b000.json').read_text(encoding='utf8'))
    sc = json.loads((OLD / 'out' / 'afghan10' / 'afghan10_dynamic-11832-16132_132084_scenario.json').read_text(encoding='utf8'))
    A, B = pick['A'], pick['B']
    entry = bomb['entry']; target = bomb['target']; hb = bomb['bombing_altitude_msl_m']
    peak_alt = pick['peak_altitude_m']; course = pick['course_deg']; k = math.tan(math.radians(5.0))
    D = pick['D_AB_m']; sstar = pick['s_climb_m']; D_rem = pick['s_descent_m']; hdg = 5.0
    reqA = exact_required_apex(terrain, A['east'], A['north'], k)
    reqB = exact_required_apex(terrain, B['east'], B['north'], k)
    # phases: each has independent start/end relative to P and points [fraction,e,n,alt,ias,gamma]
    phases = []
    pta = [x for x in probe['trace'] if x['t'] <= A['t'] + 1e-9]
    pts = [[x['t'] / A['t'], x['east'], x['north'], x['height'], x['ias'], x['gamma']] for x in pta]
    phases.append(dict(id=0, name='P → A：西北出口（点质量轨迹）', t0=0.0, t1=A['t'], color='#ffd166', points=pts, dur=A['t']))
    t = A['t']
    # dwell/turn at A, not a spatial path; shown as stay at A
    phases.append(dict(id=1, name='A 处向右对准 A→B 航向（估算转向）', t0=t, t1=t + pick['turn_penalty_A_pred_s'],
                       color='#ffd166', points=[[0, A['east'], A['north'], A['altitude'], A['ias'], 5.0], [1, A['east'], A['north'], A['altitude'], A['ias'], 5.0]], dur=pick['turn_penalty_A_pred_s']))
    t += pick['turn_penalty_A_pred_s']
    cr = math.radians(course)
    pts = []
    for i in range(81):
        f = i / 80
        s = sstar * f
        pts.append([f, A['east'] + s * math.sin(cr), A['north'] + s * math.cos(cr), A['altitude'] + k * s,
                    A['ias'] + (pick['peak_ias'] - A['ias']) * f, 5.0])
    phases.append(dict(id=2, name='A → M：96%油门爬升（预测）', t0=t, t1=t + pick['climb_time_s'], color='#69e39f', points=pts, dur=pick['climb_time_s']))
    t += pick['climb_time_s']
    pts = []
    for i in range(41):
        f = i / 40
        s = sstar + D_rem * f
        pts.append([f, A['east'] + s * math.sin(cr), A['north'] + s * math.cos(cr), B['altitude'] + k * (D - s),
                    pick['peak_ias'] + (pick['final_ias_at_B'] - pick['peak_ias']) * f, -5.0])
    phases.append(dict(id=3, name='M → B：怠速下滑（预测）', t0=t, t1=t + pick['descent_time_s'], color='#62bfff', points=pts, dur=pick['descent_time_s']))
    t += pick['descent_time_s']
    phases.append(dict(id=4, name='B 处左转回 005° 轰炸航向（估算）', t0=t, t1=t + pick['turn_penalty_B_pred_s'], color='#ffb454', points=[[0, B['east'], B['north'], B['altitude'], pick['final_ias_at_B'], 0.0], [1, B['east'], B['north'], B['altitude'], pick['final_ias_at_B'], 0.0]], dur=pick['turn_penalty_B_pred_s']))
    t += pick['turn_penalty_B_pred_s']
    # B → entry → target : downstream along fixed inbound course 5 deg
    u = np.array([math.sin(math.radians(hdg)), math.cos(math.radians(hdg))])
    Bv = np.array([B['east'], B['north']]); Cv = np.array([entry['east'], entry['north']]); Tv = np.array([target['east'], target['north']])
    dBC = float(np.linalg.norm(Cv - Bv)); dCT = float(np.linalg.norm(Tv - Cv)); total_level = pick['level_time_pred_s']
    tBC = total_level * dBC / (dBC + dCT); tCT = total_level - tBC
    pts = []
    for i in range(61):
        f = i / 60; p = Bv + (Cv - Bv) * f
        pts.append([f, float(p[0]), float(p[1]), hb, 500.0, 0.0])
    phases.append(dict(id=5, name='B → 轰炸入口 C：预定高度平飞（预测）', t0=t, t1=t + tBC, color='#ffb454', points=pts, dur=tBC))
    t += tBC
    pts = []
    for i in range(21):
        f = i / 20; p = Cv + (Tv - Cv) * f
        pts.append([f, float(p[0]), float(p[1]), hb, 500.0, 0.0])
    phases.append(dict(id=6, name='C → T：预先固定的 005° 轰炸平飞段', t0=t, t1=t + tCT, color='#ff5fa2', points=pts, dur=tCT))
    total_rel = phases[-1]['t1']
    # terrain local grid
    lo = np.array([33000.0, -59000.0]); hi = np.array([58000.0, 31000.0]); cols, rows = 49, 111
    ee, nn = np.meshgrid(np.linspace(lo[0], hi[0], cols), np.linspace(lo[1], hi[1], rows))
    raw = terrain_at(terrain, ee, nn); display = raw.copy(); af = sc['airfields'][0]
    rh = math.radians(af['heading_deg']); sx, sy = math.sin(rh), math.cos(rh)
    de, dn = ee - af['center'][0], nn - af['center'][1]; along, cross = de * sx + dn * sy, de * sy - dn * sx
    outside = np.hypot(np.maximum(np.abs(along) - af['length'] / 2, 0), np.maximum(np.abs(cross) - 100, 0))
    w = np.clip(1 - outside / 1800.0, 0, 1); display -= w * np.maximum(0, display - af['elevation'])
    nodes = dict(
        P=dict(east=40725.82, north=-49610.69, altitude=2169.0, ground=float(terrain.at(40725.82, -49610.69))),
        A=dict(east=A['east'], north=A['north'], altitude=A['altitude'], ground=float(terrain.at(A['east'], A['north'])),
               cone_req=reqA['required_apex_m'], cone_margin=A['altitude'] - reqA['required_apex_m']),
        M=dict(east=A['east'] + sstar * math.sin(cr), north=A['north'] + sstar * math.cos(cr), altitude=peak_alt),
        B=dict(east=B['east'], north=B['north'], altitude=B['altitude'], ground=float(terrain.at(B['east'], B['north'])),
               cone_req=reqB['required_apex_m'], cone_margin=B['altitude'] - reqB['required_apex_m']),
        C=dict(east=entry['east'], north=entry['north'], altitude=hb, ground=entry['terrain_msl_m']),
        T=dict(east=target['east'], north=target['north'], altitude=target['ground_msl_m'], ground=target['ground_msl_m']),
    )
    data = dict(title='IL-28 · 自动A/B选择 + 预定005°轰炸段 · 3D规划演示',
                status='planned_only_not_JS_validated',
                note='规划演示：P→A是低维搜索轨迹，A→B与轰炸平飞段是几何/点质量预测，尚未进行新方案的完整JS联仿。',
                phases=phases, total_rel_s=total_rel, ground_to_P_actual_s=83.5, predicted_ground_to_target_s=83.5 + total_rel,
                bomb=dict(heading=hdg, entry=entry, target=target, altitude=hb, length=5000.0,
                          rect_max=bomb['rectangle_max_msl_m'], ray_min=bomb['min_ray_max_msl_m'], outbound=bomb['outbound_bearing_deg']),
                auto=pick, nodes=nodes, terrain=dict(bounds=[lo.tolist(), hi.tolist()], cols=cols, rows=rows,
                                                      heights=np.round(display, 1).tolist(), raw_min=round(float(raw.min()), 1),
                                                      raw_max=round(float(raw.max()), 1), base=round(float(raw.min()), 1), exag=5.0),
                airfield=af)
    template = (HERE / 'auto_route_3d_template.html').read_text(encoding='utf8')
    html = template.replace('__VIEWER_DATA__', json.dumps(data, ensure_ascii=False, separators=(',', ':')).replace('</', '<\\/'))
    out = HERE / 'out' / 'auto_route_plan' / 'auto_route_3d.html'; out.parent.mkdir(parents=True, exist_ok=True)
    out.write_text(html, encoding='utf8')
    print(out, 'bytes', out.stat().st_size, 'total_rel_s', total_rel, 'predicted_ground_to_target', 83.5 + total_rel)
    print('nodes', json.dumps(nodes, ensure_ascii=False))


if __name__ == '__main__':
    build()
