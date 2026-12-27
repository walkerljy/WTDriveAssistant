"""按用户早先给定的地形规则独立生成 RECORDED-T1 的轰炸平飞段。

不读取 A、B 或旧路线：
1. 从目标向外每5°扫描，每条射线5km取地形最高值；
2. 保留最高值≤全方向最小值+100m的航向；
3. 其中选最接近“目标→起点P”反向来向的；
4. 在以目标为中心、沿攻击航向半长2.5km、横向半宽2km的矩形取最高地形+100m。
入口为目标后5km反向处，攻击航向朝目标。
"""
import json
import math
from pathlib import Path
import sys
import numpy as np

ROOT = Path(__file__).resolve().parents[2]
HERE = Path(__file__).resolve().parent
OLD = ROOT / 'experiments' / 'adaptive_route_lab_20261223'
for p in (ROOT, OLD, HERE):
    if str(p) not in sys.path:
        sys.path.insert(0, str(p))
from lab.terrain import Terrain
from lab.departure_search import terrain_at


def plan_bomb_run():
    t = Terrain('air_afghan')
    target = np.array([52620.4, 26580.4])
    reference_origin = np.array([40725.82, -49610.69])
    ray = np.arange(0.0, 5001.0, 16.0)
    scan = []
    for beta in range(0, 360, 5):
        z = terrain_at(t, target[0] + ray * math.sin(math.radians(beta)),
                       target[1] + ray * math.cos(math.radians(beta)))
        i = int(z.argmax())
        scan.append(dict(outward_bearing_deg=beta, ray_max_msl_m=round(float(z[i]), 2),
                         max_at_distance_m=float(ray[i])))
    min_max = min(x['ray_max_msl_m'] for x in scan)
    feasible = [x for x in scan if x['ray_max_msl_m'] <= min_max + 100.0 + 1e-9]
    toward_origin = math.degrees(math.atan2(reference_origin[0] - target[0],
                                            reference_origin[1] - target[1])) % 360
    for x in feasible:
        x['angular_distance_to_toward_origin_deg'] = abs((x['outward_bearing_deg'] - toward_origin + 180) % 360 - 180)
    chosen = min(feasible, key=lambda x: x['angular_distance_to_toward_origin_deg'])
    outward = chosen['outward_bearing_deg']
    inbound = (outward + 180) % 360
    u = np.array([math.sin(math.radians(inbound)), math.cos(math.radians(inbound))])
    perp = np.array([u[1], -u[0]])
    entry = target - 5000.0 * u
    al = np.arange(-2500.0, 2500.1, 16.0)
    cr = np.arange(-2000.0, 2000.1, 16.0)
    AL, CR = np.meshgrid(al, cr)
    ee = target[0] + AL * u[0] + CR * perp[0]
    nn = target[1] + AL * u[1] + CR * perp[1]
    zrect = terrain_at(t, ee, nn)
    i = np.unravel_index(zrect.argmax(), zrect.shape)
    bomb_alt = float(zrect[i]) + 100.0
    result = dict(
        status='preplanned_independently_of_A_B', date='2026-12-25',
        target=dict(name='RECORDED-T1', east=float(target[0]), north=float(target[1]),
                    ground_msl_m=round(float(t.at(float(target[0]), float(target[1]))), 2)),
        reference_origin_for_tiebreak=dict(name='P', east=float(reference_origin[0]), north=float(reference_origin[1])),
        rule=dict(scan_step_deg=5, ray_length_m=5000, ray_sample_m=16,
                  allowed_above_min_m=100, rectangle_half_length_m=2500,
                  rectangle_half_width_m=2000, rectangle_sample_m=16,
                  altitude= 'maximum terrain in oriented rectangle + 100 m',
                  entry='target minus 5000 m along inbound attack heading'),
        min_ray_max_msl_m=round(float(min_max), 2),
        candidates=feasible, chosen=chosen,
        outbound_bearing_deg=outward, inbound_attack_heading_deg=inbound,
        entry=dict(east=float(entry[0]), north=float(entry[1]),
                   terrain_msl_m=round(float(t.at(float(entry[0]), float(entry[1]))), 2)),
        target_point=dict(east=float(target[0]), north=float(target[1])),
        level_length_m=5000.0,
        rectangle_max_msl_m=round(float(zrect[i]), 2),
        rectangle_max_at=dict(east=float(ee[i]), north=float(nn[i]),
                              along_from_target_m=float(AL[i]), lateral_from_centerline_m=float(CR[i])),
        bombing_altitude_msl_m=round(bomb_alt, 2),
        scan_all=scan,
    )
    out = HERE / 'out' / 'bomb_run_plan_RECORDED_T1.json'
    out.write_text(json.dumps(result, ensure_ascii=False, indent=1), encoding='utf8')
    print('chosen outward', outward, 'inbound attack', inbound, 'entry', result['entry'])
    print('alt', result['bombing_altitude_msl_m'], 'rect max', result['rectangle_max_msl_m'])
    print('saved', out)
    return result


if __name__ == '__main__':
    plan_bomb_run()
