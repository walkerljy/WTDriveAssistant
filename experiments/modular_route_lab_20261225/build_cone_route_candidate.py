"""双锥构造的第一套候选路线（几何 + 低维能量筛查）。

A：从P出发的西北山口搜索轨迹上，t=60s的实际点；它已经右转回约12.9°。
B：在同一 A→目标直线上，距记录目标30 km处；先取4150 m MSL。

只读空气动力学近似模型与真实地形；不连接游戏，不代替JS飞控联仿。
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
from lab.departure_search import airspeed, forces, terrain_at

G = 9.81
RAD = math.pi / 180


def exact_required_apex(terrain, east, north, slope):
    """全图原生分辨率：max_T(z(T)-slope*horizontal_distance(T,Q))。"""
    ny, nx = terrain.img.shape
    xs = terrain.meta['origin_x'] + np.arange(nx) * terrain.cell
    best = (-1e9, None)
    for r0 in range(0, ny, 256):
        rows = np.arange(r0, min(ny, r0 + 256))
        vals = terrain.height_min + terrain.img[rows, :].astype(float) * terrain.height_range / 65535
        if terrain.water_level is not None:
            vals = np.maximum(vals, terrain.water_level)
        ys = terrain.meta['origin_z'] + rows * terrain.cell
        score = vals - slope * np.hypot(xs[None, :] - east, ys[:, None] - north)
        i = np.unravel_index(np.argmax(score), score.shape)
        if score[i] > best[0]:
            best = (float(score[i]), float(ys[i[0]]), float(xs[i[1]]), float(vals[i]),
                    float(np.hypot(xs[i[1]] - east, ys[i[0]] - north)))
    return dict(required_apex_m=best[0], limiting_terrain_msl_m=best[3],
                limiting_terrain_east=best[2], limiting_terrain_north=best[1],
                horizontal_distance_m=best[4])


def energy_integrate(alt0, ias0, gamma_deg, throttle, horizontal_m, dt=.05, max_s=2000.0):
    """低维点质量纵向积分；航迹角瞬时给定，不含俯仰/滚转瞬态。"""
    h = alt0
    v = ias0 / 3.6 * math.exp(h / 18000.0)
    s = 0.0
    t = 0.0
    st = np.array([0, 0, h, v, 0, 0, gamma_deg * RAD], float)
    min_ias = max_ias = ias0
    sg = math.sin(gamma_deg * RAD)
    cg = math.cos(gamma_deg * RAD)
    while s < horizontal_m and t < max_s:
        ias = float(airspeed(st))
        excess, alpha = forces(st, throttle, 10.5)
        acc = float(excess - G * sg)
        st[2] += st[3] * sg * dt + .5 * acc * sg * dt * dt
        st[3] = max(15.0, st[3] + acc * dt)
        s += st[3] * cg * dt
        t += dt
        ias_new = float(airspeed(st))
        min_ias, max_ias = min(min_ias, ias_new), max(max_ias, ias_new)
        if ias_new < 180.0:
            break
    return dict(duration_s=round(t, 2), horizontal_m=round(s, 1),
                final_altitude_m=round(float(st[2]), 2),
                final_ias_kmh=round(float(airspeed(st)), 2),
                final_tas_kmh=round(float(st[3] * 3.6), 2),
                min_ias_kmh=round(min_ias, 2), max_ias_kmh=round(max_ias, 2),
                gamma_deg=gamma_deg, throttle=throttle)


def main():
    terrain = Terrain('air_afghan')
    probe = HERE / 'out' / 'departure_direction_probe' / 'gate_mode_cap5_free_b000.json'
    trace = json.loads(probe.read_text(encoding='utf8'))['trace']
    a = next(x for x in trace if abs(x['t'] - 60.0) < 1e-9)
    A = dict(east=a['east'], north=a['north'], altitude=a['height'],
             ias=a['ias'], tas=a['tas'], heading=a['heading'],
             gamma=a['gamma'], bank=a['bank'])
    target = dict(east=52620.4, north=26580.4)
    full_d = math.hypot(target['east'] - A['east'], target['north'] - A['north'])
    full_course = math.atan2(target['east'] - A['east'], target['north'] - A['north'])
    prebomb_remaining = 30000.0
    B = dict(east=target['east'] - math.sin(full_course) * prebomb_remaining,
             north=target['north'] - math.cos(full_course) * prebomb_remaining,
             altitude=4150.0, name='B-prebomb-30km')
    B['distance_to_target_m'] = prebomb_remaining
    theta = 5.0
    k = math.tan(theta * RAD)
    reqa = exact_required_apex(terrain, A['east'], A['north'], k)
    reqb = exact_required_apex(terrain, B['east'], B['north'], k)
    A['cone_required_apex_m'] = round(reqa['required_apex_m'], 2)
    A['cone_margin_m'] = round(A['altitude'] - reqa['required_apex_m'], 2)
    B['cone_required_apex_m'] = round(reqb['required_apex_m'], 2)
    B['cone_margin_m'] = round(B['altitude'] - reqb['required_apex_m'], 2)

    de, dn = B['east'] - A['east'], B['north'] - A['north']
    D = math.hypot(de, dn)
    ux, uy = de / D, dn / D
    course = math.degrees(math.atan2(de, dn)) % 360
    sstar = (D + (B['altitude'] - A['altitude']) / k) / 2
    hstar = A['altitude'] + k * sstar
    peak = dict(east=A['east'] + ux * sstar, north=A['north'] + uy * sstar,
                altitude=hstar, s_from_A_m=sstar)
    ss = np.arange(0, D + 1, 32.0)
    ee, nn = A['east'] + ux * ss, A['north'] + uy * ss
    terrain_z = terrain_at(terrain, ee, nn)
    hh = np.where(ss <= sstar, A['altitude'] + k * ss,
                  B['altitude'] + k * (D - ss))
    clearance = hh - terrain_z
    imin = int(clearance.argmin())
    climb = energy_integrate(A['altitude'], A['ias'], 5.0, .96, sstar)
    bf = np.linspace(0, 1, 1000)
    post_b_z = terrain_at(terrain,
                          B['east'] + (target['east'] - B['east']) * bf,
                          B['north'] + (target['north'] - B['north']) * bf)
    post_b_max = float(post_b_z.max())
    descent_idle = energy_integrate(climb['final_altitude_m'], climb['final_ias_kmh'],
                                   -5.0, 0.0, D - sstar)
    descent_full = energy_integrate(climb['final_altitude_m'], climb['final_ias_kmh'],
                                   -5.0, .96, D - sstar)
    route = dict(
        status='geometric_and_low_fidelity_candidate_not_JS_validated',
        date='2026-12-25', mission='AFGHAN-REC-DEP -> RECORDED-T1, no weapon',
        scope='takeoff handoff P -> A -> cone tent -> B 30 km before recorded target; not yet bomb entry',
        excluded=['old 207.9 km route', 'old 10 degree plan', 'old AFGHAN-REC-ARR'],
        cone_theta_deg=theta, cone_slope=k,
        notes=[
            'A是用旧点质量传播模型沿西北出口搜索到北侧环的轨迹上t=60s；尚未用JS飞控连续重飞。',
            'Cone coverage uses all valid air_afghan terrain at native grid resolution, no map-boundary penalty.',
            'Tent energy integration is low-dimensional point-mass screening, gamma instantaneous, not JS proof.',
            'Sharp geometric apex cannot be flown instantaneously; actual transition must be rounded inside the tent margin.' ],
        P=dict(east=40725.82, north=-49610.69, altitude=2169.0, source='recorded takeoff JS simulation'),
        A=A, B=B, peak=peak, target=target,
        geometry=dict(horizontal_distance_m=D, course_deg=course,
                      climb_horizontal_m=sstar, descent_horizontal_m=D - sstar,
                      height_difference_m=B['altitude'] - A['altitude'],
                      cone_intersection_condition_holds=abs(B['altitude'] - A['altitude']) <= k * D,
                      terrain_min_clearance_m=round(float(clearance[imin]), 2),
                      terrain_min_clearance_s_m=round(float(ss[imin]), 1),
                      terrain_max_along_msl_m=round(float(terrain_z.max()), 2)),
        limiting_points=dict(A=reqa, B=reqb),
        post_B_geometry=dict(
            same_straight_course_deg=course,
            remaining_to_target_m=prebomb_remaining,
            terrain_max_msl_m=round(post_b_max, 2),
            level_clearance_at_B_m=round(B['altitude'] - post_b_max, 2),
        ),
        energy_screen=dict(climb_96=climb, descent_idle=descent_idle, descent_96=descent_full),
        P_to_A_low_fidelity_waypoints=[
            dict(t=x['t'], east=x['east'], north=x['north'], altitude=x['height'],
                 ias=x['ias'], heading=x['heading'], gamma=x['gamma'], bank=x['bank'])
            for x in trace if x['t'] <= 60.0 and abs(x['t'] % 5.0) < 1e-9],
        validation=dict(takeoff_to_P_JS=True, P_to_A_JS=False, tent_JS=False,
                        bombing_entry_after_B=False, return_and_landing=False),
    )
    out = HERE / 'out' / 'cone_route_candidate_v0.json'
    out.write_text(json.dumps(route, ensure_ascii=False, indent=1), encoding='utf8')
    print('saved', out)
    print('A', {k: A[k] for k in ('east', 'north', 'altitude', 'ias', 'heading', 'cone_required_apex_m', 'cone_margin_m')})
    print('B', B)
    print('peak', peak)
    print('geometry', route['geometry'])
    print('post_B', route['post_B_geometry'])
    print('climb', climb)
    print('descent idle', descent_idle)
    print('descent 96', descent_full)


if __name__ == '__main__':
    main()
