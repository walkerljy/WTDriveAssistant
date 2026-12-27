"""在轰炸段已预先固定的前提下，自动筛 A、B 并排名。

候选A：低维普通爬升（动作上限5°）搜索轨迹上的每个1秒状态。
候选B：既定轰炸入口上游的进场中线位置，高度固定为轰炸高度。
硬门槛先过滤，再按预计到达轰炸入口的总时间排序；低维筛查，需JS复验。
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
from build_cone_route_candidate import energy_integrate

K = math.tan(math.radians(5.0))


def wrap(a):
    return abs((a + 180.0) % 360.0 - 180.0)


def main():
    terrain = Terrain('air_afghan')
    # coarse but dense height transform for candidate screening (native-res refinement follows for winners)
    stride = 8
    ny, nx = terrain.img.shape
    rows = np.arange(0, ny, stride)
    cols = np.arange(0, nx, stride)
    z = terrain.height_min + terrain.img[::stride, ::stride].astype(float) * terrain.height_range / 65535.0
    if terrain.water_level is not None:
        z = np.maximum(z, terrain.water_level)
    EE, NN = np.meshgrid(terrain.meta['origin_x'] + cols * terrain.cell,
                         terrain.meta['origin_z'] + rows * terrain.cell)

    def hreq(e, n):
        return float(np.max(z - K * np.hypot(EE - e, NN - n)))

    bomb = json.loads((HERE / 'out' / 'bomb_run_plan_RECORDED_T1.json').read_text(encoding='utf8'))
    entry = np.array([bomb['entry']['east'], bomb['entry']['north']])
    target = np.array([bomb['target']['east'], bomb['target']['north']])
    heading = bomb['inbound_attack_heading_deg']
    u = np.array([math.sin(math.radians(heading)), math.cos(math.radians(heading))])
    hb = bomb['bombing_altitude_msl_m']
    b_candidates = []
    for L in range(0, 51, 5):
        bp = entry - L * 1000.0 * u
        rr = np.linspace(0, (L + 5.0) * 1000, 1000)
        zz = terrain_at(terrain, bp[0] + (target[0] - bp[0]) * rr / ((L + 5.0) * 1000),
                        bp[1] + (target[1] - bp[1]) * rr / ((L + 5.0) * 1000))
        req = hreq(float(bp[0]), float(bp[1]))
        b_candidates.append(dict(upstream_of_entry_m=L * 1000.0, east=float(bp[0]), north=float(bp[1]),
                                 altitude=hb, cone_required_approx_m=req, cone_margin_m=hb - req,
                                 corridor_min_agl_m=float(hb - zz.max()),
                                 cone_ok=hb - req >= 100.0, corridor_ok=float(hb - zz.max()) >= 80.0))
    probe_dir = HERE / 'out' / 'departure_direction_probe'
    sources = [f'gate_mode_cap5_free_b{b:03d}.json' for b in (330, 0, 45, 90)]
    a_candidates = []
    for fn in sources:
        probe = json.loads((probe_dir / fn).read_text(encoding='utf8'))
        for x in probe['trace']:
            if abs(x['t'] - round(x['t'])) > 1e-6:
                continue
            req = hreq(x['east'], x['north'])
            a_candidates.append(dict(source=fn, t=x['t'], east=x['east'], north=x['north'], altitude=x['height'],
                                     ias=x['ias'], heading=x['heading'], bank=x['bank'], gamma=x['gamma'],
                                     cone_required_approx_m=req, cone_margin_m=x['height'] - req))
    results = []
    # only evaluate smooth-climb A states with enough cone margin, then pair with every B.
    good_a = [a for a in a_candidates if a['cone_margin_m'] >= 150.0 and abs(a['bank']) <= 5.0 and a['gamma'] >= 4.8]
    print('A states total', len(a_candidates), 'after cone/bank/gamma prefilter', len(good_a))
    for a in good_a:
        for b in b_candidates:
            if not (b['cone_ok'] and b['corridor_ok']):
                continue
            de, dn = b['east'] - a['east'], b['north'] - a['north']
            D = math.hypot(de, dn)
            course = math.degrees(math.atan2(de, dn)) % 360
            dh = b['altitude'] - a['altitude']
            herr = wrap(course - a['heading'])
            # handoff heading must roughly point toward B; small correction is allowed by turning, not free.
            if herr > 8.0 or abs(dh) > K * D:
                continue
            sstar = (D + dh / K) / 2.0
            remain = D - sstar
            if sstar <= 0 or remain <= 0:
                continue
            m = a['cone_margin_m']
            climb = energy_integrate(a['altitude'], a['ias'], 5.0, .96, sstar)
            if climb['min_ias_kmh'] < 250.0 or climb['final_ias_kmh'] < 250.0 or climb['horizontal_m'] < sstar - 100:
                continue
            descent = energy_integrate(climb['final_altitude_m'], climb['final_ias_kmh'], -5.0, 0.0, remain)
            if descent['min_ias_kmh'] < 250.0 or descent['final_ias_kmh'] > 600.0 or descent['horizontal_m'] < remain - 100:
                continue
            # after B: level at Hbomb, speed target 500 km/h; TAS grows with altitude
            tas = 500.0 / 3.6 * math.exp(hb / 18000.0)
            level_time = (b['upstream_of_entry_m'] + 5000.0) / tas
            # Approximate heading-capture penalties, bank25, no wind. JS must confirm the actual turns.
            turn_rate_a = 9.81 * math.tan(math.radians(25.0)) / (a['ias'] / 3.6 * math.exp(a['altitude'] / 18000.0))
            turn_a = math.radians(herr) / turn_rate_a + (1.0 if herr > 0.5 else 0.0)
            bherror = wrap(course - heading)
            turn_rate_b = 9.81 * math.tan(math.radians(25.0)) / (descent['final_ias_kmh'] / 3.6 * math.exp(hb / 18000.0))
            turn_b = math.radians(bherror) / turn_rate_b + (1.0 if bherror > 0.5 else 0.0)
            total = a['t'] + turn_a + climb['duration_s'] + descent['duration_s'] + turn_b + level_time
            results.append(dict(total_time_to_target_pred_s=round(total, 2),
                                tA=a['t'], A=dict(source=a['source'], t=a['t'], east=a['east'], north=a['north'],
                                                  altitude=a['altitude'], ias=a['ias'], heading=a['heading'],
                                                  gamma=a['gamma'], bank=a['bank'], cone_margin_m=a['cone_margin_m']),
                                B=dict(upstream_of_entry_m=b['upstream_of_entry_m'], east=b['east'], north=b['north'],
                                       altitude=b['altitude'], cone_margin_m=b['cone_margin_m'], corridor_min_agl_m=b['corridor_min_agl_m']),
                                course_deg=course, heading_error_deg=herr, D_AB_m=D, s_climb_m=sstar, s_descent_m=remain,
                                peak_altitude_m=climb['final_altitude_m'],
                                climb_time_s=climb['duration_s'], descent_time_s=descent['duration_s'],
                                level_time_pred_s=round(level_time, 2), final_ias_at_B=descent['final_ias_kmh'],
                                max_ias_climb=climb['max_ias_kmh'], peak_ias=climb['final_ias_kmh'],
                                heading_error_at_B_deg=bherror, turn_penalty_A_pred_s=round(turn_a, 2),
                                turn_penalty_B_pred_s=round(turn_b, 2)))
    results.sort(key=lambda r: r['total_time_to_target_pred_s'])
    best_time = results[0]['total_time_to_target_pred_s']
    # 近时间候选再按动力余量（更低的拱顶峰值）和锥面余量择优；不让零点几秒的模型误差决定方案。
    shortlist = [r for r in results if r['total_time_to_target_pred_s'] <= best_time * 1.01]
    robust = min(shortlist, key=lambda r: (round(r['peak_altitude_m'], -1), -min(r['A']['cone_margin_m'], r['B']['cone_margin_m'])))
    out = HERE / 'out' / 'auto_AB_selection.json'
    out.write_text(json.dumps(dict(method='screening only; point-mass candidate trajectories; JS verification required',
                                   hard_filters='A cone margin>=150m; |bank|<=5deg; A gamma>=4.8; heading error<=8deg; tent height condition; IAS>=250; B cone>=100m; corridor>=80m',
                                   bomb_run=bomb['chosen'], B_candidates=b_candidates,
                                   candidates_evaluated=len(results), ranked=results,
                                   robust_selection=dict(best_time_s=best_time, within_fraction=0.01,
                                                         shortlist_count=len(shortlist), chosen=robust,
                                                         rule='hard constraints; predicted time within 1% of best incl. approximate A/B turns; then lowest tent peak; tie-break larger minimum cone margin')), ensure_ascii=False, indent=1), encoding='utf8')
    print('feasible pairs screened', len(results), 'saved', out)
    for r in results[:8]:
        print(f"total {r['total_time_to_target_pred_s']:7.1f}s A t{r['tA']:5.1f} src={r['A']['source']} A=({r['A']['east']:.1f},{r['A']['north']:.1f},{r['A']['altitude']:.1f}) ias{r['A']['ias']:.1f} coneM{r['A']['cone_margin_m']:.0f} | B upstream {r['B']['upstream_of_entry_m']/1000:.0f}km=({r['B']['east']:.1f},{r['B']['north']:.1f}) | herr{r['heading_error_deg']:.1f} D{r['D_AB_m']/1000:.1f} peak{r['peak_altitude_m']:.0f} climb{r['climb_time_s']:.1f} desc{r['descent_time_s']:.1f} lvl{r['level_time_pred_s']:.1f} IAS_B{r['final_ias_at_B']:.0f}")
    print('ROBUST', {k: robust[k] for k in ('total_time_to_target_pred_s', 'tA', 'course_deg', 'D_AB_m', 'peak_altitude_m', 'climb_time_s', 'descent_time_s', 'turn_penalty_A_pred_s', 'turn_penalty_B_pred_s', 'heading_error_at_B_deg')})
    print('ROBUST A', robust['A'])
    print('ROBUST B', robust['B'])
    print('best per B distance:')
    for L in range(0, 51, 5):
        rr = [r for r in results if r['B']['upstream_of_entry_m'] == L * 1000]
        if rr:
            r = rr[0]
            print(L, r['tA'], r['total_time_to_target_pred_s'], round(r['peak_altitude_m']), round(r['A']['cone_margin_m']), round(r['B']['cone_margin_m']))
    print('B candidates:')
    for b in b_candidates:
        print(' L', b['upstream_of_entry_m']/1000, 'cone_req', round(b['cone_required_approx_m'],1), 'margin', round(b['cone_margin_m'],1), 'corrclr', round(b['corridor_min_agl_m'],1), 'ok', b['cone_ok'], b['corridor_ok'])


if __name__ == '__main__':
    main()
