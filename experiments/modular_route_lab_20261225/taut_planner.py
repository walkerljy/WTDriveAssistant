"""受限绷紧绳（taut-string）垂直剖面规划器。

给固定端点 A、B，先在水平直线 A→B 的截面内求最低可行高度：
    min ΣH_i
    H_i >= 截面内最高地形 + 净空
    H_0=hA, H_N=hB，起点坡度≈A实际航迹角，终点坡度=0
    -g_down <= dH/ds <= g_up
    |d²H/ds²| <= curvature_max
双锥拱形是可行上界的一个显式构造；本LP找的是在同一约束集内往下压到底的
最低可行包络。所得仍是运动学/几何规划，需要完整JS IL-28联仿确认。
"""
import json
import math
import sys
from pathlib import Path
import numpy as np
from scipy.optimize import linprog
from scipy.sparse import csr_matrix

ROOT = Path(__file__).resolve().parents[2]
HERE = Path(__file__).resolve().parent
OLD = ROOT / 'experiments' / 'adaptive_route_lab_20261223'
for p in (ROOT, OLD, HERE):
    if str(p) not in sys.path:
        sys.path.insert(0, str(p))
from lab.terrain import Terrain
from lab.departure_search import terrain_at, forces, airspeed
from build_cone_route_candidate import energy_integrate

G = 9.81


def taut_profile(terrain, A, B, *, clearance_m=80.0, half_width_m=100.0,
                 climb_gradient=None, descent_gradient=None, curvature_max=1e-4,
                 target_spacing_m=100.0, floor_m=None, sample_terrain=None,
                 end_step_m=None):
    climb_gradient = math.tan(math.radians(5.0)) if climb_gradient is None else climb_gradient
    descent_gradient = climb_gradient if descent_gradient is None else descent_gradient
    dx, dy = B['east'] - A['east'], B['north'] - A['north']
    D = math.hypot(dx, dy)
    if not math.isfinite(D) or D <= 0:
        return dict(feasible=False, message='invalid profile length')
    ux, uy = dx / D, dy / D
    M = max(4, int(round(D / target_spacing_m)) + 1)
    ds = D / (M - 1)
    s = np.linspace(0.0, D, M)
    ee, nn = A['east'] + ux * s, A['north'] + uy * s
    offsets = np.linspace(-half_width_m, half_width_m, 7)
    sample = sample_terrain or (lambda e, n: terrain_at(terrain, e, n))
    section = np.asarray([sample(ee - off * uy, nn + off * ux) for off in offsets], dtype=float)
    if section.shape != (len(offsets), M) or not np.isfinite(section).all():
        return dict(feasible=False, message='terrain coverage incomplete')
    terr = section.max(axis=0)
    barrier = terr + clearance_m
    # 可选高度地板：A→B最低几何绳对返航高速段会出现无必要的深俯冲。
    # 传入地板只抬高下界，不改变问题仍是线性的；最终端点/坡度约束不变。
    if floor_m is not None:
        barrier = np.maximum(barrier, floor_m)
    hA, hB = float(A['altitude']), float(B['altitude'])
    if sample_terrain is not None and (hA < barrier[0] or (end_step_m is None and hB < barrier[-1])):
        return dict(feasible=False, message='endpoint below clearance floor')
    if end_step_m is not None:
        if not math.isfinite(end_step_m) or end_step_m <= 0:
            raise ValueError('invalid endpoint step')
        # Raising B cannot repair an obstacle above the climb envelope from A.
        if np.any(barrier > hA + s * climb_gradient + 1e-7):
            return dict(feasible=False, message='above climb envelope')
    lower = barrier.copy()
    upper = np.full(M, np.inf)
    lower[0] = upper[0] = hA
    lower[-1] = upper[-1] = hB
    # A已经在稳定爬升：第一段坡度连续；B要求平飞进入：末段坡度0。
    slope_start = math.tan(math.radians(float(A['gamma'])))
    lower[1] = max(lower[1], hA + slope_start * ds)
    upper[1] = min(upper[1], hA + slope_start * ds)
    lower[-2] = max(lower[-2], hB)
    upper[-2] = min(upper[-2], hB)
    rows = []
    rhs = []
    for i in range(M - 1):
        # H_{i+1}-H_i <= g_up*ds
        rows.append({i: -1.0, i + 1: 1.0}); rhs.append(climb_gradient * ds)
        # H_i-H_{i+1} <= g_down*ds
        rows.append({i: 1.0, i + 1: -1.0}); rhs.append(descent_gradient * ds)
    cc = curvature_max * ds * ds
    for i in range(1, M - 1):
        rows.append({i - 1: 1.0, i: -2.0, i + 1: 1.0}); rhs.append(cc)
        rows.append({i - 1: -1.0, i: 2.0, i + 1: -1.0}); rhs.append(cc)
    ri = np.array([ii for ii, r in enumerate(rows) for _ in r])
    ci = np.array([j for r in rows for j in r])
    data = np.array([v for r in rows for v in r.values()])
    matrix = csr_matrix((data, (ri, ci)), shape=(len(rows), M))
    def solve():
        return linprog(np.ones(M), A_ub=matrix, b_ub=np.array(rhs),
                       bounds=list(zip(lower, upper)), method='highs')

    if lower[1] > upper[1]:
        return dict(feasible=False, message='initial slope below clearance floor')
    if end_step_m is None:
        res = solve()
    else:
        # Try the original endpoint first. Only relax B on proven infeasibility.
        res = solve() if max(barrier[-2:]) <= hB else None
        if res is None or res.status == 2:
            # A free, level endpoint gives the minimum feasible B in one LP.
            # Feasible heights form an interval, so no lower step can work.
            lower[-2:] = np.maximum(barrier[-2:], hB)
            upper[-2:] = hA + climb_gradient * D
            if np.any(lower[-2:] > upper[-2:]):
                return dict(feasible=False, message='endpoint above climb envelope')
            level = np.zeros(M); level[-2:] = (-1., 1.)
            objective = np.zeros(M); objective[-1] = 1.
            minimum = linprog(objective, A_ub=matrix, b_ub=np.array(rhs),
                              A_eq=level[None, :], b_eq=[0.],
                              bounds=list(zip(lower, upper)), method='highs')
            if not minimum.success:
                return dict(feasible=False, status=int(minimum.status), message=minimum.message)
            steps = max(1, math.ceil((minimum.x[-1]-hB-1e-7)/end_step_m))
            target = hB + steps * end_step_m
            if target > upper[-1] or target < max(barrier[-2:]):
                return dict(feasible=False, message='no reachable endpoint step')
            lower[-2:] = upper[-2:] = target
            res = solve()
    if res.status != 0:
        return dict(feasible=False, status=int(res.status), message=res.message)
    H = res.x
    slopes = np.diff(H) / ds
    gamma = np.degrees(np.arctan(slopes))
    dy2 = np.diff(H, 2) / ds ** 2 if M > 2 else np.array([0.0])
    clearance = H - barrier
    return dict(feasible=True, s=s, H=H, barrier=barrier, terrain=terr, M=M, ds=ds,
                D=D, course_deg=math.degrees(math.atan2(dx, dy)) % 360,
                ux=ux, uy=uy, east=ee, north=nn, clearance=clearance,
                min_barrier_clearance_m=float(clearance.min()),
                peak_altitude_m=float(H.max()), peak_at_s_m=float(s[H.argmax()]),
                gamma_deg=gamma, max_gamma_deg=float(gamma.max()), min_gamma_deg=float(gamma.min()),
                max_abs_curvature_1_m=float(np.abs(dy2).max()),
                contact_count=int((clearance < 0.5).sum()),
                slope_start_deg=float(gamma[0]), slope_end_deg=float(gamma[-1]))


def energy_along_profile(A, profile, *, climb_throttle=.96, descent_throttle=0.0, level_throttle=.45):
    """沿给定垂直剖面用点质量纵向模型前进；爬升96%、下降怠速、近水平给部分油门。"""
    s = profile['s']; H = profile['H']; ds = profile['ds']; D = profile['D']
    h = float(A['altitude'])
    V = float(A['tas']) / 3.6 if A.get('tas') else float(A['ias']) / 3.6 * math.exp(h / 18000.0)
    t = 0.0
    min_ias = max_ias = float(A['ias'])
    valid = True
    failed = None
    for i in range(len(s) - 1):
        slope = (H[i + 1] - H[i]) / ds
        gam = math.atan(slope)
        thr = climb_throttle if slope > .001 else descent_throttle if slope < -.001 else level_throttle
        st = np.array([0, 0, h, V, 0, 0, gam], float)
        excess, alpha = forces(st, thr, 10.5)
        acc = float(excess - G * math.sin(gam))
        dt = ds / max(15.0, V * math.cos(gam))
        V = V + acc * dt
        h = H[i + 1]
        t += dt
        st[2] = h; st[3] = V
        ias = float(airspeed(st))
        min_ias, max_ias = min(min_ias, ias), max(max_ias, ias)
        if ias < 180.0:
            valid = False
            failed = dict(reason='ias_below_180', s_m=float(s[i + 1]), ias=ias)
            break
    return dict(valid=valid, failure=failed, duration_s=round(t, 2),
                final_altitude_m=round(h, 2), final_ias_kmh=round(float(airspeed(np.array([0,0,h,V,0,0,0],float))),2),
                final_tas_kmh=round(V*3.6, 2), min_ias_kmh=round(min_ias,2),
                max_ias_kmh=round(max_ias,2), ias_limit_kmh=600.0,
                max_ias_under_600=max_ias<=600.5, final_under_600=float(airspeed(np.array([0,0,h,V,0,0,0],float)))<=600.0)


if __name__ == '__main__':
    tr=Terrain('air_afghan')
    auto=json.loads((HERE/'out'/'auto_AB_selection.json').read_text(encoding='utf8'))
    A=auto['robust_selection']['chosen']['A']
    bomb=json.loads((HERE/'out'/'bomb_run_plan_RECORDED_T1.json').read_text(encoding='utf8'))
    B=dict(east=bomb['entry']['east'],north=bomb['entry']['north'],altitude=bomb['bombing_altitude_msl_m'])
    prof=taut_profile(tr,A,B)
    print('feasible',prof['feasible'])
    if prof['feasible']:
        print({k:prof[k] for k in ('D','M','peak_altitude_m','peak_at_s_m','min_barrier_clearance_m','max_gamma_deg','min_gamma_deg','max_abs_curvature_1_m','contact_count','slope_start_deg','slope_end_deg')})
        print('energy',energy_along_profile(A,prof))
