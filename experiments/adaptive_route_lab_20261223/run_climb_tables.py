"""96% throttle climb-angle lookup tables for the IL-28 JS flight model.

Assumptions:
  * clean configuration (gear up, flaps 0), throttle fixed at 96%;
  * IAS in km/h, altitude in metres; the JS IAS/TAS relation is used;
  * 5 km / 10 km means horizontal ground-projected path length;
  * a cell is the boundary angle gamma (degrees) for which final IAS = 300;
    angles below it keep final IAS > 300.  '—' means even level flight at
    96% ends below 300 (no non-negative climb angle satisfies the condition);
  * steady/no-speed-loss table solves d(IAS)/dt = 0 at the initial state.

This is a model lookup, not a flight-test validation.
"""
import json
import math
from pathlib import Path

from lab.energy_model import drag_accel, thrust_accel

HERE = Path(__file__).resolve().parent
OUT = HERE / 'out' / 'climb_tables'
ALTITUDES = [0, 1000, 2000, 3000, 4000, 5000]
SPEEDS = [300, 350, 400, 450, 500, 550, 600, 650, 700, 750, 800]
G = 9.81
THROTTLE = .96


def ias_from_tas(tas, h):
    return tas * 3.6 * math.exp(-h / 18000.0)


def tas_from_ias(ias, h):
    return ias / 3.6 * math.exp(h / 18000.0)


def dynamics_time(v, h, gamma_deg):
    """Right hand side in time (seconds): TAS dv/dt, climb, horizontal speed."""
    ias = ias_from_tas(v, h)
    a = thrust_accel(ias, h, THROTTLE) - drag_accel(ias, h)
    g = math.radians(gamma_deg)
    return a - G * math.sin(g), v * math.sin(g), v * math.cos(g)


def final_ias(ias0, h0, gamma_deg, distance_m, dt=0.1):
    v = tas_from_ias(ias0, h0)
    h = float(h0)
    x = 0.0
    # Integrate in time; this stays stable when a steep climb approaches the
    # low-speed boundary (the old dx-domain integration had a v=0 singularity).
    while x < distance_m - 1e-8:
        if v <= 1.0 or h > 30000.0:
            return -999.0, v, h
        step = min(dt, max(1e-5, (distance_m - x) / max(20.0, v * math.cos(math.radians(gamma_deg)))))
        k1v, k1h, k1x = dynamics_time(v, h, gamma_deg)
        k2v, k2h, k2x = dynamics_time(v + .5*step*k1v, h + .5*step*k1h, gamma_deg)
        k3v, k3h, k3x = dynamics_time(v + .5*step*k2v, h + .5*step*k2h, gamma_deg)
        k4v, k4h, k4x = dynamics_time(v + step*k3v, h + step*k3h, gamma_deg)
        v += step * (k1v + 2*k2v + 2*k3v + k4v) / 6
        h += step * (k1h + 2*k2h + 2*k3h + k4h) / 6
        x += step * (k1x + 2*k2x + 2*k3x + k4x) / 6
        if v <= 1.0 or h > 30000.0:
            return -999.0, v, h
    return ias_from_tas(v, h), v, h


def max_angle_for_final(ias0, h0, distance_m, target_ias=300.0):
    f0 = final_ias(ias0, h0, 0.0, distance_m)[0]
    if f0 <= target_ias:
        return None
    lo, hi = 0.0, 40.0
    # 40 deg is well above any physically sustainable 5/10 km climb here;
    # this avoids the model leaving its low-angle IAS/TAS approximation.
    if final_ias(ias0, h0, hi, distance_m)[0] > target_ias:
        return hi
    for _ in range(40):
        mid = (lo + hi) / 2
        fi = final_ias(ias0, h0, mid, distance_m)[0]
        if fi > target_ias:
            lo = mid
        else:
            hi = mid
    return lo


def steady_angle(ias0, h0):
    """gamma for d(IAS)/dt=0 in a steady straight climb at the initial state.

    IAS=V*3.6*exp(-h/18000); dIAS/dt=0 gives
    T-D-g*sin(g) = V/18000 * dh/dt = V^2*sin(g)/18000.
    """
    T = thrust_accel(ias0, h0, THROTTLE)
    D = drag_accel(ias0, h0)
    V = tas_from_ias(ias0, h0)
    denom = G + V * V / 18000.0
    val = (T - D) / denom
    if val <= 0:
        return None
    return math.degrees(math.asin(min(1.0, val)))


def fmt(v):
    return '—' if v is None else f'{v:.1f}'


def markdown_table(table):
    lines = ['| 初速IAS km/h | ' + ' | '.join(str(s) for s in SPEEDS) + ' |',
             '|---|' + '---:|' * len(SPEEDS)]
    for h, row in zip(ALTITUDES, table):
        lines.append(f'| {h} m | ' + ' | '.join(fmt(v) for v in row) + ' |')
    return '\n'.join(lines)


def main():
    OUT.mkdir(parents=True, exist_ok=True)
    tables = {}
    for name, dist in [('5km', 5000.0), ('10km', 10000.0)]:
        tables[name] = [[max_angle_for_final(s, h, dist) for s in SPEEDS] for h in ALTITUDES]
    tables['steady'] = [[steady_angle(s, h) for s in SPEEDS] for h in ALTITUDES]
    data = dict(assumptions=dict(throttle_pct=96, configuration='clean: gear up/flaps 0',
                                 distance='horizontal ground-projected path',
                                 final_threshold_kmh=300, speeds=SPEEDS, altitudes=ALTITUDES),
                tables=tables)
    (OUT / 'il28_climb_angles_96.json').write_text(json.dumps(data, ensure_ascii=False, indent=2), encoding='utf8')
    md = ['# IL-28 96% 油门爬升角表（干净构型）', '',
          '说明：表内为最大爬升角（度，边界处末IAS=300 km/h；要严格大于300请取略小于表值）。'
          '5/10 km 按水平地面航程积分；`—` 表示即使平飞，96%油门也守不住目标条件。',
          '', '## 5 km', '', markdown_table(tables['5km']), '',
          '## 10 km', '', markdown_table(tables['10km']), '',
          '## 稳态不掉速（dIAS/dt=0，末=初）', '', markdown_table(tables['steady']), '']
    (OUT / 'il28_climb_angles_96.md').write_text('\n'.join(md), encoding='utf8')
    print('\n'.join(md))


if __name__ == '__main__':
    main()
