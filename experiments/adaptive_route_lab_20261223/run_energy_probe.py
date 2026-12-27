"""Afghan 07:00 takeoff energy/climb probe (read-only diagnostic)."""
import json
import math
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))

from lab.energy_model import (accelerate_then_climb, best_climb, climb_state,
                              integrate_energy_climb, spiral_climb)
from lab.terrain import Terrain

OUT = HERE / 'out' / 'energy_probe'
OUT.mkdir(parents=True, exist_ok=True)
TERRAIN = Terrain('air_afghan')
RUNWAY_END = (41182.6, -51351.8)
H0 = 1969.0


def main():
    table = []
    for h in [0, 1000, 1969, 2500, 3000, 3500, 4000, 5000]:
        b = best_climb(h, throttle=1.0)
        fixed = climb_state(240.0, h, throttle=1.0)
        table.append(dict(
            altitude_m=h,
            max_roc_m_s=round(b['max_roc']['roc_m_s'], 2),
            max_roc_ias_kmh=round(b['max_roc']['ias'], 0),
            max_roc_gradient_pct=round(b['max_roc']['gradient_pct'], 1),
            max_gradient_pct=round(b['max_gradient']['gradient_pct'], 1),
            max_gradient_ias_kmh=round(b['max_gradient']['ias'], 0),
            ias240_throttle100_roc_m_s=round(fixed['roc_m_s'], 2),
            ias240_throttle100_gradient_pct=round(fixed['gradient_pct'], 1),
            ias240_throttle96=round(climb_state(240.0, h, throttle=.96)['roc_m_s'], 2),
        ))
    print('ALTITUDE / BEST CLIMB (clean, full throttle)')
    for r in table:
        print(r)

    print('\nCLIMB TIME/DISTANCE FROM AFGHAN RUNWAY 1969 m')
    climbs = []
    for target in [2500, 3000, 3500, 4000]:
        straight = integrate_energy_climb(H0, target, throttle=1.0, bank_deg=0.0)
        spiral25 = integrate_energy_climb(H0, target, throttle=1.0, bank_deg=25.0)
        rec = dict(target=target, straight=straight, spiral_bank25_deg=spiral25)
        climbs.append(rec)
        print(target, 'straight', {k: round(v, 1) if isinstance(v, float) else v for k, v in straight.items()},
              '| spiral25', {k: round(v, 1) if isinstance(v, float) else v for k, v in spiral25.items()})

    spirals = []
    for bank in [20.0, 25.0, 30.0, 35.0]:
        s = spiral_climb(1969.0, bank, throttle=1.0)
        s2 = spiral_climb(3000.0, bank, throttle=1.0)
        spirals.append(dict(bank=bank, at1969=s, at3000=s2))
        print('spiral bank', bank, '1969:', {k: round(v, 1) for k, v in s.items()},
              '3000:', {k: round(v, 1) for k, v in s2.items()})

    print('\nREALISTIC ACCELERATE-THEN-CLIMB FROM INITIAL IAS')
    accel_cases = []
    for ias0 in [240.0, 280.0, 350.0, 420.0]:
        for target in [2500.0, 3000.0, 3500.0]:
            straight = accelerate_then_climb(H0, target, ias0, throttle=1.0, bank_deg=0.0)
            bank25 = accelerate_then_climb(H0, target, ias0, throttle=1.0, bank_deg=25.0)
            rec = dict(ias0=ias0, target=target, straight=straight, spiral_bank25=bank25)
            accel_cases.append(rec)
            print('ias0', ias0, 'target', target,
                  'straight', {k: round(v, 1) if isinstance(v, float) else v for k, v in straight.items()},
                  '| spiral25', {k: round(v, 1) if isinstance(v, float) else v for k, v in bank25.items()})

    print('\nSTRAIGHT RAY TERRAIN FROM RUNWAY FAR END (distance 1..12 km)')
    rays = []
    for bearing in range(210, 401, 10):
        b = bearing % 360
        h = math.radians(b)
        dx, dy = math.sin(h), math.cos(h)
        max_req = -999
        at = None
        for d in range(500, 12001, 250):
            z = TERRAIN.at(RUNWAY_END[0] + dx * d, RUNWAY_END[1] + dy * d)
            if z is None:
                continue
            req = (z + 150.0 - H0) / d
            if req > max_req:
                max_req = req; at = d
        rec = dict(bearing=b, max_required_gradient_pct=round(max_req * 100, 1),
                   at_distance_m=at)
        rays.append(rec)
        print(rec)
    data = dict(h0=H0, runway_end=RUNWAY_END, climb_table=table, climbs=climbs,
                spirals=spirals, accelerate_then_climb=accel_cases, straight_rays=rays,
                note='clean config, no flaps/gear drag; full throttle except marked; ISA-like TAS conversion exp(h/18000)')
    (OUT / 'afghan_energy_probe.json').write_text(json.dumps(data, ensure_ascii=False, indent=2), encoding='utf8')
    print('\nwrote', OUT / 'afghan_energy_probe.json')


if __name__ == '__main__':
    main()
