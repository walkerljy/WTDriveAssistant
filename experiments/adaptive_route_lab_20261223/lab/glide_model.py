"""Steady straight-glide solver for the JS free-flight IL-28 model.

Not a real-world performance table: it solves the same lift/drag/thrust fit
used by simulator/flight.js for a steady flight-path angle, full flaps and
gear-down extra drag.  IAS is the control variable because the model's drag
uses IAS pressure; thrust availability decreases with pressure altitude.
"""
import json
import math
from pathlib import Path

ROOT = Path(__file__).resolve().parents[3]
MODEL = json.loads((ROOT / 'aircraft' / 'il28.js').read_text(encoding='utf8')
                   .split('=', 1)[1].strip().removesuffix(';'))
L, D, T = MODEL['lift'], MODEL['drag'], MODEL['thrust']


def _lift_factor(ias, alpha, flaps_pct=100.0):
    low = L['lowSpeedBonus'] * max(0.0, min(1.0, (L['fadeEndKmh'] - ias) / L['fadeWidthKmh']))
    stall = max(0.0, min(1.0, (abs(alpha) - L['stallDeg']) / L['stallWidthDeg']))
    # linear interpolation of flap nodes as in flight.js
    nodes = MODEL['flaps']
    if flaps_pct >= nodes[-1]['pct']:
        fl = nodes[-1]
    else:
        i = next(i for i, node in enumerate(nodes) if node['pct'] >= flaps_pct)
        a, b = nodes[i - 1], nodes[i]
        w = (flaps_pct - a['pct']) / (b['pct'] - a['pct'])
        fl = {k: a[k] + w * (b[k] - a[k]) for k in ('lift',)}
    return (L['base'] + low + fl['lift'] + L['alpha'] * max(L['minDeg'], min(L['maxDeg'], alpha))) * (1 - L['stallLoss'] * stall), stall


def _alpha_for_lift(ias, angle_deg, flaps_pct):
    r2 = (ias / L['referenceKmh']) ** 2
    target = math.cos(math.radians(angle_deg)) / r2
    solutions = []
    prev = None
    for k in range(541):
        a = -13.0 + 27.0 * k / 540
        v, _ = _lift_factor(ias, a, flaps_pct)
        if prev is not None and (prev[1] - target) * (v - target) <= 0:
            l, h, pl = prev[0], a, prev[1]
            for _ in range(48):
                mid = (l + h) / 2
                mv, _ = _lift_factor(ias, mid, flaps_pct)
                if (pl - target) * (mv - target) <= 0:
                    h = mid
                else:
                    l, pl = mid, mv
            solutions.append((l + h) / 2)
        prev = (a, v)
    return min(solutions, key=abs) if solutions else None


def steady(ias, altitude_m, angle_deg=20.0, flaps_pct=100.0, gear_down=True):
    alpha = _alpha_for_lift(ias, angle_deg, flaps_pct)
    if alpha is None:
        return None
    liftfactor, stall = _lift_factor(ias, alpha, flaps_pct)
    ratio = ias / L['referenceKmh']
    pressure = ratio * ratio
    extra = .06 if gear_down else 0.0
    if flaps_pct:
        extra += .12 * flaps_pct / 100.0
    dragcoef = (D['base'] + D['induced'] * liftfactor * liftfactor
                + D['alpha'] * math.sin(math.radians(alpha)) ** 2
                + D['stall'] * stall + extra)
    drag_acc = 9.81 * pressure * dragcoef
    required = drag_acc - 9.81 * math.sin(math.radians(angle_deg))
    avail = (T['acceleration'] * math.exp(-max(0.0, altitude_m) / T['heightScaleM'])
             * (1 - T['speedLoss'] * min(1.0, ias / MODEL['referenceKmh'])))
    return dict(ias=ias, alpha_deg=alpha, stall=stall, drag_acc=drag_acc,
                required_acc=required, available_acc=avail,
                throttle=required / avail if avail > 0 else float('nan'))


def speed_for_throttle(throttle_margin, altitude_m, angle_deg=20.0,
                       flaps_pct=100.0, gear_down=True, ias_lo=405.0, ias_hi=700.0):
    """High-speed steady branch root: steady-throttle = requested margin."""
    # Required throttle is monotonically increasing on the high-speed branch.
    lo, hi = ias_lo, ias_hi
    prev = None
    for ias in range(int(ias_lo), int(ias_hi) + 1, 2):
        st = steady(ias, altitude_m, angle_deg, flaps_pct, gear_down)
        if st is None:
            continue
        val = st['throttle'] - throttle_margin
        if prev is not None and prev[1] <= 0 <= val:
            lo, hi = prev[0], ias
            pl = prev[1]
            for _ in range(45):
                mid = (lo + hi) / 2
                mv = steady(mid, altitude_m, angle_deg, flaps_pct, gear_down)['throttle'] - throttle_margin
                if (pl <= 0) == (mv <= 0):
                    lo, pl = mid, mv
                else:
                    hi = mid
            return (lo + hi) / 2
        prev = (ias, val)
    return None


def idle_high_root(altitude_m, angle_deg=20.0, flaps_pct=100.0, gear_down=True):
    return speed_for_throttle(0.0, altitude_m, angle_deg, flaps_pct, gear_down, ias_lo=380.0)
