"""Energy/climb performance of the IL-28 JS model for planning diagnostics."""
import json
import math
from pathlib import Path

ROOT = Path(__file__).resolve().parents[3]
MODEL = json.loads((ROOT / 'aircraft' / 'il28.js').read_text(encoding='utf8')
                   .split('=', 1)[1].strip().removesuffix(';'))


def drag_accel(ias_kmh, altitude_m, load_factor=1.0, extra_drag=0.0):
    ratio = ias_kmh / MODEL['lift']['referenceKmh']
    base = MODEL['drag']['base'] * ratio * ratio
    induced = MODEL['drag']['induced'] * (load_factor ** 2) / max(0.05, ratio * ratio)
    extra = extra_drag * ratio * ratio
    return 9.81 * (base + induced + extra)


def thrust_accel(ias_kmh, altitude_m, throttle=1.0):
    return (MODEL['thrust']['acceleration']
            * math.exp(-max(0.0, altitude_m) / MODEL['thrust']['heightScaleM'])
            * (1 - MODEL['thrust']['speedLoss'] * min(1.0, ias_kmh / MODEL['referenceKmh']))
            * throttle)


def tas_ms(ias_kmh, altitude_m):
    return (ias_kmh / 3.6) * math.exp(max(0.0, altitude_m) / 18000.0)


def climb_state(ias_kmh, altitude_m, throttle=1.0, load_factor=1.0, extra_drag=0.0):
    d = drag_accel(ias_kmh, altitude_m, load_factor, extra_drag)
    t = thrust_accel(ias_kmh, altitude_m, throttle)
    sin_g = max(-1.0, min(1.0, (t - d) / 9.81))
    roc = tas_ms(ias_kmh, altitude_m) * max(0.0, sin_g)
    return dict(ias=ias_kmh, drag=d, thrust=t, sin_gamma=sin_g,
                gradient_pct=sin_g * 100.0, roc_m_s=roc)


def best_climb(altitude_m, throttle=1.0, load_factor=1.0, extra_drag=0.0):
    """Scan IAS to find both max ROC and max gradient steady-climb states."""
    best_roc = None
    best_grad = None
    for ias10 in range(1600, 6001, 10):
        ias = ias10 / 10.0
        st = climb_state(ias, altitude_m, throttle, load_factor, extra_drag)
        if st['sin_gamma'] <= 0:
            continue
        if best_roc is None or st['roc_m_s'] > best_roc['roc_m_s']:
            best_roc = st
        if best_grad is None or st['sin_gamma'] > best_grad['sin_gamma']:
            best_grad = st
    return dict(max_roc=best_roc, max_gradient=best_grad)


def spiral_climb(altitude_m, bank_deg, throttle=1.0, ias_kmh=None):
    """One steady climbing turn: best ROC at load factor 1/cos(bank)."""
    n = 1.0 / math.cos(math.radians(bank_deg))
    if ias_kmh is None:
        best = best_climb(altitude_m, throttle, n)['max_roc']
    else:
        best = climb_state(ias_kmh, altitude_m, throttle, n)
    v = tas_ms(best['ias'], altitude_m)
    radius = v * v / (9.81 * math.tan(math.radians(bank_deg)))
    period = 2 * math.pi * radius / max(1.0, v)
    return dict(bank_deg=bank_deg, load_factor=n, ias=best['ias'],
                roc_m_s=best['roc_m_s'], radius_m=radius, period_s=period,
                altitude_gain_per_turn_m=best['roc_m_s'] * period)


def integrate_energy_climb(h0, h1, throttle=1.0, bank_deg=0.0, step=25.0):
    """Time/distance/fuel-ish integral using best-ROC speed at each altitude."""
    n = 1.0 / math.cos(math.radians(bank_deg))
    h = min(h0, h1)
    end = max(h0, h1)
    time_s = 0.0
    horizontal_m = 0.0
    height = h
    ias_hist = []
    while height < end - 1e-6:
        st = best_climb(height, throttle, n)['max_roc']
        if st is None or st['roc_m_s'] <= 0.01:
            return None
        dh = min(step, end - height)
        dt = dh / st['roc_m_s']
        v_tas = tas_ms(st['ias'], height)
        gamma = math.asin(max(-1.0, min(1.0, st['sin_gamma'])))
        time_s += dt
        horizontal_m += v_tas * math.cos(gamma) * dt
        ias_hist.append(st['ias'])
        height += dh
    return dict(h0=h0, h1=h1, time_s=time_s, horizontal_m=horizontal_m,
                avg_roc_m_s=(end - h) / time_s if time_s else 0.0,
                ias_mean=sum(ias_hist) / max(1, len(ias_hist)),
                ias_first=ias_hist[0] if ias_hist else None,
                ias_last=ias_hist[-1] if ias_hist else None)


def accelerate_then_climb(h0, h1, ias0, throttle=1.0, bank_deg=0.0,
                          dt=0.5, max_seconds=600.0):
    """Energy-state time simulation: level accelerate to best-ROC IAS, then
    hold that IAS and climb at Ps(h,V).  Throttle is fixed; bank sets load factor
    (1/cos bank) for a climbing turn.  Returns time, path distance, final IAS."""
    n = 1.0 / math.cos(math.radians(bank_deg))
    h = float(h0); ias = float(ias0); t = 0.0; horizontal = 0.0
    accel_time = 0.0
    while h < h1 - 1e-6 and t < max_seconds:
        best = best_climb(h, throttle, n)['max_roc']
        if best is None or best['roc_m_s'] <= 0.01:
            return None
        vbest = best['ias']
        st = climb_state(ias, h, throttle, n)
        if ias < vbest - 0.5:
            # level acceleration: all excess thrust goes to increasing speed
            v_ms = ias / 3.6
            accel = 9.81 * st['sin_gamma']
            ias_new = ias + 3.6 * max(0.0, accel) * dt
            # don't overshoot best speed this step
            if ias_new > vbest:
                dt_use = dt * max(0.0, (vbest - ias) / max(1e-6, ias_new - ias))
                dt_use = max(0.0, min(dt, dt_use))
            else:
                dt_use = dt
            horizontal += v_ms * dt_use
            ias = ias + 3.6 * max(0.0, accel) * dt_use
            t += dt_use
            accel_time += dt_use
        else:
            # hold best-ROC IAS; excess thrust becomes climb
            st2 = climb_state(vbest, h, throttle, n)
            dh = st2['roc_m_s'] * dt
            v_tas = tas_ms(vbest, h)
            gamma = math.asin(max(-1.0, min(1.0, st2['sin_gamma'])))
            horizontal += v_tas * math.cos(gamma) * dt
            h += dh
            ias = vbest
            t += dt
    if h < h1 - 1e-3:
        return None
    return dict(h0=h0, h1=h1, ias0=ias0, bank_deg=bank_deg, time_s=t,
                accel_time_s=accel_time, climb_time_s=t - accel_time,
                horizontal_m=horizontal, avg_roc_m_s=(h - h0) / max(1e-6, t),
                final_ias=ias, load_factor=n)
