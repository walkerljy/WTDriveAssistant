"""Estimate P-47 roll residuals from propeller load and RPM changes, without writing gains."""
import argparse
import json
from pathlib import Path

import numpy as np
import pandas as pd
from scipy.optimize import least_squares

ROOT = Path(__file__).resolve().parents[1]
MODEL = json.loads((ROOT / 'aircraft/p47d30.js').read_text().split('=', 1)[1].strip().rstrip(';'))


def windows(d, pitch, joint=False):
    d = d[d.model == MODEL['model']]
    t = d.t_s.to_numpy()
    s = d.ias_kmh / MODEL['referenceKmh']
    h = s**2
    p, q, r = d.p_deg_s, d.q_deg_s, d.r_deg_s
    roll = MODEL['roll']
    free = h*(roll['bias'] - roll['beta']*d.aos_deg + roll['aileron']*d.aileron_pct/100
              + roll['rudder']*d.rudder_pct/100) + s*(roll['rollRate']*p + roll['yawRate']*r)
    free += roll['pq']*np.radians(p)*q
    n = d.rpm_1 / 2700
    # Local linear approximation of Cq(J, pitch). Gear ratio, D and inertia
    # are absorbed into the coefficients. IAS/TAS estimates sqrt(rho/rho0).
    if pitch:
        scale = (n*d.ias_kmh/d.tas_kmh)**2
        load = [scale, scale*(d.prop_pitch_1_deg-30)/10, scale*(d.tas_kmh/450/n-1)]
    else:
        # Useful propulsive power / RPM only: ignores efficiency and static load.
        load = [d.thrust_1_kgf/1200 * d.tas_kmh/450 / n]
    if joint:
        # Basis matches the shared P-47 clean-flight model in its pre-stall range.
        scale = s.clip(.7, 1.4)**MODEL['pitch']['exponent']
        e = d.elevator_pct/100
        features = dict(bias=h, beta=-h*d.aos_deg, rollRate=s*p, yawRate=s*r,
                        pq=np.radians(p)*q, aileron=h*d.aileron_pct/100, rudder=h*d.rudder_pct/100,
                        alpha=h*scale*d.aoa_deg, pitchRate=s*scale*q, pr=np.radians(p)*r,
                        push=h*scale*e.clip(upper=0), pull=h*scale*e.clip(lower=0),
                        rpm2=load[0], blade=load[1], advance=load[2],
                        shaft=d.power_1_hp/2000/n, gyroPitch=n*r, gyroYaw=-n*q)
        x = np.column_stack(list(features.values()))
    else:
        x = np.column_stack([free, h, *load])
    ok = ((d.gear_pct == 0) & (d.airbrake_pct == 0) & (d.flaps_pct == 0)
          & (d.ias_kmh >= 170) & (d.aoa_deg.abs() < 15.5) & (d.aos_deg.abs() < 15)
          & (d.dt_s < .085) & (n > .2) & np.isfinite(x).all(axis=1))
    # Integrate between smoothed rate observations instead of differentiating noisy RPM.
    i = np.arange(3, len(t), 3)
    j = np.searchsorted(t, t[i]+.33)
    i, j = i[j+2 < len(t)], j[j+2 < len(t)]
    bad = np.cumsum(~ok.to_numpy())
    keep = (bad[j+2] == bad[i-3]) & (d.segment_id.values[i-2] == d.segment_id.values[j+2])
    i, j = i[keep], j[keep]
    dt = t[j]-t[i]
    integral = np.nancumsum((x[:-1]+x[1:])*.5*np.diff(t)[:, None], axis=0)
    mean = (integral[j-1]-integral[i-1])/dt[:, None]
    inertia = (d.rpm_1.values[j]-d.rpm_1.values[i])/dt/1000
    if joint:
        out = pd.DataFrame(mean, columns=features.keys())
        out['inertia'] = inertia
        out['start'], out['end'] = t[i-2], t[j+2]
        for axis, rate in zip(('roll', 'pitch', 'yaw'), (p, q, r)):
            smooth = rate.rolling(5, center=True).mean().to_numpy()
            out[axis] = (smooth[j]-smooth[i])/dt
        return out
    rates = p.rolling(5, center=True).mean().to_numpy()
    residual = (rates[j]-rates[i])/dt - mean[:, 0]
    quiet = ((d.aileron_pct.abs() < 12) & (p.abs() < 12) & (d.aos_deg.abs() < 3))
    moving = np.cumsum(~quiet.to_numpy())
    return np.column_stack([t[i], moving[j] == moving[i-1], residual, mean[:, 1:], inertia])


def compare(samples, flights):
    t, quiet, residual = samples[:, :3].T
    # Leave one flight out. With one log, withhold alternating blocks with guard time.
    groups = flights if flights.max() else t//8 % 4
    test_sets = [(groups != g, groups == g) for g in np.unique(groups)]
    if not flights.max():
        test_sets = [(train & (t%8 > .6) & (t%8 < 7.4), test) for train, test in test_sets]
    for name, subset in [('all', quiet >= 0), ('quiet', quiet == 1)]:
        print(name, int(subset.sum()), 'overlapping windows, roll MAE in deg/s^2')
        if not test_sets or any((train & subset).sum() < 30 for train, test in test_sets):
            print('Insufficient independent data')
            continue
        print('baseline', round(float(abs(residual[subset]).mean()), 4))
        for label, cols in [('bias', [3]), ('bias+inertia', [3,-1]),
                            ('bias+load', slice(3,-1)), ('bias+load+inertia', slice(3,None))]:
            a = samples[:, cols]
            errors = residual.copy()
            coeffs = []
            for train, test in test_sets:
                m = train & subset
                if np.linalg.matrix_rank(a[m]) < a.shape[1]:
                    print(label, 'not identifiable')
                    break
                fit = least_squares(lambda w: a[m]@w-residual[m], np.zeros(a.shape[1]),
                                    loss='soft_l1', f_scale=2)
                errors[test] -= a[test]@fit.x
                coeffs.append(fit.x.round(3).tolist())
            else:
                print(label, round(float(abs(errors[subset]).mean()), 4), 'fold coefficients', coeffs)


def joint_fit(data):
    """Fit the same aerodynamic terms in every candidate, scoring squared errors."""
    aero = dict(roll='bias beta rollRate yawRate pq aileron rudder',
                pitch='bias alpha pitchRate pr push pull',
                yaw='bias beta rollRate yawRate pq rudder')
    load = 'rpm2 blade advance'
    cases = dict(roll=['inertia', load, load+' inertia', 'shaft'],
                 pitch=['gyroPitch'], yaw=['gyroYaw'])
    # Withhold whole flights, or whole time blocks. Never split a rate window.
    group = data.flight
    if group.nunique() == 1:
        data = data[data.start//8 == data.end//8]
        group = data.start//8 % 4
    if group.nunique() < 2:
        raise ValueError('Need more than one flight or time block')
    print(len(data), 'windows | RMSE deg/s^2 | train / held out | extra coefficients by fold')
    for axis, names in aero.items():
        y = data[axis].to_numpy()
        base = names.split()
        original = data[base].to_numpy() @ [MODEL[axis][key] for key in base]
        print(axis, 'original', round(float(np.sqrt(np.mean((original-y)**2))), 4))
        for extra in ['', *cases[axis]]:
            x = data[base+extra.split()].to_numpy()
            train, test, coeffs = [], [], []
            for g in group.unique():
                m = (group != g).to_numpy()
                # Fit increments. A control never exercised in the training fold
                # retains its current coefficient, rather than being zeroed.
                active = np.any(x[m] != 0, axis=0)
                w = np.zeros(x.shape[1])
                delta, _, rank, _ = np.linalg.lstsq(x[m][:, active], y[m]-original[m], rcond=None)
                if rank < active.sum() or not active[len(base):].all():
                    print(extra or 'aero', 'rank deficient')
                    break
                w[active] = delta
                err = (original+x@w-y)**2
                train.extend(err[m])
                test.extend(err[~m])
                coeffs.append(w[len(base):].round(4).tolist())
            else:
                print(extra or 'aero', '%.4f / %.4f' % (np.sqrt(np.mean(train)), np.sqrt(np.mean(test))),
                      coeffs if extra else '')


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('logs', type=Path, nargs='+')
    parser.add_argument('--joint', action='store_true', help='Joint aerodynamic and propeller fit')
    parser.add_argument('--cycles', type=float, nargs=3, metavar=('START', 'SPLIT', 'END'),
                        help='Cross-check two throttle cycles in a single log (seconds)')
    args = parser.parse_args()
    frames = [pd.read_csv(path) for path in args.logs]
    pitch = all('prop_pitch_1_deg' in d and d.prop_pitch_1_deg.notna().any() for d in frames)
    print('Load model:', 'RPM + pitch + advance' if pitch else 'thrust*TAS/RPM proxy (pitch missing)')
    if args.joint and (not pitch or any('power_1_hp' not in d for d in frames)):
        parser.error('Joint fit needs propeller pitch and engine power in every log')
    data = [windows(d, pitch, args.joint) for d in frames]
    if any(len(x) == 0 for x in data):
        parser.error('Each log needs clean airborne P-47D-30 windows')
    if args.cycles:
        if not args.joint or len(data) != 1:
            parser.error('--cycles needs --joint with one log')
        start, split, end = args.cycles
        x = data[0]
        data = [x[(x.start >= a) & (x.end <= b)] for a,b in ((start, split), (split, end))]
        if any(len(d) < 20 for d in data):
            parser.error('Insufficient clean windows in each cycle')
    if args.joint:
        joint_fit(pd.concat([d.assign(flight=i) for i, d in enumerate(data)], ignore_index=True))
    else:
        compare(np.vstack(data), np.repeat(np.arange(len(data)), list(map(len, data))))
