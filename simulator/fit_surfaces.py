"""Fit IL-28 surface travel on quick-turn 01–03 and validate on 04–05.

Run with Python, NumPy, SciPy and Numba. Prints estimates without modifying IL28.
"""
import json
from pathlib import Path

import numpy as np
from numba import njit
from scipy.optimize import minimize


ROOT = Path(__file__).resolve().parents[1]
STEP = .01
AXES = ('aileron', 'elevator', 'rudder')
FIELDS = ('delaySeconds', 'travelSeconds', 'maxTravelPerSecond',
          'authorityStartKmh', 'authorityExponent')


def read(number):
    path = ROOT / 'flight_records' / f'quick-turn-{number:02}.csv'
    names = ['receive_s', 'ias_kmh', 'roll_sent', 'pitch_sent', 'yaw_sent']
    names += [axis+'_pct' for axis in AXES]
    data = np.genfromtxt(path, delimiter=',', names=True, usecols=names)
    time = data['receive_s']-data['receive_s'][0]
    ticks = np.arange(0, time[-1]+2*STEP, STEP)
    speed = np.interp(ticks, time, data['ias_kmh'])
    # vJoy holds the last command until the next write.
    idx = np.searchsorted(time, ticks, side='right')-1
    commands = np.array([data[key][idx] for key in names[2:5]])
    keep = (time>1) & (data['ias_kmh']>160)
    for gap in np.flatnonzero(np.diff(time)>.15):
        keep[gap+1:gap+31] = False
    measured = np.array([data[key][keep]/100 for key in names[5:]])
    return ticks, speed, commands, time[keep], measured


@njit
def simulate(commands, speed, tau, rate, onset, exponent):
    result = np.empty_like(commands)
    position = 0.
    fraction = 1-np.exp(-STEP/tau)
    for i, command in enumerate(commands):
        scale = (onset/speed[i])**exponent if speed[i]>onset else 1.
        change = (scale*command-position)*fraction
        maximum = STEP*rate*scale
        position += max(-maximum, min(maximum, change))
        result[i] = position
    return result


def errors(records, axis, params):
    delay, tau, rate, onset, exponent = params
    residuals = []
    for ticks, speed, commands, time, measured in records:
        predicted = simulate(commands[axis], speed, tau, rate, onset, exponent)
        residuals.append(np.interp(time-delay, ticks, predicted)-measured[axis])
    return np.concatenate(residuals)


def fit(records, axis, start, limited):
    def loss(params):
        e = errors(records, axis, params)
        return np.mean(np.sqrt(e*e+.0001))

    bounds = [(0, .18), (.04, .70), (.4, 8) if limited else (100, 100), (350, 750), (.5, 5)]
    return minimize(loss, start, method='Nelder-Mead', bounds=bounds,
                    options={'maxiter': 300, 'xatol': .0001}).x


if __name__ == '__main__':
    config = (ROOT / 'aircraft/il28.js').read_text(encoding='utf-8')
    model = json.loads(config.split('=', 1)[1].strip().removesuffix(';'))
    flights = [read(i) for i in range(1, 6)]
    print(*FIELDS, 'MAE in percentage points (04, 05, pooled)')
    for i, axis in enumerate(AXES):
        start = [.06, (.2, .26, .41)[i], 100, (490, 570, 580)[i], 2.]
        baseline = fit(flights[:3], i, start, False)
        start = baseline.copy()
        start[2] = (3.2, 2.5, 1.65)[i]
        limited = fit(flights[:3], i, start, True)
        current = np.array([model[key][i] for key in FIELDS])
        for name, params in [('uncapped', baseline), ('limited', limited), ('installed', current)]:
            mae = [100*np.mean(abs(errors(group, i, params)))
                   for group in (flights[3:4], flights[4:], flights[3:])]
            print(axis, name, params.round(4).tolist(), np.round(mae, 3))
