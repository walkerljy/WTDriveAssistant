"""Build the offline viewer from the two IL-28 flights."""
import csv
import json
from pathlib import Path
import webbrowser
import sys

import numpy as np
from scipy.spatial.transform import Rotation, Slerp

HERE = Path(__file__).resolve().parent
RECORDS = HERE.parent / 'flight_records'
STEP = 0.1
WINDOWS = (5, 10, 30, 50)


def read_flight(filename, segment):
    with (RECORDS / filename).open(encoding='utf-8-sig') as stream:
        rows = [r for r in csv.DictReader(stream) if int(r['segment_id']) == segment]

    def column(key):
        return np.array([float(r[key]) for r in rows])

    t = column('t_s')
    grid = np.arange(t[0], t[-1], STEP)
    state_time = column('state_t_s') if 'state_t_s' in rows[0] else t

    def sample(keys, times):
        return np.column_stack([np.interp(grid, times, column(k)) for k in keys.split()])

    angles = np.column_stack([column(k) for k in ('yaw_deg', 'pitch_deg', 'roll_deg')])
    attitude = Slerp(t, Rotation.from_euler('ZYX', angles, degrees=True))(grid)
    # Interval-average body rates from the preceding quaternion pair.
    rates = (attitude[:-1].inv() * attitude[1:]).as_rotvec(degrees=True) / STEP
    aero = sample('aoa_deg aos_deg', state_time)
    state = np.column_stack([np.vstack([np.zeros(3), rates]), aero])
    inputs = sample('aileron_pct elevator_pct rudder_pct', state_time) / 100
    speed = sample('ias_kmh', state_time).ravel()
    position = sample('north_m east_m', column('map_t_s'))
    altitude = sample('up_m', state_time).ravel()
    if 'gear_pct' in rows[0]:
        gear, flaps = sample('gear_pct flaps_pct', state_time).T
        airborne = (sample('agl_m', t).ravel() > 10) & (gear == 0) & (flaps == 0)
    else:
        airborne = altitude > 50
    valid = airborne & (speed >= 350) & (speed <= 650)
    return dict(name=filename, grid=grid, state=state, inputs=inputs, speed=speed,
                attitude=attitude, position=position, altitude=altitude, valid=valid)


def features(state, inputs, speed):
    x = np.column_stack([state, inputs, np.ones(len(state))])
    return np.column_stack([x, x * (speed[:, None] / 500 - 1)])


def fit(flight):
    valid = flight['valid']
    idx = np.flatnonzero(valid[:-1] & valid[1:])
    state = flight['state']
    x = features(state[idx], flight['inputs'][idx], flight['speed'][idx])
    return np.linalg.solve(x.T @ x + np.eye(x.shape[1]) * .1, x.T @ state[idx + 1])


def predict(flight, model, steps):
    # Each window starts from measured attitude/rates and holds its initial IAS.
    valid = flight['valid']
    boundaries = np.flatnonzero(np.diff(np.r_[False, valid, False])).reshape(-1, 2)
    starts = np.array([k for start, end in boundaries for k in range(start, end-1, steps)], dtype=int)
    result = [None] * len(valid)
    state = flight['state'][starts]
    rotation = flight['attitude'][starts]
    errors, baseline = [], []
    for h in range(steps):
        k = starts + h
        keep = (k + 1 < len(valid)) & valid[np.minimum(k + 1, len(valid)-1)]
        if not keep.any():
            break
        starts, k = starts[keep], k[keep]
        x = features(state[keep], flight['inputs'][k], flight['speed'][starts])
        state = x @ model
        rotation = rotation[keep] * Rotation.from_rotvec(state[:, :3] * STEP, degrees=True)
        error = np.rad2deg((rotation.inv() * flight['attitude'][k+1]).magnitude())
        for i, values in zip(k+1, np.column_stack([rotation.as_quat(), state[:, :3], error]).round(6)):
            result[i] = [*values.tolist(), h + 1]
        if h == steps-1:
            truth = flight['state'][k+1, :3]
            errors = np.abs(state[:, :3] - truth)
            baseline = np.abs(flight['state'][starts, :3] - truth)
    print(steps * STEP, 's, windows', len(errors), 'rate MAE', np.mean(errors, axis=0).round(2),
          'hold', np.mean(baseline, axis=0).round(2))
    return result


def export(flight, model):
    print(flight['name'], 'in scope (s)', flight['valid'].sum()*STEP)
    samples = np.column_stack([flight['grid'], flight['position'], flight['altitude'],
                               flight['speed'], flight['attitude'].as_quat(), flight['state'],
                               flight['inputs']])
    return dict(name=flight['name'], samples=samples.round(6).tolist(),
                predictions={n: predict(flight, model, n) for n in WINDOWS})


if __name__ == '__main__':
    train = read_flight('20261221_134412_610864.csv', 2)
    test = read_flight('20261221_131219_769609.csv', 6)
    model = fit(train)
    data = [export(flight, model) for flight in (test, train)]
    html = (HERE / 'viewer.html').read_text(encoding='utf-8')
    html = html.replace('/*VIEWER*/', (HERE / 'viewer.js').read_text(encoding='utf-8'))
    html = html.replace('/*AIRFRAME*/', (HERE / 'airframe.js').read_text(encoding='utf-8'))
    html = html.replace('/*MODEL*/', json.dumps(model.tolist()))
    output = HERE / 'IL28.html'
    output.write_text(html.replace('/*FLIGHTS*/', json.dumps(data, separators=(',', ':'), allow_nan=False)), encoding='utf-8')
    if '--open' in sys.argv:
        webbrowser.open(output.as_uri())
