import math
import time
from concurrent.futures import ThreadPoolExecutor
from dataclasses import dataclass


def number(data, key):
    value = data.get(key)
    return float(value) if type(value) in (int, float) and math.isfinite(value) else None


@dataclass(frozen=True)
class Sample:
    at: float
    model: str
    yaw: float
    pitch: float
    roll: float
    ias: float
    tas: float
    height: float
    east: float
    north: float
    map_key: tuple
    agl: float | None = None
    gear: float | None = None
    flaps: float | None = None
    aoa: float | None = None
    aos: float | None = None
    vy: float | None = None
    surfaces: tuple = (None, None, None)
    map_dx: float | None = None
    map_dy: float | None = None
    ny_g: float | None = None
    state_at: float | None = None

    def motion_key(self):
        return (self.east, self.north, self.height, self.yaw, self.pitch, self.roll, self.ias)


@dataclass(frozen=True)
class RawFrame:
    state: object
    indicators: object
    map_info: object
    objects: object
    objects_at: float | None = None
    state_at: float | None = None


def parse(state, indicators, map_info, objects, at, roll_sign=-1, *, state_at=None):
    if not all(isinstance(d, dict) and d.get('valid') is True for d in (state, indicators, map_info)):
        return None
    model = indicators.get('type')
    if not isinstance(model, str) or not model or indicators.get('army') not in (None, 'air'):
        return None
    yaw, pitch, roll = (number(indicators, k) for k in ('compass', 'aviahorizon_pitch', 'aviahorizon_roll'))
    ias, tas, height = (number(state, k) for k in ('IAS, km/h', 'TAS, km/h', 'H, m'))
    if None in (yaw, pitch, roll, ias, tas, height) or min(ias, tas) < 0 or abs(pitch) > 95:
        return None

    def pair(key):
        value = map_info.get(key)
        if not isinstance(value, list) or len(value) != 2:
            return None
        return tuple(value) if all(type(v) in (int, float) and math.isfinite(v) for v in value) else None

    low, high = pair('map_min'), pair('map_max')
    if low is None or high is None or any(a >= b for a, b in zip(low, high)) or not isinstance(objects, list):
        return None
    player = next((d for d in objects if isinstance(d, dict) and d.get('type') == 'aircraft'
                   and d.get('icon') == 'Player'), None)
    if player is None:
        return None
    x, y = number(player, 'x'), number(player, 'y')
    if x is None or y is None:
        return None
    agl = number(indicators, 'radio_altitude')
    return Sample(at, model, math.radians(yaw), math.radians(-pitch), math.radians(roll_sign * roll),
                  ias, tas, height, low[0] + x * (high[0] - low[0]), high[1] - y * (high[1] - low[1]),
                  (low, high, map_info.get('map_generation'), pair('grid_zero')),
                  agl if agl is not None and agl >= 0 else None,
                  number(state, 'gear, %'), number(state, 'flaps, %'), number(state, 'AoA, deg'),
                  number(state, 'AoS, deg'), number(state, 'Vy, m/s'),
                  tuple(number(state, k) for k in ('aileron, %', 'elevator, %', 'rudder, %')),
                  number(player, 'dx'), number(player, 'dy'), number(state, 'Ny'), state_at)


class Poller:
    endpoints = ('state', 'indicators', 'map_info.json', 'map_obj.json')

    def __init__(self, roll_sign):
        import requests

        self.requests = requests
        self.roll_sign = roll_sign
        self.pool = ThreadPoolExecutor(max_workers=len(self.endpoints))
        self.sessions = {}
        for name in self.endpoints:
            session = requests.Session()
            session.trust_env = False
            self.sessions[name] = session

    def fetch(self, name):
        try:
            response = self.sessions[name].get(f'http://127.0.0.1:8111/{name}', timeout=(.12, .12))
            response.raise_for_status()
            return response.json(), time.monotonic()
        except (self.requests.RequestException, ValueError):
            return None, time.monotonic()

    def read(self):
        return self.read_frame()[0]

    def read_frame(self):
        entries = list(self.pool.map(self.fetch, self.endpoints))
        times = [at for _, at in entries]
        if max(times) - min(times) > .10:
            return None, None
        state, indicators, metadata, objects = (data for data, _ in entries)
        return (parse(state, indicators, metadata, objects, times[1], self.roll_sign, state_at=times[0]),
                RawFrame(state, indicators, metadata, objects, objects_at=times[3], state_at=times[0]))

    def close(self):
        self.pool.shutdown(wait=True)
        for session in self.sessions.values():
            session.close()
