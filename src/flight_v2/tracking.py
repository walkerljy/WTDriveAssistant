"""Aiming references for the simulator's local map markers (no weapon input)."""

import math
from dataclasses import dataclass

from .geometry import wrap
from .telemetry import number


BOMB_TARGET_TYPES = frozenset({'bombing_point', 'bombing_target', 'bomb_point'})
ACQUIRE_ANGLE = math.radians(5)
RELEASE_ANGLE = math.radians(15)
RELEASE_DISTANCE_M = 1000


@dataclass(frozen=True)
class Candidate:
    key: tuple[float, float]
    bearing: float
    distance: float

    @property
    def direction(self):
        # Controller convention: north, east, down. Zero down means 0° pitch.
        return math.cos(self.bearing), math.sin(self.bearing), 0.0


def candidates(sample, objects):
    if sample is None or not isinstance(objects, list):
        return []
    low, high, *_ = sample.map_key
    result = []
    for obj in objects:
        if not isinstance(obj, dict) or not isinstance(obj.get('type'), str) or obj['type'] not in BOMB_TARGET_TYPES:
            continue
        x, y = number(obj, 'x'), number(obj, 'y')
        if x is None or y is None or not (0 <= x <= 1 and 0 <= y <= 1):
            continue
        east = low[0] + x * (high[0] - low[0]) - sample.east
        north = high[1] - y * (high[1] - low[1]) - sample.north
        distance = math.hypot(east, north)
        if distance > 1 and math.isfinite(distance):
            result.append(Candidate((x, y), math.atan2(east, north), distance))
    return result


class Tracker:
    def __init__(self):
        self.stop()

    def stop(self):
        self.enabled = False
        self.lock = None
        self.map_key = None

    def start(self):
        self.stop()
        self.enabled = True

    def update(self, sample, objects):
        if not self.enabled:
            return None
        if sample is None or not isinstance(objects, list):
            self.stop()
            return None
        if self.map_key is not None and sample.map_key != self.map_key:
            self.stop()
            return None
        self.map_key = sample.map_key
        found = candidates(sample, objects)

        def error(target):
            return abs(wrap(target.bearing - sample.yaw))

        if self.lock is not None:
            target = next((item for item in found if item.key == self.lock.key), None)
            if target is None or target.distance < RELEASE_DISTANCE_M or error(target) > RELEASE_ANGLE:
                self.stop()
                return None
        else:
            target = min((item for item in found if item.distance >= RELEASE_DISTANCE_M
                          and error(item) <= ACQUIRE_ANGLE + 1e-9),
                         key=lambda item: (error(item), item.distance), default=None)
        self.lock = target
        return target
