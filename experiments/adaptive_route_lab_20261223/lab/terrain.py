"""Fast terrain lookup matching the exported TerrainGrid orientation/scale."""
import json
import math
from pathlib import Path

import numpy as np
from PIL import Image

ROOT = Path(__file__).resolve().parents[3]
TERRAIN = ROOT / 'tools' / 'compass' / 'terrain'
BOUNDS = {
    'air_ladoga': ((-32768.0, -32768.0), (32768.0, 32768.0)),
    'air_afghan': ((-65536.0, -65536.0), (65536.0, 65536.0)),
    'tunisia': ((-32768.0, -32768.0), (32768.0, 32768.0)),
    'avg_egypt_sinai': ((-65536.0, -65536.0), (65536.0, 65536.0)),
    'air_vietnam': ((-65536.0, -65536.0), (65536.0, 65536.0)),
    'air_denmark': ((-65536.0, -65536.0), (65536.0, 65536.0)),
}


class Terrain:
    def __init__(self, level):
        self.level = level
        self.meta = json.loads((TERRAIN / f'{level}.json').read_text(encoding='utf8'))
        # Ground/AGL must use the sea/river surface, never the bathymetry
        # encoded below it.  The catalog's water_level is elevation in metres
        # (e.g. 0 for Denmark, -100 for Ladoga, 1505 for Afghanistan lakes).
        try:
            catalog = json.loads((TERRAIN / 'catalog.json').read_text(encoding='utf8'))
            self.water_level = catalog.get(level, {}).get('water_level')
        except (OSError, ValueError, KeyError):
            self.water_level = None
        self.img = np.asarray(Image.open(TERRAIN / f'{level}.png'), dtype=np.float32)
        self.lo, self.hi = BOUNDS[level]
        self.cell = self.meta['cell_size']
        self.height_min = self.meta['height_min']
        self.height_range = self.meta['height_max'] - self.meta['height_min']
        self.fully_covered = self.meta.get('covered_fraction', 1.0) == 1.0

    def raw_at(self, east, north):
        """Raw terrain/bathymetry elevation (may be below the water surface)."""
        col = int((east - self.meta['origin_x']) / self.cell)
        row = int((north - self.meta['origin_z']) / self.cell)
        if not (0 <= col < self.img.shape[1] and 0 <= row < self.img.shape[0]):
            return None
        value = float(self.img[row, col])
        if value == 0 and not self.fully_covered:
            return None
        return self.height_min + value * self.height_range / 65535.0

    def at(self, east, north):
        """Surface elevation used for ground/AGL/planning: sea floor is water."""
        value = self.raw_at(east, north)
        if value is None:
            return None
        if self.water_level is not None:
            return max(value, float(self.water_level))
        return value

    def window(self, east, north, radius, stride=1):
        """Terrain samples in a square radius (grid pixel nearest lookup)."""
        col0 = max(0, int((east - radius - self.meta['origin_x']) / self.cell))
        col1 = min(self.img.shape[1] - 1, int((east + radius - self.meta['origin_x']) / self.cell))
        row0 = max(0, int((north - radius - self.meta['origin_z']) / self.cell))
        row1 = min(self.img.shape[0] - 1, int((north + radius - self.meta['origin_z']) / self.cell))
        if col1 < col0 or row1 < row0:
            return None
        block = self.img[row0:row1 + 1:stride, col0:col1 + 1:stride]
        if not self.fully_covered and np.any(block == 0):
            values = block[block != 0]
            if values.size == 0:
                return None
        else:
            values = block.ravel()
        values = self.height_min + values.astype(float) * self.height_range / 65535.0
        if self.water_level is not None:
            values = np.maximum(values, float(self.water_level))
        return values

    def max_in_window(self, east, north, radius, stride=1):
        values = self.window(east, north, radius, stride)
        return float(values.max()) if values is not None and values.size else None
