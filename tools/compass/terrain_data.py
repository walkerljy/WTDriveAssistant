import hashlib
import json
import math
from dataclasses import dataclass
from functools import lru_cache
from pathlib import Path
from time import monotonic


TERRAIN_DIR = Path(__file__).resolve().with_name('terrain')


@dataclass(frozen=True)
class Level:
    bounds: tuple
    water_level: float | None


KNOWN_MAP_IMAGES = {
    'f1fad1bcbe03b93d717a311862345cd7a55de5f06e4d9d30fa33c1199ad5cae8': 'air_denmark',
}


def load_catalog():
    try:
        catalog = json.loads((TERRAIN_DIR / 'catalog.json').read_text(encoding='utf-8'))
        return {
            name: Level(tuple((tuple(low), tuple(high)) for low, high in item['bounds']), item['water_level'])
            for name, item in catalog.items()
        }
    except (OSError, ValueError, KeyError, TypeError):
        return {}


LEVELS = load_catalog()


class TerrainGrid:
    def __init__(self, image, metadata, water_level):
        self.image = image
        self.pixels = image.load()
        self.origin_x = metadata['origin_x']
        self.origin_z = metadata['origin_z']
        self.cell_size = metadata['cell_size']
        self.height_min = metadata['height_min']
        self.height_scale = (metadata['height_max'] - self.height_min) / 65535
        self.fully_covered = metadata['covered_fraction'] == 1.0
        self.water_level = water_level
        bottom = max(self.height_min, water_level) if water_level is not None else self.height_min
        self.relief = max(0, metadata['height_max'] - bottom)

    def local_relief(self, start, end=None):
        """Surface range in a 5 km radius disk or a 5 km wide flight corridor."""
        import numpy as np

        x, z = start
        u, v = end or start
        radius = 2500 if end else 5000
        step = self.cell_size

        def span(a, b, origin, size):
            return (max(0, math.ceil((min(a, b)-radius-origin)/step)),
                    min(size, math.floor((max(a, b)+radius-origin)/step)+1))

        left, right = span(x, u, self.origin_x, self.image.width)
        top, bottom = span(z, v, self.origin_z, self.image.height)
        if left >= right or top >= bottom:
            return None
        e = self.origin_x + np.arange(left, right)*step - x
        n = self.origin_z + np.arange(top, bottom)[:, None]*step - z
        dx, dz = u-x, v-z
        if dx or dz:
            along = e*dx + n*dz
            mask = (along >= 0) & (along <= dx*dx+dz*dz) & (abs(e*dz-n*dx) <= radius*math.hypot(dx, dz))
        else:
            mask = e*e + n*n <= radius**2
        values = np.asarray(self.image.crop((left, top, right, bottom)))[mask]
        if not self.fully_covered:
            values = values[values != 0]
        if not values.size:
            return None
        low = self.height_min + int(values.min())*self.height_scale
        high = self.height_min + int(values.max())*self.height_scale
        if self.water_level is not None:
            low = max(low, self.water_level)
        return max(0, high-low)

    def surface_at(self, position, bounds):
        (min_x, min_z), (max_x, max_z) = bounds
        u, v = position
        x = min_x + u * (max_x - min_x)
        # Map rows increase southward; the extracted grid's Z increases northward.
        z = max_z - v * (max_z - min_z)
        col = (x - self.origin_x) / self.cell_size
        row = (z - self.origin_z) / self.cell_size
        if not (0 <= col < self.image.width and 0 <= row < self.image.height):
            return None
        # Beyond the last sample but within its final grid cell, use that edge sample.
        col = min(col, self.image.width - 1)
        row = min(row, self.image.height - 1)

        left, top = math.floor(col), math.floor(row)
        right, bottom = min(left + 1, self.image.width - 1), min(top + 1, self.image.height - 1)
        dx, dz = col - left, row - top
        value = 0.0
        for px, x_weight in ((left, 1 - dx), (right, dx)):
            for pz, z_weight in ((top, 1 - dz), (bottom, dz)):
                weight = x_weight * z_weight
                if weight == 0:
                    continue
                sample = self.pixels[px, pz]
                if sample == 0 and not self.fully_covered:
                    return None
                value += sample * weight
        elevation = self.height_min + self.height_scale * value
        return max(elevation, self.water_level) if self.water_level is not None else elevation


@lru_cache(maxsize=2)
def load_grid(level_name):
    try:
        from PIL import Image

        metadata = json.loads((TERRAIN_DIR / f'{level_name}.json').read_text(encoding='utf-8'))
        with Image.open(TERRAIN_DIR / f'{level_name}.png') as image:
            if image.mode != 'I;16' or image.size != (metadata['width'], metadata['height']):
                raise ValueError('16-bit grid dimensions do not match metadata')
            if metadata['cell_size'] <= 0 or metadata['height_max'] < metadata['height_min']:
                raise ValueError('invalid grid scale')
            return TerrainGrid(image.copy(), metadata, LEVELS[level_name].water_level)
    except (ImportError, OSError, ValueError, KeyError, TypeError) as error:
        print(f'无法加载 {level_name} 高程数据，使用备用高度。{error}')
        return None


class TerrainLookup:
    def __init__(self, manual_level=None):
        self.manual_level = manual_level
        self.signature = None
        self.checked_at = -math.inf
        self.level_name = None

    def resolve(self, map_info, bounds, fetch_image, active_level=None):
        if bounds is None:
            self.signature = None
            self.level_name = None
            return None

        if self.manual_level is not None:
            level = LEVELS.get(self.manual_level)
            self.level_name = self.manual_level if level is not None and bounds in level.bounds else None
            return load_grid(self.level_name) if self.level_name is not None else None

        if active_level is not None:
            self.signature = None
            self.level_name = active_level if active_level in LEVELS else None
            return load_grid(self.level_name) if self.level_name is not None else None

        hashes = {digest: name for digest, name in KNOWN_MAP_IMAGES.items()
                  if name in LEVELS and bounds in LEVELS[name].bounds}
        if not hashes:
            self.signature = None
            self.level_name = None
            return None
        signature = (bounds, *(map_info.get(key) for key in ('map_generation', 'grid_size', 'grid_steps', 'grid_zero')))
        now = monotonic()
        if signature != self.signature or now - self.checked_at >= 2:
            image = fetch_image()
            self.level_name = hashes.get(hashlib.sha256(image).hexdigest()) if image else None
            self.signature = signature
            self.checked_at = monotonic()
        return load_grid(self.level_name) if self.level_name is not None else None
