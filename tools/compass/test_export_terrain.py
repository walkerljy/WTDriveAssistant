import json
import unittest
from pathlib import Path
from tempfile import TemporaryDirectory
from types import SimpleNamespace
from unittest.mock import patch

from PIL import Image

from .export_terrain import export_level, grid_metadata
from .terrain_data import TerrainGrid


class ExportTerrainTests(unittest.TestCase):
    bounds = [[[-100, -100], [100, 100]]]

    def test_local_relief_corridor_disk_and_water(self):
        image = Image.new('I;16', (25, 25), 10)
        image.putpixel((17, 12), 230)  # 2500 m east
        image.putpixel((18, 12), 500)
        image.putpixel((12, 21), 800)  # beyond the end of the segment
        image.putpixel((20, 20), 1300)  # outside the disk, on a diagonal leg
        grid = TerrainGrid(image, dict(origin_x=-6000, origin_z=-6000, cell_size=500,
                                       height_min=0, height_max=65535, covered_fraction=1), 30)
        self.assertEqual(grid.local_relief((0,-4000), (0,4000)), 200)
        self.assertEqual(grid.local_relief((0,0)), 770)
        self.assertEqual(grid.local_relief((4000,4000), (-4000,-4000)), 1270)
        self.assertIsNone(grid.local_relief((20000,20000)))

    @staticmethod
    def write_grid(path, width, height, source):
        Image.new('I;16', (width, height), 10).save(path)
        path.with_suffix('.json').write_text(json.dumps({
            'width': width, 'height': height, 'source': source, 'origin_x': -100, 'origin_z': -100,
            'cell_size': 10, 'height_min': 0, 'height_max': 20, 'covered_fraction': 1.0,
        }), encoding='utf-8')

    def test_successful_but_cropped_landmesh_tries_full_hm2(self):
        with TemporaryDirectory() as tmp:
            destination = Path(tmp)
            grid = destination / 'level.png'
            self.write_grid(grid, 4, 1, 'landmesh')

            def run(command, **kwargs):
                terrain = command[4]
                width, height = (20, 20) if terrain == 'hm2' else (4, 1)
                self.write_grid(Path(command[-1]), width, height, terrain)
                return SimpleNamespace(returncode=0, stderr='')

            with patch('tools.compass.export_terrain.subprocess.run', side_effect=run) as unpack:
                result = export_level('wt-unpack', Path('level.bin'), destination, self.bounds)
                self.assertEqual(unpack.call_count, 2)
                self.assertAlmostEqual(result['attempts'][0]['map_coverage'], .01)
                self.assertEqual(result['map_coverage'], 1.0)
                self.assertEqual(grid_metadata(grid)['source'], 'hm2')

                unpack.reset_mock()
                result = export_level('wt-unpack', Path('level.bin'), destination, self.bounds)
                self.assertEqual(result['status'], 'existing')
                unpack.assert_not_called()

    def test_keeps_wider_existing_grid_when_alternatives_are_worse(self):
        with TemporaryDirectory() as tmp:
            destination = Path(tmp)
            grid = destination / 'level.png'
            self.write_grid(grid, 16, 16, 'existing')

            def run(command, **kwargs):
                if command[4] == 'hm2':
                    return SimpleNamespace(returncode=1, stderr='no HM2')
                self.write_grid(Path(command[-1]), 4, 1, 'landmesh')
                return SimpleNamespace(returncode=0, stderr='')

            with patch('tools.compass.export_terrain.subprocess.run', side_effect=run):
                result = export_level('wt-unpack', Path('level.bin'), destination, self.bounds, force=True)
            self.assertEqual(result['status'], 'existing')
            self.assertAlmostEqual(result['map_coverage'], .64)
            self.assertEqual(result['grid_coverage'], 1)
            self.assertEqual(grid_metadata(grid)['source'], 'existing')

    def test_last_cell_can_be_sampled_without_extending_past_the_grid(self):
        image = Image.new('I;16', (2, 2))
        image.putpixel((1, 1), 65535)
        grid = TerrainGrid(image, {
            'origin_x': 0, 'origin_z': 0, 'cell_size': 10, 'height_min': 0,
            'height_max': 20, 'covered_fraction': 1.0,
        }, water_level=None)
        bounds = ((0, 0), (30, 30))
        self.assertEqual(grid.surface_at((.5, .5), bounds), 20)
        self.assertIsNone(grid.surface_at((.7, .5), bounds))
