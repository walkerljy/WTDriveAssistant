"""Fast checks for the isolated departure-search prototype."""
import math
import sys
import unittest
from pathlib import Path
from types import SimpleNamespace

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
from lab.departure_search import E, H, N, RAD, V, YAW, SearchConfig, forces, propagate, search, terrain_at


def fixture(fill=0):
    return SimpleNamespace(img=np.full((256, 256), fill), cell=100.0,
                           meta={'origin_x': -12800, 'origin_z': -12800},
                           height_min=0, height_range=4000,
                           water_level=None, fully_covered=True)


class DepartureSearchTests(unittest.TestCase):
    def test_lift_reserve_and_turn_penalty(self):
        straight = np.array([0, 0, 2000, 80, 0, 0, 4*RAD])
        turn = straight.copy()
        turn[5] = 25*RAD
        high = straight.copy()
        high[H] = 4000
        # Compare at the same IAS rather than at the same TAS.
        high[V] *= math.exp(2000/18000)
        a, alpha = forces(straight, .95)
        b, beta = forces(turn, .95)
        c, _ = forces(high, .95)
        self.assertGreater(alpha, 0)
        self.assertGreater(beta, alpha)
        self.assertGreater(a, b)
        self.assertGreater(a, c)

    def test_left_turn_and_terrain_rejection(self):
        terrain = fixture()
        initial = np.array([[0, 0, 2000, 80, 0, 0, 4*RAD]])
        control = np.array([[-15, 4]]) * RAD
        state, _, valid, _ = propagate(terrain, initial, control, 0, SearchConfig())
        self.assertTrue(valid[0])
        self.assertLess(state[0, E], 0)
        self.assertGreater(state[0, N], 0)
        self.assertLess(state[0, YAW], 0)
        self.assertGreater(state[0, H], initial[0, H])
        terrain.img[128:, :] = 65535
        self.assertFalse(propagate(terrain, initial, control, 0, SearchConfig())[2][0])

    def test_surface_and_missing_data(self):
        terrain = fixture()
        terrain.water_level = 125
        samples = terrain_at(terrain, np.array([0, -12800.01]), np.zeros(2))
        self.assertEqual(samples[0], 125)
        self.assertTrue(math.isinf(samples[1]))
        terrain.fully_covered = False
        self.assertTrue(math.isinf(terrain_at(terrain, np.array([0]), np.array([0]))[0]))

    def test_gate_and_replay_of_commands(self):
        initial = [0, 0, 2000, 80, 0, 0, 4*RAD]
        cfg = SearchConfig(horizon_seconds=35, width=16)
        terrain = fixture()
        a = search(terrain, initial, (0, 1650, 2030), cfg, 'straight')
        self.assertTrue(a['reached'])
        b = search(terrain, initial, (0, 2600, 2050), cfg, prefix=a['commands'])
        self.assertTrue(b['reached'])
        self.assertEqual(b['commands'][:len(a['commands'])], a['commands'])


if __name__ == '__main__':
    unittest.main()
