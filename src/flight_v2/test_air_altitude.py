import math
import unittest
from types import SimpleNamespace

import numpy as np

from PIL import Image
from unittest.mock import patch

from .air_record import Chain, runway_peak, runway_data
from taut_planner import taut_profile


class AltitudeTests(unittest.TestCase):
    def test_strip_peak_and_measured_override(self):
        heights=np.full((41,41),10,dtype=np.uint16)
        heights[22,30]=73   # on long edge
        heights[23,30]=99   # 150 m lateral
        heights[20,37]=102  # past runway end
        grid=SimpleNamespace(image=Image.fromarray(heights),origin_x=0,origin_z=0,
                             cell_size=50,fully_covered=True,height_min=0,height_scale=1,water_level=None)
        endpoints=(200,1000,1800,1000)
        self.assertEqual(runway_peak(grid,endpoints[:2],endpoints[2:]),73)
        self.assertIsNone(runway_peak(grid,(0,0),(100,100)))
        with patch('src.flight_v2.air_record.airfield_endpoints',return_value=[(0,*endpoints)]), \
             patch('src.flight_v2.air_record.runways.lookup',side_effect=[None,42.]):
            self.assertEqual(runway_data(None,[],'test',grid)[0]['elevation'],73)
            self.assertEqual(runway_data(None,[],'test',grid)[0]['elevation'],42)

    def test_return_tries_next_field_before_committing(self):
        p=Chain({})
        p.mission={'airfields':[dict(center=(x,0),endpoints=[(x-1600,0),(x+1600,0)],elevation=100)
                                for x in (40000,10000,20000)]}
        p.z=lambda pts: np.where(pts[...,0]<10000,400.,0.)
        p.arc_ok=lambda *args:True
        s=SimpleNamespace(east=0,north=0,yaw=0,height=500,tas=600)
        p.find_f=lambda *args:None if p.idx==2 else (1,)
        self.assertTrue(p.landing(s))
        self.assertEqual([i for i,_ in p.field_attempts],[1,2,0])
        self.assertEqual(p.idx,0)
        p.failed_fields.add(p.idx)
        self.assertFalse(p.landing(s,retry=True))

    def test_pitch_limit_scoped_to_departure(self):
        p=Chain({})
        for stage,cap in [('TO',20),('离场',20),('AB',13),('final',13)]:
            p.stage=stage
            self.assertEqual(p.pitch_ceiling,cap)

    def test_terrain_takeoff(self):
        p = Chain({})
        p.strip = SimpleNamespace(height=1369., heading=0.)
        p.TO = np.array([0., 5000.])
        p.z = lambda pts: np.full(pts.shape[:-1], 1369.)
        p.plan_takeoff()
        self.assertEqual((p.ht, p.to_ias, p.to_gamma), (1569., 400., 0.))
        s = SimpleNamespace(ias=344., height=p.ht)
        self.assertEqual(p.takeoff_vy(s, 4999., 105.), 0.)
        p.z = lambda pts: np.full(pts.shape[:-1], 1530.)
        p.plan_takeoff()
        self.assertEqual((p.ht, p.to_ias, p.to_gamma), (1829., 344., 8.))
        s.height = p.ht
        self.assertAlmostEqual(p.takeoff_vy(s, 5000., 105.), 105*math.tan(math.radians(8)))

    def profile(self, end, step=None, terrain=lambda e, n: np.zeros_like(e)):
        return taut_profile(None, dict(east=0, north=0, altitude=1200, gamma=0),
                            dict(east=10000, north=0, altitude=end), clearance_m=100,
                            sample_terrain=terrain, end_step_m=step)

    def test_first_reachable_step_and_level_exit(self):
        self.assertFalse(self.profile(150)['feasible'])
        pr = self.profile(150, 100)
        self.assertTrue(pr['feasible'])
        h = pr['H'][-1]
        self.assertEqual((h-150) % 100, 0)
        self.assertFalse(self.profile(h-100)['feasible'])
        self.assertAlmostEqual(pr['slope_end_deg'], 0.)
        self.assertGreaterEqual(pr['min_gamma_deg'], -5.00001)
        self.assertEqual(self.profile(1000, 100)['H'][-1], 1000)

    def test_no_solution_for_missing_or_unclimbable_terrain(self):
        for height in (np.inf, 3000.):
            self.assertFalse(self.profile(150, 100, lambda e, n: np.where(e>1000, height, 0))['feasible'])


if __name__ == '__main__':
    unittest.main()
