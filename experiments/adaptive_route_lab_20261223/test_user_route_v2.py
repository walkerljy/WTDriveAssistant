"""Invariant tests for the user-requested recursive route prototype."""
import math
import sys
import unittest
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parent))
from lab.user_route_v2 import UserRoutePlannerV2,UserPlanConfig,dist
from lab.planner import load_scenarios


class RouteGeometryTests(unittest.TestCase):
    def test_airborne_start_preserves_altitude_and_monotonic_geometry(self):
        sc=load_scenarios()['tunisia_plains'];pose=dict(sc['air_start'])
        p=UserRoutePlannerV2(sc,UserPlanConfig()).plan(mode='air',override_start=pose)
        points=p['points'];self.assertEqual(points[0]['altitude'],pose['altitude'])
        self.assertEqual(points[0]['s'],0)
        for a,b in zip(points,points[1:]):
            ds=dist((a['east'],a['north']),(b['east'],b['north']))
            self.assertGreaterEqual(b['s'],a['s'])
            if ds>1:
                slope=math.degrees(math.atan2(b['altitude']-a['altitude'],ds))
                self.assertGreaterEqual(slope,-10.1)
                self.assertLessEqual(slope,8.1)
        for point in points:
            self.assertGreaterEqual(point['clearance'],-1e-5)

    def test_ground_start_has_runway_end_gate_and_does_not_jump(self):
        sc=load_scenarios()['tunisia_plains'];p=UserRoutePlannerV2(sc,UserPlanConfig()).plan(mode='ground')
        self.assertEqual(p['takeoff_waypoint']['name'],'RWY-END+200m')
        self.assertAlmostEqual(p['takeoff_waypoint']['altitude'],sc['ground_start']['altitude']+200)
        points=p['points'];self.assertEqual(points[0]['tag'],'takeoff')
        self.assertEqual(points[0]['s'],0)
        for a,b in zip(points,points[1:]):
            self.assertGreaterEqual(b['s'],a['s'])


if __name__=='__main__':unittest.main()
