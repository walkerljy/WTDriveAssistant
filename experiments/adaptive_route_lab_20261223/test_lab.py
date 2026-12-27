"""Fast unit/integration checks for the adaptive-route lab (no JS subprocess)."""
import math
import sys
import unittest
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))

from lab.dubins import dubins_path
from lab.planner import RoutePlanner, load_scenarios, scenario_config


class LabTests(unittest.TestCase):
    def test_dubins_path_lengths_endpoint_and_curvature(self):
        for target in [(-1200, 2800, 2.2), (3600, -1500, -1.1), (2100, 2500, 1.57)]:
            path = dubins_path((0, 0, 0), target, 1000, step=40)
            x, y, th, s, _ = path.points[-1]
            self.assertLess(math.hypot(x-target[0], y-target[1]), 1e-4)
            self.assertLess(abs(math.remainder(th-target[2], 2*math.pi)), 1e-6)
            self.assertAlmostEqual(s, path.length, places=6)
            # consecutive sample curvature is within 1/R
            for p in path.points:
                self.assertLessEqual(abs(p[4]), 1/1000 + 1e-9)

    def test_all_scenarios_have_feasible_clean_plans(self):
        for sid, sc in load_scenarios().items():
            planner = RoutePlanner(sc, config=scenario_config(sid))
            plan = planner.plan_best(mode='air')
            self.assertEqual(plan['warnings'], [], sid)
            self.assertLessEqual(plan['energy']['prep_speed_kmh'],
                                 planner.cfg.approach_speed_kmh + 40, sid)
            self.assertGreater(plan['path_length_m'], 10000, sid)
            # ground and air start mode are both explicitly represented
            self.assertEqual(plan['mode'], 'air')

    def test_afghan_nearest_target_is_rejected_for_safety(self):
        sc = load_scenarios()['afghan_mountain']
        # Exercise the target-safety policy under the original conservative
        # terrain margins; the new default margins are lower/smoother by user
        # request, so the closest target can legitimately become feasible.
        planner = RoutePlanner(sc, config=scenario_config(
            'afghan_mountain', high_clearance_m=450.0, terrain_window_m=1600.0,
            altitude_smoothing_weight=0.0, valley_routing=False, valley_bombing=False,
            speed_limit_kmh=700.0, bomb_run_distance=5000.0))
        plan = planner.plan_best(mode='air')
        self.assertIn('AFGHAN-T1', [x['name'] for x in plan['target_selection']['rejected']])
        self.assertEqual(plan['target']['name'], 'AFGHAN-T3')
        self.assertEqual(plan['energy_turns'], 0)  # no unsafe orbit near terrain

    def test_seed_changes_route_for_some_scenarios(self):
        sc = load_scenarios()['tunisia_plains']
        a = RoutePlanner(sc, config=scenario_config('tunisia_plains', random_seed=1)).plan(mode='air')
        b = RoutePlanner(sc, config=scenario_config('tunisia_plains', random_seed=2)).plan(mode='air')
        self.assertEqual(a['target']['name'], b['target']['name'])  # target policy stays nearest
        self.assertNotAlmostEqual(a['path_length_m'], b['path_length_m'], places=1)
        # deterministic for the same seed
        c = RoutePlanner(sc, config=scenario_config('tunisia_plains', random_seed=1)).plan(mode='air')
        self.assertAlmostEqual(a['path_length_m'], c['path_length_m'], places=6)
        self.assertEqual(a['attack_heading_deg'], c['attack_heading_deg'])

    def test_replan_from_current_pose_and_target_switch(self):
        sc = load_scenarios()['air_ladoga_plain']
        planner = RoutePlanner(sc, config=scenario_config('air_ladoga_plain'))
        base = planner.plan(mode='air', active_targets=['LADOGA-T2'])
        mid = base['points'][len(base['points']) // 3]
        pose = dict(east=mid['east'], north=mid['north'], altitude=mid['altitude'],
                    heading_deg=mid['bearing_deg'], ias_kmh=mid['speed_kmh'])
        switched = planner.plan(mode='air', active_targets=['LADOGA-T3'], override_start=pose)
        self.assertEqual(switched['target']['name'], 'LADOGA-T3')
        self.assertLess(math.hypot(switched['points'][0]['east']-pose['east'],
                                   switched['points'][0]['north']-pose['north']), 100)
        # removing the active target leaves the planner to pick another alive target
        only = planner.plan(mode='air', active_targets=['LADOGA-T2', 'LADOGA-T4'],
                            removed_targets=['LADOGA-T2'], override_start=pose)
        self.assertIn(only['target']['name'], ['LADOGA-T4'])

    def test_manual_api_clearance_and_target_edit(self):
        sc = load_scenarios()['tunisia_plains']
        planner = RoutePlanner(sc, config=scenario_config('tunisia_plains'))
        p = planner.plan(mode='air')
        q = planner.plan_edit(p, {'clearance_offset_m': 100.0})
        self.assertEqual(q['api_edits'], ['clearance_offset_m'])
        before = next(x['altitude'] for x in p['points'] if x['tag'] == 'enroute')
        after = next(x['altitude'] for x in q['points'] if x['tag'] == 'enroute')
        self.assertAlmostEqual(after - before, 100.0, places=4)
        r = planner.plan_edit(p, {'target': 'TUNISIA-T2'})
        self.assertEqual(r['target']['name'], 'TUNISIA-T2')
        self.assertIn('target', r['api_edits'])


if __name__ == '__main__':
    unittest.main()
