import math
import unittest
from concurrent.futures import Future
from dataclasses import replace
from unittest.mock import Mock, patch

from .dynamic_flight import BombPoint, DynamicPilot
from .modular_flight import ModularPilot, solve_leg
from .test_dynamic import BASE, BOUNDS, FlatGrid, target as map_target


class ModularFlightTests(unittest.TestCase):
    def test_profile_uses_map_grid_and_rejects_no_coverage(self):
        for shift, ground in ((0, 100), (36000, 1900)):
            bounds = ((shift-10000, -10000), (shift+10000, 10000))
            a = dict(east=shift, north=0, altitude=ground+160, gamma=0)
            b = dict(east=shift+6000, north=0, altitude=ground+240)
            plan = solve_leg(FlatGrid(ground), bounds, a, b)
            self.assertTrue(plan['feasible'])
            self.assertAlmostEqual(plan['H'][0], a['altitude'])
            self.assertAlmostEqual(plan['H'][-1], b['altitude'])
            self.assertGreaterEqual(min(plan['H']), ground+150)
            self.assertFalse(solve_leg(FlatGrid(None), bounds, a, b)['feasible'])

    def test_stale_profile_is_ignored_after_new_sortie(self):
        p = ModularPilot({})
        p.engaged = True
        p.phase = '前往目标'
        p.grid, p.bounds = FlatGrid(), BOUNDS
        p.solver = Mock()
        future = Future()
        p.solver.submit.return_value = future
        s = replace(BASE, yaw=math.pi/2, height=500, tas=360)
        dest = (6000, 0)
        self.assertEqual(p._planned_height(s, dest, 800, 700), 800)
        future.set_result(dict(feasible=True))
        p._reset_dynamic()
        p.solver = None
        self.assertEqual(p._planned_height(s, dest, 800, 700), 800)
        self.assertIsNone(p._profile)

    def test_eligible_profile_is_tracked_and_terrain_floor_wins(self):
        p = ModularPilot({})
        p.engaged = True
        p.phase = '前往目标'
        p.grid, p.bounds = FlatGrid(), BOUNDS
        p.solver = Mock()
        future = Future()
        p.solver.submit.return_value = future
        s = replace(BASE, height=500, tas=360, agl=400)
        dest = (6000, 0)
        p.bomb_entry, p.bomb_level_altitude = dest, 480
        self.assertEqual(p._planned_height(s, dest, 1600, 700), 1600)
        _, _, _, a, b = p.solver.submit.call_args.args
        future.set_result(solve_leg(p.grid, p.bounds, a, b))
        self.assertEqual(p._planned_height(s, dest, 1600, 710), 710)
        self.assertEqual(p.profile_status, '绷紧绳')

    def test_drop_switch_and_missing_grid(self):
        p = ModularPilot({})
        with patch.object(DynamicPilot, '_attempt_bomb', return_value=True) as drop, \
                patch.object(DynamicPilot, '_open_bay') as bay:
            self.assertFalse(p._attempt_bomb(BASE, object()))
            p.grid, p.bounds = FlatGrid(), BOUNDS
            p._target_visible = True
            self.assertTrue(p._attempt_bomb(BASE, object()))
            p.auto_drop = False
            p._open_bay(BASE)
            self.assertFalse(p._attempt_bomb(BASE, object()))
            drop.assert_called_once()
            bay.assert_not_called()

    def test_live_drop_path_reports_gaming_input_not_hit(self):
        p = ModularPilot({})
        p.grid, p.bounds = FlatGrid(), BOUNDS
        p._target_visible = True
        p.jet = False
        p.joy = Mock()
        p.joy.drop_bomb_series.return_value = True
        s = replace(BASE, tas=360, height=600)
        target = BombPoint(.55, .5, 1000, 0, 1000)
        with patch('src.flight_v2.dynamic_flight.predict_impact', return_value=(1000, 0)):
            self.assertTrue(p._attempt_bomb(s, target))
        p.joy.drop_bomb_series.assert_called_once()
        self.assertEqual(p.drops, 1)
        self.assertEqual(p.pending_drops, p.options.drop_count - 1)
        self.assertIn('结果未知', p.note)

    def test_retarget_requires_both_distance_thresholds_and_enroute_phase(self):
        bounds = ((0, 0), (50000, 50000))
        s = replace(BASE, map_key=bounds)
        for gain, b_distance, bomb_run, passed_b, expected in (
                (4999, 10001, False, False, False), (5000, 10000, False, False, False),
                (5000, 10001, True, False, False), (5000, 10001, False, True, False),
                (5000, 10001, False, False, True)):
            with self.subTest(gain=gain, b_distance=b_distance, bomb_run=bomb_run, passed_b=passed_b):
                p = ModularPilot({})
                p.jet = False
                p.phase = '前往目标'
                old = BombPoint(.6, 1, 30000, 0, 1)  # Deliberately stale range.
                p._set_bomb_target(s, old)
                p.bomb_run = bomb_run
                p._retarget_gate = (b_distance, 0)
                p.bomb_gate = None if passed_b else p._retarget_gate
                p._objects = Mock(return_value=[dict(type='bombing_point', x=x, y=1)
                                                for x in (.6, (30000-gain)/50000)])
                self.assertTrue(p._refresh_target(s))
                self.assertEqual(p.bomb_target.key != old.key, expected)

    def test_missing_locked_target_does_not_switch_or_drop(self):
        p = ModularPilot({})
        p.jet = False
        p.phase = '前往目标'
        old = BombPoint(.95, .5, 9000, 0, 9000)
        p._set_bomb_target(BASE, old)
        p.bomb_run = True
        p._objects = Mock(return_value=[map_target(2000, 0)])
        self.assertTrue(p._refresh_target(BASE))
        self.assertIs(p.bomb_target, old)
        self.assertFalse(p._target_visible)
        p.grid, p.bounds = FlatGrid(), BOUNDS
        self.assertFalse(p._attempt_bomb(BASE, old))
