"""Offline tests for the dynamic planner/controller. No game or vJoy is used."""
import math
import unittest
from dataclasses import replace
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock, patch

from .autopilot import Runway
from .control import load_profiles
from . import dynamic_flight
from .dynamic_flight import DynamicApp, DynamicOptions, DynamicPilot
from .dynamic_flight import (
    BombPoint, bomb_targets, build_approach, choose_landing, engagement_kind, ground_start_runway,
    landing_aim_point, nearest_target, planned_route_nodes, runway_at_start, terrain_course,
)
from .quick_turn import AIRCRAFT
from .telemetry import Sample


BOUNDS = ((-10000.0, -10000.0), (10000.0, 10000.0))


def norm(east, north):
    return (east + 10000.0) / 20000.0, (10000.0 - north) / 20000.0


def airfield(a, b):
    sx, sy = norm(*a)
    ex, ey = norm(*b)
    return dict(type='airfield', color='#174DFF', sx=sx, sy=sy, ex=ex, ey=ey)


def target(east, north):
    x, y = norm(east, north)
    return dict(type='bombing_point', x=x, y=y)


class FlatGrid:
    cell_size = 100.0

    def __init__(self, height=100.0):
        self.height = height

    def local_relief(self, start, end=None):
        return None

    def surface_at(self, position, bounds):
        return self.height


class FakeCanvas:
    def __init__(self):
        self.calls = []

    def create_rectangle(self, *args, **kwargs):
        self.calls.append(('rectangle', args, kwargs))

    def create_line(self, *args, **kwargs):
        self.calls.append(('line', args, kwargs))

    def create_oval(self, *args, **kwargs):
        self.calls.append(('oval', args, kwargs))

    def create_polygon(self, *args, **kwargs):
        self.calls.append(('polygon', args, kwargs))

    def create_text(self, *args, **kwargs):
        self.calls.append(('text', args, kwargs))


BASE = Sample(0, 'il_28_china', math.pi / 2, 0, 0, 1, 1, 100, 0, 0, BOUNDS,
              agl=1, gear=100, flaps=0, aoa=0, aos=0, vy=0, surfaces=(0, 0, 0),
              map_dx=0, map_dy=-1, ny_g=1)


class DynamicHelperTests(unittest.TestCase):
    def test_measured_runway_height_persists_for_both_directions_only(self):
        from tempfile import TemporaryDirectory
        from tools.compass.runway_heights import RunwayHeights
        from tools.compass import compass
        with TemporaryDirectory() as directory:
            path = Path(directory)/'calibration.json'
            store = RunwayHeights(path)
            field = airfield((-4000, 0), (0, 0))
            info = dict(map_min=BOUNDS[0], map_max=BOUNDS[1])
            state = {'valid': True, 'IAS, km/h': 7, 'gear, %': 100, 'H, m': 467}
            player = dict(type='aircraft', icon='Player', x=.31, y=.5)
            with patch.object(compass, 'runway_heights', store):
                def frame(at):
                    return compass.parse_telemetry([field, player], info, state, {'radio_altitude': 2},
                                                   FlatGrid(375), level='test', objects_at=at, calibrate=True)
                frame(0)
                player['x'] += .001
                self.assertEqual(frame(1).airfields[0].center.elevation, 375)
                self.assertFalse(path.exists())
                self.assertEqual(frame(2).airfields[0].center.elevation, 465)
            saved = RunwayHeights(path)
            self.assertIsNone(saved.lookup('other', (-2000, 0)))
            self.assertIsNone(saved.lookup('test', (-2000, 1000)))
            with patch.object(dynamic_flight, 'runways', saved):
                for east in (-5000, 1000):
                    option = choose_landing(replace(BASE, east=east), [field], FlatGrid(375), 'test')
                    self.assertEqual(option.runway.height, 465)

    def test_quadratic_midpoint_threshold_tangent_and_disk(self):
        mid = dynamic_flight.cruise_midpoint
        self.assertIsNone(mid(BASE, (0, 9999), 0, (0, 0)))
        self.assertEqual(mid(BASE, (0, 30000), 0, (0, 0)), (0, 15000))
        centre = mid(BASE, (0, 50000), math.pi/2, (0, 0))
        self.assertEqual(centre, (-12500, 37500))
        edge = mid(BASE, (0, 50000), math.pi/2, (.6, .8))
        self.assertEqual(math.dist(centre, edge), 5000)
        self.assertLess(mid(BASE, (0, 50000), math.pi, (0, 1))[1], 50000)

    def test_terrain_course_flat_and_missing(self):
        s = replace(BASE, yaw=0, tas=360, height=600, agl=500)
        for grid, floor in ((FlatGrid(), 400), (None, -math.inf)):
            self.assertEqual(terrain_course(s, grid, BOUNDS, (0, 9000), 1500),
                             (0, floor, None))

    def test_terrain_course_avoids_ridge_then_resumes_direct(self):
        class Ridge:
            def surface_at(self, position, bounds):
                u, v = position
                return 1100 if u < .56 and .25 < v < .3 else 100

        s = replace(BASE, yaw=0, tas=360, height=600, agl=500)
        heading, floor, via = terrain_course(s, Ridge(), BOUNDS, (0, 9000), 1500)
        self.assertGreater(heading, 0)
        self.assertGreater(via[0], 1200)
        self.assertLessEqual(floor, s.height)
        high = replace(s, height=1600, agl=1500)
        heading, floor, via = terrain_course(high, Ridge(), BOUNDS, (0, 9000), 1500, heading)
        self.assertEqual(heading, 0)
        self.assertIsNone(via)
        self.assertGreater(floor, 1000)

    def setUp(self):
        self.objects = [airfield((-4000, 0), (0, 0)), target(3000, 5000), target(-6000, 3000)]

    def test_live_targets_and_nearest(self):
        objects = self.objects + [
            {'type': 'bombing_target', 'x': 0.2, 'y': 0.35},
            {'type': 'aircraft', 'icon': 'Player', 'x': 0.5, 'y': 0.5},
            {'type': 'bombing_point', 'x': 2, 'y': 0.5},
        ]
        found = bomb_targets(BASE, objects)
        self.assertEqual(len(found), 2)
        self.assertAlmostEqual(found[0].east, 3000)
        self.assertAlmostEqual(found[0].north, 5000)
        self.assertAlmostEqual(found[0].distance, math.hypot(3000, 5000))
        self.assertIs(nearest_target(found), found[0])
        self.assertIsNone(nearest_target([]))

    def test_short_deck_is_not_a_runway(self):
        deck = airfield((0, 0), (280, 0))
        self.assertIsNone(ground_start_runway(BASE, [deck]))
        airborne = replace(BASE, height=500, agl=400, ias=300)
        self.assertIsNone(engagement_kind(airborne, [deck]))
        choice = choose_landing(airborne, [deck, airfield((3000, 0), (6000, 0))])
        self.assertAlmostEqual(choice.runway.length, 3000)

    def test_nearest_airfield_and_near_side_direction(self):
        objects = self.objects + [airfield((0, 6000), (3000, 6000))]
        option = choose_landing(replace(BASE, east=-5000, north=100, yaw=0), objects, FlatGrid(250))
        self.assertEqual(option.strip_index, 0)
        self.assertFalse(option.reverse)
        self.assertAlmostEqual(option.runway.heading, math.pi / 2)
        self.assertAlmostEqual(option.runway.east, -4000)
        self.assertAlmostEqual(option.runway.north, 0)
        self.assertAlmostEqual(option.runway.height, 250)

        option = choose_landing(replace(BASE, east=1000, north=100, yaw=0), objects, FlatGrid(250))
        self.assertEqual(option.strip_index, 0)
        self.assertTrue(option.reverse)
        self.assertAlmostEqual(option.runway.heading, -math.pi / 2)
        self.assertAlmostEqual(option.runway.east, 0)
        self.assertAlmostEqual(option.threshold_distance, math.hypot(1000, 100))

        option = choose_landing(replace(BASE, east=2800, north=6100, yaw=math.pi), objects, FlatGrid(250))
        self.assertEqual(option.strip_index, 1)
        self.assertTrue(option.reverse)
        self.assertAlmostEqual(option.runway.east, 3000)
        self.assertAlmostEqual(option.runway.north, 6000)

    def test_approach_join_distance_is_fixed_and_uses_glide_touchdown(self):
        option = choose_landing(replace(BASE, east=-5000, north=100, yaw=0), self.objects, FlatGrid(250))
        plan = build_approach(option, 5000, 5, 310)
        self.assertEqual(plan.join_distance, 5000)
        self.assertAlmostEqual(plan.join_altitude, 250 + (5000 + 310) * math.tan(math.radians(5)))
        self.assertAlmostEqual(plan.join_east, -4000 - 5000)
        self.assertAlmostEqual(plan.join_north, 0)
        other = build_approach(option, 7500, 3.15)
        self.assertEqual(other.join_distance, 7500)
        self.assertAlmostEqual(other.join_altitude, 250 + (7500 + 480) * math.tan(math.radians(3.15)))

    def test_engagement_classification_and_start_zone(self):
        spawn = replace(BASE, east=-3900, north=0, ias=1, height=101)
        self.assertEqual(engagement_kind(spawn, self.objects), 'ground')
        self.assertEqual(ground_start_runway(spawn, self.objects).east, -4000)
        airborne = replace(BASE, east=3000, north=4000, height=800, agl=700, ias=300, tas=300,
                           gear=0, flaps=0, yaw=0)
        self.assertEqual(engagement_kind(airborne, self.objects), 'air')
        self.assertIsNone(engagement_kind(replace(spawn, east=3000, north=4000), self.objects))
        self.assertIsNone(engagement_kind(airborne, []))

        self.assertIsNotNone(runway_at_start(spawn, self.objects))
        self.assertIsNone(runway_at_start(replace(spawn, east=-2000), self.objects))
        self.assertIsNone(runway_at_start(replace(spawn, ias=20), self.objects))
        self.assertIsNone(runway_at_start(replace(spawn, yaw=0), self.objects))

    def test_ground_residual_idle_ias_can_become_ready_and_engage(self):
        objects = self.objects
        # Live 8111 example: parked on runway, engine off, IAS fluctuating 7-8 km/h,
        # position/attitude frames identical. This used to be reported as "paused".
        parked = replace(BASE, at=100, east=-3900, north=0, yaw=math.pi / 2, ias=7.5, tas=7.5,
                         height=101, agl=1.96, gear=100, flaps=0, aoa=0, vy=0,
                         surfaces=(0, 0, 0), map_dx=0, map_dy=-1)
        self.assertEqual(engagement_kind(parked, objects), 'ground')
        self.assertIsNotNone(ground_start_runway(parked, objects))
        self.assertIsNotNone(runway_at_start(parked, objects))
        p = DynamicPilot(load_profiles(Path(__file__).with_name('profiles.json')), unrestricted=True)
        for i in range(6):
            sample = replace(parked, at=100 + i * .05)
            p.ingest(sample, sample.at)
        self.assertEqual(p.ready, 4)
        self.assertEqual(p.reason, '就绪')
        self.assertTrue(p.engage(100.25))

    def test_option_validation(self):
        defaults = DynamicOptions()
        self.assertEqual(defaults.altitude_mode, 'agl')
        self.assertIsNone(defaults.cruise_altitude)
        self.assertEqual(AIRCRAFT['il_28_china'].rotation.startKmh, 250)
        self.assertEqual(defaults.cruise_throttle, 96)
        self.assertEqual(defaults.glide_angle, 5)
        self.assertEqual(defaults.approach_distance, 5000)
        self.assertEqual(defaults.bomb_run_distance, 5000)
        self.assertEqual(defaults.drop_count, 2)
        with self.assertRaises(ValueError):
            DynamicOptions(drop_count=0)
        self.assertEqual(defaults.touchdown_longitudinal_scatter, 30)
        self.assertEqual(defaults.touchdown_lateral_scatter, 10)
        self.assertEqual(defaults.runway_end_margin, 150)
        self.assertEqual(defaults.target_check_interval, 1)
        self.assertEqual(defaults.respawn_check_interval, 10)
        self.assertEqual(DynamicOptions(cruise_altitude=3000, altitude_mode='msl').cruise_altitude, 3000)
        self.assertEqual(DynamicOptions(speed_limit=0).speed_limit, 0)
        for kwargs in ({'altitude_mode': 'radar'}, {'altitude_mode': 'agl', 'cruise_altitude': 10},
                       {'speed_limit': 100}, {'bay_button': 10}, {'bay_button': 1},
                       {'approach_distance': 500}, {'glide_angle': 20}):
            with self.assertRaises(ValueError):
                DynamicOptions(**kwargs)


class DynamicPilotTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.profiles = load_profiles(Path(__file__).with_name('profiles.json'))

    def objects(self):
        return [airfield((-4000, 0), (0, 0)), target(3000, 5000), target(-6000, 3000)]

    def pilot(self, objects=None, **options):
        p = DynamicPilot(self.profiles, unrestricted=True)
        settings = dict(cruise_altitude=500, altitude_mode='msl', speed_limit=600, cruise_throttle=96)
        settings.update(options)
        p.options = DynamicOptions(**settings)
        p.grid = FlatGrid()
        p.bounds = BOUNDS
        p.map_level = 'test'
        p.raw = SimpleNamespace(objects=list(objects if objects is not None else self.objects()))
        p.previous = BASE
        p.joy = Mock()
        p.attitude = Mock(return_value='command')
        p.power = Mock()
        p.configure = Mock()
        p.jet = False
        p.model = AIRCRAFT[BASE.model]
        p.final = 225
        p.accel = 0.0
        return p

    def test_fixed_throttle_and_speed_limit(self):
        p = self.pilot()
        p._fixed_power(replace(BASE, ias=400))
        self.assertEqual(p.power.call_args.args[0], 96)
        p.power.reset_mock()
        p._fixed_power(replace(BASE, ias=580))
        target_low = p.power.call_args.args[0]
        self.assertLess(target_low, 96)
        self.assertGreater(target_low, 0)
        p.power.reset_mock()
        p._fixed_power(replace(BASE, ias=620))
        self.assertEqual(p.power.call_args.args[0], 0)
        p.options = DynamicOptions(speed_limit=0)
        p.power.reset_mock()
        p._fixed_power(replace(BASE, ias=900))
        self.assertEqual(p.power.call_args.args[0], 96)

    def test_return_brakes_before_join_even_without_cruise_limit(self):
        p = self.pilot(speed_limit=0, energy_circle_enabled=False)
        p._start_rtb(BASE)
        a = p.arrival
        s = replace(BASE, height=a.join_altitude, agl=a.join_altitude-a.runway.height,
                    yaw=a.runway.heading, ias=591, tas=625)
        for distance, expected in [(35000, 96), (10000, 0)]:
            p._return_guide(replace(s, east=a.join_east-distance*math.sin(s.yaw),
                                    north=a.join_north-distance*math.cos(s.yaw)))
            self.assertEqual(p.power.call_args.args[0], expected)
        p._return_guide(replace(s, east=a.join_east, north=a.join_north))
        self.assertEqual(p.phase, '程序转弯')

    def test_energy_circle_dispatches_guidance_on_following_frame(self):
        p = self.pilot()
        s = replace(BASE, height=1200, agl=1100, tas=400, ias=370)
        self.assertTrue(p._start_energy_circle(s))
        self.assertEqual(p.phase, '减速圈')
        self.assertEqual(p.energy_circle['target_speed'], p.options.energy_circle_speed_kmh)
        with patch.object(p, '_energy_circle_guide', return_value=(1, 2, 3)) as guide:
            self.assertEqual(p.guide(s, 0, 0, s.height), (1, 2, 3))
            guide.assert_called_once_with(s)

    def test_ridge_overrides_idle_and_braking_turn(self):
        p = self.pilot()
        p._start_rtb(BASE)
        p.jet = True
        p.brake_side = 1
        s = replace(BASE, height=1200, agl=900, ias=520, tas=560, east=9000, gear=0)
        p._terrain_leg = Mock(return_value=(s.yaw, 1300))
        p._return_guide(s)
        self.assertEqual(p.brake_side, 0)
        p.power.assert_called_with(96)
        self.assertGreater(p.attitude.call_args.args[2], 0)

    def test_high_airfield_braking_turns_reverse_and_yield_to_terrain(self):
        p = self.pilot()
        p.jet = True
        p.grid = FlatGrid(2321)
        p._start_rtb(BASE)
        a = p.arrival
        s = replace(BASE, at=1, height=4282, agl=2205, ias=661, tas=824,
                    east=a.join_east-27410, north=a.join_north, gear=0)
        p._return_guide(s)
        self.assertEqual(p.brake_side, 1)
        p.power.assert_called_with(0)
        p.configure.assert_called_with(False, 0)
        turned = replace(s, at=25, yaw=s.yaw+math.radians(50))
        self.assertLess(p._brake_course(turned, s.yaw, 23000), s.yaw)
        self.assertEqual(p.brake_side, -1)
        p.grid = FlatGrid(3900)
        self.assertEqual(p._brake_course(replace(s, at=27), s.yaw, 22000), s.yaw)
        self.assertEqual(p.brake_side, 0)
        self.assertEqual(p._brake_course(replace(s, at=30, ias=310), s.yaw, 8000), s.yaw)

    def test_fast_high_return_rejects_high_final_even_after_slowing(self):
        p = self.pilot(energy_circle_enabled=False)
        p.grid = FlatGrid(2321)
        p._start_rtb(BASE)
        a = p.arrival
        s = replace(BASE, east=a.join_east-217, north=a.join_north+179,
                    yaw=a.runway.heading-math.radians(33), height=3341,
                    agl=883, ias=288, tas=341)
        p._return_guide(s)
        self.assertEqual(p.phase, '程序转弯')
        p.phase = '五边'
        p._final_guide(replace(s, height=3101, ias=250), -2914, -23, 780)
        self.assertEqual(p.phase, '复飞')

    def test_corridor_tiers_are_cached_and_advance_with_waypoints(self):
        p = self.pilot()
        p.options = DynamicOptions()
        p.grid.local_relief = Mock(side_effect=[200, 501])
        p.legs = dynamic_flight.cruise_legs(p, BASE, (0, 10000), 0, 42)
        self.assertEqual(len(p.legs), 2)
        self.assertEqual(p.cruise_height, 200)
        x, y = p.midpoint
        p._cruise_leg(replace(BASE, east=x, north=y), (0, 10000))
        self.assertEqual(p.cruise_height, 1000)
        self.assertEqual(p.grid.local_relief.call_count, 2)
        p.grid.local_relief.assert_called_with((x,y), (0,10000))

    def test_map_relief_drives_cruise_and_target_clearance(self):
        p = self.pilot()
        p.options = DynamicOptions()
        self.assertEqual(p.cruise_height, 1500)
        for relief, height in [(0,200), (200,200), (200.1,500), (500,500),
                               (500.1,1000), (1000,1000), (1000.1,1500)]:
            p.grid.local_relief = lambda start, end: relief if end else relief/2
            p._set_bomb_target(BASE, nearest_target(bomb_targets(BASE, p.raw.objects)))
            self.assertEqual(p.cruise_height, height)
            self.assertEqual(p.bomb_level_altitude, 100 + height)
        p.options = DynamicOptions(cruise_altitude=750)
        self.assertEqual(p.cruise_height, 750)

    def test_low_map_return_can_reduce_throttle_at_cruise_height(self):
        p = self.pilot()
        p.options = DynamicOptions()
        p.grid.local_relief = lambda start, end: 100
        p._start_rtb(BASE)
        p._return_guide(replace(BASE, height=300, agl=200, ias=600, tas=610, east=-15000))
        self.assertLess(p.power.call_args.args[0], p.options.cruise_throttle)

    def test_return_descends_toward_join(self):
        p = self.pilot(cruise_altitude=1400)
        heights = [p._return_target_alt(BASE, d, 600) for d in (40000, 5000, 500)]
        self.assertEqual(heights[0], 1400)
        self.assertTrue(1400 > heights[1] > 600)
        self.assertEqual(heights[2], 600)

    def test_agl_filters_small_features_but_preserves_clearance(self):
        p = self.pilot(altitude_mode='agl', cruise_altitude=120)
        p.grid.surface_at = lambda xy, bounds: 160 if abs(xy[1]-.5)<.001 else 100
        s = replace(BASE, north=0, yaw=0, tas=360, height=220, agl=60, at=1)
        self.assertLess(abs(p._cruise_vy(s)), 1)
        self.assertGreaterEqual(p._desired_msl(replace(s, agl=10)), 240)
        p.grid = None
        p._reset_dynamic()
        p._cruise_vy(replace(s, agl=120))
        self.assertLess(p._cruise_vy(replace(s, at=1.1, agl=80)), 1)

    def test_target_survives_checks_switches_when_missing_and_returns_when_empty(self):
        p = self.pilot()
        s0 = replace(BASE, east=0, north=0, ias=260, tas=260, height=600, agl=500, gear=0, flaps=0, at=100)
        self.assertTrue(p._start_outbound(s0))
        self.assertEqual(p.phase, '前往目标')
        self.assertAlmostEqual(p.bomb_target.east, 3000)
        self.assertEqual(p.next_target_check, 101)

        self.assertTrue(p._refresh_target(replace(s0, at=110)))
        self.assertAlmostEqual(p.bomb_target.east, 3000)
        self.assertEqual(p.next_target_check, 111)

        p.raw.objects = [self.objects()[0], target(-6000, 3000)]
        self.assertTrue(p._refresh_target(replace(s0, at=120, east=1000)))
        self.assertAlmostEqual(p.bomb_target.east, -6000)
        self.assertEqual(p.next_target_check, 121)
        self.assertIn('目标消失', p.note)

        p.raw.objects = [self.objects()[0]]
        self.assertFalse(p._refresh_target(replace(s0, at=130)))
        self.assertIsNone(p.bomb_target)
        self.assertEqual(p.phase, '返航')
        self.assertIsNotNone(p.arrival)

    def test_nearer_live_target_replans_using_current_position(self):
        p = self.pilot([self.objects()[0], target(8000, 0)])
        s = replace(BASE, at=100, ias=450, tas=500, height=1600, agl=1500)
        p._start_outbound(s)
        entry = p.bomb_entry
        p.raw.objects.append(target(1000, 7500))
        p._outbound(replace(s, at=101, east=1000))
        self.assertEqual(p.bomb_entry, entry)
        p._outbound(replace(s, at=102, east=1000, north=1500))
        self.assertAlmostEqual(p.bomb_target.north, 7500)
        self.assertAlmostEqual(p.bomb_entry[1], 2500)
        self.assertIn('更近', p.note)

    def test_no_target_on_takeoff_returns_to_base(self):
        p = self.pilot([self.objects()[0]])
        s0 = replace(BASE, ias=260, tas=260, height=600, agl=500, gear=0, flaps=0, at=100)
        self.assertFalse(p._start_outbound(s0))
        self.assertEqual(p.phase, '返航')

    def test_long_leg_preview_tracks_recursive_midpoints_and_skips_it_after_detour(self):
        from .dynamic_preview import full_plan, snapshot
        p = self.pilot()
        p.previous = s = replace(BASE, east=-55000, height=1800, agl=1700, tas=600)
        p.begin_ground(p.joy)
        p.raw.state = {}
        p.out_seed = 42
        p._start_outbound(s)
        point = p.midpoint
        self.assertIsNotNone(point)
        preview, _ = snapshot(p)
        self.assertEqual(full_plan(preview)[1][2:], point)
        self.assertEqual(p._cruise_leg(s, p.bomb_entry)[0], point)
        self.assertTrue(all(math.dist(a,b) < 10000 for a,b,_ in p.legs))
        passed = replace(s, east=point[0], north=point[1])
        self.assertEqual(p._cruise_leg(passed, p.bomb_entry)[0], preview.legs[1][1])
        self.assertEqual(preview.midpoint, point)
        p._start_rtb(s)
        self.assertIsNotNone(p.midpoint)
        self.assertEqual(full_plan(p)[1][2:], p.midpoint)

    def test_mountain_corridor_routes_around_last_ridge_and_keeps_entry_straight(self):
        p = self.pilot()
        p.bounds = ((-40000, -40000), (40000, 40000))
        s = replace(BASE, map_key=p.bounds, north=-30000, yaw=0)
        point = BombPoint(.5, .5, 0, 0, 30000)
        p._set_bomb_target(s, point)
        self.assertIsNone(p.bomb_gate)
        def elevation(pos, bounds):
            x, y = (pos[0]-.5)*80000, (.5-pos[1])*80000
            return 1500 if -11000 < y < -8000 and x > -4000 else 100
        p.grid.surface_at = elevation
        p._set_bomb_target(s, point)
        self.assertLess(p.bomb_gate[0], -4000)
        self.assertAlmostEqual(math.hypot(*p.bomb_entry), 5000)
        self.assertAlmostEqual(p.bomb_entry[0]*p.bomb_gate[1], p.bomb_entry[1]*p.bomb_gate[0])
        p.phase = '前往目标'
        self.assertIn('山谷入口', [node[0] for node in planned_route_nodes(p, s, [])])

    def test_aligns_before_bomb_entry_without_heading_step(self):
        p = self.pilot([target(0, 8000)])
        s = replace(BASE, yaw=0, tas=714, height=3648)
        p._start_outbound(s)
        offset = replace(s, east=-400, north=2400)
        course = p._run_course(offset, math.atan2(400, 600))
        self.assertGreater(course, 0)
        self.assertLess(course, math.radians(15))
        p.bomb_run = True
        self.assertAlmostEqual(p._run_course(offset, math.atan2(400, 5600)), course)

    def test_five_km_bomb_run_waits_for_entry_then_allows_release_checks(self):
        objects = [airfield((-4000, 0), (0, 0)), target(0, 8000)]
        p = self.pilot(objects)
        p.grid.surface_at = lambda xy, bounds: 430 if xy[1] < .15 else 100
        s0 = replace(BASE, east=0, north=0, yaw=0, ias=300, tas=300, height=600, agl=500,
                     gear=0, flaps=0, at=100, map_dx=0, map_dy=-1)
        p.previous = s0
        p._attempt_bomb = Mock(return_value=False)
        self.assertTrue(p._start_outbound(s0))
        self.assertFalse(p.bomb_run)
        self.assertAlmostEqual(p.bomb_entry[0], 0)
        self.assertAlmostEqual(p.bomb_entry[1], 3000)
        self.assertEqual(p._outbound(s0), 'command')
        self.assertFalse(p.bomb_run)
        p._attempt_bomb.assert_not_called()

        at_entry = replace(s0, at=110, north=3000)
        self.assertEqual(p._outbound(at_entry), 'command')
        self.assertTrue(p.bomb_run)
        p._attempt_bomb.assert_called_once_with(at_entry, p.bomb_target)
        self.assertEqual(p.bomb_level_altitude, 1930)
        p._outbound(replace(at_entry, at=111, height=1930, ias=600, tas=630))
        self.assertEqual(p.attitude.call_args.args[2], 0)
        p.power.assert_called_with(55)

        # Losing the target during the run cancels the straight segment and creates
        # a fresh 5 km entry for the replacement target.
        old_key = p.bomb_target.key
        p.raw.objects = [objects[0], target(3000, 6000)]
        p.next_target_check = 120
        p._attempt_bomb.reset_mock()
        self.assertEqual(p._outbound(replace(at_entry, at=111.1)), 'command')
        p._attempt_bomb.assert_not_called()
        self.assertFalse(p.bomb_run)
        self.assertNotEqual(p.bomb_target.key, old_key)
        self.assertIsNotNone(p.bomb_entry)

    def test_landing_scatter_bounds_and_runway_end_margin(self):
        p = self.pilot()
        runway = Runway(0, -4000, math.pi / 2, 4000, 100)
        p._rng.uniform = Mock(side_effect=[30, 10])
        self.assertEqual(p._landing_scatter(runway), (510, 10))
        p._rng.uniform = Mock(side_effect=[-30, -10])
        self.assertEqual(p._landing_scatter(runway), (450, -10))

        short = Runway(0, -4000, math.pi / 2, 350, 100)
        p._rng.uniform = Mock(side_effect=[30, 10])
        touchdown, left = p._landing_scatter(short)
        self.assertEqual(touchdown, 200)   # 350 - 200 leaves exactly 150 m at the far end
        self.assertGreaterEqual(touchdown, 150)
        self.assertGreaterEqual(short.length - touchdown, 150)
        self.assertEqual(left, 10)

        p._rng.uniform = Mock(side_effect=[30, 0])
        s0 = replace(BASE, east=5000, north=5000, height=800, agl=700, ias=300, tas=300,
                     gear=0, flaps=0, yaw=0, at=100)
        p.previous = s0
        self.assertTrue(p._start_rtb(s0, 'test'))
        self.assertEqual(p.landing_touchdown, 510)
        plan = p.arrival
        self.assertEqual(plan.join_distance, 5000)
        expected_alt = plan.runway.height + (5000 + 510) * math.tan(math.radians(5))
        self.assertAlmostEqual(plan.join_altitude, expected_alt)

    def test_overlay_route_follows_live_target_and_phase_changes(self):
        objects = self.objects()
        p = self.pilot(objects)
        s0 = replace(BASE, east=5000, north=5000, ias=300, tas=300, height=800, agl=700,
                     gear=0, flaps=0, yaw=0, at=100)
        p.previous = s0
        p.strip = Runway(0, -4000, math.pi / 2, 4000, 100)
        # During climb the preview already shows the nearest live target and its entry.
        p.phase = '爬升'
        nodes = planned_route_nodes(p, s0, objects)
        self.assertEqual([n[1] for n in nodes], ['current', 'entry', 'target'])
        self.assertAlmostEqual(nodes[-1][2], 3000)
        self.assertAlmostEqual(nodes[-1][3], 5000)
        self.assertAlmostEqual(nodes[1][2], 8000)
        self.assertAlmostEqual(nodes[1][3], 5000)
        p.raw.objects = [objects[0], target(-6000, 3000)]
        nodes = planned_route_nodes(p, s0, p.raw.objects)
        self.assertAlmostEqual(nodes[-1][2], -6000)
        self.assertAlmostEqual(nodes[-1][3], 3000)
        distance = math.hypot(-6000 - 5000, 3000 - 5000)
        self.assertAlmostEqual(nodes[1][2], -6000 - (-11000 / distance) * 5000)
        self.assertAlmostEqual(nodes[1][3], 3000 - (-2000 / distance) * 5000)

        # Active outbound plan: current -> 5 km entry -> target, then simply current -> target.
        p.raw.objects = list(objects)
        p.phase = '前往目标'
        self.assertTrue(p._start_outbound(s0))
        nodes = planned_route_nodes(p, s0, objects)
        self.assertEqual(len(nodes), 3)
        self.assertAlmostEqual(nodes[2][2], 3000)
        self.assertAlmostEqual(nodes[2][3], 5000)
        self.assertEqual(nodes[2][1], 'target')
        self.assertAlmostEqual(nodes[1][2], p.bomb_entry[0])
        self.assertAlmostEqual(nodes[1][3], p.bomb_entry[1])
        p.bomb_run = True
        self.assertEqual(len(planned_route_nodes(p, s0, objects)), 2)

        # When the checked map objects replace the selected target, the overlay
        # route switches to the replacement target and its new entry point.
        p.bomb_run = False
        p.raw.objects = [objects[0], target(-6000, 3000)]
        p.next_target_check = 110
        self.assertTrue(p._refresh_target(replace(s0, at=110)))
        nodes = planned_route_nodes(p, replace(s0, at=110), p.raw.objects)
        self.assertEqual([n[1] for n in nodes], ['current', 'entry', 'target'])
        self.assertAlmostEqual(nodes[-1][2], -6000)
        self.assertAlmostEqual(nodes[-1][3], 3000)
        self.assertAlmostEqual(nodes[1][2], p.bomb_entry[0])
        self.assertAlmostEqual(nodes[1][3], p.bomb_entry[1])

        # Return plan: current -> approach join -> randomized landing point.
        p.raw.objects = list(objects)
        self.assertTrue(p._start_rtb(s0, 'test'))
        nodes = planned_route_nodes(p, s0, p.raw.objects)
        self.assertEqual([n[1] for n in nodes], ['current', 'join', 'landing'])
        self.assertAlmostEqual(nodes[1][2], p.arrival.join_east)
        self.assertAlmostEqual(nodes[1][3], p.arrival.join_north)
        aim = landing_aim_point(p.arrival.runway, p.landing_touchdown, p.landing_left)
        self.assertAlmostEqual(nodes[2][2], aim[0])
        self.assertAlmostEqual(nodes[2][3], aim[1])

    def test_preview_replans_on_target_and_control_handoff_without_live_inputs(self):
        from .dynamic_preview import RoutePreview
        p = self.pilot()
        p.raw.state = {'RPM 1': 2100, 'RPM 2': 2100, 'throttle 1, %': 80}
        p.previous = replace(BASE, east=-3900, height=102, agl=2)
        p.strip = ground_start_runway(p.previous, p.raw.objects)
        p.begin_ground(p.joy)
        preview = RoutePreview()
        self.addCleanup(preview.close)
        rng = p._rng.getstate()
        with patch.object(preview.pool, 'submit') as submit:
            nodes, _, _ = preview.update(p)
            self.assertEqual([n[1] for n in nodes], ['current','turn','entry','target','join','landing'])
            self.assertEqual(rng, p._rng.getstate())
            p.previous = replace(p.previous, east=-3500)
            preview.update(p)
            self.assertEqual(submit.call_count, 1)
            old = preview.stop
            p.previous = replace(BASE, gear=0, height=1600, agl=1500, ias=450, tas=480)
            p._start_outbound(p.previous)
            preview.update(p)
            self.assertTrue(old.is_set())
            p.raw.objects = [self.objects()[0], target(-6000, 3000)]
            p._refresh_target(p.previous)
            nodes, _, _ = preview.update(p)
            self.assertAlmostEqual(nodes[2][2], -6000)
            p.enter_mouse_control()
            p.joy.reset_mock()
            nodes, _, status = preview.update(p)
            self.assertIn('恢复自动', status)
            self.assertEqual(nodes[-1][1], 'landing')
            self.assertTrue(p.manual_mouse)
            self.assertFalse(p.joy.mock_calls)
            p.begin_airborne(p.joy)
            preview.update(p)
            self.assertEqual(submit.call_count, 5)

    def test_overlay_draw_uses_dynamic_route_without_tk(self):
        from .combined_runtime import CombinedApp
        p = self.pilot()
        s0 = replace(BASE, east=5000, north=5000, ias=300, tas=300, height=800, agl=700,
                     gear=0, flaps=0, yaw=0, at=100)
        p.previous = s0
        p.engaged = True
        p.jet = True
        p.phase = '前往目标'
        self.assertTrue(p._start_outbound(s0))
        p.strip = Runway(0, -4000, math.pi / 2, 4000, 100)
        app = DynamicApp.__new__(DynamicApp)
        app.control = p
        app.canvas = FakeCanvas()
        app.area = (1, 0, 0, 1280, 800)
        with patch.object(CombinedApp, 'draw', lambda self, *, clear=True: None):
            p.expected_altitude = 823
            app.draw()
            self.assertIn('预期海拔 823m', app.mode_status())
            self.assertTrue(any('预期海拔 823m' in str(call[2]) for call in app.canvas.calls))
            self.assertTrue(any('开舱等待' in str(call[2]) for call in app.canvas.calls))
            first_lines = [call for call in app.canvas.calls if call[0] == 'line']
            self.assertTrue(first_lines)
            self.assertTrue(any(call[0] == 'text' and 'IAS' in str(call[2].get('text', '')) for call in app.canvas.calls))
            p.raw.objects = [self.objects()[0], target(-6000, 3000)]
            p.next_target_check = 110
            self.assertTrue(p._refresh_target(replace(s0, at=110)))
            app.canvas.calls.clear()
            app.draw()
            second_lines = [call for call in app.canvas.calls if call[0] == 'line']
            self.assertNotEqual([c[1] for c in first_lines], [c[1] for c in second_lines])
            app.preview = Mock()
            app.preview.update.return_value = (planned_route_nodes(p, s0, p.raw.objects),
                                               [(5000,5000), (6000,-4000)], '模拟中')
            app.draw()
            self.assertTrue(any(k == 'line' and opts.get('dash') for k, _, opts in app.canvas.calls))

    def test_base_aim_target_does_not_overwrite_bomb_target(self):
        p = self.pilot()
        s0 = replace(BASE, east=0, north=0, ias=300, tas=300, height=600, agl=500,
                     gear=0, flaps=0, at=100, yaw=0)
        p.previous = s0
        p.phase = '前往目标'
        p.strip = Runway(0, -4000, math.pi / 2, 4000, 100)
        p.bomb_target = nearest_target(bomb_targets(s0, p.raw.objects))
        p.next_target_check = 110
        p.last_speed = s0.ias
        p.raw = SimpleNamespace(objects=p.raw.objects,
                                state={'throttle 1, %': 90, 'RPM 1': 2000, 'RPM 2': 2000})
        p.attitude = Mock(return_value=(0.0, 0.0, 0.0))
        p._attempt_bomb = Mock(return_value=False)
        p.dt = .05
        p.step()
        self.assertIsInstance(p.bomb_target, BombPoint)
        self.assertEqual(p.bomb_target.key, bomb_targets(s0, self.objects())[0].key)
        self.assertEqual(len(p.target), 3)
        self.assertNotIsInstance(p.target, BombPoint)

    def test_bomb_release_immediately_starts_rtb(self):
        p = self.pilot()
        s0 = replace(BASE, east=1000, north=3000, ias=300, tas=300, height=600, agl=500,
                     gear=0, flaps=0, at=100, yaw=0, map_dx=0, map_dy=-1)
        p.previous = s0
        p.phase = '前往目标'
        p._set_bomb_target(s0, nearest_target(bomb_targets(s0, p.raw.objects)))
        p.bomb_run = True
        p.bomb_level_altitude = s0.height
        p.course_pointer = s0.yaw
        p.course_last_at = s0.at - .05
        p.joy.drop_bomb_series.return_value = True
        with patch.object(dynamic_flight, 'predict_impact',
                          return_value=(p.bomb_target.east - s0.east, p.bomb_target.north - s0.north, 100.0)):
            output = p._outbound(s0)
        self.assertEqual(output, 'command')
        self.assertEqual(p.drops, 1)
        self.assertTrue(p.joy.drop_bomb_series.called)
        self.assertEqual(p.phase, '返航')
        self.assertIn('立即返航', p.note)
        self.assertIsNotNone(p.arrival)
        self.assertIsNotNone(p.strip)

        with patch.object(dynamic_flight.Autopilot, 'step', return_value='command'):
            p.previous = replace(s0, at=100.1)
            p.step()
            self.assertEqual(p.joy.drop_bomb_series.call_count, 1)
            p.previous = replace(s0, at=100.18)
            p.step()
            p.previous = replace(s0, at=100.4)
            p.step()
        self.assertEqual(p.joy.drop_bomb_series.call_count, 2)
        self.assertEqual(p.drops, 2)

    def test_custom_drop_count_and_timeout(self):
        for count, expected in [(1, 1), (3, 3), (4, 3)]:
            p = self.pilot(drop_count=count)
            s = replace(BASE, tas=400, vy=0, at=10)
            with patch.object(dynamic_flight, 'predict_impact', return_value=(0, 0, 0)), \
                 patch.object(dynamic_flight.Autopilot, 'step', return_value='command'):
                self.assertTrue(p._attempt_bomb(s, s))
                for at in (10.18, 10.36, 11):
                    p.previous = replace(s, at=at)
                    p.step()
            self.assertEqual(p.joy.drop_bomb_series.call_count, expected)
            self.assertEqual(p.pending_drops, 0)

    def test_passing_target_without_release_returns_to_base(self):
        p = self.pilot()
        s0 = replace(BASE, east=0, north=0, ias=300, tas=300, height=600, agl=500,
                     gear=0, flaps=0, at=100, yaw=0, map_dx=0, map_dy=-1)
        p.phase = '前往目标'
        p._set_bomb_target(s0, nearest_target(bomb_targets(s0, p.raw.objects)))
        p.bomb_run = True
        p.bomb_level_altitude = s0.height
        p.bomb_passed_armed = True
        p.next_target_check = 110
        p._attempt_bomb = Mock(return_value=False)
        # Aircraft is heading south while the target is to the north-east: it is behind.
        behind = replace(s0, map_dx=0, map_dy=1)
        self.assertEqual(p._outbound(behind), 'command')
        self.assertEqual(p.phase, '返航')
        self.assertIn('越过目标', p.note)

    def test_jet_bay_waits_two_seconds_before_release(self):
        p = self.pilot()
        p.jet = True
        s0 = replace(BASE, east=0, north=0, ias=300, tas=300, height=600, agl=500,
                     gear=0, flaps=0, at=100, yaw=0, map_dx=0, map_dy=-1, vy=0)
        t = nearest_target(bomb_targets(s0, p.raw.objects))
        p.joy.drop_bomb_series.return_value = True
        with patch.object(dynamic_flight, 'predict_impact', return_value=(t.east - s0.east, t.north - s0.north, 100)):
            self.assertFalse(p._attempt_bomb(s0, t))
            self.assertTrue(p.joy.toggle_bay.called)
            self.assertEqual(p.joy.toggle_bay.call_args.args[0], 11)
            self.assertFalse(p.joy.drop_bomb_series.called)
            self.assertFalse(p._attempt_bomb(replace(s0, at=101.5), t))
            self.assertTrue(p._attempt_bomb(replace(s0, at=102.1), t))

    def test_airborne_target_cone_and_bay_across_mouse_switch(self):
        def point(degrees, distance):
            angle = math.radians(degrees)
            return target(distance*math.sin(angle), distance*math.cos(angle))
        field = self.objects()[0]
        p = self.pilot([field, point(12, 900), point(2, 7000), point(-11, 3500)])
        s = replace(BASE, at=100, east=0, north=0, yaw=math.radians(359), height=1600,
                    agl=1500, gear=0, flaps=0, ias=600, tas=640)
        p.previous = s
        self.assertTrue(p.begin_airborne(p.joy, s))
        self.assertAlmostEqual(p.bomb_target.distance, 3500)
        self.assertAlmostEqual(math.hypot(*p.bomb_entry), 0)
        self.assertIn('开舱等待', p.bay_status(s))
        p.enter_mouse_control()
        later = replace(s, at=104)
        self.assertTrue(p.begin_airborne(p.joy, later))
        self.assertIn('推定已开', p.bay_status(later))
        p.joy.toggle_bay.assert_called_once_with(11)
        p.raw.objects = [field, point(12, 900)]
        self.assertTrue(p._refresh_target(later))
        self.assertEqual(p.phase, '前往目标')
        self.assertAlmostEqual(p.bomb_target.distance, 900)
        p.joy.toggle_bay.assert_called_once_with(11)
        p.begin_ground(p.joy)
        self.assertIn('未发开舱', p.bay_status(later))

    def test_airborne_start_goes_straight_to_rtb(self):
        p = DynamicPilot(self.profiles, unrestricted=True)
        p.options = DynamicOptions(cruise_altitude=500, altitude_mode='msl')
        p.grid = FlatGrid()
        p.bounds = BOUNDS
        p.raw = SimpleNamespace(objects=self.objects())
        s = replace(BASE, at=100, east=4000, north=4000, height=800, agl=700, ias=300, tas=300,
                    gear=0, flaps=0, yaw=math.radians(200), aoa=2)
        p.previous = s
        joy = Mock()
        self.assertTrue(p.begin_airborne(joy, s))
        self.assertEqual(p.phase, '返航')
        self.assertIsNotNone(p.arrival)
        self.assertIs(p.strip, p.arrival.runway)
        self.assertIn('空中启动', p.note)
        joy.toggle_engine.assert_not_called()
        command = p.guide(s, *p.strip.position(s))
        self.assertEqual(len(command), 3)
        self.assertTrue(all(math.isfinite(v) for v in command))

    def test_ground_start_takeoff_climb_out_selects_target(self):
        p = self.pilot()
        spawn = replace(BASE, east=-3900, north=0, ias=1, height=101)
        p.previous = spawn
        p.strip = ground_start_runway(spawn, p.raw.objects)
        p.begin_ground(p.joy)
        self.assertEqual(p.phase, '启动')
        self.assertEqual(p.takeoff_power, 96)
        chase = replace(BASE, at=210, east=-3900, north=100, height=400, agl=200, ias=260, tas=260,
                        gear=0, flaps=0, yaw=math.pi / 2, aoa=3, vy=2, map_dx=0, map_dy=-1)
        p._attempt_bomb = Mock(return_value=False)
        p.phase = '爬升'
        self.assertEqual(p.guide(chase, 0, 0, 200), 'command')
        self.assertEqual(p.phase, '前往目标')
        self.assertIsNotNone(p.bomb_target)
        self.assertEqual(p.next_target_check, 211)

    def test_final_approach_uses_variable_throttle(self):
        p = self.pilot(cruise_altitude=500, altitude_mode='msl')
        p.final = 225
        p.accel = 0.0
        p.phase = '五边'
        p.strip = Runway(0, -4000, math.pi / 2, 4000, 100)
        p.previous = replace(BASE, ias=290, tas=290, height=400, agl=300, gear=100, flaps=33, vy=-2)
        p._final_guide(p.previous, -5000, 0, 300)
        self.assertTrue(p.power.called)
        self.assertNotEqual(p.power.call_args.args[0], 96)
        p.power.reset_mock()
        p.phase = '拉平'
        p._final_guide(replace(p.previous, height=108, agl=8, ias=215, flaps=100), 100, 0, 8)
        self.assertEqual(p.power.call_args.args[0], -1)
        p._final_guide(replace(p.previous, height=104.7, agl=4.7, ias=190, flaps=100), 700, 0, 4.7)
        self.assertLessEqual(p.attitude.call_args.args[2], -1.8)
        p.power.assert_called_with(-1)

    def test_below_50m_radar_altitude_is_used_for_touchdown(self):
        p = self.pilot(self.objects())
        low = replace(BASE, at=100, east=-3500, north=0, yaw=math.pi / 2, ias=215, tas=215,
                      height=120, agl=.1, gear=100, flaps=100, aoa=1, vy=-2, roll=0, pitch=0)
        p.previous = low
        p.begin_ground(p.joy)
        p.strip = Runway(0, -4000, math.pi / 2, 4000, 100)
        p.phase = '拉平'
        p.raw = SimpleNamespace(objects=self.objects(),
                                state={'throttle 1, %': 0, 'RPM 1': 500, 'RPM 2': 500})
        # Computed height would be 120 - 100 = 20 m, but the radio altimeter says 0.1 m.
        self.assertEqual(p._landing_height(low, 20), .1)
        self.assertEqual(p._landing_height(replace(low, agl=60), 20), 20)
        p.dt = .05
        p.step()
        self.assertEqual(p.phase, '刹车')

    def test_parked_radar_height_reading_still_triggers_brake_hold(self):
        p = self.pilot(self.objects())
        # Real 8111 radio altitude on the runway is about 1.96 m, not 0.
        grounded = replace(BASE, at=100, east=-3500, north=0, yaw=math.pi / 2, ias=120, tas=120,
                           height=120, agl=1.96, gear=100, flaps=100, aoa=1, vy=0, roll=0, pitch=0)
        p.previous = grounded
        p.begin_ground(p.joy)
        p.strip = Runway(0, -4000, math.pi / 2, 4000, 100)
        p.phase = '拉平'
        p.raw = SimpleNamespace(objects=self.objects(),
                                state={'throttle 1, %': 0, 'RPM 1': 500, 'RPM 2': 500})
        self.assertGreater(p._landing_height(grounded, 20), .3)
        self.assertTrue(p.touchdown_reached(grounded, p._landing_height(grounded, 20)))
        p.dt = .05
        p.step()
        self.assertEqual(p.phase, '刹车')
        self.assertEqual(p.power.call_args.args[0], -1)

    def test_return_capture_and_misaligned_procedure_turn(self):
        p = self.pilot(energy_circle_enabled=False)
        s0 = replace(BASE, east=5000, north=5000, ias=300, tas=300, height=800, agl=700,
                     gear=0, flaps=0, at=100, yaw=0)
        p.previous = s0
        self.assertTrue(p._start_rtb(s0, 'test'))
        plan = p.arrival
        self.assertEqual(p.phase, '返航')

        aligned = replace(s0, east=plan.join_east, north=plan.join_north, height=plan.join_altitude,
                          yaw=plan.runway.heading)
        self.assertEqual(p._return_guide(aligned), 'command')
        self.assertEqual(p.phase, '五边')

        p2 = self.pilot(energy_circle_enabled=False)
        p2.previous = s0
        p2._start_rtb(s0, 'test')
        misaligned = replace(aligned, yaw=plan.runway.heading + math.pi)
        self.assertEqual(p2._return_guide(misaligned), 'command')
        self.assertEqual(p2.phase, '程序转弯')
        at_turn = replace(misaligned, east=p2.turn_point[0], north=p2.turn_point[1],
                          height=p2.turn_target_alt)
        self.assertEqual(p2._procedure_turn(at_turn), 'command')
        # The aim pointer starts at the current heading and is slewed gradually;
        # it must not jump 180 degrees to point behind the aircraft.
        self.assertEqual(p2.phase, '程序转弯')
        self.assertEqual(p2.bank_limit, 50)
        pointer = p2.course_pointer
        self.assertAlmostEqual(pointer, misaligned.yaw)
        step = replace(at_turn, at=100.1, yaw=pointer)
        p2._procedure_turn(step)
        delta = abs(math.remainder(p2.course_pointer - pointer, math.tau))
        self.assertGreater(delta, 0)
        self.assertLessEqual(delta, math.radians(20) * .1 + 1e-9)
        for i in range(2, 250):
            sample = replace(at_turn, at=100 + i * .1, yaw=p2.course_pointer)
            p2._procedure_turn(sample)
            if p2.phase == '五边':
                break
            self.assertEqual(p2.bank_limit, 50)
        self.assertEqual(p2.phase, '五边')

    def test_short_of_threshold_triggers_climb_instead_of_braking(self):
        p = self.pilot()
        p.strip = Runway(0, -4000, math.pi/2, 3200, 375.4)
        p.phase = '五边'
        s = replace(BASE, east=-4498, height=454, agl=3.2, gear=100, ias=219, tas=225, vy=-2.2)
        self.assertFalse(p.touchdown_reached(s, 3.2))
        p._final_guide(s, *p.strip.position(s))
        self.assertEqual(p.phase, '复飞')
        self.assertIn('地面告警', p.note)
        self.assertGreater(p.attitude.call_args.args[2], 0)
        p.power.assert_called_with(85)

    def test_go_around_is_triggered_when_final_is_unstable(self):
        p = self.pilot()
        p.phase = '五边'
        p.strip = Runway(0, -4000, math.pi / 2, 4000, 100)
        p.arrival = None
        unstable = replace(BASE, ias=330, tas=330, height=200, agl=150, gear=100, flaps=33, vy=-2,
                           yaw=math.pi / 2, map_dx=1, map_dy=0)
        self.assertEqual(p._final_guide(unstable, -2000, 0, 100), 'command')
        self.assertEqual(p.phase, '复飞')
        p.power.reset_mock()
        recovered = replace(unstable, east=3000, north=0, at=110, height=350, agl=250)
        self.assertEqual(p._final_guide(recovered, 1000, 0, 250), 'command')
        self.assertNotEqual(p.phase, '复飞')

    def test_landing_then_respawn_restarts_cycle(self):
        objects = self.objects()
        p = self.pilot(objects)
        stopped = replace(BASE, at=100, east=1500, north=0, yaw=math.pi / 2, ias=7, tas=7,
                          height=100.2, agl=.2, gear=100, flaps=100, aoa=0, vy=0, roll=0, pitch=0)
        p.previous = stopped
        p.begin_ground(p.joy)
        runway = Runway(0, -4000, math.pi / 2, 4000, 100)
        p.strip = runway
        p.phase = '刹车'
        p.raw = SimpleNamespace(objects=objects, state={'throttle 1, %': 0, 'RPM 1': 500, 'RPM 2': 500})
        p.dt = .05
        p.step()
        self.assertEqual(p.phase, '停稳')
        self.assertTrue(p.awaiting_respawn)
        self.assertEqual(p.next_respawn_check, 110)

        spawned = replace(stopped, at=110.1, east=-3900, north=0, height=101, agl=1, flaps=0)
        p.previous = spawned
        p.dt = .05
        p.step()
        self.assertEqual(p.phase, '启动')
        self.assertFalse(p.awaiting_respawn)
        self.assertIn('新一轮', p.note)

    def test_respawn_checks_wait_and_manual_release_cancels_auto_restart(self):
        objects = self.objects()
        spawn = replace(BASE, at=110, east=-3900, north=0, yaw=math.pi / 2, ias=1, tas=1,
                        height=101, agl=1, gear=100, flaps=0, aoa=0, vy=0, map_dx=0, map_dy=-1)
        p = self.pilot(objects)
        p.awaiting_respawn = True
        p.landed_at = 100
        p.next_respawn_check = 110
        self.assertFalse(p.check_respawn(spawn, objects, 105))
        self.assertTrue(p.respawn_confirmed is False)
        self.assertTrue(p.check_respawn(spawn, objects, 110.1))
        self.assertTrue(p.respawn_confirmed)
        self.assertFalse(p.awaiting_respawn)
        self.assertIn('重生', p.note)

        p2 = self.pilot(objects)
        p2.awaiting_respawn = True
        p2.release('检测到换机、切图或位置跳变')
        self.assertTrue(p2.awaiting_respawn)
        p2.awaiting_respawn = True
        p2.release('遥测超时')
        self.assertTrue(p2.awaiting_respawn)
        p2.awaiting_respawn = True
        p2.release('已手动退出接管，等待新遥测')
        self.assertFalse(p2.awaiting_respawn)
        self.assertFalse(p2.respawn_confirmed)
        p3 = self.pilot(objects)
        p3.respawn_confirmed = True
        p3.release('遥测超时')
        self.assertTrue(p3.respawn_confirmed)
        p3.release('已手动退出接管，等待新遥测')
        self.assertFalse(p3.respawn_confirmed)

    def test_auto_engage_after_respawn_confirmation(self):
        objects = self.objects()
        spawn = replace(BASE, at=110, east=-3900, north=0, yaw=math.pi / 2, ias=1, tas=1,
                        height=101, agl=1, gear=100, flaps=0, aoa=0, vy=0, map_dx=0, map_dy=-1)
        p = self.pilot(objects)
        p.previous = spawn
        p.raw = SimpleNamespace(objects=objects)
        p.reason = '就绪'
        p.engaged = False
        p.awaiting_respawn = True
        p.landed_at = 0
        p.next_respawn_check = 0
        app = DynamicApp.__new__(DynamicApp)
        app.start_until = 0
        app.control = p
        with patch.object(dynamic_flight.time, 'monotonic', return_value=5.0):
            self.assertTrue(app.auto_engage())
        self.assertTrue(p.respawn_confirmed)
        self.assertTrue(app.may_engage())
        self.assertFalse(app._airborne_start)

    def test_mouse_mode_uses_old_quickturn_and_leaves_throttle_manual(self):
        from .geometry import axes
        p = self.pilot()
        p.previous = replace(BASE, east=4000, north=4000, height=800, agl=700, ias=300, tas=300,
                             gear=0, flaps=0, yaw=math.radians(200), at=100)
        p.orientation = (1.0, 0.0, 0.0, 0.0)
        p.target = (1.0, 0.0, 0.0)
        p.phase = '前往目标'
        p.enter_mouse_control()
        self.assertTrue(p.manual_mouse)
        self.assertEqual(p.phase, '鼠标操控')
        self.assertEqual(p.target, axes(p.orientation)[0])
        p.joy.throttle_stop.assert_called_once_with()
        p.power.reset_mock()
        with patch.object(dynamic_flight.QuickTurn, 'step', return_value='mouse-command') as quick:
            self.assertEqual(p.step(), 'mouse-command')
        quick.assert_called_once_with(p)
        p.power.assert_not_called()

    def test_release_key_toggles_mouse_mode_and_resumes_auto(self):
        objects = self.objects()
        p = self.pilot(objects)
        airborne = replace(BASE, east=4000, north=4000, height=800, agl=700, ias=300, tas=300,
                           gear=0, flaps=0, yaw=math.radians(200), aoa=2, at=100)
        p.previous = airborne
        p.orientation = (1.0, 0.0, 0.0, 0.0)
        p.target = (1.0, 0.0, 0.0)
        p.engaged = True
        app = DynamicApp.__new__(DynamicApp)
        app.control = p
        app.area = None
        app.mouse_filter = Mock()
        app.cursor = None
        app.joystick = Mock()
        app.start_until = 0
        app.hotkeys = {'engage': 'F8', 'release': 'F9', 'quit': 'F10', 'track': 'F11'}
        self.assertTrue(app.release_enters_mouse())
        app.handle_mode_keys({'release'})
        self.assertTrue(p.manual_mouse)
        self.assertTrue(app.mouse_capture_enabled())
        self.assertIn('鼠标指挥', app.mode_status())
        self.assertIn('恢复自动', app.release_hint())

        app.handle_mode_keys({'release'})
        self.assertFalse(p.manual_mouse)
        self.assertFalse(app.mouse_capture_enabled())
        self.assertEqual(p.phase, '返航')
        self.assertIn('空中启动', p.note)
        self.assertIn('vJoy', app.release_hint())


if __name__ == '__main__':
    unittest.main()
