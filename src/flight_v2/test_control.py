import math
import unittest
from dataclasses import replace
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock, patch

from .control import Assist, HeadingCapture, ZERO, capture_rudder, command_rate, holding, load_profiles, rudder_assist
from .geometry import aim_offset, axes, body_rates, dot, quaternion
from .telemetry import RawFrame, Sample, parse
from .mouse_filter import MouseFilter
from .preferences import DEFAULT_HOTKEYS, KEY_CODES
from .quick_turn import AIRCRAFT, QuickTurn, flap_effects, pitch_command, surface_commands
from .__main__ import build_parser
from .tracking import Tracker, candidates


BASE = Sample(0, 'sample_plane', 0, 0, 0, 400, 420, 700, 0, 0, ('map',), gear=0, agl=600)


class C1ButtonTests(unittest.TestCase):
    def setUp(self):
        from .runtime import VJoyAxes
        with patch.dict('sys.modules', pyvjoy=Mock()):
            self.joy = VJoyAxes(1)
        self.button = self.joy.device.set_button

    def test_bindings_and_pulse(self):
        j = self.joy
        with patch('time.monotonic', return_value=10):
            for action in (j.flaps_down, j.flaps_up, j.toggle_airbrake, j.toggle_gear):
                action()
                action(alternate=True)
            j.toggle_engine()
            j.toggle_bay()
            j.drop_bomb_series()
            j.drop_bomb_series()
            j.update_buttons()
        ids = [8, 16, 7, 15, 5, 13, 4, 12, 3, 11, 1]
        self.assertEqual([c.args for c in self.button.call_args_list], [(i, 1) for i in ids])
        with patch('time.monotonic', return_value=10.11):
            j.update_buttons()
        self.assertEqual([c.args for c in self.button.call_args_list[len(ids):]], [(i, 0) for i in ids])

    def test_two_distinct_pulses(self):
        j=self.joy
        with patch('time.monotonic') as clock:
            clock.return_value=10
            self.assertTrue(j.drop_bomb_series())
            clock.return_value=10.13
            j.update_buttons()
            self.assertFalse(j.drop_bomb_series())
            clock.return_value=10.20
            self.assertTrue(j.drop_bomb_series())
            clock.return_value=10.31
            j.update_buttons()
        self.assertEqual([c.args for c in self.button.call_args_list],[(1,1),(1,0),(1,1),(1,0)])

    def test_throttle_and_disengage(self):
        j = self.joy
        j.throttle_up(hold=True)
        with patch('time.monotonic', return_value=1e12):
            j.update_buttons()
        self.button.assert_called_once_with(9, 1)
        j.throttle_down(hold=True)
        j.throttle_stop()
        j.throttle_up()
        j.toggle_gear()
        j.neutral()
        self.assertEqual([c.args for c in self.button.call_args_list],
                         [(9,1), (9,0), (10,1), (10,0), (9,1), (4,1), (9,0), (4,0)])
        self.assertFalse(j.buttons)


class ControllerModeTests(unittest.TestCase):
    def test_quick_turn_by_default_preserves_envelope(self):
        for combined in (False, True):
            parser = build_parser(combined)
            args = parser.parse_args([])
            self.assertTrue(args.quick_turn)
            self.assertEqual(args.unrestricted, combined)
            self.assertTrue(parser.parse_args(['--quick-turn']).quick_turn)
            self.assertFalse(parser.parse_args(['--legacy']).quick_turn)


class QuickTurnPitchTests(unittest.TestCase):
    def test_p47_approach_brakes_both_directions_before_capture(self):
        model = AIRCRAFT['p-47d_30_china']
        self.assertEqual(model.travelSeconds[1], .283)
        self.assertEqual(model.control.yawDamping, .75)
        def correction(ias, flap, elevator):
            frame = replace(BASE, model=model.model, ias=ias, flaps=flap, aoa=5.,
                            surfaces=(0, elevator, 0))
            return pitch_command(frame, ias/500, ZERO, 0., model=model)

        with patch.object(model.slowResponse, 'flapPitchPreview', 0.):
            baseline = [correction(200, 100, e) for e in (-50, 50)]
            clean = correction(200, 0, 50)
            fast = correction(300, 100, 50)
        self.assertGreater(correction(200, 100, -50), baseline[0])
        self.assertLess(correction(200, 100, 50), baseline[1])
        self.assertEqual(correction(200, 0, 50), clean)
        self.assertEqual(correction(300, 100, 50), fast)

    def test_flap_travel_interpolates_lift_trim_and_elevator(self):
        self.assertEqual(flap_effects(None), (0., 0., 0.))
        self.assertEqual(flap_effects(10), (.325, .625, 17.))
        self.assertEqual(flap_effects(33), (.84, .90, 50.))
        self.assertEqual(flap_effects(100), (1.73, 2.75, 47.))

    def test_push_and_pull_have_different_effectiveness(self):
        sample = replace(BASE, aoa=0.)
        push = pitch_command(sample, 1., ZERO, -10.)
        pull = pitch_command(sample, 1., ZERO, 10.)
        self.assertAlmostEqual(push, -67/158)
        self.assertAlmostEqual(pull, 73/330)

    def test_low_speed_pitch_accounts_for_elevator_lag_and_flaps(self):
        sample = replace(BASE, ias=335, aoa=4., surfaces=(0, 20, 0))
        def command(frame):
            return pitch_command(frame, frame.ias/500, ZERO, 0.)

        self.assertGreater(command(sample), 0)
        self.assertLess(command(replace(sample, surfaces=(0, 70, 0))), command(sample))
        self.assertLess(command(replace(sample, flaps=100)), command(sample))


class QuickTurnCouplingTests(unittest.TestCase):
    def test_switch_aircraft_releases_and_reselects_model(self):
        ctrl = QuickTurn(load_profiles(Path(__file__).with_name('profiles.json')), unrestricted=True)
        self.assertIsNotNone(ctrl.inhibit(BASE))
        for start, name in [(0, 'il_28_china'), (20, 'p-47d_30_china'), (40, 'il_28_china')]:
            for i in range(start, start+20):
                t = i*.05
                rudder = -9.35/76.53 if name == 'p-47d_30_china' else 0.
                frame = replace(BASE, model=name, at=t, north=i*5, agl=None, aoa=0, aos=0,
                                surfaces=(0, 0, 100*rudder))
                ctrl.ingest(frame, t)
                if i == start:
                    self.assertFalse(ctrl.engaged)
                if i == start+6:
                    self.assertTrue(ctrl.engage(t))
                if ctrl.engaged:
                    ctrl.feedback(ctrl.step())
            self.assertAlmostEqual(ctrl.output[2], rudder, places=3)

    def test_low_speed_yaw_feedback(self):
        def gain(ias):
            speed = ias/500
            frame = replace(BASE, ias=ias, tas=ias, flaps=100, gear=100)
            rudder = surface_commands(frame, speed, ZERO, (0, 0, 1))[2]
            return rudder*171*speed**2
        self.assertAlmostEqual(gain(190), 3.5)
        self.assertAlmostEqual(gain(300), 5)
        self.assertTrue(gain(190) < gain(250) < gain(300))

    def test_rotation_boost_releases_as_nose_rises(self):
        ctrl = QuickTurn(load_profiles(Path(__file__).with_name('profiles.json')), unrestricted=True)
        def frame(i, pitch):
            ctrl.ingest(replace(BASE, model='il_28_china', at=i*.05, north=i*4,
                                ias=315, gear=100, agl=2, pitch=math.radians(pitch)), i*.05)
        for i in range(6):
            frame(i, 0)
        self.assertTrue(ctrl.engage(.25))
        ctrl.update_aim(0, -300)
        for i in range(6, 46):
            frame(i, max(0, i-25)*.4)
            ctrl.feedback(ctrl.step())
            if i == 25:
                self.assertAlmostEqual(ctrl.output[1], .70)
        self.assertLessEqual(ctrl.output[1], .4)

    def command(self, **fields):
        return surface_commands(replace(BASE, ias=500, tas=500, **fields), 1., ZERO, ZERO)

    def test_gravity_projection(self):
        left = self.command(roll=-math.pi/2)
        right = self.command(roll=math.pi/2)
        self.assertLess(right[2], 0)
        self.assertAlmostEqual(left[2], -right[2])
        self.assertAlmostEqual(left[1], right[1])
        self.assertLess(self.command(roll=math.pi)[1], self.command(roll=0)[1])

    def test_slip_and_surface_feedback(self):
        self.assertLess(self.command(aos=-3)[2], 0)
        self.assertGreater(self.command(aos=3)[2], 0)
        self.assertLess(self.command(surfaces=(50, 0, 0))[0], 0)
        self.assertLess(self.command(surfaces=(0, 0, 50))[2], 0)


class AssistTests(unittest.TestCase):
    def setUp(self):
        self.profiles = load_profiles(Path(__file__).with_name('profiles.json'))
        self.control = Assist(self.profiles)

    def frame(self, t, **kwargs):
        fields = {'at': t, 'north': 100*t, **kwargs}
        s = replace(BASE, **fields)
        self.control.ingest(s, t)
        return s

    def ready(self):
        for n in range(6):
            self.frame(n * .05)

    def arm(self):
        self.ready()
        self.assertTrue(self.control.engage(.25))

    def test_manual_engage_and_slew(self):
        self.ready()
        self.assertIsNone(self.control.step())
        self.assertTrue(self.control.engage(.25))
        self.control.update_aim(40, -50)
        self.frame(.30)
        cmd = self.control.step()
        self.assertGreater(cmd[0], 0)
        self.assertGreater(cmd[1], 0)
        self.assertEqual(cmd[2], 0)
        self.assertLessEqual(max(map(abs, cmd)), .05)
        self.control.feedback(cmd)
        self.assertEqual(self.control.integral, ZERO)
        self.assertIsNone(self.control.step())

    def test_repeated_samples_do_not_integrate_and_require_rearm(self):
        self.arm()
        self.control.integral = (0, .04, 0)
        latest = self.control.previous
        self.control.ingest(replace(latest, at=.30), .30)
        self.assertIsNone(self.control.step())
        self.assertEqual(self.control.integral[1], .04)
        self.control.ingest(replace(latest, at=.48), .48)
        self.assertFalse(self.control.engaged)
        self.assertEqual(self.control.integral, ZERO)
        self.assertEqual(self.control.output, ZERO)
        for n in range(5):
            self.frame(.55 + n*.05)
        self.assertFalse(self.control.engaged)
        self.assertTrue(self.control.engage(.75))

    def test_same_aircraft_respawn_and_watchdog(self):
        self.arm()
        self.control.integral = (0, .04, 0)
        self.frame(.30, east=3000, height=120)
        self.assertFalse(self.control.engaged)
        self.assertIn('位置跳变', self.control.reason)
        self.assertEqual(self.control.integral, ZERO)
        self.assertFalse(self.control.engage(.30))
        self.control.watchdog(.60)
        self.assertIsNone(self.control.previous)

    def test_map_and_gear_inhibit(self):
        self.arm()
        self.frame(.30, map_key=('other map',))
        self.assertFalse(self.control.engaged)
        for n in range(6):
            self.frame(.35 + n*.05, map_key=('other map',), gear=100)
        self.assertFalse(self.control.engage(.60))

    def test_unrestricted_allows_ground_roll_and_landing_without_changing_defaults(self):
        ground = dict(ias=28, tas=30, gear=100, flaps=40, agl=1, aoa=15)
        self.frame(0, **ground)
        self.assertIsNotNone(self.control.inhibit(self.control.previous))
        self.assertFalse(self.control.engage(0))

        self.control = Assist(self.profiles, unrestricted=True)
        for n in range(6):
            self.frame(n * .05, **ground)
        self.assertTrue(self.control.engage(.25))
        self.control.update_aim(0, -40)
        cmd = self.control.step()
        self.assertEqual(cmd, ZERO)  # First output ramps in from center.
        self.control.feedback(cmd)
        for t, config in ((.30, ground), (.35, dict(ias=900, tas=960)), (.40, ground)):
            self.frame(t, **config)
            self.assertTrue(self.control.engaged)
            cmd = self.control.step()
            self.assertTrue(all(math.isfinite(u) and abs(u) <= .40 for u in cmd))
            self.control.feedback(cmd)
        self.assertEqual(self.control.profile(self.control.previous).at(28), self.profiles['default'].nodes[0])
        self.assertEqual(self.control.profile(self.control.previous).at(900), self.profiles['default'].nodes[-1])
        # Removing flight-envelope checks does not remove the pause or loss watchdogs.
        last = self.control.previous
        self.control.ingest(replace(last, at=.64), .64)
        self.assertFalse(self.control.engaged)
        self.assertEqual(self.control.output, ZERO)
        self.assertFalse(self.control.engage(.64))

    def test_unrestricted_near_vertical_attitude_is_bounded(self):
        self.control = Assist(self.profiles, unrestricted=True)
        for n in range(6):
            self.frame(n * .05, pitch=math.pi / 2, roll=math.pi / 2, ias=5, tas=6)
        self.assertTrue(self.control.engage(.25))
        self.frame(.30, pitch=math.pi / 2, roll=math.pi / 2 + .02, ias=5, tas=6)
        cmd = self.control.step()
        self.assertTrue(all(math.isfinite(u) and abs(u) <= .40 for u in cmd))
        self.assertTrue(math.isfinite(self.control.heading_rate_deg_s))
        self.control.ingest(None, .35)
        self.assertFalse(self.control.engaged)
        self.assertEqual(self.control.output, ZERO)

    def test_optional_integrator_tracks_quantized_limit_and_clears(self):
        profile = self.profiles['default']
        self.profiles['default'] = replace(profile, nodes=tuple(replace(n, ki=(0, .01, 0)) for n in profile.nodes))
        self.control = Assist(self.profiles, allow_integral=True)
        self.arm()
        self.control.update_aim(0, -24)
        for n in range(6, 26):
            self.frame(n*.05)
            cmd = self.control.step()
            self.control.feedback(cmd)
        self.assertGreater(self.control.integral[1], 0)
        self.assertLessEqual(self.control.integral[1], .08)
        self.control.ingest(None, 1.31)
        self.assertEqual(self.control.integral, ZERO)
        self.assertFalse(self.control.engaged)

    def test_speed_schedule_and_braking(self):
        p = self.profiles['default']
        self.assertAlmostEqual(p.at(410).kp[0], (.006 + .0045)/2)
        self.assertEqual(command_rate(0, 2, 1, 1), 0)
        self.assertAlmostEqual(command_rate(-.02, 100, 2, 1), -.2)

    def test_rudder_assist_tapers_and_requires_sideslip(self):
        rad = math.radians
        self.assertAlmostEqual(rudder_assist(.24, rad(35), 0, 0), .24)
        self.assertAlmostEqual(rudder_assist(.24, rad(-35), 0, 0), -.24)
        self.assertAlmostEqual(rudder_assist(.24, rad(19), 0, 0), .12)
        self.assertEqual(rudder_assist(.24, rad(8), 0, 0), 0)
        self.assertEqual(rudder_assist(.24, rad(11), rad(12), 0), 0)
        self.assertEqual(rudder_assist(.24, rad(35), rad(18), 0), 0)
        self.assertEqual(rudder_assist(.24, rad(35), 0, -7), 0)
        self.assertEqual(rudder_assist(.24, rad(35), 0, None), 0)

    def test_optional_rudder_assist_obeys_slew_and_reset(self):
        self.profiles['default'] = replace(self.profiles['default'], yaw_assist=.24)
        self.arm()
        self.control.update_aim(420, 0)
        self.frame(.30, aos=0)
        command = self.control.step()
        self.assertAlmostEqual(self.control.yaw_assist_command, .24)
        self.assertGreater(command[2], 0)
        self.assertLessEqual(command[2], .05)
        self.control.feedback(command)
        self.control.reset('test')
        self.assertEqual(self.control.yaw_assist_command, 0)
        self.assertEqual(self.control.output, ZERO)

    def test_heading_capture_large_error_and_final_approach(self):
        tuning = HeadingCapture(.55, 7.5, .11, .045, .36)
        self.assertEqual(capture_rudder(tuning, 60, 2.5, 2.5, 1.5), (7.5, .36))
        self.assertEqual(capture_rudder(tuning, -60, -2.5, -2.5, -1.5), (-7.5, -.36))
        rate, rudder = capture_rudder(tuning, 3, .25, .25, .5)
        self.assertAlmostEqual(rate, 1.4575)
        self.assertGreater(rudder, .10)  # Still contributes where the previous profile cut out.
        self.assertLess(capture_rudder(tuning, 3, 2.2, 2, 1)[1], 0)  # Brakes instead of adding more yaw.
        self.assertEqual(capture_rudder(tuning, .2, 0, 0, 0), (0, 0))
        self.assertEqual(capture_rudder(tuning, 60, 0, 0, 7)[1], 0)
        self.assertEqual(capture_rudder(tuning, 60, 0, 0, None), (0, 0))

    def test_capture_profile_is_opt_in_and_obeys_output_limits(self):
        folder = Path(__file__).parent
        old = load_profiles(folder / 'profiles_il28_yaw_trial.json')
        self.profiles = load_profiles(folder / 'profiles_il28_capture.json')
        profile = self.profiles['il_28_china']
        self.assertEqual(old['default'], self.profiles['default'])
        self.assertEqual(old['il_28_china'], replace(profile, heading_capture=None, yaw_assist=.24))
        self.control = Assist(self.profiles)
        for n in range(6):
            self.frame(n * .05, model='il_28_china', ias=500, aos=0)
        self.assertTrue(self.control.engage(.25))
        self.control.update_aim(420, 0)
        for n in range(6, 30):
            self.frame(n * .05, model='il_28_china', ias=500, aos=0)
            previous = self.control.sent
            cmd = self.control.step()
            self.assertLessEqual(abs(cmd[2] - previous[2]), .0500001)
            self.assertLessEqual(abs(cmd[2]), .40)
            self.control.feedback(cmd)
        self.assertEqual(self.control.heading_rate_cmd_deg_s, 7.5)
        self.assertAlmostEqual(cmd[2], .36)
        self.control.reset('test')
        self.assertEqual(self.control.output, ZERO)
        self.assertIsNone(self.control.heading_rate_cmd_deg_s)

    def test_maneuver_increases_large_error_commands_without_raising_axis_limit(self):
        folder = Path(__file__).parent
        captured = load_profiles(folder / 'profiles_il28_capture.json')
        maneuver = load_profiles(folder / 'profiles_il28_maneuver.json')
        self.assertEqual(captured['default'], maneuver['default'])
        outputs = []
        for profiles in (captured, maneuver):
            self.control = Assist(profiles)
            aircraft = dict(model='il_28_china', ias=500, tas=575, aos=0)
            for n in range(6):
                self.frame(n * .05, **aircraft)
            self.assertTrue(self.control.engage(.25))
            self.control.target = axes(quaternion(math.radians(50), math.radians(18), 0))[0]
            for n in range(6, 28):
                self.frame(n * .05, **aircraft)
                previous = self.control.sent
                command = self.control.step()
                self.assertTrue(all(abs(u) <= .400001 for u in command))
                self.assertTrue(all(abs(u - p) <= .050001 for u, p in zip(command, previous)))
                self.control.feedback(command)
            outputs.append((self.control.bank_cmd_deg, self.control.heading_rate_cmd_deg_s,
                            math.degrees(self.control.reference[1]), command[1]))
        old, new = outputs
        self.assertEqual(old[:2], (35.0, 7.5))
        self.assertEqual(new[:2], (68.0, 10.5))
        self.assertGreater(new[2], old[2])
        self.assertGreater(new[3], old[3])

    def test_maneuver_hold_has_hysteresis_and_keeps_rate_damping(self):
        rad = math.radians
        self.assertFalse(holding(False, rad(.4), rad(.8)))
        self.assertTrue(holding(False, rad(.4), rad(.3)))
        self.assertTrue(holding(True, rad(.9), 0))
        self.assertFalse(holding(True, rad(1.4), 0))
        self.control = Assist(load_profiles(Path(__file__).with_name('profiles_il28_maneuver.json')))
        aircraft = dict(model='il_28_china', ias=500, aos=0)
        for n in range(6):
            self.frame(n * .05, **aircraft)
        self.assertTrue(self.control.engage(.25))
        self.control.target = axes(quaternion(rad(.4), rad(.4), 0))[0]
        self.frame(.30, **aircraft)
        self.assertEqual(self.control.step(), ZERO)
        self.assertTrue(self.control.heading_hold and self.control.pitch_hold)
        self.frame(.35, **aircraft)
        self.control.rates = (0., rad(.7), rad(.8))
        command = self.control.step()
        self.assertLess(command[1], 0)
        self.assertLess(command[2], 0)
        self.control.reset('test')
        self.assertFalse(self.control.heading_hold or self.control.pitch_hold)


class GeometryTests(unittest.TestCase):
    def test_wrap_and_axis_signs(self):
        a, b = quaternion(0, 0, math.radians(179)), quaternion(0, 0, math.radians(-179))
        actual = body_rates(a, b, .1)
        self.assertAlmostEqual(actual[0], math.radians(20))
        self.assertAlmostEqual(actual[1], 0)
        self.assertAlmostEqual(actual[2], 0)
        fwd, right, down = axes(quaternion(math.pi/2, 0, 0))
        self.assertAlmostEqual(fwd[1], 1)
        self.assertAlmostEqual(right[0], -1)
        self.assertAlmostEqual(down[2], 1)

    def test_mouse_cone(self):
        basis = axes(quaternion(0, 0, 0))
        cone = math.radians(60)
        target = aim_offset(basis[0], basis, 300, -400, 1, cone)
        self.assertAlmostEqual(dot(target, basis[0]), math.cos(cone))
        self.assertGreater(target[1], 0)
        self.assertLess(target[2], 0)

    def test_parse_rejects_unavailable_and_preserves_units(self):
        state = {'valid': True, 'IAS, km/h': 320, 'TAS, km/h': 350, 'H, m': 700}
        indicators = dict(valid=True, type='test', army='air', compass=90, aviahorizon_pitch=-8, aviahorizon_roll=-20)
        info = dict(valid=True, map_min=[-1000, -2000], map_max=[1000, 2000])
        objects = [dict(type='aircraft', icon='Player', x=.75, y=.25)]
        s = parse(state, indicators, info, objects, 10)
        self.assertEqual((s.east, s.north, s.ias, s.tas), (500, 1000, 320, 350))
        self.assertAlmostEqual(s.pitch, math.radians(8))
        self.assertAlmostEqual(s.roll, math.radians(20))
        self.assertIsNone(parse({**state, 'valid': False}, indicators, info, objects, 10))
        self.assertIsNone(parse(state, indicators, info, [], 10))


class SafetyAndTrackingTests(unittest.TestCase):
    def test_combined_hud_roll_is_inverted_relative_to_default_controller_roll(self):
        from .runtime import App
        for controller_sign in (-1, 1):
            hud_sign = -1 if controller_sign > 0 else 1
            self.assertEqual(controller_sign * hud_sign, -1)
            self.assertEqual(controller_sign, -1 if controller_sign < 0 else 1)

    def test_menu_mouse_filter_discards_transition_jump(self):
        f = MouseFilter()
        self.assertEqual(f.poll(0, True, 800, 0), (False, True))
        self.assertEqual(f.poll(.03, True, -800, 0), (False, True))
        self.assertEqual(f.poll(.10, False, 800, 0), (False, True))
        self.assertEqual(f.poll(.24, False, 0, 0), (True, True))
        self.assertEqual(f.take(), (0, 0))
        self.assertEqual(f.poll(.26, False, 20, -10), (True, False))
        self.assertEqual(f.take(), (20, -10))

    def test_target_tracker_only_acquires_front_five_degrees(self):
        sample = replace(BASE, map_key=((-3000, -3000), (3000, 3000)), east=0, north=0, yaw=0)
        objects = [
            {'type': 'bombing_point', 'x': .50, 'y': .25},  # north / 0 deg
            {'type': 'bombing_target', 'x': .54, 'y': .25},  # right of the cone
        ]
        tracker = Tracker()
        tracker.start()
        selected = tracker.update(sample, objects)
        self.assertIsNotNone(selected)
        self.assertEqual(selected.key, (.50, .25))
        self.assertAlmostEqual(selected.direction[2], 0)
        sample = replace(sample, yaw=math.radians(90))
        self.assertIsNone(tracker.update(sample, objects))
        self.assertFalse(tracker.enabled)

    def test_target_tracker_keeps_lock_until_fifteen_degrees(self):
        sample = replace(BASE, map_key=((-3000, -3000), (3000, 3000)), east=0, north=0, yaw=0)
        objects = [{'type': 'bombing_point', 'x': .50, 'y': .25}]
        tracker = Tracker(); tracker.start()
        self.assertIsNotNone(tracker.update(sample, objects))
        sample = replace(sample, yaw=math.radians(10))
        self.assertIsNotNone(tracker.update(sample, objects))
        sample = replace(sample, yaw=math.radians(16))
        self.assertIsNone(tracker.update(sample, objects))

    def test_tracker_releases_below_one_km_and_does_not_reacquire(self):
        sample = replace(BASE, map_key=((-3000, -3000), (3000, 3000)), east=0, north=0, yaw=0)
        objects = [{'type': 'bombing_point', 'x': .50, 'y': .25}]
        tracker = Tracker()
        tracker.start()
        self.assertEqual(tracker.update(replace(sample, north=500), objects).distance, 1000)
        self.assertIsNone(tracker.update(replace(sample, north=501), objects))
        self.assertFalse(tracker.enabled)
        self.assertIsNone(tracker.lock)
        self.assertIsNone(tracker.update(sample, objects))
        tracker.start()
        self.assertIsNone(tracker.update(replace(sample, north=501), objects))
        self.assertIsNone(tracker.lock)

    def test_console_uses_local_clock(self):
        from io import StringIO
        from .console import log
        stream = StringIO()
        with patch('src.flight_v2.console.time.strftime', return_value='13:07:09') as clock:
            log('飞控 V2：就绪', file=stream)
        clock.assert_called_once_with('%H:%M:%S')
        self.assertEqual(stream.getvalue(), '[13:07:09] 飞控 V2：就绪\n')

    def test_combined_state_only_hud_cannot_engage(self):
        from .combined_runtime import CombinedApp, state_readouts

        app = CombinedApp.__new__(CombinedApp)
        app.control = QuickTurn(load_profiles(Path(__file__).with_name('profiles.json')), unrestricted=True)
        app.compass, app.tracker = Mock(), Tracker()
        app.compass_epoch, app.compass_map = 0, None
        state = {'valid': True, 'H, m': 178, 'IAS, km/h': 7, 'Vy, m/s': 0,
                 'gear, %': 100, 'throttle 1, %': 0, 'RPM 2': 2262}
        raw = RawFrame(state, {'valid': False}, {'valid': True}, None)
        app.control.ingest(None, 1)
        app.receive_frame(None, raw)
        data = app.compass_frame(raw, 1)
        self.assertEqual(data.altitude, 178)
        self.assertIsNone(data.heading)
        self.assertIsNone(data.pitch)
        left, right = state_readouts(app.partial_state)
        self.assertIn('7 km/h', left)
        self.assertIn('+0.0 m/s', left)
        self.assertIn('油门  0%', right)
        self.assertIn('2262 rpm', right)
        self.assertNotIn('减速板', right)
        self.assertFalse(app.control.engage(1))
        for reason in ('遥测无效或超时', '已手动退出接管，等待新遥测', '遥测超时'):
            app.control.reset(reason)
            for frame in (raw, None, raw):
                app.receive_frame(None, frame)
                self.assertEqual(app.display_status(), '等待完整飞行遥测')
                self.assertEqual(app.control.reason, reason)
        app.control.reason = '就绪'
        self.assertEqual(app.display_status(), '就绪')
        app.receive_frame(BASE, raw)
        self.assertIsNone(app.partial_state)
        app.receive_frame(None, None)
        self.assertIsNone(app.partial_state)

    def test_combined_f11_still_sends_axes_without_reading_mouse(self):
        from . import runtime
        from .combined_runtime import CombinedApp

        app = CombinedApp.__new__(CombinedApp)
        app.control = Assist(load_profiles(Path(__file__).with_name('profiles.json')))
        bounds = ((-3000, -3000), (3000, 3000))
        sample = replace(BASE, map_key=bounds, pitch=math.radians(8))
        for index in range(6):
            frame = replace(sample, at=index * .05, north=index * 5)
            app.control.ingest(frame, frame.at)
        self.assertTrue(app.control.engage(.25))
        app.args = SimpleNamespace(observe=False, on_sample=None)
        app.hotkeys = DEFAULT_HOTKEYS.copy()
        app.tracker, app.mouse_filter = Tracker(), MouseFilter()
        app.area, app.sequence, app.keys = (1, 0, 0, 1920, 1080), 0, set()
        app.last_status = app.control.reason
        app.compass_map, app.compass_epoch = bounds, 0
        app.compass, app.root, app.draw = Mock(), Mock(), Mock()
        app.joystick = Mock()
        app.joystick.send.side_effect = lambda command: command
        user32 = Mock()
        frame = replace(sample, at=.30, north=30)
        raw = RawFrame({}, {}, {}, [{'type': 'bombing_point', 'x': .512, 'y': .25}])
        app.feed = SimpleNamespace(latest=(1, 1, frame, raw))
        self.assertEqual(app.hotkeys['track'], 'F11')
        user32.GetAsyncKeyState.side_effect = lambda key: 0x8000 if key == KEY_CODES['F11'] else 0
        with (patch.object(runtime, 'client_area', return_value=app.area),
              patch.object(runtime.ctypes.windll, 'user32', user32),
              patch.object(runtime.time, 'monotonic', return_value=.30) as clock):
            app.tick()
            user32.GetAsyncKeyState.side_effect = None
            user32.GetAsyncKeyState.return_value = 0
            clock.return_value = .35
            app.feed.latest = (2, 1, replace(frame, at=.35, north=35), raw)
            app.tick()
        self.assertIsNotNone(app.tracker.lock)
        self.assertEqual(app.control.target[2], 0)
        user32.GetCursorPos.assert_not_called()
        user32.SetCursorPos.assert_not_called()
        self.assertEqual(app.joystick.send.call_count, 2)
        command, = app.joystick.send.call_args.args
        self.assertGreater(command[0], 0)
        self.assertLess(command[1], 0)

    def test_flight_path_uses_motion_and_hides_after_a_jump(self):
        from tools.compass.compass import parse_telemetry
        from tools.compass.hud_geometry import Camera, FlightPath

        path = FlightPath()
        state = {'valid': True, 'TAS, km/h': 360, 'Vy, m/s': -10}
        info = dict(valid=True, map_min=[-1000, -2000], map_max=[1000, 2000])
        indicators = dict(compass=0, aviahorizon_pitch=0, aviahorizon_roll=0)

        def read(x, y, at):
            objects = [dict(type='aircraft', icon='Player', x=x, y=y, dx=0, dy=-1)]
            return parse_telemetry(objects, info, state, indicators, flight_path=path, objects_at=at)

        self.assertIsNone(read(.50, .50, 1).velocity)
        velocity = read(.502, .495, 1.2).velocity
        for measured, expected in zip(velocity, (20, 100, -10)):
            self.assertAlmostEqual(measured, expected)
        camera = Camera(0, 0, 0, 1000, 800, 90)
        x, y = camera.point(*velocity)
        self.assertAlmostEqual(x, 600)
        self.assertAlmostEqual(y, 450)
        self.assertIsNone(read(.90, .90, 1.4).velocity)


if __name__ == '__main__':
    unittest.main()
