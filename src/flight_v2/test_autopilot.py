"""Offline circuit checks. No actual joystick or network connection."""
import unittest
from dataclasses import replace
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock

from .autopilot import Autopilot, Runway
from .control import load_profiles
from .telemetry import Sample


class CircuitTests(unittest.TestCase):
    def setUp(self):
        profiles = load_profiles(Path(__file__).with_name('profiles.json'))
        c = self.c = Autopilot(profiles, unrestricted=True)
        self.sample = Sample(0, 'il_28_china', 0, 0, 0, 1, 1, 69, 0, 180,
                             ((-5000,-5000),(5000,5000)), gear=100, flaps=0,
                             vy=0, aoa=1, aos=0, surfaces=(0,0,0))
        for i in range(10):
            s = replace(self.sample, at=i*.05)
            c.ingest(s, s.at)
        self.assertTrue(c.engage(.45))
        c.strip = Runway(0,0,0,3200,69)
        c.raw = SimpleNamespace(state={'RPM 1':0,'RPM 2':0,'throttle 1, %':0})
        self.joy = Mock()
        c.start(self.joy)

    def test_runway_direction(self):
        objects = [dict(type='airfield',color='#174DFF',sx=.5,sy=.18,ex=.5,ey=.5)]
        strip = Runway.find(self.sample, objects)
        self.assertAlmostEqual(strip.position(self.sample)[0],180)
        self.assertAlmostEqual(strip.length,3200)
        self.assertIsNone(Runway.find(replace(self.sample,yaw=1),objects))

    def test_engine_one_press(self):
        self.c.step()
        self.c.ingest(replace(self.sample, at=.5), .5)
        self.c.step()
        self.joy.toggle_engine.assert_called_once_with()
        self.joy.throttle_up.assert_not_called()

    def test_delayed_throttle_and_brake(self):
        c=self.c
        c.phase='航路'
        c.power(96)
        c.throttle=91
        c.power(96)
        self.joy.throttle_stop.assert_called_once()
        c.throttle=100
        c.power(75)
        self.joy.throttle_down.assert_not_called()
        c.power(-1)
        self.joy.throttle_down.assert_called_once_with(hold=True)

    def test_no_fast_extension(self):
        c=self.c
        c.previous=replace(self.sample,ias=350,gear=0,flaps=0,at=10)
        c.configure(True,100)
        self.joy.toggle_gear.assert_not_called()
        self.joy.flaps_down.assert_not_called()
        c.previous=replace(c.previous,ias=285,flaps=33)
        c.configure(True,100)
        self.joy.flaps_down.assert_not_called()

    def test_full_sequence(self):
        c = self.c
        c.raw.state.update({'RPM 1':2314, 'RPM 2':2262})
        for phase,x,left,h,ias,gear,flaps in [
                ('滑跑',180,0,0,1,100,33), ('一边',1500,0,25,260,100,33),
                ('二边',5000,0,340,360,0,0), ('三边',6900,3500,350,360,0,0),
                ('四边',-6300,5000,350,300,100,20), ('五边',-7300,700,340,260,100,33),
                ('拉平',90,0,10,235,100,100), ('刹车',410,0,0,215,100,100),
                ('刹车',610,0,0,88,100,100), ('停稳',900,0,0,1,100,100)]:
            c.previous = replace(self.sample, at=c.previous.at+10, north=x, east=-left,
                                 height=69+h, ias=ias, tas=ias, gear=gear, flaps=flaps)
            c.dt=.05
            self.assertIsNotNone(c.step())
            self.assertEqual(c.phase, phase)
            if phase in ('刹车','停稳'):
                self.assertEqual(self.joy.method_calls[-1][0], 'throttle_down')
                self.joy.throttle_down.assert_called_with(hold=True)
        self.joy.toggle_engine.assert_not_called()
        self.joy.toggle_gear.assert_called_once_with()
        self.joy.throttle_up.assert_called_with(hold=True)

    def test_frozen_airborne_frame_releases(self):
        c = self.c
        c.phase = '一边'
        c.previous = replace(c.previous,ias=280,gear=0)
        c.ingest(replace(c.previous,at=.7),.7)
        self.assertFalse(c.engaged)
