import unittest
from types import SimpleNamespace as NS
from unittest.mock import patch
import numpy as np
from .air_record import AirApp, AirPilot
from .airport_flight import AirportApp, AirportPilot
from .airport_routes import clearance, enemy_centres, legs


class AirportTests(unittest.TestCase):
    def test_entry_points_are_separate(self):
        self.assertIs(AirApp.quick_controller,AirPilot)
        self.assertIs(AirportApp.quick_controller,AirportPilot)

    def test_red_fields_only(self):
        field=dict(type='airfield',sx=.1,sy=.2,ex=.3,ey=.2,color='#fa0C00')
        objects=[field,dict(field,color='#FF0000'),dict(field,color='#174DFF',sy=.8)]
        self.assertEqual(enemy_centres(objects,((0,0),(10000,10000))),((2000.,8000.),))

    def test_missing_airports_fail_closed(self):
        pilot=NS(_objects=lambda:[],previous=NS(map_key=((0,0),(10000,10000))))
        with self.assertRaisesRegex(ValueError,'未识别'):AirportPilot.reset_airports(pilot)

    def test_all_target_checks_exclude_boundary(self):
        pilot=object.__new__(AirportPilot);pilot.enemies=((0,0),(20000,0))
        targets=[NS(east=x,north=0) for x in (4999,5000,5001,16000)]
        with patch.object(AirPilot,'available_targets',return_value=targets):
            self.assertEqual(pilot.available_targets(None,[]),[targets[2]])

    def test_segment_interior(self):
        self.assertEqual(clearance([(0,0)],[(-7000,3000),(7000,3000)]),3000)

    def test_other_airport_blocks_return(self):
        start=np.array((0.,0.));end=np.array((0.,40000.))
        self.assertTrue(list(legs([(20000,0)],start,0,end)))
        self.assertFalse(list(legs([(20000,0),(0,40000)],start,0,end)))

    def test_height_retry_does_not_change_cd(self):
        pilot=object.__new__(AirportPilot);pilot.arc_floor=195.33;pilot.enter=(0,0);pilot.hc=192.64
        with patch.object(pilot,'rope') as rope:
            pilot.entry_profile(None,pilot.hc)
            rope.assert_called_with(None,(0,0),200.,end_step_m=10.)
            self.assertEqual(pilot.hc,192.64)
            pilot.entry_profile(None,201.2)
            rope.assert_called_with(None,(0,0),201.2,end_step_m=10.)
