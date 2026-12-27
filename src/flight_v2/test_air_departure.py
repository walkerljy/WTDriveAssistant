import unittest
from concurrent.futures import Future
from dataclasses import replace
from types import SimpleNamespace
from unittest.mock import Mock
import numpy as np
from .air_record import AirPilot, draw_air_map
from .test_dynamic import BASE


class DepartureTests(unittest.TestCase):
    def setUp(self):
        self.p=AirPilot({},unrestricted=True)
        p=self.p
        p.previous=self.s=replace(BASE,at=100,ias=450,tas=450,gear=0,agl=220,height=270,yaw=0)
        p.tr=object();p.markers={};p.mission={'airfields':[]};p.extended=False
        p.C=np.array([0.,1500.]);p.TO=np.zeros(2);p.D=np.array([0.,-3500.]);p.hc=170;p.cd=3.14
        p.bomb_target=SimpleNamespace(key=(.5,.4));p.stage='检查A';p.joy=Mock();p.power=Mock()
        p.fly=Mock(return_value=(0,0,0));p.attitude=Mock(return_value=(0,0,0));p.ab=Mock(return_value=False)
        p.z=lambda points:np.zeros(points.shape[:-1]);p.departure_pool=Mock()
        self.future=Future();p.departure_pool.submit.return_value=self.future
        p.guide(self.s,0,0,0)
        self.assertEqual(p.stage,'搜索A')

    def test_success(self):
        probe=self.p.departure_job[0]
        probe.departure_ref=np.array([[0.,0.,0.],[0.,500.,0.]])
        self.future.set_result(([(0.,0.)],(0.,500.)))
        self.p.guide(self.s,0,0,0)
        self.assertIs(self.p.departure_ref,probe.departure_ref)
        self.assertEqual(self.p.stage,'离场')
        self.assertEqual(self.p.candidate_a,(0.,500.))

    def test_cancel(self):
        probe=self.p.departure_job[0]
        self.p.enter_mouse_control()
        self.assertTrue(probe.cancelled.is_set() and self.future.cancelled())
        self.assertIsNone(self.p.departure_job)

    def test_production_hybrid_stage_selection(self):
        for mode,stages in [('C',('AB','EF')),('B',('BC','DE','减速圈','FG')),
                            ('A',('TO','搜索A','离场','CD','final','鼠标指向'))]:
            for stage in stages:
                with self.subTest(stage=stage):
                    self.p.stage=stage
                    self.assertEqual(self.p.attitude_variant,mode)

    def test_no_solution_extends_once(self):
        self.future.set_result(([],None))
        self.p.guide(self.s,0,0,0)
        self.assertEqual(self.p.stage,'平飞延伸')
        self.assertEqual(self.p.ext_end[1],5000)
        with self.assertRaises(ValueError):self.p.extend_after_failure(self.s)

    def test_map_and_stale_scene(self):
        cv=Mock();draw_air_map(cv,(1920,1080),self.p)
        cv.create_polygon.assert_called_once()
        self.assertTrue(cv.create_text.called)
        self.p.plan_epoch=object()
        with self.assertRaises(ValueError):self.p.guide(self.s,0,0,0)

    def test_missing_clearance(self):
        self.p.z=lambda points:np.full(points.shape[:-1],np.inf)
        with self.assertRaises(ValueError):self.p.guide(self.s,0,0,0)
