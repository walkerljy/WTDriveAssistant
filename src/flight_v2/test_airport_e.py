import unittest
from types import SimpleNamespace as NS
from unittest.mock import patch, Mock
import numpy as np
from .air_record import AirApp, AirPilot
from .airport_flight import AirportApp, AirportPilot, WAIT
from .airport_routes import clearance, enemy_runways, legs, capsule_outline, same_runway, escape_course


class AirportTests(unittest.TestCase):
    def test_circle_backup_once_per_sortie(self):
        for drops in (0,2):
            p=object.__new__(AirportPilot);p.joy=Mock();p.jet=True;p.bay=None;p.options=NS(bay_button=11)
            p.drops=drops;p.pending_drops=0;p.event_sink=Mock();p._announce=Mock()
            p.stage='减速圈';p.auto_drop=True;p.manual_mouse=False
            with patch.object(AirPilot,'step',return_value=(0.,0.,0.)):
                def step(t,angle):
                    p.previous=NS(at=t);p.progress=np.radians(angle);p.step()
                step(0,0);step(90,179.99);p.joy.drop_bomb_series.assert_not_called()
                p.joy.toggle_bay.assert_called_once_with(11)
                step(91,180);step(91.05,181);self.assertEqual(p.circle_drops,1)
                step(91.25,182);step(91.5,183);step(300,540)
                self.assertEqual(p.joy.drop_bomb_series.call_count,3);self.assertEqual(p.drops,drops)

    def test_circle_backup_respects_manual_disabled_and_exit(self):
        p=object.__new__(AirportPilot);p.joy=Mock();p.previous=NS(at=90);p.progress=np.pi
        with patch.object(AirPilot,'step',return_value=(0.,0.,0.)):
            for p.stage,p.auto_drop,p.manual_mouse in [('减速圈',False,False),('减速圈',True,True),('FG',True,False)]:p.step()
        p.joy.drop_bomb_series.assert_not_called();p.joy.toggle_bay.assert_not_called()

    def test_rejoin_prefers_only_a_feasible_original_runway(self):
        p=object.__new__(AirportPilot);p.return_only=True
        p.mission={'airfields':[dict(endpoints=((0,0),(3000,0))),dict(endpoints=((10000,0),(13000,0)))]}
        s=NS(east=1,north=2)
        for feasible in (True,False):
            p.resume_runway=(13001,1)
            with patch.object(p,'plan_field',return_value=feasible) as plan,patch.object(AirPilot,'landing',return_value=True) as normal:
                self.assertTrue(p.landing(s));plan.assert_called_once_with(s,1)
                self.assertEqual(normal.called,not feasible);self.assertIsNone(p.resume_runway)

    def test_mode_one_replans_inside_validated_corridor(self):
        from .airport_flight import AIR_WAIT
        p=object.__new__(AirportPilot);p.auto_recover=True;p.stage=AIR_WAIT;p.plan_epoch=object()
        p.event_sink=Mock();s=NS(at=15.,map_key=('map',),model='il_28_china',east=0,north=0,height=250,yaw=0)
        future=Mock();future.result.side_effect=ValueError('无解')
        p.air_job=NS(trial=Mock(),future=future,sample=s,epoch=p.plan_epoch,stage=AIR_WAIT,session=None,started=1,optional=False)
        p.poll_air_plan(s);self.assertEqual(p.replan_due,15.5);self.assertIsNone(p.air_job)
        self.assertEqual(p.stage,AIR_WAIT);self.assertIsNone(p.fallback)

    def test_denmark_inbound_before_boundary(self):
        p=object.__new__(AirportPilot);p.enemies=(((-54543.12,-38346.03),(-53420.23,-41342.6)),)
        s=NS(east=-49045.83,north=-29546.77,yaw=-2.38764,map_dx=None,map_dy=None,agl=179.)
        self.assertFalse(p.needs_escape(s));self.assertTrue(p.needs_escape(s,3000))
        pos=np.array([s.east,s.north]);flat=lambda pts:np.zeros(pts.shape[:-1])
        _,turn,path,_=escape_course(p.enemies,pos,s.yaw,602/3.6,233,flat)
        self.assertNotEqual(turn,0);self.assertGreater(clearance(p.enemies,[path[-1]]),9600)
        with self.assertRaises(ValueError):escape_course(p.enemies,pos,s.yaw,602/3.6,70,flat)

    def test_return_preview_uses_f_instead_of_extra_eg(self):
        p=object.__new__(AirportPilot);p.stage='AB';p.route_nodes={};p.route_lines={}
        p.preview_tail=((120,30),(140,50),(170,60),None)
        leg=NS(arc=np.array([(0,0),(50,10)]),side=0,bend=np.array([(60,30),(70,40)]))
        p.show_return(leg,(140,50));self.assertNotIn('返航预计',p.route_lines)
        self.assertEqual(p.route_nodes['F'],(120,30))
        leg.side=1;p.show_return(leg,(140,50));self.assertEqual(p.route_lines['绕行'][-1],[120,30])

    def test_hud_ignores_nearest_carrier(self):
        from tools.compass.compass import parse_telemetry
        objs=[dict(type='aircraft',icon='Player',x=.1,y=.5)]
        for x,y in [(.1,.10302),(.5,.532)]:
            objs.append(dict(type='airfield',color='#174DFF',sx=x,sy=.5,ex=y,ey=.5))
        data=parse_telemetry(objs,dict(map_min=[0,0],map_max=[100000,100000]),{},{})
        self.assertEqual(len(data.airfields),1);self.assertAlmostEqual(data.airfields[0].center.east,41600)

    def test_radar_disagreement_is_bounded(self):
        p=object.__new__(AirportPilot);p.stage='AB';p.event_sink=Mock()
        p.z=lambda pts:np.zeros(pts.shape[:2])
        def frame(t,agl):
            p.check_radar(NS(at=t,agl=agl,height=192,vy=-2,roll=0,yaw=0,east=0,north=0,map_dx=None,map_dy=None))
        frame(0,192)
        for i in range(1,5):frame(i*.05,31)
        self.assertIsNotNone(p.radar_since)
        frame(.27,168);self.assertIsNone(p.radar_since)
        for i in range(5):frame(.3+i*.1,31)
        with self.assertRaises(ValueError):frame(.81,31)
        p.radar_since=None;frame(.9,192);p.z=lambda pts:np.full(pts.shape[:2],160.)
        with self.assertRaises(ValueError):frame(.95,31)
        frame(1,84)
        with self.assertRaises(ValueError):frame(1.05,79)

    def test_cancel_wait_disarms_worker(self):
        p=object.__new__(AirportPilot);job=Mock();future=Mock()
        p.preflight_job=(job,future);p.cancel_preflight()
        job.cancelled.set.assert_called_once();future.cancel.assert_called_once()
        self.assertIsNone(p.preflight_job)

    def test_lost_target_before_roll_holds_on_ground(self):
        p=object.__new__(AirportPilot);p.previous=NS(at=50,map_key=((0,0),(1,1)));p.joy=Mock()
        p.stage='TO';p.phase='启动';p.bomb_target=NS(key='gone');p.manual_mouse=False
        p.raw=NS(objects=[]);p.dt=.05
        self.assertEqual(p.step(),(0.,0.,0.))
        self.assertEqual((p.stage,p.retry_at),(WAIT,80))
        p.joy.toggle_engine.assert_not_called();p.joy.throttle_stop.assert_called_once()

    def test_committed_return_never_resumes(self):
        for stage,drops,pending in [('EF',2,0),('EF',0,1),('减速圈',0,0),('FG',0,0),('final',0,0)]:
            p=object.__new__(AirportPilot);p.temporary_return=True
            p.stage=stage;p.drops=drops;p.pending_drops=pending
            p.awaiting_respawn=p.respawn_confirmed=False;p.raw=NS(objects=[])
            p.enemies=(((20000,0),(23200,0)),);p.last_position=(0,0)
            s=NS(east=0,north=0,at=40,agl=200,map_key=((0,0),(1,1)))
            with patch.object(p,'can_retarget') as check:
                p.refresh_mission(s);check.assert_not_called()
            self.assertTrue(p.return_only);self.assertFalse(p.temporary_return)

    def test_bc_height_rounds_up_from_cd_and_rejects_unknown(self):
        pilot=object.__new__(AirportPilot)
        for peak,extra in [(1533,0),(2069.2,400),(1805.81,100)]:
            pilot.z=lambda samples:np.full(samples.shape[:-1],peak)
            self.assertAlmostEqual(pilot.bc_height(np.zeros(2),0,1,2.75,1805.81),1805.81+extra)
        pilot.z=lambda samples:np.array([np.nan])
        self.assertTrue(np.isinf(pilot.bc_height(np.zeros(2),0,1,2.75,1805.81)))

    def test_failed_retarget_keeps_current_ab_and_throttles_retries(self):
        pilot=object.__new__(AirportPilot);pilot.segment_id=3;pilot.stage='AB'
        pilot.bomb_target=NS(key='old');pilot.mission={'airfields':[]};pilot.tr=None
        sample=NS(at=100.,tas=410.);target=NS(key='new')
        def prepare(trial,*args):
            trial.bomb_target=target
            raise ValueError('返航不可行')
        with patch.object(AirportPilot,'prepare_target',prepare),patch.object(AirportPilot,'reset_airports') as check:
            self.assertFalse(pilot.can_retarget(sample,target))
            self.assertFalse(pilot.can_retarget(sample,target))
            self.assertEqual(check.call_count,1)
            self.assertEqual((pilot.bomb_target.key,pilot.stage,pilot.segment_id),('old','AB',3))
            self.assertIsNone(pilot.pending_switch)

    def test_entry_points_are_separate(self):
        self.assertIs(AirApp.quick_controller,AirPilot)
        self.assertIs(AirportApp.quick_controller,AirportPilot)

    def test_red_fields_only(self):
        field=dict(type='airfield',sx=.1,sy=.2,ex=.3,ey=.2,color='#fa0C00')
        objects=[field,dict(field,color='#FF0000'),dict(field,color='#174DFF',sy=.8)]
        objects.append(dict(field,sx=.3,ex=.1))
        self.assertEqual(enemy_runways(objects,((0,0),(10000,10000))),(((1000.,8000.),(3000.,8000.)),))

    def test_carrier_never_enters_zone_memory(self):
        p=object.__new__(AirportPilot);s=NS(map_key=((0,0),(100000,100000)))
        deck=dict(type='airfield',color='#FA0C00',sx=.1,sy=.5,ex=.10302,ey=.5)
        for offset in (0,.01,.02):
            self.assertFalse(p.remember_runways(s,[dict(deck,sx=.1+offset,ex=.10302+offset)]))
        self.assertTrue(p.allowed((10000,50000)))
        land=dict(deck,sx=.5,ex=.532)
        self.assertEqual(len(p.remember_runways(s,[deck,land])),1)
        self.assertFalse(p.allowed((50000,59000)))
        self.assertTrue(p.allowed((50000,59001)))
        self.assertEqual(len(enemy_runways([dict(deck,ex=.105)],s.map_key)),1)

    def test_missing_enemy_runways_allow_route(self):
        pilot=object.__new__(AirportPilot)
        pilot.previous=NS(map_key=((0,0),(10000,10000)),east=0,north=0)
        pilot.raw=NS(objects=[dict(type='airfield',color='#174DFF',sx=.1,sy=.5,ex=.4,ey=.5)])
        pilot.reset_airports()
        self.assertTrue(pilot.allowed((0,0)))
        self.assertFalse(pilot.allowed((np.nan,0)))
        self.assertTrue(list(legs(pilot.enemies,np.zeros(2),0,np.array([0.,40000.]))))

    def test_runway_memory_scoped_to_load_not_spawn(self):
        p=object.__new__(AirportPilot);p.battle_key=('map',1)
        sample=NS(map_key=((-50000,-50000),(50000,50000)),east=0,north=0)
        field=dict(type='airfield',color='#FA0C00',sx=.1,sy=.5,ex=.13,ey=.5)
        self.assertEqual(len(p.remember_runways(sample,[field])),1)
        p.previous=sample;p.raw=NS(objects=[]);p.reset_airports()
        self.assertEqual(len(p.enemies),1)
        self.assertFalse(p.remember_runways(sample,[dict(field,sx=.13,ex=.1)]))
        p.battle_key=('map',2);p.reset_airports();self.assertFalse(p.enemies)

    def test_ignore_already_flown_part_and_check_return_circle(self):
        p=object.__new__(AirportPilot);p.stage='BC';p.bomb_target=object()
        p.outbound=NS(arc=np.array([[20000,0],[10000,0],[0,0]]));p.route_lines={};p.D=(25000,0)
        s=NS(east=19000,north=0);strip=[((0,0),(1000,0))]
        self.assertFalse(p.outbound_conflict(s,strip))
        p.back=NS(arc=[(25000,0),(26000,0)],side=0)
        p.preview_tail=((15000,0),(16000,0),(17000,0),(11500,0))
        self.assertTrue(p.return_conflict(s,strip,False))

    def test_all_target_checks_exclude_boundary(self):
        pilot=object.__new__(AirportPilot);pilot.enemies=(((0,0),(3200,0)),((30000,0),(33200,0)))
        targets=[NS(east=x,north=0) for x in (12199,12200,12201,21000)]
        with patch.object(AirPilot,'available_targets',return_value=targets):
            self.assertEqual(pilot.available_targets(None,[]),[targets[2]])
        self.assertFalse(pilot.allowed((1600,9000)))
        self.assertTrue(pilot.allowed((1600,9001)))
        self.assertFalse(pilot.allowed((-9000,0)))

    def test_segment_interior(self):
        strip=((-1600,0),(1600,0))
        self.assertEqual(clearance([strip],[(-12000,9000),(12000,9000)]),9000)
        self.assertEqual(clearance([strip],[(-12000,-12000),(12000,12000)]),0)
        self.assertEqual(clearance([strip],[(0,0),(0,0)]),0)
        self.assertEqual(clearance([strip],[(10600,-12000),(10600,12000)]),9000)
        self.assertEqual(clearance([strip],[(10600,0),(10600,0)]),9000)

    def test_oblique_capsule_matches_map(self):
        strip=((300,400),(3300,4400))
        self.assertTrue(same_runway(strip,strip[::-1]))
        self.assertFalse(same_runway(strip,((3300,400),(300,4400))))
        outline=capsule_outline(strip)
        self.assertEqual(outline[0],outline[-1])
        for point in outline:self.assertAlmostEqual(clearance([strip],[point]),9000)

    def test_no_direct_outbound_through_runway(self):
        # The 1601 target is outside, but its original direct approach crosses the capsule.
        from .airport_routes import candidates
        d=np.array([2309.,-45339.]);a=np.array([57492.,24681.9]);g=np.array([58151.75,25435.74])
        fields=[((9209,-38839),(12409,-38839))]
        self.assertGreater(clearance(fields,[d]),9000)
        self.assertFalse(list(candidates(fields,a,np.radians(221.192),d,g,np.radians(np.arange(0,360,5)))))

    def test_other_airport_blocks_return(self):
        start=np.array((0.,0.));end=np.array((0.,40000.))
        far=((20000,0),(23200,0));blocked=((0,40000),(3200,40000))
        self.assertTrue(list(legs([far],start,0,end)))
        self.assertFalse(list(legs([far,blocked],start,0,end)))

    def test_height_retry_does_not_change_cd(self):
        pilot=object.__new__(AirportPilot);pilot.arc_floor=195.33;pilot.enter=(0,0);pilot.hc=192.64
        with patch.object(pilot,'rope') as rope:
            pilot.entry_profile(None,pilot.hc)
            rope.assert_called_with(None,(0,0),200.,end_step_m=10.)
            self.assertEqual(pilot.hc,192.64)
            pilot.entry_profile(None,201.2)
            rope.assert_called_with(None,(0,0),201.2,end_step_m=10.)
