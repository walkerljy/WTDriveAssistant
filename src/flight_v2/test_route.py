import copy
import json
import math
import tempfile
import threading
import unittest
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock, patch

import requests

from .planner_server import Handler, Planner, ThreadingHTTPServer
from .route import World, compile_plan, defaults, offsets, turn_lead
from .route_flight import RoutePilot, runway


class RouteTests(unittest.TestCase):
    def setUp(self):
        self.grid=SimpleNamespace(surface_at=lambda pos,bounds: 50)
        self.world=World('test',[[-32768,-32768],[32768,32768]],self.grid,
                         [[[.5,.5],[.5,.45]]],[],'il_28_china',1980)
        self.plan=defaults(self.world)
        self.pilot=RoutePilot({})
        self.pilot.mission=self.compile()
        self.pilot.index=1
        self.pilot.jet=True
        self.pilot.joy=Mock()
        self.pilot.bay=None

    def compile(self):
        return dict(compile_plan(self.world,self.plan),plan=self.plan,key=self.world.key,revision=1)

    def test_default_and_reverse(self):
        self.plan['points'][-1].update(lateral=0,longitudinal=0)
        self.assertEqual([(p['power'],p['value']) for p in self.plan['points']],
                         [('throttle',96)]*4+[('speed',260),('speed',225)])
        item=self.compile()
        self.assertFalse(item['issues'])
        self.assertAlmostEqual(item['segments'][-1]['path'][0][2],50+7780*math.tan(math.radians(3.15)))
        self.plan['reverseArrival']=True
        self.assertAlmostEqual(runway(item['key'],self.plan,True,50).heading,math.pi)
        self.assertAlmostEqual(self.compile()['segments'][-1]['path'][-1][1],3276.8-280)

    def test_landing_offsets(self):
        item=self.compile()
        left=item['landing']['left']
        along=item['landing']['touchdown']
        self.assertTrue(0<abs(left)<=4 and 0<abs(along-280)<=80)
        for reverse in (False,True):
            self.plan['reverseArrival']=reverse
            route=self.compile()
            self.assertEqual(route['landing'],item['landing'])
            strip=runway(item['key'],self.plan,True,50)
            path=route['segments'][-1]['path']
            for point,x in [(path[0],-7500),(path[-1],along)]:
                e,n,h=point[:3]
                actual=strip.position(SimpleNamespace(east=e,north=n,height=h))
                self.assertAlmostEqual(actual[0],x)
                self.assertAlmostEqual(actual[1],left)
                self.assertAlmostEqual(actual[2],(along-x)*math.tan(math.radians(3.15)))
        self.plan['seed']+=1
        self.assertNotEqual(self.compile()['landing'],item['landing'])

    def test_offsets_and_agl(self):
        point=self.plan['points'][2]
        point.update(mode='agl',height=350,lateral=200,vertical=40)
        a=self.compile()['segments'][2]['path']
        self.assertEqual(a,self.compile()['segments'][2]['path'])
        self.plan['seed']+=1
        b=self.compile()['segments'][2]['path']
        self.assertNotEqual(a[len(a)//2][:3],b[len(b)//2][:3])
        self.assertEqual(a[-1][:3],b[-1][:3])
        self.assertAlmostEqual(a[-1][2]-a[-1][3],350)

    def test_risks_and_engine_conflict(self):
        self.plan['fuel']=1
        self.plan['points'][1].update(height=0,power='throttle',value=10)
        self.plan['points'][2].update(height=5000)
        self.plan['points'][3].update(power='speed',value=900)
        tags={a['tag'] for a in self.compile()['issues']}
        self.assertTrue({'撞地','燃油','动力','爬升','转弯'}<=tags)
        self.plan['bayButton']=3
        with self.assertRaises(ValueError): self.compile()

    def test_random_spacing(self):
        n=self.plan['points'][2]
        n.update(lateral=30,vertical=10,spacing=750)
        points=offsets(n,3200,9)
        self.assertEqual([p[0] for p in points],[0,750,1500,2250,3200])
        self.assertEqual(points[0][1:],(0,0))
        self.assertEqual(points[-1][1:],(0,0))
        self.assertEqual(len({p[1] for p in points[1:-1]}),3)
        self.assertTrue(all(abs(x)<=30 and abs(z)<=10 for _,x,z in points))
        a=self.compile()['segments'][2]['path']
        n['spacing']=1000
        b=self.compile()['segments'][2]['path']
        self.assertNotEqual(a,b)
        del n['spacing']
        self.assertEqual(b,self.compile()['segments'][2]['path'])
        n['spacing']=0
        with self.assertRaises(ValueError): self.compile()

    def test_turn_and_approach_limits(self):
        legs=self.compile()['segments']
        self.assertLess(turn_lead(math.pi/2,120,52),turn_lead(math.pi/2,120,32))
        self.assertGreater(turn_lead(math.pi/2,150,52),turn_lead(math.pi/2,120,52))
        self.assertEqual(legs[-3]['exitLimit'],260)
        self.assertGreater(legs[1]['brakeLead'],0)
        self.assertGreater(legs[1]['exitLimit'],legs[-3]['exitLimit'])

    def test_update_prefix(self):
        new=copy.deepcopy(self.pilot.mission)
        new['plan']['points'][1]['height']+=50
        self.pilot.apply_update(new)
        self.assertIsNot(self.pilot.mission,new)
        new=copy.deepcopy(self.pilot.mission)
        new['plan']['points'][2]['height']+=50
        self.pilot.apply_update(new)
        self.assertIs(self.pilot.mission,new)

    def test_bay_and_single_release(self):
        p=self.pilot
        self.plan['points'][1]['kind']='bomb'
        p.mission=self.compile()
        p.strip=runway(p.mission['key'],self.plan,False,50)
        s=SimpleNamespace(at=1,ias=360,tas=360,gear=0,flaps=0,vy=0,height=400,yaw=0)
        s.model='il_28_china'
        s.map_dx,s.map_dy,s.agl=0,-1,350
        p.previous=s
        p.start(p.joy)
        p.index=1
        p.phase='航路'
        for t,dist in [(1,1250),(2,1150),(5,845),(5.1,835),(7,645)]:
            s.at=t
            s.east,n=p.mission['segments'][1]['path'][-1][:2]
            s.north=n-dist
            p.guide(s,*p.strip.position(s))
        self.assertEqual(p.index,2)
        self.assertEqual([c[0] for c in p.joy.method_calls if c[0] in ('toggle_bay','drop_bomb_series')],
                         ['toggle_bay','drop_bomb_series'])
        self.assertFalse(p.pass_bomb(s,(s.east,s.north)))
        s.agl=None
        self.assertFalse(p.pass_bomb(s,(s.east,s.north+845)))
        s.agl=350
        self.assertTrue(p.pass_bomb(s,(s.east,s.north+845)))
        p.joy.toggle_bay.assert_called_once()
        p.joy.toggle_bay.assert_called_with(11)

    def test_double_release_after_advancing(self):
        p=self.pilot
        n=self.plan['points'][1]
        n.update(kind='bomb',multiplier=3)
        with self.assertRaises(ValueError): self.compile()
        n['multiplier']=2
        p.mission=self.compile()
        p.strip=runway(p.mission['key'],self.plan,False,50)
        s=SimpleNamespace(at=1,ias=360,tas=360,gear=0,flaps=0,vy=0,height=400,yaw=0,
                          model='il_28_china',map_dx=0,map_dy=-1,agl=350)
        p.previous=s
        p.start(p.joy)
        p.index=1
        p.phase='航路'
        p.bay=-5
        s.east,north=p.mission['segments'][1]['path'][-1][:2]
        s.north=north-845
        p.guide(s,*p.strip.position(s))
        self.assertEqual((p.index,p.drops),(2,1))
        with patch.object(p,'refresh'),patch('src.flight_v2.autopilot.Autopilot.step',return_value=(0,0,0)):
            for s.at,count in [(1.08,1),(1.18,2),(1.3,2)]:
                p.step()
                self.assertEqual(p.joy.drop_bomb_series.call_count,count)
        self.assertEqual(p.drops,2)

    def test_api_conflict_and_preview(self):
        with tempfile.TemporaryDirectory(dir=Path.cwd()) as folder, ThreadingHTTPServer(('127.0.0.1',0),Handler) as server:
            p=server.planner=Planner.__new__(Planner)
            p.world=self.world
            p.path=Path(folder)/'active.json'
            p.publish(self.plan)
            threading.Thread(target=server.serve_forever,daemon=True).start()
            url=f'http://127.0.0.1:{server.server_port}/api/'
            with requests.Session() as s:
                s.trust_env=False
                body=s.get(url+'plan').json()
                body['plan']['seed']=100
                self.assertEqual(s.post(url+'check',json=body).status_code,200)
                self.assertEqual(p.active['plan']['seed'],7)
                self.assertEqual(s.put(url+'route',json=body).status_code,200)
                self.assertEqual(json.loads(p.path.read_text(encoding='utf8'))['plan']['seed'],100)
                self.assertEqual(s.put(url+'route',json=body).status_code,409)
                self.assertEqual(s.post(url+'route',json=body,headers={'Origin':'https://example.org'}).status_code,403)
            server.shutdown()

