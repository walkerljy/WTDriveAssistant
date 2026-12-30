import json
import tempfile
import unittest
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import patch

from tools.compass.runway_heights import RunwayHeights
from .air_record import AirApp
from .field_journal import read_snapshots


class CatalogTests(unittest.TestCase):
    def setUp(self):
        tmp=tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.path=Path(tmp.name)/'catalog.json'
        self.store=RunwayHeights(self.path)
        self.bounds=((-5000,-5000),(5000,5000))
        self.blue=dict(type='airfield',color='#174DFF',sx=.1,sy=.5,ex=.4,ey=.5)
        self.red=dict(type='airfield',color='#fa0C00',sx=.7,sy=.3,ex=.7,ey=.6)

    def test_legacy_switch_and_duplicate(self):
        self.path.write_text(json.dumps({'map':[dict(center=[-2500,0],height=123)]}))
        fields=[self.blue,self.red,dict(self.red,sy=.6,ey=.3)]
        self.assertEqual(self.store.register('map',fields,self.bounds,(-3000,0)),'B')
        self.assertEqual(len(self.store.fields('map')),2)
        a,b=self.store.fields('map')
        self.assertEqual((a['height'],a['heading_deg'],b['height'],b['heading_deg']),(123,90,None,0))
        self.assertEqual(self.store.lookup('map',(2000,500),17),17)
        self.assertEqual(self.store.register('map',[dict(self.red,color='#174DFF'),
            dict(self.blue,color='#fa0C00')],self.bounds,(2000,0),'il_28_china'),'A')
        self.assertEqual([r['side'] for r in self.store.fields('map')],['B','A'])
        self.assertEqual(self.store.lookup('map',(-2500,0)),123)

    def test_stopped_only(self):
        self.assertEqual(self.store.register('map',[self.blue,self.red],self.bounds,(-3000,0),'il_28_china'),'B')
        args=('map',(2000,0),[((2000,2000),(2000,-1000))],0.)
        self.store.observe(*args,1)
        self.assertIsNone(self.store.lookup('map',(2000,500)))
        self.store.observe(*args,2)
        row=RunwayHeights(self.path).fields('map')[1]
        self.assertEqual((row['height'],row['side'],row['length_m']),(0,'A',3000))

    def test_airborne_unknown_and_conflict(self):
        self.assertIsNone(self.store.register('new',[self.blue,self.red],self.bounds))
        self.assertTrue(all(r['side'] is None for r in self.store.fields('new')))
        self.store.register('new',[self.blue,self.red],self.bounds,(-3000,0),'il_28_china')
        self.assertIsNone(self.store.register('new',[self.blue,dict(self.red,color='#174DFF')],self.bounds))
        self.assertEqual(self.store.values['new']['last_side_source'],'conflict')

    def test_live_snapshot(self):
        app=AirApp.__new__(AirApp);app.control=SimpleNamespace();app.snapshot_dir=self.path.parent;app._battle_snapshot_key=None
        app._battle_snapshot_path=None
        s=SimpleNamespace(east=-3000,north=0,model='il_28_china',map_key=self.bounds)
        with patch('src.flight_v2.air_record.runways',self.store),patch('src.flight_v2.air_record.is_airborne',return_value=False):
            app.record_fields('new',s,[self.blue,self.red])
        snapshot=json.loads(app.control.airfield_snapshot)
        self.assertEqual(len(snapshot['airfields']),2)
        self.assertEqual(snapshot['position'],[-3000,0])
        self.assertEqual(snapshot['spawn'],[-2500,0])
        self.assertEqual(app.control.player_side,'B')
        app._journal.close()
        self.assertEqual(len(list(read_snapshots(app._battle_snapshot_path))),1)
        self.assertFalse(self.store.path.exists())

    def test_same_battle_appends_but_new_battle_isolated(self):
        app=AirApp.__new__(AirApp);app.control=SimpleNamespace();app._battle_snapshot_path=None;app._battle_snapshot_key=None
        app.snapshot_dir=self.path.parent;app.compass=SimpleNamespace(level_log=SimpleNamespace(pid=4,load_offset=123))
        s=SimpleNamespace(east=-3000,north=0,model='il_28_china',map_key=self.bounds)
        with patch('src.flight_v2.air_record.runways',self.store),patch('src.flight_v2.air_record.is_airborne',return_value=False):
            app.record_fields('new',s,[self.blue,self.red],new_battle=True)
            first=app._battle_snapshot_path
            app.record_fields('new',s,[self.blue],new_battle=False)
            self.assertEqual(app._battle_snapshot_path,first)
            app.record_fields('new',s,[self.blue],changes_only=True)
            app.record_fields('new',s,[self.blue,self.red],changes_only=True)
            app.compass.level_log.load_offset=456
            app.record_fields('new',s,[self.blue])
        self.assertNotEqual(app._battle_snapshot_path,first)
        app._journal.close()
        self.assertEqual(len(list(read_snapshots(first))),3)
