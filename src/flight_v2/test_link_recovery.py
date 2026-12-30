import unittest
from dataclasses import replace
from types import SimpleNamespace as NS
from unittest.mock import Mock, patch

from .airport_flight import AirportPilot, AirportApp
from . import runtime
from .preferences import DEFAULT_HOTKEYS
from .air_record import AirApp, AirPilot
from .link_recovery import LinkRecovery
from .battle_join import BattleJoin
from .lobby import ARENA, ROOM, REWARD, RESULT, SPAWN
from .telemetry import Sample


class RecoveryTests(unittest.TestCase):
    def setUp(self):
        self.app=app=LinkRecovery()
        app.args=NS(observe=False,log=None)
        app.area=(11,0,0,1920,1200);app.game_hwnd=22;app.sequence=1
        app.link_event=Mock();app.drop_outputs=Mock();app.battle_join=BattleJoin()
        self.sample=Sample(10.,'il_28_china',0,0,0,600,600,200,0,0,('map',),150,0,0,vy=0)
        self.raw=NS(objects=[],state={'RPM 1':3000,'RPM 2':3000,'throttle 1, %':90})
        app.control=NS(engaged=True,awaiting_respawn=False,respawn_confirmed=False,manual_mouse=False,
                       previous=self.sample,stage='AB',inhibit=lambda s:None,stationary_allowed=lambda s:False,
                       reset=Mock(),pending_drops=1)
        for name in ('time.monotonic','request_focus','alert','win32gui.GetForegroundWindow'):
            p=patch('src.flight_v2.link_recovery.'+name);setattr(self,name.split('.')[-1],p.start());self.addCleanup(p.stop)
        self.GetForegroundWindow.return_value=22

    def tick(self,t,seq,focus=True,valid=True,keys=(),**kwargs):
        self.monotonic.return_value=t
        s=replace(self.sample,at=t,north=(t-10)*160,**kwargs) if valid else None
        return self.app.recovery_hold(self.app.area if focus else None,set(keys),(seq,11,s,self.raw))

    def test_slow_frame_processing_enters_hold_not_reset(self):
        app=self.app
        self.assertTrue(app.late_frame(10.28,'接收后',set()))
        app.drop_outputs.assert_called_once()
        self.assertTrue(self.tick(10.32,2))
        self.assertFalse(self.tick(10.37,3))
        app.control.reset.assert_not_called()
        self.assertEqual(app.control.stage,'AB')

    def test_recovery_jump_discards_pair_not_flight(self):
        self.assertTrue(self.tick(10.05,2,valid=False))
        self.assertTrue(self.tick(10.15,3))
        self.assertTrue(self.tick(10.2,4,east=75))
        self.assertTrue(self.tick(10.25,5))
        self.assertFalse(self.tick(10.30,6))
        self.app.control.reset.assert_not_called()
        self.assertEqual(self.app.control.previous.at,10.25)

    def test_spike_then_stable_telemetry(self):
        self.assertTrue(self.tick(10.05,2,roll=1.5))
        self.assertTrue(self.tick(10.10,3,east=2000))
        self.assertTrue(self.tick(10.15,4))
        self.assertFalse(self.tick(10.20,5))
        self.app.control.reset.assert_not_called()

    def interrupted_return(self):
        app=self.armed_app();app.always_lobby=True;app.joystick=Mock()
        app.compass=NS(level_log=NS(pid=11,load_offset=400,current_level=lambda _: 'air_denmark'))
        c=app.control;c.stage='EF';c.drops=2;c.bay=True;c.pending_drops=0
        c.landing_committed=c.return_only=c.temporary_return=False
        c.rw=NS(east=100,north=200);c.battle_key=('air_denmark',self.sample.map_key,(11,400))
        self.assertTrue(self.tick(10.05,2,valid=False));self.assertTrue(self.tick(12.06,3,valid=False))
        c.engaged=False;c.dt=.05;c.reason='就绪';c.raw=self.raw
        c.previous=replace(self.sample,at=12.3,north=365);self.monotonic.return_value=12.3
        return app

    def test_rejoin_after_timeout_preserves_return_and_original_field(self):
        app=self.interrupted_return();c=app.control
        self.assertTrue(app.auto_engage());c.engaged=True
        with patch.object(app,'_start',return_value=True) as start:
            app.on_engaged();start.assert_called_once_with(register=True)
        self.assertTrue(c.return_only and c.landing_committed);self.assertEqual(c.drops,2)
        self.assertEqual(c.resume_runway,(100,200));self.assertIsNone(app.rejoin)

    def test_rejoin_waits_and_rejects_new_load(self):
        app=self.interrupted_return();c=app.control
        c.previous=replace(c.previous,agl=50);self.assertFalse(app.auto_engage())
        c.previous=replace(c.previous,agl=150);self.assertFalse(app.auto_engage())
        self.monotonic.return_value=12.81;c.previous=replace(c.previous,at=12.81)
        app.compass.level_log.load_offset=401
        self.assertFalse(app.auto_engage());self.assertIsNone(app.rejoin)

    def test_manual_keys_cancel_rejoin(self):
        app=self.interrupted_return();job=app.rejoin
        for key in ('release','escape','quit'):
            app.rejoin=job;app.before_engagement(app.area,{key});self.assertIsNone(app.rejoin)

    def test_rejoin_cancelled_on_window_change_ground_or_spawn(self):
        app=self.interrupted_return();job=app.rejoin;c=app.control
        self.assertFalse(app.rejoin_ready(33));self.assertIsNone(app.rejoin)
        app.rejoin=job;c.previous=replace(c.previous,agl=2)
        self.assertFalse(app.rejoin_ready(22));self.assertIsNone(app.rejoin)
        app.rejoin=job;app.battle_join.cancel();app.lobby.last_action=SPAWN
        app.lobby.poll.return_value=True
        self.assertFalse(app.auto_engage());self.assertIsNone(app.rejoin)
        self.assertEqual(app.battle_join.attempts,1)

    def test_rejoin_does_not_use_mouse_when_preflight_fails(self):
        app=self.interrupted_return();c=app.control;c.release=Mock()
        with patch.object(app,'_start',return_value=False),patch.object(app,'_mouse_enter') as mouse:
            app.on_engaged();mouse.assert_not_called();c.release.assert_called_once()
        self.assertAlmostEqual(app.rejoin.due,12.8)

    def test_focus_recovers_two_fresh_frames(self):
        self.assertTrue(self.tick(10.05,2,False))
        self.request_focus.assert_called_once_with(22,11)
        self.app.drop_outputs.assert_called_once();self.assertEqual(self.app.control.pending_drops,0)
        self.assertTrue(self.tick(10.6,3));self.assertFalse(self.tick(10.65,4))
        self.assertEqual(self.app.control.previous.at,10.6)
        self.assertEqual(self.app.control.stage,'AB');self.app.control.reset.assert_not_called();self.alert.assert_not_called()

    def test_runtime_holds_then_sends_once(self):
        app=object.__new__(AirportApp);app.__dict__.update(vars(self.app))
        app.hotkeys=DEFAULT_HOTKEYS.copy();app.keys=set();app.args.on_sample=None
        app.root=Mock();app.joystick=Mock();app.tracker=Mock();app.draw=Mock()
        app.mouse_filter=Mock();app.mouse_filter.poll.return_value=(False,False)
        app.mouse_filter.take.return_value=(0,0);app.update_target=Mock()
        app.receive_frame=Mock();app.last_status='就绪';app.feed=NS()
        del app.drop_outputs
        c=app.control;c.reason='就绪';c.fallback=None;c.ingest=Mock();c.watchdog=Mock()
        c.step=Mock(return_value=(0.1,0.2,0.3));c.feedback=Mock()
        def ingest(s,now):
            c.dt=s.at-c.previous.at;c.previous=s
        c.ingest.side_effect=ingest
        with patch.object(runtime,'client_area',return_value=None) as area,patch.object(runtime.ctypes.windll,'user32') as user:
            user.GetAsyncKeyState.return_value=0
            for seq,t in enumerate((10.05,10.6,10.65),2):
                self.monotonic.return_value=t
                app.feed.latest=(seq,11,replace(self.sample,at=t,north=(t-10)*160),self.raw)
                if seq>2:area.return_value=app.area
                app.tick()
                if seq<4:app.joystick.send.assert_not_called()
            app.joystick.neutral.assert_called_once();app.joystick.send.assert_called_once_with(c.step.return_value)
            c.ingest.assert_called_once();self.assertAlmostEqual(c.dt,.05);self.assertEqual(app.sequence,4)

    def test_focus_denied_times_out_once(self):
        for n in range(5):self.assertTrue(self.tick(10+n*.5,n+2,False))
        self.assertEqual(self.request_focus.call_count,4)
        self.alert.assert_called_once();self.app.control.reset.assert_called_once()

    def armed_app(self):
        app=object.__new__(AirportApp);app.__dict__.update(vars(self.app))
        app.battle_join=BattleJoin();app.battle_join.arm(app.area);app.keys=set()
        app.lobby=Mock();app.lobby.poll.return_value=False
        app.control.reason='遥测无效或超时';app.control._objects=Mock(return_value=[])
        self.app=app
        return app

    def test_timeout_retries_join_until_runway_ready(self):
        app=self.armed_app();c=app.control
        self.assertTrue(self.tick(10.1,2,valid=False))
        self.assertTrue(self.tick(12.2,3,valid=False))
        self.alert.assert_called_once();c.reset.assert_called_once()
        c.engaged=False;c.previous=None
        self.assertIn('每 10 秒',app.mode_status())
        with patch('src.flight_v2.battle_join.try_join',return_value=True) as click:
            self.assertFalse(app.auto_engage())
            self.monotonic.return_value=22.1;self.assertFalse(app.auto_engage());click.assert_not_called()
            self.monotonic.return_value=22.3;self.assertFalse(app.auto_engage());click.assert_called_once_with(app.area)
            self.monotonic.return_value=32.4;self.assertFalse(app.auto_engage());self.assertEqual(click.call_count,2)
            c.reason='就绪';c.previous=replace(self.sample,ias=0,agl=2,gear=100)
            with patch('src.flight_v2.air_record.runway_at_start',return_value=object()):
                self.assertFalse(app.auto_engage())
                self.monotonic.return_value=42.5;self.assertTrue(app.auto_engage())
                self.assertEqual(click.call_count,2)

    def test_direct_spawn_click_starts_wait_once(self):
        app=self.armed_app();app.control.engaged=False;app.battle_join.cancel()
        app.lobby.last_action=SPAWN;app.lobby.poll.return_value=True
        self.monotonic.return_value=1;self.assertFalse(app.auto_engage())
        self.assertEqual((app.battle_join.attempts,app.battle_join.resume_at),(1,11))
        app.lobby.poll.return_value=False;self.assertFalse(app.auto_engage())
        app.lobby.poll.assert_called_with(app.area,22,spawn=False)

    def test_arena_to_spawn_without_f8(self):
        app=self.armed_app();c=app.control;c.engaged=False;c.reason='遥测未就绪';c.previous=None
        app.battle_join.cancel();app.game_hwnd=None
        app.lobby.last_action=ARENA;app.lobby.poll.return_value=True
        with patch('src.flight_v2.battle_join.try_join',return_value=True) as click:
            self.monotonic.return_value=1;self.assertFalse(app.auto_engage())
            self.assertEqual(app.game_hwnd,22);self.assertTrue(app.battle_join.from_arena)
            app.lobby.poll.return_value=False
            self.monotonic.return_value=10.9;self.assertFalse(app.auto_engage());click.assert_not_called()
            self.monotonic.return_value=11;self.assertFalse(app.auto_engage());click.assert_called_once_with(app.area)
            c.reason='就绪';c.previous=replace(self.sample,ias=0,agl=2,gear=100)
            with patch('src.flight_v2.air_record.runway_at_start',return_value=object()) as runway:
                self.monotonic.return_value=20.9;self.assertFalse(app.auto_engage())
                self.monotonic.return_value=21;runway.return_value=None;click.return_value=False
                self.assertFalse(app.auto_engage());runway.return_value=object()
                self.assertTrue(app.auto_engage())

    def test_only_successful_join_click_arms_loop(self):
        app=self.armed_app();app.control.engaged=False;app.battle_join.cancel()
        for action,success in ((REWARD,True),(RESULT,True),(ARENA,False),(ROOM,False)):
            app.lobby.last_action=action;app.lobby.poll.return_value=success
            self.assertFalse(app.auto_engage());self.assertIsNone(app.battle_join.area)
        app.lobby.last_action=ROOM;app.lobby.poll.return_value=True
        self.assertFalse(app.auto_engage());self.assertEqual(app.battle_join.area,app.area)

    def test_reward_handled_without_join_in_same_tick(self):
        app=self.armed_app();app.control.engaged=False;app.lobby.poll.return_value=True
        with patch.object(app.battle_join,'poll') as poll:
            self.assertFalse(app.auto_engage());poll.assert_not_called()
            app.lobby.poll.assert_called_once_with(app.area,22,spawn=False)
            app.join_paused=True;self.assertFalse(app.auto_engage())
            self.assertEqual(app.lobby.poll.call_count,1)

    def test_lobby_before_first_f8_independent_of_telemetry(self):
        app=self.armed_app();app.battle_join.cancel();app.game_hwnd=None
        app.control.engaged=False
        with patch.object(app.battle_join,'poll') as join:
            for reason in ('遥测未就绪','就绪','等待完整飞行遥测','缺少发动机遥测'):
                app.control.reason=reason
                self.assertFalse(app.auto_engage())
                app.lobby.poll.assert_called_once_with(app.area,22,spawn=True)
                app.lobby.poll.reset_mock()
            join.assert_not_called()
            self.assertIsNone(app.battle_join.area)

    def test_lobby_standby_guards_and_pause(self):
        app=self.armed_app();app.battle_join.cancel();app.control.engaged=False
        area=app.area;app.area=None;app.auto_engage();app.area=area
        app.args.observe=True;app.auto_engage();app.args.observe=False
        app.control.engaged=True;app.auto_engage();app.control.engaged=False
        app.before_engagement(area,{'escape'});app.auto_engage()
        app.lobby.poll.assert_not_called()
        app.before_engagement(area,{'release'});app.auto_engage()
        app.lobby.poll.assert_called_once_with(area,22,spawn=True)

    def test_same_window_only_and_manual_cancel(self):
        app=self.armed_app();area=app.area;app.control.engaged=False
        app.before_engagement(None,set());app.area=None
        self.assertFalse(app.auto_engage());self.assertEqual(app.battle_join.area,area)
        app.area=area;app.before_engagement(area,set());self.assertEqual(app.battle_join.area,area)
        for key in ('escape','quit'):
            app.battle_join.arm(area);app.before_engagement(area,{key});self.assertIsNone(app.battle_join.area)
        app.battle_join.arm(area);self.GetForegroundWindow.return_value=33
        app.before_engagement(area,set());self.assertIsNone(app.battle_join.area)

    def test_auto_fallback_retries_only_mode_one_and_fresh_frames(self):
        app=self.armed_app();c=app.control;c.dt=.05;c.raw=self.raw;c.fallback='预检失败'
        with patch.object(AirApp,'_automatic_mouse_fallback'):
            app._automatic_mouse_fallback();self.assertIsNone(app.retry_auto)
            app.always_lobby=True;app._automatic_mouse_fallback()
        c.manual_mouse=True;c.fallback=None
        with patch.object(app,'_mouse_resume_auto',side_effect=[False,True]) as resume:
            for t,n in [(10.49,0),(10.5,1),(10.99,1),(11,2)]:
                self.monotonic.return_value=t;c.previous=replace(self.sample,at=t)
                app.handle_mode_keys(set());self.assertEqual(resume.call_count,n)
            self.assertIsNone(app.retry_auto)

    def test_retry_cancelled_by_f9_or_map_change(self):
        app=self.armed_app();app.always_lobby=True;c=app.control;c.manual_mouse=True
        with patch.object(app,'_mouse_resume_auto') as resume:
            for key,pressed in [(self.sample.map_key,{'release'}),(('other',),set())]:
                app.retry_auto=(10,key,self.sample.model,22,None);app.handle_mode_keys(pressed)
                self.assertIsNone(app.retry_auto);resume.assert_not_called()

    def test_lobby_mode_menu(self):
        for key,expected in [('1','always'),('','always'),('2','pausable')]:
            with patch('builtins.input',return_value=key):
                self.assertEqual(AirportApp.choose_lobby_mode('choose',DEFAULT_HOTKEYS),expected)

    def test_always_lobby_survives_mouse_release_escape_and_f9(self):
        app=self.armed_app();app.always_lobby=True;c=app.control
        c.manual_mouse=True;c.branch='鼠标指向';c.fallback=None
        app.handle_mode_keys(set());self.assertFalse(app.join_paused)
        c.engaged=False;app.before_engagement(app.area,{'escape'})
        self.assertIsNone(app.battle_join.area)
        app.before_engagement(app.area,{'release'});self.assertFalse(app.join_paused)
        self.assertIn('始终循环',app.mode_status());app.auto_engage()
        app.lobby.poll.assert_called_once_with(app.area,22,spawn=True)

    def test_always_lobby_f9_during_recovery(self):
        app=self.armed_app();app.always_lobby=True
        self.assertTrue(self.tick(10.1,2,valid=False))
        self.assertTrue(self.tick(10.2,3,valid=False,keys=['release']))
        self.assertFalse(app.join_paused);app.control.reset.assert_called_once()

    def test_f9_pauses_then_resumes_armed_loop(self):
        app=self.armed_app();c=app.control;c.branch='AB';c.fallback=None
        for manual in (True,False):
            app.before_engagement(app.area,{'release'})
            with patch.object(app,'_mouse_enter' if manual else '_mouse_resume_auto',
                              side_effect=lambda:setattr(c,'manual_mouse',manual)):
                app.handle_mode_keys({'release'})
            self.assertEqual(app.join_paused,manual);self.assertEqual(app.battle_join.area,app.area)
        c.engaged=False;app.before_engagement(app.area,{'release'})
        self.assertTrue(app.join_paused);self.assertFalse(app.auto_engage())
        app.before_engagement(app.area,{'release'});self.assertFalse(app.join_paused)

    def test_f9_during_hold_pauses_without_disarming(self):
        app=self.armed_app()
        self.assertTrue(self.tick(10.1,2,valid=False))
        self.assertTrue(self.tick(10.2,3,valid=False,keys=['release']))
        self.assertTrue(app.join_paused)
        self.assertEqual(app.battle_join.area,app.area)
        self.alert.assert_not_called()

    def test_invalid_telemetry_does_not_steal_focus(self):
        self.assertTrue(self.tick(10.1,2,valid=False))
        self.assertTrue(self.tick(10.2,3));self.assertFalse(self.tick(10.25,4))
        self.request_focus.assert_not_called();self.alert.assert_not_called()

    def test_timeout_not_extended_by_flicker(self):
        self.assertTrue(self.tick(10.5,1));self.assertTrue(self.tick(11.9,2))
        self.assertTrue(self.tick(12.1,3,False));self.assertTrue(self.tick(12.5,4))
        self.alert.assert_called_once();self.app.control.reset.assert_called_once()

    def test_abort_and_map_change(self):
        self.assertTrue(self.tick(10.1,2,False));self.assertTrue(self.tick(10.2,3,False,keys=['escape']))
        self.alert.assert_not_called();self.app.control.reset.assert_called_once()
        self.assertTrue(self.tick(10.3,4,map_key=('other',)));self.alert.assert_called_once()

    def test_mouse_return_lock(self):
        for stage,drops,locked in [('DE',0,False),('EF',0,False),('EF',1,True),('减速圈',0,True),('FG',0,True),('final',0,True)]:
            c=object.__new__(AirportPilot);c.stage=stage;c.drops=drops;c.pending_drops=0;c.return_only=True
            with patch.object(AirPilot,'enter_mouse_control'):c.enter_mouse_control()
            self.assertEqual(c.return_only,locked)

    def test_selection_uses_current_heading(self):
        c=object.__new__(AirportPilot);c.return_only=False
        front=NS(east=0,north=10000,distance=10000,key='front')
        side=NS(east=8000,north=0,distance=8000,key='side')
        with patch.object(c,'reset_airports'),patch.object(c,'_objects',return_value=[]), \
             patch.object(c,'available_targets',return_value=[side,front]),patch.object(c,'prepare_target') as select:
            c.prepare(self.sample,[],None)
            select.assert_called_once_with(self.sample,[],None,front)
