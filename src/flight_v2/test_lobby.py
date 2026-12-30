import unittest
from unittest.mock import patch,call
from PIL import Image
from . import lobby,battle_join


class RewardTests(unittest.TestCase):
    def test_too_few_players_goes_directly_to_back_then_yes(self):
        frame=Image.new('RGB',(1920,1200),'#15191d')
        for name,xy in [('title',(97,91)),('too_few',(1543,127)),('back',(134,957))]:
            frame.paste(Image.fromarray(lobby.template('room_'+name)),xy)
        self.assertEqual(lobby.identify(frame),(lobby.TEAM_BACK,(160,970)))
        loop=lobby.Lobby()
        with patch.object(lobby,'click_once',return_value=lobby.TEAM_BACK):
            self.assertTrue(loop.poll((11,),22))
            self.assertEqual(loop.pending_back[3],lobby.TEAM_LEAVE)
        frame.paste('black',(1543,127,1818,154))
        self.assertIsNone(lobby.identify(frame))

    def test_room_list_close_regardless_of_availability(self):
        for shift,warning_x in [(-12,1647),(0,1450)]:
            frame=Image.new('RGB',(1920,1200),'#15191d');boxes=[]
            for name,x,y in [('title',112,110),('close',1782,111),('unavailable',warning_x,886),('list',357,933)]:
                ref=Image.fromarray(lobby.template('arena_panel_'+name));y+=shift
                frame.paste(ref,(x,y));boxes.append((x,y,x+ref.width,y+ref.height))
            self.assertEqual(lobby.identify(frame),(lobby.PANEL_CLOSE,(1796,125+shift)))
            self.assertIsNone(lobby.identify(frame,arena=False))
            frame.paste('black',boxes[2])
            self.assertEqual(lobby.identify(frame),(lobby.PANEL_CLOSE,(1796,125+shift)))
            for box in (boxes[0],boxes[1],boxes[3]):
                other=frame.copy();other.paste('black',box)
                self.assertIsNone(lobby.find_room_list_close(other))

    def test_team_error_then_back_then_leave(self):
        error=Image.new('RGB',(1920,1200),'#121212');room=error.copy()
        leave=error.copy()
        for frame,name,xy in [(error,'team_error',(717,553)),(error,'team_ok',(934,617)),
                              (leave,'team_leave',(888,553)),(leave,'team_yes',(871,617)),(leave,'team_no',(1020,617)),
                              (room,'title',(97,91)),(room,'mode',(1050,134)),(room,'back',(134,957))]:
            with Image.open(lobby.Path(lobby.__file__).with_name(f'room_{name}_zh.png')) as ref:
                frame.paste(ref,xy)
        wrong=error.copy();wrong.paste('black',(717,553,1195,581))
        self.assertIsNone(lobby.identify(wrong));self.assertIsNone(lobby.identify(room))
        self.assertIsNone(lobby.identify(leave))
        for box in [(888,553,1032,581),(871,617,901,641),(1020,617,1050,641)]:
            other=leave.copy();other.paste('black',box)
            self.assertIsNone(lobby.identify(other,leave_only=True))
        area=(11,0,0,1920,1200);loop=lobby.Lobby();sent=[]
        def send(area,hwnd,point,label,verify):
            if not verify():return False
            sent.append((label,point));return True
        with (patch('src.flight_v2.runtime.client_area',return_value=area),
              patch('win32gui.GetForegroundWindow',return_value=22),
              patch.object(lobby.ImageGrab,'grab',side_effect=[error,error,error,room,room,leave,leave]),
              patch.object(lobby,'system_click',side_effect=send),patch.object(lobby.time,'monotonic') as clock):
            clock.return_value=1;self.assertTrue(loop.poll(area,22))
            clock.return_value=1.5;self.assertFalse(loop.poll(area,22))
            clock.return_value=3.5;self.assertTrue(loop.poll(area,22))
            clock.return_value=4;self.assertTrue(loop.poll(area,22))
            self.assertEqual(sent,[(lobby.TEAM_ERROR,(960,629)),(lobby.TEAM_BACK,(160,970)),(lobby.TEAM_LEAVE,(886,629))])
            self.assertIsNone(loop.pending_back)

    def test_cancel_pending_back(self):
        for hwnd,now in [(33,2),(22,14)]:
            loop=lobby.Lobby()
            with patch.object(lobby,'click_once',return_value=lobby.TEAM_ERROR) as click,patch.object(lobby.time,'monotonic') as clock:
                clock.return_value=1;self.assertTrue(loop.poll((11,),22))
                clock.return_value=now;self.assertFalse(loop.poll((11,),hwnd))
                click.assert_called_once();self.assertIsNone(loop.pending_back)

    def test_countdown_returns_instead_of_ready(self):
        frame=Image.new('RGB',(1920,1200),'#15191d')
        frame.paste('#bd5024',(1688,955,1832,986))
        boxes=[]
        for name,x,y in [('title',97,91),('countdown',977,134),('ready',1734,957),('back',134,957)]:
            with Image.open(lobby.Path(lobby.__file__).with_name(f'room_{name}_zh.png')) as ref:
                frame.paste(ref,(x,y));boxes.append((x,y,x+ref.width,y+ref.height))
        self.assertIsNone(lobby.identify(frame))
        with patch.object(lobby,'COUNTDOWN_ENABLED',True):
            self.assertEqual(lobby.identify(frame),(lobby.COUNTDOWN,(160,970)))
        self.assertIsNone(lobby.identify(frame,arena=False))
        for box in boxes:
            other=frame.copy();other.paste('black',box)
            self.assertIsNone(lobby.find_countdown_back(other))
        frame.paste('#98ffb1',(977,144,1113,160))
        self.assertEqual(lobby.find_countdown_back(frame),(160,970))

    def test_room_requires_running_battle_and_enabled_join(self):
        frame=Image.new('RGB',(1920,1200),'#15191d')
        frame.paste('#bd5024',(1688,955,1832,986))
        for name,xy in [('title',(97,91)),('mode',(1050,134)),('join',(1706,957))]:
            with Image.open(lobby.Path(lobby.__file__).with_name(f'room_{name}_zh.png')) as ref:
                frame.paste(ref,xy)
        self.assertEqual(lobby.identify(frame),(lobby.ROOM,(1760,970)))
        covered=frame.copy();covered.paste('#98ffb1',(1050,144,1284,160))
        self.assertEqual(lobby.identify(covered),(lobby.ROOM,(1760,970)))
        for band in [(1050,134,1284,144),(1050,160,1284,173)]:
            missing=covered.copy();missing.paste('black',band)
            self.assertIsNone(lobby.find_room(missing))
        self.assertIsNone(lobby.identify(frame,arena=False))
        self.assertIsNone(lobby.find_room(frame.convert('L')))
        for box in [(97,91,197,121),(1050,134,1284,173),(1706,957,1814,983)]:
            other=frame.copy();other.paste('black',box)
            self.assertIsNone(lobby.find_room(other))

    def test_result_only_looks_at_bottom_centre(self):
        glyph=Image.fromarray(lobby.template('result_ok'))
        image=Image.new('L',(1920,1200),10)
        image.paste(glyph,(935,1083))
        with patch.object(lobby,'find_reward',side_effect=AssertionError),patch.object(lobby,'find_arena',side_effect=AssertionError):
            self.assertEqual(lobby.identify(image),(lobby.RESULT,(961,1097)))
        self.assertIsNone(lobby.identify(image,arena=False))
        for xy in [(935,1000),(960,1083),(1245,649),(935,1090)]:
            other=Image.new('L',image.size,10);other.paste(glyph,xy)
            self.assertIsNone(lobby.find_result_ok(other))

    def test_arena_requires_selected_mode_and_enabled_button(self):
        frame=Image.new('RGB',(1920,1200),'#15191d')
        frame.paste('#bd5024',(1640,946,1828,984))
        for name,xy in [('title',(97,83)),('mode',(1152,129)),('join',(1707,949))]:
            with Image.open(lobby.Path(lobby.__file__).with_name(f'arena_{name}_zh.png')) as ref:
                frame.paste(ref,xy)
        self.assertEqual(lobby.identify(frame),(lobby.ARENA,(1734,964)))
        self.assertIsNone(lobby.identify(frame,arena=False))
        self.assertIsNone(lobby.identify(frame.convert('L')))
        wrong=frame.copy();wrong.paste('black',(1152,129,1319,161))
        self.assertIsNone(lobby.identify(wrong))
        with (patch('src.flight_v2.runtime.client_area',return_value=(11,0,0,1920,1200)),
              patch('win32gui.GetForegroundWindow',return_value=22),
              patch.object(lobby.ImageGrab,'grab',side_effect=[frame,wrong]),
              patch.object(lobby,'system_click',side_effect=lambda *args:args[-1]())):
            self.assertIsNone(lobby.click_once((11,0,0,1920,1200),22))

    def setUp(self):
        self.frame=Image.new('L',(1920,1200),25)
        self.frame.paste(Image.fromarray(lobby.template('title')),(582,276))
        self.frame.paste(Image.fromarray(lobby.template('actions')),(1050,648))

    def test_require_both_labels_and_title(self):
        self.assertEqual(lobby.find_reward(self.frame),(1271,663))
        for box in [(582,276,752,306),(1050,648,1194,679),(1199,648,1343,679)]:
            image=self.frame.copy();image.paste(0,box)
            self.assertIsNone(lobby.find_reward(image))

    def test_recheck_before_system_input(self):
        area=(11,0,0,1920,1200)
        with (patch('src.flight_v2.runtime.client_area',return_value=area),
              patch('win32gui.GetForegroundWindow',return_value=22),
              patch('win32gui.ClientToScreen',return_value=(1271,663)),
              patch('win32gui.WindowFromPoint',return_value=22),
              patch('win32api.GetAsyncKeyState',return_value=0),
              patch('win32api.SetCursorPos'),patch('win32api.GetCursorPos',return_value=(1271,663)),
              patch.object(lobby.ImageGrab,'grab',return_value=self.frame) as grab,
              patch.object(lobby.time,'sleep'),patch.object(battle_join,'_mouse_event') as send):
            self.assertTrue(lobby.reward_once(area,22));self.assertEqual(send.call_args_list,[call(2),call(4)])
            send.reset_mock();grab.side_effect=[self.frame,Image.new('L',self.frame.size)]
            self.assertFalse(lobby.reward_once(area,22));send.assert_not_called()

    def test_cooldown(self):
        loop=lobby.Lobby()
        with patch.object(lobby,'click_once',return_value=lobby.ARENA) as click,patch.object(lobby.time,'monotonic') as clock:
            clock.return_value=5;self.assertTrue(loop.poll((1,),22))
            clock.return_value=14;self.assertFalse(loop.poll((1,),22));click.assert_called_once()
