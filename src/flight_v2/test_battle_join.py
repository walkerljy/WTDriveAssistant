import ctypes
import unittest
from unittest.mock import patch, call, Mock
from PIL import Image
from . import battle_join as join


class JoinTests(unittest.TestCase):
    def test_sendinput_layout_without_system_input(self):
        with patch.object(ctypes,'WinDLL') as dll:
            send=dll.return_value.SendInput
            send.return_value=1
            join._mouse_event(2)
            count,event,size=send.call_args.args
            self.assertEqual((count,event._obj.type,event._obj.mouse.flags,size),
                             (1,0,2,40 if ctypes.sizeof(ctypes.c_void_p)==8 else 28))
            send.return_value=0
            with self.assertRaises(OSError):join._mouse_event(2)

    def test_button_and_guard(self):
        area=(22,0,0,1920,1200)
        image=Image.new('RGB',(480,200));image.paste(Image.fromarray(join.template()),(134,69))
        with patch('src.flight_v2.runtime.client_area',return_value=area), \
             patch('win32gui.GetForegroundWindow',return_value=11), \
             patch('win32gui.ClientToScreen',return_value=(215,82)), \
             patch('win32gui.WindowFromPoint',return_value=11) as window, \
             patch('win32api.GetAsyncKeyState',return_value=0), \
             patch('win32api.GetCursorPos',return_value=(215,82)) as pos, \
             patch('win32api.SetCursorPos') as move, \
             patch.object(join.ImageGrab,'grab',return_value=image), \
             patch.object(join.time,'sleep') as delay,patch.object(join,'_mouse_event') as event:
            self.assertTrue(join.try_join(area))
            move.assert_called_once_with((215,82))
            self.assertEqual(event.call_args_list,[call(2),call(4)])
            delay.assert_any_call(.065)
            event.reset_mock();pos.return_value=(1,2)
            self.assertFalse(join.try_join(area));event.assert_not_called()
            window.return_value=33;move.reset_mock()
            self.assertFalse(join.try_join(area));move.assert_not_called()
