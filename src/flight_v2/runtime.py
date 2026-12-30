import ctypes
import math
import threading
import time
import tkinter as tk
from ctypes import wintypes

import win32con
import win32gui
import win32process

from .console import log
from .control import Assist, ZERO
from .geometry import axes, dot
from .mouse_filter import MouseFilter
from .preferences import KEY_CODES
from .quick_turn import QuickTurn
from .telemetry import Poller


class VJoyAxes:
    def __init__(self, identifier):
        import pyvjoy

        self.device = pyvjoy.VJoyDevice(identifier)
        self.axes = (pyvjoy.HID_USAGE_X, pyvjoy.HID_USAGE_Y, pyvjoy.HID_USAGE_Z)
        self.buttons = {}  # C1 button -> release deadline, or infinity for held throttle
        self.next_series = 0

    def _press(self, button, hold=False):
        if button not in self.buttons:
            self.device.set_button(button, 1)
            self.buttons[button] = time.monotonic() + .1
        if hold:
            self.buttons[button] = math.inf

    def _release(self, button):
        if button in self.buttons:
            self.device.set_button(button, 0)
            del self.buttons[button]

    def update_buttons(self):
        now = time.monotonic()
        for button, deadline in self.buttons.copy().items():
            if now >= deadline:
                self._release(button)
                if button == 1:
                    self.next_series = now + .06

    def throttle_up(self, *, hold=False):
        self._release(10)
        self._press(9, hold)

    def throttle_down(self, *, hold=False):
        self._release(9)
        self._press(10, hold)

    def throttle_stop(self):
        self._release(9)
        self._release(10)

    def flaps_down(self, *, alternate=False):
        self._press(16 if alternate else 8)

    def flaps_up(self, *, alternate=False):
        self._press(15 if alternate else 7)

    def toggle_airbrake(self, *, alternate=False):
        self._press(13 if alternate else 5)

    def toggle_gear(self, *, alternate=False):
        self._press(12 if alternate else 4)

    def toggle_engine(self):
        self._press(3)

    def toggle_bay(self, button=11):
        self._press(button)

    def drop_bomb_series(self):
        if 1 in self.buttons or time.monotonic() < self.next_series:
            return False
        self._press(1)
        return True

    def send(self, values):
        result = []
        for axis, value in zip(self.axes, values):
            tick = round(16384 + value * 16383)
            self.device.set_axis(axis, tick)
            result.append((tick - 16384) / 16383)
        return tuple(result)

    def neutral(self):
        first_error = None
        for button in tuple(self.buttons):
            try:
                self._release(button)
            except Exception as error:
                first_error = first_error or error
        for axis in self.axes:
            try:
                self.device.set_axis(axis, 16384)
            except Exception as error:
                first_error = first_error or error
        if first_error is not None:
            raise first_error


def axis_status(output, surfaces):
    sent = ' / '.join(f'{value * 100:+.1f}' for value in output)
    actual = ' / '.join('—' if value is None else f'{value:+.0f}' for value in surfaces)
    return f'滚转 / 俯仰 / 偏航：vJoy {sent} %  |  游戏舵面 {actual} %'


class Feed:
    def __init__(self, roll_sign):
        self.poller = Poller(roll_sign)
        self.stop = threading.Event()
        self.latest = (0, None, None, None)
        self.active_pid = None
        self.worker = threading.Thread(target=self.run, daemon=True)

    def run(self):
        try:
            while not self.stop.is_set():
                pid = self.active_pid
                if pid is not None:
                    sample, raw = self.poller.read_frame()
                    self.latest = (self.latest[0] + 1, pid, sample, raw)
                self.stop.wait(.025 if pid is not None else .05)
        finally:
            self.poller.close()


def client_area():
    hwnd = win32gui.GetForegroundWindow()
    if not hwnd or win32gui.GetWindowText(hwnd).partition(' - ')[0] not in {'War Thunder', '战争雷霆'}:
        return None
    if win32gui.GetClassName(hwnd) != 'DagorWClass':
        return None
    _, _, width, height = win32gui.GetClientRect(hwnd)
    x, y = win32gui.ClientToScreen(hwnd, (0, 0))
    if width < 1 or height < 1:
        return None
    return (win32process.GetWindowThreadProcessId(hwnd)[1], x, y, width, height)


class App:
    quick_controller = QuickTurn

    def __init__(self, args, profiles):
        self.args = args
        self.hotkeys = args.hotkeys
        controller = self.quick_controller if args.quick_turn else Assist
        self.control = controller(profiles, args.enable_integral, unrestricted=args.unrestricted)
        self.feed = Feed(args.roll_sign)
        self.joystick = None
        self.cursor = None
        self.area = None
        self.sequence = 0
        self.keys = set()
        self.output = ZERO
        self.last_status = None
        self.mouse_filter = MouseFilter(quick_turn=args.quick_turn)
        self.error = None
        self.root = tk.Tk()
        self.root.withdraw()
        self.root.title('WT 飞控 V2')
        self.root.overrideredirect(True)
        self.root.attributes('-transparentcolor', 'black')
        self.root.attributes('-topmost', True)
        self.canvas = tk.Canvas(self.root, bg='black', highlightthickness=0)
        self.canvas.pack(fill='both', expand=True)
        self.root.update_idletasks()
        self.hwnd = win32gui.GetAncestor(self.root.winfo_id(), win32con.GA_ROOT)
        style = win32gui.GetWindowLong(self.hwnd, win32con.GWL_EXSTYLE)
        win32gui.SetWindowLong(self.hwnd, win32con.GWL_EXSTYLE, style | win32con.WS_EX_TRANSPARENT
                               | win32con.WS_EX_NOACTIVATE | win32con.WS_EX_TOOLWINDOW)

    def neutral(self):
        if self.joystick is not None:
            self.joystick.neutral()
        self.output = ZERO

    def drop_outputs(self):
        self.neutral()
        self.mouse_filter.reset()

    def receive_frame(self, sample, raw):
        pass

    def handle_mode_keys(self, pressed):
        pass

    def update_target(self, dx, dy):
        self.control.update_aim(dx, dy)

    def on_engaged(self):
        pass

    def mouse_capture_enabled(self):
        return True

    def may_engage(self):
        return True

    def auto_engage(self):
        return False

    def before_engagement(self, area, pressed):
        pass

    def recovery_hold(self, area, pressed, frame):
        return False

    def late_frame(self, now, where, pressed):
        return False

    def report_release(self):
        pass

    def focus_lost_during_step(self):
        self.control.reset('游戏离开前台，退出接管')
        self.drop_outputs()

    def release_enters_mouse(self):
        """True only for modes where the release key hands steering to mouse, not to the game."""
        return False

    def release_hint(self):
        return f'{self.hotkeys["release"]} 退出接管'

    def mode_status(self):
        return ''

    def display_status(self):
        reason = self.control.reason
        if not self.control.engaged and reason in (
                '遥测未就绪', '遥测无效或超时', '遥测超时', '已手动退出接管，等待新遥测'):
            return '等待完整飞行遥测'
        return reason

    def draw(self, *, clear=True):
        if clear:
            self.canvas.delete('all')
        _, _, _, width, height = self.area
        mode = ' · 全包线试飞' if self.control.unrestricted else ''
        if isinstance(self.control, QuickTurn):
            mode += ' · 快速转向'
        text = ('只读  ' if self.args.observe else '') + '飞控 V2' + mode + '  ·  ' + self.display_status()
        if self.control.reason == '就绪' and not self.args.observe:
            text += f'，按 {self.hotkeys["engage"]} 接管'
        text += self.mode_status()
        if self.control.engaged:
            sample = self.control.previous
            text += f'  {sample.model}  IAS {sample.ias:.0f}  ·  {self.release_hint()}'
            text += '\n' + axis_status(self.output, sample.surfaces)
            basis = axes(self.control.orientation)
            forward, right, down = (dot(self.control.target, axis) for axis in basis)
            if isinstance(self.control, QuickTurn):
                text += f'  目标偏差 {math.degrees(math.acos(max(-1, min(1, forward)))):.1f}°'
                focal = getattr(self, 'display_focal', width / 2)
                scale = max(.001, forward, abs(right)*focal/(width*.46), abs(down)*focal/(height*.44))
                x = width/2 + focal*right/scale
                y = height/2 + focal*down/scale
                self.canvas.create_oval(x-15, y-15, x+15, y+15, outline='#76ffcf', width=2)
                if forward < scale:
                    self.canvas.create_text(x, y-23, text='后方' if forward < 0 else '屏外', fill='#76ffcf')
            elif forward > .001:
                focal = getattr(self, 'display_focal', width / 2)
                x = width/2 + focal * right / forward
                y = height/2 + focal * down / forward
                if 0 <= x <= width and 0 <= y <= height:
                    self.canvas.create_oval(x - 15, y - 15, x + 15, y + 15, outline='#ff4040', width=2)
        self.canvas.create_text(width/2, 140, text=text, anchor='n', justify='center',
                                fill='#98ffb1', font=('Microsoft YaHei UI', 10))

    def tick(self):
        if self.joystick is not None:
            self.joystick.update_buttons()
        previous_engaged = self.control.engaged
        area = client_area()
        codes = {action: KEY_CODES[key] for action, key in self.hotkeys.items()}
        codes.update(escape=0x1B, map=0x4D, scoreboard=0x09)
        held = {action for action, key in codes.items() if ctypes.windll.user32.GetAsyncKeyState(key) & 0x8000}
        menu_held = bool(held & {'map', 'scoreboard'})
        pressed, self.keys = held - self.keys, held
        self.before_engagement(area, pressed)
        if 'quit' in pressed and (area is not None or len(self.hotkeys['quit']) > 1):
            self.root.quit()
            return
        if area is None and 'engage' in pressed and len(self.hotkeys['engage']) > 1:
            log('飞控 V2：未接管，请先切到《战争雷霆》窗口。')
        frame = self.feed.latest
        frame_now=time.monotonic()
        if self.recovery_hold(area, pressed, frame):
            self.root.after(15, self.safe_tick)
            return
        if area != self.area:
            self.control.reset('切换窗口，等待遥测')
            if previous_engaged:
                self.drop_outputs()
                previous_engaged = False
            self.feed.active_pid = area[0] if area else None
            self.sequence = frame[0]
            self.area = area
            self.receive_frame(None, None)
            if area is None:
                self.root.withdraw()
            else:
                _, x, y, width, height = area
                self.root.deiconify()
                win32gui.SetWindowPos(self.hwnd, win32con.HWND_TOPMOST, x, y, width, height, win32con.SWP_NOACTIVATE)
                self.draw()
        if area is not None:
            seq, pid, sample, raw = frame
            fresh = seq != self.sequence and pid == area[0]
            if fresh:
                self.sequence = seq
                self.control.ingest(sample, frame_now)
                self.receive_frame(sample, raw)
            now=time.monotonic()
            if self.late_frame(now,'接收后',pressed):
                self.root.after(15,self.safe_tick)
                return
            self.control.watchdog(now)
            release_keys = pressed & {'release', 'escape'}
            if 'escape' in release_keys or ('release' in release_keys and not self.release_enters_mouse()):
                if self.control.engaged:
                    log('飞控 V2：已手动退出接管')
                self.control.reset('已手动退出接管，等待新遥测')
                self.handle_mode_keys(set())
                previous_engaged = False
                self.drop_outputs()
            elif not self.control.engaged and ('engage' in pressed or self.auto_engage()):
                if menu_held:
                    log('飞控 V2：请松开 M / Tab 并关闭菜单后再接管。')
                elif self.args.observe:
                    log('飞控 V2：只读模式不会接管，请不带 --observe 启动。')
                elif not self.may_engage():
                    log('飞控 V2：M / Tab 菜单打开时不能接管。')
                elif not self.control.engage(time.monotonic()):
                    log(f'飞控 V2：未接管（{self.control.reason}），就绪后再按 {self.hotkeys["engage"]}。')
                else:
                    if self.joystick is None:
                        self.joystick = VJoyAxes(self.args.device)
                    self.joystick.neutral()
                    _, left, top, width, height = area
                    if self.mouse_capture_enabled():
                        self.cursor = (left + width//2, top + height//2)
                        ctypes.windll.user32.SetCursorPos(*self.cursor)
                    self.mouse_filter.reset()
                    self.on_engaged()
            self.handle_mode_keys(pressed - {'track'} if menu_held else pressed)
            if self.control.engaged and not self.args.observe:
                capture = self.mouse_capture_enabled()
                dx = dy = 0
                if capture and not menu_held:
                    mouse = wintypes.POINT()
                    if ctypes.windll.user32.GetCursorPos(ctypes.byref(mouse)):
                        dx, dy = mouse.x - self.cursor[0], mouse.y - self.cursor[1]
                center, suspend = self.mouse_filter.poll(time.monotonic(), menu_held, dx, dy, capture=capture)
                if center:
                    ctypes.windll.user32.SetCursorPos(*self.cursor)
                if fresh and self.control.dt is not None:
                    if self.late_frame(time.monotonic(),'计算前',pressed):
                        self.root.after(15,self.safe_tick)
                        return
                    # Continue holding the previous reference, without accepting menu movement.
                    if not suspend:
                        self.update_target(*self.mouse_filter.take())
                    output = self.control.step()
                    if output is not None:
                        if self.late_frame(time.monotonic(),'发杆前',pressed):
                            self.root.after(15,self.safe_tick)
                            return
                        if client_area() != area:
                            self.focus_lost_during_step()
                        else:
                            self.output = self.joystick.send(output)
                            self.control.feedback(self.output)
                if self.control.engaged and fresh and sample is self.control.previous and self.args.on_sample is not None:
                    self.args.on_sample(self.control, self.output)
        if previous_engaged and not self.control.engaged:
            self.drop_outputs()
            self.report_release()
        status = self.display_status()
        if area is not None and (fresh or pressed or status != self.last_status):
            self.draw()
        if status != self.last_status:
            self.last_status = status
            log(f'飞控 V2：{self.last_status}')
        self.root.after(15, self.safe_tick)

    def safe_tick(self):
        try:
            self.tick()
        except Exception as error:
            self.error = error
            self.root.quit()

    def run(self):
        self.feed.worker.start()
        try:
            self.root.after(0, self.safe_tick)
            self.root.mainloop()
        finally:
            self.feed.stop.set()
            try:
                self.neutral()
            finally:
                self.root.destroy()
                self.feed.worker.join()
        if self.error is not None:
            raise self.error
