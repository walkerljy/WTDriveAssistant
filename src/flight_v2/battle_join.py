"""Foreground-only rejoin for the Chinese War Thunder spawn screen."""
from pathlib import Path
from functools import lru_cache
import time

import numpy as np
from PIL import Image, ImageGrab

from .console import log


@lru_cache(maxsize=1)
def template():
    with Image.open(Path(__file__).with_name('join_battle_zh.png')) as image:
        return np.array(image.convert('RGB'))


def find_join(image):
    # Mask out dark UI backgrounds. Match the actual Chinese glyphs as well
    # as the orange background, not just any similarly coloured rectangle.
    import cv2
    rgb = np.asarray(image.convert('RGB'))
    ref = template()
    gray = cv2.cvtColor(rgb, cv2.COLOR_RGB2GRAY)
    text = cv2.cvtColor(ref, cv2.COLOR_RGB2GRAY)[2:-2, 26:132]
    best, point = .78, None
    for height in range(16, min(70, gray.shape[0]) + 1):
        scale = height / 27
        width = round(106 * scale)
        if width > gray.shape[1]: break
        glyphs = cv2.resize(text, (width, round(23 * scale)), interpolation=cv2.INTER_LINEAR)
        _, score, _, (x, y) = cv2.minMaxLoc(cv2.matchTemplate(gray, glyphs, cv2.TM_CCOEFF_NORMED))
        if score <= best: continue
        left, top = x-round(26*scale), y-round(2*scale)
        right, bottom = left+round(163*scale), top+height
        if left < 0 or top < 0 or right > image.width or bottom > image.height: continue
        patch = cv2.resize(rgb[top:bottom, left:right], (163, 27)).astype(np.int16)
        r, g, b = patch[3:-3].transpose(2, 0, 1)
        if np.mean((r > 80) & (r > g+30) & (r > b+35)) < .55: continue
        best, point = score, ((left+right)//2, (top+bottom)//2)
    return point


def try_join(area):
    import win32api, win32gui, win32con
    from .runtime import client_area
    hwnd = win32gui.GetForegroundWindow()
    if not hwnd or client_area() != area: return False
    _, x, y, w, h = area
    # Never capture the bottom-right duplicate button or another monitor.
    box = (x, y, x+min(w, max(480, w//4)), y+min(h, max(180, h//6)))
    image = ImageGrab.grab(bbox=box, all_screens=True)
    if image.size != (box[2]-x, box[3]-y): return False
    point = find_join(image)
    if point is None:
        log('前台战雷左上角未匹配到可用的「加入战斗」')
        return False
    if client_area() != area or win32gui.GetForegroundWindow() != hwnd:
        return False
    # Some game UIs consult the actual pointer, not just WM_MOUSEMOVE.
    screen = win32gui.ClientToScreen(hwnd,point)
    if screen != (x+point[0],y+point[1]) or win32api.GetAsyncKeyState(win32con.VK_LBUTTON)&0x8000:
        return False
    win32api.SetCursorPos(screen)
    if win32api.GetCursorPos()!=screen or client_area()!=area or win32gui.GetForegroundWindow()!=hwnd:
        return False
    pos = point[0] | (point[1] << 16)
    win32gui.PostMessage(hwnd, win32con.WM_MOUSEMOVE, 0, pos)
    win32gui.PostMessage(hwnd, win32con.WM_LBUTTONDOWN, win32con.MK_LBUTTON, pos)
    try:
        time.sleep(.065)
    finally:
        win32gui.PostMessage(hwnd, win32con.WM_LBUTTONUP, 0, pos)
    log(f'加入战斗：客户区 {point}，屏幕 {screen}，窗口 {w}×{h}')
    return True


class BattleJoin:
    def __init__(self):
        self.cancel()

    def cancel(self):
        self.area = self.next_scan = self.resume_at = None
        self.attempts = 0

    def arm(self, area):
        self.cancel()
        self.area = area

    def poll(self, waiting, ready, now):
        if self.area is None: return False
        if self.resume_at is not None:
            if now < self.resume_at: return False
            if ready: return True
        # After a click the status can briefly change while the game loads.
        # Re-check the image on the deadline; never reuse a stale coordinate.
        if not waiting and self.resume_at is None:
            self.next_scan = None
            return False
        if self.next_scan is None: self.next_scan = now + 10
        if now >= self.next_scan:
            self.next_scan = now + 10
            try:
                if try_join(self.area):
                    self.attempts += 1
                    self.resume_at = time.monotonic() + 10
                    self.next_scan = self.resume_at
                    log(f'第 {self.attempts} 次点击「加入战斗」，10 秒后检查重生，按钮仍在则重试')
            except Exception as exc:
                log(f'加入战斗识别或点击失败：{exc}')
        return False
