"""Short, neutral-output recovery window for an engaged E controller."""
import ctypes
import math
import time
from ctypes import wintypes
from pathlib import Path

import win32con
import win32gui
import win32process

from .console import log
from .control import MAX_AGE, MAX_GAP, MIN_DT, MOTION_TIMEOUT, MAX_BODY_RATE, ZERO, flight_changed
from .geometry import quaternion, body_rates, norm
from .telemetry import number


def game_window(hwnd, pid):
    try:
        return (bool(hwnd) and win32gui.IsWindow(hwnd) and
                win32process.GetWindowThreadProcessId(hwnd)[1] == pid and
                win32gui.GetClassName(hwnd) == 'DagorWClass' and
                win32gui.GetWindowText(hwnd).partition(' - ')[0] in ('War Thunder', '战争雷霆'))
    except win32gui.error:
        return False


def request_focus(hwnd, pid):
    if not game_window(hwnd, pid):
        return
    try:
        if win32gui.IsIconic(hwnd):
            restore = ctypes.windll.user32.ShowWindowAsync
            restore.argtypes = (wintypes.HWND, ctypes.c_int)
            restore(hwnd, win32con.SW_RESTORE)
        win32gui.SetForegroundWindow(hwnd)
    except (win32gui.error, OSError):
        # Windows may refuse foreground activation; only observations count.
        pass


def alert():
    import winsound
    try:
        winsound.PlaySound(str(Path(__file__).with_name('mouse_fallback.wav')),
                           winsound.SND_FILENAME | winsound.SND_ASYNC)
    except RuntimeError:
        winsound.MessageBeep()


def invalid_frame(c, sample, raw, now, *, require_engine=False):
    if sample is None or raw is None or not 0 <= now-sample.at <= MAX_AGE:
        return '遥测无效或超时'
    if not isinstance(raw.objects, list) or c.inhibit(sample):
        return '飞行遥测不完整'
    if (require_engine or not c.manual_mouse) and (not isinstance(raw.state, dict) or any(
            number(raw.state, k) is None for k in ('throttle 1, %', 'RPM 1', 'RPM 2'))):
        return '缺少发动机遥测'
    return None


def discontinuity(a,b):
    if flight_changed(a,b):return '位置跳变'
    dt=b.at-a.at
    if dt>=MIN_DT and norm(body_rates(quaternion(a.yaw,a.pitch,a.roll),
                                      quaternion(b.yaw,b.pitch,b.roll),dt))>MAX_BODY_RATE:
        return '姿态跳变'
    return None


class LinkRecovery:
    always_lobby = False
    game_hwnd = None
    lost_at = None
    rejoin = None

    def queue_rejoin(self,now):
        c=self.control;s=c.previous
        if (not self.always_lobby or self.args.observe or s is None or c.manual_mouse
                or s.model!='il_28_china' or s.agl is None or not math.isfinite(s.agl) or s.agl<80 or not self.area
                or not getattr(c,'battle_key',None)
                or c.awaiting_respawn or c.respawn_confirmed):return
        from types import SimpleNamespace
        field=getattr(c,'rw',None)
        locked=bool(c.drops or c.pending_drops or c.return_only or c.landing_committed or c.stage in ('减速圈','FG','final')
                    or (c.stage in ('DE','EF') and not c.temporary_return))
        self.rejoin=SimpleNamespace(sample=s,hwnd=self.game_hwnd,pid=self.area[0],battle=getattr(c,'battle_key',None),
            due=now,expires=now+60,locked=locked,drops=c.drops,bay=c.bay,
            runway=(field.east,field.north) if locked and field is not None else None)
        self.link_event('模式1：保留任务，等待同局连续遥测重接')

    def report_release(self):
        self.link_event('接管释放：'+str(self.control.reason))

    def late_frame(self,now,where,pressed):
        c=self.control
        if (not c.engaged or self.args.observe or c.awaiting_respawn or c.respawn_confirmed
                or pressed & {'escape','quit'} or c.previous is None):return False
        age=now-c.previous.at
        if age<=MAX_AGE:return False
        self.start_hold(f'{where}遥测过期，帧龄 {age*1000:.0f} ms',now)
        return True

    def link_event(self, text):
        c = self.control
        line = f'{time.monotonic():.3f} E · {text} · {c.stage} · 段{c.segment_id} · 仅返航={c.return_only} 暂返={c.temporary_return}'
        log(line)
        if self.args.log:
            try:
                with Path(self.args.log).with_suffix('.events.log').open('a', encoding='utf8') as stream:
                    print(line, file=stream)
            except OSError as exc:
                log(f'恢复事件写入失败：{exc}')

    def start_hold(self, reason, now):
        if self.lost_at is not None:
            return
        c = self.control
        self.lost_at = self.focus_due = now
        self.lost_reason = reason
        self.jump_logged=False
        self.first_good = None
        self.drop_outputs()
        c.dt = None
        if c.pending_drops and self.always_lobby and hasattr(c,'landing_committed'):
            c.landing_committed=c.return_only=True
        c.drive = c.pending_drops = 0
        c.output = c.sent = c.integral = ZERO
        self.link_event(f'{reason}，已中立，等待恢复（2秒）')

    def end_hold(self, reason, sound=True, *, keep_join=False):
        self.link_event(reason)
        self.lost_at = self.first_good = None
        if not keep_join:
            self.battle_join.cancel()
        self.control.reset(reason)
        self.drop_outputs()
        if sound:
            alert()
        return True

    def focus_lost_during_step(self):
        if self.control.engaged and not self.control.awaiting_respawn:
            self.start_hold('发杆前游戏失焦',time.monotonic())
        else:
            super().focus_lost_during_step()

    def recovery_hold(self, area, pressed, frame):
        c = self.control
        if not c.engaged or self.args.observe or c.awaiting_respawn or c.respawn_confirmed:
            self.lost_at = None
            return False
        if 'escape' in pressed or 'quit' in pressed:
            if self.lost_at is not None:
                return self.end_hold('恢复期间手动退出',False)
            self.link_event('手动退出接管')
            return False
        now = time.monotonic()
        seq,pid,sample,raw = frame
        last = c.previous
        fresh = seq != self.sequence and pid == self.area[0]
        focused = area == self.area and win32gui.GetForegroundWindow() == self.game_hwnd
        reason = None
        if not focused:
            reason = '游戏失焦或窗口变化'
        elif fresh:
            if sample is not None and last is not None and (sample.model!=last.model or sample.map_key!=last.map_key):
                return self.end_hold('换机或切图，已释放接管')
            reason = invalid_frame(c,sample,raw,now)
            if not reason and last is not None:
                reason=discontinuity(last,sample)
                if not reason and sample.at-last.at > MAX_GAP:
                    reason = '采样间隔过长'
                elif (sample.at-last.at >= MOTION_TIMEOUT and not c.stationary_allowed(sample)
                      and sample.motion_key()==last.motion_key()):
                    reason = '位置和姿态停止更新'
        if last is None or (not fresh and now-last.at>MAX_AGE):
            reason = reason or '遥测超时'
        if self.lost_at is None:
            if not reason:
                return False
            self.start_hold(reason,now)
        if 'release' in pressed:
            self.join_paused=not self.always_lobby
            action='暂停循环' if self.join_paused else '继续局外循环'
            return self.end_hold('恢复期间按下F9，已释放接管并'+action,False,keep_join=True)
        if now-self.lost_at >= 2.:
            self.queue_rejoin(now)
            return self.end_hold(f'{self.lost_reason}，2秒内未恢复，已释放接管',keep_join=True)
        if not focused:
            self.first_good = None
            self.sequence = seq
            if area is None and now>=self.focus_due:
                self.focus_due = now+.5
                request_focus(self.game_hwnd,self.area[0])
            return True
        if not fresh:
            return True
        self.sequence = seq
        if invalid_frame(c,sample,raw,now) or sample.at<self.lost_at or last is None:
            self.first_good = None
            return True
        if sample.at<=last.at or discontinuity(last,sample):
            self.first_good=None
            if not self.jump_logged:
                self.jump_logged=True
                dist=math.dist((last.east,last.north,last.height),(sample.east,sample.north,sample.height))
                self.link_event(f'丢弃异常帧：位移 {dist:.1f} m，间隔 {sample.at-last.at:.3f} s，继续复核')
            return True
        if not c.stationary_allowed(sample) and sample.motion_key()==last.motion_key():
            self.first_good = None
            return True
        first = self.first_good
        self.first_good = sample
        if first is None or not MIN_DT<=sample.at-first.at<=MAX_AGE:
            return True
        jump=discontinuity(first,sample)
        if jump:
            self.first_good=None
            if not self.jump_logged:
                self.jump_logged=True
                self.link_event(f'恢复帧{jump}，丢弃并重新采样，原截止时间不变')
            return True
        if not c.stationary_allowed(sample) and sample.motion_key()==first.motion_key():
            return True
        # Rebase rate estimation on a fresh pair. Never integrate the outage.
        c.previous, c.orientation = first, quaternion(first.yaw,first.pitch,first.roll)
        c.ias, c.last_speed, c.rates, c.accel = first.ias, first.ias, ZERO, 0.
        # Leave the second frame for the normal tick to consume exactly once.
        self.sequence = seq-1
        self.link_event(f'{self.lost_reason}，{now-self.lost_at:.2f}秒后恢复原航段')
        self.lost_at = self.first_good = None
        return False
