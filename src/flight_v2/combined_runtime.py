import math
import time
from concurrent.futures import ThreadPoolExecutor

import requests

try:
    from tools.compass.compass import AzimuthHUD, map_bounds_meters, parse_telemetry
except ImportError:
    from compass.compass import AzimuthHUD, map_bounds_meters, parse_telemetry
from .geometry import axes
from .runtime import App
from .telemetry import number
from .tracking import Tracker


def state_readouts(state):
    """Only report values supplied by /state, including real zero readings."""
    def lines(fields):
        return '\n'.join(label + '  ' + format(value, spec) + unit
                         for key, label, spec, unit in fields
                         if (value := number(state, key)) is not None)

    flight = lines([
        ('IAS, km/h', '表速', '.0f', ' km/h'), ('TAS, km/h', '真速', '.0f', ' km/h'),
        ('M', '马赫', '.2f', ''), ('Vy, m/s', '升降率', '+.1f', ' m/s'),
        ('Ny', '过载', '.2f', ' G'), ('AoA, deg', '迎角', '+.1f', '°'),
        ('AoS, deg', '侧滑', '+.1f', '°'), ('Wx, deg/s', '滚转率', '+.0f', '°/s'),
    ])
    systems = lines([
        ('Mfuel, kg', '燃油', '.0f', ' kg'), ('gear, %', '起落架', '.0f', '%'),
        ('flaps, %', '襟翼', '.0f', '%'), ('airbrake, %', '减速板', '.0f', '%'),
        ('aileron, %', '副翼', '+.0f', '%'), ('elevator, %', '升降舵', '+.0f', '%'),
        ('rudder, %', '方向舵', '+.0f', '%'),
    ])
    engines = lines([field for i in (1, 2) for field in (
        (f'throttle {i}, %', f'发动机{i} 油门', '.0f', '%'),
        (f'RPM {i}', f'发动机{i} 转速', '.0f', ' rpm'),
        (f'thrust {i}, kgs', f'发动机{i} 推力', '.0f', ' kgf'),
    )])
    return flight, '\n'.join(filter(None, (systems, engines)))


class CombinedApp(App):
    def __init__(self, args, profiles):
        super().__init__(args, profiles)
        self.root.title('WT 飞控与指南针')
        # The flight controller uses body-roll sign -raw by default, while the
        # standalone attitude HUD must follow the game's visible horizon sign.
        self.compass = AzimuthHUD(args.horizontal_fov, None, args.roll_sign > 0,
                                  game_dir=args.game_dir, canvas=self.canvas)
        self.tracker = Tracker()
        self.compass_job = None
        self.compass_epoch = 0
        self.compass_due = 0.0
        self.compass_sample = None
        self.compass_raw = None
        self.partial_state = None
        self.compass_map = None
        self.display_focal = None

    def drop_outputs(self):
        self.tracker.stop()
        super().drop_outputs()

    def receive_frame(self, sample, raw):
        self.compass_sample, self.compass_raw = sample, raw
        state = raw.state if raw and sample is None else None
        self.partial_state = state if isinstance(state, dict) and state.get('valid') is True else None
        map_key = sample.map_key if sample is not None else None
        if raw is None or map_key != self.compass_map:
            if self.tracker.enabled:
                self.tracker.stop()
            self.compass_epoch += 1
            self.compass.data = None
            self.compass_map = map_key

    def handle_mode_keys(self, pressed):
        if not self.control.engaged:
            self.tracker.stop()
        elif 'track' in pressed:
            if self.tracker.enabled:
                self.return_to_mouse()
            else:
                self.tracker.start()

    def may_engage(self):
        return not self.tracker.enabled

    def mouse_capture_enabled(self):
        return not self.tracker.enabled

    def return_to_mouse(self):
        had_lock = self.tracker.lock is not None
        self.tracker.stop()
        if had_lock and self.control.orientation is not None:
            self.control.target = axes(self.control.orientation)[0]

    def update_target(self, dx, dy):
        if not self.tracker.enabled:
            super().update_target(dx, dy)
            return
        locked = self.tracker.lock is not None
        raw = self.compass_raw
        sample = self.compass_sample
        target = self.tracker.update(sample if sample is self.control.previous else None,
                                     raw.objects if raw is not None else None)
        if target is not None:
            self.control.target = target.direction
        elif locked:
            self.control.target = axes(self.control.orientation)[0]

    def on_engaged(self):
        self.tracker.stop()

    def mode_status(self):
        key = self.hotkeys['track']
        if self.tracker.lock is not None:
            return f'  ·  已跟踪 {math.degrees(self.tracker.lock.bearing) % 360:05.1f}° / 俯仰 0°  ·  {key} 解除'
        if self.tracker.enabled:
            return f'  ·  自动跟踪待命（±5°，至少 1 km） · {key} 取消'
        return f'  ·  {key} 自动跟踪' if self.control.engaged else ''

    def compass_frame(self, raw, pid):
        if not raw.objects:
            self.compass.flight_path.reset()
            return parse_telemetry([], raw.map_info, raw.state, raw.indicators)
        log = self.compass.level_log
        before = log.current_level(pid)
        bounds = map_bounds_meters(raw.map_info)

        def fetch_image():
            try:
                response = self.image_session.get('http://127.0.0.1:8111/map.img', timeout=.2)
                response.raise_for_status()
                return response.content
            except requests.RequestException:
                return None

        terrain = self.compass.terrain_lookup.resolve(raw.map_info, bounds, fetch_image, before)
        if log.current_level(pid) != before:
            self.compass.flight_path.reset()
            return None
        return parse_telemetry(raw.objects, raw.map_info, raw.state, raw.indicators, terrain,
                               flight_path=self.compass.flight_path, objects_at=raw.objects_at, level=before,
                               calibrate=True)

    def draw(self, *, clear=True):
        # The compass and flight-control overlay share one Tk canvas. Clear every
        # frame, including the untagged steering marker and status text from App.draw.
        self.canvas.delete('all')
        pid, x, y, width, height = self.area
        self.display_focal = width / (2 * math.tan(math.radians(self.args.horizontal_fov) / 2))
        now = time.monotonic()
        if self.compass_job is not None:
            epoch, submitted, future = self.compass_job
            if future.done():
                data = future.result()
                if epoch == self.compass_epoch and now - submitted < .5:
                    self.compass.data = data
                self.compass_job = None
            elif now - submitted >= .5:
                self.compass.data = None
        if self.compass_job is None and self.compass_raw is not None and now >= self.compass_due:
            future = self.compass_pool.submit(self.compass_frame, self.compass_raw, pid)
            self.compass_job = (self.compass_epoch, now, future)
            self.compass_due = now + .1
        self.compass.viewport = (x, y, width, height)
        self.compass.draw(clear=False)
        if self.partial_state:
            left, right = state_readouts(self.partial_state)
            for text, xpos, anchor, align in [(left, 24, 'nw', 'left'), (right, width-24, 'ne', 'right')]:
                if text:
                    for offset, color in [(1, '#101820'), (0, '#b9ffde')]:
                        self.canvas.create_text(xpos+offset, max(165, height*.22)+offset, text=text,
                                                anchor=anchor, justify=align, fill=color,
                                                font=('Microsoft YaHei UI', 11, 'bold'))
        super().draw(clear=False)

    def run(self):
        with requests.Session() as self.image_session, ThreadPoolExecutor(max_workers=1) as self.compass_pool:
            self.image_session.trust_env = False
            super().run()
