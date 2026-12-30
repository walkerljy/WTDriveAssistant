import argparse
import ctypes
import math
import tkinter as tk
from concurrent.futures import ThreadPoolExecutor
from dataclasses import dataclass
from pathlib import Path
from time import monotonic

import requests
import win32con
import win32gui
import win32process

if __package__:
    from .runway_heights import runways as runway_heights, scan_fields, SHORT_RUNWAY_M
    from .game_level import GameLevelLog
    from .hud_geometry import Camera, FlightPath, pitch_rungs, runway_corners
    from .impact_prediction import predict_impact
    from .terrain_data import LEVELS, TerrainLookup
else:
    from runway_heights import runways as runway_heights, scan_fields, SHORT_RUNWAY_M
    from game_level import GameLevelLog
    from hud_geometry import Camera, FlightPath, pitch_rungs, runway_corners
    from impact_prediction import predict_impact
    from terrain_data import LEVELS, TerrainLookup


TELEMETRY_URL = 'http://127.0.0.1:8111'
BOMB_TARGET_TYPES = {'bombing_point', 'bombing_target', 'bomb_point'}
GAME_WINDOW_TITLES = {'War Thunder', '战争雷霆'}
BOMB_COLOR = 'orange'
CLOSEST_BOMB_COLOR = '#ff7050'
AIRFIELD_COLOR = '#00ff88'
PITCH_COLOR = '#b6ffd2'
DEFAULT_RUNWAY_WIDTH = 60.0  # 8111 exposes the centerline, not the physical width.


def finite_number(value):
    if isinstance(value, bool):
        return None
    try:
        number = float(value)
    except (TypeError, ValueError, OverflowError):
        return None
    return number if math.isfinite(number) else None


def read_pair(data, x_key, y_key):
    x = finite_number(data.get(x_key))
    y = finite_number(data.get(y_key))
    return (x, y) if x is not None and y is not None else None


def map_bounds_meters(data):
    if not isinstance(data, dict) or data.get('valid') is False:
        return None
    bounds = []
    for key in ('map_min', 'map_max'):
        pair = data.get(key)
        if not isinstance(pair, (list, tuple)) or len(pair) != 2:
            return None
        x, y = map(finite_number, pair)
        if x is None or y is None:
            return None
        bounds.append((x, y))
    (x_min, y_min), (x_max, y_max) = bounds
    width, height = x_max - x_min, y_max - y_min
    if not (math.isfinite(width) and math.isfinite(height) and width > 0 and height > 0):
        return None
    return tuple(bounds)


@dataclass(frozen=True)
class Target:
    east: float
    north: float
    elevation: float | None = None

    @property
    def distance(self):
        return math.hypot(self.east, self.north)

    @property
    def bearing(self):
        return math.degrees(math.atan2(self.east, self.north)) % 360


@dataclass(frozen=True)
class Airfield:
    center: Target
    start: Target | None
    end: Target | None


@dataclass(frozen=True)
class Telemetry:
    heading: float | None
    pitch: float | None
    roll: float | None
    altitude: float | None
    metric_map: bool
    airfields: list[Airfield]
    bomb_targets: list[Target]
    radio_altitude: float | None = None
    surface_elevation: float | None = None
    impact: Target | None = None
    velocity: tuple[float, float, float] | None = None

    @property
    def height_above_surface(self):
        if self.radio_altitude is not None:
            return self.radio_altitude
        if self.altitude is not None and self.surface_elevation is not None:
            return max(0.0, self.altitude - self.surface_elevation)
        return None


def parse_telemetry(objects, map_info, state, indicators, terrain=None, *, flight_path=None,
                    objects_at=None, level=None, calibrate=False):
    state = state if isinstance(state, dict) and state.get('valid') is not False else {}
    indicators = indicators if isinstance(indicators, dict) and indicators.get('valid') is not False else {}
    heading = finite_number(indicators.get('compass'))
    pitch = finite_number(indicators.get('aviahorizon_pitch'))
    roll = finite_number(indicators.get('aviahorizon_roll'))
    altitude = finite_number(state.get('H, m'))
    radio_altitude = finite_number(indicators.get('radio_altitude'))
    if radio_altitude is not None and radio_altitude < 0:
        radio_altitude = None
    bounds = map_bounds_meters(map_info)
    scale_x, scale_y = (1, 1)
    if bounds is not None:
        (min_x, min_z), (max_x, max_z) = bounds
        scale_x, scale_y = max_x - min_x, max_z - min_z

    player = None
    player_track = None
    airfields = []
    bomb_targets = []
    for obj in objects if isinstance(objects, list) else ():
        if not isinstance(obj, dict):
            continue
        kind = obj.get('type')
        if kind == 'aircraft' and obj.get('icon') == 'Player':
            player = read_pair(obj, 'x', 'y')
            direction = read_pair(obj, 'dx', 'dy')
            if direction and any(direction):
                dx, dy = direction
                player_track = math.degrees(math.atan2(dx, -dy))
                if heading is None:
                    heading = player_track
        elif kind == 'airfield' and obj.get('color') == '#174DFF':
            start = read_pair(obj, 'sx', 'sy')
            end = read_pair(obj, 'ex', 'ey')
            position = read_pair(obj, 'x', 'y')
            if start is not None and end is not None:
                if bounds and math.hypot((end[0]-start[0])*scale_x,(end[1]-start[1])*scale_y)<SHORT_RUNWAY_M:
                    continue
                position = ((start[0] + end[0]) / 2, (start[1] + end[1]) / 2)
            if position is not None:
                airfields.append((position, start, end))
        elif isinstance(kind, str) and kind in BOMB_TARGET_TYPES:
            position = read_pair(obj, 'x', 'y')
            if position is not None:
                bomb_targets.append(position)

    def elevation_at(position):
        return terrain.surface_at(position, bounds) if terrain is not None and bounds is not None else None

    def offset(position, elevation):
        px, py = player
        x, y = position
        return Target((x - px) * scale_x, (py - y) * scale_y, elevation)

    def world(p):
        return min_x + p[0]*scale_x, max_z - p[1]*scale_y

    if calibrate:
        ias = finite_number(state.get('IAS, km/h'))
        if (level and player and bounds and altitude is not None and radio_altitude is not None
                and radio_altitude <= 3.5 and ias is not None and ias < 15 and state.get('gear, %') == 100):
            strips = [(a,b) for a,b,_,_ in scan_fields(objects,bounds) if math.dist(a,b)>=SHORT_RUNWAY_M]
            runway_heights.observe(level, world(player), strips, altitude-radio_altitude,
                                   objects_at if objects_at is not None else monotonic())
        else:
            runway_heights.stop = None

    runways = []
    if player is not None:
        for position, start, end in airfields:
            elevation = elevation_at(position)
            if bounds:
                elevation = runway_heights.lookup(level, world(position), elevation)
            runways.append(Airfield(offset(position, elevation),
                                    offset(start, elevation) if start is not None else None,
                                    offset(end, elevation) if end is not None else None))

    surface = elevation_at(player) if player is not None else None
    speed_kmh = finite_number(state.get('TAS, km/h'))
    vertical_speed = finite_number(state.get('Vy, m/s'))
    velocity = None
    if flight_path is not None:
        position = None
        if player is not None and bounds is not None:
            position = (min_x + player[0] * scale_x, max_z - player[1] * scale_y)
        map_key = (level, bounds, map_info.get('map_generation'), map_info.get('grid_zero')) if bounds else None
        velocity = flight_path.update(map_key, position, objects_at if objects_at is not None else monotonic(),
                                      vertical_speed, speed_kmh / 3.6 if speed_kmh is not None else None)
    track = player_track if player_track is not None else heading
    impact = None
    if player is not None and bounds is not None and None not in (altitude, speed_kmh, vertical_speed, track):
        px, py = player
        cell_size = None
        if surface is not None:
            def surface_at_offset(east, north):
                return elevation_at((px + east / scale_x, py - north / scale_y))

            cell_size = terrain.cell_size
        else:
            flat_surface = altitude - radio_altitude if radio_altitude is not None else None

            def surface_at_offset(east, north):
                return flat_surface

        point = predict_impact(altitude, track, speed_kmh / 3.6, vertical_speed, surface_at_offset, cell_size)
        if point is not None:
            impact = Target(*point)

    return Telemetry(
        heading % 360 if heading is not None else None,
        -pitch if pitch is not None else None,
        roll,
        altitude,
        bounds is not None,
        runways,
        [offset(position, elevation_at(position)) for position in bomb_targets] if player is not None else [],
        radio_altitude,
        surface,
        impact,
        velocity,
    )


def read_telemetry(session, terrain_lookup=None, level_log=None, game_pid=None, flight_path=None):
    def fetch(endpoint, *, binary=False):
        try:
            response = session.get(f'{TELEMETRY_URL}/{endpoint}', timeout=0.2)
            response.raise_for_status()
            return response.content if binary else response.json()
        except (requests.RequestException, ValueError):
            return None

    level_before = level_log.current_level(game_pid) if level_log is not None else None
    map_info = fetch('map_info.json')
    objects = fetch('map_obj.json')
    objects_at = monotonic()
    state, indicators = fetch('state'), fetch('indicators')
    terrain = None
    active_level = level_log.current_level(game_pid) if level_log is not None else None
    if terrain_lookup is not None and level_before == active_level:
        terrain = terrain_lookup.resolve(
            map_info, map_bounds_meters(map_info), lambda: fetch('map.img', binary=True), active_level,
        )
    path_objects = objects if level_before == active_level else None
    return parse_telemetry(path_objects, map_info, state, indicators, terrain, flight_path=flight_path,
                           objects_at=objects_at, level=active_level, calibrate=True)


def project_target(target, height_difference, heading, pitch, roll, width, height, horizontal_fov):
    """Project an east/north/up offset into an aircraft-aligned camera."""
    camera = Camera(heading, pitch, roll, width, height, horizontal_fov)
    return camera.point(target.east, target.north, height_difference)


def format_distance(distance):
    return f'{distance / 1000:.2f} km' if distance >= 1000 else f'{distance:.0f} m'


def game_client_area(hwnd=None):
    if hwnd is None:
        hwnd = win32gui.GetForegroundWindow()
    if not hwnd:
        return None
    # The game appends the current mode to its window title during a battle.
    game_title = win32gui.GetWindowText(hwnd).partition(' - ')[0]
    if game_title not in GAME_WINDOW_TITLES:
        return None
    left, top, right, bottom = win32gui.GetClientRect(hwnd)
    if right <= left or bottom <= top:
        return None
    x, y = win32gui.ClientToScreen(hwnd, (left, top))
    return x, y, right - left, bottom - top


class AzimuthHUD:
    def __init__(self, horizontal_fov, target_elevation, invert_roll, terrain_map=None, game_dir=None,
                 runway_width=DEFAULT_RUNWAY_WIDTH, *, canvas=None):
        self.horizontal_fov = horizontal_fov
        self.runway_width = runway_width
        self.target_elevation = target_elevation
        self.roll_sign = -1 if invert_roll else 1
        self.terrain_map = terrain_map
        self.terrain_lookup = TerrainLookup(terrain_map)
        self.flight_path = FlightPath()
        self.level_log = GameLevelLog(game_dir)
        self.game_pid = None
        self.viewport = None
        self.data = None
        self.pending = None

        if canvas is not None:
            self.canvas = canvas
            return
        self.root = tk.Tk()
        self.root.withdraw()
        self.root.title('战雷方位指示器')
        self.root.overrideredirect(True)
        self.root.attributes('-transparentcolor', 'black')
        self.root.attributes('-topmost', True)
        self.canvas = tk.Canvas(self.root, bg='black', highlightthickness=0, borderwidth=0)
        self.canvas.pack(fill='both', expand=True)
        self.root.update_idletasks()
        self.hwnd = win32gui.GetAncestor(self.root.winfo_id(), win32con.GA_ROOT)
        style = win32gui.GetWindowLong(self.hwnd, win32con.GWL_EXSTYLE)
        style |= win32con.WS_EX_TRANSPARENT | win32con.WS_EX_NOACTIVATE | win32con.WS_EX_TOOLWINDOW
        win32gui.SetWindowLong(self.hwnd, win32con.GWL_EXSTYLE, style)

    def update(self, session, executor):
        game_window = win32gui.GetForegroundWindow()
        viewport = game_client_area(game_window)
        game_pid = win32process.GetWindowThreadProcessId(game_window)[1] if viewport is not None else None
        if game_pid != self.game_pid:
            if self.pending is not None:
                self.pending.cancel()
                self.pending = None
            self.game_pid = game_pid
            self.data = None
            self.terrain_lookup = TerrainLookup(self.terrain_map)
            self.flight_path = FlightPath()
            self.canvas.delete('all')
        if viewport is None:
            if self.viewport is not None:
                self.root.withdraw()
                self.viewport = None
        else:
            redraw = viewport != self.viewport
            if redraw:
                if self.viewport is None:
                    self.root.deiconify()
                win32gui.SetWindowPos(
                    self.hwnd, win32con.HWND_TOPMOST, *viewport, win32con.SWP_NOACTIVATE
                )
                self.viewport = viewport
            if self.pending is not None and self.pending.done():
                self.data = self.pending.result()
                self.pending = None
                redraw = True
            if self.pending is None:
                self.pending = executor.submit(read_telemetry, session, self.terrain_lookup, self.level_log, game_pid,
                                               self.flight_path)
            if redraw:
                self.draw()
        self.root.after(100, self.update, session, executor)

    def draw(self, *, clear=True):
        if clear:
            self.canvas.delete('all')
        data = self.data
        if data is None:
            return

        _, _, width, height = self.viewport
        center_x = width / 2
        self.draw_heights(data, center_x)
        camera = None
        if data.pitch is not None and data.roll is not None:
            camera = Camera(data.heading or 0.0, data.pitch, self.roll_sign * data.roll,
                            width, height, self.horizontal_fov)
            self.draw_pitch_hud(camera, data.pitch)
            if data.heading is not None and data.velocity is not None:
                self.draw_flight_path(camera, data.velocity)
        if data.heading is None:
            return
        scale = min(800, width) / 180
        self.canvas.create_text(center_x, 25, text=f'{round(data.heading) % 360:03d}°',
                                fill='red', font=('Arial', 10, 'bold'), tags=('compass',))
        self.canvas.create_polygon(center_x, 42, center_x - 7, 33, center_x + 7, 33, fill='red', tags=('compass',))
        for angle in range(0, 360, 10):
            delta = (angle - data.heading + 180) % 360 - 180
            if abs(delta) > 90:
                continue
            x = center_x + delta * scale
            major = angle % 30 == 0
            self.canvas.create_line(x, 54 if major else 60, x, 75, fill='white', width=2 if major else 1, tags=('compass',))
            if major:
                self.canvas.create_text(x, 51, text=str(angle), anchor='s', fill='white', font=('Arial', 8, 'bold'), tags=('compass',))

        closest_airfield = min(data.airfields, key=lambda airfield: airfield.center.distance, default=None)
        closest_bomb = min(data.bomb_targets, key=lambda target: target.distance, default=None)
        has_attitude = camera is not None and data.altitude is not None
        if closest_airfield is not None:
            self.draw_bearing(closest_airfield.center, AIRFIELD_COLOR, data.metric_map, data.heading, center_x, scale)
            if data.metric_map and has_attitude:
                self.draw_runway(closest_airfield, camera, data.altitude)
        for target in sorted(data.bomb_targets, key=lambda target: target.distance, reverse=True):
            highlight = data.metric_map and target is closest_bomb
            color = CLOSEST_BOMB_COLOR if highlight else BOMB_COLOR
            self.draw_bearing(target, color, highlight, data.heading, center_x, scale)
            if data.metric_map and has_attitude:
                self.draw_projected_marker(target, color, self.target_elevation, tags=('compass',))

        if data.impact is not None and has_attitude:
            self.draw_projected_marker(data.impact, 'white', size=12, center_dot=False, tags=('compass',))

    def draw_runway(self, airfield, camera, altitude):
        start, end = airfield.start, airfield.end
        if start is None or end is None:
            return
        center = airfield.center
        elevation = center.elevation
        elevation_label = '海拔未知' if elevation is None else f'海拔 {elevation:.0f} m'
        projection_elevation = elevation if elevation is not None else 0.0
        corners = [camera.transform(east, north, up - altitude)
                   for east, north, up in runway_corners(start, end, self.runway_width, projection_elevation)]
        if not corners:
            return
        edges = [edge for a, b in zip(corners, corners[1:] + corners[:1]) if (edge := camera.clip_edge(a, b))]
        if not edges:
            return
        for start_px, end_px in edges:
            self.canvas.create_line(*start_px, *end_px, fill=AIRFIELD_COLOR, width=2, tags=('runway',))

        center_px = camera.point(center.east, center.north, projection_elevation - altitude)
        if center_px is None:
            points = [point for edge in edges for point in edge]
            center_px = tuple(sum(point[i] for point in points) / len(points) for i in (0, 1))
        elif elevation is not None:
            x, y = center_px
            self.canvas.create_oval(x - 2, y - 2, x + 2, y + 2, fill=AIRFIELD_COLOR, outline='', tags=('runway',))
        length = math.hypot(end.east - start.east, end.north - start.north)
        x, y = center_px
        label = f'距 {format_distance(center.distance)}  跑道 {format_distance(length)}  {elevation_label}'
        self.canvas.create_text(x, y - 14, text=label,
                                fill=AIRFIELD_COLOR, font=('Arial', 9, 'bold'), tags=('runway',))

    def draw_pitch_hud(self, camera, pitch):
        for angle, wings, labels in pitch_rungs(camera, pitch):
            dash = (4, 3) if angle < 0 else ()
            for left, right in wings:
                self.canvas.create_line(*left, *right, fill=PITCH_COLOR, dash=dash,
                                        width=2 if angle == 0 else 1, tags=('pitch_hud',))
            for x, y in labels:
                text = f'{angle:+d}' if angle else '0'
                self.canvas.create_text(x, y, text=text, fill=PITCH_COLOR, font=('Arial', 9, 'bold'), tags=('pitch_hud',))
        x, y = camera.cx, camera.cy
        for sign in (-1, 1):
            self.canvas.create_line(x + sign * 38, y, x + sign * 27, y, x + sign * 24, y + 4,
                                    fill=PITCH_COLOR, width=2, tags=('pitch_hud',))

    def draw_flight_path(self, camera, velocity):
        point = camera.point(*velocity)
        if point is None:
            return
        x, y = point
        color = '#82f2ff'
        tag = ('flight_path',)
        self.canvas.create_oval(x - 7, y - 7, x + 7, y + 7, outline=color, width=2, tags=tag)
        self.canvas.create_line(x - 17, y, x - 7, y, fill=color, width=2, tags=tag)
        self.canvas.create_line(x + 7, y, x + 17, y, fill=color, width=2, tags=tag)
        self.canvas.create_line(x, y - 15, x, y - 7, fill=color, width=2, tags=tag)

    def draw_projected_marker(self, target, color, elevation_override=None, *, size=9, center_dot=True, tags=()):
        data = self.data
        _, _, width, height = self.viewport
        elevation = elevation_override if elevation_override is not None else (target.elevation or 0.0)
        position = project_target(
            target, elevation - data.altitude, data.heading,
            data.pitch, self.roll_sign * data.roll, width, height, self.horizontal_fov,
        )
        if position is None:
            return
        x, y = position
        self.canvas.create_polygon(x, y - size, x + size, y, x, y + size, x - size, y,
                                   fill='', outline=color, width=2, tags=tags)
        if center_dot:
            self.canvas.create_oval(x - 2, y - 2, x + 2, y + 2, fill=color, outline='', tags=tags)

    def draw_heights(self, data, center_x):
        labels = []
        if data.altitude is not None:
            labels.append(f'海拔 {data.altitude:.0f} m')
        agl = data.height_above_surface
        if agl is not None:
            source = '无线电' if data.radio_altitude is not None else '估算'
            labels.append(f'离地 {agl:.0f} m（{source}）')
        if data.surface_elevation is not None:
            labels.append(f'地表 {data.surface_elevation:.0f} m')
        if labels:
            self.canvas.create_text(center_x, 116, text='    '.join(labels), fill='white', font=('Arial', 10, 'bold'), tags=('compass',))

    def draw_bearing(self, target, color, show_distance, heading, center_x, scale):
        delta = (target.bearing - heading + 180) % 360 - 180
        if abs(delta) > 90:
            return
        x = center_x + delta * scale
        self.canvas.create_polygon(x, 78, x - 6, 88, x + 6, 88, fill=color, tags=('compass',))
        if show_distance:
            self.canvas.create_text(x, 91, text=format_distance(target.distance), anchor='n',
                                    fill=color, font=('Arial', 9, 'bold'), tags=('compass',))

    def run(self):
        with requests.Session() as session, ThreadPoolExecutor(max_workers=1) as executor:
            self.root.after(0, self.update, session, executor)
            self.root.mainloop()


def main():
    parser = argparse.ArgumentParser(description='战雷方位指示器')
    parser.add_argument('--horizontal-fov', type=float, default=108, help='水平视场角，单位为度（默认 108）')
    parser.add_argument('--target-elevation-m', type=float, help='手动覆盖目标海拔，单位为米')
    parser.add_argument('--terrain-map', choices=LEVELS, metavar='关卡文件名', help='手动指定高程网格，使用关卡文件名（不含 .bin）')
    parser.add_argument('--game-dir', type=Path, help='手动指定游戏安装目录，用于定位关卡日志')
    parser.add_argument('--runway-width-m', type=float, default=DEFAULT_RUNWAY_WIDTH,
                        help='跑道轮廓估算宽度（米，默认 60）')
    parser.add_argument('--invert-roll', action='store_true', help='反转遥测滚转方向')
    args = parser.parse_args()
    if not 0 < args.horizontal_fov < 180:
        parser.error('--horizontal-fov 必须在 0 到 180 度之间')
    if args.target_elevation_m is not None and not math.isfinite(args.target_elevation_m):
        parser.error('--target-elevation-m 必须是有限数值')
    if not math.isfinite(args.runway_width_m) or args.runway_width_m <= 0:
        parser.error('--runway-width-m 必须是有限的正数')

    # Keep Win32 client coordinates and Tk drawing coordinates in the same pixel space.
    ctypes.windll.user32.SetProcessDpiAwarenessContext(ctypes.c_void_p(-4))
    print('战雷方位指示器已启动，切换到游戏窗口显示。按 Ctrl+C 退出。')
    try:
        AzimuthHUD(args.horizontal_fov, args.target_elevation_m, args.invert_roll,
                   args.terrain_map, args.game_dir, args.runway_width_m).run()
    except KeyboardInterrupt:
        pass


if __name__ == '__main__':
    main()
