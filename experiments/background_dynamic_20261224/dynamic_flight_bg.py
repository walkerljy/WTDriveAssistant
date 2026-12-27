"""EXPERIMENT COPY of src.flight_v2.dynamic_flight (2026-12-24).

Test hypothesis: the dynamic controller can keep flying while War Thunder is
not the foreground window. Production code is untouched; this copy lets the
App find the game window without requiring foreground and keeps the vJoy
output loop alive while another app has focus. The overlay is hidden while
the game is in the background, and F9 mouse steering is ignored then.

Dynamic single-player sorties: takeoff, nearest target, strike, RTB, land, repeat.

The static route workbench compiles a route ahead of time. This controller builds
the mission online from 8111 telemetry: target and airfield choices are refreshed
from map_obj.json, and no route file needs to be published.
"""
import math
import random
import time
from dataclasses import dataclass, replace

import sys

import win32con
import win32gui
import win32process

from tools.compass.impact_prediction import predict_impact
from tools.compass.runway_heights import runways

from src.flight_v2 import runtime as _runtime
from src.flight_v2.console import log
from src.flight_v2.autopilot import Autopilot, CircuitApp, Runway
from src.flight_v2.geometry import axes, clamp, minimum_runway, wrap
from src.flight_v2.quick_turn import QuickTurn
from src.flight_v2.telemetry import number
from src.flight_v2.tracking import BOMB_TARGET_TYPES


def war_thunder_window():
    """Top-level visible War Thunder window, whether or not it is foreground."""
    found = []

    def collect(hwnd, _):
        if win32gui.IsWindowVisible(hwnd) and win32gui.GetClassName(hwnd) == 'DagorWClass':
            title = win32gui.GetWindowText(hwnd).partition(' - ')[0]
            if title in {'War Thunder', '战争雷霆'}:
                found.append(hwnd)
        return True

    win32gui.EnumWindows(collect, None)
    return found[0] if found else None


def war_thunder_area():
    """Like runtime.client_area, but does NOT require War Thunder to be foreground."""
    hwnd = war_thunder_window()
    if not hwnd or win32gui.IsIconic(hwnd):
        return None
    _, _, width, height = win32gui.GetClientRect(hwnd)
    x, y = win32gui.ClientToScreen(hwnd, (0, 0))
    if width < 1 or height < 1:
        return None
    return (win32process.GetWindowThreadProcessId(hwnd)[1], x, y, width, height)


def game_in_foreground():
    hwnd = war_thunder_window()
    return bool(hwnd) and win32gui.GetForegroundWindow() == hwnd


# runtime.App.tick resolves client_area in its own module globals. Redirect it
# only for this experiment process so the original controller keeps its guard.
_runtime.client_area = war_thunder_area


TARGET_CHECK_SECONDS = 1.0
RESPAWN_CHECK_SECONDS = 10.0
TOUCHDOWN_OFFSET = 480.0
TOUCHDOWN_LONGITUDINAL_SCATTER = 30.0
TOUCHDOWN_LATERAL_SCATTER = 10.0
RUNWAY_END_MARGIN = 150.0
PROCEDURE_EXTEND = 6000.0
START_ZONE_M = 250.0
TURN_ALIGNMENT_RAD = math.radians(75)
GO_AROUND_HEIGHT_M = 200.0
GO_AROUND_DISTANCE_M = 3000.0
COURSE_SLEW_DEG = 25.0
PROCEDURE_COURSE_RATE_DEG = 20.0
FINAL_COURSE_RATE_DEG = 30.0
SHARP_TURN_BANK_DEG = 50.0
RADAR_LANDING_HEIGHT_M = 50.0
GROUND_RADAR_HEIGHT_M = 3.5
GROUND_IDLE_IAS_MAX = 15.0
BOMB_IAS_KMH = 600.0
BAY_OPEN_SECONDS = 2.0
MAX_CRUISE_LEG_M = 10000


def transition_height(base, target, seconds):
    duration = max(35, 1.5*abs(base-target)/(7 if target > base else 5))
    t = clamp(seconds/duration, 0, 1)
    return target + (base-target)*t*t*(3-2*t)


def map_height(grid, start, end=None):
    relief = grid.local_relief(start, end) if grid is not None else None
    if relief is None:
        return 1500
    if end is None:
        relief *= 2
    for height in (200, 500, 1000):
        if relief <= height:
            return height
    return 1500


@dataclass(frozen=True)
class DynamicOptions:
    cruise_altitude: float | None = None
    altitude_mode: str = 'agl'       # 'agl' = radio/radar altitude, 'msl' = sea-level altitude
    cruise_throttle: float = 96.0
    speed_limit: float = 600.0       # IAS km/h; 0 disables the cap
    approach_distance: float = 5000.0
    bomb_run_distance: float = 5000.0
    drop_count: int = 2
    glide_angle: float = 5.0
    target_check_interval: float = TARGET_CHECK_SECONDS
    respawn_check_interval: float = RESPAWN_CHECK_SECONDS
    bay_button: int = 11
    touchdown: float = TOUCHDOWN_OFFSET
    touchdown_longitudinal_scatter: float = TOUCHDOWN_LONGITUDINAL_SCATTER
    touchdown_lateral_scatter: float = TOUCHDOWN_LATERAL_SCATTER
    runway_end_margin: float = RUNWAY_END_MARGIN

    def __post_init__(self):
        def check(value, name, low, high):
            if type(value) not in (int, float) or not math.isfinite(value) or not low <= value <= high:
                raise ValueError(f'{name} 须在 {low:g} 至 {high:g} 之间')
        if self.altitude_mode not in ('agl', 'msl'):
            raise ValueError('高度模式须为 agl 或 msl')
        low, high = (20, 5000) if self.altitude_mode == 'agl' else (-500, 15000)
        if self.cruise_altitude is not None:
            check(float(self.cruise_altitude), '巡航高度', low, high)
        check(float(self.cruise_throttle), '固定油门', 0, 110)
        check(float(self.speed_limit), '限速', 0, 1200)
        if self.speed_limit and self.speed_limit < 150:
            raise ValueError('限速为 0（关闭）或至少 150 km/h')
        check(float(self.approach_distance), '进场距离', 1500, 30000)
        check(float(self.bomb_run_distance), '轰炸平飞段长度', 500, 30000)
        if type(self.drop_count) is not int or self.drop_count < 1:
            raise ValueError('投放次数须为正整数')
        check(float(self.glide_angle), '下滑角', 1, 10)
        check(float(self.target_check_interval), '目标检查间隔', .1, 3600)
        check(float(self.respawn_check_interval), '重生检查间隔', .1, 3600)
        if type(self.bay_button) is not int or not 0 <= self.bay_button <= 128:
            raise ValueError('弹舱键须在 0 至 128 之间')
        if self.bay_button in (1, 3, 4, 5, 7, 8, 9, 10, 12, 13, 15, 16):
            raise ValueError('弹舱键与已知 C1 功能冲突')
        check(float(self.touchdown), '接地参考距离', 100, 800)
        check(float(self.touchdown_longitudinal_scatter), '接地前后散布', 0, 500)
        check(float(self.touchdown_lateral_scatter), '接地左右散布', 0, 100)
        check(float(self.runway_end_margin), '接地距跑道端余量', 0, 1000)


@dataclass(frozen=True)
class BombPoint:
    x: float
    y: float
    east: float
    north: float
    distance: float

    @property
    def key(self):
        return round(self.x, 6), round(self.y, 6)


@dataclass(frozen=True)
class LandingOption:
    runway: Runway
    strip_index: int
    reverse: bool
    airport_distance: float
    threshold_distance: float


@dataclass(frozen=True)
class ApproachPlan:
    runway: Runway
    strip_index: int
    reverse: bool
    join_east: float
    join_north: float
    join_distance: float
    join_altitude: float
    airport_distance: float
    threshold_distance: float
    mountain: bool = False


def map_to_world(sample, x, y):
    (low, high) = sample.map_key[:2]
    return low[0] + x * (high[0] - low[0]), high[1] - y * (high[1] - low[1])


def terrain_elevation(grid, bounds, east, north):
    if grid is None:
        return None
    (low, high) = bounds
    u = (east - low[0]) / (high[0] - low[0])
    v = (high[1] - north) / (high[1] - low[1])
    try:
        return grid.surface_at((u, v), bounds)
    except (AttributeError, TypeError, ValueError):
        return None


def terrain_course(s, grid, bounds, destination, clearance, previous=None):
    """Compare short, bank-limited paths and propagate ridge heights back to now."""
    east, north = destination
    direct = math.atan2(east-s.east, north-s.north)
    distance = math.hypot(east-s.east, north-s.north)
    speed = max(40, s.tas/3.6)
    horizon = min(75, math.ceil(distance/speed))
    reserve = min(clearance, 300)
    # At low altitude the aircraft is already climbing. Don't penalise all
    # headings for the same initial shortfall immediately after takeoff.
    initial = min(reserve, s.agl) if s.agl is not None else reserve

    def predict(heading):
        x, y, yaw, bank = s.east, s.north, s.yaw, s.roll
        floor = -math.inf
        preview = None
        for sec in range(1, horizon+1):
            aim = heading if sec <= 40 else math.atan2(east-x, north-y)
            limit = math.radians(50 if abs(wrap(aim-yaw)) > math.radians(25) else 32)
            demand = clamp(1.6*wrap(aim-yaw), -limit, limit)
            bank += clamp(demand-bank, -.32, .32)
            yaw += 9.81*math.tan(bank)/speed
            de, dn = math.sin(yaw), math.cos(yaw)
            x += speed*de
            y += speed*dn
            if sec == min(40, horizon):
                preview = (x, y)
            for side in (0, -200, 200):
                z = terrain_elevation(grid, bounds, x+side*dn, y-side*de)
                if z is None:
                    return None
                margin = min(reserve, initial+3*sec)
                floor = max(floor, z + margin - 7*max(0, sec-5))
        return floor, preview

    straight = predict(direct)
    if straight is None:
        return direct, -math.inf, None
    best_floor = straight[0]
    best_heading, waypoint = direct, None
    if best_floor <= s.height or distance < max(3000, speed*30):
        return best_heading, best_floor, waypoint
    best_cost = best_floor - s.height
    for angle in (s.yaw, *(direct+math.radians(d) for d in (-15,15,-30,30,-45,45,-60,60))):
        candidate = predict(angle)
        if candidate is None:
            continue
        floor, point = candidate
        cost = max(0, floor-s.height) + 100*abs(wrap(angle-direct))
        if previous is not None:
            cost += 45*abs(wrap(angle-previous))
        if cost < best_cost:
            best_cost, best_heading, best_floor, waypoint = cost, angle, floor, point
    return best_heading, best_floor, waypoint


def bomb_targets(sample, objects):
    """All live bombing points as absolute map metres with range from sample."""
    if sample is None or not isinstance(objects, list):
        return []
    result = []
    seen = set()
    for obj in objects:
        if not isinstance(obj, dict) or obj.get('type') not in BOMB_TARGET_TYPES:
            continue
        x, y = number(obj, 'x'), number(obj, 'y')
        if x is None or y is None or not (0 <= x <= 1 and 0 <= y <= 1):
            continue
        key = round(x, 6), round(y, 6)
        if key in seen:
            continue
        seen.add(key)
        east, north = map_to_world(sample, x, y)
        distance = math.hypot(east - sample.east, north - sample.north)
        if math.isfinite(distance):
            result.append(BombPoint(x, y, east, north, distance))
    return result


def nearest_target(targets):
    return min(targets, key=lambda target: target.distance, default=None)


def forward_target(s, targets):
    def ahead(t):
        bearing = math.atan2(t.east - s.east, t.north - s.north)
        return t.distance > 0 and abs(wrap(bearing - s.yaw)) <= math.radians(10) + 1e-9
    return nearest_target(t for t in targets if ahead(t))


def airfield_endpoints(sample, objects):
    """(ordinal, A-east, A-north, B-east, B-north) for friendly airfields."""
    if sample is None or not isinstance(objects, list):
        return []
    result = []
    for obj in objects:
        if not isinstance(obj, dict) or obj.get('type') != 'airfield' or obj.get('color') != '#174DFF':
            continue
        values = [number(obj, key) for key in ('sx', 'sy', 'ex', 'ey')]
        if None in values:
            continue
        sx, sy, ex, ey = values
        a = map_to_world(sample, sx, sy)
        b = map_to_world(sample, ex, ey)
        if math.dist(a, b) < minimum_runway(sample.model):
            continue
        result.append((len(result), *a, *b))
    return result


def has_friendly_airfield(sample, objects):
    return bool(airfield_endpoints(sample, objects))


def is_airborne(sample):
    if sample is None:
        return False
    if sample.agl is not None:
        return sample.agl > 12
    return sample.ias > 80 or (sample.gear is not None and sample.gear < 50 and sample.ias > 5)


def ground_start_runway(sample, objects):
    """A stationary, aligned aircraft on a friendly runway, as in the circuit mode."""
    if sample is None or sample.ias >= GROUND_IDLE_IAS_MAX or sample.gear is None or sample.gear < 99:
        return None
    if sample.agl is not None and sample.agl > 20:
        return None
    return Runway.find(sample, objects) if isinstance(objects, list) else None


def runway_at_start(sample, objects):
    """Stricter check used after landing: stationary and close to a runway threshold."""
    if sample is None or sample.ias >= GROUND_IDLE_IAS_MAX or sample.gear is None or sample.gear < 99:
        return None
    if sample.agl is not None and sample.agl > 15:
        return None
    strip = Runway.find(sample, objects) if isinstance(objects, list) else None
    if strip is None:
        return None
    x, y, _ = strip.position(sample)
    if -50 <= x <= START_ZONE_M and abs(y) <= 30:
        return strip
    return None


def engagement_kind(sample, objects):
    """'ground' = stop/aligned on runway; 'air' = any usable airborne state."""
    if sample is None or not isinstance(objects, list):
        return None
    if is_airborne(sample):
        return 'air' if has_friendly_airfield(sample, objects) else None
    return 'ground' if ground_start_runway(sample, objects) is not None else None


def choose_landing(sample, objects, grid=None, level=None):
    """Nearest friendly airfield; within it, the runway direction whose start is nearest."""
    if sample is None or not isinstance(objects, list):
        return None
    fallback_height = sample.height - sample.agl if sample.agl is not None else sample.height
    best = None
    for index, ae, an, be, bn in airfield_endpoints(sample, objects):
        length = math.hypot(be - ae, bn - an)
        mid_e, mid_n = (ae + be) / 2, (an + bn) / 2
        # Use the nearer runway end as the airfield's distance from the aircraft.
        airport_distance = min(math.hypot(ae - sample.east, an - sample.north),
                               math.hypot(be - sample.east, bn - sample.north))
        height = runways.lookup(level, (mid_e, mid_n))
        if height is None:
            height = terrain_elevation(grid, sample.map_key[:2], mid_e, mid_n)
        if height is None:
            height = fallback_height
        for reverse in (False, True):
            threshold, far = ((be, bn), (ae, an)) if reverse else ((ae, an), (be, bn))
            heading = math.atan2(far[0] - threshold[0], far[1] - threshold[1])
            threshold_distance = math.hypot(threshold[0] - sample.east, threshold[1] - sample.north)
            score = (airport_distance, threshold_distance, abs(wrap(heading - sample.yaw)), index, reverse)
            if best is None or score < best[0]:
                runway = Runway(threshold[1], threshold[0], heading, length, height)
                option = LandingOption(runway, index, reverse, airport_distance, threshold_distance)
                best = (score, option)
    return best[1] if best else None


def mountain_height(distance):
    """Height above runway. Blend 5 to 10 degrees, then level off for turns."""
    d = clamp(distance, 0, 6800)
    low, high = math.tan(math.radians(5)), math.tan(math.radians(10))
    ramp = clamp(d-800, 0, 800)
    return low*d + (high-low)*(ramp*ramp/1600 + max(0, d-1600))


def build_approach(option, approach_distance, glide_angle, touchdown=TOUCHDOWN_OFFSET,
                   grid=None, bounds=None):
    runway = option.runway
    slope = math.tan(math.radians(glide_angle))
    mountain = False
    if grid is not None and bounds is not None:
        for d in range(1500, 9001, 125):
            for side in (-250, 0, 250):
                z = terrain_elevation(grid, bounds, *landing_aim_point(runway, -d, side))
                if z is not None and z + 150 > runway.height + (d+touchdown)*min(slope, math.tan(math.radians(5))):
                    mountain = True
                    break
            if mountain:
                break
    join_distance = max(9000, approach_distance) if mountain else approach_distance
    join_altitude = runway.height + (mountain_height(join_distance+touchdown) if mountain
                                    else (join_distance + touchdown) * slope)
    join_east = runway.east - math.sin(runway.heading) * join_distance
    join_north = runway.north - math.cos(runway.heading) * join_distance
    return ApproachPlan(runway, option.strip_index, option.reverse, join_east, join_north,
                        join_distance, join_altitude, option.airport_distance, option.threshold_distance, mountain)


def landing_aim_point(runway, touchdown, left):
    """Runway-local (along, left) coordinates back to world east/north."""
    heading = runway.heading
    east = runway.east + math.sin(heading) * touchdown - math.cos(heading) * left
    north = runway.north + math.cos(heading) * touchdown + math.sin(heading) * left
    return east, north


def bomb_corridor(c, s, target, run):
    """Choose an inbound valley before committing to the final straight."""
    direct = math.atan2(target.east-s.east, target.north-s.north)
    length = max(16000, run+10000)
    if c.grid is None or c.bounds is None or target.distance < length*1.5:
        return direct, None
    ground = terrain_elevation(c.grid, c.bounds, target.east, target.north)
    if ground is None:
        return direct, None
    height = map_height(c.grid, (target.east, target.north))
    level = ground + height
    best, course, gate = math.inf, direct, None
    for deg in sorted(range(-60, 61, 5), key=abs):
        angle = direct + math.radians(deg)
        de, dn = math.sin(angle), math.cos(angle)
        x, y = target.east-length*de, target.north-length*dn
        approach = math.hypot(x-s.east, y-s.north)
        # Include both sides of the turn-in and the climb needed before entry.
        worst = 0
        for d in range(0, round(length)+1, 400):
            alt = level - min(.2*height, max(0, d-run)*.035)
            for side in (-400, 0, 400):
                z = terrain_elevation(c.grid, c.bounds, target.east-d*de+side*dn,
                                      target.north-d*dn-side*de)
                if z is None:
                    worst = math.inf
                    break
                worst = max(worst, z + min(1100, height*.75) - alt)
            if worst == math.inf:
                break
        if not deg and worst == 0:
            return direct, None
        # Prefer a short diversion once the last 16 km have adequate clearance.
        cost = worst + .025*(approach + length - target.distance)
        if cost < best:
            best, course, gate = cost, angle, (x, y) if deg else None
    return course, gate


def disk_offset(rng):
    angle = rng.random()*math.tau
    radius = math.sqrt(rng.random())
    return radius*math.cos(angle), radius*math.sin(angle)


def cruise_midpoint(s, end, heading, offset):
    """Quadratic P(0)=start, P(1)=end, with terminal tangent along the next leg."""
    dx, dy = end[0]-s.east, end[1]-s.north
    length = math.hypot(dx, dy)
    if length < MAX_CRUISE_LEG_M:
        return None
    # P(.5) = .25*start + .75*end - .25*P'(1), plus a uniform disk of diameter L/5.
    de, dn = math.sin(heading), math.cos(heading)
    # Shorten the tangent on reversals so the scattered point stays before the end.
    tangent = length + .5*min(0, dx*de + dy*dn)
    return (s.east + .75*dx - .25*tangent*de + .1*length*offset[0],
            s.north + .75*dy - .25*tangent*dn + .1*length*offset[1])


def cruise_legs(c, sample, end, heading, seed, gate=None):
    rng = random.Random(seed)
    legs = []

    def split(s, finish, course, straight=False):
        start = (s.east, s.north)
        if math.dist(start, finish) < MAX_CRUISE_LEG_M:
            height = c.options.cruise_altitude
            if height is None:
                height = map_height(c.grid, start, finish) if c.options.altitude_mode == 'agl' else 1500
            legs.append((start, finish, height))
            return
        if straight:
            mid = ((s.east+finish[0])/2, (s.north+finish[1])/2)
        else:
            mid = cruise_midpoint(s, finish, course, disk_offset(rng))
        split(s, mid, math.atan2(finish[0]-mid[0], finish[1]-mid[1]), straight)
        split(replace(s, east=mid[0], north=mid[1]), finish, course, straight)

    split(sample, gate or end, heading)
    if gate:
        split(replace(sample, east=gate[0], north=gate[1]), end, heading, True)
    return tuple(legs)


def cruise_nodes(legs, gate=None):
    return [('山谷入口' if point == gate else '巡航中间点', 'turn', *point)
            for _, point, _ in legs[:-1]]


def planned_route_nodes(controller, sample, objects):
    """Read-only route preview for the overlay; changes with live targets/phase."""
    current = ('当前位置', 'current', sample.east, sample.north)
    c = controller
    phase = c.phase
    if c.detour and (phase == '返航' or (phase == '前往目标' and not c.bomb_run)):
        via = [('绕山', 'turn', *c.detour)]
    else:
        via = []
    if phase in ('启动', '滑跑', '爬升', '一边'):
        target = nearest_target(bomb_targets(sample, objects))
        if target is None:
            return [current]
        run = c.options.bomb_run_distance
        angle, gate = bomb_corridor(c, sample, target, run)
        entry = (target.east - math.sin(angle)*run, target.north - math.cos(angle)*run)
        via = cruise_nodes(cruise_legs(c, sample, entry, angle, c.out_seed, gate), gate)
        return [current, *via, ('轰炸入口', 'entry', *entry), ('轰炸目标', 'target', target.east, target.north)]
    via.extend(cruise_nodes(c.legs, c.bomb_gate))
    if phase == '前往目标' and c.bomb_target is not None:
        nodes = [current, *via]
        if not c.bomb_run and c.bomb_entry is not None:
            nodes.append(('轰炸入口', 'entry', *c.bomb_entry))
        nodes.append(('轰炸目标', 'target', c.bomb_target.east, c.bomb_target.north))
        return nodes
    if c.arrival is not None and phase in ('返航', '等待机场', '程序转弯', '五边', '拉平', '复飞'):
        aim = landing_aim_point(c.arrival.runway, c.landing_touchdown, c.landing_left)
        if phase in ('返航', '等待机场'):
            return [current, *via, ('进近入口', 'join', c.arrival.join_east, c.arrival.join_north),
                    ('落点', 'landing', *aim)]
        if phase == '程序转弯' and not c.turn_inbound and c.turn_point is not None:
            return [current, ('转弯点', 'turn', *c.turn_point), ('落点', 'landing', *aim)]
        if phase == '复飞':
            return [current, ('进近入口', 'join', c.arrival.join_east, c.arrival.join_north),
                    ('落点', 'landing', *aim)]
        if phase in ('五边', '拉平'):
            return [current, ('落点', 'landing', *aim)]
    return [current]


class DynamicPilot(Autopilot):
    """State machine layered on the proven ground roll, landing and inner-loop code."""
    # Released while waiting for a respawn: keep the waiting state across telemetry
    # faults/loading gaps. Explicit user or window releases cancel automatic restart.
    stopped_ias = GROUND_IDLE_IAS_MAX

    @property
    def pitch_floor(self):
        return -14 if self.phase == '五边' and self.arrival and self.arrival.mountain else -8

    _MANUAL_RELEASES = ('已手动退出接管，等待新遥测', '切换窗口，等待遥测',
                        '游戏离开前台，退出接管', '未找到可用友方机场')

    def __init__(self, *args, **kwargs):
        super().__init__(*args, **kwargs)
        self.options = DynamicOptions()
        self._rng = random.Random()
        self.grid = None
        self.map_level = None
        self.bounds = None
        self.bay = None
        self.drops = 0
        self._reset_dynamic()

    def _announce(self):
        log('动态航线：' + self.note)

    def _reset_dynamic(self):
        self.plan_epoch = object()
        self.pending_drops = 0
        self.out_seed = self._rng.getrandbits(64)
        self.return_seed = self._rng.getrandbits(64)
        self.expected_altitude = None
        self.local_height = 1500
        self.local_due = -math.inf
        self.legs = ()
        self.manual_mouse = False
        self.bomb_target = None
        self.bomb_entry = None
        self.bomb_run = False
        self.bomb_heading = None
        self.bomb_gate = None
        self.impact_error = None
        self.bomb_level_altitude = None
        self.bomb_passed_armed = False
        self.arrival = None
        self.landing_touchdown = self.options.touchdown
        self.landing_left = 0.0
        self.course_pointer = None
        self.course_last_at = None
        self.turn_inbound = False
        self.next_target_check = None
        self.next_airport_check = None
        self.airborne_task = False
        self.awaiting_respawn = False
        self.respawn_confirmed = False
        self.landed_at = None
        self.next_respawn_check = None
        self.filtered_ground = None
        self.ground_at = None
        self.detour = None
        self.terrain_destination = None
        self.terrain_heading = None
        self.terrain_due = 0
        self.brake_side = 0
        self.brake_check = 0
        self.turn_point = None
        self.turn_start_alt = None
        self.turn_start_dist = None
        self.turn_target_alt = None
        self.go_start = None
        self.note = ''
        self.bank_limit = 32

    def _objects(self):
        raw = self.raw
        objects = getattr(raw, 'objects', None)
        return objects if isinstance(objects, list) else []

    def inhibit(self, sample):
        # The circuit controller only allows ground starts. Dynamic mode also accepts
        # an airborne aircraft, so
        # skip Autopilot.inhibit's ground-only check while keeping the model guard.
        fault = QuickTurn.inhibit(self, sample)
        if fault:
            return fault
        if None in (sample.gear, sample.flaps, sample.vy):
            return '等待起落架、襟翼和飞行数据'
        return None

    def stationary_allowed(self, sample):
        # 8111 may report residual wind/idle IAS of 6-14 km/h while the aircraft
        # is parked on the runway. Treat that as stationary so frozen map frames
        # do not reset readiness as "paused", and so F8 can engage.
        return sample.ias < GROUND_IDLE_IAS_MAX and (
            not self.engaged or self.phase in ('启动', '滑跑', '刹车', '停稳'))

    def release(self, reason):
        preserve = (self.awaiting_respawn or self.respawn_confirmed) and reason not in self._MANUAL_RELEASES
        self.pending_drops = 0
        super().release(reason)
        if not preserve:
            self.awaiting_respawn = False
            self.respawn_confirmed = False
            self.manual_mouse = False

    def enter_mouse_control(self):
        """Old V2-style mouse steering: vJoy stays engaged, target comes from the mouse."""
        self._reset_dynamic()
        self.manual_mouse = True
        self.phase = '鼠标操控'
        if self.orientation is not None:
            self.target = axes(self.orientation)[0]
        joy = getattr(self, 'joy', None)
        if joy is not None:
            joy.throttle_stop()
        self.drive = 0
        self.note = '鼠标指挥目标方向（vJoy 保持）；油门交回手动'

    def begin_ground(self, joystick):
        Autopilot.start(self, joystick)
        self.bay = None
        self.drops = 0
        self.takeoff_power = self.options.cruise_throttle
        self._reset_dynamic()

    def begin_airborne(self, joystick, sample=None):
        s = sample or self.previous
        Autopilot.start(self, joystick)
        self.engine_pressed = True       # already flying: never touch the starter
        self.takeoff_power = self.options.cruise_throttle
        self._reset_dynamic()
        objects = self._objects()
        if not has_friendly_airfield(s, objects):
            return False
        target = forward_target(s, bomb_targets(s, objects))
        if target is None:
            return self._start_rtb(s, '空中启动，前方 ±10° 无目标，直接返场')
        self.airborne_task = True
        self.strip = choose_landing(s, objects, self.grid, self.map_level).runway
        return self._start_outbound(s, target)

    def _ground_here(self, s):
        if self.grid is not None and self.bounds is not None:
            ground = terrain_elevation(self.grid, self.bounds, s.east, s.north)
            if ground is not None:
                return ground
        if s.agl is not None:
            return s.height - s.agl
        return None

    @property
    def cruise_height(self):
        override = self.options.cruise_altitude
        if override is not None:
            return override
        return self.legs[0][2] if self.legs else self.local_height

    def _cruise_profile(self, s):
        """Smooth terrain elevation, keeping the raw clearance floor separate."""
        here = self._ground_here(s)
        if self.options.altitude_mode == 'msl':
            return self.cruise_height, here + 30 if here is not None else -math.inf
        ground = s.height - s.agl if s.agl is not None else here
        if ground is None:
            return s.height, -math.inf
        if not self.legs and self.options.cruise_altitude is None and s.at >= self.local_due:
            self.local_height = map_height(self.grid, (s.east, s.north))
            self.local_due = s.at + 1
        clearance = self.cruise_height
        floor = ground + min(30, clearance)
        if self.grid is not None and self.bounds is not None and here is not None:
            # Triangular spatial filter centred three seconds ahead.
            speed = s.tas / 3.6
            track = s.yaw
            if None not in (s.map_dx, s.map_dy) and (s.map_dx or s.map_dy):
                track = math.atan2(s.map_dx, -s.map_dy)
            de, dn = speed * math.sin(track), speed * math.cos(track)
            total = weight = 0
            for sec in range(-3, 10):
                z = terrain_elevation(self.grid, self.bounds, s.east + de*sec, s.north + dn*sec)
                if z is None:
                    continue
                w = 7 - abs(sec - 3)
                total += w * z
                weight += w
                if sec >= 0:
                    floor = max(floor, z + min(30, clearance) - 6*sec)
            if weight:
                ground = total / weight
        # Filter elevation rather than AGL so pitch corrections have no added lag.
        if self.ground_at is None or s.at - self.ground_at > 5:
            self.filtered_ground = ground
            self.filtered_clearance = clearance
        else:
            self.filtered_ground += (ground - self.filtered_ground) * (1 - math.exp(-(s.at-self.ground_at)/3))
            self.filtered_clearance += (clearance-self.filtered_clearance)*(1-math.exp(-(s.at-self.ground_at)/8))
        self.ground_at = s.at
        return self.filtered_ground + self.filtered_clearance, floor

    def _desired_msl(self, s):
        return max(self._cruise_profile(s))

    @property
    def midpoint(self):
        return self.legs[0][1] if len(self.legs) > 1 else None

    def _cruise_leg(self, s, end):
        here = (s.east, s.north)
        while self.midpoint:
            (a, b), point, _ = self.legs[0]
            x, y = point
            radius = self._capture_radius(s)
            if point == self.bomb_gate:
                turn = min(math.radians(80), abs(wrap(self.bomb_heading-s.yaw)))
                speed = s.tas/3.6
                radius = max(radius, speed**2 / (9.81*math.tan(math.radians(30))) * math.tan(turn/2) + 4*speed)
            if math.dist(here, point) > radius and (x-s.east)*(x-a)+(y-s.north)*(y-b) > 0:
                break
            if point == self.bomb_gate:
                self.bomb_gate = None
            self.legs = self.legs[1:]
        destination = self.midpoint or end
        remaining = math.dist(here, destination) + sum(math.dist(a,b) for a,b,_ in self.legs[1:])
        return destination, remaining

    def _terrain_leg(self, s, destination):
        direct = math.atan2(destination[0]-s.east, destination[1]-s.north)
        if self.grid is None or self.bounds is None:
            self.detour = None
            return direct, -math.inf
        if destination != self.terrain_destination or s.at >= self.terrain_due:
            previous = self.terrain_heading if destination == self.terrain_destination else None
            clearance = min(300, .75*self.cruise_height) if self.options.altitude_mode == 'agl' else 150
            self.terrain_heading, self.ridge_floor, self.detour = terrain_course(
                s, self.grid, self.bounds, destination, clearance, previous)
            self.terrain_destination = destination
            self.terrain_due = s.at + 1
        return (self.terrain_heading if self.detour else direct), self.ridge_floor

    def _cruise_vy(self, s):
        error = self._desired_msl(s) - s.height
        return clamp(error * .17, -7, 10)

    def _fixed_power(self, s, distance=None, vy=0):
        target = self.options.cruise_throttle
        limit = self.options.speed_limit
        if limit and s.ias > limit - 25:
            target -= max(0, s.ias - (limit - 25)) * 3.0
            target -= max(0, self.accel) * .5
        if distance is not None:
            # Reserve a straight stabilisation segment and engine response time.
            free = max(0, distance - self._capture_radius(s) - 1500 - 3*s.tas/3.6)
            approach = self.final + 35
            decel = .65
            excess = max(0, s.height - self.arrival.join_altitude)
            budget = max(0, decel*free - 9.81*excess)
            # Dissipation is in true airspeed, while the throttle tracks IAS.
            ratio = max(1, s.tas / max(s.ias, 1))
            ceiling = math.sqrt(approach**2 + 2*budget*(3.6/ratio)**2)
            trim = 55 - 5*self.accel + 2*vy - min(25, ceiling - approach)
            target = min(target, trim + 2*(ceiling - s.ias))
        self.power(clamp(target, 0, self.options.cruise_throttle))

    def _landing_height(self, s, computed):
        # The exported runway elevation can differ from the game's actual elevation.
        # Near the ground, trust the 8111 radio altimeter for flare/touchdown logic.
        if self.phase in ('五边', '拉平', '复飞') and s.agl is not None and s.agl < RADAR_LANDING_HEIGHT_M:
            return s.agl
        return computed

    def flight_height(self, s, x, y, h):
        return self._landing_height(s, h)

    def touchdown_reached(self, s, h):
        x, y, _ = self.strip.position(s)
        if not (0 <= x <= self.strip.length and abs(y) <= 45):
            return False
        # 8111 reports roughly 1.96 m of radio altitude even when parked on the
        # runway, so the computed h<=0.3 test alone would never fire. Below the
        # low-altitude radar regime, treat <=3.5 m rad-alt with gear down as
        # touchdown so the wheel-brake phase starts at the actual landing point.
        if h <= .3:
            return True
        return (self.phase in ('五边', '拉平') and s.agl is not None
                and s.gear is not None and s.gear >= 99 and s.agl <= GROUND_RADAR_HEIGHT_M)

    def _slew_course(self, s, desired, rate_deg):
        """Move the commanded aim direction gradually instead of flipping it instantly."""
        if self.course_pointer is None or self.course_last_at is None:
            if self.course_pointer is None:
                self.course_pointer = s.yaw
            self.course_last_at = s.at
            return self.course_pointer
        dt = s.at - self.course_last_at
        if dt <= 0:
            return self.course_pointer
        dt = min(dt, .25)
        self.course_last_at = s.at
        step = math.radians(rate_deg) * dt
        delta = wrap(desired - self.course_pointer)
        self.course_pointer = wrap(self.course_pointer + clamp(delta, -step, step))
        return self.course_pointer

    def _cruise_bank(self, s, course, base=32):
        if abs(wrap(course - s.yaw)) > math.radians(25):
            return max(base, SHARP_TURN_BANK_DEG)
        return base

    def _set_bomb_target(self, s, target):
        self.bomb_target = target
        self.bomb_run = False
        ground = terrain_elevation(self.grid, self.bounds, target.east, target.north)
        self.bomb_level_altitude = ground + map_height(self.grid, (target.east, target.north)) if ground is not None else None
        self.bomb_passed_armed = False
        run = self.options.bomb_run_distance
        self.bomb_heading, self.bomb_gate = bomb_corridor(self, s, target, run)
        ux, uy = math.sin(self.bomb_heading), math.cos(self.bomb_heading)
        if self.airborne_task:
            run = min(run, target.distance)
        self.bomb_entry = (target.east - ux * run, target.north - uy * run)
        self.legs = cruise_legs(self, s, self.bomb_entry, self.bomb_heading, self.out_seed, self.bomb_gate)
        self._open_bay(s)

    def _landing_scatter(self, runway):
        opts = self.options
        margin = opts.runway_end_margin
        low, high = margin, runway.length - margin
        if high < low:
            low = high = runway.length / 2
        touchdown = opts.touchdown + self._rng.uniform(
            -opts.touchdown_longitudinal_scatter, opts.touchdown_longitudinal_scatter)
        touchdown = clamp(touchdown, low, high)
        left = self._rng.uniform(-opts.touchdown_lateral_scatter, opts.touchdown_lateral_scatter)
        return touchdown, left

    # ----- mission decisions -------------------------------------------------
    def _start_outbound(self, s, target=None):
        if target is None:
            target = nearest_target(bomb_targets(s, self._objects()))
        if target is None:
            self.bomb_target = None
            self.bomb_entry = None
            self.bomb_run = False
            self.note = '未找到轰炸目标，直接返航'
            self._announce()
            self._start_rtb(s)
            return False
        self._set_bomb_target(s, target)
        self.phase = '前往目标'
        self.next_target_check = s.at + self.options.target_check_interval
        self.note = f'最近轰炸目标 {self.bomb_target.distance / 1000:.1f} km'
        self._announce()
        return True

    def _refresh_target(self, s):
        self.next_target_check = s.at + self.options.target_check_interval
        fresh = bomb_targets(s, self._objects())
        replacement = nearest_target(fresh)
        if replacement is not None:
            current = next((t for t in fresh if self.bomb_target and t.key == self.bomb_target.key), None)
            if current and current.distance <= replacement.distance:
                self.bomb_target = current
                return True
            # A replacement can be behind us. Rebuild the full straight approach.
            self.airborne_task = False
            self._set_bomb_target(s, replacement)
            reason = '发现更近目标' if current else '目标消失'
            self.note = f'{reason}，改飞最近轰炸目标 {replacement.distance / 1000:.1f} km'
            self._announce()
            return True
        self.bomb_target = None
        self.bomb_entry = None
        self.bomb_run = False
        self._start_rtb(s, '目标已消失，无其他轰炸点，返航')
        return False

    def _surface(self, s):
        grid = self.grid
        bounds = self.bounds or s.map_key[:2]
        low, high = bounds
        def surface(east, north):
            if grid is not None:
                return terrain_elevation(grid, bounds, s.east + east, s.north + north)
            return s.height - s.agl if s.agl is not None else None
        return surface, bounds, grid

    def bay_status(self, s):
        if not self.options.bay_button:
            return '弹舱 · 手动控制'
        if self.bay is None:
            return '弹舱 · 未发开舱指令'
        if self.drops:
            return '弹舱 · 已发投弹，舱位待核'
        remaining = BAY_OPEN_SECONDS - (s.at - self.bay)
        if remaining > 0:
            return f'弹舱 · 开舱等待 {remaining:.1f} s'
        return f'弹舱 · 推定已开  C1-{self.options.bay_button}'

    def _open_bay(self, s):
        if self.jet and self.bay is None:
            if not self.options.bay_button:
                self.note = '未配置弹舱键，无法自动开舱'
                return
            self.joy.toggle_bay(self.options.bay_button)
            self.bay = s.at
            self.note = '已发送开舱指令（推定，8111 无反馈）'
            self._announce()

    def _attempt_bomb(self, s, target):
        self.impact_error = None
        self._open_bay(s)
        if self.jet and (self.bay is None or s.at - self.bay < BAY_OPEN_SECONDS):
            return False
        if s.vy is None or s.tas <= 0:
            return False
        track = math.atan2(s.map_dx, -s.map_dy) if None not in (s.map_dx, s.map_dy) else s.yaw
        surface, _, grid = self._surface(s)
        point = predict_impact(s.height, math.degrees(track), s.tas / 3.6, s.vy,
                               surface, grid.cell_size if grid is not None and hasattr(grid, 'cell_size') else None)
        if point is None:
            return False
        error = math.dist((s.east + point[0], s.north + point[1]), (target.east, target.north))
        self.impact_error = error
        self.note = f'预测落点距目标 {error:.0f} m'
        if error <= 40 and self.joy.drop_bomb_series():
            self.drops += 1
            self.pending_drops = self.options.drop_count - 1
            self.last_drop_at = s.at
            self.note = f'已发 C1-1 第 1/{self.options.drop_count} 次，投放结果未知（预测误差 {error:.0f} m）'
            self._announce()
            return True
        return False

    def _start_rtb(self, s, reason=''):
        self.legs = ()
        self.bomb_gate = None
        choice = choose_landing(s, self._objects(), self.grid, self.map_level)
        if choice is None:
            self.phase = '等待机场'
            self.arrival = None
            self.next_airport_check = s.at + self.options.target_check_interval
            self.note = '未找到可用友方机场，等待重试'
            self._announce()
            return False
        self.landing_touchdown, self.landing_left = self._landing_scatter(choice.runway)
        plan = build_approach(choice, self.options.approach_distance,
                              self.options.glide_angle, self.landing_touchdown, self.grid, self.bounds)
        self.arrival = plan
        self.legs = cruise_legs(self, s, (plan.join_east, plan.join_north), plan.runway.heading, self.return_seed)
        self.brake_side = 0
        self.brake_check = 0
        self.strip = choice.runway
        self.turn_point = None
        self.go_start = None
        self.turn_inbound = False
        self.phase = '返航'
        if reason:
            self.note = reason
            self._announce()
        else:
            self.note = f'返航：最近机场跑道 {choice.strip_index + 1}（{"反向" if choice.reverse else "正向"}），入口 {plan.join_distance / 1000:.1f} km'
            self._announce()
        return True

    def check_respawn(self, sample, objects, now):
        if not self.awaiting_respawn or self.respawn_confirmed:
            return False
        if self.next_respawn_check is None:
            self.next_respawn_check = now + self.options.respawn_check_interval
        if now + 1e-9 < self.next_respawn_check:
            return False
        self.next_respawn_check = now + self.options.respawn_check_interval
        strip = runway_at_start(sample, objects)
        if strip is None:
            return False
        self.awaiting_respawn = False
        self.respawn_confirmed = True
        self.note = '检测到已在机场起点重生'
        self._announce()
        return True

    # ----- guidance ----------------------------------------------------------
    def guide(self, s, x, y, h):
        if self.phase in ('一边', '爬升'):
            return self._climb_out(s, h)
        if self.phase == '前往目标':
            return self._outbound(s)
        if self.phase in ('返航', '等待机场', '程序转弯'):
            return self._return_guide(s)
        if self.phase in ('五边', '拉平', '复飞'):
            return self._final_guide(s, x, y, h)
        return self._hold_guide(s)

    def _hold_guide(self, s):
        self.bank_limit = 32
        self.configure(False, 0)
        self._fixed_power(s)
        return self.attitude(s, s.yaw, 0, False, s.height)

    def _climb_out(self, s, h):
        self.phase = '爬升'
        self.bank_limit = 32
        gear = h < 15
        flap = 33 if h < 60 else 0
        self.configure(gear, flap)
        self._fixed_power(s)
        target = self.expected_altitude = self._desired_msl(s)
        vy = clamp((target - s.height) * .17, -7, 10)
        target_rel = target - self.strip.height
        turn_h = min(150.0, max(60.0, target_rel))
        if h >= turn_h:
            if not self._start_outbound(s):
                return self._return_guide(s)
            return self._outbound(s)
        course = self._slew_course(s, self.strip.heading, COURSE_SLEW_DEG)
        return self.attitude(s, course, vy, False, h)

    def _run_course(self, s, direct):
        # Intercept the extended centreline early, then follow it through entry.
        heading = self.bomb_heading
        target = self.bomb_target
        dx, dy = target.east-s.east, target.north-s.north
        bearing = math.atan2(dx, dy)
        distance = math.hypot(dx, dy)
        if ((self.bomb_run or distance >= self.options.bomb_run_distance)
                and distance < 12500 and abs(wrap(bearing-heading)) < math.radians(12)
                and abs(wrap(bearing-s.yaw)) < math.radians(20)):
            track = s.yaw
            if None not in (s.map_dx, s.map_dy) and (s.map_dx or s.map_dy):
                track = math.atan2(s.map_dx, -s.map_dy)
            return s.yaw + 2.5*wrap(bearing-track)
        dx, dy = self.bomb_entry[0]-s.east, self.bomb_entry[1]-s.north
        along = dx*math.sin(heading) + dy*math.cos(heading)
        cross = dx*math.cos(heading) - dy*math.sin(heading)
        # Scale with turn radius. At 714 km/h start blending about 21 km out.
        lead = max(500, .9*(s.tas/3.6)**2/9.81)
        if not self.bomb_run and (along < 0 or abs(cross) > lead):
            return direct
        intercept = heading + math.atan2(cross, lead)
        return direct + clamp(2-along/(3*lead), 0, 1)*wrap(intercept-direct)

    def _outbound(self, s):
        entering = self.bomb_entry and math.dist((s.east, s.north), self.bomb_entry) <= self._capture_radius(s)
        if self.bomb_run or entering or (self.next_target_check is not None and s.at >= self.next_target_check):
            if not self._refresh_target(s):
                return self._return_guide(s)
        if self.bomb_target is None:
            if not self._start_outbound(s):
                return self._return_guide(s)
        target = self.bomb_target
        if self.bomb_entry is None:
            self._set_bomb_target(s, target)
        if not self.bomb_run:
            entry_east, entry_north = self.bomb_entry
            dx, dy = entry_east - s.east, entry_north - s.north
            distance = math.hypot(dx, dy)
            destination, remaining = self._cruise_leg(s, self.bomb_entry)
            if not self.midpoint and not self.bomb_gate and distance <= self._capture_radius(s):
                self.bomb_run = True
                self.bomb_passed_armed = False
                estimated = self.bomb_level_altitude is None
                if estimated:
                    ground = self._ground_here(s)
                    self.bomb_level_altitude = ground + map_height(self.grid, (target.east, target.north)) if ground is not None else s.height
                self.note = f'进入平飞段，距目标 {math.hypot(target.east-s.east, target.north-s.north)/1000:.1f} km'
                self.note += f'，目标海拔 {self.bomb_level_altitude:.0f} m' + ('（估算）' if estimated else '')
                self._announce()
            else:
                desired, ridge = self._terrain_leg(s, destination)
                if not self.detour and not self.midpoint and not self.bomb_gate:
                    desired = self._run_course(s, desired)
                course = self._slew_course(s, desired, COURSE_SLEW_DEG)
                base = clamp(32 + (s.ias - 300) * .22, 32, 52) if self.jet and s.height > 100 else 32
                self.bank_limit = self._cruise_bank(s, course, base)
                self.configure(False, 0)
                base_alt, floor = self._cruise_profile(s)
                # Reserve time for levelling off before reaching the straight run.
                seconds = max(0, (remaining - self._capture_radius(s)) / max(40, s.tas / 3.6) - 15)
                level = self.bomb_level_altitude
                if level is not None:
                    base_alt = transition_height(base_alt, level, seconds)
                self.expected_altitude = max(base_alt, floor, ridge)
                vy = clamp((self.expected_altitude - s.height) * .17, -7, 10)
                if seconds <= 0:
                    self._bomb_power(s, vy)
                else:
                    self._fixed_power(s)
                return self.attitude(s, course, vy, False, s.height)
        if self._attempt_bomb(s, target):
            self._start_rtb(s, '已投弹，立即返航')
            return self._return_guide(s)
        dx, dy = target.east - s.east, target.north - s.north
        track = math.atan2(s.map_dx, -s.map_dy) if None not in (s.map_dx, s.map_dy) else s.yaw
        along = dx * math.sin(track) + dy * math.cos(track)
        if along > 0:
            self.bomb_passed_armed = True
        if self.bomb_passed_armed and along < -110:
            self._start_rtb(s, '已越过目标，未满足投放条件，返航')
            return self._return_guide(s)
        desired = self._run_course(s, math.atan2(dx, dy))
        course = self._slew_course(s, desired, COURSE_SLEW_DEG)
        base = clamp(32 + (s.ias - 300) * .22, 32, 52) if self.jet and s.height > 100 else 32
        self.bank_limit = self._cruise_bank(s, course, base)
        self.configure(False, 0)
        level = self.bomb_level_altitude if self.bomb_level_altitude is not None else s.height
        ground = self._ground_here(s)
        if ground is not None:
            level = max(level, ground + 30)
        self.expected_altitude = level
        vy = clamp((level - s.height) * .17, -7, 7)
        self._bomb_power(s, vy)
        return self.attitude(s, course, vy, False, s.height)

    def _bomb_power(self, s, vy):
        speed = min(BOMB_IAS_KMH, self.options.speed_limit or BOMB_IAS_KMH)
        self.power(clamp(55 + 2 * (speed - s.ias) - 5 * self.accel + 2 * vy, 0, 100))

    def _capture_radius(self, s):
        return max(250.0, min(700.0, max(s.tas / 3.6, 30) * 3.0))

    def _return_target_alt(self, s, distance, join_alt):
        base, floor = self._cruise_profile(s)
        # Converge from either side of the glide path before the capture radius.
        seconds = max(0, distance - self._capture_radius(s) - 600) / max(s.tas / 3.6, 40)
        return max(floor, transition_height(base, join_alt, seconds))

    def _brake_course(self, s, direct, distance):
        """Use alternating loaded turns only when idle descent needs more track."""
        v = s.tas / 3.6
        excess = s.height - self.arrival.join_altitude
        kinetic = .5 * v*v * (1 - ((self.final + 35) / max(1, s.ias))**2)
        deficit = (kinetic + 9.81*excess) / .65 - distance
        if (not self.jet or self.detour or self.grid is None or self.bounds is None
                or (s.agl or 0) < 600 or distance < max(5000, 2*v*v/9.81)
                or s.ias < (345 if self.brake_side else 390)
                or deficit < (0 if self.brake_side else 2500)):
            self.brake_side = 0
            return direct
        offset = wrap(s.yaw - direct)
        if s.at >= self.brake_check:
            self.brake_check = s.at + 1
            side = self.brake_side or (-1 if offset > 0 else 1)
            if side * offset >= math.radians(48):
                side = -side
            # Check the descending arc, including roll reversal, before steering.
            x, y, yaw, bank = s.east, s.north, s.yaw, s.roll
            for sec in range(1, 31):
                demand = clamp(1.6*wrap(direct + side*math.radians(72) - yaw), -.87, .87)
                bank += clamp(demand-bank, -.32, .32)
                yaw += 9.81*math.tan(bank)/v
                x += v*math.sin(yaw)
                y += v*math.cos(yaw)
                ground = terrain_elevation(self.grid, self.bounds, x, y)
                if ground is None or ground + 400 + 10*sec > s.height:
                    side = 0
                    break
            self.brake_side = side
        return direct + self.brake_side * math.radians(72)

    def _glide_height(self, remaining):
        if self.arrival and self.arrival.mountain:
            return mountain_height(remaining)
        return max(0, remaining)*math.tan(math.radians(self.options.glide_angle))

    def _glide_error(self, s, x):
        return s.height - self.strip.height - self._glide_height(self.landing_touchdown-x)

    def _return_guide(self, s):
        if self.phase == '等待机场':
            if s.at >= (self.next_airport_check or 0) and self._start_rtb(s):
                return self._return_guide(s)
            return self._hold_guide(s)
        if self.phase == '程序转弯':
            return self._procedure_turn(s)
        plan = self.arrival
        if plan is None:
            self._start_rtb(s)
            return self._hold_guide(s)
        destination, distance = self._cruise_leg(s, (plan.join_east, plan.join_north))
        x, y, h = self.strip.position(s)
        aligned = abs(wrap(plan.runway.heading - s.yaw))
        inside = -plan.join_distance < x < 0 and abs(y) < 250 and aligned < math.radians(20)
        if not self.midpoint and (distance <= self._capture_radius(s) or inside):
            self.brake_side = 0
            if (s.ias < 320 and aligned <= TURN_ALIGNMENT_RAD
                    and self._glide_error(s, x) <= 100):
                self.phase = '五边'
                self.note = f'开始进近：跑道 {plan.strip_index + 1}（{"反向" if plan.reverse else "正向"}）'
                self._announce()
                return self._final_guide(s, x, y, h)
            runway = plan.runway
            extra = PROCEDURE_EXTEND
            total = plan.join_distance + extra
            self.turn_point = (runway.east - math.sin(runway.heading) * total,
                               runway.north - math.cos(runway.heading) * total)
            self.turn_start_alt = s.height
            self.turn_start_dist = max(1.0, math.hypot(self.turn_point[0] - s.east, self.turn_point[1] - s.north))
            self.turn_target_alt = runway.height + self._glide_height(total + self.landing_touchdown)
            self.course_pointer = s.yaw
            self.course_last_at = s.at
            self.turn_inbound = False
            self.phase = '程序转弯'
            self.note = '入口速度、高度或方向不合适，延伸减速转弯'
            self._announce()
            return self._procedure_turn(s)
        desired, ridge = self._terrain_leg(s, destination)
        reserve = min(300, .75*self.cruise_height) if self.options.altitude_mode == 'agl' else 300
        terrain_climb = ridge > s.height or (s.agl is not None and s.agl < reserve)
        if terrain_climb:
            self.brake_side = 0
        else:
            desired = self._brake_course(s, desired, distance)
        target_alt = max(ridge, self._return_target_alt(s, distance, plan.join_altitude))
        if terrain_climb and s.agl is not None:
            target_alt = max(target_alt, s.height + reserve - s.agl)
        self.expected_altitude = target_alt
        vy = clamp((target_alt - s.height) * .17, -10, 10)
        course = self._slew_course(s, desired, COURSE_SLEW_DEG)
        base = clamp(32 + (s.ias - 300) * .22, 32, 52) if self.jet and s.height > 100 else 32
        self.bank_limit = self._cruise_bank(s, course, base)
        self.configure(False, 0)
        if self.brake_side:
            self.power(0)
            # The lift model adds AoA for bank load. Ease the descent under load.
            vy += clamp((abs(math.degrees(s.roll))-20)/30, 0, 1) * clamp(8-(s.aoa or 0), 0, 3)
            return self.attitude(s, course, vy, False, s.height)
        if terrain_climb:
            self.power(self.options.cruise_throttle)
        else:
            self._fixed_power(s, distance, vy)
        return self.attitude(s, course, vy, False, s.height)

    def _procedure_turn(self, s):
        runway = self.arrival.runway
        slope = math.tan(math.radians(self.options.glide_angle))
        if not self.turn_inbound:
            px, py = self.turn_point
            dx, dy = px - s.east, py - s.north
            distance = math.hypot(dx, dy)
            if distance <= self._capture_radius(s):
                self.turn_inbound = True
                self.note = '程序转弯：渐进回转到入场航向'
                self._announce()
                desired = runway.heading
            else:
                desired = math.atan2(dx, dy)
        else:
            desired = runway.heading
        if self.course_pointer is None:
            self.course_pointer = s.yaw
        # Bank up to 50 degrees while the aim direction is slewed gradually.
        self.bank_limit = SHARP_TURN_BANK_DEG
        course = self._slew_course(s, desired, PROCEDURE_COURSE_RATE_DEG)
        if self.turn_inbound:
            err_pointer = abs(wrap(runway.heading - course))
            err_yaw = abs(wrap(runway.heading - s.yaw))
            x, y, h = self.strip.position(s)
            if s.ias < 320 and err_pointer <= math.radians(1.5) and err_yaw <= math.radians(25) and self._glide_error(s, x) <= 100:
                self.phase = '五边'
                self.note = '程序转弯完成，进入五边'
                self._announce()
                return self._final_guide(s, *self.strip.position(s))
            if x > -3000:
                self.phase = '复飞'
                self.go_start = (s.east, s.north)
                self.note = '程序转弯未能稳定进近，复飞'
                return self._final_guide(s, x, y, h)
            target_alt = self.strip.height + self._glide_height(self.landing_touchdown - x)
        else:
            px, py = self.turn_point
            distance = math.hypot(px - s.east, py - s.north)
            progress = clamp(1 - distance / self.turn_start_dist, 0, 1) if self.turn_start_dist and self.turn_start_dist > 1 else 1
            target_alt = self.turn_start_alt + (self.turn_target_alt - self.turn_start_alt) * progress
        if self.arrival.mountain:
            target_alt = max(target_alt, self.arrival.join_altitude)
            _, floor = self._terrain_leg(s, self.turn_point if not self.turn_inbound else
                                         (self.arrival.join_east, self.arrival.join_north))
            target_alt = max(target_alt, floor)
        ground = self._ground_here(s)
        if ground is not None:
            target_alt = max(target_alt, ground + (300 if self.arrival.mountain else 30))
        v = max(s.tas / 3.6, 30)
        descent_cap = max(7.0, min(12.0, v * slope + 2.5))
        self.expected_altitude = target_alt
        vy = clamp((target_alt - s.height) * .17, -descent_cap, 10)
        # Program turns are part of the approach phase: slow to approach speed
        # (also tightens the 50-degree-bank turn) and configure for landing.
        flap = 33 if s.ias < self.final + 75 else 0
        self.configure(True, flap)
        self.power(clamp(55 + 2 * (self.final + 35 - s.ias) - 5 * self.accel + 2 * vy, 0, 100))
        return self.attitude(s, course, vy, False, s.height)

    def _final_guide(self, s, x, y, h):
        h = self._landing_height(s, h)
        self.bank_limit = 32
        if self.phase != '复飞':
            low = x < 0 and s.agl is not None and s.agl < min(75, 10 - .06*x)
            unstable = x > -3000 and (s.ias >= 320 or abs(y) > 450 or self._glide_error(s, x) > 80)
            if low or unstable:
                self.phase = '复飞'
                self.go_start = (s.east, s.north)
                self.note = (f'地面告警，复飞（距跑道头 {-x:.0f} m，离地 {s.agl:.1f} m）' if low else
                             f'进近不稳定，复飞（IAS {s.ias:.0f}，偏离 {y:.0f} m，高差 {self._glide_error(s, x):+.0f} m）')
                self._announce()
        if self.phase == '复飞':
            start = self.go_start or (s.east, s.north)
            if h >= GO_AROUND_HEIGHT_M and math.hypot(s.east - start[0], s.north - start[1]) >= GO_AROUND_DISTANCE_M:
                self.note = '复飞改出，重新返场'
                self._announce()
                self._start_rtb(s)
                return self._return_guide(s)
            self.expected_altitude = self.strip.height + 350
            self.power(85 if s.ias < 310 else 30)
            self.configure(h < 30, 33 if h < 60 else 0)
            course = self._slew_course(s, self.strip.heading, FINAL_COURSE_RATE_DEG)
            return self.attitude(s, course, clamp((350 - h) / 8, 0, 8), True, h)
        v = max(s.tas / 3.6, 30)
        slope = math.tan(math.radians(self.options.glide_angle))
        remaining = self.landing_touchdown - x
        if h < 12 and remaining < 500:
            self.phase = '拉平'
        desired = self.strip.heading + clamp(math.atan2(y - self.landing_left, 5 * v), -.5, .5)
        course = self._slew_course(s, desired, FINAL_COURSE_RATE_DEG)
        target = self._glide_height(remaining)
        self.expected_altitude = self.strip.height + target
        mountain = self.arrival and self.arrival.mountain
        if mountain:
            slope = (target-self._glide_height(remaining-3*v))/(3*v)
        descent_cap = max(7.0, min(18.0, v * slope + 2.5))
        vy = clamp(-v * slope + .18 * (target - h), -descent_cap, 10 if mountain else 4)
        if x < -(self.arrival.join_distance if self.arrival else self.options.approach_distance):
            speed_target = self.final + 35
            flap = 33 if s.ias < self.final + 75 else 0
        else:
            speed_target = self.final
            flap = 100 if s.ias < self.final + 50 else 33
        self.configure(True, flap)
        if self.phase == '拉平':
            vy = -clamp(1.8 + .13 * (h-3.5), 1.8, 2.9)
            # Keep C1-10 held through the flare and rollout: it both brings the
            # throttle to idle and is the wheel brake the game needs held on ground.
            self.power(-1)
        else:
            self.power(clamp(55 + 2 * (speed_target - s.ias) - 5 * self.accel + 2 * vy, 0, 100))
        return self.attitude(s, course, vy, True, h)

    @property
    def altitude_status(self):
        if self.expected_altitude is None:
            return ''
        label = f'预期海拔 {self.expected_altitude:.0f}m'
        if self.phase == '前往目标' and self.bomb_level_altitude is not None:
            label += f'  投弹海拔 {self.bomb_level_altitude:.0f}m'
        return label

    def step(self):
        self.expected_altitude = None
        s = self.previous
        if self.manual_mouse:
            return QuickTurn.step(self)
        output = super().step()
        if output is not None and self.pending_drops:
            elapsed = s.at - self.last_drop_at
            if elapsed > .5:
                self.pending_drops = 0
                self.note = '连投超时，取消剩余投放'
                self._announce()
            elif elapsed >= .16 and self.joy.drop_bomb_series():
                self.drops += 1
                self.pending_drops -= 1
                self.last_drop_at = s.at
                self.note = f'已发 C1-1 第 {self.options.drop_count-self.pending_drops}/{self.options.drop_count} 次，投放结果未知'
                self._announce()
        if self.phase == '刹车' and s.gear is not None and s.gear >= 99:
            self.configure(True, 0)
        if self.phase == '停稳':
            if not self.awaiting_respawn and not self.respawn_confirmed:
                self.awaiting_respawn = True
                self.landed_at = s.at
                self.next_respawn_check = s.at + self.options.respawn_check_interval
                self.note = f'已降落停稳，每 {self.options.respawn_check_interval:g} 秒检查机场起点重生'
                self._announce()
            elif self.awaiting_respawn and self.check_respawn(s, self._objects(), s.at):
                strip = runway_at_start(s, self._objects())
                if strip is not None:
                    self.strip = strip
                self.begin_ground(self.joy)
                self.note = '检测到重生，开始新一轮'
                self._announce()
        return output


class DynamicApp(CircuitApp):
    quick_controller = DynamicPilot

    def __init__(self, args, profiles):
        super().__init__(args, profiles)
        self.control.options = getattr(args, 'dynamic_options', None) or DynamicOptions()
        self.control.grid = None
        self.control.map_level = None
        self.control.bounds = None
        self._ground_strip = None
        self._airborne_start = False
        self._overlay_visible = False
        from src.flight_v2.dynamic_preview import RoutePreview
        self.preview = RoutePreview()

    def _sync_overlay(self):
        """Show the overlay only while the game is foreground; keep controlling otherwise."""
        if game_in_foreground():
            if not self._overlay_visible and self.area is not None:
                _, left, top, width, height = self.area
                self.root.deiconify()
                win32gui.SetWindowPos(self.hwnd, win32con.HWND_TOPMOST, left, top, width, height,
                                      win32con.SWP_NOACTIVATE)
                self._overlay_visible = True
                log('后台测试：游戏回到前台，恢复浮层')
            return
        if self._overlay_visible or self.root.state() != 'withdrawn':
            self.root.withdraw()
            self._overlay_visible = False
            log('后台测试：游戏不在前台，隐藏浮层；遥测与 vJoy 输出保持运行')

    def tick(self):
        # runtime.App.tick resets on any client_area change and calls
        # runtime.client_area again before sending. This copy patched that
        # lookup to war_thunder_area, which ignores foreground. Only toggle
        # our overlay here; never reset the controller just for losing focus.
        self._sync_overlay()
        super().tick()
        self._sync_overlay()

    def run(self):
        try:
            super().run()
        finally:
            self.preview.close()

    def draw(self, *, clear=True):
        if not game_in_foreground():
            preview = getattr(self, 'preview', None)
            if preview:
                preview.cancel()
            return
        super().draw(clear=clear)
        c = self.control
        s = c.previous
        preview = getattr(self, 'preview', None)
        if not c.engaged or s is None or not self.area:
            if preview:
                preview.cancel()
            return
        objects = c._objects()
        if preview:
            nodes, trace, status = preview.update(c)
        else:
            nodes, trace, status = planned_route_nodes(c, s, objects), (), ''
        canvas = self.canvas
        w, h = self.area[-2:]
        size = min(280, round(h * .29), round(w * .26))
        x, y = w - size - 20, h - size - 32
        canvas.create_rectangle(x, y, x + size, y + size, outline='#94dfcf',
                                fill='#10212c', stipple='gray75')
        strip = getattr(c, 'strip', None)
        points = [(east, north) for _, _, east, north in nodes]
        points.extend(trace)
        points.append((s.east, s.north))
        if isinstance(strip, Runway):
            points.extend([
                (strip.east, strip.north),
                (strip.east + math.sin(strip.heading) * strip.length,
                 strip.north + math.cos(strip.heading) * strip.length),
            ])
        east_values = [point[0] for point in points]
        north_values = [point[1] for point in points]
        min_e, max_e = min(east_values), max(east_values)
        min_n, max_n = min(north_values), max(north_values)
        span = max(max_e - min_e, max_n - min_n, 1.0)
        scale = (size - 56) / span
        cx = x + size / 2 - (max_e + min_e) * scale / 2
        cy = y + size / 2 + 8 + (max_n + min_n) * scale / 2

        def xy(east, north):
            return cx + east * scale, cy - north * scale

        def inside(px, py):
            return x + 4 <= px <= x + size - 4 and y + 18 <= py <= y + size - 4

        # Other friendly airfields (dim) and the active takeoff/landing runway.
        for _, ae, an, be, bn in airfield_endpoints(s, objects):
            u1, v1 = xy(ae, an)
            u2, v2 = xy(be, bn)
            if inside(u1, v1) and inside(u2, v2):
                canvas.create_line(u1, v1, u2, v2, fill='#599cff', width=3)
        if isinstance(strip, Runway):
            far_e = strip.east + math.sin(strip.heading) * strip.length
            far_n = strip.north + math.cos(strip.heading) * strip.length
            u1, v1 = xy(strip.east, strip.north)
            u2, v2 = xy(far_e, far_n)
            canvas.create_line(u1, v1, u2, v2, fill='#18375c', width=9)
            canvas.create_line(u1, v1, u2, v2, fill='#85bcff', width=5)

        # Unselected live targets (tiny diamonds), clipped to the panel.
        selected = next(((east, north) for _, kind, east, north in nodes if kind == 'target'), None)
        for target in bomb_targets(s, objects):
            if selected is not None and math.hypot(target.east - selected[0], target.north - selected[1]) < 10:
                continue
            u, v = xy(target.east, target.north)
            if inside(u, v):
                canvas.create_polygon(u, v - 4, u + 4, v, u, v + 4, u - 4, v,
                                      fill='#ff755d', outline='#66251c')

        # Both paths use the same map transform and start at the planning snapshot.
        coords = []
        for _, _, east, north in nodes:
            coords.extend(xy(east, north))
        if len(nodes) >= 2:
            canvas.create_line(*coords, fill='#0c2532', width=6)
            canvas.create_line(*coords, fill='#63ffe1', width=2.5)
        if len(trace) > 1:
            path = [v for point in trace for v in xy(*point)]
            canvas.create_line(*path, fill='#ffbd60', width=2, dash=(5, 3))
        if status:
            canvas.create_text(x+8, y+size-10, anchor='w', fill='#63ffe1', text='━ 计划')
            canvas.create_text(x+63, y+size-10, anchor='w', fill='#ffbd60', text='┄ '+status)
        for index, (_, kind, east, north) in enumerate(nodes[1:], 1):
            u, v = xy(east, north)
            color = '#ff795c' if kind == 'target' else ('#ffdb70' if kind in ('entry', 'turn') else '#63ffe1')
            canvas.create_oval(u - 4, v - 4, u + 4, v + 4, fill=color, outline='#122337')
            canvas.create_text(u + 8, v, text=str(index), anchor='w', fill=color)

        # Own aircraft, oriented like the static route workbench.
        u, v = xy(s.east, s.north)
        a, b = math.sin(s.yaw), math.cos(s.yaw)
        canvas.create_polygon(u + 11 * a, v - 11 * b,
                              u - 7 * a + 7 * b, v + 7 * b + 7 * a,
                              u - 4 * a, v + 4 * b,
                              u - 7 * a - 7 * b, v + 7 * b - 7 * a,
                              fill='white', outline='#10212c')
        canvas.create_text(x + 9, y + 12, anchor='w', fill='#a9ffdf',
                           text=f'↑ N    {c.phase}    IAS {s.ias:.0f}')
        if c.altitude_status:
            canvas.create_text(x+9, y+29, anchor='w', fill='#fff4be', text=c.altitude_status)
        if c.legs and c.phase in ('前往目标', '返航') and not (c.phase == '前往目标' and c.bomb_run):
            u, v = xy(*c.legs[0][1])
            mode = '离地' if c.options.altitude_mode == 'agl' else '海拔'
            canvas.create_text(u, v+14, anchor='e' if u > x+size/2 else 'w',
                               text=f'{mode} {c.cruise_height:g}m', fill='#fff4be')
        if c.jet:
            canvas.create_rectangle(x, y-29, x+size, y-3, fill='#10212c', outline='#94dfcf')
            canvas.create_text(x+size/2, y-16, text=c.bay_status(s), fill='#ffdc85',
                               font=('Microsoft YaHei UI', 10, 'bold'))

    def release_enters_mouse(self):
        # F9 (or the configured release key) toggles mouse steering while vJoy stays on.
        # Esc remains the unconditional release/stop.
        return True

    def release_hint(self):
        key = self.hotkeys['release']
        if self.control.manual_mouse:
            return f'{key} 恢复自动，Esc 退出接管'
        return f'{key} 鼠标接管（vJoy 保持），Esc 退出接管'

    def mouse_capture_enabled(self):
        return bool(self.control.manual_mouse) and game_in_foreground()

    def _mouse_enter(self):
        self.control.enter_mouse_control()
        if self.area:
            import ctypes
            _, left, top, width, height = self.area
            self.cursor = (left + width // 2, top + height // 2)
            ctypes.windll.user32.SetCursorPos(*self.cursor)
        self.mouse_filter.reset()
        log(f'动态航线：{self.hotkeys["release"]} 切换为鼠标指挥（vJoy 保持，油门手动）；'
              f'再按恢复自动，Esc 完全退出。')

    def _mouse_resume_auto(self):
        c = self.control
        s, raw = c.previous, c.raw
        if s is None or raw is None or not isinstance(raw.objects, list):
            return False
        if is_airborne(s):
            self._airborne_start = True
            if not c.begin_airborne(self.joystick, s):
                log('未找到可用友方机场，保持在鼠标指挥。')
                self._airborne_start = False
                c.enter_mouse_control()
                return False
        else:
            strip = ground_start_runway(s, raw.objects)
            if strip is None:
                log('恢复自动需要一个可用的机场起点或空中状态；当前保持鼠标指挥。')
                return False
            self._airborne_start = False
            self._ground_strip = strip
            c.strip = strip
            c.begin_ground(self.joystick)
        self.cursor = None
        self.mouse_filter.reset()
        log('动态航线：已恢复自动，按当前空中/地面状态重新规划。')
        return True

    def handle_mode_keys(self, pressed):
        c = self.control
        if not c.engaged or 'release' not in pressed:
            return
        if not game_in_foreground():
            log('后台测试：游戏不在前台，忽略鼠标指挥/恢复自动切换（Esc/F10 仍有效）')
            return
        if c.manual_mouse:
            self._mouse_resume_auto()
        else:
            self._mouse_enter()

    def may_engage(self):
        c = self.control
        s, raw = c.previous, c.raw
        if s is None or raw is None or not isinstance(raw.objects, list):
            return False
        kind = engagement_kind(s, raw.objects)
        if kind == 'air':
            self._airborne_start = True
            return True
        if kind == 'ground':
            self._ground_strip = ground_start_runway(s, raw.objects)
            self._airborne_start = False
            return self._ground_strip is not None
        if is_airborne(s):
            log('未找到可用友方机场，无法返场。')
        else:
            log('请在地面停稳并对正友方跑道，或在空中按 F8 接管。')
        return False

    def on_engaged(self):
        c = self.control
        s = c.previous
        from tools.compass.terrain_data import load_grid
        level = self.compass.level_log.current_level(self.area[0]) if self.area else None
        c.map_level = level
        c.grid = load_grid(level) if level else None
        mode = '离地' if c.options.altitude_mode == 'agl' else '海拔'
        cruise = '按 5 km 宽航段分档' if c.options.cruise_altitude is None and mode == '离地' else f'{mode} {c.cruise_height:g} m'
        log(f'动态航线：{level or "未知地图"}，巡航{cruise}，投弹按目标 5 km 半径高差的两倍分档')
        c.bounds = s.map_key[:2]
        self.start_until = 0
        if self._airborne_start:
            if not c.begin_airborne(self.joystick, s):
                log('未找到可用友方机场，无法返场。')
                c.release('未找到可用友方机场')
            return
        c.strip = self._ground_strip or Runway.find(s, c.raw.objects)
        c.begin_ground(self.joystick)

    def auto_engage(self):
        if super().auto_engage():
            return True
        c = self.control
        if not (c.awaiting_respawn or c.respawn_confirmed):
            return False
        s, raw = c.previous, c.raw
        if s is None or raw is None or not isinstance(raw.objects, list):
            return False
        if not c.respawn_confirmed:
            c.check_respawn(s, raw.objects, time.monotonic())
        return bool(c.respawn_confirmed and c.reason == '就绪')

    def mode_status(self):
        c = self.control
        if not c.engaged:
            if c.awaiting_respawn:
                return '  ·  动态航线：等待机场起点重生'
            if c.respawn_confirmed:
                return '  ·  动态航线：已检测到重生，等待就绪'
            return '  ·  动态航线：地面停稳对正或空中按 F8'
        if c.manual_mouse:
            return '  ·  动态→鼠标指挥（vJoy 保持，油门手动）'
        parts = [str(c.phase)]
        if c.altitude_status:
            parts.append(c.altitude_status)
        if c.phase == '返航' and c.brake_side:
            parts.append('S 弯减速')
        if c.detour and (c.phase == '返航' or (c.phase == '前往目标' and not c.bomb_run)):
            parts.append('绕山')
        if c.phase == '前往目标' and c.bomb_target is not None and c.previous is not None:
            distance = math.hypot(c.bomb_target.east - c.previous.east, c.bomb_target.north - c.previous.north)
            parts.append(f'目标 {distance / 1000:.1f} km')
        if c.arrival is not None and c.phase in ('返航', '程序转弯', '五边', '拉平', '复飞'):
            parts.append(f'跑道 {c.arrival.strip_index + 1}{"反" if c.arrival.reverse else "正"}')
        if c.note:
            parts.append(c.note)
        return '  ·  动态 ' + '  '.join(parts)


if __name__ == '__main__':
    import src.flight_v2.dynamic_flight as production
    production.DynamicApp = DynamicApp   # only this experiment process
    from src.flight_v2.__main__ import main
    raise SystemExit(main(combined=True, circuit=True, dynamic=True))
