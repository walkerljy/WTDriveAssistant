"""IL-28 阿富汗起飞模块：地面滑跑到单一固定三维点 P 的离线联仿。

只驱动项目现有 JS 飞行模型，不访问游戏、8111 或 vJoy。
P 固定在跑道中心线延长线上，高度以机场/跑道标高为基准。
滑跑距离和离地点不预设；离地后由垂向捕获和指向 P 的水平导引实际飞到 P。
"""
import argparse
import json
import math
import subprocess
import sys
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
HERE = Path(__file__).resolve().parent
OLD_LAB = ROOT / 'experiments' / 'adaptive_route_lab_20261223'
for item in (ROOT, OLD_LAB):
    if str(item) not in sys.path:
        sys.path.insert(0, str(item))

from lab.terrain import Terrain
from src.flight_v2.autopilot import Autopilot, Runway
from src.flight_v2.control import load_profiles
from src.flight_v2.geometry import clamp
from src.flight_v2.telemetry import Sample

DT = 0.05
PHYSICS_STEPS = 5
MODEL = 'il_28_china'
RECORDED_SCENARIO = (OLD_LAB / 'out' / 'afghan10'
                     / 'afghan10_dynamic-11832-16132_132084_scenario.json')


class SimJoystick:
    """联仿用摇杆；油门与起落架响应沿用项目离线模型的约定。"""

    def __init__(self, state):
        self.throttle = float(state['throttle 1, %'])
        self.throttle_dir = 0
        self.flap_target = float(state['flaps, %'])
        self.gear_actual = float(state['gear, %'])
        self.gear_target = self.gear_actual
        self.engine_on = float(state['RPM 1']) > 50
        self.rpm = float(state['RPM 1'])
        self.rpm2 = float(state['RPM 2'])
        self.axes = (0.0, 0.0, 0.0)
        self.events = []

    def event(self, name, detail=None):
        self.events.append(dict(time=round(self_now.time, 3), event=name, detail=detail))

    def throttle_up(self, *, hold=False):
        self.throttle_dir = 1

    def throttle_down(self, *, hold=False):
        self.throttle_dir = -1

    def throttle_stop(self):
        self.throttle_dir = 0

    def flaps_down(self, *, alternate=False):
        actual = float(self_now.telemetry.get('flaps', 0) or 0)
        self.flap_target = 33.0 if actual <= 34 else 100.0
        self.event('flaps_down', self.flap_target)

    def flaps_up(self, *, alternate=False):
        actual = float(self_now.telemetry.get('flaps', 0) or 0)
        self.flap_target = 0.0 if actual <= 34 else 33.0
        self.event('flaps_up', self.flap_target)

    def toggle_gear(self, *, alternate=False):
        self.gear_target = 0.0 if self.gear_target >= 50 else 100.0
        self.event('toggle_gear', self.gear_target)

    def toggle_engine(self):
        self.engine_on = not self.engine_on
        self.rpm = 0.0 if not self.engine_on else self.rpm
        self.rpm2 = 0.0 if not self.engine_on else self.rpm2
        self.event('toggle_engine', self.engine_on)

    def send(self, values):
        applied = tuple((round(16384 + v * 16383) - 16384) / 16383 for v in values)
        self.axes = applied
        return applied

    def advance(self, dt):
        if self.throttle_dir > 0:
            self.throttle = min(96.0, self.throttle + 100.0 * dt)
        elif self.throttle_dir < 0:
            self.throttle = max(0.0, self.throttle - 100.0 * dt)
        if self.gear_actual != self.gear_target:
            delta = self.gear_target - self.gear_actual
            self.gear_actual += max(-25.0 * dt, min(25.0 * dt, delta))
        if self.engine_on:
            self.rpm = min(2220.0, self.rpm + 500.0 * dt)
            self.rpm2 = min(2154.0, self.rpm2 + 500.0 * dt)
        else:
            self.rpm = max(0.0, self.rpm - 500.0 * dt)
            self.rpm2 = max(0.0, self.rpm2 - 500.0 * dt)


# 事件只需要回放用的单调时钟；模拟器构造时绑定到当前实例。
self_now = None


class TakeoffPilot(Autopilot):
    """只用现有姿态内环；起飞任务逻辑由本模块负责。"""

    def __init__(self, profiles, *, target, gamma_deg, capture_tau_s,
                 level_sink_limit_m_s, cleanup_agl_m):
        super().__init__(profiles, unrestricted=True)
        # Autopilot.step uses ``self.target`` for its aiming vector; keep the
        # navigation point under a separate name.
        self.waypoint = target
        self.gamma_ref = math.radians(gamma_deg)
        self.capture_tau_s = capture_tau_s
        self.level_sink_limit_m_s = level_sink_limit_m_s
        self.cleanup_agl_m = cleanup_agl_m
        self.bank_limit = 25.0
        self.note = ''

    def start(self, joy):
        super().start(joy)
        self.strip = self.takeoff_strip
        self.takeoff_power = 96.0

    def power(self, target):
        """96% 是实际油门值，不是带 6 个百分点死区的参考值。"""
        if target < 0:
            self.joy.throttle_down(hold=True)
            self.drive = -1
            return
        if self.joy.throttle > target + 0.01:
            self.joy.throttle_down(hold=True)
            self.drive = -1
        elif self.joy.throttle < target - 0.01:
            self.joy.throttle_up(hold=True)
            self.drive = 1
        else:
            self.joy.throttle_stop()
            self.drive = 0

    def guide(self, sample, x, y, h):
        if self.phase == '一边':
            self.phase = '离地爬升'
        # 先建立正爬升，再收轮/襟翼。收构型只改变目标，不直接改姿态。
        if sample.agl is not None and sample.agl > self.cleanup_agl_m and sample.vy > 0:
            self.configure(False, 0)

        v = max(sample.tas / 3.6, 30.0)
        climb_vy = v * math.tan(self.gamma_ref)
        dz = self.waypoint['altitude'] - sample.height
        # 以剩余高度 / tau 限幅垂向速度：远处保持参考爬升率，近目标平滑收小。
        vy = clamp(dz / self.capture_tau_s, -self.level_sink_limit_m_s, climb_vy)
        if self.phase == '离地爬升' and dz < self.capture_tau_s * climb_vy:
            self.phase = '改平'
        if self.phase == '改平' and abs(dz) < 1.0 and abs(sample.vy) < 0.35:
            self.phase = '平飞'

        de = self.waypoint['east'] - sample.east
        dn = self.waypoint['north'] - sample.north
        course = math.atan2(de, dn) if math.hypot(de, dn) > 1.0 else self.strip.heading
        self.power(96.0)
        _, bank, pitch = self.attitude(sample, course, vy, False, h)
        self.note = (f'P distance {math.hypot(de, dn):.0f} m; height error {dz:.1f} m; '
                     f'climb ref {math.degrees(math.atan2(vy, v)):.2f} deg')
        return course, bank, pitch


class TakeoffHarness:
    def __init__(self, scenario, pilot_params, max_seconds=120.0):
        global self_now
        self_now = self
        self.sc = scenario
        self.pilot_params = pilot_params
        self.max_seconds = max_seconds
        self.terrain = Terrain(scenario['level'])
        self.bounds = tuple(tuple(b) for b in scenario['bounds'])
        self.low, self.high = self.bounds
        self.airfield = scenario['airfields'][0]
        heading = math.radians(self.airfield['heading_deg'])
        self.heading = heading
        self.dir = (math.sin(heading), math.cos(heading))
        center = self.airfield['center']
        threshold_along = self.airfield['length'] / 2.0
        self.threshold = (center[0] - self.dir[0] * threshold_along,
                          center[1] - self.dir[1] * threshold_along)
        self.runway = Runway(north=self.threshold[1], east=self.threshold[0],
                             heading=heading, length=self.airfield['length'],
                             height=self.airfield['elevation'])
        self.runways = []
        for af in scenario['airfields']:
            rh = math.radians(af['heading_deg'])
            self.runways.append(dict(center=(af['center'][0], af['center'][1]),
                                     sx=math.sin(rh), sy=math.cos(rh),
                                     length=af['length'], elevation=af['elevation']))

    def along(self, east, north):
        return ((east - self.threshold[0]) * self.dir[0]
                + (north - self.threshold[1]) * self.dir[1])

    def cross(self, east, north):
        # positive to the right of the take-off direction
        return (east - self.threshold[0]) * self.dir[1] - (north - self.threshold[1]) * self.dir[0]

    def true_ground(self, east, north):
        grid = self.terrain.at(east, north)
        if grid is None:
            grid = self.airfield['elevation']
        for rw in self.runways:
            de, dn = east - rw['center'][0], north - rw['center'][1]
            along = de * rw['sx'] + dn * rw['sy']
            cross = abs(de * rw['sy'] - dn * rw['sx'])
            edge = max(-along - rw['length']/2 - 300, along - rw['length']/2 - 300, cross - 80, 0)
            if edge < 300:
                return rw['elevation'] + (grid - rw['elevation']) * edge / 300
        return grid

    def node_call(self, msg):
        self.proc.stdin.write(json.dumps(msg, separators=(',', ':')) + '\n')
        self.proc.stdin.flush()
        line = self.proc.stdout.readline()
        if not line:
            raise RuntimeError('bridge closed: ' + (self.proc.stderr.read() if self.proc.stderr else ''))
        reply = json.loads(line)
        if not reply.get('ok'):
            raise RuntimeError(reply.get('error'))
        return reply

    def step_physics(self, axes, throttle, flap_target, brake=False):
        ground = self.true_ground(self.telemetry['east'], self.telemetry['north'])
        gear_down = self.joy.gear_actual >= 50
        flap_drag = .12 * max(0.0, min(100.0, self.telemetry.get('flaps', 0) or 0)) / 100
        extra = (.06 if gear_down else 0.0) + flap_drag
        self.telemetry = self.node_call(dict(
            cmd='step', input=list(axes), throttle=throttle,
            flapTarget=flap_target, groundHeight=ground,
            brake=bool(brake), extraDrag=extra, steps=PHYSICS_STEPS))
        self.time = self.telemetry['time']

    def raw_and_sample(self, tel):
        joy = self.joy
        controls = tel['controls']
        state = {
            'throttle 1, %': joy.throttle, 'throttle 2, %': joy.throttle,
            'RPM 1': joy.rpm if joy.engine_on else 0.0,
            'RPM 2': joy.rpm2 if joy.engine_on else 0.0,
            'gear, %': joy.gear_actual, 'flaps, %': tel['flaps'],
            'IAS, km/h': tel['ias'], 'TAS, km/h': tel['tas'],
            'H, m': tel['height'], 'AoA, deg': math.degrees(tel['alpha']),
            'AoS, deg': -math.degrees(tel['beta']),
            'Vy, m/s': -tel['velocity'][2], 'Ny': tel['load'],
            'aileron, %': controls[0] * 100, 'elevator, %': controls[1] * 100,
            'rudder, %': controls[2] * 100, 'Mfuel, kg': 3762, 'valid': True,
        }
        ground = self.true_ground(tel['east'], tel['north'])
        agl = tel['height'] - ground
        speed = math.hypot(tel['velocity'][0], tel['velocity'][1])
        if speed > 1:
            dx = tel['velocity'][1] / (self.high[0] - self.low[0])
            dy = -tel['velocity'][0] / (self.high[1] - self.low[1])
        else:
            dx, dy = math.sin(tel['yaw']) * .001, -math.cos(tel['yaw']) * .001
        sample = Sample(
            at=tel['time'], model=MODEL, yaw=tel['yaw'], pitch=tel['pitch'], roll=tel['roll'],
            ias=tel['ias'], tas=tel['tas'], height=tel['height'],
            east=tel['east'], north=tel['north'],
            map_key=(self.low, self.high, 0, (0, 0)), agl=agl,
            gear=joy.gear_actual, flaps=tel['flaps'], aoa=math.degrees(tel['alpha']),
            aos=-math.degrees(tel['beta']), vy=-tel['velocity'][2],
            surfaces=(controls[0] * 100, controls[1] * 100, controls[2] * 100),
            map_dx=dx, map_dy=dy, ny_g=tel['load'], state_at=tel['time'])
        return sample, state

    def make_row(self, pilot, sample, tel):
        vx, vy, vz = tel['velocity']
        vh = math.hypot(vx, vy)
        gamma = math.degrees(math.atan2(-vz, max(vh, .1)))
        target = pilot.waypoint
        return dict(
            t=round(tel['time'], 3),
            east=round(tel['east'], 2), north=round(tel['north'], 2),
            altitude=round(tel['height'], 2), agl=round(sample.agl, 2),
            along_m=round(self.along(tel['east'], tel['north']), 2),
            cross_m=round(self.cross(tel['east'], tel['north']), 2),
            distance_to_P_m=round(math.dist((tel['east'], tel['north'], tel['height']),
                                           (target['east'], target['north'], target['altitude'])), 2),
            ias=round(tel['ias'], 2), tas=round(tel['tas'], 2),
            ground_speed=round(vh, 2), vertical_speed=round(-vz, 3),
            gamma_deg=round(gamma, 3),
            yaw_deg=round(math.degrees(tel['yaw']), 2),
            pitch_deg=round(math.degrees(tel['pitch']), 2),
            roll_deg=round(math.degrees(tel['roll']), 2),
            aoa_deg=round(math.degrees(tel['alpha']), 2),
            ny=round(tel['load'], 3), throttle=round(self.joy.throttle, 1),
            gear=round(self.joy.gear_actual, 1), flaps=round(tel['flaps'], 1),
            ground=bool(tel['ground']), phase=pilot.phase,
            note=pilot.note,
        )

    def run(self, forward_from_end_m, height_agl_m, gamma_deg=5.0,
            capture_tau_s=1.5, level_sink_limit_m_s=0.8, cleanup_agl_m=20.0,
            start_offset_m=0.0):
        target_along = self.airfield['length'] + forward_from_end_m
        target = dict(
            name='TK-P',
            east=self.threshold[0] + self.dir[0] * target_along,
            north=self.threshold[1] + self.dir[1] * target_along,
            altitude=self.airfield['elevation'] + height_agl_m,
            along_m=target_along,
            runway_elevation_m=self.airfield['elevation'],
            height_above_runway_elevation_m=height_agl_m,
        )
        self.target = target
        self.proc = subprocess.Popen(
            ['node', str(ROOT / 'simulator' / 'dynamic_bridge.js')],
            stdin=subprocess.PIPE, stdout=subprocess.PIPE, stderr=subprocess.PIPE,
            text=True, encoding='utf8', bufsize=1,
            creationflags=getattr(subprocess, 'CREATE_NO_WINDOW', 0))
        try:
            first = (self.threshold[0] + self.dir[0] * start_offset_m,
                     self.threshold[1] + self.dir[1] * start_offset_m)
            tel = self.node_call(dict(
                cmd='init', north=first[1], east=first[0],
                height=self.airfield['elevation'],
                groundHeight=self.true_ground(*first), ground=True,
                yaw=self.heading, pitch=0.0, roll=0.0, vy=0.0, ias=0.0, tas=0.0,
                throttle=0.0, flaps=0.0, model=MODEL))
            self.telemetry = tel
            self.time = tel['time']
            self.joy = SimJoystick({'throttle 1, %': 0.0, 'RPM 1': 0.0, 'RPM 2': 0.0,
                                    'gear, %': 100.0, 'flaps, %': 0.0})
            profiles = load_profiles(ROOT / 'src' / 'flight_v2' / 'profiles.json')
            pilot = TakeoffPilot(profiles, target=target, gamma_deg=gamma_deg,
                                 capture_tau_s=capture_tau_s,
                                 level_sink_limit_m_s=level_sink_limit_m_s,
                                 cleanup_agl_m=cleanup_agl_m)
            pilot.takeoff_strip = self.runway
            pilot.joy = self.joy
            pilot.raw = type('Raw', (), {})()
            pilot.raw.state = {}

            sample, state = self.raw_and_sample(tel)
            pilot.raw.state = state
            pilot.ingest(sample, sample.at)
            for _ in range(5):
                self.step_physics((0, 0, 0), self.joy.throttle, self.joy.flap_target, False)
                sample, state = self.raw_and_sample(self.telemetry)
                pilot.raw.state = state
                pilot.ingest(sample, sample.at)
            if pilot.reason != '就绪':
                raise RuntimeError('controller not ready: ' + str(pilot.reason))
            if not pilot.engage(sample.at):
                raise RuntimeError('engage failed: ' + str(pilot.reason))
            pilot.start(self.joy)
            rows = []
            reason = 'timeout'
            last_phase = None
            phases = []
            while self.time <= self.max_seconds:
                sample, state = self.raw_and_sample(self.telemetry)
                pilot.raw.state = state
                # The startup loop already ingested the current frame. Ingest
                # only after physics has advanced, so pilot.dt stays defined.
                if sample.at > pilot.previous.at + 1e-9:
                    pilot.ingest(sample, sample.at)
                row = self.make_row(pilot, sample, self.telemetry)
                rows.append(row)
                if pilot.phase != last_phase:
                    last_phase = pilot.phase
                    phases.append(dict(time=row['t'], phase=pilot.phase, note=pilot.note))
                if self.telemetry['crashed']:
                    reason = 'crashed'
                    break
                if row['along_m'] >= target_along and any(not r['ground'] for r in rows):
                    reason = 'passed_target_plane'
                    break
                if any(not r['ground'] for r in rows) and row['ground']:
                    reason = 'ground_contact_after_liftoff'
                    break
                out = pilot.step()
                if out is not None:
                    applied = self.joy.send(out)
                    pilot.feedback(applied)
                self.joy.advance(DT)
                self.step_physics(applied if out is not None else self.joy.axes,
                                  self.joy.throttle, self.joy.flap_target, False)
            result = self.evaluate(rows, target, reason, phases, pilot, start_offset_m)
            return result
        finally:
            try:
                self.proc.stdin.close()
            except Exception:
                pass
            try:
                self.proc.terminate()
            except Exception:
                pass

    def evaluate(self, rows, target, reason, phases, pilot, start_offset_m):
        liftoff_index = next((i for i, r in enumerate(rows) if not r['ground']), None)
        crossing = rows[-1] if rows else None
        airborne = rows[liftoff_index:] if liftoff_index is not None else []
        climb = [r for r in airborne if r['phase'] == '离地爬升']
        result = dict(
            captured_at=time.strftime('%Y-%m-%d %H:%M:%S'),
            model=MODEL, mode='takeoff_to_fixed_point', offline=True,
            reason=reason, duration_s=round(self.time, 3),
            airfield=self.airfield, target=target,
            parameters=dict(forward_from_runway_end_m=target['along_m'] - self.airfield['length'],
                            height_above_runway_elevation_m=target['height_above_runway_elevation_m'],
                            gamma_ref_deg=math.degrees(pilot.gamma_ref),
                            throttle_percent=96.0, rotate_ias_kmh=250.0,
                            cleanup_agl_m=pilot.cleanup_agl_m,
                            start_offset_from_threshold_m=start_offset_m),
            phases=phases, events=self.joy.events, trace=rows,
        )
        if liftoff_index is not None and crossing is not None:
            lift = rows[liftoff_index]
            after_one_second = [r for r in airborne if r['t'] >= lift['t'] + 1.0]
            result.update(
                liftoff=dict(time_s=lift['t'], ias_kmh=lift['ias'],
                             ground_speed_ms=lift['ground_speed'],
                             along_from_threshold_m=lift['along_m'],
                             distance_before_runway_end_m=round(self.airfield['length'] - lift['along_m'], 2),
                             agl_m=lift['agl'], gamma_deg=lift['gamma_deg']),
                crossing=crossing,
                min_distance_to_target_m=min(r['distance_to_P_m'] for r in airborne),
                min_agl_after_liftoff_m=min(r['agl'] for r in airborne),
                min_agl_after_first_second_m=(min(r['agl'] for r in after_one_second)
                                              if after_one_second else None),
                max_ias_kmh=max(r['ias'] for r in rows),
                max_agl_m=max(r['agl'] for r in rows),
                max_altitude_m=max(r['altitude'] for r in rows),
                altitude_overshoot_m=round(max(0.0, max(r['altitude'] for r in rows)
                                                  - target['altitude']), 2),
            )
            terrain_region = [r for r in airborne
                              if r['along_m'] >= self.airfield['length'] + 300.0]
            if terrain_region:
                result['min_agl_after_runway_environment_m'] = min(r['agl'] for r in terrain_region)
            if climb:
                # Time-average while tracking the nominal climb, before level-off.
                result['climb_gamma_mean_deg'] = round(sum(r['gamma_deg'] for r in climb) / len(climb), 3)
                result['climb_gamma_min_max_deg'] = [min(r['gamma_deg'] for r in climb),
                                                     max(r['gamma_deg'] for r in climb)]
                result['climb_end_time_s'] = climb[-1]['t']
            checks = {
                'passed_target_plane': reason == 'passed_target_plane',
                'positive_climb_after_liftoff': (result['min_agl_after_first_second_m'] is not None
                                                   and result['min_agl_after_first_second_m'] > 1.0
                                                   and result['max_agl_m'] > 20.0),
                'no_second_ground_contact': not any(r['ground'] for r in airborne),
                'gear_retracted_at_crossing': crossing['gear'] <= 0.1,
                'flaps_retracted_at_crossing': abs(crossing['flaps']) <= 0.5,
                'level_at_crossing': abs(crossing['gamma_deg']) <= 0.75,
                'target_distance_within_15m': crossing['distance_to_P_m'] <= 15.0,
                'target_height_within_10m': abs(crossing['altitude'] - target['altitude']) <= 10.0,
                'throttle_96_at_crossing': abs(crossing['throttle'] - 96.0) <= 0.5,
                'terrain_clearance_after_runway_environment_ge_80m': (
                    result.get('min_agl_after_runway_environment_m') is not None
                    and result['min_agl_after_runway_environment_m'] >= 80.0),
            }
            result['checks'] = checks
            result['qualified'] = all(checks.values())
        else:
            result['qualified'] = False
        return result


def load_afghan_scenario(kind='recorded'):
    if kind == 'recorded':
        return json.loads(RECORDED_SCENARIO.read_text(encoding='utf8'))
    data = json.loads((OLD_LAB / 'data' / 'scenarios.json').read_text(encoding='utf8'))
    return data['scenarios']['afghan_mountain']


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--forward-from-end', type=float, default=2000.0)
    parser.add_argument('--height', type=float, default=300.0)
    parser.add_argument('--gamma', type=float, default=5.0)
    parser.add_argument('--tau', type=float, default=1.5)
    parser.add_argument('--sink-limit', type=float, default=0.8)
    parser.add_argument('--cleanup-agl', type=float, default=20.0)
    parser.add_argument('--start-offset', type=float, default=0.0,
                        help='从跑道入口向起飞方向后移的起始位置，用于检验滑跑距离变化的适应性')
    parser.add_argument('--max-seconds', type=float, default=120.0)
    parser.add_argument('--dataset', choices=['recorded', 'synthetic'], default='recorded',
                        help='recorded=AFGHAN-REC-DEP 实飞场景；synthetic=已归档 AFGHAN-SYN-LOW 方法验证')
    parser.add_argument('--out', default='out/takeoff_probe.json')
    args = parser.parse_args()
    scenario = load_afghan_scenario(args.dataset)
    harness = TakeoffHarness(scenario, {}, max_seconds=args.max_seconds)
    result = harness.run(args.forward_from_end, args.height, args.gamma, args.tau,
                         args.sink_limit, args.cleanup_agl, args.start_offset)
    output = HERE / args.out
    output.parent.mkdir(parents=True, exist_ok=True)
    output.write_text(json.dumps(result, ensure_ascii=False, allow_nan=False), encoding='utf8')
    summary = {k: result.get(k) for k in (
        'reason', 'duration_s', 'qualified', 'liftoff', 'crossing', 'min_distance_to_target_m',
        'min_agl_after_liftoff_m', 'min_agl_after_first_second_m', 'max_ias_kmh', 'max_agl_m',
        'min_agl_after_runway_environment_m',
        'max_altitude_m', 'altitude_overshoot_m',
        'climb_gamma_mean_deg', 'climb_gamma_min_max_deg', 'checks', 'phases')}
    print(json.dumps(summary, ensure_ascii=False, indent=2))
    print('saved:', output)


if __name__ == '__main__':
    main()
