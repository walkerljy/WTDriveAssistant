"""War Thunder live mission geometry with the route lab's vertical solver."""
from concurrent.futures import ThreadPoolExecutor
import math

from .console import log
from .dynamic_flight import DynamicApp, DynamicPilot, bomb_targets, nearest_target, terrain_elevation
from .geometry import clamp, wrap


CLEARANCE = 150.0
HALF_WIDTH = 300.0
RETARGET_GAIN_M = 5000.0
RETARGET_B_DISTANCE_M = 10000.0


def solve_leg(grid, bounds, a, b):
    from experiments.modular_route_lab_20261225.taut_planner import taut_profile

    def sample(east, north):
        return [terrain_elevation(grid, bounds, e, n) for e, n in zip(east, north)]

    return taut_profile(None, a, b, sample_terrain=sample, clearance_m=CLEARANCE,
                        half_width_m=HALF_WIDTH, target_spacing_m=150,
                        climb_gradient=.045, descent_gradient=.045)


class ModularPilot(DynamicPilot):
    def __init__(self, *args, **kwargs):
        self.solver = None
        self._profile_job = None
        super().__init__(*args, **kwargs)
        self.auto_drop = True

    def _reset_dynamic(self):
        super()._reset_dynamic()
        self._profile_key = None
        self._profile = None
        self.profile_status = '未规划'
        self._retarget_gate = None
        self._target_visible = False

    def _announce(self):
        log('模块航线：' + self.note)

    def _set_bomb_target(self, s, target):
        super()._set_bomb_target(s, target)
        self._retarget_gate = self.bomb_gate
        self._target_visible = True

    def _refresh_target(self, s):
        self.next_target_check = s.at + self.options.target_check_interval
        old = self.bomb_target
        if old is None:
            return self._start_outbound(s)
        fresh = bomb_targets(s, self._objects())
        current = next((t for t in fresh if t.key == old.key), None)
        self._target_visible = current is not None
        old_distance = math.hypot(old.east-s.east, old.north-s.north)
        # Online routes have no separate B on a straight-in approach. In that
        # case lock using C; once an explicit turn gate is passed, stay locked.
        gate = self._retarget_gate or self.bomb_entry
        if (self.phase == '前往目标' and not self.bomb_run and gate is not None
                and (self._retarget_gate is None or self.bomb_gate is not None)):
            b_distance = math.dist((s.east, s.north), gate)
            if b_distance > RETARGET_B_DISTANCE_M:
                candidate = nearest_target(t for t in fresh if t.key != old.key)
                if candidate is not None and old_distance - candidate.distance >= RETARGET_GAIN_M:
                    self.airborne_task = False
                    self._set_bomb_target(s, candidate)
                    self.note = (f'改飞新目标：近 {(old_distance-candidate.distance)/1000:.1f} km，'
                                 f'距旧路线锁定点 {b_distance/1000:.1f} km')
                    self._announce()
                    return True
        self.bomb_target = current or old
        return True

    def _open_bay(self, s):
        if self.auto_drop and self.grid is not None and self.bounds is not None:
            super()._open_bay(s)

    def _attempt_bomb(self, s, target):
        # Do not pass off a flat AGL estimate as a terrain-checked release.
        if not self.auto_drop or not self._target_visible or self.grid is None or self.bounds is None:
            return False
        return super()._attempt_bomb(s, target)

    def _planned_height(self, s, destination, baseline, floor):
        fallback = max(baseline, floor)
        if s.agl is not None:
            floor = max(floor, s.height - s.agl + 30)
        here = (s.east, s.north)
        distance = math.dist(here, destination)
        key = (self.plan_epoch, s.map_key, self.phase, destination,
               self.bomb_target.key if self.phase == '前往目标' and self.bomb_target else None,
               id(self.grid), self.energy_circle_checked)
        if key != self._profile_key:
            self._profile_key = key
            self._profile = None
            self.profile_status = '待规划'
        if self._profile_job and self._profile_job[0].done():
            job, old_key, origin = self._profile_job
            self._profile_job = None
            if old_key == key and self.engaged:
                try:
                    plan = job.result()
                    if plan['feasible']:
                        self._profile = (origin, plan)
                        self.profile_status = '绷紧绳'
                    else:
                        self.profile_status = '回退：剖面不可行或地形覆盖不足'
                except Exception as exc:
                    self.profile_status = '回退：规划器异常'
                    log(f'模块航线：{self.profile_status}：{exc}')
                log(f'模块航线：{self.phase} {self.profile_status}')
        if self.grid is None or self.bounds is None:
            self.profile_status = '回退：无地形'
            return fallback
        if self.options.cruise_altitude is not None or self.options.altitude_mode == 'msl':
            self.profile_status = '手动巡航高度'
            return fallback
        bearing = math.atan2(destination[0]-here[0], destination[1]-here[1])
        if self.detour or self.brake_side or abs(wrap(s.yaw-bearing)) > math.radians(15):
            return fallback
        if (self._profile is None and self._profile_job is None and self.solver is not None
                and self.profile_status == '待规划' and 2500 <= distance <= 180000):
            if self.phase == '前往目标' and destination == self.bomb_entry:
                endpoint = self.bomb_level_altitude
            elif self.phase == '返航' and self.arrival and not self.midpoint:
                endpoint = self.arrival.join_altitude
            else:
                ground = terrain_elevation(self.grid, self.bounds, *destination)
                endpoint = None if ground is None else ground + max(400, self.cruise_height)
            if endpoint is not None:
                gamma = math.degrees(math.atan2(s.vy or 0, max(35, s.tas/3.6)))
                if abs(gamma) > math.degrees(math.atan(.045)):
                    return fallback
                a = dict(east=here[0], north=here[1], altitude=s.height, gamma=gamma)
                b = dict(east=destination[0], north=destination[1], altitude=endpoint)
                self._profile_job = (self.solver.submit(solve_leg, self.grid, self.bounds, a, b), key, here)
                self.profile_status = '求解中'
        if self._profile:
            (e, n), p = self._profile
            de, dn = s.east-e, s.north-n
            along = de*p['ux'] + dn*p['uy']
            cross = de*p['uy'] - dn*p['ux']
            if 0 <= along <= p['D'] and abs(cross) <= HALF_WIDTH/2:
                look = min(p['D'], along + max(35, s.tas/3.6)*5)
                i = min(int(look/p['ds']), p['M']-2)
                frac = clamp(look/p['ds']-i, 0, 1)
                height = (1-frac)*p['H'][i] + frac*p['H'][i+1]
                return max(floor, height)
        return fallback


class ModularApp(DynamicApp):
    quick_controller = ModularPilot

    def __init__(self, args, profiles):
        super().__init__(args, profiles)
        self.control.auto_drop = not args.no_auto_drop
        self.control.solver = ThreadPoolExecutor(max_workers=1, thread_name_prefix='route-profile')

    def run(self):
        try:
            super().run()
        finally:
            self.control.solver.shutdown(wait=False, cancel_futures=True)

    def on_engaged(self):
        super().on_engaged()
        if self.control.grid is None:
            log('模块航线：无地形网格，使用动态航线回退；本轮自动投放不可用。')

    def mode_status(self):
        status = super().mode_status().replace('动态', '模块航线', 1)
        if self.control.engaged and self.control.phase in ('前往目标', '返航'):
            status += ' · ' + self.control.profile_status
        return status


if __name__ == '__main__':
    from .__main__ import main
    raise SystemExit(main(combined=True, circuit=True, modular=True))
