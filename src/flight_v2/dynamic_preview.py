"""Read-only route forecast for the dynamic HUD."""
import math
from concurrent.futures import ThreadPoolExecutor
from copy import copy
from dataclasses import replace
from threading import Event
from types import SimpleNamespace

from .console import log
from .dynamic_flight import (airfield_endpoints, bomb_targets, build_approach, choose_landing, cruise_legs, cruise_nodes,
                             ground_start_runway, is_airborne, landing_aim_point, planned_route_nodes)
from .sim_dynamic import DT, Harness


def full_plan(c):
    s, objects = c.previous, c.raw.objects
    nodes = planned_route_nodes(c, s, objects)
    if c.phase in ('启动', '滑跑', '爬升', '一边'):
        runway = c.strip
        end = landing_aim_point(runway, max(runway.length, runway.position(s)[0]), 0)
        s = replace(s, east=end[0], north=end[1])
        nodes = [nodes[0], ('离场', 'turn', *end), *planned_route_nodes(c, s, objects)[1:]]
    elif c.phase != '前往目标':
        return nodes
    # Estimate the return runway from the last planned point until RTB selects it.
    s = replace(s, east=nodes[-1][2], north=nodes[-1][3])
    choice = choose_landing(s, objects, c.grid, c.map_level)
    if choice:
        opts = c.options
        planner = copy(c)
        planner._rng = copy(c._rng)
        touchdown, left = planner._landing_scatter(choice.runway)
        plan = build_approach(choice, opts.approach_distance, opts.glide_angle, touchdown,
                              c.grid, c.bounds)
        legs = cruise_legs(c, s, (plan.join_east, plan.join_north), plan.runway.heading, c.return_seed)
        nodes.extend(cruise_nodes(legs))
        nodes.extend([('进近入口', 'join', plan.join_east, plan.join_north),
                      ('落点', 'landing', *landing_aim_point(plan.runway, touchdown, left))])
    return nodes


def snapshot(live):
    c = copy(live)
    if hasattr(c, 'solver'):
        # A preview never submits to, or consumes results from, the live planner.
        c.solver = None
        c._profile_job = None
    c._rng = copy(live._rng)
    c._announce = lambda: None
    s = c.previous
    state = {**c.raw.state, 'gear, %': s.gear, 'flaps, %': s.flaps}
    c.raw = SimpleNamespace(state=state, objects=list(c._objects()))
    info = dict(map_min=s.map_key[0], map_max=s.map_key[1])
    sim = Harness({'state': state, 'indicators': {}, 'map_obj.json': c.raw.objects,
                   'map_info.json': info}, c.map_level, c.options, None, initial=s, grid=c.grid)
    c.joy = sim.joystick
    c.joy.throttle_dir = c.drive
    if c.manual_mouse:
        if is_airborne(s):
            c.begin_airborne(c.joy, s)
        else:
            c.strip = ground_start_runway(s, c.raw.objects)
            if c.strip:
                c.begin_ground(c.joy)
    return c, sim


def simulate(c, sim, stop, publish, seconds=2400):
    s, joy = c.previous, sim.joystick
    track = s.yaw
    if s.map_dx is not None and s.map_dy is not None and (s.map_dx or s.map_dy):
        track = math.atan2(s.map_dx, -s.map_dy)
    path = [(s.east, s.north)]
    with sim.open_bridge() as sim.proc:
        sim.telemetry = sim.node_call(dict(
            cmd='init', model=s.model, east=s.east, north=s.north, height=s.height,
            groundHeight=sim.true_ground(s.east, s.north), ground=c.phase in ('启动', '滑跑', '刹车'),
            yaw=s.yaw, pitch=s.pitch, roll=s.roll, track=track, vy=s.vy,
            ias=s.ias, tas=s.tas, flaps=s.flaps, throttle=joy.throttle,
            axes=c.sent, rates=list(map(math.degrees, c.rates)),
            controls=[(v or 0)/100 for v in s.surfaces]))
        axes = c.sent
        status = '模拟超时'
        for frame in range(round(seconds/DT)):
            if stop.is_set():
                return
            joy.advance(DT)
            data = sim.step_physics(axes, joy.throttle, joy.flap_target, joy.throttle_dir < 0)
            sample, c.raw.state = sim.sample(data)
            now = s.at + sim.time
            c.ingest(replace(sample, at=now, state_at=now, map_key=s.map_key), now)
            if data['crashed'] or not c.engaged or c.dt is None:
                status = '模拟撞地' if data['crashed'] else '模拟中断'
                break
            output = c.step()
            if output is not None:
                axes = joy.send(output)
                c.feedback(axes)
            if frame % 40 == 0:
                path.append((sample.east, sample.north))
                if frame % 400 == 0:
                    publish(tuple(path), '模拟中 · '+c.phase)
            if c.phase == '停稳':
                status = '模拟 · 已停稳'
                break
        path.append((sample.east, sample.north))
        publish(tuple(path), status)


class RoutePreview:
    def __init__(self):
        self.pool = ThreadPoolExecutor(max_workers=1)
        self.key = None
        self.stop = Event()

    def cancel(self):
        self.stop.set()
        self.key = None

    def close(self):
        self.cancel()
        self.pool.shutdown(cancel_futures=True)

    def update(self, live):
        s, objects = live.previous, live._objects()
        phase = live.phase
        stage = '离场' if phase in ('启动', '滑跑', '爬升', '一边') else phase
        if phase in ('拉平', '刹车', '停稳') and self.key and self.key[0] is live.plan_epoch:
            return self.nodes, *self.job.result
        targets = tuple(sorted(t.key for t in bomb_targets(s, objects))) if stage in ('离场', '前往目标') else None
        key = (live.plan_epoch, s.map_key, live.map_level, s.model, stage, live.options,
               live.bomb_target and live.bomb_target.key, live.arrival, targets,
               tuple(airfield_endpoints(s, objects)), live.turn_inbound, bool(live.detour))
        if key != self.key:
            self.cancel()
            self.key = key
            self.stop = stop = Event()
            c, sim = snapshot(live)
            self.nodes = full_plan(c)
            self.job = job = SimpleNamespace(result=((), '模拟准备中'))
            if c.grid is None:
                job.result = ((), '无地图高程')
            elif c.manual_mouse or stage in ('停稳', '等待机场'):
                job.result = ((), '等待任务')
            else:
                def publish(path, status):
                    job.result = path, status

                def run():
                    if stop.is_set():
                        return
                    try:
                        simulate(c, sim, stop, publish)
                    except Exception as exc:
                        publish((), '模拟失败')
                        log(f'航线预演失败 {exc}')

                self.pool.submit(run)
        path, status = self.job.result
        return self.nodes, path, ('恢复自动 · ' if live.manual_mouse else '') + status
