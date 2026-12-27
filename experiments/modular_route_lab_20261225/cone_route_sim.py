"""双锥候选路线的真实JS IL-28连续联仿（开发版）。

先验证地面→P→A。默认只跑到A所在计划时刻，便于对照低维搜索。
本文件不连接游戏/8111/vJoy。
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
for p in (ROOT, HERE, ROOT / 'experiments' / 'adaptive_route_lab_20261223'):
    if str(p) not in sys.path:
        sys.path.insert(0, str(p))

from takeoff_lab import (DT, MODEL, TakeoffHarness, TakeoffPilot, SimJoystick,
                         load_afghan_scenario)
from src.flight_v2.control import load_profiles
from src.flight_v2.geometry import clamp


class ConeRoutePilot(TakeoffPilot):
    def __init__(self, profiles, *, target, actions, stage='A', route_plan=None, **kw):
        super().__init__(profiles, target=target, **kw)
        self.actions = actions
        self.stage = stage
        self.route_plan = route_plan
        self.route_started = False
        self.route_t0 = None
        self.crossing_state = None
        self.segment = '起飞→P'
        self.route_time = 0.0
        self.lateral_mode = kw.get('lateral_mode', 'schedule')
        self.tent = None
        self.tent_peak_state = None

    def command_bank_gamma(self, sample, bank_deg, gamma_deg, gamma_feedback=0.0):
        """给姿态内环保定坡度/航迹角；保留真实滚转和俯仰响应。"""
        v = max(sample.tas / 3.6, 30.0)
        desired_bank = clamp(bank_deg, -self.bank_limit, self.bank_limit)
        synthetic_course = sample.yaw + math.radians(desired_bank / 1.6)
        vy = v * math.tan(math.radians(gamma_deg)) + gamma_feedback
        _, actual_bank, pitch = self.attitude(sample, synthetic_course, vy, False, 0.0)
        return synthetic_course, actual_bank, pitch

    def guide(self, sample, x, y, h):
        if not self.route_started:
            p = self.waypoint
            dx, dy = sample.east - p['east'], sample.north - p['north']
            along_delta = dx * math.sin(self.strip.heading) + dy * math.cos(self.strip.heading)
            if along_delta < -1e-6:
                return super().guide(sample, x, y, h)
            self.route_started = True
            self.route_t0 = sample.at
            self.phase = '离场衔接'
            self.crossing_state = dict(
                t=sample.at, east=sample.east, north=sample.north, altitude=sample.height,
                ias=sample.ias, tas=sample.tas, yaw_deg=math.degrees(sample.yaw),
                gamma_deg=math.degrees(math.atan2(sample.vy, max(sample.tas / 3.6, 1.0))),
                roll_deg=math.degrees(sample.roll), gear=sample.gear, flaps=sample.flaps)

        self.route_time = sample.at - self.route_t0
        if self.route_time >= 60.0 - 1e-9 and self.tent is None:
            self._start_tent(sample)
        if self.tent is not None:
            return self._guide_tent(sample)

        if self.stage in ('A', 'B', 'target'):
            # 照搬点质量搜索的P→A动作作为第一次真实JS跟踪试验；它不是硬编码最终飞控。
            idx = min(len(self.actions) - 1, int((self.route_time + 1e-7) // 5.0))
            bank, gamma = self.actions[idx]['bank_deg'], self.actions[idx]['gamma_deg']
            self.segment = f'西北出口/P→A · 动作{idx}'
            self.phase = '离场衔接'
            self.note = f'route t {self.route_time:.2f}s; bank cmd {bank:+.0f}; gamma cmd {gamma:.1f}'
            self.power(96.0)
            return self.command_bank_gamma(sample, bank, gamma)

        raise NotImplementedError('unknown stage')

    def _start_tent(self, sample):
        b = self.route_plan['B']
        k = math.tan(math.radians(5.0))
        de, dn = b['east'] - sample.east, b['north'] - sample.north
        d = math.hypot(de, dn)
        course = math.degrees(math.atan2(de, dn)) % 360
        sstar = (d + (b['altitude'] - sample.height) / k) / 2.0
        self.tent = dict(
            A=dict(east=sample.east, north=sample.north, altitude=sample.height,
                   ias=sample.ias, tas=sample.tas, heading_deg=math.degrees(sample.yaw),
                   gamma_deg=math.degrees(math.atan2(sample.vy, sample.tas / 3.6)),
                   time=sample.at),
            B=dict(east=b['east'], north=b['north'], altitude=b['altitude']),
            D=d, course_deg=course, s_from_A=0.0, s_star=sstar,
            peak_altitude=sample.height + k * sstar,
        )
        self.segment = '拱形爬升 A→M'
        self.phase = '锥面爬升'

    def _guide_tent(self, sample):
        k = math.tan(math.radians(5.0))
        t = self.tent
        crs = math.radians(t['course_deg'])
        s = (sample.east - t['A']['east']) * math.sin(crs) + (sample.north - t['A']['north']) * math.cos(crs)
        t['s_from_A'] = s
        v = max(sample.tas / 3.6, 30.0)
        if self.segment == '拱形爬升 A→M':
            if s >= t['s_star']:
                self.tent_peak_state = dict(
                    t=sample.at, east=sample.east, north=sample.north, altitude=sample.height,
                    ias=sample.ias, tas=sample.tas, heading_deg=math.degrees(sample.yaw),
                    gamma_deg=math.degrees(math.atan2(sample.vy, sample.tas / 3.6)), s=s)
                self.segment = '拱形下滑 M→B'
                self.phase = '锥面下滑'
            else:
                self.phase = '锥面爬升'
                self.power(96.0)
                h_ref = t['A']['altitude'] + k * s
                corr = clamp((h_ref - sample.height) / 3.0, -2.0, 2.0)
                vy = v * math.tan(math.radians(5.0)) + corr
                _, bank, pitch = self.attitude(sample, crs, vy, False, 0.0)
                self.note = f'A→M s={s:.0f}/{t["s_star"]:.0f}m; alt ref {h_ref:.1f}; actual {sample.height:.1f}; corr {corr:+.2f}m/s'
                return crs, bank, pitch
        if self.segment == '拱形下滑 M→B':
            if self.stage == 'target' and s >= t['D']:
                self.segment = 'B→目标平飞'
                self.phase = '轰炸前平飞'
            else:
                self.phase = '锥面下滑'
                self.power(-1)
                h_ref = t['B']['altitude'] + k * (t['D'] - s)
                corr = clamp((h_ref - sample.height) / 3.0, -2.0, 2.0)
                vy = v * math.tan(math.radians(-5.0)) + corr
                _, bank, pitch = self.attitude(sample, crs, vy, False, 0.0)
                self.note = f'M→B s={s:.0f}/{t["D"]:.0f}m; alt ref {h_ref:.1f}; actual {sample.height:.1f}; corr {corr:+.2f}m/s'
                return crs, bank, pitch
        if self.segment == 'B→目标平飞':
            self.phase = '轰炸前平飞'
            # B后暂定同线、4150m附近稳定，速度目标500km/h并限96%。
            h_ref = t['B']['altitude']
            vy = clamp((h_ref - sample.height) / 2.0, -1.5, 3.0)
            thr = clamp(55.0 + 2.2 * (500.0 - sample.ias), 0.0, 96.0)
            self.power(thr)
            _, bank, pitch = self.attitude(sample, crs, vy, False, 0.0)
            self.note = f'B→目标平飞; alt ref {h_ref:.1f}; actual {sample.height:.1f}; IAS {sample.ias:.1f}; thr target {thr:.1f}'
            return crs, bank, pitch
        raise RuntimeError('unknown tent segment')


class ConeRouteHarness(TakeoffHarness):
    def run_route(self, actions, stage='A', route_plan=None, max_seconds=200.0, pilot_cls=None):
        """与takeoff_lab相同的初始化与JS物理，但过了P后继续控制。"""
        target_along = self.airfield['length'] + 1800.0
        target = dict(name='TK-P', east=self.threshold[0] + self.dir[0] * target_along,
                      north=self.threshold[1] + self.dir[1] * target_along,
                      altitude=self.airfield['elevation'] + 200.0, along_m=target_along)
        self.target = target
        self.proc = subprocess.Popen(
            ['node', str(ROOT / 'simulator' / 'dynamic_bridge.js')],
            stdin=subprocess.PIPE, stdout=subprocess.PIPE, stderr=subprocess.PIPE,
            text=True, encoding='utf8', bufsize=1,
            creationflags=getattr(subprocess, 'CREATE_NO_WINDOW', 0))
        try:
            first = self.threshold
            tel = self.node_call(dict(cmd='init', north=first[1], east=first[0],
                                      height=self.airfield['elevation'],
                                      groundHeight=self.true_ground(*first), ground=True,
                                      yaw=self.heading, pitch=0.0, roll=0.0, vy=0.0,
                                      ias=0.0, tas=0.0, throttle=0.0, flaps=0.0, model=MODEL))
            self.telemetry = tel
            self.time = tel['time']
            self.joy = SimJoystick({'throttle 1, %': 0.0, 'RPM 1': 0.0, 'RPM 2': 0.0,
                                    'gear, %': 100.0, 'flaps, %': 0.0})
            profiles = load_profiles(ROOT / 'src' / 'flight_v2' / 'profiles.json')
            pilot_class = pilot_cls or ConeRoutePilot
            pilot = pilot_class(profiles, target=target, actions=actions, stage=stage,
                               route_plan=route_plan, gamma_deg=5.0, capture_tau_s=1.5,
                               level_sink_limit_m_s=0.8, cleanup_agl_m=20.0)
            pilot.takeoff_strip = self.runway
            pilot.terrain = self.terrain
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
            while self.time <= max_seconds:
                sample, state = self.raw_and_sample(self.telemetry)
                pilot.raw.state = state
                if sample.at > pilot.previous.at + 1e-9:
                    pilot.ingest(sample, sample.at)
                row = self.make_row(pilot, sample, self.telemetry)
                row['segment'] = pilot.segment
                row['route_t'] = round(pilot.route_time, 3) if pilot.route_started else None
                row['roll_cmd_deg'] = round(pilot.bank_cmd_deg, 2)
                rows.append(row)
                if pilot.phase != last_phase:
                    last_phase = pilot.phase
                    phases.append(dict(time=row['t'], phase=pilot.phase, note=pilot.note))
                if self.telemetry['crashed']:
                    reason = 'crashed'
                    break
                if pilot.route_started and pilot.stage == 'A' and pilot.route_time >= 60.0 - 1e-9:
                    reason = 'reached_A_plan_time'
                    break
                if (pilot.tent is not None and pilot.segment == '拱形下滑 M→B'
                        and pilot.stage == 'B' and pilot.tent['s_from_A'] >= pilot.tent['D']):
                    reason = 'reached_B_tent_distance'
                    break
                if (pilot.tent is not None and pilot.segment == 'B→目标平飞'
                        and math.hypot(row['east'] - route_plan['target']['east'],
                                        row['north'] - route_plan['target']['north']) <= 300.0):
                    reason = 'reached_target_region'
                    break
                if getattr(pilot, 'done_reason', None):
                    reason = pilot.done_reason
                    break
                if any(not r['ground'] for r in rows) and row['ground'] and not getattr(pilot, 'allow_ground_roll', False):
                    reason = 'ground_contact_after_liftoff'
                    break
                if getattr(pilot, 'ground_roll_active', False):
                    # 接地后：发动机慢车、杆舵回中、持续刹车；JS 的地面模型独立积分滑跑。
                    if pilot.joy.throttle > 0.0:
                        pilot.joy.throttle = 0.0
                    pilot.joy.throttle_stop()
                    self.step_physics((0.0, 0.0, 0.0), 0.0, pilot.joy.flap_target, True)
                    if self.telemetry.get('ground') and self.telemetry.get('ias', 999.0) <= 0.5:
                        pilot.done_reason = 'stopped_after_touchdown_brake'
                        pilot.phase = '跑道内停稳'
                        reason = 'stopped_after_touchdown_brake'
                        sample, state = self.raw_and_sample(self.telemetry)
                        row = self.make_row(pilot, sample, self.telemetry)
                        row['segment'] = pilot.segment
                        rows.append(row)
                        break
                    continue
                pilot.telemetry_now = self.telemetry
                out = pilot.step()
                if getattr(pilot, 'ground_roll_active', False) and not getattr(pilot, '_ground_handoff_done', False):
                    # 首次检出接地的同一物理步就切慢车/回中/刹车。旧流程先让
                    # joy.advance 再走一步，可能把油门45→50%带进接地首步导致弹跳。
                    pilot._ground_handoff_done = True
                    pilot.joy.throttle = 0.0
                    pilot.joy.throttle_stop()
                    applied = self.joy.send((0.0, 0.0, 0.0))
                    pilot.feedback(applied)
                    self.step_physics(applied, 0.0, pilot.joy.flap_target, True)
                    if self.telemetry.get('ground') and self.telemetry.get('ias', 999.0) <= 0.5:
                        pilot.done_reason = 'stopped_after_touchdown_brake'
                        pilot.phase = '跑道内停稳'
                    continue
                if out is not None:
                    applied = self.joy.send(out)
                    pilot.feedback(applied)
                self.joy.advance(DT)
                self.step_physics(applied if out is not None else self.joy.axes,
                                  self.joy.throttle, self.joy.flap_target,
                                  bool(getattr(pilot, 'want_brake', False)))
                if getattr(pilot, 'ground_roll_active', False) and self.telemetry.get('ground') and self.telemetry.get('ias', 999.0) <= 0.5:
                    pilot.done_reason = 'stopped_after_touchdown_brake'
                    pilot.phase = '跑道内停稳'
            result = dict(captured_at=time.strftime('%Y-%m-%d %H:%M:%S'), model=MODEL,
                          offline=True, reason=reason, duration_s=round(self.time, 3),
                          stage=stage, target=target, crossing_at_P=pilot.crossing_state,
                          final_telemetry={k: self.telemetry.get(k) for k in
                                           ('time', 'east', 'north', 'height', 'ias', 'tas', 'yaw', 'pitch', 'roll', 'ground', 'crashed', 'flaps')},
                          tent=pilot.tent, tent_peak_state=pilot.tent_peak_state,
                          program=getattr(pilot, 'program_info', None),
                          phases=phases, events=self.joy.events, trace=rows)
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


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--stage', default='A', choices=['A', 'B', 'target'])
    ap.add_argument('--out', default='out/cone_route_test/to_A.json')
    ap.add_argument('--max-seconds', type=float, default=200.0)
    args = ap.parse_args()
    probe = json.loads((HERE / 'out' / 'departure_direction_probe'
                        / 'gate_mode_cap5_free_b000.json').read_text(encoding='utf8'))
    actions = probe['commands'][:12]
    h = ConeRouteHarness(load_afghan_scenario('recorded'), {}, max_seconds=args.max_seconds)
    plan = json.loads((HERE / 'out' / 'cone_route_candidate_v0.json').read_text(encoding='utf8'))
    res = h.run_route(actions, stage=args.stage, route_plan=plan, max_seconds=args.max_seconds)
    out = HERE / args.out
    out.parent.mkdir(parents=True, exist_ok=True)
    out.write_text(json.dumps(res, ensure_ascii=False, allow_nan=False), encoding='utf8')
    last = res['trace'][-1]
    print('reason', res['reason'], 't', res['duration_s'], 'last', {k: last[k] for k in
          ['east', 'north', 'altitude', 'ias', 'yaw_deg', 'roll_deg', 'pitch_deg', 'gamma_deg', 'throttle', 'phase']})
    print('tent peak state', res.get('tent_peak_state'))
    print('saved', out)


if __name__ == '__main__':
    main()
