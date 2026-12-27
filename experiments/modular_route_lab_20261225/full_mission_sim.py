"""连续任务联仿：真实 JS 模型，从跑道静止起飞到目标、返航 F 点。

本文件只扩展已验证的去程 ProgramPilot；控制指令不来自离线重放，而由每个
20 Hz 采样点的真实 telemetry 计算。开发阶段可用 --stop-at EF 只检查 D→E→F。
"""
import argparse
import json
import math
import sys
import time
from pathlib import Path
import numpy as np

ROOT = Path(__file__).resolve().parents[2]
HERE = Path(__file__).resolve().parent
for p in (ROOT, HERE, ROOT / 'experiments' / 'adaptive_route_lab_20261223'):
    if str(p) not in sys.path:
        sys.path.insert(0, str(p))

from auto_program_sim import ProgramPilot
from cone_route_sim import ConeRouteHarness
from taut_planner import taut_profile
from takeoff_lab import load_afghan_scenario
from src.flight_v2.geometry import clamp, wrap
from src.flight_v2.autopilot import Runway
from src.flight_v2.telemetry import Sample

G_TURN = 9.81
RUNWAY_H = 1969.0
G_POINT = dict(east=40979.56822166, north=-50577.9289889, altitude=2169.0)
RUNWAY_HEADING = 165.3
K8 = math.tan(math.radians(8.0))
K5 = math.tan(math.radians(5.0))
S_POINT = dict(east=41994.61, north=-54447.03)
DIR_TAKEOFF = (math.sin(math.radians(345.3)), math.cos(math.radians(345.3)))


def state_of(sample):
    return dict(t=sample.at, east=sample.east, north=sample.north,
                altitude=sample.height, ias=sample.ias, tas=sample.tas,
                vy=sample.vy, gamma=math.degrees(math.atan2(sample.vy, max(sample.tas / 3.6, 1.0))),
                heading=math.degrees(sample.yaw) % 360,
                roll=math.degrees(sample.roll), pitch=math.degrees(sample.pitch),
                gear=sample.gear, flaps=sample.flaps)


def load_F_candidate(t=80.0):
    """从已完成的 G→F 反向束搜索中取“先左转后沿跑道外延直线”的一族候选。"""
    rows = json.loads((HERE / 'out' / 'reverse_turn_search_v2.json').read_text(encoding='utf8'))
    good = []
    for q in rows:
        if q['F_cone_margin'] < 80 or q['E_cone_margin'] < 80:
            continue
        if abs(q['t'] - t) > 1e-6 or q['bank_actions'][:2] != [-15.0, -25.0]:
            continue
        brg = (math.degrees(math.atan2(G_POINT['east'] - q['x'], G_POINT['north'] - q['y'])) - RUNWAY_HEADING + 180) % 360 - 180
        if abs(brg) < 2.0:
            good.append((abs(brg), q))
    if not good:
        raise RuntimeError('no aligned F candidate at t=' + str(t))
    q = min(good, key=lambda a: a[0])[1]
    dist = math.hypot(q['x'] - G_POINT['east'], q['y'] - G_POINT['north'])
    # 沿直线 F→G 恰以 8° 下降所需的端点高度；比搜索值略低几米。
    hf = G_POINT['altitude'] + K8 * dist
    return dict(east=q['x'], north=q['y'], altitude=hf,
                search_altitude=q['H'], distance_to_G=dist, search_t=q['t'],
                search_bearing_error_deg=q['search_bearing_error_deg'] if 'search_bearing_error_deg' in q else brg,
                E_cone_margin_m=q['E_cone_margin'], F_cone_margin_m=q['F_cone_margin'])


class FullMissionPilot(ProgramPilot):
    def __init__(self, *a, **kw):
        # 必须在 ProgramPilot.__init__ 之前初始化，因为 guide 首次调用会进 _start_program。
        self.full_f_t = kw.pop('full_f_t', 80.0)
        self.full_ef_clearance = kw.pop('full_ef_clearance', 120.0)
        # circle 是优先试验分支；两次真实 JS 右/左 R2km 试验均失速下沉撞地后，
        # 正式回退到 stepped。复现圈试验需显式传 full_return_mode='circle'。
        # R=2km 左右两向均因升力不足撞地；改为 R=4km 后左右两向均真实完成一圈并
        # 减速到约278km/h，故默认执行已实测可行的 4km 圈。仅其不可行时才用 stepped。
        self.full_return_mode = kw.pop('full_return_mode', 'circle')
        self.full_circle_dir = kw.pop('full_circle_dir', 'right')
        self.full_circle_radius_m = kw.pop('full_circle_radius_m', 4000.0)
        self.full_circle_speed = kw.pop('full_circle_speed', 250.0)
        self.full_fg_speed = kw.pop('full_fg_speed', 250.0)
        self.stop_at = kw.pop('stop_at', 'F')
        self.full = dict(events=[], enabled=True)
        super().__init__(*a, **kw)
        self.poststage = None
        self.ef_ctx = None
        self.fg_ctx = None
        self.h_turn_target = 4586.56
        self.turn_target_heading = None
        self.turn_start_heading = None
        self.turn_bank_cmd = None
        self.turn_rollout_lead = None
        self.turn_started_at = None
        self.turn_prev_roll = None
        self.turn_stable = 0.0
        self.last_s = 0.0
        self.circle_ctx = None

    def _event(self, name, sample, **kw):
        row = dict(name=name)
        row.update(state_of(sample))
        row.update(kw)
        self.full['events'].append(row)
        if self.program_info is not None:
            self.program_info['return_mission'] = self.full
        return row

    def _begin_return(self, sample):
        """D 事件帧开始左转。航向目标将在 E→F 规划后核对。"""
        self.after_d = True
        self.poststage = 'turn_bank'
        self.bank_limit = 85.0
        self.turn_start_heading = math.degrees(sample.yaw) % 360
        # 由标定公式得 H≈4586 m 时指令坡度约 79.2°、提前改出约 11.4°。
        h = sample.height
        self.turn_bank_cmd = 55.086745 + 1.98484853e-3 * h + 7.12370126e-7 * h * h
        self.turn_rollout_lead = 7.8555 + 1.90858e-4 * h + 1.28298e-7 * h * h
        self.turn_started_at = sample.at
        self.turn_prev_yaw = sample.yaw
        self.turn_turned = 0.0
        self.turn_stable = 0.0
        self._event('D_turn_started_left', sample, bank_cmd=-self.turn_bank_cmd,
                    rollout_lead_deg=self.turn_rollout_lead)

    def _begin_ef(self, sample, target_heading):
        E = state_of(sample)
        F = load_F_candidate(self.full_f_t)
        # 规划屏障=横向±100m最高地形+clearance。实际JS有跟踪误差，不能按
        # 恰好80m屏障规划；默认提高40m，给姿态/高度误差留余量，验证仍按实际≥80m。
        prof = taut_profile(self.terrain, E, F, clearance_m=self.full_ef_clearance)
        if not prof['feasible']:
            self._event('EF_LP_infeasible', sample, message=prof.get('message'))
            self.done_reason = 'EF_taut_LP_infeasible'
            return
        self.ef_ctx = dict(E=E, F=F, prof=prof)
        self.full.update(E=E, F=F, return_mode=self.full_return_mode, EF_summary={k: prof[k] for k in
            ('D', 'M', 'peak_altitude_m', 'peak_at_s_m', 'min_barrier_clearance_m',
             'max_gamma_deg', 'min_gamma_deg', 'contact_count', 'slope_start_deg', 'slope_end_deg')},
            EF_target_heading=target_heading, decel_policy='stepped fallback: F280; 5km380; 10km480; 15km580; 20km680; 25km780; >=30km800')
        self.full['EF_planning_clearance_m'] = self.full_ef_clearance
        self.poststage = 'EF'
        self.phase = 'E→F 返航绷紧绳'
        self.bank_limit = 25.0
        self._event('E_captured_begin_EF', sample, course_deg=prof['course_deg'],
                    heading_error_deg=(target_heading - math.degrees(sample.yaw) + 180) % 360 - 180)

    def _begin_fg(self, sample):
        self.fg_ctx = dict(start=state_of(sample))
        self.poststage = 'FG'
        self.phase = 'F→G 地形感知下降'
        self.bank_limit = 28.0
        # F→G 仍保持 33% 襟翼：全襟翼在此速度/8°下滑需求下升阻比改变，
        # 实际只能稳定到约 -4.6°，无法沿 8° 地形路径到达 G。留着陆阶段再用。
        self.allow_ground_roll = True
        self.ground_roll_active = False
        self.want_brake = False
        self._event('F_captured_begin_FG', sample,
                    distance_to_G=math.hypot(sample.east - G_POINT['east'], sample.north - G_POINT['north']))

    def _begin_circle(self, sample):
        """在真实到F状态相切进入R=2km减速圈。右转中心在右法向，左转在左法向。"""
        hdg = sample.yaw
        R = self.full_circle_radius_m
        if self.full_circle_dir == 'right':
            sign = 1.0; normal = (math.cos(hdg), -math.sin(hdg)); label = '右转'
        elif self.full_circle_dir == 'left':
            sign = -1.0; normal = (-math.cos(hdg), math.sin(hdg)); label = '左转'
        else:
            raise ValueError('circle dir')
        center = (sample.east + R * normal[0], sample.north + R * normal[1])
        rx, ry = sample.east - center[0], sample.north - center[1]
        theta = math.atan2(ry, rx)
        self.circle_ctx = dict(direction=self.full_circle_dir, sign=sign, label=label,
                               center=center, radius_m=R, theta_prev=theta, progress_rad=0.0,
                               completed_laps=0, target_altitude_m=sample.height,
                               entry=state_of(sample), Kp_deg_per_m=0.018, Kd_deg_per_mps=0.18)
        self.full['circle'] = dict(direction=label, radius_target_m=R, center=list(center),
                                   entry=state_of(sample), target_speed_ias=self.full_circle_speed, target_altitude_m=sample.height,
                                   events=[])
        self.poststage = 'CIRCLE'
        self.phase = 'F ' + label + f' {R/1000.0:g} km 减速圈'
        self.bank_limit = 85.0
        self.allow_ground_roll = True
        self.ground_roll_active = False
        self.want_brake = False
        self._event('circle_started', sample, direction=label, center_e=center[0], center_n=center[1],
                    radius_target_m=R, theta_deg=math.degrees(theta))

    def _guide_circle(self, sample):
        c = self.circle_ctx
        ee = c['events'] if 'events' in c else None
        rcx = self.full['circle']
        rx, ry = sample.east - c['center'][0], sample.north - c['center'][1]
        r = max(1.0, math.hypot(rx, ry)); theta = math.atan2(ry, rx)
        dtheta = wrap(theta - c['theta_prev']); c['theta_prev'] = theta
        # 右转(sign=+1)在固定圆心下极角θ递减；左转θ递增，故均为 sign*dθ<0。
        if c['sign'] * dtheta < 0:
            c['progress_rad'] += abs(dtheta)
        c['laps'] = c['progress_rad'] / math.tau
        v = max(sample.tas / 3.6, 30.0)
        yaw = sample.yaw
        vx, vy_ground = v * math.sin(yaw), v * math.cos(yaw)
        rdot = (rx * vx + ry * vy_ground) / r
        er = r - c['radius_m']
        # 标称坡度使当前TAS对应a=v²/R；径向误差/径向速度修坡度。
        phi_ff = math.degrees(math.atan(v * v / (G_TURN * c['radius_m'])))
        corr = c['Kp_deg_per_m'] * er + c['Kd_deg_per_mps'] * rdot
        mag = clamp(phi_ff + corr, 0.0, self.bank_limit)
        desired_bank = c['sign'] * mag
        target_speed = self.full_circle_speed
        thr = clamp(55.0 + 2.2 * (target_speed - sample.ias), 0.0, 96.0)
        self.power(thr)
        # 33%襟翼的放出上限按用户要求放到300 km/h；100%仍留给低速着陆段。
        self.configure(sample.ias <= 320.0, 33.0 if sample.ias <= 300.0 else 0.0)
        vertical_target = c['target_altitude_m']
        vy_corr = clamp((vertical_target - sample.height) / 2.5, -2.5, 2.5)
        self.note = f'{c["label"]}减速圈 laps={c["laps"]:.3f} r={r:.0f}m er={er:+.1f}m rdot={rdot:+.1f}m/s phi_ff={phi_ff:.1f}° corr={corr:+.1f}° bankCmd={desired_bank:+.1f}° actualBank={math.degrees(sample.roll):+.1f}° IAS={sample.ias:.1f} TAS={sample.tas:.1f} H={sample.height:.1f} thr={thr:.0f} gear={sample.gear:.0f} flap={sample.flaps:.0f}'
        # 完成整圈时才允许退出；若第一圈尚未到280，继续绕到下一整圈。
        laps = c['laps']
        while int(laps) > c['completed_laps']:
            c['completed_laps'] += 1
            self._event('circle_lap_completed', sample, laps=c['completed_laps'], progress_rad=c['progress_rad'],
                        radius_actual_m=r, radial_error_m=er, desired_bank_deg=desired_bank)
        if c['completed_laps'] >= 1 and sample.ias <= self.full_circle_speed:
            self._event('circle_exit_at_lap', sample, laps=c['completed_laps'], radius_actual_m=r,
                        radial_error_m=er, target_speed_ias=target_speed)
            self._begin_fg(sample)
            return self._guide_fg(sample)
        return self.command_bank_gamma(sample, desired_bank, 0.0, gamma_feedback=vy_corr)

    def _guide_fg(self, sample):
        de = G_POINT['east'] - sample.east
        dn = G_POINT['north'] - sample.north
        dist = math.hypot(de, dn)
        bearing = math.degrees(math.atan2(de, dn)) % 360.0
        v = max(sample.tas / 3.6, 30.0)
        # 参考高度沿“当前位置→G”以 8° 收向 G，而不是固定高度。
        # 转弯时速度与视线有夹角，沿实际路径的下降角 = atan(tan8*cosδ) ≤ 8°。
        href = G_POINT['altitude'] + K8 * dist
        slope_cos = max(0.0, math.cos(math.radians(bearing) - sample.yaw))
        correction_up = clamp((href - sample.height) / 2.5, -2.0, 3.0)
        vy = -v * K8 * slope_cos + correction_up
        target_speed = self.full_fg_speed
        thr = clamp(55.0 + 2.2 * (target_speed - sample.ias), 0.0, 96.0)
        self.power(thr)
        # flap_target=100% 已在 _begin_fg 选定；不要再用带 33/100 历史约定的
        # SimJoystick.flaps_down 覆盖为 33%。
        self.note = f'F→G d={dist:.0f}m brg={bearing:.2f}° hdgErr={((bearing-math.degrees(sample.yaw)+180)%360-180):+.2f}° Href={href:.1f} H={sample.height:.1f} γref={math.degrees(math.atan2(vy,max(v*slope_cos,1))):+.2f}° IAS={sample.ias:.1f} thr={thr:.0f} gear={sample.gear:.0f} flap={sample.flaps:.0f}'
        if dist <= 25.0:
            self._event('G_reached', sample, distance_to_G=dist, target_heading_final=RUNWAY_HEADING)
            if self.stop_at == 'G':
                self.done_reason = 'development_stop_G_reached'
                return sample.yaw, 0.0, 0.0
            self._begin_final(sample)
            return self._guide_final(sample)
        crs = math.radians(bearing)
        _, bank, pitch = self.attitude(sample, crs, vy, False, sample.agl or 0.0)
        return crs, bank, pitch

    def _begin_final(self, sample):
        self.poststage = 'FINAL'
        self.phase = 'G→跑道 5°进近'
        self.final_ctx = dict(start=state_of(sample), flare=None, touchdown=None)
        self.allow_ground_roll = True
        self.ground_roll_active = False
        self.want_brake = False
        self.bank_limit = 28.0
        self._event('G_captured_begin_final', sample)

    def _select_full_flaps(self, sample):
        """离线联仿的 SimJoystick 兼容实现；实机适配层改用真实襟翼按键。"""
        self.joy.flap_target = 100.0
        if hasattr(self.joy, 'event'):
            self.joy.event('flaps_full_selected', 100.0)

    @staticmethod
    def runway_coords(east, north):
        de, dn = east - S_POINT['east'], north - S_POINT['north']
        return de * DIR_TAKEOFF[0] + dn * DIR_TAKEOFF[1], de * DIR_TAKEOFF[1] - dn * DIR_TAKEOFF[0]

    def _guide_final(self, sample):
        s, cross = self.runway_coords(sample.east, sample.north)
        agl = max(0.0, sample.agl or 0.0)
        v = max(sample.tas / 3.6, 30.0)
        # 接地后由真实 JS 地面摩擦/刹车积分，杆舵回中见 cone_route_sim 的接地分支。
        if getattr(self, 'telemetry_now', {}).get('ground', False):
            if not self.ground_roll_active:
                self.ground_roll_active = True
                self.want_brake = True
                self.phase = '接地刹车滑跑'
                self.final_ctx['touchdown'] = state_of(sample)
                self.final_ctx['touchdown'].update(along_m=s, cross_m=cross, agl=agl)
                self._event('touchdown_on_runway_brake_started', sample, along_m=s, cross_m=cross, agl=agl)
            return sample.yaw, 0.0, 0.0
        # 减速到着陆构型：速度门限以下才选全襟翼；油门按目标速度闭环。
        if agl < 80.0 and sample.flaps < 34.0 and sample.ias < 275.0:
            self._select_full_flaps(sample)
        target_speed = 250.0 if self.poststage == 'FINAL' else 235.0
        thr = clamp(55.0 + 2.2 * (target_speed - sample.ias), 0.0, 96.0)
        self.power(thr)
        # 横向：朝落在跑道中线上、前方 lookahead 的瞄准点飞。
        look = clamp(v * 5.5, 320.0, 680.0)
        sa = s - look
        ae = S_POINT['east'] + DIR_TAKEOFF[0] * sa
        an = S_POINT['north'] + DIR_TAKEOFF[1] * sa
        course = math.atan2(ae - sample.east, an - sample.north)
        hdg_err = math.degrees(wrap(course - sample.yaw))
        if self.poststage == 'FINAL':
            # G 高度锚定的 5° 下滑参考线。真实姿态内环跟踪垂直速度。
            href = G_POINT['altitude'] + K5 * (s - 4000.0)
            vy = -v * K5 + clamp((href - sample.height) / 2.5, -1.5, 1.5)
            if agl <= 18.0:
                self.poststage = 'FLARE'
                self.phase = '拉平接地'
                self._event('flare_started', sample, along_m=s, cross_m=cross, agl=agl,
                            sink_m_s=-(sample.vy or 0.0), vertical_speed_m_s=(sample.vy or 0.0))
            self.note = f'5°进近 s={s:.1f}m cross={cross:+.1f}m Href={href:.1f} H={sample.height:.1f} AGL={agl:.1f} γ={sample.gamma_deg if hasattr(sample,"gamma_deg") else 0:.2f} IAS={sample.ias:.1f} TAS={sample.tas:.1f} thr={thr:.0f} gear={sample.gear:.0f} flap={sample.flaps:.1f} hdgErr={hdg_err:+.2f}'
            _, bank, pitch = self.attitude(sample, course, vy, True, agl)
            return course, bank, pitch
        if self.poststage == 'FLARE':
            # 与项目自动五边相同的拉平律：接地前把下沉率上限收小，接地速度<5 m/s。
            sink = clamp(0.25 * agl, 0.55, 2.5)
            vy = -sink
            self.note = f'拉平 AGL={agl:.2f} 目标下沉 {sink:.2f}m/s 实际vy={sample.vy:.2f} s={s:.1f} cross={cross:+.1f} IAS={sample.ias:.1f} pitch={math.degrees(sample.pitch):.1f} thr={thr:.0f} flap={sample.flaps:.1f} hdgErr={hdg_err:+.2f}'
            _, bank, pitch = self.attitude(sample, course, vy, True, agl)
            return course, bank, pitch
        raise RuntimeError('bad final stage ' + str(self.poststage))

    @staticmethod
    def decel_target(remaining_m):
        if remaining_m <= 5000.0: return 280.0
        if remaining_m <= 10000.0: return 380.0
        if remaining_m <= 15000.0: return 480.0
        if remaining_m <= 20000.0: return 580.0
        if remaining_m <= 25000.0: return 680.0
        if remaining_m <= 30000.0: return 780.0
        return 800.0

    def _guide_after_d(self, sample):
        v = max(sample.tas / 3.6, 30.0)
        if self.poststage in ('turn_bank', 'turn_rollout', 'turn_align'):
            yaw = math.degrees(sample.yaw) % 360
            # 左转，航向读数递减（跨过 0°）；目标航向在初次 E→F 名义方向预置。
            target = self.turn_target_heading
            if target is None:
                E0 = dict(east=self.ef_nominal_E[0], north=self.ef_nominal_E[1])
                F0 = load_F_candidate(self.full_f_t)
                target = self.turn_target_heading = math.degrees(math.atan2(F0['east'] - E0['east'], F0['north'] - E0['north'])) % 360
                self.full.update(turn_target_heading=target, F_candidate=F0)
            remain_left = (yaw - target) % 360.0
            signed_err = (yaw - target + 180.0) % 360.0 - 180.0
            thr = clamp(55.0 + 2.2 * (600.0 - sample.ias), 0.0, 96.0)
            self.power(thr)
            vy = clamp((self.h_turn_target - sample.height) / 2.0, -2.0, 2.0)
            if self.poststage == 'turn_bank':
                if remain_left <= self.turn_rollout_lead and remain_left < 180.0:
                    self.poststage = 'turn_rollout'
                    self._event('D_turn_rollout_trigger', sample, remain_left_deg=remain_left,
                                signed_error_to_target_deg=signed_err)
                else:
                    self.note = f'D→E 左转：剩 {remain_left:.2f}°，指令 -{self.turn_bank_cmd:.1f}°，实际坡 {math.degrees(sample.roll):.1f}°，IAS {sample.ias:.1f}'
                    return self.command_bank_gamma(sample, -self.turn_bank_cmd, 0.0, gamma_feedback=vy)
            if self.poststage == 'turn_rollout':
                bank = math.degrees(sample.roll)
                if bank > -0.5:
                    self._event('D_turn_bank_returned_zero', sample, signed_error_to_target_deg=signed_err)
                    # 此处航向已与目标差约 0.1°；小坡对准会因残余滚转率产生数秒漂移。
                    # 直接交接：E→F 的姿态内环会按 E 实际状态接管横坡。
                    self._begin_ef(sample, target)
                else:
                    self.note = f'D→E 提前改出：主动反向滚转 +30°，实际坡 {bank:.1f}°，IAS {sample.ias:.1f}'
                    return self.command_bank_gamma(sample, 30.0, 0.0, gamma_feedback=vy)
            if self.poststage == 'turn_align':
                # 左转时航向读数递减：仍在目标上方(err>0)继续给小左坡，
                # 越过目标(err<0)则给小右坡制动。
                desired = clamp(-0.9 * signed_err, -25.0, 25.0)
                if abs(signed_err) < 0.25 and abs(math.degrees(sample.roll)) < 1.0:
                    self.turn_stable += 0.05
                else:
                    self.turn_stable = 0.0
                if self.turn_stable >= 1.0 or (sample.at - self.turn_started_at > 80.0 and abs(signed_err) < 0.5):
                    self._begin_ef(sample, target)
                    if self.poststage != 'EF':
                        return self.command_bank_gamma(sample, 0.0, 0.0, gamma_feedback=vy)
                else:
                    self.note = f'D→E 航向捕获：误差 {signed_err:.2f}°，实际坡 {math.degrees(sample.roll):.1f}°，IAS {sample.ias:.1f}'
                    return self.command_bank_gamma(sample, desired, 0.0, gamma_feedback=vy)
        if self.poststage == 'EF':
            c = self.ef_ctx; p = c['prof']; E = c['E']; F = c['F']
            s = (sample.east - E['east']) * p['ux'] + (sample.north - E['north']) * p['uy']
            D = p['D']; remaining = D - s
            i = min(len(p['H']) - 2, max(0, int(s / p['ds'])))
            frac = max(0.0, min(1.0, (s - p['s'][i]) / p['ds']))
            href = p['H'][i] * (1.0 - frac) + p['H'][i + 1] * frac
            gamref = math.radians(float(p['gamma_deg'][i]))
            vy = v * math.tan(gamref) + clamp((href - sample.height) / 2.5, -3.0, 3.0)
            target_speed = 800.0 if self.full_return_mode == 'circle' else self.decel_target(remaining)
            thr = clamp(55.0 + 2.2 * (target_speed - sample.ias), 0.0, 96.0)
            self.power(thr)
            # 构型慢车后段收下：与原自动五边同一速度门限，不靠瞬移。
            want_gear = (remaining <= 22000.0 or sample.ias <= 320.0) if self.full_return_mode == 'stepped' else (sample.ias <= 320.0)
            want_flap = (33.0 if sample.ias <= 300.0 else 0.0) if self.full_return_mode == 'stepped' else 0.0
            self.configure(want_gear, want_flap)
            if s >= D - 1.0:
                self._event('F_reached', sample, s=s, D=D, remaining=remaining,
                            target_speed=target_speed, throttle=thr)
                if self.stop_at == 'F':
                    self.done_reason = 'development_stop_F_reached'
                    return sample.yaw, 0.0, 0.0
                if self.full_return_mode == 'circle':
                    self._begin_circle(sample)
                else:
                    self._begin_fg(sample)
                if self.poststage != 'FG':
                    if self.poststage == 'CIRCLE':
                        return self._guide_circle(sample)
                    return sample.yaw, 0.0, 0.0
            self.note = f'E→F s={s/1000:.2f}/{D/1000:.2f}km Href={href:.1f} H={sample.height:.1f} gamRef={math.degrees(gamref):+.2f} IAS={sample.ias:.1f} spdTgt={target_speed:.0f} thr={thr:.0f} gear={sample.gear:.0f} flap={sample.flaps:.0f}'
            crs = math.radians(p['course_deg'])
            _, bank, pitch = self.attitude(sample, crs, vy, False, 0.0)
            return crs, bank, pitch
        if self.poststage == 'FG':
            return self._guide_fg(sample)
        if self.poststage == 'CIRCLE':
            return self._guide_circle(sample)
        if self.poststage in ('FINAL', 'FLARE', 'ROLLOUT', 'STOPPED'):
            return self._guide_final(sample)
        raise RuntimeError('unhandled post-D stage: ' + str(self.poststage))

    def _guide_program(self, sample):
        if getattr(self, 'after_d', False):
            return self._guide_after_d(sample)
        p = self.plan_ctx; B = p['B']; prof = self.prof_data; D = p['D']
        s = (sample.east - self.program_info['A_actual']['east']) * p['ux'] + (sample.north - self.program_info['A_actual']['north']) * p['uy']
        v = max(sample.tas / 36.0 * 10.0, 30.0)
        if self.segment == 'A→B绷紧绳':
            remaining = D - s
            if self.PREROLL_LEAD_M > 0 and remaining <= self.PREROLL_LEAD_M and remaining >= -100.0:
                phi = math.degrees(math.atan(v * v / (G_TURN * 2000.0))); self.bank_limit = 76.0
                self.program_info['chronology'].append(dict(event='preroll_started', t=sample.at, east=sample.east, north=sample.north, altitude=sample.height, ias=sample.ias, heading=math.degrees(sample.yaw), bank=math.degrees(sample.roll), remaining_to_B_m=remaining, target_bank=-min(phi, 76.0)))
                self.segment = '2km左转弧'; self.phase = '提前压坡度入弯'
        if self.segment == 'A→B绷紧绳':
            if s >= D:
                self.program_info['chronology'].append(dict(event='reached_B_tangent', t=sample.at, east=sample.east, north=sample.north, altitude=sample.height, ias=sample.ias, heading=math.degrees(sample.yaw), gamma=math.degrees(math.atan2(sample.vy, v)), s=s))
                self.segment = '2km左转弧'; self.phase = 'R=2km左转弧'; self.bank_limit = 76.0
            else:
                i = min(len(prof['H']) - 2, max(0, int(s / prof['ds'])))
                frac = max(0, min(1, (s - prof['s'][i]) / prof['ds'])); href = prof['H'][i] * (1 - frac) + prof['H'][i + 1] * frac
                gamref = math.radians(float(prof['gamma_deg'][i]))
                vy = v * math.tan(gamref) + clamp((href - sample.height) / 2.5, -3.0, 3.0)
                target_speed = 600.0 if D - s <= 10000.0 else 800.0
                thr = clamp(55.0 + 2.2 * (target_speed - sample.ias), 0.0, 96.0)
                self.power(thr); crs = p['crs']; _, bank, pitch = self.attitude(sample, crs, vy, False, 0.0)
                self.note = f'taut s={s:.0f}/{D:.0f}m Href={href:.1f} actual={sample.height:.1f} gammaRef={math.degrees(gamref):.2f} speedTgt={target_speed:.0f} thrCmd={thr:.0f}'
                return crs, bank, pitch
        if self.segment == '2km左转弧':
            phi = math.degrees(math.atan(v * v / (G_TURN * 2000.0))); desired_bank = -min(phi, 76.0)
            target_speed = 600.0
            thr = clamp(55.0 + 2.2 * (target_speed - sample.ias), 0.0, 96.0); self.power(thr)
            vy = clamp((B['altitude'] - sample.height) / 2.0, -3.0, 3.0)
            err = math.degrees(wrap(math.radians(5.0) - sample.yaw))
            self.note = f'arc R2000 target bank {desired_bank:.1f}deg, IAS {sample.ias:.1f}, hdgErr {err:.2f}deg, alt {sample.height:.1f}'
            if not self.program_info.get('crossed_B_plane') and s >= D:
                self.program_info['crossed_B_plane'] = True
                self.program_info['chronology'].append(dict(event='crossed_B_plane', t=sample.at, east=sample.east, north=sample.north, altitude=sample.height, ias=sample.ias, heading=math.degrees(sample.yaw), bank=math.degrees(sample.roll), desired_bank=desired_bank))
            if err >= -self.ROLLOUT_LEAD_DEG:
                self.program_info['chronology'].append(dict(event='arc_heading_captured', t=sample.at, east=sample.east, north=sample.north, altitude=sample.height, ias=sample.ias, heading=math.degrees(sample.yaw), bank=math.degrees(sample.roll), target_bank=desired_bank))
                self.segment = '轰炸平飞 C→D'; self.phase = '005°轰炸平飞'; self.bank_limit = 30.0
                self.rollout_active = True
            else:
                return self.command_bank_gamma(sample, desired_bank, 0.0, gamma_feedback=vy)
        if self.segment == '轰炸平飞 C→D':
            thr = clamp(55.0 + 2.2 * (600.0 - sample.ias), 0.0, 96.0); self.power(thr)
            vy = clamp((B['altitude'] - sample.height) / 2.0, -2.0, 2.0)
            if self.rollout_active:
                if math.degrees(sample.roll) >= -0.5:
                    self.rollout_active = False
                    self.program_info['chronology'].append(dict(event='rollout_bank_zero', t=sample.at, east=sample.east, north=sample.north, heading=math.degrees(sample.yaw), bank=math.degrees(sample.roll), altitude=sample.height))
                else:
                    self.note = f'主动反向滚转改出：目标+{self.ROLLOUT_COUNTER_BANK_DEG:.0f}°，当前坡{math.degrees(sample.roll):.1f}°'
                    return self.command_bank_gamma(sample, self.ROLLOUT_COUNTER_BANK_DEG, 0.0, gamma_feedback=vy)
            crs = math.radians(5.0); _, bank, pitch = self.attitude(sample, crs, vy, False, 0.0)
            self.note = f'bomb-level target600 IAS {sample.ias:.1f} alt {sample.height:.1f}'
            bomb = self.route_plan['bomb']; Craw = bomb['entry']
            along_from_entry = (sample.east - Craw['east']) * math.sin(math.radians(5.0)) + (sample.north - Craw['north']) * math.cos(math.radians(5.0))
            if along_from_entry >= 5000.0:
                self.program_info['chronology'].append(dict(event='virtual_bomb_end_crossed', t=sample.at, east=sample.east, north=sample.north, altitude=sample.height, ias=sample.ias, heading=math.degrees(sample.yaw), along_from_entry_m=float(along_from_entry), distance_to_target_horizontal_m=math.hypot(sample.east - bomb['target']['east'], sample.north - bomb['target']['north'])))
                self._begin_return(sample)
                return self._guide_after_d(sample)
            return crs, bank, pitch
        raise RuntimeError('bad program segment')


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--out', default='out/full_mission/dev_F.json')
    ap.add_argument('--max-seconds', type=float, default=1500.0)
    ap.add_argument('--f-t', type=float, default=80.0)
    ap.add_argument('--ef-clearance', type=float, default=120.0)
    ap.add_argument('--return-mode', choices=['circle', 'stepped'], default='circle',
                    help='circle=优先执行F处减速圈（默认R=4km，已实测可行）；stepped=仅圈不可行时的回退')
    ap.add_argument('--circle-dir', choices=['right', 'left'], default='right')
    ap.add_argument('--circle-radius', type=float, default=4000.0, help='F处减速圈目标半径 m（默认按用户改为4000）')
    ap.add_argument('--circle-speed', type=float, default=250.0, help='减速圈内目标IAS km/h（默认按用户改为250）')
    ap.add_argument('--fg-speed', type=float, default=250.0, help='F→G目标IAS km/h；默认沿用圈末250，不在下降段主动加速')
    ap.add_argument('--stop-at', default='F')
    ap.add_argument('--preroll-lead', type=float, default=650.0)
    ap.add_argument('--rollout-lead-deg', type=float, default=6.0)
    ap.add_argument('--rollout-counter-bank', type=float, default=30.0)
    ap.add_argument('--nominal-E', default='48550.86294409,26949.83935302')
    args = ap.parse_args()
    probe = json.loads((HERE / 'out' / 'departure_direction_probe' / 'gate_mode_cap5_free_b000.json').read_text(encoding='utf8'))
    route_plan = dict(bomb=json.loads((HERE / 'out' / 'bomb_run_plan_RECORDED_T1.json').read_text(encoding='utf8')),
                      auto=json.loads((HERE / 'out' / 'auto_taut_plan.json').read_text(encoding='utf8'))['chosen'])
    h = ConeRouteHarness(load_afghan_scenario('recorded'), {}, max_seconds=args.max_seconds)

    class TunedFullPilot(FullMissionPilot):
        PREROLL_LEAD_M = args.preroll_lead
        ROLLOUT_LEAD_DEG = args.rollout_lead_deg
        ROLLOUT_COUNTER_BANK_DEG = args.rollout_counter_bank

    def factory(profiles, *, target, actions, stage='A', route_plan=None, **kw):
        z = TunedFullPilot(profiles, target=target, actions=actions, stage=stage,
                           route_plan=route_plan, full_f_t=args.f_t, full_ef_clearance=args.ef_clearance,
                           full_return_mode=args.return_mode, full_circle_dir=args.circle_dir,
                           full_circle_radius_m=args.circle_radius,
                           full_circle_speed=args.circle_speed,
                           full_fg_speed=args.fg_speed,
                           stop_at=args.stop_at, **kw)
        z.ef_nominal_E = tuple(float(q) for q in args.nominal_E.split(','))
        return z

    t0 = time.time()
    res = h.run_route(probe['commands'], stage='program', route_plan=route_plan,
                      max_seconds=args.max_seconds, pilot_cls=factory)
    res['wall_time_s'] = round(time.time() - t0, 2)
    out = HERE / args.out; out.parent.mkdir(parents=True, exist_ok=True)
    out.write_text(json.dumps(res, ensure_ascii=False, allow_nan=False), encoding='utf8')
    tr = res['trace']; last = tr[-1]
    print('WALL', res['wall_time_s'], 'reason', res['reason'], 't', res['duration_s'], 'rows', len(tr), 'crashed?', any(r['ground'] for r in tr if r['t'] > 60))
    print('last', {k: last[k] for k in ['t', 'east', 'north', 'altitude', 'agl', 'ias', 'tas', 'gamma_deg', 'yaw_deg', 'roll_deg', 'throttle', 'gear', 'flaps', 'ground', 'segment']})
    m = (res.get('program') or {}).get('return_mission')
    if m:
        for e in m['events']: print('EV', e['name'], {k: e[k] for k in ['t', 'east', 'north', 'altitude', 'ias', 'heading', 'roll'] if k in e})
        print('F candidate', m.get('F'))
        print('EF', m.get('EF_summary'))
    print('saved', out)


if __name__ == '__main__':
    main()
