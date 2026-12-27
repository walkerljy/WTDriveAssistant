"""Path-following pilot for the adaptive-route lab, built on the existing
Autopilot inner loop.  It uses the planner's dense (east,north,alt,throttle)
reference directly, with curvature feed-forward bank and cross-track feedback.
"""
import bisect
import math
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[3]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from src.flight_v2.autopilot import Autopilot, Runway
from src.flight_v2.geometry import clamp, wrap
from src.flight_v2.quick_turn import AIRCRAFT, QuickTurn

deg, rad = math.degrees, math.radians
GROUND_IDLE_IAS_MAX = 15.0
GROUND_RADAR_HEIGHT_M = 3.5


class PathPilot(Autopilot):
    def __init__(self, profiles, plan, *, unrestricted=True):
        super().__init__(profiles, unrestricted=unrestricted)
        self.plan = plan
        self.points = plan['points']
        self._ss = [p['s'] for p in self.points]
        self.cfg = plan['config']
        self.lm = plan['landmarks']
        # Leave a few degrees of roll authority margin: the JS inner loop
        # overshoots a saturated bank command by roughly 2-3 degrees.
        self.bank_limit = max(25.0, self.cfg.get('bank_limit_deg', 48.0) - 3.0)
        if 'pitch_floor_deg' in self.cfg:
            self.pitch_floor = float(self.cfg['pitch_floor_deg'])
        if 'elevation_down_limit' in self.cfg:
            self.elevation_down_limit = float(self.cfg['elevation_down_limit'])
        self.note = ''
        self.takeoff_strip = None
        self.landing_strip = None
        self.scenario_airfields = []
        self._reset_path()

    def _reset_path(self):
        self.path_index = 0
        self.path_progress = 0.0
        self.path_started = False
        self.dropped = False
        self._landing_gear_issued = False
        self._flaps_high_issued = False
        self._dropped_at = None
        self._final_seen = False
        self._prev_guide_pos = None
        self._lat_rate = 0.0

    def inhibit(self, sample):
        fault = QuickTurn.inhibit(self, sample)
        if fault:
            return fault
        if None in (sample.gear, sample.flaps, sample.vy):
            return '等待起落架、襟翼和飞行数据'
        return None

    def stationary_allowed(self, sample):
        return sample.ias < GROUND_IDLE_IAS_MAX and (
            not self.engaged or self.phase in ('启动', '滑跑', '刹车', '停稳'))

    def flight_height(self, s, x, y, h):
        if self.phase in ('五边', '拉平', '复飞') and s.agl is not None and s.agl < 50:
            return s.agl
        return h

    def touchdown_reached(self, s, h):
        if h <= .3:
            return True
        return (self.phase in ('五边', '拉平') and s.agl is not None
                and s.gear is not None and s.gear >= 99 and s.agl <= GROUND_RADAR_HEIGHT_M
                and (s.vy is None or s.vy > -3.0))

    def _make_strip(self):
        ld = self.plan['landing']
        af = next(a for a in self._afields() if a['name'] == ld['airfield'])
        threshold = ld['threshold']
        return Runway(threshold[1], threshold[0], rad(ld['heading_deg']), af['length'], ld['airfield_elevation'])

    def _afields(self):
        # scenario is attached by the harness before begin_*; by default infer
        # from the current scenario JSON (keeps the pilot object self-contained).
        return self.scenario_airfields

    def begin_ground(self, joy):
        self._reset_path()
        super().start(joy)
        self.takeoff_power = self.cfg.get('cruise_throttle', 96.0)
        if self.takeoff_strip is not None:
            self.strip = self.takeoff_strip
        self.note = 'path ground start'

    def begin_airborne(self, joy, sample):
        self._reset_path()
        super().start(joy)
        if self.landing_strip is not None:
            self.strip = self.landing_strip
        self.phase = '航线'
        self.takeoff_power = self.cfg.get('cruise_throttle', 96.0)
        self.note = 'path air start'
        # start already airborne, with engine running / throttle managed by guide
        self.engine_pressed = True
        self.throttle = 0.0
        self.drive = 0

    def _idx(self):
        return min(max(self.path_index, 0), len(self.points) - 1)

    def route_stage(self):
        if self.phase != '航线':
            return self.phase
        s = float(self.path_progress)
        lm = self.lm
        policy = self.plan.get('speed_policy', {})
        if s < lm['s_entry']:
            return '减速过渡' if s >= float(policy.get('transition_s', math.inf)) else '去程'
        if s <= lm['s_target']:
            return '平飞检查段'
        if s < lm['s_prep_arrival'] - 1800:
            return '返场'
        return '进近准备'

    def _interp(self, key, s):
        s = max(0.0, min(self._ss[-1], s))
        i = bisect.bisect_left(self._ss, s)
        if i <= 0:
            return self.points[0][key]
        if i >= len(self.points):
            return self.points[-1][key]
        a, b = self.points[i - 1], self.points[i]
        ds = b['s'] - a['s']
        w = 0.0 if ds <= 1e-9 else (s - a['s']) / ds
        return a[key] + (b[key] - a[key]) * w

    def _update_index(self, sample):
        # Monotonic nearest search in a forward-biased window. On the first
        # airborne frame use a global nearest search to sync with the plan.
        if not self.path_started:
            best = None
            for i, p in enumerate(self.points):
                d = math.hypot(sample.east - p['east'], sample.north - p['north'])
                if best is None or d < best[0]:
                    best = (d, i)
            self.path_index = best[1]
            self.path_started = True
        else:
            lo = max(0, self.path_index - 4)
            hi = min(len(self.points) - 1, self.path_index + 140)
            best = None
            for i in range(lo, hi + 1):
                p = self.points[i]
                d = math.hypot(sample.east - p['east'], sample.north - p['north'])
                if best is None or d < best[0]:
                    best = (d, i)
            self.path_index = best[1]
        self.path_progress = self.points[self.path_index]['s']
        return self.path_index

    def guide(self, sample, x, y, h):
        # Takeoff: do not fly the dense planned path yet.  Climb normally toward
        # a single navigation waypoint, then rejoin the route.  (The planned
        # path may start with an aggressive terrain-following climb profile
        # that is not flyable straight after liftoff.)
        if self.phase == '一边' and self.plan.get('takeoff_waypoint'):
            takeover = self._takeoff_waypoint_guide(sample, h)
            if takeover is not None:
                return takeover
        idx = self._update_index(sample)
        p = self.points[idx]
        s_prog = p['s']
        cfg = self.cfg
        lm = self.lm
        v = max(sample.tas / 3.6, 30.0)
        landing_heading = rad(self.plan['landing']['heading_deg'])
        # --- mode / gear / flaps -------------------------------------------------
        if self.phase == '一边':
            # Retract takeoff flaps/gear once safely airborne.
            if h > 25:
                self.configure(False, 0)
            if h > 45 and s_prog > lm['s_takeoff'] + 600:
                self.phase = '航线'
                if self.landing_strip is not None:
                    self.strip = self.landing_strip
        approach = s_prog >= lm['s_prep_arrival'] - 1800
        if sample.flaps >= 95:
            self._flaps_high_issued = True
        if self.phase in ('航线', '一边'):
            if approach:
                self.configure(True, 100 if self._flaps_high_issued else 33)
            else:
                self.configure(False, 0)
        if self.phase in ('五边', '拉平'):
            desired = 100 if (self._flaps_high_issued or (sample.flaps >= 31 and sample.ias < 265)) else 33
            self.configure(True, desired)
        # --- phase transition to final -----------------------------------------
        if self.phase == '航线' and s_prog >= lm['s_final_fix'] - 120:
            self.phase = '五边'
            self._final_seen = True
            self.note = 'final approach'
        # --- geometry: tangent course + cross-track feedback --------------------
        bearing = math.radians(p['bearing_deg'])
        de, dn = sample.east - p['east'], sample.north - p['north']
        lateral_right = de * math.cos(bearing) - dn * math.sin(bearing)
        course = bearing
        # feed-forward bank for path curvature. Positive planner kappa is a
        # standard-math CCW/left turn; the Flight Autopilot's positive bank is a
        # right turn, hence the minus sign.
        kappa = float(p['kappa'])
        ff_bank = -deg(math.atan(v * v * kappa / 9.81)) if abs(kappa) > 1e-9 else 0.0
        # Cross-track PD with roll-rate damping.  The old logic was only
        # bank ~ k*atan(cross_track / (v*2s)) with no derivative, which made
        # the high-speed aircraft weave around the line (observed +/-130 m at
        # about a 50 s period).  Command lateral acceleration from lateral
        # position/rate error, then convert to bank; keep curvature feed-forward.
        prev = self._prev_guide_pos
        lat_rate = 0.0
        if prev is not None:
            dt_guide = sample.at - prev[2]
            if 1e-3 < dt_guide < 1.0:
                raw_rate = ((sample.east - prev[0]) * math.cos(bearing)
                            - (sample.north - prev[1]) * math.sin(bearing)) / dt_guide
                self._lat_rate = 0.80 * self._lat_rate + 0.20 * raw_rate
                lat_rate = self._lat_rate
        self._prev_guide_pos = (sample.east, sample.north, sample.at)
        kp = float(cfg.get('lateral_kp', 0.020))
        kd = float(cfg.get('lateral_kd', 0.24))
        a_cmd = -(kp * lateral_right + kd * lat_rate)
        a_max = 9.81 * math.tan(rad(self.bank_limit)) * 0.95
        a_cmd = clamp(a_cmd, -a_max, a_max)
        bank_fb = deg(math.atan2(a_cmd, 9.81))
        bank_target = clamp(ff_bank + bank_fb, -self.bank_limit, self.bank_limit)
        # --- vertical: preview altitude + slope feed-forward --------------------
        s_prev = max(0.0, s_prog - 100.0)
        s_next = min(self._ss[-1], s_prog + max(150.0, v * 1.2))
        dz = self._interp('altitude', s_next) - self._interp('altitude', s_prev)
        gamma_limit = float(self.cfg.get('max_path_gamma', .25))
        gamma = clamp(dz / max(1.0, s_next - s_prev), -gamma_limit, gamma_limit)
        correction_limit = float(self.cfg.get('vertical_correction_limit', 12.0))
        # Track altitude at the CURRENT progress.  The old code compared
        # current height with the planned altitude 2.2 s ahead; on a descending
        # glide that preview is lower by gamma*v*2.2 s, so the controller flew
        # systematically below the designed glide slope.
        z_reference = self._interp('altitude', s_prog)
        vy = v * gamma + clamp((z_reference - sample.height) / 2.8,
                               -correction_limit, correction_limit)
        max_vs = float(self.cfg.get('max_vertical_speed_m_s', 22.0))
        vy = clamp(vy, -max_vs, max_vs)
        if self.phase == '五边':
            # use planned profile until flare; keep bank modest near ground
            flare_height = float(self.cfg.get('flare_height_min_m', 12.0))
            lead_s = float(self.cfg.get('flare_descent_lead_s', 0.0))
            if lead_s > 0 and sample.vy is not None:
                flare_height = max(flare_height, -sample.vy * lead_s)
            if sample.agl is not None and sample.agl < flare_height and self.strip.position(sample)[0] > -300:
                self.phase = '拉平'
                self.note = 'flare'
        if self.phase == '拉平':
            vy = -clamp(.25 * max(0.0, h), .6, float(self.cfg.get('flare_vy_cap', 2.6)))
            course = landing_heading
            bank_target = 0.0
            self.power(-1)
        else:
            if self.cfg.get('fixed_throttle') is not None:
                thr = float(self.cfg['fixed_throttle'])
            else:
                plan_thr = self._interp('throttle', s_prog)
                target_v = self._interp('speed_kmh', s_prog)
                speed_policy = self.plan.get('speed_policy')
                thr = clamp(plan_thr + .55 * (target_v - sample.ias), 0.0, 100.0)
                if speed_policy and self.plan.get('flight_only') and self.phase == '航线':
                    cap = self._interp('ias_envelope', s_prog)
                    if cap < target_v:
                        # Never demand extra power on a terminal idle segment.
                        thr = min(thr, clamp(46 + 3.0*(cap-sample.ias) - 4*self.accel, 0, 96))
                    if sample.ias >= cap + 3:
                        thr = 0.0
            self.power(thr)
        # --- bomb release event at planned target --------------------------------
        if not self.dropped and s_prog >= lm['s_target']:
            self.dropped = True
            self._dropped_at = sample.at
            if self.plan.get('flight_only'):
                self.joy.event('navigation_checkpoint')
                self.note = 'navigation checkpoint passed'
            else:
                self.joy.drop_bomb_series()
                self.note = 'target passed; release event issued'
        # --- compute attitude using the shared pitch/lift logic ------------------
        # Autopilot.attitude derives bank = 1.6*heading_error. Feed a synthetic
        # course so its bank equals our curvature+cross-track command, and use its
        # trimmed pitch for the actual vertical command.
        max_bank_here = self.bank_limit if not (self.phase in ('五边', '拉平') and sample.agl is not None and sample.agl <= 140) else clamp(sample.agl * .22, 4, 28)
        desired_bank = clamp(bank_target, -max_bank_here, max_bank_here)
        synthetic_course = sample.yaw + rad(desired_bank / 1.6)
        _, actual_bank, pitch = self.attitude(sample, synthetic_course, vy,
                                              self.phase in ('五边', '拉平'), h)
        return course, actual_bank, pitch

    def _takeoff_waypoint_guide(self, sample, h):
        """Normal after-liftoff climb toward one navigation waypoint.

        Returns (course, bank, pitch) while still in takeoff mode, or None when
        the aircraft has reached the waypoint/altitude and should rejoin the
        planned route on the same guide() call.
        """
        wp = self.plan['takeoff_waypoint']
        if h > 25.0:
            self.configure(False, 0)
        de = wp['east'] - sample.east
        dn = wp['north'] - sample.north
        dist = math.hypot(de, dn)
        wp_alt = float(wp['altitude'])
        # Rejoin the dense route when close enough and at/above its altitude.
        if dist < 3500.0 and sample.height >= wp_alt - 10.0:
            self.phase = '航线'
            if self.landing_strip is not None:
                self.strip = self.landing_strip
            # Pick the nearest route point in the FORWARD departure segment
            # after the runway-end waypoint. A global nearest search is wrong
            # because the same airport appears again on final approach; snapping
            # back to wp['s'] is also wrong because the aircraft has flown past
            # it while climbing to 300 m AGL.
            wp_s = float(wp.get('s', 0.0))
            cand = [i for i, q in enumerate(self.points)
                    if wp_s - 1.0 <= q['s'] <= wp_s + 15000.0]
            if not cand:
                cand = [i for i, q in enumerate(self.points) if q['s'] >= wp_s - 1.0]
            self.path_index = min(cand, key=lambda i: (self.points[i]['east'] - sample.east) ** 2
                                                        + (self.points[i]['north'] - sample.north) ** 2)
            self.path_started = True
            self.note = 'takeoff waypoint reached; rejoin planned route'
            return None
        # Fly straight along the runway heading. Do NOT keep steering at the
        # waypoint's horizontal point after it is abeam: the climb to +300 m
        # takes us past RWY-END, and pointing back at it caused the roll-back
        # / half-loop near the runway.  The waypoint is an altitude gate on the
        # extended runway centreline, not a point to orbit.
        wp_heading = rad(float(wp.get('heading_deg', deg(math.atan2(de, dn)))))
        course = wp_heading
        err = wrap(course - sample.yaw)
        max_bank = min(self.bank_limit, 25.0)
        desired_bank = clamp(deg(1.6 * err), -max_bank, max_bank)
        synthetic_course = sample.yaw + rad(desired_bank / 1.6)
        climb_rate = clamp((wp_alt - sample.height) / 4.0, 3.0, 12.0)
        _, actual_bank, pitch = self.attitude(sample, synthetic_course, climb_rate, False, h)
        self.power(100.0)
        self.note = f'takeoff waypoint {wp.get("name", "TK-WP")} {dist/1000:.1f} km'
        return course, actual_bank, pitch

    def step(self):
        out = super().step()
        # After touchdown base Autopilot holds C1-10; retract flaps.
        if self.phase == '刹车':
            self.configure(True, 0)
        return out
