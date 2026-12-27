import json
import math
from dataclasses import dataclass
from pathlib import Path

from .geometry import aim_offset, axes, body_rates, clamp, norm, quaternion, wrap


@dataclass(frozen=True)
class Tuning:
    ias: float
    kp: tuple
    trim: tuple
    ki: tuple
    rate_deg: tuple


@dataclass(frozen=True)
class HeadingCapture:
    rate_gain: float
    max_rate: float
    feedforward: float
    rate_kp: float
    limit: float


@dataclass(frozen=True)
class Maneuver:
    bank_deg: float
    bank_gain: float
    pitch_gain: float
    roll_brake: float
    pitch_brake: float
    pitch_boost: float


@dataclass(frozen=True)
class Profile:
    min_ias: float
    max_ias: float
    nodes: tuple[Tuning, ...]
    axis_signs: tuple
    max_aoa: float = 12.0
    yaw_assist: float = 0.0
    heading_capture: HeadingCapture | None = None
    maneuver: Maneuver | None = None

    def at(self, ias):
        if ias <= self.nodes[0].ias:
            return self.nodes[0]
        for a, b in zip(self.nodes, self.nodes[1:]):
            if ias <= b.ias:
                w = (ias - a.ias) / (b.ias - a.ias)
                def mix(left, right):
                    return tuple(x + w * (y - x) for x, y in zip(left, right))
                return Tuning(ias, mix(a.kp, b.kp), mix(a.trim, b.trim), mix(a.ki, b.ki), mix(a.rate_deg, b.rate_deg))
        return self.nodes[-1]


def load_profiles(path):
    return parse_profiles(json.loads(Path(path).read_text(encoding='utf-8')))


def parse_profiles(raw):

    def scalar(value, low, high):
        if type(value) not in (int, float) or not math.isfinite(value) or not low <= value <= high:
            raise ValueError(f'飞控参数超出范围 [{low}, {high}]：{value!r}')
        return float(value)

    def triple(value, low, high):
        if not isinstance(value, list) or len(value) != 3:
            raise ValueError('三轴参数顺序为滚转、俯仰、偏航，必须包含三项')
        return tuple(scalar(x, low, high) for x in value)

    profiles = {}
    for name, cfg in raw.items():
        low, high = scalar(cfg['min_ias'], 80, 1500), scalar(cfg['max_ias'], 80, 1500)
        signs = triple(cfg.get('axis_signs', [1, 1, 1]), -1, 1)
        if any(abs(x) != 1 for x in signs):
            raise ValueError(f'{name}: axis_signs 只接受 1 或 -1')
        nodes = tuple(Tuning(scalar(n['ias'], low, high), triple(n['kp'], 0, .05),
                             triple(n['trim'], -.20, .20), triple(n['ki'], 0, .015),
                             triple(n['rate_deg'], 1, 100)) for n in cfg['nodes'])
        if low >= high or not nodes or any(a.ias >= b.ias for a, b in zip(nodes, nodes[1:])):
            raise ValueError(f'{name}: 空速范围或速度节点不合法')
        capture = None
        yaw_assist = scalar(cfg.get('yaw_assist', 0), 0, .30)
        if 'heading_capture' in cfg:
            c = cfg['heading_capture']
            capture = HeadingCapture(scalar(c['rate_gain'], .05, 1), scalar(c['max_rate'], 1, 12),
                                     scalar(c['feedforward'], 0, .20), scalar(c['rate_kp'], 0, .10),
                                     scalar(c['limit'], .01, .38))
            if yaw_assist:
                raise ValueError(f'{name}: heading_capture 和 yaw_assist 不能同时启用')
        maneuver = None
        if 'maneuver' in cfg:
            m = cfg['maneuver']
            maneuver = Maneuver(scalar(m['bank_deg'], 35, 70), scalar(m['bank_gain'], 1, 3),
                                scalar(m['pitch_gain'], 1, 3), scalar(m['roll_brake'], 15, 60),
                                scalar(m['pitch_brake'], 7, 35), scalar(m['pitch_boost'], 1, 1.8))
            if capture is None:
                raise ValueError(f'{name}: maneuver 需要 heading_capture')
        profiles[name] = Profile(low, high, nodes, signs, scalar(cfg.get('max_aoa', 12), 3, 35),
                                 yaw_assist, capture, maneuver)
    if 'default' not in profiles:
        raise ValueError('缺少 default 机型配置')
    return profiles


def command_rate(error, gain, max_rate, acceleration):
    """Far away use the rate cap; close in, allow only a rate we can stop."""
    brake_limit = math.sqrt(2 * acceleration * abs(error))
    return math.copysign(min(abs(error) * gain, max_rate, brake_limit), error)


def rudder_assist(limit, heading_error, heading_rate, sideslip):
    if not limit or sideslip is None:
        return 0.0
    sign = math.copysign(1, heading_error)
    approaching = max(0.0, sign * math.degrees(heading_rate))
    remaining = abs(math.degrees(heading_error)) - .25 * approaching
    blend = clamp((remaining - 8) / (30 - 8), 0, 1)
    speed_blend = clamp((18 - approaching) / (18 - 10), 0, 1)
    slip_blend = clamp((7 - abs(sideslip)) / (7 - 3), 0, 1)
    return sign * limit * blend * blend * (3 - 2 * blend) * speed_blend * slip_blend


def capture_rudder(tuning, heading_error_deg, heading_rate_deg, coordinated_rate_deg, sideslip):
    """Track a bounded heading-rate reference; all angular inputs here are degrees."""
    if sideslip is None:
        return 0.0, 0.0
    error = math.copysign(max(0.0, abs(heading_error_deg) - .35), heading_error_deg)
    rate = command_rate(error, tuning.rate_gain, tuning.max_rate, 5.0)
    # Request only the rate not already expected from bank, then damp measured overspeed.
    extra = (tuning.feedforward * (rate - coordinated_rate_deg)
             + tuning.rate_kp * (rate - heading_rate_deg))
    slip_scale = clamp((7 - abs(sideslip)) / 4, 0, 1)
    return rate, clamp(extra, -tuning.limit, tuning.limit) * slip_scale


def holding(was_holding, error, rate):
    """Enter only after slowing down; use a wider angular band to leave."""
    if was_holding:
        return abs(error) < math.radians(1.25)
    return abs(error) <= math.radians(.6) and abs(rate) <= math.radians(.55)


def smooth_blend(value, low, high):
    x = clamp((abs(value) - low) / (high - low), 0, 1)
    return x * x * (3 - 2 * x)


ZERO = (0., 0., 0.)
MAX_AGE = .25
MAX_GAP = .32
MOTION_TIMEOUT = .22
MIN_DT = .008
MAX_BODY_RATE = math.radians(250)
READY_SAMPLES = 4
MAX_BANK = math.radians(35)
AXIS_LIMIT = .40
AXIS_SLEW = 1.0


def flight_changed(last, sample):
    displacement = norm((sample.east - last.east, sample.north - last.north, sample.height - last.height))
    limit = 35 + max(last.tas, sample.tas) / 3.6 * (sample.at - last.at) * 2.5
    return sample.model != last.model or sample.map_key != last.map_key or displacement > limit


class Assist:
    def __init__(self, profiles, allow_integral=False, *, unrestricted=False):
        self.profiles = profiles
        self.allow_integral = allow_integral
        self.unrestricted = unrestricted
        self.previous = None
        self.orientation = None
        self.rates = ZERO
        self.last_motion = None
        self.ready = 0
        self.engaged = False
        self.reason = '遥测未就绪'
        self.target = None
        self.integral = ZERO
        self.output = ZERO
        self.sent = ZERO
        self.reference = ZERO
        self.ias = None
        self.armed_at = None
        self.dt = None
        self.integrate = None
        self.heading_error_deg = 0.0
        self.heading_rate_deg_s = 0.0
        self.heading_rate_cmd_deg_s = None
        self.yaw_assist_command = 0.0
        self.heading_hold = self.pitch_hold = False
        self.bank_cmd_deg = self.pitch_error_deg = 0.0

    def release(self, reason):
        self.engaged = False
        self.reason = reason
        self.target = None
        self.integral = self.output = self.sent = self.reference = ZERO
        self.armed_at = None
        self.integrate = None
        self.heading_error_deg = self.heading_rate_deg_s = self.yaw_assist_command = 0.0
        self.heading_rate_cmd_deg_s = None
        self.heading_hold = self.pitch_hold = False
        self.bank_cmd_deg = self.pitch_error_deg = 0.0

    def reset(self, reason):
        self.release(reason)
        self.previous = self.orientation = self.last_motion = self.ias = self.dt = None
        self.rates = ZERO
        self.ready = 0

    def profile(self, sample):
        return self.profiles.get(sample.model, self.profiles['default'])

    def inhibit(self, sample):
        if self.unrestricted:
            return None
        profile = self.profile(sample)
        if not profile.min_ias <= sample.ias <= profile.max_ias:
            return '不在配置空速范围'
        if sample.gear is None or sample.gear > 5 or (sample.flaps is not None and sample.flaps > 5):
            return '起落架未收或襟翼放下，保留手动控制'
        if sample.agl is not None and sample.agl < 20:
            return '接近地面，保留手动控制'
        if abs(sample.pitch) > math.radians(55) or abs(wrap(sample.roll)) > math.radians(80):
            return '姿态超出试飞包线'
        if sample.aoa is not None and abs(sample.aoa) > profile.max_aoa:
            return '迎角超限'
        return None

    def stationary_allowed(self, sample):
        return False

    def ingest(self, sample, now):
        if sample is None or not 0 <= now - sample.at <= MAX_AGE:
            self.reset('遥测无效或超时')
            return
        last = self.previous
        self.dt = None
        if last is not None and sample.at <= last.at:
            return
        q = quaternion(sample.yaw, sample.pitch, sample.roll)
        fault = self.inhibit(sample)
        if last is not None:
            dt = sample.at - last.at
            if flight_changed(last, sample):
                fault = '检测到换机、切图或位置跳变'
            elif not fault and sample.motion_key() == last.motion_key() and not self.stationary_allowed(sample):
                if dt >= MOTION_TIMEOUT:
                    self.reset('遥测位置和姿态停止更新（疑似暂停）')
                return  # No integration or new output from a repeated game frame.
            elif dt > MAX_GAP:
                fault = '采样间隔过长'
            elif dt >= MIN_DT:
                measured = body_rates(self.orientation, q, dt)
                if norm(measured) > MAX_BODY_RATE:
                    fault = '姿态跳变'
                elif not fault:
                    self.dt = dt
                    alpha = -math.expm1(-dt / .09)
                    self.rates = tuple(a + alpha * (b - a) for a, b in zip(self.rates, measured))
                    self.ias += (-math.expm1(-dt / .4)) * (sample.ias - self.ias)
            else:
                return
            if sample.motion_key() != last.motion_key() or self.stationary_allowed(sample):
                self.last_motion = sample.at
                if not fault:
                    self.ready = min(READY_SAMPLES, self.ready + 1)
        else:
            self.ias = sample.ias
            self.last_motion = sample.at
        if fault:
            self.release(fault)
            self.ready = 0
            self.dt = None
            self.rates = ZERO
            self.ias = sample.ias
        elif not self.engaged and self.ready == READY_SAMPLES:
            self.reason = '就绪'
        self.previous, self.orientation = sample, q

    def watchdog(self, now):
        if self.previous is not None and now - self.previous.at > MAX_AGE:
            self.reset('遥测超时')

    def engage(self, now):
        self.watchdog(now)
        if self.engaged or self.previous is None or self.ready < READY_SAMPLES or self.dt is None:
            return False
        self.engaged = True
        self.target = axes(self.orientation)[0]
        self.armed_at = now
        self.reason = '已接管'
        return True

    def update_aim(self, dx, dy):
        if self.engaged and (dx or dy):
            self.target = aim_offset(self.target, axes(self.orientation), dx, dy, .002, math.radians(60))

    def step(self):
        if not self.engaged or self.dt is None:
            return None
        dt, self.dt = self.dt, None
        s = self.previous
        profile = self.profile(s)
        tuning = profile.at(self.ias)
        north, east, down = self.target
        p, q, r = self.rates
        sin_roll, cos_roll = math.sin(s.roll), math.cos(s.roll)
        cos_pitch = math.cos(s.pitch)
        yaw_denominator = cos_pitch
        if self.unrestricted:
            # Euler heading is poorly conditioned near vertical. Bound its rate estimate.
            yaw_denominator = math.copysign(max(abs(cos_pitch), .15), cos_pitch)
        heading_rate = (q * sin_roll + r * cos_roll) / yaw_denominator
        elevation_rate = q * cos_roll - r * sin_roll
        bank_rate = p + heading_rate * math.sin(s.pitch)
        # Use a bounded look-ahead rather than waiting for angle error to cross zero.
        look_ahead = min(.18, .09 + dt)
        heading_delta = wrap(math.atan2(east, north) - s.yaw)
        heading_error = wrap(heading_delta - heading_rate * look_ahead)
        self.heading_error_deg = math.degrees(heading_error)
        self.heading_rate_deg_s = math.degrees(heading_rate)
        pitch_delta = math.atan2(-down, math.hypot(north, east)) - s.pitch
        pitch_error = pitch_delta - elevation_rate * look_ahead
        self.pitch_error_deg = math.degrees(pitch_delta)
        maneuver = profile.maneuver
        if maneuver is None:
            bank = clamp(1.15 * heading_error, -MAX_BANK, MAX_BANK)
            pitch_gain, roll_brake, pitch_brake = 1.4, 20, 9
            pitch_kp = tuning.kp[1]
        else:
            self.heading_hold = holding(self.heading_hold, heading_delta, heading_rate)
            self.pitch_hold = holding(self.pitch_hold, pitch_delta, elevation_rate)
            bank_limit = math.radians(maneuver.bank_deg)
            bank = 0.0 if self.heading_hold else clamp(maneuver.bank_gain * heading_error, -bank_limit, bank_limit)
            turn_blend = smooth_blend(math.degrees(pitch_delta), 2, 12)
            pitch_gain = 1.4 + turn_blend * (maneuver.pitch_gain - 1.4)
            pitch_kp = tuning.kp[1] * (1 + turn_blend * (maneuver.pitch_boost - 1))
            roll_brake, pitch_brake = maneuver.roll_brake, maneuver.pitch_brake
            if self.pitch_hold:
                pitch_error = 0.0  # Rate feedback remains active; don't chase attitude noise.
        self.bank_cmd_deg = math.degrees(bank)
        bank_error = wrap(bank - s.roll - bank_rate * look_ahead)
        roll_rate = command_rate(bank_error, 2.1, math.radians(tuning.rate_deg[0]), math.radians(roll_brake))
        pitch_rate = command_rate(pitch_error, pitch_gain, math.radians(tuning.rate_deg[1]), math.radians(pitch_brake))
        # Keep the existing coordinated inner loop; heading capture adds a bounded offset.
        if self.unrestricted:
            # The coordinated-turn model does not describe ground roll or near-vertical bank.
            bank_angle = wrap(s.roll)
            coordination = smooth_blend(s.tas, 25, 100) * (1 - smooth_blend(math.degrees(bank_angle), 65, 80))
            bounded_bank = clamp(bank_angle, -math.radians(80), math.radians(80))
            turn_rate = coordination * 9.81 * math.tan(bounded_bank) / max(s.tas / 3.6, 1)
        else:
            turn_rate = 9.81 * math.tan(s.roll) / max(s.tas / 3.6, 1)
        if profile.heading_capture is not None:
            self.heading_rate_cmd_deg_s, self.yaw_assist_command = capture_rudder(
                profile.heading_capture, self.heading_error_deg, self.heading_rate_deg_s,
                math.degrees(turn_rate), s.aos,
            )
            if maneuver is not None:
                # Blend away position feedback near the target. Keep rate damping if it is still turning.
                approaching = smooth_blend(self.heading_error_deg, .5, 5)
                if self.heading_hold:
                    approaching = 0.0
                damping = 0.0
                if s.aos is not None:
                    rate_deg = self.heading_rate_deg_s
                    excess = math.copysign(max(0., abs(rate_deg) - .4), rate_deg)
                    slip = clamp((7 - abs(s.aos)) / 4, 0, 1)
                    damping = clamp(-.045 * excess, -.12, .12) * slip
                self.heading_rate_cmd_deg_s *= approaching
                self.yaw_assist_command = (approaching * self.yaw_assist_command
                                           + (1 - approaching) * damping)
        else:
            self.heading_rate_cmd_deg_s = None
            self.yaw_assist_command = rudder_assist(profile.yaw_assist, heading_error, heading_rate, s.aos)
        yaw_rate = clamp(turn_rate * cos_roll * cos_pitch,
                         -math.radians(tuning.rate_deg[2]), math.radians(tuning.rate_deg[2]))
        pitch_limit = math.radians(tuning.rate_deg[1])
        coordinated_pitch = pitch_rate * cos_roll + turn_rate * sin_roll * cos_pitch
        desired = (roll_rate, clamp(coordinated_pitch, -pitch_limit, pitch_limit), yaw_rate)
        self.reference = tuple(a + clamp(b - a, -math.radians(65)*dt, math.radians(65)*dt)
                               for a, b in zip(self.reference, desired))
        error = tuple(math.degrees(a - b) for a, b in zip(self.reference, self.rates))
        feedforward = (0.0, 0.0, self.yaw_assist_command)
        gains = (tuning.kp[0], pitch_kp, tuning.kp[2])
        raw = tuple(trim + kp * e + i + extra
                    for trim, kp, e, i, extra in zip(tuning.trim, gains, error, self.integral, feedforward))
        ramp = clamp((s.at - self.armed_at) / .65, 0, 1)
        capped = tuple(clamp(u, -AXIS_LIMIT*ramp, AXIS_LIMIT*ramp) for u in raw)
        self.output = tuple(p + clamp(u - p, -AXIS_SLEW*dt, AXIS_SLEW*dt) for u, p in zip(capped, self.sent))
        self.integrate = (dt, raw, error, tuning.ki, ramp)
        return tuple(u * sign for u, sign in zip(self.output, profile.axis_signs))

    def feedback(self, applied):
        """Track actual sent, quantized axis values, after the driver's successful write."""
        if self.integrate is None or not self.engaged:
            return
        dt, raw, error, ki, ramp = self.integrate
        self.integrate = None
        self.sent = tuple(u * sign for u, sign in zip(applied, self.profile(self.previous).axis_signs))
        # The optional integrator is only a bounded near-steady trim correction.
        if not self.allow_integral or ramp < 1 or self.previous.at - self.last_motion >= .10:
            return
        if max(map(abs, error)) > 8 or norm(self.reference) > math.radians(12):
            return
        self.integral = tuple(i if axis == 2 and self.yaw_assist_command else
                              clamp(i + dt * (k*e + .7*(u - r)), -.08, .08) if k else 0.0
                              for axis, (i, k, e, u, r) in enumerate(zip(self.integral, ki, error, self.sent, raw)))
