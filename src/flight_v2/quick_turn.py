"""Simulator turn controller adapted to 8111 telemetry and vJoy."""
import json
import math
from pathlib import Path
from types import SimpleNamespace

from .control import Assist, smooth_blend
from .geometry import axes, clamp, dot, unit, wrap


# The browser loads the same JSON object as a classic script over file://.
def load_aircraft():
    aircraft = {}
    for path in (Path(__file__).resolve().parents[2] / 'aircraft').glob('*.js'):
        data = path.read_text(encoding='utf-8').split('=', 1)[1].strip().removesuffix(';')
        model = json.loads(data, object_hook=lambda fields: SimpleNamespace(**fields))
        aircraft[model.model] = model
    return aircraft


AIRCRAFT = load_aircraft()
IL28 = AIRCRAFT['il_28_china']


def flap_effects(pct, model=IL28):
    """Interpolate measured extension, including travel between detents."""
    nodes = model.flaps
    pct = clamp(pct or 0., 0, 100)
    for a, b in zip(nodes, nodes[1:]):
        if pct <= b.pct:
            t = (pct-a.pct)/(b.pct-a.pct)
            return (a.lift+t*(b.lift-a.lift), a.shiftDeg+t*(b.shiftDeg-a.shiftDeg),
                    a.elevator+t*(b.elevator-a.elevator))


def pitch_command(sample, speed, rates, desired, alpha_rate=0., flaps=None, model=IL28):
    """Invert the pitch fit using actual elevator travel, in degrees and seconds."""
    pitch_fit, ctrl = model.pitch, model.control
    p, q, r = rates
    alpha = clamp(sample.aoa or 0., -pitch_fit.limitDeg, pitch_fit.limitDeg)
    _, shift, extra = flaps or flap_effects(sample.flaps, model)
    push, pull = pitch_fit.push+extra, pitch_fit.pull+extra
    scale = clamp(speed, pitch_fit.scaleMin, pitch_fit.scaleMax) ** pitch_fit.exponent
    gain = speed**2 * scale
    free = (pitch_fit.bias*speed**2 + pitch_fit.alpha*gain*(alpha-shift)
            + pitch_fit.pitchRate*scale*speed*q + pitch_fit.pr*math.radians(p)*r)
    # The actuator lags the command. Dampen acceleration already in progress.
    elevator = sample.surfaces[1]
    response = 0.
    if elevator is not None:
        response = free + gain*(push if elevator < 0 else pull)*elevator/100
    rate_gain = ctrl.pitchGain + smooth_blend(speed, *ctrl.gainRangeRatio)
    # Extra damping during approach: extrapolate q from the measured elevator moment.
    slow = model.slowResponse
    preview = getattr(slow, 'flapPitchPreview', 0.) * (1-smooth_blend(sample.ias, *slow.rangeKmh))
    predicted_q = q + response * model.travelSeconds[1] * preview * (sample.flaps or 0.)/100
    moment = rate_gain*(desired-predicted_q) - ctrl.pitchDamping*response - free - pitch_fit.alpha*gain*ctrl.alphaLead*alpha_rate
    return moment / (gain*(push if moment < 0 else pull))


def surface_commands(sample, speed, rates, desired, limit_alpha=False, model=IL28):
    """Body axes, degrees/s. Invert net moments, including rudder-induced roll."""
    p, q, r = rates
    roll_fit, yaw_fit, side_fit = model.roll, model.yaw, model.side
    lift, ctrl = model.lift, model.control
    aileron, _, rudder = (v/100 if v is not None else 0. for v in sample.surfaces)
    alpha = sample.aoa or 0.
    beta = clamp(-(sample.aos or 0.), -side_fit.limitDeg, side_fit.limitDeg)
    pressure = speed**2
    stall = clamp((abs(alpha)-lift.stallDeg)/lift.stallWidthDeg, 0, 1)
    flaps = flap_effects(sample.flaps, model)
    # Faster transient response at low IAS, similar steady roll rate.
    boost = 1+roll_fit.lowSpeedBoost*(1-smooth_blend(sample.ias, *roll_fit.lowSpeedRangeKmh))
    roll_gain = roll_fit.aileron*pressure*boost*(1-roll_fit.stallLoss*stall)
    roll_free = (roll_fit.bias+roll_fit.beta*beta)*pressure + speed*(roll_fit.rollRate*boost*p+roll_fit.yawRate*r) + roll_fit.pq*math.radians(p)*q
    yaw_free = (yaw_fit.bias+yaw_fit.beta*beta)*pressure + speed*(yaw_fit.rollRate*p+yaw_fit.yawRate*r) + yaw_fit.pq*math.radians(p)*q
    dp = roll_free + roll_gain*aileron + roll_fit.rudder*pressure*rudder
    dr = yaw_free + yaw_fit.rudder*pressure*rudder

    # Gravity changes incidence through velocity, without a direct moment about CG.
    cp = math.cos(sample.pitch)
    gx, gy, gz = -math.sin(sample.pitch), cp*math.sin(sample.roll), cp*math.cos(sample.roll)
    sa, ca = math.sin(math.radians(alpha)), math.cos(math.radians(alpha))
    g = math.degrees(9.81/max(sample.tas/3.6, 40))
    side = pressure*(side_fit.bias+side_fit.beta*beta+side_fit.rudder*rudder)+side_fit.yawRate*speed*r
    load = sample.ny_g
    if load is None:
        low_speed_lift = lift.lowSpeedBonus*clamp((lift.fadeEndKmh-sample.ias)/lift.fadeWidthKmh, 0, 1)
        load = (sample.ias/lift.referenceKmh)**2*(lift.base+low_speed_lift+lift.alpha*alpha+flaps[0])
    alpha_rate = q-(p*ca+r*sa)*math.sin(math.radians(beta))+g*(gz*ca-gx*sa-load)
    beta_rate = p*sa-r*ca+g*(gy+side)

    # Predict incidence over the delay and damp acceleration from actual surface travel.
    # Retain some natural sideslip recovery instead of cancelling it at low IAS.
    recovery = ctrl.recovery*(1-smooth_blend(speed, *ctrl.gainRangeRatio))*beta
    slow = model.slowResponse
    yaw_gain = slow.yawGain + (ctrl.yawGain-slow.yawGain)*smooth_blend(sample.ias, *slow.rangeKmh)
    yaw = clamp((yaw_gain*(desired[2]-r)-ctrl.yawDamping*dr-yaw_free
                 - yaw_fit.beta*pressure*(ctrl.betaLead*beta_rate-recovery))
                / (yaw_fit.rudder*pressure), -1, 1)
    roll = (ctrl.rollGain*(desired[0]-p)-ctrl.rollDamping*dp-roll_free-roll_fit.rudder*pressure*yaw)/roll_gain
    # Limit the rate of incidence growth during a sustained pull.
    pitch = min(desired[1], q-alpha_rate+ctrl.alphaGain*(ctrl.alphaLimitDeg-alpha)) if limit_alpha else desired[1]
    return roll, pitch_command(sample, speed, rates, pitch, alpha_rate, flaps, model), yaw


def capture_bank_rate(s, ctrl, bank, p, speed):
    """Desired roll rate in deg/s, with the measured response lead."""
    error = math.degrees(wrap(math.radians(bank-ctrl.bankLead*p)-s.roll))
    gain = ctrl.slowBankGain + (ctrl.bankRateGain-ctrl.slowBankGain)*smooth_blend(s.ias, *ctrl.bankResponseKmh)
    return clamp(gain*error, -ctrl.rollRate*speed, ctrl.rollRate*speed), gain


class QuickTurn(Assist):
    loop_right = None

    def release(self, reason):
        self.loop_right = None
        super().release(reason)

    def inhibit(self, sample):
        if sample.model not in AIRCRAFT:
            return f'快速转向暂不支持 {sample.model}'
        return super().inhibit(sample)

    def update_aim(self, dx, dy):
        length = math.hypot(dx, dy)
        if not self.engaged or not length:
            return
        _, right, down = axes(self.orientation)
        axis = tuple((dx*d - dy*r)/length for r, d in zip(right, down))
        x, y, z = axis
        a, b, c = self.target
        cross = (y*c-z*b, z*a-x*c, x*b-y*a)
        along = dot(self.target, axis)
        sin, cos = math.sin(length*.002), math.cos(length*.002)
        self.target = unit(tuple(v*cos + w*sin + u*along*(1-cos)
                                 for v, w, u in zip(self.target, cross, axis)))

    def step(self):
        if not self.engaged or self.dt is None:
            return None
        s = self.previous
        model = AIRCRAFT[s.model]
        rotation, ctrl = model.rotation, model.control
        # Without radio altitude, keep ground steering only below rotation speed.
        ground = s.agl < 3 if s.agl is not None else s.gear == 100 and s.ias < rotation.startKmh
        if s.gear and ground:
            self.loop_right = None
            dt = self.dt
            result = super().step()
            # Keep ground steering. Release the extra pull as the nose rotates.
            error = min(self.pitch_error_deg, rotation.pitchDeg-math.degrees(s.pitch)) - rotation.lead*math.degrees(self.rates[1])
            pull = rotation.pull*smooth_blend(s.ias, rotation.startKmh, rotation.fullKmh)*clamp((error-2)/9, 0, 1)
            pull *= clamp((s.at-self.armed_at)/ctrl.ramp, 0, 1)
            if pull <= 0:
                return result
            pitch = max(self.output[1], min(pull, self.sent[1]+ctrl.slew*dt))
            self.output = self.output[0], pitch, self.output[2]
            return result[0], pitch*self.profile(s).axis_signs[1], result[2]

        dt, self.dt = self.dt, None
        return self.capture_direction(s, dt)

    def capture_direction(self, s, dt):
        """Airborne direction capture, without polling or consuming another frame."""
        model = AIRCRAFT[s.model]
        ctrl = model.control
        north, east, down = self.target
        yaw = math.degrees(wrap(math.atan2(east, north) - s.yaw))
        pitch = math.degrees(math.atan2(-down, math.hypot(north, east)) - s.pitch)
        sin, cos = math.sin(s.roll), math.cos(s.roll)
        p, q, r = map(math.degrees, self.rates)
        # The recorded 8111 AoS uses the opposite sign from simulator beta.
        beta = -(s.aos or 0.)
        speed = clamp(s.ias / model.referenceKmh, model.minSpeedRatio, model.maxSpeedRatio)
        bank_limit = ctrl.bankDeg + ctrl.bankBoostDeg*smooth_blend(self.ias, *ctrl.bankRangeKmh)
        # Ease small corrections near capture without narrowing large turns.
        relief = ctrl.bankRelief*(1-smooth_blend(s.ias, *ctrl.captureRangeKmh))
        relief *= 1-smooth_blend(yaw, *ctrl.captureRangeDeg)
        bank = clamp((ctrl.bankGain*yaw-ctrl.slipGain*beta)*(1-relief), -bank_limit, bank_limit)
        bank_rate, bank_gain = capture_bank_rate(s, ctrl, bank, p, speed)
        # Slow rudder travel can destabilize heading capture even at a fixed target.
        slow = model.slowResponse
        heading_gain = slow.headingGain + (ctrl.headingGain-slow.headingGain)*smooth_blend(s.ias, *slow.rangeKmh)
        heading = clamp(heading_gain*(yaw-ctrl.headingLead*(q*sin+r*cos)), -ctrl.headingRate*speed, ctrl.headingRate*speed)
        lead = ctrl.pitchLead + ctrl.pitchLeadBoost*smooth_blend(s.ias, *ctrl.leadRangeKmh)
        pitch_gain = ctrl.elevationGain + ctrl.elevationBoost*smooth_blend(s.ias, *ctrl.elevationRangeKmh)
        elevation = clamp(pitch_gain*(pitch-lead*(q*cos-r*sin)), -ctrl.pushRate*speed, ctrl.pullRate*speed)
        turn = heading*math.cos(s.pitch)
        # Allocate at the expected bank when the surfaces start taking effect.
        bank_at_response = s.roll + ctrl.bankPrediction*self.rates[0]
        sr, cr = math.sin(bank_at_response), math.cos(bank_at_response)
        desired = (bank_rate-heading*math.sin(s.pitch), elevation*cr+turn*sr,
                   clamp(turn*cr-elevation*sr, -ctrl.yawRate, ctrl.yawRate))

        # Follow the sight in body axes through both poles and the inverted arc.
        forward, right, body_down = axes(self.orientation)
        if s.pitch > math.radians(ctrl.loopEnterDeg) and self.loop_right is None:
            self.loop_right = (-math.sin(s.yaw), math.cos(s.yaw), 0.)
        if body_down[2] > .8 and abs(s.pitch) < math.radians(ctrl.loopExitDeg):
            self.loop_right = None
        if self.loop_right is not None:
            bank_error = math.degrees(math.atan2(dot(self.loop_right, body_down), dot(self.loop_right, right)))
            up = math.degrees(math.atan2(-dot(self.target, body_down), dot(self.target, forward)))
            side = math.degrees(math.asin(clamp(dot(self.target, right), -1, 1)))
            desired = (clamp(bank_gain*(bank_error-ctrl.bankLead*p), -ctrl.rollRate*speed, ctrl.rollRate*speed),
                       clamp(pitch_gain*(up-lead*q), -ctrl.pushRate*speed, ctrl.pullRate*speed),
                       clamp(ctrl.loopYawGain*(side-ctrl.headingLead*r), -ctrl.loopYawRate*speed, ctrl.loopYawRate*speed))
            bank, heading = 0., 0.

        raw = surface_commands(s, speed, (p, q, r), desired, self.loop_right is not None or pitch > ctrl.pullThresholdDeg, model)
        self.heading_error_deg, self.pitch_error_deg = yaw, pitch
        self.heading_rate_deg_s = (q*sin+r*cos)/max(.15, math.cos(s.pitch))
        self.bank_cmd_deg, self.heading_rate_cmd_deg_s = bank, heading
        self.reference = tuple(map(math.radians, desired))
        limit = clamp((s.at-self.armed_at)/ctrl.ramp, 0, 1)
        self.output = tuple(prev + clamp(clamp(cmd,-limit,limit)-prev, -ctrl.slew*dt, ctrl.slew*dt)
                            for cmd, prev in zip(raw, self.sent))
        return tuple(value*sign for value, sign in zip(self.output, self.profile(s).axis_signs))

    def feedback(self, applied):
        self.sent = tuple(value*sign for value, sign in zip(applied, self.profile(self.previous).axis_signs))
