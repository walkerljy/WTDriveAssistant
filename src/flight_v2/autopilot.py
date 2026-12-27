"""War Thunder single-player runway circuit. Run with python -m src.flight_v2.autopilot."""
import math
import time
from dataclasses import dataclass

from .console import log
from .control import smooth_blend
from .combined_runtime import CombinedApp
from .geometry import clamp, minimum_runway, wrap
from .quick_turn import AIRCRAFT, QuickTurn, flap_effects, surface_commands, capture_bank_rate
from .telemetry import number

deg, rad = math.degrees, math.radians


@dataclass
class Runway:
    north: float
    east: float
    heading: float
    length: float
    height: float

    def position(self, s):
        # Distance from threshold and displacement to the left of centreline.
        n, e = s.north-self.north, s.east-self.east
        c, a = math.cos(self.heading), math.sin(self.heading)
        return n*c+e*a, n*a-e*c, s.height-self.height

    @classmethod
    def find(cls, s, objects):
        low, high = s.map_key[:2]
        def point(obj, end):
            return (high[1]-obj[end+'y']*(high[1]-low[1]),
                    low[0]+obj[end+'x']*(high[0]-low[0]))
        for obj in objects:
            if obj.get('type') != 'airfield' or obj.get('color') != '#174DFF':
                continue
            a, b = point(obj, 's'), point(obj, 'e')
            if math.dist(a, b) < minimum_runway(s.model):
                continue
            for (n,e),(n2,e2) in ((a,b),(b,a)):
                heading = math.atan2(e2-e, n2-n)
                strip = cls(n,e,heading,math.hypot(n2-n,e2-e),s.height)
                x, y, _ = strip.position(s)
                if -100 <= x < strip.length*.45 and abs(y)<45 and abs(wrap(heading-s.yaw))<rad(12):
                    return strip


class Autopilot(QuickTurn):
    stopped_ias = 5
    pitch_floor = -8
    pitch_ceiling = 13
    coordinated_bank_limit = 1.0  # radians; default for legacy controllers
    predict_roll = False
    attitude_variant = 'A'
    elevation_down_limit = 8
    phase = '待命'
    raw = None
    takeoff_power = 100
    bank_limit = 32

    def stationary_allowed(self, s):
        return s.ias < 6 and (not self.engaged or self.phase in ('启动','滑跑','刹车','停稳'))

    def flight_height(self, s, x, y, h):
        """Height above the runway used for touchdown/flare decisions."""
        return h

    def touchdown_reached(self, s, h):
        """Whether the landing flare has reached the runway surface."""
        return h <= .3

    def inhibit(self, s):
        fault = super().inhibit(s)
        if fault:
            return fault
        if None in (s.gear, s.flaps, s.vy, s.aoa):
            return '等待起落架、襟翼和飞行数据'
        if not self.engaged and (s.ias > 5 or s.gear < 99):
            return '请在跑道起点停稳并对正'

    def start(self, joy):
        self.joy = joy
        self.model = AIRCRAFT[self.previous.model]
        self.jet = self.model.model == 'il_28_china'
        self.cruise, self.final, self.level = (360,225,350) if self.jet else (285,195,280)
        self.width, self.base = (5000,7300) if self.jet else (3600,5800)
        self.phase = '启动'
        self.engine_pressed = False
        self.next_flap = 0
        self.throttle = 0
        self.drive = 0
        self.next_power = 0
        self.next_gear = 0
        self.last_speed = self.previous.ias
        self.accel = 0.
        self.started = self.previous.at

    def power(self, target):
        if target < 0:
            self.joy.throttle_down(hold=True)
            self.drive = -1
            return
        now = self.previous.at
        error = target-self.throttle
        # At ~100 percentage points/s one 8111 update accounts for about 6 points.
        margin = 0 if target==0 else 6
        if self.drive and error*self.drive <= margin:
            self.joy.throttle_stop()
            self.drive = 0
            self.next_power = now+1.25
        if not self.drive and abs(error)>margin and (now>=self.next_power or self.phase=='滑跑' and error>50):
            self.drive = 1 if error>0 else -1
            (self.joy.throttle_up if error>0 else self.joy.throttle_down)(hold=True)

    def configure(self, gear, flap):
        s = self.previous
        if s.at >= self.next_gear and s.gear == (0 if gear else 100) and (not gear or s.ias<320):
            self.joy.toggle_gear()
            self.next_gear = s.at+6
        if s.at >= self.next_flap and abs(s.flaps-flap)>2:
            if s.flaps < flap:
                if s.ias >= (275 if s.flaps>=32 else 300):
                    return
                self.joy.flaps_down()
            else:
                self.joy.flaps_up()
            self.next_flap = s.at+2.5

    def guide(self, s, x, y, h):
        v = max(s.tas/3.6, 30)
        lead = v*v/(9.81*math.tan(rad(32)))+v*1.6
        if self.phase == '一边' and x > self.strip.length+1700 and h > self.level*.65:
            self.phase = '二边'
            self.cross = x+lead
        elif self.phase == '二边' and y >= self.width-lead:
            self.phase = '三边'
        elif self.phase == '三边' and x <= -self.base+lead:
            self.phase = '四边'
        elif self.phase == '四边' and y <= lead:
            self.phase = '五边'
        if self.phase == '二边':
            angle, off = -90, self.cross-x
        elif self.phase == '三边':
            angle, off = -180, self.width-y
        elif self.phase == '四边':
            angle, off = 90, x+self.base
        else:
            angle, off = 0, y
        landing = self.phase in ('五边','拉平')
        distance = 280-x
        look = v*(5 if landing else 8)
        course = self.strip.heading + rad(angle) + clamp(math.atan2(off,look),-rad(30),rad(30))
        speed = self.cruise
        gear, flap = False, 0
        if self.phase == '一边' and h<60:
            gear, flap = h<15, 33
        if self.phase == '三边' and x<0:
            speed = self.final+55
            gear = s.ias < self.cruise+15
            flap = 20 if s.ias < self.final+70 else 0
        if self.phase == '四边' or landing:
            gear = True
            speed = self.final if landing else self.final+35
            flap = 100 if landing and s.ias<self.final+45 else 33
        self.configure(gear,flap)
        target = self.level
        if landing:
            target = min(target,max(0,distance*.055))
            if h<12 and distance<500:
                self.phase = '拉平'
        descent = -.055*v if landing and 0 < distance*.055 < self.level else 0
        vy = clamp(descent+.18*(target-h),-7, min(12, max(2,(s.ias-self.final)*.18)))
        if self.phase == '拉平':
            vy = -clamp(.25*h,.6,2.6)
            self.power(0)
        elif self.phase == '一边' and h<self.level*.8 and s.ias<self.cruise:
            self.power(100)
        else:
            self.power(clamp(55+2*(speed-s.ias)-5*self.accel+2*vy,0,100))
        return self.attitude(s,course,vy,landing,h)

    def attitude(self,s,course,vy,landing,h):
        # Convert requested flight path to body pitch with the shared lift curve.
        v = max(s.tas/3.6, 30)
        err = deg(wrap(course-s.yaw))
        max_bank = self.bank_limit if not landing or h>140 else clamp(h*.22,4,28)
        bank = clamp(1.6*err, -max_bank,max_bank)
        lift = self.model.lift
        bonus = lift.lowSpeedBonus*clamp((lift.fadeEndKmh-s.ias)/lift.fadeWidthKmh,0,1)
        level_load = (lift.referenceKmh/max(s.ias,130))**2 / math.cos(rad(bank))
        trim = (level_load-lift.base-bonus-flap_effects(s.flaps,self.model)[0])/lift.alpha
        pitch = deg(math.atan2(vy,v))+clamp(trim,-2,11)+.55*(vy-s.vy)
        return course, bank, clamp(pitch,self.pitch_floor,self.pitch_ceiling)

    def step(self):
        s, dt = self.previous, self.dt
        self.dt = None
        x,y,h = self.strip.position(s)
        h = self.flight_height(s, x, y, h)
        state = self.raw.state
        self.throttle = number(state,'throttle 1, %')
        rpm = [number(state,f'RPM {i}') for i in range(1,3 if self.jet else 2)]
        if self.throttle is None or None in rpm:
            self.release('缺少发动机遥测')
            return
        self.accel += (1-math.exp(-dt/2))*((s.ias-self.last_speed)/dt-self.accel)
        self.last_speed = s.ias
        if self.phase == '启动':
            self.power(-1)
            self.configure(True,33)
            if max(rpm)<50 and not self.engine_pressed:
                self.joy.toggle_engine()
                self.engine_pressed = True
            if min(rpm) >= (1500 if self.jet else 400) and abs(s.flaps-33)<=2 and self.throttle<=3:
                self.phase = '滑跑'
            elif s.at-self.started>45:
                self.release('启动超时，请检查发动机和襟翼')
                return
        if self.phase == '滑跑':
            self.power(self.takeoff_power)
            if h>=5:
                self.phase = '一边'
            elif x>self.strip.length-150 or abs(y)>35:
                self.phase = '刹车'
        if self.phase in ('五边','拉平') and s.gear>=99 and self.touchdown_reached(s,h):
            self.phase = '刹车'
        if self.phase in ('刹车','停稳'):
            self.power(-1)
            if s.ias < self.stopped_ias:
                self.phase = '停稳'
        p,q,r = map(deg,self.rates)
        if self.phase in ('启动','滑跑','刹车','停稳'):
            course = self.strip.heading + rad(clamp(.35*y,-6,6))
            pitch = self.model.rotation.pitchDeg if self.phase=='滑跑' and s.ias>=self.model.rotation.startKmh else 0
            bank = 0
            yaw = clamp(.09*deg(wrap(course-s.yaw))-.05*r,-.6,.6)
            pull = clamp(.07*(pitch-deg(s.pitch))-.04*q,0,self.model.rotation.pull) if pitch else 0
            if self.phase=='刹车' and self.jet and s.ias>140:
                pull = -.15
            raw = (0,pull,yaw) if self.phase in ('滑跑','刹车') else (0,0,0)
            self.reference = (0,0,0)
        else:
            course,bank,pitch = self.guide(s,x,y,h)
            # guide() may advance stages. Dispatch using the new stage, once.
            variant = self.attitude_variant
            if variant == 'C':
                # course is a virtual roll request, not the desired sight heading.
                yaw = s.yaw + rad(bank/self.model.control.bankGain)
                self.target = (math.cos(yaw)*math.cos(rad(pitch)),
                               math.sin(yaw)*math.cos(rad(pitch)), -math.sin(rad(pitch)))
                return self.capture_direction(s, dt)
            # Coordinated turn plus pitch capture, in body axes.
            bound = self.coordinated_bank_limit
            speed = clamp(s.ias/self.model.referenceKmh,self.model.minSpeedRatio,self.model.maxSpeedRatio)
            response = s.roll
            roll_rate = clamp(1.45*(bank-deg(s.roll))-.35*p,-30,30)
            if self.predict_roll or variant == 'B':
                ctrl = self.model.control
                roll_rate, _ = capture_bank_rate(s,ctrl,bank,p,speed)
                response += ctrl.bankPrediction*self.rates[0]
            turn = deg(9.81*math.tan(clamp(response,-bound,bound))/max(35,s.tas/3.6))
            if variant == 'B':
                # Follow the bank-derived turn rate while damping measured pitch/yaw motion.
                lead = ctrl.pitchLead + ctrl.pitchLeadBoost*smooth_blend(s.ias,*ctrl.leadRangeKmh)
                gain = ctrl.elevationGain + ctrl.elevationBoost*smooth_blend(s.ias,*ctrl.elevationRangeKmh)
                elevation = clamp(gain*(pitch-deg(s.pitch)-lead*(q*math.cos(s.roll)-r*math.sin(s.roll))),
                                  -ctrl.pushRate*speed,ctrl.pullRate*speed)
                measured = q*math.sin(s.roll)+r*math.cos(s.roll)
                slow = self.model.slowResponse
                heading_gain = slow.headingGain+(ctrl.headingGain-slow.headingGain)*smooth_blend(s.ias,*slow.rangeKmh)
                turn = clamp(turn+heading_gain*ctrl.headingLead*(turn-measured),
                             -ctrl.headingRate*speed,ctrl.headingRate*speed)
            else:
                elevation = clamp(1.45*(pitch-deg(s.pitch)),-self.elevation_down_limit,9)
            sr,cr = math.sin(response),math.cos(response)
            yaw_rate = turn*cr-elevation*sr-1.4*(s.aos or 0)
            if variant == 'B':
                yaw_rate = clamp(yaw_rate,-ctrl.yawRate,ctrl.yawRate)
            rates = (roll_rate-turn*math.sin(s.pitch),
                     elevation*cr+turn*sr, yaw_rate)
            self.reference = tuple(map(rad,rates))
            raw = surface_commands(s,speed,(p,q,r),rates,True,self.model)
        self.heading_error_deg = deg(wrap(course-s.yaw))
        self.pitch_error_deg = pitch-deg(s.pitch)
        self.bank_cmd_deg = bank
        self.target = (math.cos(course)*math.cos(rad(pitch)),math.sin(course)*math.cos(rad(pitch)),-math.sin(rad(pitch)))
        slew = self.model.control.slew*dt
        self.output = tuple(a+clamp(clamp(b,-1,1)-a,-slew,slew) for a,b in zip(self.sent,raw))
        return tuple(a*b for a,b in zip(self.output,self.profile(s).axis_signs))


class CircuitApp(CombinedApp):
    quick_controller = Autopilot

    def __init__(self, args, profiles):
        super().__init__(args, profiles)
        self.start_until = time.monotonic()+6 if args.start_now else 0

    def auto_engage(self):
        if self.start_until > time.monotonic() and self.control.reason == '就绪':
            self.start_until = 0
            return True
        return False

    def drop_outputs(self):
        self.start_until = 0
        super().drop_outputs()

    def receive_frame(self, sample, raw):
        super().receive_frame(sample, raw)
        self.control.raw = raw

    def may_engage(self):
        c = self.control
        if c.previous is None or c.raw is None:
            return False
        c.strip = Runway.find(c.previous,c.raw.objects)
        if not c.strip:
            log('未对正友方跑道起点，无法开始五边。')
        return c.strip is not None

    def on_engaged(self):
        self.start_until = 0
        self.control.start(self.joystick)

    def handle_mode_keys(self, pressed):
        pass

    def mouse_capture_enabled(self):
        return False

    def mode_status(self):
        c = self.control
        if not c.engaged:
            return '  ·  自动五边'
        x,y,h = c.strip.position(c.previous)
        return f'  ·  {c.phase}  沿跑道 {x:.0f}m 左偏 {y:.0f}m 相对高度 {h:.0f}m 油门 {c.throttle:.0f}%'


if __name__ == '__main__':
    from .__main__ import main
    raise SystemExit(main(combined=True,circuit=True))
