"""Offline-only: compare the same navigator with three attitude controllers."""
import math as m
import sys
import json
from check_tracking import run, AirPilot
from src.flight_v2.quick_turn import QuickTurn, capture_bank_rate, surface_commands, smooth_blend
from src.flight_v2.geometry import clamp

TEST = {'AB','BC','DE','EF','减速圈','FG'}
deg,rad=m.degrees,m.radians

class Comparison(AirPilot):
    # Frozen A baseline: don't apply the production D dispatcher twice.
    attitude_variant='A'
    variant='A'

    def attitude(self,s,course,vy,landing,h):
        ref=super().attitude(s,course,vy,landing,h)
        if self.stage in TEST and not landing:
            self.request=ref
        return ref

    def step(self):
        # Keep navigation, configuration, position, gear, throttle and phase
        # changes identical. Only the final axis vector is sent to the bridge.
        self.request=None
        dt=self.dt
        original=super().step()
        if original is None or self.variant=='A' or self.request is None or self.stage not in TEST:
            return original
        s=self.previous;ctrl=self.model.control
        _,bank,pitch=self.request
        if self.variant=='C' or (self.variant=='D' and self.stage in ('AB','EF')):
            # Navigator's course is a virtual bank/1.6 command, not azimuth.
            # Encode the lateral request in QuickTurn's target-direction units.
            yaw=s.yaw+rad(bank/ctrl.bankGain)
            self.target=(m.cos(yaw)*m.cos(rad(pitch)),m.sin(yaw)*m.cos(rad(pitch)),-m.sin(rad(pitch)))
            self.dt=dt
            return QuickTurn.step(self)
        p,q,r=map(deg,self.rates)
        speed=clamp(s.ias/self.model.referenceKmh,self.model.minSpeedRatio,self.model.maxSpeedRatio)
        roll,_=capture_bank_rate(s,ctrl,bank,p,speed)
        response=s.roll+ctrl.bankPrediction*self.rates[0]
        sn,cs=m.sin(response),m.cos(response)
        lead=ctrl.pitchLead+ctrl.pitchLeadBoost*smooth_blend(s.ias,*ctrl.leadRangeKmh)
        gain=ctrl.elevationGain+ctrl.elevationBoost*smooth_blend(s.ias,*ctrl.elevationRangeKmh)
        el=clamp(gain*(pitch-deg(s.pitch)-lead*(q*m.cos(s.roll)-r*m.sin(s.roll))),
                 -ctrl.pushRate*speed,ctrl.pullRate*speed)
        bound=self.coordinated_bank_limit
        turn=deg(9.81*m.tan(clamp(response,-bound,bound))/max(35,s.tas/3.6))
        measured=q*m.sin(s.roll)+r*m.cos(s.roll)
        slow=self.model.slowResponse
        heading_gain=slow.headingGain+(ctrl.headingGain-slow.headingGain)*smooth_blend(s.ias,*slow.rangeKmh)
        turn=clamp(turn+heading_gain*ctrl.headingLead*(turn-measured),-ctrl.headingRate*speed,ctrl.headingRate*speed)
        rates=(roll-turn*m.sin(s.pitch),el*cs+turn*sn,clamp(turn*cs-el*sn-1.4*(s.aos or 0),-ctrl.yawRate,ctrl.yawRate))
        self.reference=tuple(map(rad,rates))
        raw=surface_commands(s,speed,(p,q,r),rates,True,self.model)
        slew=ctrl.slew*dt
        self.output=tuple(a+clamp(clamp(b,-1,1)-a,-slew,slew) for a,b in zip(self.sent,raw))
        return tuple(a*b for a,b in zip(self.output,self.profile(s).axis_signs))

if __name__=='__main__':
    variant=sys.argv[1];assert variant in ('A','B','C','D')
    Comparison.variant=variant
    for case in ('central','east','flat'):
        path=run(case,variant,Comparison)
        print('TRACE',path,flush=True)
