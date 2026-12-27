// Browser port of flight_v2.control.Assist, unrestricted IL-28 profile.
// Rates and errors here use degrees, orientations use radians.
const tuningNodes = [
    [450, .01230, .00980, .00266, 40, 25, 10.64],
    [520, .01155, .00910, .00250, 38, 23, 10],
    [550, .01125, .008925, .00243, 36, 22, 9.86]
];
function tuning(ias) {
    const i = ias <= tuningNodes[1][0] ? 0 : 1;
    const a = tuningNodes[i], b = tuningNodes[i+1];
    const t = clamp((ias-a[0])/(b[0]-a[0]),0,1);
    return a.map((v,k)=>v+t*(b[k]-v));
}
function unit(v) {
    const length = Math.hypot(...v);
    return v.map(x=>x/length);
}
function wrapDeg(x) { return x-360*Math.floor((x+180)/360); }
function rateCommand(error,gain,limit,brake) {
    const amount = Math.abs(error);
    return Math.sign(error)*Math.min(amount*gain,limit,Math.sqrt(2*brake*amount));
}
function holding(active,error,rate) {
    return active ? Math.abs(error)<1.25 : Math.abs(error)<=.6 && Math.abs(rate)<=.55;
}

class Assist {
    constructor(plane) {
        this.target = plane.body[0].slice();
        this.ias = plane.ias;
        this.rates = plane.rates.slice();
        this.reference = [0,0,0];
        this.output = [0,0,0];
        this.started = plane.time;
    }

    aim([forward,right,down],dx,dy) {
        const aim = unit(this.target.map((v,i)=>v+.002*(right[i]*dx+down[i]*dy)));
        const along = dot(aim,forward);
        if(along>=.5) {
            this.target=aim;
            return;
        }
        const cross = aim.map((v,i)=>v-forward[i]*along);
        const side = Math.hypot(...cross)>1e-8 ? unit(cross) : right;
        this.target=forward.map((v,i)=>.5*v+Math.sqrt(.75)*side[i]);
    }

    control(plane,dt) {
        this.ias += (1-Math.exp(-dt/.4))*(plane.ias-this.ias);
        this.rates = this.rates.map((v,i)=>v+(1-Math.exp(-dt/.09))*(plane.rates[i]-v));
        const [p,q,r] = this.rates;
        const [,kp,kq,kr,pMax,qMax,rMax] = tuning(this.ias);
        const [north,east,down] = this.target;
        const sin = Math.sin(plane.roll), cos = Math.cos(plane.roll);
        const cp = Math.cos(plane.pitch);
        const yawRate = (q*sin+r*cos)/Math.max(cp,.15);
        const elevationRate = q*cos-r*sin;
        const bankRate = p+yawRate*Math.sin(plane.pitch);
        const lead = Math.min(.18,.09+dt);
        const yawDelta = wrapDeg((Math.atan2(east,north)-plane.yaw)/rad);
        const yawError = wrapDeg(yawDelta-yawRate*lead);
        const pitchDelta = (Math.atan2(-down,Math.hypot(north,east))-plane.pitch)/rad;
        this.yawHold = holding(this.yawHold,yawDelta,yawRate);
        this.pitchHold = holding(this.pitchHold,pitchDelta,elevationRate);
        const bank = this.yawHold ? 0 : clamp(2*yawError,-68,68);
        const boost = blend(pitchDelta,2,12);
        const rollCmd = rateCommand(wrapDeg(bank-plane.roll/rad-bankRate*lead),2.1,pMax,35);
        const pitchCmd = this.pitchHold ? 0 : rateCommand(pitchDelta-elevationRate*lead,1.4+.8*boost,qMax,20);
        const coordination = blend(plane.speed*3.6,25,100)*(1-blend(plane.roll/rad,65,80));
        const turn = coordination*9.81*Math.tan(clamp(plane.roll,-80*rad,80*rad))/Math.max(plane.speed,1)/rad;
        const targetRate = rateCommand(approach(yawError,0,.35),.55,10.5,5);
        const extra = clamp(.11*(targetRate-turn)+.045*(targetRate-yawRate),-.36,.36);
        const damping = clamp(-.045*approach(yawRate,0,.4),-.12,.12);
        const mix = this.yawHold ? 0 : blend(yawError,.5,5);
        const rudder = (mix*extra+(1-mix)*damping)*clamp((7-Math.abs(plane.beta/rad))/4,0,1);
        const desired = [rollCmd,clamp(pitchCmd*cos+turn*sin*cp,-qMax,qMax),clamp(turn*cos*cp,-rMax,rMax)];
        const gains = [kp,kq*(1+.45*boost),kr];
        const limit = .4*clamp((plane.time-this.started)/.65,0,1);
        this.reference = desired.map((v,i)=>approach(this.reference[i],v,65*dt));
        this.output = this.reference.map((v,i)=>{
            const command = gains[i]*(v-this.rates[i])+(i===2?rudder:0);
            return approach(this.output[i],clamp(command,-limit,limit),dt);
        });
        return this.output;
    }
}

// Browser counterpart of flight_v2.quick_turn.
class TurnAssist extends Assist {
    aim([forward,right,down],dx,dy) {
        // Rotate the world-space target about the screen axes. A quick sweep
        // can carry the target past the old 60-degree aiming cone.
        const amount = Math.hypot(dx,dy);
        if (!amount) return;
        const angle = amount*.002;
        const axis = down.map((v,i)=>(dx*v-dy*right[i])/amount);
        const [x,y,z] = axis, [a,b,c] = this.target;
        const cross = [y*c-z*b,z*a-x*c,x*b-y*a];
        const along = dot(this.target,axis);
        const cos = Math.cos(angle), sin = Math.sin(angle);
        this.target = unit(this.target.map((v,i)=>v*cos+cross[i]*sin+axis[i]*along*(1-cos)));
    }

    control(plane,dt) {
        const [north,east,down] = this.target;
        const {control:ctrl,rotation} = plane.model;
        const yawError = wrapDeg((Math.atan2(east,north)-plane.yaw)/rad);
        const pitchError = (Math.atan2(-down,Math.hypot(north,east))-plane.pitch)/rad;
        if (plane.ground) {
            this.loopRight = null;
            const previous = this.output[1];
            const output = super.control(plane,dt);
            const error = Math.min(pitchError,rotation.pitchDeg-plane.pitch/rad)-rotation.lead*this.rates[1];
            const pull = rotation.pull*blend(plane.ias,rotation.startKmh,rotation.fullKmh)*clamp((error-2)/9,0,1)
                *clamp((plane.time-this.started)/ctrl.ramp,0,1);
            if (pull>0) output[1] = Math.max(output[1],Math.min(pull,previous+ctrl.slew*dt));
            return output;
        }
        const speed = clamp(plane.ias/plane.model.referenceKmh,plane.model.minSpeedRatio,plane.model.maxSpeedRatio);
        const sin = Math.sin(plane.roll), cos = Math.cos(plane.roll);

        // Keep some bank while the flight path catches up with the nose.
        const maxBank = ctrl.bankDeg+ctrl.bankBoostDeg*blend(plane.ias,...ctrl.bankRangeKmh);
        const relief = ctrl.bankRelief*(1-blend(plane.ias,...ctrl.captureRangeKmh))*(1-blend(yawError,...ctrl.captureRangeDeg));
        const bank = clamp((ctrl.bankGain*yawError-ctrl.slipGain*plane.beta/rad)*(1-relief),-maxBank,maxBank);
        const bankGain = ctrl.slowBankGain+(ctrl.bankRateGain-ctrl.slowBankGain)*blend(plane.ias,...ctrl.bankResponseKmh);
        const bankRate = clamp(bankGain*wrapDeg(bank-plane.roll/rad-ctrl.bankLead*plane.rates[0]),-ctrl.rollRate*speed,ctrl.rollRate*speed);
        const yawLead = ctrl.headingLead*(plane.rates[1]*sin+plane.rates[2]*cos);
        const slow = plane.model.slowResponse, response = blend(plane.ias,...slow.rangeKmh);
        const headingGain = slow.headingGain+(ctrl.headingGain-slow.headingGain)*response;
        const headingRate = clamp(headingGain*(yawError-yawLead),-ctrl.headingRate*speed,ctrl.headingRate*speed);
        const pitchGain = ctrl.elevationGain+ctrl.elevationBoost*blend(plane.ias,...ctrl.elevationRangeKmh);
        const lead = ctrl.pitchLead+ctrl.pitchLeadBoost*blend(plane.ias,...ctrl.leadRangeKmh);
        const pitchRate = plane.rates[1]*cos-plane.rates[2]*sin;
        const elevationRate = clamp(pitchGain*(pitchError-lead*pitchRate),-ctrl.pushRate*speed,ctrl.pullRate*speed);

        // Allocate at the expected bank when the surfaces start taking effect.
        const turn = headingRate*Math.cos(plane.pitch);
        const bankAtResponse = plane.roll+ctrl.bankPrediction*rad*plane.rates[0];
        const sr = Math.sin(bankAtResponse), cr = Math.cos(bankAtResponse);
        const desired = [
            bankRate-headingRate*Math.sin(plane.pitch),
            elevationRate*cr+turn*sr,
            clamp(turn*cr-elevationRate*sr,-ctrl.yawRate,ctrl.yawRate)
        ];
        const [p,q,r] = plane.rates;
        // Carry the vertical plane through both poles and the inverted arc.
        const [forward,right,downAxis] = plane.body;
        if (plane.pitch>ctrl.loopEnterDeg*rad && !this.loopRight)
            this.loopRight = [-Math.sin(plane.yaw),Math.cos(plane.yaw),0];
        if (downAxis[2]>.8 && Math.abs(plane.pitch)<ctrl.loopExitDeg*rad) this.loopRight = null;
        if (this.loopRight) {
            const bankError = Math.atan2(dot(this.loopRight,downAxis),dot(this.loopRight,right))/rad;
            const up = Math.atan2(-dot(this.target,downAxis),dot(this.target,forward))/rad;
            const side = Math.asin(clamp(dot(this.target,right),-1,1))/rad;
            desired[0] = clamp(bankGain*(bankError-ctrl.bankLead*p),-ctrl.rollRate*speed,ctrl.rollRate*speed);
            desired[1] = clamp(pitchGain*(up-lead*q),-ctrl.pushRate*speed,ctrl.pullRate*speed);
            desired[2] = clamp(ctrl.loopYawGain*(side-ctrl.headingLead*r),-ctrl.loopYawRate*speed,ctrl.loopYawRate*speed);
        }
        const [dp,dq,dr] = plane.acceleration;
        const [rollFree,pitchFree,yawFree] = plane.freeAcceleration;
        const g = gravity/Math.max(plane.speed,40)/rad;
        const [gx,gy,gz] = plane.rotation[2];
        const sa = Math.sin(plane.alpha), ca = Math.cos(plane.alpha);
        const alphaRate = q-(p*ca+r*sa)*Math.sin(plane.beta)+g*(gz*ca-gx*sa-plane.load);
        const betaRate = p*sa-r*ca+g*(gy+plane.side);
        if (this.loopRight || pitchError>ctrl.pullThresholdDeg)
            desired[1] = Math.min(desired[1],q-alphaRate+ctrl.alphaGain*(ctrl.alphaLimitDeg-plane.alpha/rad));
        // Short prediction of incidence and body rates during surface travel.
        const preview = (slow.flapPitchPreview ?? 0)*(1-response)*plane.flaps/100;
        const predictedQ = q+dq*plane.model.travelSeconds[1]*preview;
        const pitchMoment = (ctrl.pitchGain+blend(speed,...ctrl.gainRangeRatio))*(desired[1]-predictedQ)-ctrl.pitchDamping*dq-pitchFree
            -plane.model.pitch.alpha*plane.pitchGain*ctrl.alphaLead*alphaRate;
        const recovery = ctrl.recovery*(1-blend(speed,...ctrl.gainRangeRatio))*plane.slip;
        const yawGain = slow.yawGain+(ctrl.yawGain-slow.yawGain)*response;
        const rudder = clamp((yawGain*(desired[2]-r)-ctrl.yawDamping*dr-yawFree
            -plane.model.yaw.beta*speed*speed*(ctrl.betaLead*betaRate-recovery))/Math.max(plane.yawGain,1),-1,1);
        const aileron = (ctrl.rollGain*(desired[0]-p)-ctrl.rollDamping*dp-rollFree
            -plane.rudderRoll*rudder)/Math.max(plane.rollGain,1);
        const command = [aileron,pitchMoment/Math.max(plane.pitchAuthority(pitchMoment),1),rudder];
        this.output = command.map((v,i)=>approach(this.output[i],clamp(v,-1,1),ctrl.slew*dt));
        return this.output;
    }
}
