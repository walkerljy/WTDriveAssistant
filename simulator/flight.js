// World axes: north, east, down. Speeds in m/s, body rates in degrees/s.
const rad = Math.PI / 180;
const clamp = (x,lo,hi) => Math.max(lo,Math.min(x,hi));
const step = .01;
const gravity = 9.81;
function approach(value,target,amount) {
    return value + clamp(target-value,-amount,amount);
}
function blend(x,lo,hi) {
    const t = clamp((Math.abs(x)-lo)/(hi-lo),0,1);
    return t*t*(3-2*t);
}

function flapEffects(pct,model) {
    const nodes = model.flaps;
    const i = nodes.findIndex(node=>node.pct>=pct);
    if (i===0) return nodes[0];
    const a = nodes[i-1], b = nodes[i], t = (pct-a.pct)/(b.pct-a.pct);
    return {lift:a.lift+t*(b.lift-a.lift), shiftDeg:a.shiftDeg+t*(b.shiftDeg-a.shiftDeg),
            elevator:a.elevator+t*(b.elevator-a.elevator)};
}

class Jet {
    constructor(height,ias,flaps=0,model=IL28) {
        this.model = model;
        this.north = this.east = this.time = 0;
        this.height = height;
        this.ground = height === 0;
        this.velocity = [ias/3.6*Math.exp(height/18000),0,0];
        const pitch = this.ground ? 0 : .7*rad;
        this.q = [0,Math.sin(pitch/2),0,Math.cos(pitch/2)];
        this.rates = [0,0,0];
        this.controls = [0,0,0];
        this.throttle = 1;
        this.brake = false;
        this.extraDrag = 0;
        this.groundHeight = 0;
        this.flaps = this.flapTarget = flaps;
        this.flap = flapEffects(flaps,model);
        this.pending = this.model.delaySeconds.map(t=>Array(Math.round(t/step)).fill(0));
        this.crashed = false;
        this.load = 1;
        this.measure();
    }

    measure() {
        this.rotation = matrix(this.q);
        const [yaw,pitch,roll] = angles(this.rotation);
        this.yaw = yaw;
        this.pitch = pitch;
        this.roll = roll;
        this.speed = Math.hypot(...this.velocity);
        this.ias = this.speed*3.6*Math.exp(-this.height/18000);
        this.body = [0,1,2].map(i=>this.rotation.map(row=>row[i]));
        const [u,v,w] = this.body.map(axis=>dot(axis,this.velocity));
        this.alpha = Math.atan2(w,u);
        this.beta = Math.atan2(v,Math.hypot(u,w));
        this.stall = clamp((Math.abs(this.alpha/rad)-this.model.lift.stallDeg)/this.model.lift.stallWidthDeg,0,1);
        this.updateMoments();
    }

    // Angular acceleration = free response + control effectiveness * input.
    // Both the integrator and the mouse controller use the same derivatives.
    updateMoments() {
        const [p,q,r] = this.rates;
        const {roll,pitch,yaw,side} = this.model;
        const boost = 1+roll.lowSpeedBoost*(1-blend(this.ias,...roll.lowSpeedRangeKmh));
        const speed = this.ias/this.model.referenceKmh;
        const pressure = speed*speed;
        const alpha = this.alpha/rad, beta = this.slip = clamp(this.beta/rad,-side.limitDeg,side.limitDeg);
        // Same fit as flight_v2.quick_turn.pitch_command.
        const scale = clamp(speed,pitch.scaleMin,pitch.scaleMax)**pitch.exponent;
        this.pitchGain = pressure*scale;
        this.freeAcceleration = [
            (roll.bias+roll.beta*beta)*pressure + speed*(roll.rollRate*boost*p+roll.yawRate*r) + roll.pq*p*q*rad,
            pitch.bias*pressure + pitch.alpha*this.pitchGain*(clamp(alpha,-pitch.limitDeg,pitch.limitDeg)-this.flap.shiftDeg)
                + pitch.pitchRate*scale*speed*q + pitch.pr*p*r*rad,
            (yaw.bias+yaw.beta*beta)*pressure + speed*(yaw.rollRate*p+yaw.yawRate*r) + yaw.pq*p*q*rad
        ];
        this.rollGain = roll.aileron*pressure*boost*(1-roll.stallLoss*this.stall);
        this.rudderRoll = roll.rudder*pressure;
        this.yawGain = yaw.rudder*pressure;
        // Net lateral load in g, including the fin/rudder reaction.
        this.side = pressure*(side.bias+side.beta*beta+side.rudder*this.controls[2])+side.yawRate*speed*r;
        this.acceleration = [
            this.freeAcceleration[0]+this.rollGain*this.controls[0]+this.rudderRoll*this.controls[2],
            this.freeAcceleration[1]+this.pitchAuthority(this.controls[1])*this.controls[1],
            this.freeAcceleration[2]+this.yawGain*this.controls[2]
        ];
    }

    pitchAuthority(value) {
        return ((value<0 ? this.model.pitch.push : this.model.pitch.pull)+this.flap.elevator)*this.pitchGain;
    }

    moveSurfaces(input) {
        this.controls = this.controls.map((v,i)=>{
            const queue = this.pending[i];
            queue.push(input[i]);
            const onset = this.model.authorityStartKmh[i];
            const scale = this.ias>onset ? (onset/this.ias)**this.model.authorityExponent[i] : 1;
            const target = queue.shift()*scale;
            const change = (target-v)*(1-Math.exp(-step/this.model.travelSeconds[i]));
            const limit = step*this.model.maxTravelPerSecond[i]*scale;
            return v+clamp(change,-limit,limit);
        });
    }

    advance(input) {
        if(this.crashed) return;
        this.time += step;
        if (this.flaps!==this.flapTarget) {
            this.flaps = approach(this.flaps,this.flapTarget,this.model.flapPctPerSecond*step);
            this.flap = flapEffects(this.flaps,this.model);
        }
        this.moveSurfaces(input);
        this.updateMoments();
        const [forward,right,down] = this.body;
        const speedRatio = this.ias/this.model.referenceKmh;
        const {lift:L,drag:D,thrust:T} = this.model;
        const pressure = (this.ias/L.referenceKmh)**2;
        const alpha = this.alpha/rad;
        const stall = this.stall;
        // Clean-flight fit: Ny / (IAS in m/s / 100)^2 vs AoA in degrees.
        // Blend out the linear lift law beyond the measured range.
        const lowSpeedLift = L.lowSpeedBonus*clamp((L.fadeEndKmh-this.ias)/L.fadeWidthKmh,0,1);
        const liftFactor = (L.base+lowSpeedLift+this.flap.lift+L.alpha*clamp(alpha,L.minDeg,L.maxDeg))*(1-L.stallLoss*stall);
        const lift = pressure*liftFactor;
        const drag = pressure*(D.base+D.induced*liftFactor**2
            +D.alpha*Math.sin(this.alpha)**2+D.beta*Math.sin(this.beta)**2+D.stall*stall+this.extraDrag);
        const side = this.side;
        // Fixed full throttle, approximate thrust divided by mass.
        const thrust = T.acceleration*Math.exp(-this.height/T.heightScaleM)*(1-T.speedLoss*Math.min(1,speedRatio))*this.throttle;
        const ca = Math.cos(this.alpha), sa = Math.sin(this.alpha);
        const cb = Math.cos(this.beta), sb = Math.sin(this.beta);
        this.load = lift*ca+drag*sa*cb+side*sa*sb;
        for(let i=0;i<3;i++) {
            const along = this.velocity[i]/Math.max(.01,this.speed);
            const up = forward[i]*sa-down[i]*ca;
            const lateral = right[i]*cb-(forward[i]*ca+down[i]*sa)*sb;
            const acceleration = gravity*((i===2?1:0)+lift*up+side*lateral-drag*along)
                +thrust*forward[i];
            this.velocity[i] += step*acceleration;
        }

        this.rates = this.rates.map((rate,i)=>
            rate+step*this.acceleration[i]);
        if(this.ground) {
            this.rates[0] = 0;
            this.rates[1] = clamp(this.rates[1],-this.pitch/rad/step,(this.model.rotation.pitchDeg-this.pitch/rad)/step);
            this.rates[2] = this.controls[2]*Math.min(12,this.speed*.4);
            const speed = Math.max(0,Math.hypot(...this.velocity.slice(0,2))-(this.brake?3.5:.22)*step);
            this.velocity[0] = speed*Math.cos(this.yaw);
            this.velocity[1] = speed*Math.sin(this.yaw);
            if(this.velocity[2]<0) this.ground=false;
            else {
                this.velocity[2]=0;
                this.load=1;
            }
        }
        this.q = integrate(this.q,this.rates,step);
        const length = Math.hypot(...this.q);
        this.q = this.q.map(v=>v/length);
        this.north += step*this.velocity[0];
        this.east += step*this.velocity[1];
        this.height -= step*this.velocity[2];
        if(this.height<this.groundHeight) {
            if (this.onContact) this.onContact(this.velocity[2]);
            this.height=this.groundHeight;
            this.crashed = this.velocity[2]>5 || Math.abs(this.roll)>10*rad ||
                this.pitch < -4*rad || this.pitch > 15*rad;
            this.ground=true;
            this.velocity[2]=0;
            this.q=[0,0,Math.sin(this.yaw/2),Math.cos(this.yaw/2)];
            this.rates=[0,0,0];
        }
        this.measure();
    }
}
