// Run with node simulator/test-flight.js
const assert = require('node:assert/strict');
const fs = require('node:fs');
const vm = require('node:vm');
const context = vm.createContext({});
for (const name of ['../aircraft/il28','../aircraft/p47d30','flight','airframe','assist']) {
    vm.runInContext(fs.readFileSync(__dirname+'/'+name+'.js','utf8'),context);
}
const {Jet,TurnAssist,rad,step,dot,integrate} = vm.runInContext('({Jet,TurnAssist,rad,step,dot,integrate})',context);
const p47 = vm.runInContext('P47D30',context);

for (const speed of [200,500,800]) {
    const jet = new Jet(1500,speed);
    for (let tick=1; tick<=800; tick++) {
        const before = jet.controls;
        jet.moveSurfaces(Array(3).fill(tick<=400 ? 1 : -1));
        jet.controls.forEach((value,i)=>{
            const rate = [2.93,2.30,1.53][i];
            assert.ok(Math.abs(value-before[i])<=rate*step+1e-10);
            if (tick<=5) assert.equal(value,0);
            if (tick===6 && speed<=500) assert.ok(Math.abs(value-rate*step)<1e-10);
            if (tick===400 || tick===800) {
                const full = speed<=500 ? 1 : [.39,.54,.57][i];
                assert.ok(Math.abs(value-(tick===400 ? full : -full))<.01);
            }
        });
    }
}

const slow = new Jet(1200,260);
slow.flapTarget = 33;
for (let i=0;i<100;i++) slow.advance([0,0,0]);
assert.ok(slow.flaps>0 && slow.flaps<20);
for (let i=0;i<300;i++) slow.advance([0,0,0]);
assert.equal(slow.flaps,33);
assert.equal(slow.flap.lift,.84);

// 20 Hz controller and filtered rates, as in the game telemetry.
function sampledControl(j) {
    const assist = new TurnAssist(j);
    let rates = [0,0,0], cmd = rates;
    return n=>{
        if (n%5===0) {
            const frame = Object.create(j);
            frame.rates = rates = rates.map((x,i)=>x+.426*(j.rates[i]-x));
            frame.updateMoments();
            cmd = assist.control(frame,.05);
        }
        j.advance(cmd);
        return cmd;
    };
}

for (const yaw of [-60,60]) {
    const j = new Jet(1500,350,0,p47);
    const assist = new TurnAssist(j);
    assist.target = [Math.cos(yaw*rad),Math.sin(yaw*rad),0];
    for (let i=0;i<1200;i++) j.advance(assist.control(j,step));
    assert.ok(!j.crashed && dot(assist.target,j.body[0])>Math.cos(rad));
    assert.equal(new Jet(1500,350).model.model,'il_28_china');
}

for (const [speed,flaps] of [[210,100],[260,33],[300,20],[350,0]]) {
    const j = new Jet(1200,speed,flaps), advance = sampledControl(j);
    j.q = integrate(j.q,[25,0,0],1);
    j.measure();
    for (let n=0;n<800;n++) {
        advance(n);
        assert.ok(j.roll > -7*rad);
        if (n>600) assert.ok(Math.abs(j.roll)<2*rad);
    }
}

// Hold IAS so full thrust cannot accelerate out of the oscillation in quick-turn-05.
for (const speed of [185,200,215,230]) {
    const j = new Jet(1500,speed,100), advance = sampledControl(j);
    for (let n=0;n<2200;n++) {
        if (n===200) j.q = integrate(j.q,[3,0,-2],1);
        j.velocity = j.velocity.map(x=>x*speed/j.ias);
        j.measure();
        const [aileron,,rudder] = advance(n);
        if (n>1700) {
            assert.ok(Math.abs(j.roll)<.5*rad);
            assert.ok(Math.abs(aileron)<.03 && Math.abs(rudder)<.03);
        }
    }
}

for (const [speed,bank,yaw] of [[335,0,30],[500,0,-90],[400,90,0],[400,-90,0],[400,180,0]]) {
    const j = new Jet(1800,speed);
    j.q = [Math.sin(bank*rad/2),0,0,Math.cos(bank*rad/2)];
    j.measure();
    const assist = new TurnAssist(j);
    assist.target = [Math.cos(yaw*rad),Math.sin(yaw*rad),0];
    for (let n=0;n<1500;n++) {
        j.advance(assist.control(j,step));
        assert.ok(!j.crashed && Math.abs(j.beta)<10*rad);
        if (n>1300) assert.ok(dot(assist.target,j.body[0])>Math.cos(rad));
    }
}
