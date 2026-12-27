// node simulator/check-p47.js — compare fixed-target capture without editing the shared profile.
const fs = require('node:fs');
const vm = require('node:vm');
const context = vm.createContext({});
for (const file of ['../aircraft/il28','../aircraft/p47d30','flight','airframe','assist'])
    vm.runInContext(fs.readFileSync(__dirname+'/'+file+'.js','utf8'),context);
const {Jet,TurnAssist,rad,integrate,P47D30} = vm.runInContext('({Jet,TurnAssist,rad,integrate,P47D30})',context);

function capture(model, speed, turn=0) {
    const jet = new Jet(1500, speed, speed===210 ? 100 : 0, model);
    const assist = new TurnAssist(jet);
    let rates = [0,0,0], command = rates, previous = rates;
    let peak = 0, bank = 0, saturation = 0;
    for (let i=0; i<2200; i++) {
        if (i===200) {
            if (turn) assist.target = [Math.cos(turn*rad), Math.sin(turn*rad), 0];
            else jet.q = integrate(jet.q,[3,0,-2],1);
        }
        jet.velocity = jet.velocity.map(x=>x*speed/jet.ias);
        jet.measure();
        if (i%5===0) {
            // Approximate the rate from successive attitudes by averaging interval endpoints.
            const frame = Object.create(jet);
            rates = rates.map((x,k)=>x+(1-Math.exp(-.05/.09))*((jet.rates[k]+previous[k])/2-x));
            previous = jet.rates.slice();
            frame.rates = rates;
            frame.updateMoments();
            command = assist.control(frame,.05);
        }
        jet.advance(command);
        if (jet.crashed) throw new Error('Flight ended early');
        if (i>=1700) {
            peak = Math.max(peak, Math.abs(jet.yaw/rad-turn));
            bank = Math.max(bank, Math.abs(jet.roll/rad));
            if (Math.abs(command[2])>.95) saturation++;
        }
    }
    return [peak,bank,saturation/5].map(v=>v.toFixed(3)).join('/');
}

console.log('Final 5s: peak heading error deg / peak bank deg / rudder command >95% time %');
for (const mode of ['original','rudder only','measured response','installed']) {
    const m = structuredClone(P47D30);
    if (mode!=='installed') m.control.yawDamping = .24;
    if (mode==='original' || mode==='rudder only') {
        m.travelSeconds = [.12,.18,mode==='original' ? .15 : .444];
        m.delaySeconds = [.05,.05,.05];
    }
    for (const speed of [210,260,300,350,450]) console.log(mode,speed,capture(m,speed));
    for (const turn of [-60,60]) console.log(mode,'350 turn',turn,capture(m,350,turn));
}

// Drive the simulated aircraft with recorded sight, airspeed and sampling times.
// Start above terrain to isolate the airborne response from ground contact.
function approachReplay(rows, model) {
    const first = rows[0];
    const j = new Jet(1200,first.ias_kmh,first.flaps_pct,model);
    const axes = ['yaw','pitch','roll'];
    axes.forEach((axis,k)=>{
        const rotation = [0,0,0];
        rotation[2-k] = first[axis+'_rad']/rad;
        j.q = integrate(j.q,rotation,1);
    });
    j.measure();
    const a=first.aoa_deg*rad, b=-first.aos_deg*rad;
    const v=[Math.cos(a)*Math.cos(b),Math.sin(b),Math.sin(a)*Math.cos(b)];
    j.velocity=j.velocity.map((_,i)=>j.speed*v.reduce((sum,x,k)=>sum+x*j.body[k][i],0));
    j.rates=['p','q','r'].map(k=>first[k+'_rad_s']/rad);
    j.controls=['aileron','elevator','rudder'].map(k=>first[k+'_pct']/100);
    j.load=first.ny_g;
    j.measure();
    const assist=new TurnAssist(j);
    let filtered=j.rates.slice(), previous=filtered, cmd=['roll','pitch','yaw'].map(k=>first[k+'_sent']);
    j.pending.forEach((queue,i)=>queue.fill(cmd[i]));
    assist.output=cmd.slice();
    let sum=0, rate=0, sat=0, count=0, tick=0;
    for (const row of rows) {
        const end=Math.round((row.receive_s-first.receive_s)*100);
        const dt=(end-tick)/100;
        if (!dt) continue;
        while(tick<end) {
            j.velocity=j.velocity.map(x=>x*row.ias_kmh/j.ias);
            j.measure();
            j.advance(cmd);
            tick++;
        }
        const frame=Object.create(j);
        filtered=filtered.map((x,k)=>x+(1-Math.exp(-dt/.09))*((previous[k]+j.rates[k])/2-x));
        previous=j.rates.slice();
        frame.rates=filtered;
        frame.updateMoments();
        assist.target=[row.target_n,row.target_e,row.target_down];
        cmd=assist.control(frame,dt);
        sum+=((Math.asin(-row.target_down)-j.pitch)/rad)**2;
        rate+=filtered[1]**2;
        sat+=Number(Math.abs(cmd[1])>.95);
        count++;
    }
    return [Math.sqrt(sum/count),Math.sqrt(rate/count),sat*100/count].map(x=>x.toFixed(3));
}

if (process.argv[2]) {
    const [header,...lines]=fs.readFileSync(process.argv[2],'utf8').trim().split(/\r?\n/);
    const keys=header.split(',');
    const records=lines.map(line=>Object.fromEntries(line.split(',').map((x,i)=>[keys[i],Number(x)])));
    const rows=records.filter(r=>r.receive_s-records[0].receive_s>=116 && r.receive_s-records[0].receive_s<=125);
    if (rows.length<100 || rows.some(r=>r.flaps_pct!==100 || r.gear_pct!==100))
        throw new Error('Expected the 116–125 s approach from p47-damping-7644-27910.csv');
    console.log('Approach: preview fraction, pitch error RMS (deg), pitch rate RMS (deg/s), saturation %');
    for(const preview of [0,P47D30.slowResponse.flapPitchPreview]) {
        const m=structuredClone(P47D30);
        m.slowResponse.flapPitchPreview=preview;
        console.log(preview,...approachReplay(rows,m));
    }
}

