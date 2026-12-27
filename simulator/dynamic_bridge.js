// Headless JSON-lines bridge: runs simulator/flight.js physics for the Python
// dynamic-flight controller. 20 Hz control frames, 100 Hz physics (5 substeps).
// Read-only helper for tests; it does not touch the live game or vJoy.
const fs = require('node:fs');
const path = require('node:path');
const vm = require('node:vm');
const readline = require('node:readline');

const context = vm.createContext({});
for (const name of ['../aircraft/il28', '../aircraft/p47d30', 'flight', 'airframe', 'assist']) {
    const file = path.join(__dirname, name + '.js');
    vm.runInContext(fs.readFileSync(file, 'utf8'), context, {filename: file});
}
const {Jet, flapEffects, step, integrate, rad} = vm.runInContext('({Jet,flapEffects,step,integrate,rad})', context);
const models = vm.runInContext('({IL28,P47D30})', context);

let jet = null;

function init(msg) {
    const model = msg.model === 'p-47d_30_china' ? models.P47D30 : models.IL28;
    const ias = msg.ias ?? 0;
    jet = new Jet(0, ias, msg.flaps ?? 0, model);
    jet.onContact = sink => { if (jet.contactSink === undefined) jet.contactSink = sink; };
    jet.north = msg.north ?? 0;
    jet.east = msg.east ?? 0;
    jet.height = msg.height ?? 0;
    jet.groundHeight = msg.groundHeight ?? 0;
    jet.ground = msg.ground !== false;
    jet.q = [0, 0, 0, 1];
    for (const [angle, axis] of [[msg.yaw ?? 0, 2], [msg.pitch ?? 0, 1], [msg.roll ?? 0, 0]]) {
        const rotation = [0, 0, 0];
        rotation[axis] = angle / rad;
        jet.q = integrate(jet.q, rotation, 1);
    }
    const speed = (msg.tas ?? ias) / 3.6;
    const vy = msg.vy ?? 0, track = msg.track ?? msg.yaw ?? 0;
    const horizontal = Math.sqrt(Math.max(0, speed*speed - vy*vy));
    jet.velocity = [Math.cos(track)*horizontal, Math.sin(track)*horizontal, -vy];
    jet.rates = msg.rates ?? [0, 0, 0];
    jet.controls = msg.controls ?? [0, 0, 0];
    jet.throttle = (msg.throttle ?? 0) / 100;
    jet.flaps = jet.flapTarget = msg.flaps ?? 0;
    jet.flap = flapEffects(jet.flaps, model);
    jet.pending = model.delaySeconds.map((t,i) => Array(Math.round(t / step)).fill(msg.axes?.[i] ?? 0));
    jet.crashed = false;
    jet.measure();
    return telemetry();
}

function telemetry() {
    return {
        ok: true,
        time: jet.time, north: jet.north, east: jet.east, height: jet.height,
        ias: jet.ias, tas: jet.speed * 3.6,
        yaw: jet.yaw, pitch: jet.pitch, roll: jet.roll,
        alpha: jet.alpha, beta: jet.beta, rates: jet.rates, controls: jet.controls,
        load: jet.load, flaps: jet.flaps, ground: jet.ground, crashed: jet.crashed,
        velocity: jet.velocity,
        contactSink: jet.contactSink,
    };
}

function advance(msg) {
    if (!jet) throw new Error('bridge not initialized');
    const input = (msg.input || [0, 0, 0]).map(Number);
    jet.throttle = Math.max(0, Math.min(1.1, (msg.throttle ?? 0) / 100));
    jet.brake = Boolean(msg.brake);
    if (msg.extraDrag !== undefined) jet.extraDrag = Number(msg.extraDrag);
    if (msg.flapTarget !== undefined) jet.flapTarget = Number(msg.flapTarget);
    if (msg.groundHeight !== undefined) jet.groundHeight = Number(msg.groundHeight);
    const steps = msg.steps ?? 5;
    jet.contactSink = undefined;
    for (let i = 0; i < steps && !jet.crashed; i++) {
        // While wheels are on the ground the simulated airframe follows the
        // supplied ground elevation (the browser demo uses a flat ground at 0).
        if (jet.ground) jet.height = jet.groundHeight;
        jet.advance(input);
    }
    return telemetry();
}

const lines = readline.createInterface({input: process.stdin, crlfDelay: Infinity});
lines.on('line', line => {
    if (!line.trim()) return;
    try {
        const msg = JSON.parse(line);
        const reply = msg.cmd === 'init' ? init(msg) : msg.cmd === 'step' ? advance(msg) : {ok: false, error: 'unknown command'};
        process.stdout.write(JSON.stringify(reply) + '\n');
    } catch (error) {
        process.stdout.write(JSON.stringify({ok: false, error: error.stack || String(error)}) + '\n');
    }
});
