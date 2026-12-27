"""Offline co-simulation of DynamicPilot with the repo's JS free-flight model.

The snapshot (map_info/map_obj/state/indicators) is read once from the local 8111
endpoint at start.  The Python dynamic controller then drives simulator/flight.js
through simulator/dynamic_bridge.js.  No game input or vJoy device is used.
"""
import argparse
import json
import math
import subprocess
import time
from pathlib import Path
from types import SimpleNamespace

import requests

from tools.compass.terrain_data import load_grid
from tools.compass.runway_heights import runways

from .control import load_profiles
from .dynamic_flight import DynamicOptions, DynamicPilot, airfield_endpoints, ground_start_runway, terrain_elevation
from .telemetry import Sample

ROOT = Path(__file__).resolve().parents[2]
OUT_DIR = ROOT / 'flight_records' / 'sim'
DT = .05                    # control/telemetry frame (20 Hz)
PHYSICS_STEPS = 5           # 5 x 0.01 s per frame


def fetch_snapshot():
    session = requests.Session()
    session.trust_env = False
    result = {}
    for endpoint in ('map_info.json', 'map_obj.json', 'state', 'indicators'):
        response = session.get('http://127.0.0.1:8111/' + endpoint, timeout=2)
        response.raise_for_status()
        result[endpoint] = response.json()
    return result


def load_level(snapshot):
    world = ROOT / 'flight_records' / 'planner' / 'world.json'
    if world.exists():
        data = json.loads(world.read_text(encoding='utf8'))
        if data.get('bounds') == [snapshot['map_info.json'].get('map_min'), snapshot['map_info.json'].get('map_max')]:
            return data['level']
    return 'air_ladoga'


def snapshot_sample(snapshot, level_grid):
    info = snapshot['map_info.json']
    state = snapshot['state']
    indicators = snapshot['indicators']
    objects = snapshot['map_obj.json']
    low, high = tuple(info['map_min']), tuple(info['map_max'])
    player = next(o for o in objects if o.get('type') == 'aircraft' and o.get('icon') == 'Player')
    east = low[0] + player['x'] * (high[0] - low[0])
    north = high[1] - player['y'] * (high[1] - low[1])
    yaw = math.radians(indicators['compass'])
    pitch = math.radians(-indicators.get('aviahorizon_pitch', 0))
    roll = -math.radians(indicators.get('aviahorizon_roll', 0))
    return Sample(0.0, indicators['type'], yaw, pitch, roll,
                  state['IAS, km/h'], state['TAS, km/h'], state['H, m'], east, north,
                  (low, high, info.get('map_generation'), tuple(info.get('grid_zero', (0, 0)))),
                  state.get('radio_altitude', indicators.get('radio_altitude')),
                  state.get('gear, %'), state.get('flaps, %'), state.get('AoA, deg'),
                  state.get('AoS, deg'), state.get('Vy, m/s'),
                  tuple(state.get(k) for k in ('aileron, %', 'elevator, %', 'rudder, %')),
                  player.get('dx'), player.get('dy'), state.get('Ny'))


class SimJoystick:
    """Minimal vJoy/C1 surface for co-simulation; the harness advances held keys."""
    def __init__(self, harness, state):
        self.harness = harness
        self.throttle = float(state.get('throttle 1, %') or 0)
        self.throttle_dir = 0
        self.flap_target = float(state.get('flaps, %') or 0)
        self.gear_actual = float(state.get('gear, %', 100))
        self.gear_target = self.gear_actual
        self.engine_on = float(state.get('RPM 1') or 0) > 50
        self.rpm = float(state.get('RPM 1') or 2200)
        self.rpm2 = float(state.get('RPM 2') or self.rpm)
        self.axes = (0.0, 0.0, 0.0)
        self.events = []
        self.last_drop = None

    def event(self, name, detail=None):
        self.events.append(dict(time=round(self.harness.time, 3), event=name, detail=detail))

    def update_buttons(self):
        pass

    def throttle_up(self, *, hold=False):
        self.throttle_dir = 1

    def throttle_down(self, *, hold=False):
        self.throttle_dir = -1

    def throttle_stop(self):
        self.throttle_dir = 0

    def flaps_down(self, *, alternate=False):
        actual = float(self.harness.telemetry.get('flaps', 0) or 0)
        self.flap_target = 100.0 if actual >= 32 else 33.0
        self.event('flaps_down', self.flap_target)

    def flaps_up(self, *, alternate=False):
        actual = float(self.harness.telemetry.get('flaps', 0) or 0)
        self.flap_target = 0.0 if actual <= 34 else 33.0
        self.event('flaps_up', self.flap_target)

    def toggle_gear(self, *, alternate=False):
        self.gear_target = 0.0 if self.gear_target >= 50 else 100.0
        self.event('toggle_gear', self.gear_target)

    def toggle_engine(self):
        self.engine_on = not self.engine_on
        self.event('toggle_engine', self.engine_on)

    def toggle_bay(self, button=11):
        self.event('toggle_bay', button)

    def drop_bomb_series(self):
        if self.last_drop is not None and self.harness.time - self.last_drop < .10:
            return False
        self.last_drop = self.harness.time
        telemetry = self.harness.telemetry
        self.event('drop_bomb_series', dict(
            east=round(telemetry['east'], 1), north=round(telemetry['north'], 1),
            height=round(telemetry['height'], 1), ias=round(telemetry['ias'], 1)))
        return True

    def send(self, values):
        applied = tuple((round(16384 + v * 16383) - 16384) / 16383 for v in values)
        self.axes = applied
        return applied

    def neutral(self):
        self.throttle_stop()
        self.axes = (0.0, 0.0, 0.0)

    def advance(self, dt):
        if self.throttle_dir > 0:
            self.throttle = min(100.0, self.throttle + 100.0 * dt)
        elif self.throttle_dir < 0:
            self.throttle = max(0.0, self.throttle - 100.0 * dt)
        if self.gear_actual != self.gear_target:
            delta = self.gear_target - self.gear_actual
            self.gear_actual += max(-25.0 * dt, min(25.0 * dt, delta))
        if self.engine_on:
            self.rpm = min(2220.0, self.rpm + 500.0 * dt)
            self.rpm2 = min(2154.0, self.rpm2 + 500.0 * dt)
        else:
            self.rpm = max(0.0, self.rpm - 500.0 * dt)
            self.rpm2 = max(0.0, self.rpm2 - 500.0 * dt)


class Harness:
    def __init__(self, snapshot, level, options, output, *, initial=None, grid=None):
        self.snapshot = snapshot
        self.info = snapshot['map_info.json']
        self.objects = snapshot['map_obj.json']
        self.initial_state = snapshot['state']
        self.initial_ind = snapshot['indicators']
        self.low, self.high = tuple(self.info['map_min']), tuple(self.info['map_max'])
        self.bounds = (self.low, self.high)
        self.grid = grid if initial is not None else load_grid(level)
        self.level = level
        self.options = options
        self.output = output
        self.captured_at = time.strftime('%Y-%m-%d %H:%M:%S')
        self.initial = initial or snapshot_sample(snapshot, self.grid)
        self.runway_surfaces = []
        for _, x, y, e, n in airfield_endpoints(self.initial, self.objects):
            h = runways.lookup(level, ((x+e)/2, (y+n)/2))
            if h is not None:
                length = math.hypot(e-x, n-y)
                self.runway_surfaces.append((x, y, (e-x)/length, (n-y)/length, length, h))
        ground0 = self.initial.height - (self.initial.agl if self.initial.agl is not None else 0)
        grid0 = terrain_elevation(self.grid, self.bounds, self.initial.east, self.initial.north)
        self.ground_offset = ground0 - grid0 if not self.runway_surfaces and grid0 is not None and self.initial.agl is not None else 0
        self.joystick = SimJoystick(self, self.initial_state)
        self.telemetry = None
        self.time = 0.0
        self.trace = []
        self.events = self.joystick.events
        self.phase_log = []
        self.last_phase = None
        self.rows = []
        self.last_ingested_at = None

    def true_ground(self, east, north):
        grid = terrain_elevation(self.grid, self.bounds, east, north)
        if grid is None:
            grid = terrain_elevation(self.grid, self.bounds, self.initial.east, self.initial.north) or 0
        for x, y, de, dn, length, h in self.runway_surfaces:
            along = (east-x)*de + (north-y)*dn
            cross = abs((east-x)*dn - (north-y)*de)
            # Include the apron and blend back into the unmodified terrain.
            edge = max(-along-500, along-length-500, cross-50, 0)
            if edge < 150:
                return h + (grid-h)*edge/150
        return grid + self.ground_offset

    def raw_state(self, telemetry):
        j = self.joystick
        alpha = math.degrees(telemetry['alpha'])
        beta_deg = -math.degrees(telemetry['beta'])
        controls = telemetry['controls']
        velocity = telemetry['velocity']
        return {
            'throttle 1, %': j.throttle, 'throttle 2, %': j.throttle,
            'RPM 1': j.rpm if j.engine_on else 0, 'RPM 2': j.rpm2 if j.engine_on else 0,
            'gear, %': j.gear_actual, 'flaps, %': telemetry['flaps'],
            'IAS, km/h': telemetry['ias'], 'TAS, km/h': telemetry['tas'], 'H, m': telemetry['height'],
            'AoA, deg': alpha, 'AoS, deg': beta_deg, 'Vy, m/s': -velocity[2],
            'Ny': telemetry['load'],
            'aileron, %': controls[0] * 100, 'elevator, %': controls[1] * 100,
            'rudder, %': controls[2] * 100, 'Mfuel, kg': 3762,
            'valid': True,
        }

    def sample(self, telemetry):
        state = self.raw_state(telemetry)
        j = self.joystick
        ground = self.true_ground(telemetry['east'], telemetry['north'])
        agl = telemetry['height'] - ground
        speed = math.hypot(telemetry['velocity'][0], telemetry['velocity'][1])
        if speed > 1:
            dx = telemetry['velocity'][1] / (self.high[0] - self.low[0])
            dy = -telemetry['velocity'][0] / (self.high[1] - self.low[1])
        else:
            dx, dy = math.sin(telemetry['yaw']) * .001, -math.cos(telemetry['yaw']) * .001
        return Sample(
            telemetry['time'], self.initial.model, telemetry['yaw'], telemetry['pitch'], telemetry['roll'],
            telemetry['ias'], telemetry['tas'], telemetry['height'], telemetry['east'], telemetry['north'],
            (self.low, self.high, self.info.get('map_generation'), tuple(self.info.get('grid_zero', (0, 0)))),
            agl,
            j.gear_actual, telemetry['flaps'], math.degrees(telemetry['alpha']),
            -math.degrees(telemetry['beta']), -telemetry['velocity'][2],
            (telemetry['controls'][0] * 100, telemetry['controls'][1] * 100, telemetry['controls'][2] * 100),
            dx, dy, telemetry['load'], telemetry['time'],
        ), state

    def node_call(self, message):
        self.proc.stdin.write(json.dumps(message, separators=(',', ':')) + '\n')
        self.proc.stdin.flush()
        line = self.proc.stdout.readline()
        if not line:
            error = self.proc.stderr.read()
            raise RuntimeError('simulator bridge closed: ' + error)
        reply = json.loads(line)
        if not reply.get('ok'):
            raise RuntimeError(reply.get('error'))
        return reply

    def step_physics(self, input_axes, throttle, flap_target, brake=False):
        g = self.true_ground(self.telemetry['east'], self.telemetry['north'])
        gear_down = self.joystick.gear_actual >= 50
        flap_drag = .12 * max(0.0, min(100.0, self.telemetry.get('flaps', 0))) / 100
        extra_drag = (.06 if gear_down else 0.0) + flap_drag
        self.telemetry = self.node_call(dict(
            cmd='step', input=list(input_axes), throttle=throttle, flapTarget=flap_target,
            groundHeight=g, brake=brake, extraDrag=extra_drag, steps=PHYSICS_STEPS))
        self.time = self.telemetry['time']
        return self.telemetry

    def record(self, sample, telemetry, controller, simjoystick, output):
        target = controller.bomb_target
        arrival = controller.arrival
        row = dict(
            t=telemetry['time'], east=telemetry['east'], north=telemetry['north'], height=telemetry['height'],
            agl=sample.agl, ias=telemetry['ias'], tas=telemetry['tas'],
            yaw=telemetry['yaw'], pitch=telemetry['pitch'], roll=telemetry['roll'],
            alpha=math.degrees(telemetry['alpha']), beta=-math.degrees(telemetry['beta']),
            phase=controller.phase, note=controller.note,
            throttle=simjoystick.throttle, gear=simjoystick.gear_actual, flaps=telemetry['flaps'],
            ground=bool(telemetry['ground']), crashed=bool(telemetry['crashed']),
            ax=output[0], ay=output[1], az=output[2],
            target=[target.east, target.north] if target is not None else None,
            bomb_run=bool(controller.bomb_run), drops=controller.drops,
            arrival=[arrival.runway.east, arrival.runway.north, arrival.runway.heading,
                     arrival.runway.length, arrival.join_east, arrival.join_north,
                     arrival.join_altitude, arrival.reverse] if arrival is not None else None,
            landing=[controller.landing_touchdown, controller.landing_left],
        )
        self.trace.append(row)
        if controller.phase != self.last_phase:
            self.last_phase = controller.phase
            self.phase_log.append(dict(time=round(telemetry['time'], 3), phase=controller.phase, note=controller.note))

    def open_bridge(self):
        bridge = ROOT / 'simulator' / 'dynamic_bridge.js'
        return subprocess.Popen(
            ['node', str(bridge)], stdin=subprocess.PIPE, stdout=subprocess.PIPE,
            stderr=subprocess.PIPE, text=True, encoding='utf-8', bufsize=1,
            creationflags=getattr(subprocess, 'CREATE_NO_WINDOW', 0))

    def run(self, max_seconds=1200.0, *, pilot_factory=DynamicPilot):
        self.proc = self.open_bridge()
        try:
            init = self.initial
            g0 = self.true_ground(init.east, init.north)
            self.telemetry = self.node_call(dict(
                cmd='init', north=init.north, east=init.east, height=init.height,
                groundHeight=g0, ground=True, yaw=init.yaw, pitch=0.0, roll=0.0,
                ias=init.ias, tas=init.tas, throttle=self.joystick.throttle,
                flaps=init.flaps or 0, model=init.model))
            self.time = self.telemetry['time']

            profiles = load_profiles(Path(__file__).with_name('profiles.json'))
            c = pilot_factory(profiles, unrestricted=True)
            c.options = self.options
            c.grid = self.grid
            c.bounds = self.bounds
            c.map_level = self.level
            c.joy = self.joystick
            raw = SimpleNamespace(objects=self.objects, state={}, indicators=self.initial_ind,
                                  map_info=self.info, objects_at=None, state_at=None)
            c.raw = raw

            def ingest(telemetry):
                sample, state = self.sample(telemetry)
                raw.state = state
                c.raw = raw
                c.ingest(sample, sample.at)
                self.last_ingested_at = sample.at
                return sample

            sample = ingest(self.telemetry)
            for _ in range(5):
                self.step_physics((0, 0, 0), self.joystick.throttle, self.joystick.flap_target, False)
                sample = ingest(self.telemetry)
            if c.reason != '就绪':
                raise RuntimeError(f'controller did not become ready: {c.reason}')
            strip = ground_start_runway(sample, self.objects)
            if strip is None:
                raise RuntimeError('current 8111 snapshot is not stationary/aligned on a friendly runway')
            c.strip = strip
            if not c.engage(sample.at):
                raise RuntimeError('engage failed: ' + c.reason)
            c.begin_ground(self.joystick)

            # initial idle frames already advanced time
            self.trace = []
            self.phase_log = []
            self.last_phase = None
            control = list(self.joystick.axes)
            landed_frames = 0
            reason = 'timeout'
            while self.time < max_seconds:
                if self.last_ingested_at == self.telemetry['time']:
                    sample, _ = self.sample(self.telemetry)
                else:
                    sample = ingest(self.telemetry)
                if not c.engaged:
                    reason = 'released: ' + str(c.reason)
                    break
                output = c.step()
                if output is not None:
                    control = c.joy.send(output)
                    c.feedback(control)
                self.joystick.advance(DT)
                # Save the decision-time state next to the trace for easy plotting.
                row_sample = sample
                telemetry_before = self.telemetry
                self.record(row_sample, telemetry_before, c, self.joystick, control)
                self.step_physics(control, self.joystick.throttle, self.joystick.flap_target,
                                  brake=self.joystick.throttle_dir < 0)
                if self.telemetry['crashed']:
                    reason = 'crashed'
                    break
                if c.phase == '停稳':
                    # Keep holding the brake long enough to include the first respawn check pause.
                    landed_frames += 1
                    if landed_frames >= int(10.5 / DT):
                        reason = 'stopped; held brake through one respawn check interval'
                        break
                else:
                    landed_frames = 0
            if self.time >= max_seconds and reason == 'timeout':
                reason = 'timeout'
            self.result = dict(
                captured_at=self.captured_at,
                reason=reason, duration=self.time, level=self.level, model=self.initial.model,
                options=vars(self.options), groundOffset=self.ground_offset,
                snapshot=self.snapshot, trace=self.trace, events=self.events, phases=self.phase_log,
                final_phase=c.phase, final_note=c.note,
            )
            self.output.parent.mkdir(parents=True, exist_ok=True)
            self.output.write_text(json.dumps(self.result, ensure_ascii=False, allow_nan=False), encoding='utf8')
            return self.result
        finally:
            try:
                self.proc.stdin.close()
            except Exception:
                pass
            try:
                self.proc.terminate()
                self.proc.wait(timeout=3)
            except Exception:
                self.proc.kill()


def main(argv=None):
    parser = argparse.ArgumentParser(description='Co-simulate DynamicPilot with the JS free-flight model')
    parser.add_argument('--seconds', type=float, default=1200)
    parser.add_argument('--output', type=Path, default=OUT_DIR / 'dynamic-sim.json')
    args = parser.parse_args(argv)
    snapshot = fetch_snapshot()
    level = load_level(snapshot)
    options = DynamicOptions()
    result = Harness(snapshot, level, options, args.output).run(args.seconds)
    print(f"simulated {result['duration']:.1f}s, {len(result['trace'])} frames, reason={result['reason']}")
    print('phases:')
    for entry in result['phases']:
        print(' ', entry)
    print('events:', result['events'])
    print('saved', args.output)
    return result


if __name__ == '__main__':
    main()
