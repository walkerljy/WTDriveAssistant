"""Offline JS-flight co-simulation of a planned adaptive route.

Uses the existing simulator/dynamic_bridge.js (the same physics as the project
free-flight simulator) and the lab PathPilot path follower.  No live 8111,
game process or vJoy is touched.
"""
import json
import math
import subprocess
import sys
import time
from pathlib import Path
from types import SimpleNamespace

ROOT = Path(__file__).resolve().parents[3]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from src.flight_v2.autopilot import Runway
from src.flight_v2.control import load_profiles
from src.flight_v2.telemetry import Sample
from .path_pilot import PathPilot

DT = .05
PHYSICS_STEPS = 5
MODEL = 'il_28_china'


class SimJoystick:
    """Minimal vJoy-like state for the co-simulation (same conventions as
    src/flight_v2/sim_dynamic.SimJoystick)."""
    def __init__(self, harness, state):
        self.harness = harness
        self.throttle = float(state.get('throttle 1, %') or 0)
        self.throttle_dir = 0
        self.flap_target = float(state.get('flaps, %') or 0)
        self.gear_actual = float(state.get('gear, %', 100))
        self.gear_target = self.gear_actual
        self.engine_on = float(state.get('RPM 1') or 0) > 50
        self.rpm = float(state.get('RPM 1') or 0)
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
        t = self.harness.telemetry
        self.event('drop_bomb_series', dict(east=round(t['east'], 1), north=round(t['north'], 1),
                                            height=round(t['height'], 1), ias=round(t['ias'], 1)))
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


class RouteHarness:
    def __init__(self, scenario, plan, terrain, output=None, *, pilot_factory=PathPilot):
        self.sc = scenario
        self.plan = plan
        self.terrain = terrain
        self.output = output
        self.pilot_factory = pilot_factory
        self.level = scenario['level']
        self.bounds = tuple(tuple(b) for b in scenario['bounds'])
        self.low, self.high = self.bounds
        self.captured_at = time.strftime('%Y-%m-%d %H:%M:%S')
        self.time = 0.0
        self.rows = []
        self.process = None
        self.telemetry = None
        self.last_ingested_at = None
        start = plan['points'][0]
        self.mode = plan['mode']
        # Start-state configuration: ground start = engine off, gear down;
        # air start = engine running, clean configuration.
        if self.mode == 'ground':
            st = dict(throttle=0.0, rpm=0.0, gear=100.0, flaps=0.0)
        else:
            init_cfg = plan.get('sim_initial', {})
            st = dict(throttle=float(init_cfg.get('throttle', 0.0)), rpm=2220.0,
                      gear=float(init_cfg.get('gear', 0.0)),
                      flaps=float(init_cfg.get('flaps', 0.0)))
        self._initial = st
        # Runway strips for accurate ground height during takeoff/landing.
        self.runways = []
        for af in scenario['airfields']:
            h = math.radians(af['heading_deg'])
            ce, cn = af['center']
            self.runways.append(dict(center=(ce, cn), sx=math.sin(h), sy=math.cos(h),
                                     length=af['length'], elevation=af['elevation']))

    def true_ground(self, east, north):
        grid = self.terrain.at(east, north)
        if grid is None:
            grid = self.terrain.at(self.low[0] + (self.high[0]-self.low[0])/2,
                                   self.low[1] + (self.high[1]-self.low[1])/2) or 0.0
        for rw in self.runways:
            de, dn = east - rw['center'][0], north - rw['center'][1]
            along = de * rw['sx'] + dn * rw['sy']
            cross = abs(de * rw['sy'] - dn * rw['sx'])
            edge = max(-along - rw['length']/2 - 300, along - rw['length']/2 - 300, cross - 80, 0)
            if edge < 300:
                return rw['elevation'] + (grid - rw['elevation']) * edge / 300
        return grid

    def _raw_and_sample(self, tel):
        joy = self.joy
        controls = tel['controls']
        state = {
            'throttle 1, %': joy.throttle, 'throttle 2, %': joy.throttle,
            'RPM 1': joy.rpm if joy.engine_on else 0.0, 'RPM 2': joy.rpm2 if joy.engine_on else 0.0,
            'gear, %': joy.gear_actual, 'flaps, %': tel['flaps'], 'IAS, km/h': tel['ias'],
            'TAS, km/h': tel['tas'], 'H, m': tel['height'], 'AoA, deg': math.degrees(tel['alpha']),
            'AoS, deg': -math.degrees(tel['beta']), 'Vy, m/s': -tel['velocity'][2],
            'Ny': tel['load'], 'aileron, %': controls[0]*100, 'elevator, %': controls[1]*100,
            'rudder, %': controls[2]*100, 'Mfuel, kg': 3762, 'valid': True,
        }
        ground = self.true_ground(tel['east'], tel['north'])
        agl = tel['height'] - ground
        speed = math.hypot(tel['velocity'][0], tel['velocity'][1])
        if speed > 1:
            dx = tel['velocity'][1] / (self.high[0] - self.low[0])
            dy = -tel['velocity'][0] / (self.high[1] - self.low[1])
        else:
            dx, dy = math.sin(tel['yaw']) * .001, -math.cos(tel['yaw']) * .001
        sample = Sample(
            at=tel['time'], model=MODEL, yaw=tel['yaw'], pitch=tel['pitch'], roll=tel['roll'],
            ias=tel['ias'], tas=tel['tas'], height=tel['height'], east=tel['east'], north=tel['north'],
            map_key=(self.low, self.high, 0, (0, 0)), agl=agl, gear=joy.gear_actual,
            flaps=tel['flaps'], aoa=math.degrees(tel['alpha']), aos=-math.degrees(tel['beta']),
            vy=-tel['velocity'][2],
            surfaces=(controls[0]*100, controls[1]*100, controls[2]*100),
            map_dx=dx, map_dy=dy, ny_g=tel['load'], state_at=tel['time'])
        return sample, state

    def node_call(self, msg):
        self.proc.stdin.write(json.dumps(msg, separators=(',', ':')) + '\n')
        self.proc.stdin.flush()
        line = self.proc.stdout.readline()
        if not line:
            raise RuntimeError('bridge closed: ' + (self.proc.stderr.read() if self.proc.stderr else ''))
        reply = json.loads(line)
        if not reply.get('ok'):
            raise RuntimeError(reply.get('error'))
        return reply

    def step_physics(self, axes, throttle, flap_target, brake=False):
        g = self.true_ground(self.telemetry['east'], self.telemetry['north'])
        gear_down = self.joy.gear_actual >= 50
        flap_drag = .12 * max(0.0, min(100.0, self.telemetry.get('flaps', 0) or 0)) / 100
        extra = (.06 if gear_down else 0.0) + flap_drag
        self.telemetry = self.node_call(dict(cmd='step', input=list(axes), throttle=throttle,
                                             flapTarget=flap_target, groundHeight=g,
                                             brake=bool(brake), extraDrag=extra, steps=PHYSICS_STEPS))
        self.time = self.telemetry['time']
        return self.telemetry

    def _open_bridge(self):
        return subprocess.Popen(['node', str(ROOT / 'simulator' / 'dynamic_bridge.js')],
                                stdin=subprocess.PIPE, stdout=subprocess.PIPE, stderr=subprocess.PIPE,
                                text=True, encoding='utf8', bufsize=1,
                                creationflags=getattr(subprocess, 'CREATE_NO_WINDOW', 0))

    def run(self, max_seconds=1200.0, *, stop_when=None):
        self.proc = self._open_bridge()
        try:
            start = self.plan['points'][0]
            first = self.plan['points'][0]
            g0 = self.true_ground(first['east'], first['north'])
            init_cfg = self.plan.get('sim_initial', {})
            if self.mode == 'ground':
                ias0 = tas0 = 0.0
            else:
                ias0 = first['speed_kmh']
                # flight.js defines IAS = speed*3.6*exp(-height/18000)
                tas0 = ias0 * math.exp(first['altitude'] / 18000.0)
            tel = self.node_call(dict(
                cmd='init', north=first['north'], east=first['east'], height=first['altitude'],
                groundHeight=g0, ground=(self.mode == 'ground'),
                yaw=math.radians(first['bearing_deg']),
                pitch=math.radians(float(init_cfg.get('pitch_deg', 0.0))),
                roll=0.0, vy=float(init_cfg.get('vy_m_s', 0.0)),
                ias=ias0, tas=tas0,
                throttle=self._initial['throttle'], flaps=self._initial['flaps'], model=MODEL))
            self.telemetry = tel
            self.time = tel['time']
            self.joy = SimJoystick(self, {
                'throttle 1, %': self._initial['throttle'], 'RPM 1': self._initial['rpm'],
                'RPM 2': self._initial['rpm'], 'gear, %': self._initial['gear'],
                'flaps, %': self._initial['flaps']})

            profiles = load_profiles(Path(__file__).resolve().parents[3] / 'src' / 'flight_v2' / 'profiles.json')
            control = self.pilot_factory(profiles, self.plan, unrestricted=True)
            control.scenario_airfields = self.sc['airfields']
            # strips
            take_af = next((a for a in self.sc['airfields'] if a['name'] == self.sc['ground_airfield']), self.sc['airfields'][0])
            th = math.radians(take_af['heading_deg'])
            te = take_af['center'][0] - math.sin(th) * take_af['length'] / 2
            tn = take_af['center'][1] - math.cos(th) * take_af['length'] / 2
            control.takeoff_strip = Runway(tn, te, th, take_af['length'], take_af['elevation'])
            land_af = next(a for a in self.sc['airfields'] if a['name'] == self.plan['landing']['airfield'])
            lh = math.radians(self.plan['landing']['heading_deg'])
            control.landing_strip = Runway(self.plan['landing']['threshold'][1],
                                           self.plan['landing']['threshold'][0], lh,
                                           land_af['length'], self.plan['landing']['airfield_elevation'])
            control.strip = control.takeoff_strip if self.mode == 'ground' else control.landing_strip
            control.joy = self.joy
            raw = SimpleNamespace(state={}, objects=[], indicators={}, map_info={})
            control.raw = raw

            def ingest(t):
                sample, state = self._raw_and_sample(t)
                raw.state = state
                control.raw = raw
                control.ingest(sample, sample.at)
                self.last_ingested_at = sample.at
                return sample

            sample = ingest(self.telemetry)
            for _ in range(5):
                self.step_physics((0, 0, 0), self.joy.throttle, self.joy.flap_target, False)
                sample = ingest(self.telemetry)
            if control.reason != '就绪':
                raise RuntimeError('controller did not become ready: ' + str(control.reason))
            if not control.engage(sample.at):
                raise RuntimeError('engage failed: ' + str(control.reason))
            if self.mode == 'ground':
                control.begin_ground(self.joy)
            else:
                control.begin_airborne(self.joy, sample)

            self.rows = []
            control_axes = list(self.joy.axes)
            stopped = 0
            reason = 'timeout'
            last_phase = None
            phases = []
            event_cursor = 0
            while self.time < max_seconds:
                if self.last_ingested_at == self.telemetry['time']:
                    sample, _ = self._raw_and_sample(self.telemetry)
                else:
                    sample = ingest(self.telemetry)
                if not control.engaged:
                    reason = 'released: ' + str(control.reason)
                    break
                ts = self.telemetry
                output = control.step()
                if output is not None:
                    control_axes = control.joy.send(output)
                    control.feedback(control_axes)
                self.joy.advance(DT)
                # row uses decision-time state + actual jet telemetry
                ground_now = self.true_ground(ts['east'], ts['north'])
                row = dict(t=round(ts['time'], 3), east=round(ts['east'], 1), north=round(ts['north'], 1),
                            height=round(ts['height'], 1), agl=round(ts['height'] - ground_now, 1),
                           ias=round(ts['ias'], 1), tas=round(ts['tas'], 1),
                           yaw=round(math.degrees(ts['yaw']), 2), pitch=round(math.degrees(ts['pitch']), 2),
                           roll=round(math.degrees(ts['roll']), 2),
                           throttle=round(self.joy.throttle, 1), gear=round(self.joy.gear_actual, 1),
                           flaps=round(ts['flaps'], 1), ground=bool(ts['ground']), crashed=bool(ts['crashed']),
                            phase=control.phase, stage=control.route_stage(), note=control.note, path_index=control.path_index,
                           path_s=round(control.path_progress, 1))
                self.rows.append(row)
                if control.phase != last_phase:
                    last_phase = control.phase
                    phases.append(dict(time=round(ts['time'], 2), phase=control.phase, note=control.note))
                if stop_when is not None and stop_when(row):
                    reason = 'checkpoint reached'
                    break
                self.step_physics(control_axes, self.joy.throttle, self.joy.flap_target,
                                  brake=self.joy.throttle_dir < 0)
                if self.telemetry['crashed']:
                    reason = 'crashed'
                    break
                if control.phase == '停稳':
                    stopped += 1
                    if stopped >= int(3.0 / DT):
                        reason = 'stopped'
                        break
                else:
                    stopped = 0
            result = dict(captured_at=self.captured_at, reason=reason, duration=round(self.time, 2),
                          level=self.level, title=self.sc['title'], mode=self.mode,
                          model=MODEL, target=self.plan['target'], landing=self.plan['landing'],
                          events=self.joy.events, phases=phases, trace=self.rows,
                          final_phase=control.phase, final_note=control.note,
                          energy_turns=self.plan['energy_turns'])
            if self.output is not None:
                self.output.parent.mkdir(parents=True, exist_ok=True)
                self.output.write_text(json.dumps(result, ensure_ascii=False, allow_nan=False), encoding='utf8')
            return result
        finally:
            try:
                self.proc.stdin.close()
            except Exception:
                pass
            try:
                self.proc.terminate()
            except Exception:
                pass
