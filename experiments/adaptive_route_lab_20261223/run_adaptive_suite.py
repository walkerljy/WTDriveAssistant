"""Offline adaptive navigation benchmark: takeoff → navigation gate → return.

No live input or weapon actions. A flight-only gate is used for evaluating
phase speed, flight continuity and safe return across terrain maps.
"""
import argparse
from dataclasses import replace
from functools import partial
import json
import math
from pathlib import Path
import random
import time

from lab.planner import RoutePlanner, PlanConfig, load_scenarios, scenario_config
from lab.sim_harness import RouteHarness
from lab.terrain import Terrain
from lab.metrics import compare
from lab.energy_model import drag_accel
from lab.path_pilot import PathPilot

HERE = Path(__file__).resolve().parent
OUT = HERE / 'out' / 'adaptive_suite'


class ReplanningPilot(PathPilot):
    def __init__(self, profiles, plan, *, replanner, **kwargs):
        super().__init__(profiles, plan, **kwargs)
        self.replanner = replanner

    def guide(self,sample,x,y,h):
        candidate = self.replanner(sample,self.plan) if self.phase == '航线' and not self.dropped else None
        if candidate is not None:
            assert candidate.get('flight_only') and self.plan.get('flight_only')
            self.joy.event('navigation_replan', {'from':self.plan['target']['name'],'to':candidate['target']['name']})
            self.plan = candidate
            self.points = candidate['points']
            self._ss = [p['s'] for p in self.points]
            self.cfg = candidate['config']
            self.lm = candidate['landmarks']
            self.path_index = 0
            self.path_started = True
            self.path_progress = 0
            self._prev_guide_pos = None
            self._lat_rate = 0
            self.strip = self.landing_strip = self._make_strip()
        return super().guide(sample,x,y,h)


def read(path):
    return json.loads(path.read_text(encoding='utf8'))


def save(path, data):
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(json.dumps(data, ensure_ascii=False, allow_nan=False), encoding='utf8')


def config_for(sid, seed=0, glide=5.0, radius=None, cap=800.0):
    cfg = scenario_config(sid, random_seed=seed) if sid != 'denmark' else PlanConfig(random_seed=seed)
    return replace(
        cfg, speed_limit_kmh=cap, cruise_throttle=96.0,
        turn_radius=radius or cfg.turn_radius, bomb_run_distance=8000.0,
        valley_routing=False, valley_bombing=False, glide_angle_deg=glide,
        step_m=100.0, altitude_smoothing_weight=25.0,
        touchdown_offset_options=(300.0, 600.0, 900.0, 1200.0),
        max_energy_turns=0, max_descent_gradient=.09, max_climb_gradient=.085,
        heading_candidates=36, terrain_window_m=800,
        low_clearance_m=125, high_clearance_m=215,
        route_cost_tolerance=.025)


def add_adaptive_gate(sc, sid):
    t = Terrain(sc['level'])
    # A synthetic navigation gate is deliberately put on the outbound side;
    # it does not trigger weapons, and is distinct from the return runway.
    first = sc['targets'][0]
    h = math.radians(sc['ground_start']['heading_deg'])
    east = first['east']
    north = first['north']
    te, tn = t.lo, t.hi
    best = None
    for frac in (.55, .68, .78):
        x = sc['ground_start']['east'] + math.sin(h)*math.hypot(first['east']-sc['ground_start']['east'], first['north']-sc['ground_start']['north'])*frac
        y = sc['ground_start']['north'] + math.cos(h)*math.hypot(first['east']-sc['ground_start']['east'], first['north']-sc['ground_start']['north'])*frac
        if not (te[0]+5000<x<tn[0]-5000 and te[1]+5000<y<tn[1]-5000):
            continue
        z=t.at(x,y)
        if z is not None and (best is None or z<best[0]): best=(z,x,y)
    if best:
        _, east, north=best
    sc['targets']=[dict(name='NAV-01',east=round(east,1),north=round(north,1),
                        elevation=round(t.at(east,north) or 0,1),source='synthetic navigation checkpoint; no weapon action')]
    sc['title']=f"{sid} · 离线无武器全流程试验"
    return sc


def stage_of(row, lm, policy):
    if row['phase'] != '航线':
        return row['phase']
    s = row['path_s']
    if s < lm['s_entry']:
        return '减速过渡' if s >= policy.get('transition_s', math.inf) else '去程'
    if s <= lm['s_target']:
        return '平飞检查段'
    if s < lm['s_prep_arrival'] - 1800:
        return '返场'
    return '进近准备'


def evaluate(sc, plan, sim):
    rows = sim['trace']
    last = rows[-1]
    lm = plan['landmarks']
    policy = plan['speed_policy']
    airport = next(a for a in sc['airfields'] if a['name'] == plan['landing']['airfield'])
    de = last['east'] - airport['center'][0]
    dn = last['north'] - airport['center'][1]
    hdg = math.radians(airport['heading_deg'])
    along = de * math.sin(hdg) + dn * math.cos(hdg)
    cross = de * math.cos(hdg) - dn * math.sin(hdg)
    remaining = airport['length']/2 - (along if not plan['landing']['reverse'] else -along)
    airborne = [r for r in rows if not r['ground'] and r['phase'] in ('航线','离场试飞')]
    min_agl = min((r['agl'] for r in airborne), default=None)
    gate_row = next((r for r in airborne if r['stage']=='平飞检查段' and
                     math.hypot(r['east']-plan['target']['east'], r['north']-plan['target']['north']) <= 400), None)
    complete = bool(gate_row and sim['reason'] == 'stopped' and last['ground']
                    and abs(cross) <= 35 and abs(along) <= airport['length']/2)
    base = dict(reason=sim['reason'], duration_s=sim['duration'], complete=complete,
                checkpoint_s=gate_row['t'] if gate_row else None,
                min_enroute_agl_m=round(min_agl, 1) if min_agl is not None else None,
                runway_remaining_m=round(remaining, 1) if complete else None,
                runway_cross_m=round(cross, 1) if complete else None,
                max_ias_kmh=max(r['ias'] for r in rows),
                min_ias_kmh=min(r['ias'] for r in rows))
    stages = {}
    for r in rows:
        key = r['stage']
        s = stages.setdefault(key, dict(start=r['t'], end=r['t'], max_ias=0,
                                        min_agl=None, height_min=r['height'], height_max=r['height']))
        s['end'] = r['t']
        s['max_ias'] = max(s['max_ias'], r['ias'])
        if not r['ground']:
            s['min_agl'] = min(s['min_agl'], r['agl']) if s['min_agl'] is not None else r['agl']
        s['height_min'] = min(s['height_min'], r['height'])
        s['height_max'] = max(s['height_max'], r['height'])
    violations = []
    for k, s in stages.items():
        limit = 600 if k == '平飞检查段' else 800 if k in ('去程', '返场','减速过渡') else None
        s['limit'] = limit
        s['duration'] = round(s['end'] - s['start'], 2)
        if limit and s['max_ias'] > limit:
            violations.append(f'{k} IAS {s["max_ias"]:.1f}>{limit}')
    gate = stages.get('平飞检查段')
    if not gate:
        violations.append('未进入/未通过任务段')
    if gate and gate['duration'] < 1:
        violations.append('任务平飞段没有实际航迹时间')
    if gate and gate['height_max'] - gate['height_min'] > 100:
        violations.append('任务段高度变化超过100m，未达到平飞')
    if base['min_enroute_agl_m'] is None or base['min_enroute_agl_m'] < 80:
        violations.append('航线AGL不足80m')
    if base['runway_remaining_m'] is None or base['runway_remaining_m'] < 150:
        violations.append('跑道余量不足150m或未停稳')
    if not complete:
        violations.append('未完成过点返场')
    if any(r['ground'] and r['phase'] in ('航线','离场试飞') for r in rows):
        violations.append('非着陆段触地')
    if any(e['event']=='drop_bomb_series' for e in sim['events']):
        raise AssertionError('unexpected release in navigation test')
    if plan['warnings']:
        violations.append('规划警告')
    base.update(qualified=not violations, stages=stages, violations=violations,
                ias_limit_kmh=800, path_length_km=round(plan['path_length_m']/1000, 2),
                energy_turns=plan['energy_turns'], departure='ground' if plan['mode']=='ground' else 'air',
                selected_gate=plan['target']['name'])
    return base


def attach_speed_envelope(plan, policy):
    """Back-propagate allowable true kinetic energy along the altitude profile."""
    lm = plan['landmarks']
    route, level = policy['route_cap_kmh']-18, policy['level_cap_kmh']-20
    first = lm['s_entry'] - policy['entry_decel_buffer_m']
    transition = lm['s_entry']
    following = None
    for p in reversed(plan['points']):
        z, s = p['altitude'], p['s']
        cap = route if s > lm['s_target']+.1 else level
        if s < first and following:
            ds = min(first, following['s']) - s
            next_ias = following['ias_envelope']
            v_next = next_ias / 3.6 * math.exp(following['altitude']/18000)
            drag = .77 * drag_accel(next_ias, z)
            v2 = v_next**2 + 2*drag*ds + 2*9.81*(following['altitude']-z)
            cap = min(route, math.sqrt(max(0, v2))*3.6*math.exp(-z/18000))
        p['ias_envelope'] = cap
        if s < lm['s_entry'] and cap < min(route, p['speed_kmh']):
            transition = s
        following = p
    policy['transition_s'] = transition
    policy['transition_m'] = round(lm['s_entry']-transition,1)


def run_one(sid, sc, mode, seed, cfg, ident, override_start=None):
    rec = dict(id=ident, sid=sid, title=sc['title'], mode=mode, seed=seed,
               level=sc['level'], speed_cap=cfg.speed_limit_kmh, glide_deg=cfg.glide_angle_deg,
               profile=ident.split(f'_{mode}_')[0] if f'_{mode}_' in ident else ident,
               profile_key=json.dumps(dict(turn=cfg.turn_radius,glide=cfg.glide_angle_deg,
                                           speed=cfg.speed_limit_kmh,approach=cfg.approach_speed_kmh,
                                           landing=cfg.landing_speed_kmh,prep=cfg.prep_distance,
                                           final=cfg.final_distance,bomb=cfg.bomb_run_distance,
                                           low=cfg.low_clearance_m,high=cfg.high_clearance_m),sort_keys=True))
    t = time.perf_counter()
    terrain = Terrain(sc['level'])
    attempts=[]; plan=None
    # First attempt is the direct Dubins route. Only if that geometry crosses
    # high terrain do we try the terrain corridor; never silently accept a
    # failed A* by falling back to unsafe direct geometry.
    for use_terrain in (False, True):
        trial_cfg=replace(cfg,valley_routing=use_terrain,valley_bombing=False)
        planner=RoutePlanner(sc,terrain=terrain,config=trial_cfg)
        try:
            candidate=planner.plan_best(mode=mode,override_start=override_start)
        except (RuntimeError,ValueError) as exc:
            attempts.append(dict(terrain_route=use_terrain,error=str(exc)[:200]));continue
        if any(p['terrain'] is None for p in candidate['points']):
            attempts.append(dict(error='地形缺测'));continue
        lm=candidate['landmarks']
        clearance=[p['clearance'] for p in candidate['points'] if
                   (mode=='air' or p['s']>lm['s_takeoff']+5000) and p['s'] < lm['s_prep_arrival']-2000]
        if candidate['warnings'] or not clearance or min(clearance)<80:
            attempts.append(dict(terrain_route=use_terrain,error='profile/clearance failed',
                                 warnings=candidate['warnings'][:2],min_clearance=min(clearance) if clearance else None));continue
        plan=candidate
        rec['geometry_policy']='direct' if not use_terrain else 'terrain corridor after direct infeasible'
        break
    if plan is None:
        rec.update(planning_error=attempts,plan_seconds=round(time.perf_counter()-t,2))
        save(OUT/f'{ident}_result.json',rec);print(ident,'NO PLAN',attempts[:1],flush=True);return rec
    plan['flight_only'] = True
    plan['speed_policy'] = dict(route_cap_kmh=800, level_cap_kmh=600, entry_decel_buffer_m=1000)
    attach_speed_envelope(plan, plan['speed_policy'])
    rec['plan_seconds'] = round(time.perf_counter()-t, 2)
    save(OUT / f'{ident}_plan.json', plan)
    save(OUT / f'{ident}_scenario.json', sc)
    sim = RouteHarness(sc, plan, terrain, OUT / f'{ident}_sim.json').run(max_seconds=1800)
    for r in sim['trace']:
        r['stage']=stage_of(r,plan['landmarks'],plan['speed_policy'])
    save(OUT / f'{ident}_sim.json',sim)
    rec['transition_m']=plan['speed_policy']['transition_m']
    rec.update(evaluate(sc, plan, sim))
    rec['metrics'] = compare(plan, sim)
    save(OUT / f'{ident}_result.json', rec)
    print(ident, rec['reason'], rec['duration_s'], 'qualified', rec['qualified'],
          'IAS', rec['max_ias_kmh'], 'gate', rec['stages'].get('平飞检查段', {}).get('max_ias'),
          'minAGL', rec['min_enroute_agl_m'], 'rollway', rec['runway_remaining_m'],
          'violations', rec['violations'], flush=True)
    return rec


def run_replan_demo(sid, source_sc, cfg, seed, nearer=False):
    """Target disappears after departure; replan once from current pose."""
    sc = json.loads(json.dumps(source_sc))
    terrain = Terrain(sc['level'])
    base = add_adaptive_gate(sc, sid)
    target = base['targets'][0]
    # Second target is nearby but offset across the original track so a genuine
    # new active route is required. It is still only a navigation checkpoint.
    bearing = math.radians(base['ground_start']['heading_deg'] + (165 if nearer else 35))
    dist = 9000.0 if nearer else 12500.0
    alt_e = target['east'] + math.sin(bearing) * dist
    alt_n = target['north'] + math.cos(bearing) * dist
    base['targets'].append(dict(name='NAV-02', east=round(alt_e,1), north=round(alt_n,1),
                                elevation=round(terrain.at(alt_e,alt_n) or 0,1),
                                source='synthetic alternate navigation checkpoint'))
    ident=f'{sid}_air_{"nearer" if nearer else "replan"}_s{seed}'
    started=time.perf_counter()
    initial=RoutePlanner(base,terrain=terrain,config=cfg).plan_best(mode='air',active_targets=['NAV-01'])
    initial['flight_only']=True
    initial['speed_policy']=dict(route_cap_kmh=800,level_cap_kmh=600,entry_decel_buffer_m=1000)
    attach_speed_envelope(initial,initial['speed_policy'])
    initial_seconds=round(time.perf_counter()-started,3)
    event=dict(time=None,reason='出现更近的导航点' if nearer else '原导航点撤销',old='NAV-01',new=None)
    active=initial
    def maybe(sample,old):
        nonlocal active
        if event['time'] is not None or sample.at<120:return None
        event['time']=round(sample.at,3)
        event['distances_m']={g['name']:round(math.hypot(sample.east-g['east'],sample.north-g['north'])) for g in base['targets']}
        pose=dict(east=sample.east,north=sample.north,altitude=sample.height,
                  heading_deg=math.degrees(sample.yaw)%360,ias_kmh=sample.ias)
        start=time.perf_counter()
        replacement=RoutePlanner(base,terrain=terrain,config=cfg).plan_best(
            mode='air',active_targets=None if nearer else ['NAV-02'],override_start=pose)
        event['seconds']=round(time.perf_counter()-start,3)
        if replacement['target']['name']==old['target']['name']:
            event['reason']+='；未切换，保留原计划'
            return None
        if any(p['terrain'] is None for p in replacement['points']):
            raise ValueError('重规划地形缺测')
        replacement['flight_only']=True
        replacement['speed_policy']=dict(route_cap_kmh=800,level_cap_kmh=600,entry_decel_buffer_m=1000)
        attach_speed_envelope(replacement,replacement['speed_policy'])
        active=replacement
        event['new']=active['target']['name']
        return replacement
    try:
        factory=partial(ReplanningPilot,replanner=maybe)
        sim=RouteHarness(base,initial,terrain,OUT/f'{ident}_sim.json',pilot_factory=factory).run(max_seconds=1800)
    except (RuntimeError,ValueError) as exc:
        rec=dict(id=ident,sid=sid,title=base['title'],mode='air',seed=seed,level=base['level'],
                 planning_error=f'replan demo: {exc}',replan=event)
        save(OUT/f'{ident}_result.json',rec);return rec
    for row in sim['trace']:
        current=initial if event['time'] is None or row['t']<event['time'] else active
        row['stage']=stage_of(row,current['landmarks'],current['speed_policy'])
    rec=evaluate(base,active,sim)
    if not event['new'] or not rec['checkpoint_s'] or rec['checkpoint_s'] <= event['time']:
        rec['qualified']=False
        rec['violations'].append('未确认切换后通过新检查点')
    rec.update(id=ident,sid=sid,title=base['title'],mode='air',seed=seed,level=base['level'],
               plan_seconds=initial_seconds+event.get('seconds',0),replan=event,geometry_policy='空中重算',
               profile='新增近点' if nearer else '撤销原点',glide_deg=cfg.glide_angle_deg,speed_cap=cfg.speed_limit_kmh)
    save(OUT/f'{ident}_old.json',initial)
    save(OUT/f'{ident}_plan.json',active)
    save(OUT/f'{ident}_scenario.json',base)
    save(OUT/f'{ident}_sim.json',sim)
    save(OUT/f'{ident}_result.json',rec)
    print(ident,'replan',event,'result',rec['reason'],rec['duration_s'],rec['violations'],flush=True)
    return rec


def scenarios():
    items = load_scenarios()
    pf = next((HERE / 'out' / 'recorded').glob('air_denmark*152640_scenario.json'), None)
    if pf is not None:
        items['denmark'] = read(pf)
    return items


def collect(seed=1):
    # A discarded prototype varied the location of the gate instead of the
    # route to a fixed gate. Never mix that run with comparable trials.
    records = []
    pools = {}
    for f in sorted(OUT.glob('*_result.json')):
        ident = f.name.removesuffix('_result.json')
        if '_seedchoice_' in ident:
            continue
        r = read(f)
        r['id'] = ident
        r.setdefault('profile', '初版对照' if ident.endswith('_baseline') else '替代参数' if ident.endswith('_alt') else '标准')
        records.append(r)
        if not r.get('qualified') or r.get('replan') or ident.endswith('_baseline'):
            continue
        sc = read(OUT / f'{ident}_scenario.json')
        key = (r['level'], r['mode'],r.get('profile_key','legacy'),
               json.dumps([sc[r['mode']+'_start'], sc['targets'], sc['airfields']], sort_keys=True))
        pools.setdefault(key, []).append(r)
    for group in pools.values():
        group.sort(key=lambda r:(r['duration_s'],r['id']))
        eligible = [r for r in group if r['duration_s'] <= group[0]['duration_s']*1.08]
        selected = random.Random(seed).choice(eligible)
        for r in group:
            r.update(selection_seeds=[x['id'] for x in eligible], selection_seed=seed, selected=r is selected)
    records.sort(key=lambda r:(not r.get('qualified',False), not r.get('complete',False), r.get('duration_s',math.inf),r['id']))
    save(OUT / 'summary.json', records)
    print('summary', len(records), 'qualified', sum(r.get('qualified', False) for r in records), flush=True)
    return records


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--select', default='')
    ap.add_argument('--seed', type=int, default=1)
    ap.add_argument('--mode', choices=('air', 'ground', 'all'), default='all')
    ap.add_argument('--force', action='store_true')
    ap.add_argument('--alt', action='store_true')
    ap.add_argument('--replan', action='store_true')
    ap.add_argument('--collect-only', action='store_true')
    ap.add_argument('--aggressive', action='store_true', help='try tight turns and alternate runway approaches up to 10 degrees')
    args = ap.parse_args()
    if args.collect_only:
        collect(args.seed)
        return
    items = scenarios()
    selected = args.select.split(',') if args.select else list(items)
    for sid in selected:
        if sid not in items:
            print('unknown scenario',sid,flush=True);continue
        if args.replan:
            for nearer in (False,True):
                run_replan_demo(sid,items[sid],config_for(sid,args.seed),args.seed,nearer)
            continue
        sc = add_adaptive_gate(json.loads(json.dumps(items[sid])), sid)
        if args.aggressive:
            modes=['air','ground'] if args.mode=='all' else [args.mode]
            candidates=[(8.0,3500.0,6000.0),(9.0,3500.0,4000.0),(10.0,3500.0,6000.0),
                        (8.0,5000.0,6000.0),(9.0,5000.0,4000.0),
                        (10.0,5000.0,6000.0),(8.0,4200.0,6000.0)]
            for mode in modes:
                done=0
                for glide,radius,prep in candidates:
                    cfg=replace(config_for(sid,args.seed,glide=glide,cap=760 if radius==3500 else 800),
                                turn_radius=radius,bank_limit_deg=56.0,
                                final_distance=4000.0,prep_distance=prep,
                                bomb_run_distance=3500.0,decel_distance_m=12000.0,
                                max_energy_turns=0,approach_speed_kmh=240.0,
                                landing_speed_kmh=220.0,flare_descent_lead_s=3.0,
                                flare_vy_cap=5.0,pitch_floor_deg=-25.0,
                                elevation_down_limit=20.0,step_m=150.0,
                                altitude_smoothing_weight=0.0,
                                touchdown_offset_options=(300.0,600.0,900.0,1200.0),
                                route_cost_tolerance=0.0)
                    ident=f'aggressive_{sid}_{mode}_g{int(glide)}_r{int(radius)}_p{int(prep)}_s{args.seed}'
                    if (OUT/f'{ident}_result.json').exists() and not args.force:
                        continue
                    rec=run_one(sid,sc,mode,args.seed,cfg,ident)
                    if 'planning_error' not in rec:done+=1
                print(sid,mode,'aggressive plans simulated',done,flush=True)
            continue
        for mode in (['air', 'ground'] if args.mode == 'all' else [args.mode]):
            ident=f'{sid}_{mode}_s{args.seed}'
            if args.alt:
                ident=f'{sid}_{mode}_alt' if args.seed==2 else f'{sid}_{mode}_alt_s{args.seed}'
            if (OUT / f'{ident}_result.json').exists() and not args.force:
                continue
            cfg = config_for(sid, args.seed)
            if args.alt:
                cfg = replace(cfg, turn_radius=6500, glide_angle_deg=9, approach_speed_kmh=240,
                              landing_speed_kmh=220, flare_descent_lead_s=3, flare_vy_cap=5,
                              pitch_floor_deg=-25, elevation_down_limit=20, step_m=150,
                              bomb_run_distance=5000, speed_limit_kmh=735, route_cost_tolerance=0)
            run_one(sid, sc, mode, args.seed, cfg, ident)
    collect(args.seed)


if __name__ == '__main__':
    main()
