"""Batch offline evaluation of the route algorithm requested by the user."""
import argparse
from functools import partial
import json
import math
from pathlib import Path
import time

from lab.metrics import compare
from lab.sim_harness import RouteHarness
from lab.terrain import Terrain
from lab.user_route_v2 import UserPlanConfig, UserRoutePlannerV2
from run_adaptive_suite import scenarios, save, attach_speed_envelope, stage_of

HERE=Path(__file__).resolve().parent
OUT=HERE/'out'/'user_route'


def clone_value(obj):
    return json.loads(json.dumps(obj))


def evaluate(plan,sc,sim):
    trace=sim['trace'];last=trace[-1];ld=plan['landing']
    af=next(a for a in sc['airfields'] if a['name']==ld['airfield'])
    h=math.radians(af['heading_deg']);de=last['east']-af['center'][0];dn=last['north']-af['center'][1]
    along=de*math.sin(h)+dn*math.cos(h);cross=de*math.cos(h)-dn*math.sin(h)
    remain=af['length']/2-(along if not ld['reverse'] else -along)
    air=[r for r in trace if not r['ground'] and r['phase']=='航线']
    min_agl=min((r['agl'] for r in air),default=None)
    gate=plan['target'];event=next((r for r in trace if not r['ground'] and r['stage']=='平飞检查段'
                                    and math.hypot(r['east']-gate['east'],r['north']-gate['north'])<=400),None)
    complete=bool(event and sim['reason']=='stopped' and last['ground'] and abs(cross)<=35 and abs(along)<=af['length']/2)
    maxbomb=max((r['ias'] for r in trace if r['stage']=='平飞检查段'),default=0)
    maxroute=max((r['ias'] for r in trace if r['stage'] in ('去程','减速过渡','返场')),default=0)
    violations=[]
    if sim['reason']!='stopped':violations.append(sim['reason'])
    if not event:violations.append('未实际到达任务平飞段检查点')
    if maxbomb>600:violations.append(f'平飞段IAS超限 {maxbomb:.1f}')
    if maxroute>800:violations.append(f'赶路IAS超限 {maxroute:.1f}')
    if min_agl is None or min_agl<100:violations.append('未保持100m净空')
    if not complete:violations.append('未返场停稳于跑道')
    if any(e['event']=='drop_bomb_series' for e in sim['events']):violations.append('误触发投弹事件')
    return dict(qualified=not violations,complete=complete,reason=sim['reason'],duration_s=sim['duration'],
                checkpoint_s=event['t'] if event else None,max_bomb_ias=maxbomb,max_travel_ias=maxroute,
                min_enroute_agl_m=min_agl,runway_remaining_m=remain if complete else None,
                runway_cross_m=cross if complete else None,violations=violations)


def decorate_sim(plan,sim,transition):
    for row in sim['trace']:
        row['stage']=row.get('stage') or '去程'
        if row['phase']=='航线':
            s=row['path_s'];lm=plan['landmarks']
            if s<lm['s_entry']:row['stage']='减速过渡' if s>=transition else '去程'
            elif s<=lm['s_target']:row['stage']='平飞检查段'
            elif s<lm['s_prep_arrival']:row['stage']='返场'
            else:row['stage']='进近准备'


def main():
    ap=argparse.ArgumentParser()
    ap.add_argument('--select',default='')
    ap.add_argument('--mode',choices=('air','ground','all'),default='all')
    ap.add_argument('--seed',type=int,default=1)
    ap.add_argument('--force',action='store_true')
    args=ap.parse_args(); scenarios_by_id=scenarios();selected=args.select.split(',') if args.select else list(scenarios_by_id)
    OUT.mkdir(parents=True,exist_ok=True);results=[]
    for sid in selected:
        if sid not in scenarios_by_id:print('unknown',sid);continue
        source=clone_value(scenarios_by_id[sid]);source['targets']=clone_value(source['targets'])
        # Use each actual bombing target as a candidate terminal. One route is
        # selected from the current state; no synthetic fallback is added.
        for mode in (['ground','air'] if args.mode=='all' else [args.mode]):
            ident=f'{sid}_{mode}_s{args.seed}'
            if (OUT/f'{ident}_result.json').exists() and not args.force:continue
            cfg=UserPlanConfig(seed=args.seed)
            terrain=Terrain(source['level']);start_time=time.perf_counter()
            planner=UserRoutePlannerV2(source,cfg,terrain)
            try:
                plan=planner.plan(mode=mode,kind='bombing')
                plan['flight_only']=True
                plan['speed_policy']=dict(route_cap_kmh=800,level_cap_kmh=600,entry_decel_buffer_m=1000)
                attach_speed_envelope(plan,plan['speed_policy'])
                elapsed=time.perf_counter()-start_time
                sc=clone_value(source)
                sim=RouteHarness(sc,plan,terrain,OUT/f'{ident}_sim.json').run(max_seconds=1800)
                for row in sim['trace']:
                    row['stage']=stage_of(row,plan['landmarks'],plan['speed_policy'])
                save(OUT/f'{ident}_sim.json',sim)
                res=evaluate(plan,sc,sim)
                rec=dict(id=ident,sid=sid,title=sc['title'],level=sc['level'],mode=mode,seed=args.seed,
                         plan_seconds=round(elapsed,3),
                         profile='user recursive ray + endpoint selection',gate=plan['target']['name'])
                # Keep convention consumed by the suite viewer.
                rec.update(res);rec['profile']='用户递归射线方案'
                save(OUT/f'{ident}_plan.json',plan);save(OUT/f'{ident}_scenario.json',sc)
                save(OUT/f'{ident}_result.json',rec);results.append(rec)
                print(ident,res,flush=True)
            except (RuntimeError,ValueError) as exc:
                rec=dict(id=ident,sid=sid,title=source['title'],level=source['level'],mode=mode,seed=args.seed,
                         plan_seconds=round(time.perf_counter()-start_time,3),planning_error=str(exc),
                         profile='用户递归射线方案')
                save(OUT/f'{ident}_result.json',rec);results.append(rec);print(ident,'NO PLAN',exc,flush=True)
    save(OUT/'summary.json',results)
    print('summary',len(results),'qualified',sum(r.get('qualified',False) for r in results),flush=True)


if __name__=='__main__':main()
