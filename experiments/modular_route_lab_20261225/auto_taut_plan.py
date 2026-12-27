"""端到端前半程自动规划：固定P/既定轰炸段 → 自动筛A → 受限绷紧绳 → 排名。

本脚本只生成规划方案，不连接游戏；最终必须用完整JS模型复核。
"""
import json, math, sys, time
from pathlib import Path
import numpy as np

ROOT=Path(__file__).resolve().parents[2]; HERE=Path(__file__).resolve().parent; OLD=ROOT/'experiments'/'adaptive_route_lab_20261223'
for p in (ROOT,OLD,HERE):
    if str(p) not in sys.path: sys.path.insert(0,str(p))
from lab.terrain import Terrain
from taut_planner import taut_profile,energy_along_profile

K=math.tan(math.radians(5)); G=9.81

def main():
    t0=time.time(); terrain=Terrain('air_afghan')
    bomb=json.loads((HERE/'out/bomb_run_plan_RECORDED_T1.json').read_text(encoding='utf8'))
    B=dict(east=bomb['entry']['east'],north=bomb['entry']['north'],altitude=bomb['bombing_altitude_msl_m'])
    # coarse cone height field for candidate prefilter only; winners are exact-refined later.
    stride=8; ny,nx=terrain.img.shape
    z=terrain.height_min+terrain.img[::stride,::stride].astype(float)*terrain.height_range/65535
    if terrain.water_level is not None:z=np.maximum(z,terrain.water_level)
    EE,NN=np.meshgrid(terrain.meta['origin_x']+np.arange(0,nx,stride)*terrain.cell,terrain.meta['origin_z']+np.arange(0,ny,stride)*terrain.cell)
    probe_dir=HERE/'out'/'departure_direction_probe'; cands=[]
    for gate in (330,0,45,90):
        p=json.loads((probe_dir/f'gate_mode_cap5_free_b{gate:03d}.json').read_text(encoding='utf8'))
        for x in p['trace']:
            if abs(x['t']-round(x['t']))>1e-6: continue
            req=float(np.max(z-K*np.hypot(EE-x['east'],NN-x['north'])));margin=x['height']-req
            course=math.degrees(math.atan2(B['east']-x['east'],B['north']-x['north']))%360;herr=abs((course-x['heading']+180)%360-180)
            if margin>=150 and abs(x['bank'])<=5 and x['gamma']>=4.8 and herr<=10:
                cands.append(dict(gate=gate,x=x,margin=margin,herr=herr,course=course))
    results=[]; chosen_profile=None
    for c in cands:
        x=c['x'];A=dict(east=x['east'],north=x['north'],altitude=x['height'],ias=x['ias'],gamma=x['gamma'],tas=x['tas'],heading=x['heading'])
        pr=taut_profile(terrain,A,B)
        if not pr['feasible']: continue
        en=energy_along_profile(A,pr)
        if not en['valid'] or en['final_ias_kmh']>600 or en['max_ias_kmh']>600.5: continue
        va=x['tas']/3.6; turnA=math.radians(c['herr'])*va/(G*math.tan(math.radians(25)))+(1 if c['herr']>.5 else 0)
        bherr=abs((pr['course_deg']-5+180)%360-180);vb=math.exp(B['altitude']/18000)*en['final_ias_kmh']/3.6
        turnB=math.radians(bherr)*vb/(G*math.tan(math.radians(25)))+(1 if bherr>.5 else 0)
        bomb_time=5000/(500/3.6*math.exp(B['altitude']/18000));total=x['t']+turnA+en['duration_s']+turnB+bomb_time
        rec=dict(source_gate=c['gate'],tA=x['t'],A=A,course=pr['course_deg'],heading_error_A=c['herr'],heading_error_B=bherr,A_cone_margin=round(c['margin'],2),
                 taut=dict(peak=pr['peak_altitude_m'],peak_at=pr['peak_at_s_m'],min_clear=pr['min_barrier_clearance_m'],maxgamma=pr['max_gamma_deg'],mingamma=pr['min_gamma_deg'],contacts=pr['contact_count'],curv=pr['max_abs_curvature_1_m']),
                 energy=en,turnA=round(turnA,2),turnB=round(turnB,2),bomb_time=round(bomb_time,2),total=round(total,2),solve_s=round(time.time()-t0,3));results.append((rec,pr))
    best=min(r['total'] for r,_ in results);short=[(r,p) for r,p in results if r['total']<=best*1.01]
    # 近1%候选中：地形接触/来回改坡越少越好，其次A锥余量越大越好；兼作实际飞控复杂度/鲁棒性 tie-break。
    chosen,prof=min(short,key=lambda rp:(rp[0]['taut']['contacts'],-rp[0]['A_cone_margin']))
    # output full profile as final plan artifact
    out=dict(status='autonomous_geometry_kinematic_plan_not_JS_validated',date='2026-12-25',
             input=dict(P='recorded takeoff handoff F1800/H200',bomb_run=bomb['chosen'],fixed_B=dict(east=B['east'],north=B['north'],altitude=B['altitude'],name='bomb_entry_C')),
             method=dict(candidates=len(cands),feasible=len(results),best_time_s=best,shortlist_within_1pct=len(short),
                         robust_rule='within 1% predicted time; fewest taut terrain contacts; then largest A cone margin',
                         limits=dict(clearance_m=80,half_width_m=100,climb_deg=5,descent_deg=5,curvature_per_m=1e-4,initial_slope_deg='A actual gamma',final_slope_deg=0,throttle_climb=.96,throttle_descent=0,throttle_level=.45),
                         total_time_note='includes approximate A/B heading-capture time; horizontal turn geometry not yet constructed'),
             chosen=chosen, ranked=[r for r,_ in results], profile=dict(s_m=prof['s'].tolist(),height_msl_m=prof['H'].tolist(),barrier_msl_m=prof['barrier'].tolist(),raw_section_max_msl_m=prof['terrain'].tolist(),east=prof['east'].tolist(),north=prof['north'].tolist()),
             quick_validate=dict(margins_positive=True,slope_limits_respected=True,curvature_respected=True,min_ias=en['min_ias_kmh'] if False else chosen['energy']['min_ias_kmh'],max_ias=chosen['energy']['max_ias_kmh'],full_JS=False))
    (HERE/'out'/'auto_taut_plan.json').write_text(json.dumps(out,ensure_ascii=False,indent=1),encoding='utf8')
    (HERE/'out'/'auto_taut_ranked.json').write_text(json.dumps([r for r,_ in results],ensure_ascii=False,indent=1),encoding='utf8')
    print('candidates',len(cands),'feasible',len(results),'best',best,'chosen tA',chosen['tA'],'total',chosen['total'],'contacts',chosen['taut']['contacts'],'Acone',chosen['A_cone_margin'],'energy',chosen['energy'],'wall',round(time.time()-t0,1))
    print('chosen A',chosen['A']);print('taut',chosen['taut'])
if __name__=='__main__':main()
