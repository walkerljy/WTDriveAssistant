"""画自动程序联仿 run_v2：近目标地迹与R2km弧偏差、自动油门、绷紧绳跟踪。"""
import json,math,sys
from pathlib import Path
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
ROOT=Path(__file__).resolve().parents[2];HERE=Path(__file__).resolve().parent
sys.path[:0]=[str(ROOT),str(HERE),str(ROOT/'experiments'/'adaptive_route_lab_20261223')]
from taut_planner import taut_profile
from lab.terrain import Terrain
run=json.loads((HERE/'out'/'auto_program_test'/'run_v2.json').read_text(encoding='utf8'));tr=run['trace'];pi=run['program'];A=pi['A_actual'];B=pi['B_arc'];bomb=pi['bomb'];C=bomb['entry'];T=bomb['target'];O=pi['arc_center']
fig=plt.figure(figsize=(16,11),constrained_layout=True);gs=fig.add_gridspec(2,2)
# ground track near C
ax=fig.add_subplot(gs[0,:]);near=[x for x in tr if x['t']>=455];xe=[C['east']/1000];yn=[C['north']/1000]
ax.plot([(C['east'])/1000,(T['east'])/1000],[(C['north'])/1000,(T['north'])/1000],'--',color='#ff5fa2',lw=2,label='planned bombing centerline 005° (5 km)')
# planned 2km arc
Oe,On=O[0],O[1];h0=pi['arc_delta_deg']+5;pts=[]
for f in np.linspace(0,1,61):
 h=5+h0*(1-f);rr=math.radians(h);pts.append(((Oe+2000*math.cos(rr))/1000,(On-2000*math.sin(rr))/1000))
ax.plot([q[0] for q in pts],[q[1] for q in pts],'-',color='#2ca8ff',lw=3,label='planned R=2000 m left arc B→C')
ax.plot([B['east']/1000],[B['north']/1000],'o',color='#2ca8ff',ms=9,label='planned B (tangent)');ax.plot([C['east']/1000],[C['north']/1000],'s',color='#ff5fa2',ms=9,label='planned entry C');ax.plot([T['east']/1000],[T['north']/1000],'D',color='#d7263d',ms=10,label='recorded target')
ax.plot([x['east']/1000 for x in near],[x['north']/1000 for x in near],'-',color='#ff9d2e',lw=3,label='actual JS trajectory t≥455s')
arcrows=[x for x in tr if x['segment']=='2km左转弧'];ax.plot([x['east']/1000 for x in arcrows],[x['north']/1000 for x in arcrows],'-',color='#7c3aed',lw=4.5,label='actual commanded-2km-turn phase')
ord=pi['chronology'];ax.scatter([ord[1]['east']/1000],[ord[1]['north']/1000],s=100,color='#7c3aed',marker='X',zorder=7);ax.annotate(f"actual 005° first hit\nR_eff≈5.99 km, bank≈63°",(ord[1]['east']/1000,ord[1]['north']/1000),xytext=(38,-18),textcoords='offset points',color='#5b21b6',arrowprops=dict(arrowstyle='->',color='#5b21b6'))
end=tr[-1];ax.plot([end['east']/1000],[end['north']/1000],'o',color='#111827',ms=7);ax.annotate('virtual bomb end\npassed target ~310 m west',(end['east']/1000,end['north']/1000),xytext=(-165,-22),textcoords='offset points',arrowprops=dict(arrowstyle='->'))
ax.set_title('Autonomous real-JS run v2: near-target ground track vs requested geometry');ax.set_xlabel('east / km');ax.set_ylabel('north / km');ax.set_aspect('equal');ax.grid(alpha=.25);ax.legend(loc='lower left',fontsize=8.0);ax.set_xlim((C['east']-3000)/1000,(T['east']+5000)/1000);ax.set_ylim((C['north']-1000)/1000,(T['north']+1700)/1000)
# speed/throttle time
ax=fig.add_subplot(gs[1,0]);times=[x['t'] for x in tr];ax.plot(times,[x['ias'] for x in tr],color='#e78120',lw=2,label='actual IAS / km/h');ax.plot(times,[x['throttle'] for x in tr],color='#2b8a72',lw=1.25,label='actual throttle / %')
tA=pi['A_actual'];tB=pi['chronology'][0]['t'];import numpy as _np
# actual decel target switch time derived from telemetry s=D-10km found in trace via note? Use stored approximate from analysis: determine row target switch by position
aux,auy=_np.sin(_np.radians(pi['course_deg'])),_np.cos(_np.radians(pi['course_deg']));tautrows=[x for x in tr if x['segment']=='A→B绷紧绳'];tt=[x['t'] for x in tautrows if (x['east']-tA['east'])*aux+(x['north']-tA['north'])*auy>=pi['D_AB_m']-10000][0];tAfirst=tautrows[0]['t'];ax.axhline(800,color='#e78120',ls='--',lw=1,alpha=.7);ax.plot([0,tt],[800,800],'k--',lw=1.2,alpha=.55);ax.plot([tt,tB],[600,600],'k--',lw=1.2,alpha=.55);ax.plot([tB,times[-1]],[600,600],'k--',lw=1.2,alpha=.55);ax.text(35,775,'speed target 800',fontsize=8);ax.text(tt+4,615,'target 600 from 10 km before B',fontsize=8);ax.axvline(tt,color='#444',ls=':',lw=1);ax.text(tt+2,750,f'auto-throttle decel start\nt={tt:.1f}s IAS 712',fontsize=8);ax.axvline(tB,color='#666',ls=':',lw=1);ax.text(tB-70,250,'B',fontsize=10,fontweight='bold');ax.set_title('Actual IAS and automatic throttle (no manual speed tuning during run)');ax.set_xlabel('simulation time / s');ax.set_ylabel('IAS km/h  /  throttle %');ax.grid(alpha=.25);ax.legend(loc='lower left',fontsize=8.5);ax.set_xlim(0,times[-1]+2)
# taut tracking altitude vs time
ax=fig.add_subplot(gs[1,1]);pr=taut_profile(Terrain('air_afghan'),A,B);rows=[x for x in tr if x['segment']=='A→B绷紧绳'];s=[(x['east']-A['east'])*aux+(x['north']-A['north'])*auy for x in rows];href=[float(_np.interp(si,pr['s'],pr['H'])) for si in s];ax.plot([x['t'] for x in rows],href,color='#2b8cbe',lw=2,ls='--',label='online-replanned taut-string reference');ax.plot([x['t'] for x in rows],[x['altitude'] for x in rows],color='#e78120',lw=2.2,label='actual JS altitude');ax.plot([x['t'] for x in rows],[_np.interp(si,pr['s'],pr['barrier']) for si in s],color='#7a6a58',lw=1.1,ls=':',label='swath terrain + 80 m lower bound');ax.set_title('A→B: actual altitude follows automatically solved taut profile');ax.set_xlabel('simulation time / s');ax.set_ylabel('MSL / m');ax.grid(alpha=.25);ax.legend(loc='upper left',fontsize=8.5)
path=HERE/'out'/'auto_program_test'/'auto_program_run_v2.png';fig.savefig(path,dpi=150);print(path)
