"""绘制自动选择 A→B 的限制绷紧绳剖面对比图。"""
import json
from pathlib import Path
import math
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt

HERE=Path(__file__).resolve().parent
d=json.loads((HERE/'out'/'auto_taut_plan.json').read_text(encoding='utf8'))
pr=d['profile'];s=np.array(pr['s_m'])/1000;H=np.array(pr['height_msl_m']);bar=np.array(pr['barrier_msl_m']);terr=np.array(pr['raw_section_max_msl_m']);A=d['chosen']['A'];B=d['input']['fixed_B'];k=math.tan(math.radians(5));D=s[-1]*1000
tent=A['altitude']+k*s*1000
T=np.minimum(tent,(B['altitude']+k*(D-s*1000)))
fig,ax=plt.subplots(figsize=(15,7),constrained_layout=True)
ax.fill_between(s,terr.min()-150,terr,color='#756b5b',alpha=.65,label='max terrain in ±100 m corridor swath')
ax.plot(s,bar,color='#a35c36',lw=1.4,ls='--',label='barrier = swath terrain + 80 m')
ax.plot(s,tent,color='#19a8c9',lw=2.2,ls='--',label='two-cone fallback tent')
ax.plot(s,T,color='#238b7a',lw=1.6,ls=':',label='min(cone A, cone B) = tent')
ax.plot(s,H,color='#e78120',lw=3.0,label='constrained taut-string lowest feasible profile')
contacts=H-bar<0.5
ax.scatter(s[contacts],H[contacts],s=55,color='#d62728',zorder=6,label='active terrain-contact constraints')
ax.scatter([0,s[-1]],[H[0],H[-1]],s=60,color='#111827',zorder=7)
ax.annotate('A',(0,H[0]),xytext=(8,-24),textcoords='offset points',fontweight='bold')
ax.annotate('B = bomb entry C',(s[-1],H[-1]),xytext=(-118,-24),textcoords='offset points',fontweight='bold')
ax.annotate(f'tent peak {T.max():.1f} m',(s[T.argmax()],T.max()),xytext=(-80,10),textcoords='offset points',color='#0f7890',arrowprops=dict(arrowstyle='->',color='#0f7890'))
ax.annotate(f'taut max {H.max():.1f} m\n(at B level-off)',(s[-1],H[-1]),xytext=(-230,22),textcoords='offset points',color='#ad4d0b',arrowprops=dict(arrowstyle='->',color='#ad4d0b'))
ax.set_title('Autonomous A selection → constrained taut-string vertical profile | A to fixed bomb-run entry B')
ax.set_xlabel('horizontal distance along A→B / km');ax.set_ylabel('MSL / m')
ax.grid(alpha=.25);ax.legend(loc='upper left',fontsize=8.7,ncol=2);ax.set_xlim(-1,s[-1]+1);ax.set_ylim(terr.min()-100,max(T.max(),H.max())+250)
fig.savefig(HERE/'out'/'auto_route_plan'/'taut_profile_comparison.png',dpi=150)
print(HERE/'out'/'auto_route_plan'/'taut_profile_comparison.png')
