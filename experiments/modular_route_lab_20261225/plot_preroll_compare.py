"""对比原2km弧、提前压坡度、提前压坡度+提前改出的真实JS地迹。"""
import json,math
from pathlib import Path
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
HERE=Path(__file__).resolve().parent
cases=[('run_v2.json','baseline: bank only after B','#9ca3af'),('preroll520_v1.json','pre-roll ~518 m, no rollout lead','#e78120'),('pre520_roll6_cb60.json','pre-roll ~518 m + early rollout','#2b8cbe'),('pre650_roll6_cb30.json','pre-roll ~648 m + early rollout','#18a36b')]
C=(52184.62128626,21599.42650954);T=(52620.4,26580.4);fig,ax=plt.subplots(figsize=(10,12),constrained_layout=True)
ax.plot([C[0]/1000,T[0]/1000],[C[1]/1000,T[1]/1000],'--',color='#ff4f9a',lw=3,label='planned bombing centerline 005° / 5 km',zorder=2)
for fn,label,color in cases:
 d=json.loads((HERE/'out'/'auto_program_test'/fn).read_text(encoding='utf8'));tr=[x for x in d['trace'] if x['t']>=440];ev=d['program']['chronology'];end=tr[-1];miss=math.hypot(end['east']-T[0],end['north']-T[1]);bank=max(abs(x['roll_deg']) for x in tr);ax.plot([x['east']/1000 for x in tr],[x['north']/1000 for x in tr],color=color,lw=3 if '650' in fn else 2,label=f'{label}\n  max|bank|={bank:.1f}°, end IAS={end["ias"]:.0f}, target miss={miss:.1f} m',zorder=4 if '650' in fn else 3)
ax.plot([T[0]/1000],[T[1]/1000],'D',color='#d7263d',ms=10,label='recorded target',zorder=6);ax.plot([C[0]/1000],[C[1]/1000],'s',color='#ff4f9a',ms=8,zorder=6)
ax.annotate('bomb entry C',(C[0]/1000,C[1]/1000),xytext=(8,-18),textcoords='offset points',color='#a31559')
ax.set_xlim(51.75,52.85);ax.set_ylim(20.7,26.8);ax.set_aspect('equal');ax.grid(alpha=.25);ax.set_xlabel('east / km');ax.set_ylabel('north / km');ax.set_title('Real-JS comparison: early roll-in and rollout for high-speed terminal turn');ax.legend(loc='upper left',fontsize=8.6)
out=HERE/'out'/'auto_program_test'/'preroll_compare.png';fig.savefig(out,dpi=160);print(out)
