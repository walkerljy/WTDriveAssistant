"""画不同海拔下实测的坡度/提前改出/半径，与500–4587m拟合式。"""
import json
from pathlib import Path
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
HERE=Path(__file__).resolve().parent
rows=json.loads((HERE/'out'/'local_turn_alt'/'altitude_selected_summary.json').read_text(encoding='utf8'))
H=np.array([r['altitude_target'] for r in rows]);bank=np.array([r['bank_cmd'] for r in rows]);lead=np.array([r['lead_command'] for r in rows]);R=np.array([r['Rmedian'] for r in rows]);ias=np.array([r['IASmedian'] for r in rows])
fig,axs=plt.subplots(2,2,figsize=(14,9),constrained_layout=True)
ax=axs[0,0];xx=np.linspace(500,4586.56,200);c=[55.086745,1.98484853e-3,7.12370126e-7];ax.plot(xx,np.polyval(c[::-1],xx) if False else c[0]+c[1]*xx+c[2]*xx*xx,color='#2563eb',label='fit 500–4587 m');ax.scatter(H,bank,color='#dc2626',zorder=4,label='selected measured run');ax.axhline(80,color='#6b7280',ls='--',label='≈80° saturation command >4600 m');ax.set_xlabel('altitude MSL / m');ax.set_ylabel('commanded bank / deg');ax.set_title('Required commanded bank for target IAS600, R≈2 km');ax.grid(alpha=.25);ax.legend(fontsize=8)
ax=axs[0,1];xx=np.linspace(500,4586.56,200);c=[7.85549037,1.90858449e-4,1.28298015e-7];ax.plot(xx,c[0]+c[1]*xx+c[2]*xx*xx,color='#2563eb',label='fit 500–4587 m');ax.scatter(H,lead,color='#dc2626',zorder=4,label='measured tuned trigger remaining angle');ax.set_xlabel('altitude MSL / m');ax.set_ylabel('rollout trigger remaining heading / deg');ax.set_title('Empirical early-rollout angle vs altitude');ax.grid(alpha=.25);ax.legend(fontsize=8)
ax=axs[1,0];ax.plot(H,R,'o-',color='#ea580c');ax.axhline(2,color='#333',ls='--',label='R target 2.000 km');ax.fill_between([0,6200],1.96,2.04,color='#22c55e',alpha=.13,label='±2%');ax.set_xlabel('altitude MSL / m');ax.set_ylabel('steady-turn radius median / km');ax.set_title('Radius floor rises above ~4800 m');ax.grid(alpha=.25);ax.legend(fontsize=8);ax.set_xlim(400,6100)
ax=axs[1,1];ax.plot(H,ias,'o-',color='#7c3aed');ax.axhline(600,color='#333',ls='--',label='autothrottle speed target 600');ax.set_xlabel('altitude MSL / m');ax.set_ylabel('steady-window median IAS / km/h');ax.set_title('Speed sag while near R2 at high load');ax.grid(alpha=.25);ax.legend(fontsize=8)
out=HERE/'out'/'local_turn_alt'/'altitude_calibration.png';fig.savefig(out,dpi=150);print(out)
