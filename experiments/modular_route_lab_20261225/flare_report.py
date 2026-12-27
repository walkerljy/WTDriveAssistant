"""Summarize full flight traces, including the first impact physics substep."""
import csv,json
from pathlib import Path
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt

root=Path(__file__).parent/'out'/'flare_matrix'
heights=[10,15,20,25,30]
names=['越南 10469','越南 26975','丹麦 11941①','丹麦 11941②','丹麦 27944']
def read(p):return json.loads(p.read_text(encoding='utf8'))
results=[]
for h in heights:
    for i,name in enumerate(names,1):
        p=root/str(h)
        d=read(p/f'{i}-trace.json')
        assert read(p/f'{i}-marks.json')['marks']==read(root.parent/'chain_sim'/'free_f'/f'{i}-marks.json')['marks']
        rows=[r for r in d['trace'] if 'remaining' in r]
        assert all(r['phase']!='复飞' for r in rows)
        flare=next(r for r in rows if r['phase']=='拉平')
        assert all(r['brake'] for r in rows if r['t']>=flare['t'])
        contact=read(p/f'{i}-contact.json')
        air=max((r for r in rows if r['t']<contact['time']-1e-6),key=lambda r:r['t'])
        assert 0<contact['time']-air['t']<.051
        stop=d['reason'].startswith('stopped')
        end=rows[-1]
        margin=air['remaining']-(contact['time']-air['t'])*air['tas']/3.6
        bounces=sum(a['ground'] and not b['ground'] for a,b in zip(rows,rows[1:]))
        row=[h,name,'停稳' if stop else d['reason'],round(flare['agl'],2),round(contact['time']-flare['t'],2),round(contact['sink'],3),round(air['ias'],1),round(margin),round(margin-end['remaining']) if stop else '',round(end['remaining']) if stop else '',bounces,round(end['flaps']) if stop else '',round(air['cross'],1)]
        print(*row);results.append(row)
with (root/'拉平试验.csv').open('w',encoding='utf-8-sig',newline='') as f:
    w=csv.writer(f);w.writerow(['设定高度m','任务','结果','实际开始AGL_m','拉平至接地s','接地下沉率m/s','接地前IAS_kmh','接地剩余跑道估算m','滑跑估算m','停稳剩余跑道m','弹跳次数(20Hz)','停稳襟翼%','接地前左偏m']);w.writerows(results)
plt.rcParams.update({'font.family':'Microsoft YaHei','axes.unicode_minus':False})
fig,axes=plt.subplots(1,2,figsize=(11.8,4.8),layout='constrained')
for i,name in enumerate(names):
    rr=results[i::5];col=['#006884','#43a6b4','#b95416','#e98f25','#894213'][i]
    for ax,k in zip(axes,(5,9)):
        ax.plot(heights,[r[k] if r[k]!='' else float('nan') for r in rr],marker='o',ms=5,c=col,label=name,lw=1.8)
        ax.set_xticks(heights);ax.set_xlabel('开始拉平的雷达高度（米）');ax.grid(alpha=.2)
axes[0].axhline(5,c='#c44747',ls='--',lw=1);axes[0].axhline(.3,c='#428245',ls='--',lw=1)
axes[0].set_ylim(bottom=0);axes[0].set_title('触地瞬间下沉率（米/秒） · 虚线为 5 和 0.3')
axes[1].set_title('停稳后距跑道远端（米） · 未停稳不绘点');axes[1].legend(fontsize=8)
fig.suptitle('IL-28  |  5° 下滑 · 50 米切雷达 · 拉平时持续刹车 · 不复飞',fontsize=15)
fig.savefig(root/'拉平对照.png',dpi=145)
