"""Compare the same Vietnam recorded task at nine flare heights."""
from pathlib import Path
import json
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt

root = Path(__file__).parent/'out'/'flare_matrix'
def read(p):
    return json.loads(p.read_text(encoding='utf8'))

heights = list(range(10, 51, 5))
rates = []
for h in heights:
    folder = root/str(h)
    assert read(folder/'1-marks.json')['marks'] == read(root/'10'/'1-marks.json')['marks']
    contact = read(folder/'1-contact.json')
    d = read(folder/'1-trace.json')
    rows = [r for r in d['trace'] if 'remaining' in r]
    first = next(r for r in rows if r['phase']=='拉平')
    air = max((r for r in rows if r['t'] < contact['time']-1e-6),key=lambda r:r['t'])
    assert 0 < contact['time']-air['t'] < .051
    assert not any(r['phase']=='复飞' for r in rows)
    assert all(r['brake'] for r in rows if r['t']>=first['t'])
    end = rows[-1]
    bounces = sum(a['ground'] and not b['ground'] for a,b in zip(rows,rows[1:]))
    rates.append(contact['sink'])
    print(h,d['reason'],*[round(v,3) for v in (first['agl'],contact['time']-first['t'],contact['sink'],air['ias'],air['remaining'],end['remaining'],end['ias'],end['flaps'],bounces)])

plt.rcParams.update({'font.family':'Microsoft YaHei','axes.unicode_minus':False})
fig,ax=plt.subplots(figsize=(10,4.6),layout='constrained')
ax.plot(heights,rates,'o-',color='#11757b',lw=2.5)
ax.axhline(5,color='#b44330',ls='--',label='模型撞地阈值 5 m/s')
ax.axhline(.3,color='#387647',ls=':',label='目标 0.3 m/s')
for h,r in zip(heights,rates):
    ax.annotate(f'{r:.2f}',(h,r),xytext=(0,10),textcoords='offset points',ha='center',color='#193849')
ax.set(xticks=heights,ylim=(0,6.2),xlabel='开始拉平的设定高度（米）',ylabel='接地瞬间下沉率（米/秒）')
ax.set_title('越南 10469   /   IL-28 单任务拉平高度对照',loc='left',fontsize=15)
ax.legend(frameon=False,loc='upper right');ax.grid(axis='y',alpha=.15)
fig.savefig(root/'越南10469-九档拉平.png',dpi=145)
