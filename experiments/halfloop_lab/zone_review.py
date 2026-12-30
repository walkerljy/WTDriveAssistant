"""Offline replay of the existing game lab. No runtime, joystick or game control."""
from pathlib import Path
import sys,json,csv,math
import numpy as np
import matplotlib as mpl
mpl.use('Agg')
import matplotlib.pyplot as plt
root=Path(__file__).resolve().parents[2];sys.path.insert(0,str(root))
from src.flight_v2.airport_routes import clearance,capsule_outline,LIMIT
from tools.compass.impact_prediction import predict_impact
base=Path(__file__).parent/'out';dest=root/'archive/reports/validation';dest.mkdir(parents=True,exist_ok=True)
fields=[((e-1600,n),(e+1600,n)) for e,n in [(-54007,-39919),(10809,-38839),(40768,-37831)]]
origin=np.mean(fields[1],axis=0);entries=json.loads((base/'summary.json').read_text());results=[];samples=[]
# Preserve the lab's pre-existing maximum free-flight sample for each trace.
with (dest/'IL28-halfloop.csv').open(encoding='utf-8-sig') as f:
    ref={float(r['目标载荷G']):float(r['离机秒']) for r in csv.DictReader(f) if r['评价口径']=='离机最远'}
for case in entries:
    if not case['valid']:continue
    rows=json.loads((base/f"{case['n']}.json").read_text());p=np.array([(a['x'],a['y']) for a in rows]);b=min(rows,key=lambda a:abs(a['t']-ref[case['n']]))
    hit=predict_impact(b['h'],0,b['tas']/3.6,b['vy'],lambda x,y:0)
    assert hit is not None and abs(b['y'])<.001
    offset=b['x']+hit[1];p[:,0]-=offset
    for name,axis,edge in [('北侧',np.array([0.,-1.]),origin+[0,LIMIT]),('东端',np.array([-1.,0]),origin+[1600+LIMIT,0])]:
        for depth in (500,1000,2000,3000,3500,4000):
            goal=edge+axis*depth
            track=goal+p[:,0,None]*axis+p[:,1,None]*np.array([axis[1],-axis[0]])
            margin=clearance(fields,track)-LIMIT
            assert abs(clearance(fields,[goal])-(LIMIT-depth))<.001
            results.append((case['n'],name,depth,round(margin,2),margin>0))
            if case['n']==4 and depth in (2000,4000):samples.append((name,depth,track-origin,goal-origin,margin))
with (dest/'IL28-zone-review.csv').open('w',encoding='utf-8-sig',newline='') as f:
    w=csv.writer(f);w.writerow(['模拟组','位置','目标在界内m','飞机最小边界余量m','机动段未入区']);w.writerows(results)
print('cases',len(results));
for depth in sorted({r[2] for r in results}):
    print(depth,[(name,sum(r[4] for r in results if r[1]==name and r[2]==depth)) for name in ['北侧','东端']])
mpl.rcParams.update({'font.sans-serif':['Microsoft YaHei'],'axes.unicode_minus':False})
fig,axes=plt.subplots(2,2,figsize=(12,8.5));fig.subplots_adjust(left=.08,right=.975,top=.855,bottom=.13,hspace=.42,wspace=.23);fig.patch.set_facecolor('#f4f7fb')
outline=(np.asarray(capsule_outline(fields[1]))-origin)/1000
for ax,(name,depth,track,goal,margin) in zip(axes.flat,samples):
    print(name,depth,margin)
    ax.fill(*outline.T,color='#fce5df');ax.plot(*outline.T,color='#c53929',lw=2)
    if name=='北侧':ax.set(xlim=(-3.7,3.7),ylim=(4.4,13.2))
    else:ax.set(xlim=(5.9,14.8),ylim=(-3.7,3.7))
    ax.set_aspect('equal',adjustable='datalim');ax.grid(alpha=.2);ax.set_axisbelow(True)
    pt=track/1000;cut=np.argmin(np.linalg.norm(track-goal,axis=1))
    ax.plot(*pt[:cut+1].T,c='#1263a5',lw=5);ax.plot(*pt[cut:].T,c='#07a483',lw=2.3)
    ax.scatter(*(goal/1000),marker='*',s=175,c='#9c381b',zorder=5)
    ax.set_title(f'{name} · 界内 {depth/1000:g} km   |   '+(f'未入区，余 {margin:.0f} m' if margin>0 else f'越界 {-margin:.0f} m'),color='#087264' if margin>0 else '#b73125',weight='bold')
    ax.set_ylabel('北向 / km');ax.set_xlabel('东向 / km')
fig.suptitle('丹麦模拟跑道  /  半筋斗机动与 9 km 胶囊区',fontsize=20,weight='bold',y=.975)
fig.text(.5,.907,'同一条 4 g 模拟轨迹   ·   蓝：去程   绿：折返（俯视部分重叠）   星：模拟落点   红：禁区边界',ha='center',fontsize=12)
fig.text(.5,.028,'坐标相对中部跑道中心。平地、无风、无弹阻；只检查机动段，不含机场起降与航路接入。',ha='center',fontsize=10)
fig.savefig(dest/'IL28-zone-review.png',dpi=150)
