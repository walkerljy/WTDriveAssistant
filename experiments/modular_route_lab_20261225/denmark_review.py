"""Compare Denmark offline traces; pass a run name to draw the two routes."""
import json,sys
import numpy as np
from denmark_detour import AIR,dist,ct
folder=ct.ROOT/'flight_records/sim'
base=folder/'tracking-denmark3-unified-1798373023563436300.json'
files={'base':base}
for path in sorted(folder.glob('tracking-denmark3-arc*.json')):
    files[path.stem.split('denmark3-')[1].rsplit('-',1)[0]]=path

def stats(key):
    path=files[key];data=json.loads(path.read_text(encoding='utf8'));rows=data['trace']
    pos=np.array([[a['east'],a['north']] for a in rows]);segment=np.array([a['stage'] for a in rows]);phase=np.array([a['phase'] for a in rows]);mid=np.isin(segment,['AB','BC','CD','DE','EF','减速圈','FG']);d=np.linalg.norm(pos[:,None]-AIR,axis=2).min(1)
    if not mid.any():print(key,data['reason']);return
    arc=[a for a in rows if a['phase']=='绕行圆弧'];length=np.linalg.norm(np.diff(pos,axis=0),axis=1).sum()
    print(key,path.stem.split('-')[-1],data['final_phase'],max(a['drops'] for a in rows),round(rows[-1]['t'],2),round(length,1),round(dist(pos),1),*[round(d[segment==s].min(initial=1e6)) for s in ('AB','BC','CD','DE','EF')],round(min(a['agl'] for a,i in zip(rows,mid) if i),1),round(max([abs(a['cross']) for a in arc] or [0]),1),round(np.degrees(max([abs(a['roll']) for a in arc] or [0])),1),round(sum(np.diff([a['t'] for a in rows])[d[:-1]<5000]),1))
    return pos/1000,segment,d/1000
if len(sys.argv)==1:
    print('id stamp end commands seconds metres min AB BC CD DE EF AGL arcCross bank secondsInside')
    for key in files:stats(key)
else:
    import matplotlib as mpl
    mpl.use('Agg');import matplotlib.pyplot as plt
    mpl.rcParams.update({'font.sans-serif':['Microsoft YaHei'],'axes.unicode_minus':False,'font.size':11})
    old,_,_=stats('base');new,stage,d=stats(sys.argv[1]);fig,axes=plt.subplots(1,2,figsize=(13,7.7),gridspec_kw={'left':.07,'right':.98,'bottom':.15,'top':.86,'wspace':.21});fig.patch.set_facecolor('#f5f8fc')
    fig.suptitle('丹麦 03   |   同一目标，两条闭环模拟航迹',fontsize=19,weight='bold')
    colors=['#74879d','#0368be','#008367'];paths=[old,new[:np.where(stage=='DE')[0][0]+1],new[np.where(stage=='DE')[0][0]:]]
    for ax,bounds,title in zip(axes,[(-13,69,-54,38),(-6,20,-52,-26)],['全程视图 · 东侧起降','中部机场 · 切线与圆弧衔接']):
        ax.set(xlim=bounds[:2],ylim=bounds[2:],xlabel='东向 / km',ylabel='北向 / km',aspect='equal');ax.set_title(title,pad=12);ax.grid(alpha=.16)
        for center in AIR/1000:
            ax.add_patch(plt.Circle(center,5,color='#de4938',alpha=.16));ax.add_patch(plt.Circle(center,5,fill=False,color='#bf463c'));ax.add_patch(plt.Circle(center,6,fill=False,color='#bf463c',ls=':'));ax.scatter(*center,c='#b13425',marker='x',s=56)
        for i,(p,c,label) in enumerate(zip(paths,colors,['原航线','新去程','新返程'])):ax.plot(*p.T,color=c,lw=1.9,ls='--' if i==0 else '-',label=label)
        ax.scatter(3.225,-45.065,marker='*',color='#eb9115',s=155,zorder=5);ax.annotate('目标 D',(3.225,-45.065),xytext=(10,-16),textcoords='offset points');ax.legend(loc='upper left',framealpha=.95)
    ax=axes[1];ax.annotate('机场中心',(10.809,-38.839),xytext=(8,-15),textcoords='offset points');p=new[d.argmin()];ax.annotate(f'最近 {d.min():.2f} km',p,xytext=(-5,-34),arrowprops={'arrowstyle':'->','color':'#008367'},color='#008367')
    axes[0].annotate('起降机场',(59.73,27.24),xytext=(-80,14),textcoords='offset points');fig.supxlabel('红色实线：5 km 禁入圈    /    虚点线：6 km 参考圈    /    机场来自截图估算，非同局实测；西侧机场在图外，已计入检查',fontsize=10)
    fig.savefig(ct.ROOT/'archive/reports/terrain/Denmark-detour.png',dpi=150)
