"""400 nominal E ground checks on the same Denmark fixture, not 400 flights."""
import csv
import contextlib
import io
from copy import copy
from types import SimpleNamespace
import numpy as np
from check_airport_e import ct, AirportPilot, WAIT, FIELDS, STRIPS, clearance
from src.flight_v2.airport_routes import capsule_outline, LIMIT


class Checked(Exception):pass


class Survey(AirportPilot):
    def begin_ground(self,joy):
        origin=np.array(FIELDS[1]);rows=[]
        for i in range(20):
            for j in range(20):
                x,y=j-9.5,9.5-i
                point=origin+1000*np.array([x,y]);gap=clearance(STRIPS,[point]);status='禁区内'
                if gap>LIMIT:
                    p=copy(self);p.preflight_pool=ct.rr.InlineSolver()
                    p.raw=SimpleNamespace(objects=self.raw.objects[:-1]+[dict(type='bombing_point',x=float((point[0]+65536)/131072),y=float((65536-point[1])/131072))])
                    with contextlib.redirect_stdout(io.StringIO()):
                        AirportPilot.begin_ground(p,joy)
                    assert not joy.engine_on and p.preflight_job is None
                    targets=p.available_targets(p.previous,p.raw.objects)
                    assert len(targets)==1 and np.linalg.norm(point-[targets[0].east,targets[0].north])<.01
                    status='等待重试' if p.stage==WAIT else ('绕行可行' if p.back.side else '直连可行')
                rows.append((f'{i:02}{j:02}',x,y,round(gap,2),status))
        draw(rows);raise Checked


def draw(rows):
    import matplotlib as mpl
    mpl.use('Agg')
    import matplotlib.pyplot as plt
    from matplotlib.patches import Patch,Rectangle
    from collections import Counter
    mpl.rcParams.update({'font.sans-serif':['Microsoft YaHei'],'axes.unicode_minus':False})
    out=ct.ROOT/'archive/reports/terrain/Denmark-9km-preflight'
    with out.with_suffix('.csv').open('w',encoding='utf-8-sig',newline='') as f:
        w=csv.writer(f);w.writerow(['行列','相对东km','相对北km','目标距跑道m','地面预检']);w.writerows(rows)
    colors={'禁区内':'#e7ebef','等待重试':'#ae581d','直连可行':'#087367','绕行可行':'#285c9f'}
    counts=Counter(r[-1] for r in rows);print(counts)
    fig,ax=plt.subplots(figsize=(11,10.7));fig.subplots_adjust(top=.90,bottom=.135,left=.08,right=.97)
    ax.set(aspect='equal',xlim=(-11,11),ylim=(-10.2,10.2),xticks=range(-10,11,2),yticks=range(-10,11,2),xlabel='相对东向（km）',ylabel='相对北向（km）')
    for k,x,y,gap,status in rows:
        ax.add_patch(Rectangle((x-.5,y-.5),1,1,fc=colors[status],ec='white',lw=.8))
        if status!='禁区内':ax.text(x,y,k,color='white',fontsize=8,weight='bold',ha='center',va='center')
    outline=(np.array(capsule_outline(STRIPS[1]))-FIELDS[1])/1000
    ax.plot(*outline.T,color='#be2739',lw=2.5)
    ax.plot([-1.6,1.6],[0,0],'o-',color='#8a1623',lw=4)
    ax.text(0,-.85,'模拟跑道 3.2 km',ha='center',color='#8a1623',size=12)
    ax.annotate('',xy=(0,9),xytext=(0,0),arrowprops=dict(arrowstyle='<->',color='#8a1623',lw=1.7))
    ax.text(.3,4.5,'9 km',color='#8a1623',size=13)
    fig.suptitle('丹麦中部机场  |  9 km 跑道胶囊区 · 地面全程预检',fontsize=19,weight='bold',y=.976)
    fig.text(.5,.925,'20 × 20 km，间隔 1 km  ·  红线为禁入边界，格中数字为行列编号',ha='center')
    fig.legend(handles=[Patch(color=v,label=f'{k}  {counts[k]}') for k,v in colors.items()],loc='lower center',bbox_to_anchor=(.5,.044),ncol=4,frameon=False,fontsize=12)
    fig.text(.5,.024,'机场中心来自截图估算，跑道方向为模拟设定。颜色表示规划结果，不代表逐点闭环飞行。',ha='center',color='#45576b')
    fig.savefig(out.with_suffix('.png'),dpi=155)


if __name__=='__main__':
    try:ct.run('denmark3','survey9',Survey,enemy_xy=FIELDS)
    except Checked:pass
