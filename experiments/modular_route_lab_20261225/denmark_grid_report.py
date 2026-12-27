"""Audit simulated Denmark grid traces and export a UTF-8 CSV and diagram."""
import csv,json,math as m
import matplotlib as mpl
mpl.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.patches import Rectangle,Circle
from denmark_grid import OUT,points,ct,AIR,O,np
REPORT=ct.ROOT/'archive/reports/terrain'
rows=[];categories=['目标排除','直连通过','绕行通过','航迹越界','未完成'];colors=['#e9edf2','#137666','#1d5caa','#bf3c28','#976300']
for k,d in points.items():
    row=json.loads((OUT/f'{k}.json').read_text());p=row['plan'];x,y=(d-O)/1000
    assert (row['east'],row['north'])==tuple(d) and (p is None)==(m.dist(d,O)<=5000)
    line=[k,x,y,*d,round(row['distance'],2)]
    if not p:rows.append(line+[categories[0]]+['']*14);continue
    z=json.loads((OUT/f'{k}-result.json').read_text(encoding='utf8'));data=json.loads((OUT.parent/z['trace']).read_text(encoding='utf8'));t=data['trace']
    assert all(m.dist(a['target'],d)<.1 for a in t if a['target'] is not None)
    assert max(b['t']-a['t'] for a,b in zip(t,t[1:]))<.051
    pos=np.array([[a['east'],a['north']] for a in t]);ds=np.linalg.norm(pos[:,None]-AIR,axis=2).min(1)
    assert -.01<ds.min()-z['gap']<.1
    h=p['back']['side'];cat=4 if not z['stopped'] or z['drops']!=2 else (3 if z['gap']<=5000 else 1+int(bool(h)))
    rows.append(line+[categories[cat],p['deg'],{0:'直接',1:'顺时针',-1:'逆时针'}[h],p['back']['r'],round(p['gap'],1),round(z['gap'],1),z['closest'],round(z['inside'],2),round(z['agl'],1),round(z['length']/1000,2),round(z['duration'],2),z['drops'],z['stopped'],z['frames'],z['trace']])
header='编号 相对东km 相对北km 东坐标m 北坐标m 目标距机场m 结果 CD航向度 返航方案 绕行半径m 规划最小间距m 模拟全程最小间距m 最近航段 圈内秒数估计 航路最低AGL米 水平航程km 模拟秒数 投放指令数 停稳 帧数 轨迹文件名'.split()
assert len(rows)==100 and all(len(r)==len(header) for r in rows)
with (REPORT/'Denmark-grid100.csv').open('w',encoding='utf-8-sig',newline='') as f:
    w=csv.writer(f);w.writerow(header);w.writerows(rows)
active=[r for r in rows if r[7]!=''];counts=[sum(r[6]==c for r in rows) for c in categories];print(counts)
for r in active:print(r[0],r[6],r[7:15],r[-1]);
print('frames',sum(r[-2] for r in active),'minAGL',min(r[14] for r in active))
mpl.rcParams.update({'font.sans-serif':['Microsoft YaHei'],'axes.unicode_minus':False})
fig,ax=plt.subplots(figsize=(9.6,10.3));fig.subplots_adjust(left=.10,right=.97,bottom=.13,top=.915);ax.set(aspect='equal',xlim=(-5,5),ylim=(-5,5),xticks=np.arange(-4.5,5,1),yticks=np.arange(-4.5,5,1),xlabel='相对机场中心 · 东向（km）',ylabel='北向（km）')
for r in rows:
    i=categories.index(r[6]);x,y=r[1:3];ax.add_patch(Rectangle((x-.5,y-.5),1,1,fc=colors[i],ec='white',lw=1.8))
    if i:
        ax.text(x,y+.065,f'{r[11]/1000:.3f}',ha='center',va='center',color='white',size=12,weight='bold');ax.text(x,y-.225,'#'+r[0],color='white',size=8,ha='center')
    else:ax.text(x,y,'×',color='#9ca9b7',ha='center',va='center',size=13)
ax.add_patch(Circle((0,0),5,fill=False,ls='--',ec='#d95646',lw=1.4));ax.scatter(0,0,marker='+',s=110,color='#b13425')
fig.suptitle('丹麦中部机场   |   100 个目标点离线测试',fontsize=18,weight='bold',y=.98);fig.text(.5,.939,'格内数值为全程距最近机场的水平距离（km）  ·  红色虚线为 5 km 禁入边界',ha='center',size=11)
fig.legend([Rectangle((0,0),1,1,color=colors[i]) for i,c in enumerate(counts) if c],[f'{categories[i]} {c}' for i,c in enumerate(counts) if c],loc='lower center',ncol=5,bbox_to_anchor=(.5,.045),frameon=False)
fig.text(.5,.024,'三座机场均按截图估算坐标核验；灰格只做目标筛选，不执行飞行。',ha='center',color='#526478');fig.savefig(REPORT/'Denmark-grid100.png',dpi=145)
