"""Audit saved 20 km experiment traces; cache only validated trace summaries."""
from pathlib import Path
import os, json, csv, math, collections, sys
import concurrent.futures as cf
import numpy as np
ROOT=Path(__file__).resolve().parents[2]
DIR=ROOT/'flight_records/sim/denmark-grid400';REPORT=ROOT/'archive/reports/terrain'
AIR=np.array([[-54007,-39919],[10809,-38839],[40768,-37831]])
ACCEPT=80  # Actual route AGL, not the planner's terrain allowance.
keys=[f'{i:02}{j:02}' for i in range(20) for j in range(20)]
def load(path):return json.loads(path.read_text(encoding='utf8'))
def audit(k,lift=False):
    i,j=int(k[:2]),int(k[2:]);p=load(DIR/f'{k}.json');d=AIR[1]+[j*1000-9500,9500-i*1000];plan=p['plan']
    assert tuple(d)==(p['east'],p['north']) and (plan is None)==(math.dist(d,AIR[1])<=5000)
    if not plan:return None
    folder=DIR.with_name(DIR.name+'-lift') if lift and plan['back']['side'] else DIR
    path=folder/f'{k}-result.json'
    if not path.exists():return 'missing'
    z=load(path);source=DIR.parent/z['trace'];cache=folder/f'{k}-audit.json'
    if cache.exists() and cache.stat().st_mtime_ns>max(source.stat().st_mtime_ns,path.stat().st_mtime_ns,Path(__file__).stat().st_mtime_ns):return load(cache)
    t=load(source)['trace'];assert len(t)==z['frames'] and math.dist(t[0]['target'],d)<.1
    assert all(math.dist(a['target'],d)<.1 for a in t if a['target'] is not None)
    dt=np.diff([a['t'] for a in t]);assert np.all((dt>0)&(dt<.051))
    pos=np.array([(a['east'],a['north']) for a in t]);v=np.diff(pos,axis=0);l2=(v*v).sum(1);gap=1e10;inside=0
    for o in AIR:
        w=o-pos[:-1];frac=(w*v).sum(1)/np.maximum(l2,1e-15);r=w-v*np.clip(frac,0,1)[:,None];ds=(r*r).sum(1);idx=int(ds.argmin())
        if ds[idx]<gap**2:gap=math.sqrt(ds[idx]);near=t[idx]
        if ds.min()<=5000**2:
            perp=w-frac[:,None]*v;span=np.sqrt(np.maximum(0,5000**2-(perp*perp).sum(1))/np.maximum(l2,1e-15));inside+=float(np.sum(dt*(np.clip(frac+span,0,1)-np.clip(frac-span,0,1))))
    assert abs(gap-z['gap'])<.01
    route=[a for a in t if a['stage'] in ('AB','BC','CD','DE','EF','减速圈','FG')]
    low=min(route,key=lambda a:a['agl']);assert abs(low['agl']-z['agl'])<.01
    arc=any(a['phase']=='绕行圆弧' for a in t);ok=z['stopped'] and t[-1]['ias']<15 and z['drops']==2 and not any(a['crashed'] for a in t)
    result=dict(**{**z,'inside':inside},arc=arc,ok=ok,near_phase=near['phase'],low_phase=low['phase'],low_stage=low['stage'],low_t=low['t'],low_seconds=.05*sum(a['agl']<100 for a in route),low80=sum(a['agl']<80 for a in route))
    cache.write_text(json.dumps(result,ensure_ascii=False),encoding='utf8');return result

def report(items,lift=False):
    name='Denmark-grid400-lift' if lift else 'Denmark-grid400-80m'
    import matplotlib as mpl
    mpl.use('Agg');import matplotlib.pyplot as plt
    from matplotlib.patches import Rectangle,Circle,Patch
    mpl.rcParams.update({'font.sans-serif':['Microsoft YaHei'],'axes.unicode_minus':False})
    fig,ax=plt.subplots(figsize=(14,15));fig.subplots_adjust(left=.073,right=.985,bottom=.124,top=.915)
    ax.set(aspect='equal',xlim=(-10,10),ylim=(-10,10),xticks=np.arange(-9.5,10),yticks=np.arange(-9.5,10),xlabel='相对东向（km）',ylabel='相对北向（km）')
    cats=['目标排除','直连通过','绕行通过',f'低于{ACCEPT}m','进入5km','未完成'];colors=['#e7edf2','#147267','#2559a3','#b1600a','#b62d38','#5e406d'];counts=collections.Counter();rows=[];valid=[]
    header='编号 相对东km 相对北km 东坐标m 北坐标m 目标距离m 结论 CD方向度 计划返航 绕行半径m 实际绕行 规划间距m 模拟最小间距m 最近航段 圈内秒数 航路最低离地m 最低阶段 最低时刻秒 低于100米秒数 航程km 总秒数 指令 停稳 帧数 轨迹文件 低于80米秒数'.split()
    for k,z in items.items():
        p=load(DIR/f'{k}.json');plan=p['plan'];x,y=(np.array([p['east'],p['north']])-AIR[1])/1000
        row=['D'+k,x,y,p['east'],p['north'],round(p['distance'],2)]
        if z is None:cat=0;row+=[cats[0]]+['']*(len(header)-7)
        else:
            cat=5 if not z['ok'] else 4 if z['gap']<=5000 else 3 if z['agl']<ACCEPT else 1+int(z['arc'])
            side=plan['back']['side'];row+=[cats[cat],plan['deg'],{0:'直接',1:'顺时针',-1:'逆时针'}[side],plan['back']['r'],z['arc'],round(plan['gap'],2),round(z['gap'],2),z['closest'],round(z['inside'],3),round(z['agl'],3),z['low_phase'],round(z['low_t'],2),round(z['low_seconds'],2),round(z['length']/1000,2),round(z['duration'],2),z['drops'],z['stopped'],z['frames'],z['trace']]
            row.append(round(z['low80']*.05,2))
            valid.append((k,z));assert len(row)==len(header)
        counts[cat]+=1;rows.append(row);ax.add_patch(Rectangle((x-.5,y-.5),1,1,fc=colors[cat],ec='white',lw=1.2))
        if z:
            ax.text(x,y+.10,f"{z['gap']/1000:.2f}",color='white',ha='center',va='center',fontsize=10,weight='bold');ax.text(x,y-.24,k+(' *' if z['arc'] else ''),color='white',ha='center',va='center',fontsize=7)
        else:ax.text(x,y,'×',ha='center',va='center',color='#91a1ad')
    assert len(valid)==320 and len(rows)==400
    with (REPORT/(name+'.csv')).open('w',encoding='utf-8-sig',newline='') as f:
        w=csv.writer(f);w.writerow(header);w.writerows(rows)
    ax.add_patch(Circle((0,0),5,fill=False,ec='#ea6555',ls='--',lw=1.5));ax.scatter(0,0,c='#be4b3a',marker='+',s=120)
    fig.suptitle('丹麦中部机场   |   20 × 20 km 离线闭环测试'+(' · 绕行高度重试' if lift else ''),fontsize=22,weight='bold',y=.982)
    fig.text(.5,.944,'格内数值：全程距最近机场的最小水平距离（km）    /    下方为行列编号，* 表示实际绕行',ha='center',size=13)
    fig.legend(handles=[Patch(color=colors[i],label=f'{c}  {counts[i]}') for i,c in enumerate(cats) if counts[i]],loc='lower center',bbox_to_anchor=(.5,.048),ncol=6,frameon=False,fontsize=12)
    fig.text(.5,.026,'红色虚线：5 km 禁入圈。灰格仅筛选。三座机场位置来自截图估算，并非同局遥测；净空不含起飞及最后进近。',ha='center',size=11)
    fig.savefig(REPORT/(name+'.png'),dpi=145)
    print('categories',counts,'frames',sum(z['frames'] for k,z in valid),'hours',sum(z['duration'] for k,z in valid)/3600)
    print('ok,arc,gap,agl',collections.Counter((z['ok'],z['arc'],z['gap']>5000,z['agl']>=ACCEPT) for k,z in valid))
    print('min gap',min((z['gap'],k,z['trace']) for k,z in valid),'min AGL',min((z['agl'],k,z['trace']) for k,z in valid))
    print('low phases',collections.Counter(z['low_phase'] for k,z in valid if z['agl']<ACCEPT))
    print('safety margins',sum(z['gap']<5200 for k,z in valid),sum(z['gap']<5500 for k,z in valid))
    print('problem points',[(k,z['closest'],round(z['gap']),round(z['agl'],2),z['ok']) for k,z in valid if not z['ok'] or z['gap']<=5000 or z['agl']<ACCEPT])
if __name__=='__main__':
    lift='--lift' in sys.argv
    with cf.ProcessPoolExecutor(3) as pool:items=dict(zip(keys,pool.map(audit,keys,[lift]*len(keys))))
    missing=[k for k,z in items.items() if z=='missing'];print('pending',len(missing))
    if not missing:report(items,lift)
