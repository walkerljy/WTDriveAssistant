"""Plot the standalone JS game's half-loop trials. Run flight.cjs first."""
import sys,json,csv,math
from pathlib import Path
import numpy as np
import matplotlib as mpl
mpl.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.ticker import MultipleLocator
root=Path(__file__).resolve().parents[2];sys.path.insert(0,str(root))
from tools.compass.impact_prediction import predict_impact,GRAVITY_M_S2 as g
out=Path(__file__).parent/'out';save=root/'archive/reports/validation';save.mkdir(exist_ok=True,parents=True)
summary=json.loads((out/'summary.json').read_text()); cases=[]
def load(n):return json.loads((out/f'{n}.json').read_text())

def replay(rows, target):
 # Replay recorded states in order at the simulator's 20 Hz control rate.
 # No look-ahead, no changes to the flight path and no game input.
 for frame in rows[::5]:
  if frame['phase']!=1 or frame['vx']<=0:continue
  point=predict_impact(frame['h'],0,frame['tas']/3.6,frame['vy'],lambda x,y:0)
  if point is None:continue
  error=math.dist((frame['x']+point[1],frame['y']+point[0]),target)
  if error<40:
   return dict(event='simulated_release',time_s=frame['t'],error_m=error)
 return dict(event='no_release')

if '--replay' in sys.argv:
 import argparse
 parser=argparse.ArgumentParser(description='Offline only: fixed half-loop replay, target in local game metres')
 parser.add_argument('--replay',type=float,required=True,metavar='FORWARD_M')
 parser.add_argument('--offset',type=float,default=0.,metavar='LATERAL_M')
 opts=parser.parse_args()
 if not all(map(math.isfinite,(opts.replay,opts.offset))):parser.error('finite target required')
 print(json.dumps(replay(load(4),(opts.replay,opts.offset))))
 sys.exit(0)

for s in summary:
 if not s['valid']:continue
 rows=load(s['n']);r=[a for a in rows if a['phase']==1 and a['vx']>0]
 for a in r:
  a['duration']=(a['vy']+math.sqrt(a['vy']**2+2*g*a['h']))/g
  a['range']=a['vx']*a['duration'];a['total']=a['range']+a['x']
 best=max(r,key=lambda a:a['range']);early=max(r,key=lambda a:a['total']);s.update(best=best,early=early,farthest=max(a['x'] for a in rows),top=max(a['h'] for a in rows))
 for a in (best,early):
  check=predict_impact(a['h'],0,a['tas']/3.6,a['vy'],lambda x,y:0)
  assert check and abs(check[1]-a['range'])<.03
 cases.append(s)
with (save/'IL28-halfloop.csv').open('w',encoding='utf-8-sig',newline='') as f:
 w=csv.writer(f);w.writerow('目标载荷G 峰值G 最低IAS 最高离地m 过顶秒 滚正秒 评价口径 离机秒 航迹角度 俯仰角度 离地m IAS TAS 离机距离m 拉起至落点m 飞机最远前进m 弹飞行秒'.split())
 for s in cases:
  for k,label in [('best','离机最远'),('early','拉起至落点最远')]:
   b=s[k];w.writerow([s['n'],round(s['peak'],3),round(s['minIAS'],2),round(s['top'],2),s['rollAt'],s['levelAt'],label,*[round(b[v],3) for v in ('t','gamma','pitch','h','ias','tas','range','total')],round(s['farthest'],2),round(b['duration'],2)])
champ=max(cases,key=lambda s:s['best']['range']);far=max(cases,key=lambda s:s['early']['total']);moderate=next(s for s in cases if s['n']==4.0);print('passed',len(cases),'best',champ['best'],'max total',far['early']);print('level',predict_impact(100,0,700/3.6*math.exp(100/18000),0,lambda x,y:0))
mpl.rcParams.update({'font.sans-serif':['Microsoft YaHei'],'axes.unicode_minus':False,'font.size':11});navy='#102c44';blue='#006db2';gold='#c35415';green='#008071';fig,axs=plt.subplots(2,1,figsize=(14,10));fig.subplots_adjust(left=.078,right=.965,top=.855,bottom=.1,hspace=.42);fig.patch.set_facecolor('#f5f8fa');fig.text(.054,.943,'轰五  /  低空拉起、半筋斗与滚正返航',size=23,weight='bold',color=navy);fig.text(.055,.9,'离地 100 m   ·   表速 700 km/h   ·   无风平地   ·   蓝线为飞机水平投影的侧视轨迹，橙线为项目无阻力落点模型',size=12,color=navy)
for ax,s,b,label0 in zip(axs,[moderate,champ],[moderate['best'],champ['best']],['4G参考样本 · 极限结果取决于近失速飞控','离机距离的数值上界 · 不宜视作实用值']):
 rows=load(s['n']);at=lambda t:min(rows,key=lambda a:abs(a['t']-t));crest=at(s['rollAt']);upright=at(s['levelAt']);nearest=max(rows,key=lambda a:a['x'])
 ax.set(xlim=(-.6,7),ylim=(-.23,2.92),ylabel='离地高度 / km');ax.xaxis.set_major_locator(MultipleLocator(1));ax.grid(alpha=.16);ax.axhline(0,color='#839ba5');ax.spines[:].set_visible(False)
 ax.set_title(label0+f"    ·    目标载荷 {s['n']} g    /    全程最低表速 {s['minIAS']:.0f} km/h",loc='left',color=navy,weight='bold',pad=9)
 def xy(a):return a['x']/1000,a['h']/1000
 for k,color in [(0,blue),(1,blue),(2,green),(3,green)]:
  ps=[xy(a) for a in rows if a['phase']==k];ax.plot(*zip(*ps),color=color,lw=2.6)
 tt=np.linspace(0,b['duration'],300);xx=(b['x']+b['vx']*tt)/1000;yy=(b['h']+b['vy']*tt-.5*g*tt**2)/1000;ax.plot(xx,yy,color=gold,lw=2.3,ls='--');ax.scatter(*xy(b),s=70,color=gold,zorder=5);ax.scatter(xx[-1],0,marker='*',s=180,color=gold,zorder=5)
 def label(a,text,dx,dy,color):
  ax.scatter(*xy(a),s=28,color=color,zorder=4);ax.annotate(text,xy(a),xytext=(dx,dy),textcoords='offset points',color=color,va='center',ha='left' if dx>=0 else 'right',arrowprops=dict(arrowstyle='-',color=color,lw=.9),fontsize=10)
 label(at(0),'拉起',-8,33,blue);label(b,f"离机 {b['h']:.0f} m\n航迹角 {b['gamma']:.1f}°",-44,33,gold);label(crest,f"倒飞过顶 {crest['h']:.0f} m",28,13,blue);label(upright,'滚正',-34,24,green)
 ax.annotate('',xy=xy(rows[-5]),xytext=xy(rows[-190]),arrowprops=dict(arrowstyle='-|>',color=green,mutation_scale=17,lw=2));ax.annotate('返航',xy=xy(rows[-5]),xytext=(0,-17),textcoords='offset points',color=green)
 ax.text(xx[-1],.17,f'落点 {xx[-1]:.2f} km',ha='center',color=gold,weight='bold');ax.annotate('',xy=(xx[-1],-.115),xytext=(xx[0],-.115),arrowprops=dict(arrowstyle='<->',color=gold));ax.text((xx[0]+xx[-1])/2,-.115,f" 离机后 {b['range']/1000:.3f} km ",ha='center',va='center',color=gold,backgroundcolor='white')
 ax.text(.98,.88,f"飞机最远前进 {s['farthest']/1000:.2f} km\n离机至落地 {b['duration']:.1f} s",transform=ax.transAxes,ha='right',va='top',color=navy)
 axs[-1].set_xlabel('相对拉起点的前向距离 / km');fig.text(.055,.021,'离线模型试算  |  横纵比例不同。飞机使用项目拟合气动模型，弹体只受重力；未模拟开舱、分离、挂载质量变化或结构破坏。',color='#526577',fontsize=10);fig.savefig(save/'IL28-halfloop.png',dpi=145)
