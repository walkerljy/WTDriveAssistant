"""诊断实机 record-25654 离场：用CSV的跑道坐标(along,left)、高度、油门/舵面画图。"""
import csv, math
from pathlib import Path
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib import font_manager as fm
ROOT=Path(__file__).resolve().parents[2]; HERE=Path(__file__).resolve().parent
p=ROOT/'flight_records/recorded-25654-22934.csv'
with p.open(encoding='utf-8-sig',newline='') as f: rows=list(csv.DictReader(f))
def col(k): return [float(q[k]) if q.get(k) not in ('',None) else float('nan') for q in rows]
t=[x-col('receive_s')[0] for x in col('receive_s')]
along,left,H,height,AGL,IAS=[col(k) for k in ('along_m','left_m','altitude_m','height_m','agl_m','ias_kmh')]
roll=[math.degrees(x) for x in col('roll_rad')]; yaw=[math.degrees(x) for x in col('yaw_rad')]; bankcmd=col('bank_cmd_deg');gear=col('gear_pct');flap=col('flaps_pct');thr=col('throttle_pct')
phase=[q['phase'] for q in rows]; t_leave=next(t[i] for i,x in enumerate(phase) if x=='离场衔接')
# Chinese fonts
for name in ('Microsoft YaHei','SimHei','Noto Sans CJK SC'):
 try: fm.findfont(name,fallback_to_default=False); plt.rcParams['font.sans-serif']=[name]; break
 except Exception: pass
plt.rcParams['axes.unicode_minus']=False
BG='#091722';FG='#dceef8';MUTED='#8aa9bb';GRID='#224052';CY='#5eead4';OR='#fbbf24';RD='#fb7185';VI='#c4b5fd';BL='#7dd3fc'
fig=plt.figure(figsize=(15,10.8),facecolor=BG)
gs=fig.add_gridspec(3,2,height_ratios=[1.15,1,1],width_ratios=[1.15,1],hspace=.35,wspace=.2)
ax=fig.add_subplot(gs[:,0]); ax.set_facecolor('#0c1e2b')
# top-down trajectory colored by time via scatter pieces
sc=ax.scatter(along,left,c=t,cmap='viridis',s=9,zorder=3)
for tt in [0,10,20,30,40,t_leave,60,80,100,120,140,158]:
 i=min(range(len(t)),key=lambda i:abs(t[i]-tt));ax.annotate(f'{t[i]:.0f}s',(along[i],left[i]),(along[i]+120,left[i]+50),color=FG,fontsize=8)
ax.axhline(0,color=CY,lw=1.2,ls='--');ax.axvline(1465,color=RD,lw=1,ls=':');ax.text(1500,left[0]+20,'实机进入“离场衔接”\nH≈74 m IAS260',color=RD,fontsize=9)
ax.set_title('实机记录任务：起飞后水平航迹（相对实时识别跑道）',color=FG,fontsize=13,loc='left',pad=9)
ax.set_xlabel('沿跑道方向 along / m',color=MUTED);ax.set_ylabel('左侧向 left / m（正=左）',color=MUTED);ax.tick_params(colors=MUTED);ax.grid(color=GRID,alpha=.65);[s.set_color(GRID) for s in ax.spines.values()]
ax.text(.02,.97,f'起点 along={along[0]:.1f} m  left={left[0]:.1f} m\n离场开始：along={along[876]:.0f} m left={left[876]:.1f} m',transform=ax.transAxes,va='top',color=FG,fontsize=9,bbox=dict(fc='#0b1d29',ec='#36566a'))
cb=fig.colorbar(sc,ax=ax,fraction=.035,pad=.02);cb.set_label('记录时间 / s',color=MUTED);cb.ax.tick_params(colors=MUTED);cb.outline.set_edgecolor(GRID)
# altitude
ax2=fig.add_subplot(gs[0,1]);ax2.set_facecolor('#0c1e2b');ax2.plot(t,H,color=CY,lw=2.2,label='实机 H（CSV altitude_m）');ax2.axhline(2169,color=RD,lw=1.6,ls='--',label='生产程序误用的固定目标 H=2169 m');ax2.axhline(69+200,color=OR,lw=1.6,label='按实际起飞H69+200=269 m');ax2.axvline(t_leave,color=VI,lw=1,ls=':');ax2.set_xlim(0,t[-1]);ax2.set_ylim(0,2300);ax2.set_ylabel('H / m',color=MUTED);ax2.set_title('高度：起飞H=69 m，却被要求飞到固定2169 m（差2100 m）',color=FG,fontsize=12,loc='left');ax2.legend(facecolor='#0c1e2b',labelcolor=FG,edgecolor=GRID,fontsize=8,loc='upper left');ax2.grid(color=GRID,alpha=.65);ax2.tick_params(colors=MUTED);[s.set_color(GRID) for s in ax2.spines.values()]
# controls
ax3=fig.add_subplot(gs[1,1]);ax3.set_facecolor('#0c1e2b');ax3.plot(t,roll,color=CY,lw=1.8,label='实际滚转角');ax3.step(t,bankcmd,color=OR,lw=1.5,where='post',label='指令坡度 bank_cmd');ax3.axhline(0,color=MUTED,lw=.7);ax3.axvline(t_leave,color=VI,lw=1,ls=':');ax3.set_ylabel('坡度 / deg',color=MUTED);ax3.set_title('姿态：实机从低高度直接套用P→A开环动作（先左−15°、后右+15/+25°）',color=FG,fontsize=11.5,loc='left');ax3.legend(facecolor='#0c1e2b',labelcolor=FG,edgecolor=GRID,fontsize=8,loc='upper right');ax3.grid(color=GRID,alpha=.65);ax3.tick_params(colors=MUTED);[s.set_color(GRID) for s in ax3.spines.values()]
# config and speed
ax4=fig.add_subplot(gs[2,1]);ax4.set_facecolor('#0c1e2b');ax4.plot(t,IAS,color=BL,lw=1.8,label='IAS km/h');ax4.plot(t,gear,color=VI,lw=1.4,label='起落架 %');ax4.plot(t,flap,color=OR,lw=1.4,label='襟翼 %');ax4.plot(t,thr,color=RD,lw=1.2,label='油门 %');ax4.axvline(t_leave,color=VI,lw=1,ls=':');ax4.set_xlim(0,t[-1]);ax4.set_ylim(0,650);ax4.set_xlabel('接管后时间 / s',color=MUTED);ax4.set_ylabel('IAS / %',color=MUTED);ax4.set_title('速度与构型：收轮/收襟翼确实已动作，但进入开环段时只有H≈74 m、IAS260',color=FG,fontsize=11.5,loc='left');ax4.legend(facecolor='#0c1e2b',labelcolor=FG,edgecolor=GRID,fontsize=8,ncol=4,loc='upper left');ax4.grid(color=GRID,alpha=.65);ax4.tick_params(colors=MUTED);[s.set_color(GRID) for s in ax4.spines.values()]
fig.suptitle('实机日志诊断： recorded-25654-22934.csv  ·  159.2 s  ·  未出现完成离场/到达TO，仍是“离场衔接”',color='#fff2cc',fontsize=15,x=.5,y=.975)
fig.text(.5,.012,'观测：跑道坐标原点/高度基准与离线固定场景不同；航迹先左偏至+1216 m，再改平/右压坡使left穿过0，最终到−2655 m。这是把P点高H2169、IAS327、P后105s的开环动作直接用于实机地面H69、进入时H74/IAS260的结果。',color=MUTED,fontsize=9,ha='center')
out=HERE/'out/full_mission/live_departure_review.png';out.parent.mkdir(parents=True,exist_ok=True);fig.savefig(out,dpi=140,facecolor=BG,bbox_inches='tight');print(out)
