"""跑道平面/剖面量尺图：沿跑道方向展开，明确起飞/降落方向、端点和各参考点距离。"""
from pathlib import Path
import math
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np
from matplotlib.patches import Rectangle,FancyArrowPatch

HERE=Path(__file__).resolve().parent
plt.rcParams['font.sans-serif']=['Microsoft YaHei','SimHei','Arial Unicode MS','DejaVu Sans']
plt.rcParams['axes.unicode_minus']=False

E0,N0=41994.6,-54447.0       # S: takeoff start / landing rollout far end
E1,N1=41182.6,-51351.7      # N: takeoff far end / return approach threshold
L=3200.0;elev=1969.0;h200=2169.0
distance_2300=800.0;distance_TO=1800.0
x_record=3200.0+1360.8
x_G=4000.0  # 用户最终：从南端S沿跑道方向量4000m（=北端N外800m）
x_TO=3200.0+distance_TO
# Historical log, projected on runway direction (synthetic length 3200 from scenario)
x_stop=3200.0-1589.2
x_brake=3200.0-753.5
E_G,N_G=40979.568222,-50577.928989

fig=plt.figure(figsize=(17,10),constrained_layout=True)
gs=fig.add_gridspec(2,1,height_ratios=[1.08,1.0])

# ---------------- plan / unfolded strip ----------------
ax=fig.add_subplot(gs[0]);ax.set_xlim(-650,6250);ax.set_ylim(-1.65,1.85);ax.axis('off')
ax.set_title('沿跑道方向展开的平面量尺（不是北朝上地图；左=S南端，右=N北端）',fontsize=17,fontweight='bold',pad=8)
# runway
ax.add_patch(Rectangle((0,-.13),L,.26,facecolor='#34495e',edgecolor='black',linewidth=1.5,zorder=2))
ax.plot([0,L],[0,0],color='white',lw=.8,ls=(0,(8,6)),zorder=3)
ax.text(1600,.02,'跑道  3200 m（旧场景合成长度；标高约1969 m）',ha='center',va='center',color='white',fontsize=12,zorder=4)
# extended centerline
ax.plot([L,6100],[0,0],color='#6b7280',lw=1.2,ls='--',zorder=1)
# endpoints
ax.plot([0],[0],'o',ms=9,color='#e67e22',zorder=6);ax.plot([L],[0],'o',ms=9,color='#2e86de',zorder=6)
ax.annotate('S：南端\n起飞入口 / 降落滑跑远端\nE41994.6，N−54447.0',xy=(0,0),xytext=(0,-.62),ha='center',va='top',fontsize=10.3,color='#9c4a00',arrowprops=dict(arrowstyle='-',color='#e67e22').
            copy() if False else dict(arrowstyle='-',color='#e67e22',lw=1))
ax.annotate('N：北端\n起飞远端 / 返航进近入口\nE41182.6，N−51351.7',xy=(L,0),xytext=(L,-.62),ha='center',va='top',fontsize=10.3,color='#125b9e',arrowprops=dict(arrowstyle='-',color='#2e86de',lw=1))
# directions
arr=FancyArrowPatch((320,1.17),(2880,1.17),arrowstyle='-|>',mutation_scale=24,lw=3.2,color='#d35400');ax.add_patch(arr)
ax.text(1600,1.34,'起飞方向 345.3°  S → N',ha='center',va='bottom',fontsize=14,fontweight='bold',color='#a04000')
arr=FancyArrowPatch((2880,-1.10),(320,-1.10),arrowstyle='-|>',mutation_scale=24,lw=3.2,color='#1f6fb2');ax.add_patch(arr)
ax.text(1600,-1.30,'降落方向 165.3°  N → S',ha='center',va='top',fontsize=14,fontweight='bold',color='#125b9e')
# historical stop/brake inside runway
ax.plot([x_brake],[0],'v',ms=10,color='#8e44ad',zorder=7)
ax.plot([x_stop],[0],'D',ms=8,color='#111827',zorder=7)
ax.annotate('历史刹车开始≈距S 2447 m\n（距N约753 m，接地附近）',xy=(x_brake,0),xytext=(2220,.65),ha='center',va='bottom',fontsize=9.3,color='#6c3483',arrowprops=dict(arrowstyle='->',color='#8e44ad',lw=1))
ax.annotate('历史最终停稳≈距S 1611 m\n距N约1589 m',xy=(x_stop,0),xytext=(1140,.67),ha='center',va='bottom',fontsize=9.3,color='#111827',arrowprops=dict(arrowstyle='->',color='#111827',lw=1))
# outside-north points on centerline
ax.plot([x_record],[0],'d',ms=10,mfc='white',mec='#555',mew=2,zorder=8)
ax.plot([x_TO],[0],'o',ms=9,color='#0f766e',zorder=8)
ax.plot([x_G],[0],'*',ms=19,color='#16a34a',mec='#064e3b',mew=.8,zorder=9)
ax.annotate('实测点：MSL2169 m\nN外侧约1361 m\n（历史日志五边）',xy=(x_record,0),xytext=(4220,.69),ha='center',fontsize=9.2,color='#444',arrowprops=dict(arrowstyle='->',color='#555',lw=1))
ax.annotate('旧TO（原P）\nN外1800 m，2169 m MSL',xy=(x_TO,0),xytext=(4690,1.33),ha='center',fontsize=9.5,color='#0f766e',arrowprops=dict(arrowstyle='->',color='#0f766e',lw=1.2))
ax.annotate('当前G：S起4000 m（N外800 m）\n2169 m MSL，≈E40979.57，N−50577.93',xy=(x_G,0),xytext=(3560,1.32),ha='center',fontsize=9.7,color='#166534',arrowprops=dict(arrowstyle='->',color='#16a34a',lw=1.4))
# dimension brackets outside north
for y,xend,label,col in [(.34,x_TO,'N→旧TO = 1800 m','#0f766e'),(.47,x_G,'N→当前G = 800 m','#166534')]:
 ax.annotate('',xy=(L,y),xytext=(xend,y),arrowprops=dict(arrowstyle='<->',color=col,lw=1.25))
 ax.text((L+xend)/2,y+.035,label,ha='center',va='bottom',fontsize=9.1,color=col)
 # ext ticks
 ax.plot([xend,xend],[0,y],color=col,lw=.8,ls=':')
# ticks along strip
for x,lab in [(0,'0'),(x_stop,'1611'),(L,'3200'),(x_G,'4000'),(x_record,'4561'),(x_TO,'5000')]:
 ax.plot([x,x],[0,.08 if x>L or x in (0,L) else .22],color='#374151',lw=.8)
ax.text(1600,-.31,'沿跑道坐标 s（从南端S起算，单位 m）',ha='center',fontsize=10,color='#374151')

# ---------------- elevation profile ----------------
ax=fig.add_subplot(gs[1]);ax.set_xlim(-350,6150);ax.set_ylim(1890,2260)
ax.set_title('跑道与参考点高度剖面（纵向高度为MSL；跑道按标高1969 m水平示意）',fontsize=16,fontweight='bold')
ax.fill_between([-350,6150],[1890,1890],[elev,elev],color='#d6d3d1',alpha=.7)
ax.add_patch(Rectangle((0,elev-5),L,5,facecolor='#34495e',edgecolor='black',zorder=4))
ax.hlines(h200,-350,6150,color='#9ca3af',ls='--',lw=1.2)
ax.text(-260,h200+5,'H = 跑道标高+200 m = 2169 m MSL',fontsize=10.5,color='#374151',va='bottom')
ax.axvline(L,color='#2e86de',lw=1.2,ls=':')
ax.axvline(x_G,color='#16a34a',lw=1.2,ls=':')
# points
ax.plot(x_record,h200,'d',ms=11,mfc='white',mec='#555',mew=2,zorder=7)
ax.plot(x_TO,h200,'o',ms=10,color='#0f766e',zorder=7)
ax.plot(x_G,h200,'*',ms=22,color='#16a34a',mec='#064e3b',mew=.8,zorder=8)
ax.annotate('日志实测点\nMSL2169 m',xy=(x_record,h200),xytext=(4550,2198),ha='center',va='bottom',fontsize=9.5,color='#555',arrowprops=dict(arrowstyle='->',color='#555',lw=1))
ax.annotate('旧TO（原P）\nN外1800 m',xy=(x_TO,h200),xytext=(5000,2189),ha='center',va='bottom',fontsize=9.5,color='#0f766e',arrowprops=dict(arrowstyle='->',color='#0f766e',lw=1))
ax.annotate('当前G\nS起4000 m（N外800 m）\n2169 m MSL',xy=(x_G,h200),xytext=(3690,2211),ha='center',va='bottom',fontsize=10,color='#166534',fontweight='bold',arrowprops=dict(arrowstyle='->',color='#16a34a',lw=1.2))
# G 到历史停稳的直线几何参考（不是新方案实际飞行轨迹）
ax.plot([x_G,x_stop],[h200,1971.0],color='#16a34a',lw=1.7,ls='--')
drop=h200-1971.0;span=math.hypot(x_G-x_stop,0);ang=math.degrees(math.atan2(drop,span))
ax.text(3430,2052,f'G→历史停稳直线参考\n高差约{drop:.0f} m / 水平约{span:.0f} m\n平均≈{ang:.2f}°',fontsize=10.2,color='#166534',ha='center',bbox=dict(fc='white',ec='#86efac',alpha=.85,boxstyle='round,pad=.3'))
ax.annotate('',xy=(x_G,h200-10),xytext=(L,elev+5),arrowprops=dict(arrowstyle='-',color='#16a34a',lw=.1)) if False else None
# endpoints/stop/brake
ax.plot([0,L],[elev,elev],color='#34495e',lw=5)
ax.plot(0,elev,'o',color='#e67e22',ms=8,zorder=8);ax.plot(L,elev,'o',color='#2e86de',ms=8,zorder=8)
ax.plot(x_stop,elev,'D',color='#111827',ms=8,zorder=8);ax.plot(x_brake,elev,'v',color='#8e44ad',ms=10,zorder=8)
ax.annotate('S\n0 m',xy=(0,elev),xytext=(0,-18),textcoords='offset points',ha='center',va='top',fontsize=10,color='#9c4a00')
ax.annotate('N（进近端）\ns=3200 m',xy=(L,elev),xytext=(-4,-18),textcoords='offset points',ha='center',va='top',fontsize=10,color='#125b9e')
ax.annotate('历史停稳\ns≈1611',xy=(x_stop,elev),xytext=(-5,-35),textcoords='offset points',ha='center',va='top',fontsize=9,color='#111827')
ax.annotate('历史刹车开始\ns≈2447',xy=(x_brake,elev),xytext=(18,-35),textcoords='offset points',ha='center',va='top',fontsize=9,color='#6c3483')
ax.set_xlabel('沿跑道坐标 s：南端S→北端N / m',fontsize=11);ax.set_ylabel('海拔 MSL / m',fontsize=11);ax.grid(alpha=.22)
# alt text
ax.text(.995,.03,'高度剖面示意；真实地形/航迹有起伏。历史最终停稳日志高度读数约1971 m，场地标高记为1969 m。',transform=ax.transAxes,ha='right',va='bottom',fontsize=8.8,color='#555')
out=HERE/'out'/'runway_profile_measurement.png';fig.savefig(out,dpi=170)
print(out)
