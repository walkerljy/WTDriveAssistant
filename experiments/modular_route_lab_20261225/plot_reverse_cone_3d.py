"""解释直线探测F≈7.9km来源的3D图：真实地形、G→F反向8°、F→E的5°窄楔锥。"""
from pathlib import Path
import sys,math
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib import cm
ROOT=Path(__file__).resolve().parents[2];HERE=Path(__file__).resolve().parent
sys.path[:0]=[str(ROOT/'experiments'/'adaptive_route_lab_20261223')]
from lab.terrain import Terrain
from lab.departure_search import terrain_at
plt.rcParams['font.sans-serif']=['Microsoft YaHei','SimHei','DejaVu Sans'];plt.rcParams['axes.unicode_minus']=False
tr=Terrain('air_afghan');G=np.array([40979.56822166,-50577.9289889]);E=np.array([48550.86294409,26949.83935302]);D=np.linalg.norm(E-G);u=(E-G)/D;nvec=np.array([u[1],-u[0]])
Fd=41000.;HF=2169.+Fd*math.tan(math.radians(8));k5=math.tan(math.radians(5));print('D',D,'HF',HF)
# Terrain in along-ray / lateral coordinates.
xx=np.linspace(0,D+1500,165);yy=np.linspace(-5200,5200,81);X,Y=np.meshgrid(xx,yy);P=G[None,None,:]+X[:,:,None]*u[None,None,:]+Y[:,:,None]*nvec[None,None,:];Z=terrain_at(tr,P[:,:,0],P[:,:,1]);Zkm=Z/1000;Xkm=X/1000;Ykm=Y/1000
fig=plt.figure(figsize=(18,11),constrained_layout=True);ax=fig.add_subplot(111,projection='3d')
# Terrain
norm=plt.Normalize(1500,5000);colors=cm.terrain(norm(Z));alpha=np.full(Z.shape,.9);ax.plot_surface(Xkm,Ykm,Zkm,facecolors=colors,rcount=81,ccount=165,linewidth=0,antialiased=True,alpha=.9,shade=False)
# Wedge boundary on terrain: from F at x=41km, angle ±5 degrees around +x
for sign in [-1,1]:
 xb=np.linspace(Fd,D+1500,80);yb=sign*(xb-Fd)*math.tan(math.radians(5));pb=G[None,:]+xb[:,None]*u[None,:]+yb[:,None]*nvec[None,:];zb=terrain_at(tr,pb[:,0],pb[:,1])+70;ax.plot(xb/1000,yb/1000,zb/1000,color='#d97706',lw=2.2,ls='--',label='F→E ±5°楔形边界（地面投影）' if sign==1 else None)
# G-E centerline on terrain faint
xt=np.linspace(0,D,100);pt=G[None,:]+xt[:,None]*u[None,:];zt=terrain_at(tr,pt[:,0],pt[:,1])+30;ax.plot(xt/1000,np.zeros_like(xt),zt/1000,color='#334155',lw=1.5,ls=':',label='G→E中心射线地形')
# 8 degree reverse climb line G-F at max angle
ax.plot([0,Fd/1000],[0,0],[2169/1000,HF/1000],color='#16a34a',lw=4,label='G→F：反向8°最大爬升（直线探测）')
ax.scatter([0],[0],[2.169],color='#0e7490',s=100,depthshade=False,label='G：2169m')
ax.scatter([Fd/1000],[0],[HF/1000],color='#dc2626',s=130,marker='*',depthshade=False,label='F：H≈7931m')
# Cone narrow wedge surface: apex F down toward E. For x fromFd..D, y±(x-Fd)tan5deg, z=HF-sqrt((x-Fd)^2+y²)*k5
xc=np.linspace(Fd,D,68);yc=np.linspace(-1,1,41);XC,YC=np.meshgrid(xc,yc);r0=XC-Fd;W=r0*math.tan(math.radians(5));YY=YC*W;RR=np.sqrt(r0*r0+YY*YY);ZC=(HF-RR*k5)/1000;ax.plot_surface(XC/1000,YY/1000,ZC,color='#f59e0b',alpha=.38,rcount=41,ccount=68,linewidth=0,shade=False,label='F→E：5°倒锥面（±5°窄楔）')
# cone boundary rays
for sign in [-1,1]:
 ax.plot(xc/1000,sign*r0*math.tan(math.radians(5))/1000,(HF-r0/math.cos(math.radians(5))*k5)/1000,color='#c2410c',lw=2.4)
# center cone line and actual E aircraft marker
ax.plot(xc/1000,np.zeros_like(xc),(HF-r0*k5)/1000,color='#92400e',lw=2,ls='-')
ax.scatter([D/1000],[0],[4.576],color='#7c3aed',s=110,marker='o',depthshade=False,label='候选E：约4576m')
# Dominating high terrain point from scan: p about (46924.89,26368.53), terrain4635.5m; compute coords
pp=np.array([46924.89,26368.53]);dx,dy=pp-G;al=dx*u[0]+dy*u[1];lat=dx*u[1]-dy*u[0];zterr=float(terrain_at(tr,np.array([pp[0]]),np.array([pp[1]]))[0]);r=np.hypot(al-Fd,lat);zcone=HF-r*k5
print('dominant terrain along',al/1000,'lat',lat,'z',zterr,'r fromF',r/1000,'cone height',zcone,'margin',zcone-zterr)
ax.scatter([al/1000],[lat/1000],[zterr/1000],color='#be123c',s=105,marker='^',depthshade=False,label='控制高地：约4635m')
ax.plot([al/1000,al/1000],[lat/1000,lat/1000],[zterr/1000,zcone/1000],color='#be123c',lw=4)
ax.scatter([al/1000],[lat/1000],[zcone/1000],color='#f59e0b',edgecolor='#7c2d12',s=70,depthshade=False)
# text labels
ax.text(Fd/1000-2,0,HF/1000+.35,'F  7931 m',color='#b91c1c',fontsize=13,fontweight='bold')
ax.text(1.5,0,2.20,'G 2169 m',color='#0e7490',fontsize=12,fontweight='bold')
ax.text(D/1000-5,0,4.9,'E 约4576m',color='#5b21b6',fontsize=11,fontweight='bold')
ax.text(al/1000-1.8,lat/1000-1.6,zterr/1000+.25,'控制高地 4635m',color='#9f1239',fontsize=10.5,fontweight='bold')
ax.text((al+Fd)/2000,lat/2000,(zcone+zterr)/2000+.15,'高度差≈129m',color='#9a3412',fontsize=10)
ax.text(63,-3.7,7.1,'5°锥面从F开始向外降',color='#9a3412',fontsize=11)
ax.set_xlabel('沿G→E方向距离 / km',labelpad=12);ax.set_ylabel('横向偏移 / km',labelpad=12);ax.set_zlabel('海拔 MSL / km',labelpad=10)
ax.set_title('直线探测：为什么8°反向的F会被推到约7.9 km？\n真实地形 + F→E的±5°窄楔、5°倒锥面（非全周倒锥；仅为几何探测，不是可飞结论）',fontsize=17,fontweight='bold',pad=15)
ax.set_xlim(0,82);ax.set_ylim(-5.5,5.5);ax.set_zlim(1.5,8.3);ax.set_box_aspect((2.25,1.15,1.25));ax.view_init(elev=25,azim=-63)
# custom legend proxy concise
from matplotlib.lines import Line2D
handles=[Line2D([0],[0],color='#16a34a',lw=3,label='G→F 反向8°最大爬升'),Line2D([0],[0],color='#f59e0b',lw=5,alpha=.6,label='F→E 5°倒锥面'),Line2D([0],[0],color='#d97706',lw=2,ls='--',label='F→E ±5°楔形边界'),Line2D([0],[0],color='#be123c',marker='^',lw=0,label='控制高地约4635m'),Line2D([0],[0],color='#dc2626',marker='*',lw=0,markersize=12,label='F≈7931m MSL')]
ax.legend(handles=handles,loc='upper left',fontsize=10,framealpha=.9)
out=HERE/'out'/'reverse_cone_3d.png';fig.savefig(out,dpi=160);print(out)
