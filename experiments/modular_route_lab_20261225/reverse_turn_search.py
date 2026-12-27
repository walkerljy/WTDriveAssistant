"""G→F反向地形束搜索：几何/运动学筛查，从G允许转弯并以最大8°反向爬升。

不是实际JS适航证明。对真实到达状态检查F指向E±5°楔形的5°倒锥需求。
"""
import math,json,time,sys
from pathlib import Path
import numpy as np
HERE=Path(__file__).resolve().parent;ROOT=HERE.parents[1]
sys.path.insert(0,str(ROOT/'experiments'/'adaptive_route_lab_20261223'))
from lab.terrain import Terrain
from lab.departure_search import terrain_at
tr=Terrain('air_afghan');G=np.array([40979.56822166,-50577.9289889]);HG=2169.;E=np.array([48550.86294409,26949.83935302]);u0=(E-G)/np.linalg.norm(E-G);yaw0=math.atan2(u0[0],u0[1]);k8=math.tan(math.radians(8));k5=math.tan(math.radians(5));DEG=math.pi/180
def swath_ok(x,y,L):
 # fixed heading segment; offsets perpendicular to current segment
 best=-1e9
 for off in [-100,-66,-33,0,33,66,100]:
  px=x+math.cos(yaw0)*off;py=y-math.sin(yaw0)*off
  # turn paths headings vary; use normal to local x direction computed from segment externally omitted for coarse step
  z=float(terrain_at(tr,np.array([px]),np.array([py]))[0]);best=max(best,z)
 return HG+L*k8-best
def wedge_req(F):
 v=E-F;R=float(np.linalg.norm(v));base=math.atan2(v[0],v[1]);vals=[]
 for r in np.arange(0.,R+1,140.):
  width=r*math.tan(5*DEG);n=max(3,int(2*width/140)+1);offs=np.linspace(-width,width,n)
  for off in offs:
   ang=base+off/max(r,1);px=F[0]+r*math.sin(ang);py=F[1]+r*math.cos(ang);z=float(terrain_at(tr,np.array([px]),np.array([py]))[0]);vals.append(z+math.hypot(r,off)*k5)
 return max(vals)
# Kinematic states [E,N,heading,pathlen,t,lastbank]; max climb altitude always HG+k8*pathlen.
speed=100.;dt=1.;secs=5;banks=np.array([-25,-15,0,15,25],float);states=[dict(x=G[0],y=G[1],psi=yaw0,L=0.,cost=0.,path=[])];levels=[]
for step in range(85):
 nxt=[]
 for st in states:
  for b in banks:
   x,y,psi,L=st['x'],st['y'],st['psi'],st['L'];ok=True;minclear=1e9
   for j in range(secs):
    rate=9.81*math.tan(b*DEG)/speed;mid=psi+.5*rate*dt;x+=speed*math.sin(mid)*dt;y+=speed*math.cos(mid)*dt;psi+=rate*dt;L+=speed*dt
    # clearance check current altitude; terrain swath using local heading
    alt=HG+k8*L;mx=max(float(terrain_at(tr,np.array([x+math.cos(psi)*o]),np.array([y-math.sin(psi)*o]))[0]) for o in [-100,-50,0,50,100]);cl=alt-mx
    minclear=min(minclear,cl)
    if cl<80:ok=False
   if ok and L<47000:nxt.append(dict(x=x,y=y,psi=psi,L=L,cost=st['cost']+abs(b)*.01,path=st['path']+[float(b)]))
 # dedup by position 800m, heading15deg, L bucket; keep diverse
 buckets={}
 for st in nxt:
  key=(int(st['x']//800),int(st['y']//800),int((st['psi']%(2*math.pi))/(15*DEG)),int(st['L']//2000))
  if key not in buckets or st['cost']<buckets[key]['cost']:buckets[key]=st
 arr=sorted(buckets.values(),key=lambda s:s['cost']+0.0002*(s['L']-40000)**2)[:900];states=arr
 if step%10==0:print('step',step,'time',(step+1)*5,'n',len(states),'L range',min(s['L'] for s in states),max(s['L'] for s in states),'distE min',min(math.hypot(s['x']-E[0],s['y']-E[1]) for s in states),flush=True)
 if step>=8:
  # evaluate wedge on selected states diverse by lateral offset, low costs
  picks=[]
  for st in states:
   # x-coordinate along G->E and lateral
   dx,dy=st['x']-G[0],st['y']-G[1];along=dx*u0[0]+dy*u0[1];lat=dx*u0[1]-dy*u0[0]
   # straight reachable distance L; candidate only if not wasted huge detour relative progress
   if along>0 and abs(lat)<15000:picks.append((st,along,lat))
  picks.sort(key=lambda a:a[0]['cost']);picks=picks[:8]
  # First inspect states genuinely advancing toward E with modest lateral deviation, then symmetric E/F double-cone check.
  picks.sort(key=lambda a:a[0]['cost']+0.00003*(a[1]-45000)**2+0.00002*a[2]**2);picks=picks[:12]
  for st,along,lat in picks:
   F=np.array([st['x'],st['y']]);H=HG+k8*st['L'];v=E-F;D=np.linalg.norm(v);nv=np.array([v[1],-v[0]])/D;tt=np.linspace(0,1,max(20,int(D/100)+1));clrE=[];clrF=[]
   for f in tt:
    p=F+f*v;z=max(float(terrain_at(tr,np.array([p[0]+off*nv[0]]),np.array([p[1]+off*nv[1]]))[0]) for off in [-100,-50,0,50,100]);s=f*D;clrE.append(4575.7+k5*(D-s)-z);clrF.append(H+k5*s-z)
   me,mf=min(clrE),min(clrF)
   levels.append(dict(step=step,t=(step+1)*5,x=float(F[0]),y=float(F[1]),H=float(H),L=st['L'],heading_deg=math.degrees(st['psi'])%360,along=along,lat=lat,E_cone_margin=me,F_cone_margin=mf,bank_actions=st['path']))
   print(' CHECK t',(step+1)*5,'xy',F.round(1),'H',round(H,1),'along',round(along/1000,1),'lat',round(lat),'Fcone',round(mf,1),'Econe',round(me,1),flush=True)
out=HERE/'out'/'reverse_turn_search_v2.json';out.write_text(json.dumps(levels,ensure_ascii=False,indent=1),encoding='utf8');ok=[q for q in levels if q['F_cone_margin']>=80 and q['E_cone_margin']>=80];print('DONE checks',len(levels),'feasible both cone margin80',len(ok));
if ok:
 q=min(ok,key=lambda q:q['H']);print('BEST',q)
