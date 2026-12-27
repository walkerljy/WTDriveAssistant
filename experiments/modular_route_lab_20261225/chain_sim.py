"""Offline-only TO-G prototype. Run from this folder with python chain_sim.py."""
import replay_recorded as rr
import math as m, numpy as np, sys, json
from lab.terrain import Terrain
from lab.departure_search import terrain_at, SearchConfig, propagate, airspeed
from taut_planner import taut_profile
from src.flight_v2.dynamic_flight import DynamicPilot, bomb_targets, ApproachPlan
from src.flight_v2.autopilot import Runway
from src.flight_v2.geometry import clamp,wrap
from types import SimpleNamespace
from concurrent.futures import ProcessPoolExecutor
OUT=rr.HERE/'out'/'chain_sim'/'dynamic_flare_cd4'
EXIT_IAS=270.0
PLAN_CLEARANCE=100.0
GUARD_CLEARANCE=80.0
MAX_SLOPE=m.tan(m.radians(8))
rad,deg=m.radians,m.degrees
R=2000.
PLAN_JOIN=20
LIVE_JOIN=30
NEAR_TARGET_M=7000.
DEPARTURE_PITCH_DEG=20.
DEPARTURE_BANKS=(-40,-20,0,20,40)
def u(a):return np.array([m.sin(a),m.cos(a)])
def right(a):return np.array([m.cos(a),-m.sin(a)])
def hd(v):return m.atan2(*v)
def xy(s):return np.array([s.east,s.north])
def norm(v):return m.hypot(*v)
def gamma(s):return deg(m.atan2(s.vy,max(1,s.tas/3.6)))
def state(s):return dict(east=s.east,north=s.north,altitude=s.height,gamma=gamma(s))
def point(p,h):return dict(east=p[0],north=p[1],altitude=h)
class Chain(DynamicPilot):
 tracking_mode='unified'
 @property
 def predict_roll(self):
  return self.tracking_mode=='unified' and self.stage not in ('final','CD')
 @property
 def coordinated_bank_limit(self):
  return rad(74) if self.tracking_mode!='old' and self.stage in ('DE','BC','TO回转','减速圈') else 1.
 @property
 def pitch_ceiling(self):
  return DEPARTURE_PITCH_DEG if getattr(self,'stage',None) in ('TO','TO回转','检查A','搜索A','平飞延伸','离场','空中介入') else 13
 # The height sweep explicitly opts into the experimental square-root law.
 flare_height=None
 def begin_ground(self,joy):
  super().begin_ground(joy); self.takeoff_power=96;self.profile_status='起飞';self.stage='TO'; self.markers={};self.fail=None
  self.extended=False
  self.tr=Terrain(self.map_level);self.TO=xy(self.strip)+5000*u(self.strip.heading);self.plan_takeoff()
  self.bomb_target=bomb_targets(self.previous,self._objects())[0];self.D=xy(self.bomb_target)
  self.plan_cd()
 def plan_takeoff(self):
  # Runway station 5000 is fixed. Check the first 5 km beyond it, allowing
  # for a transition from level flight to the 8 degree departure climb.
  heading=self.strip.heading;field=self.strip.height
  d=np.arange(0.,5001.,20.)
  axis=self.TO+d[:,None]*u(heading)
  floor=self.z(axis[:,None,:]+np.linspace(-100,100,7)[None,:,None]*right(heading)).max(axis=1)
  if not np.isfinite(floor).all():raise ValueError('起飞前方地形覆盖不足')
  slope=m.tan(rad(8));required=float(np.max(floor+120-np.maximum(0,d-350)*slope))-field
  self.mountain_to=required>200
  # Empirical IL-28 anchors: ~1.5 km liftoff, 344 IAS at +460 m in the
  # mountain recording. Do not invent an unreachable TO above the climb cap.
  gain=clamp(required,460,3500*slope) if self.mountain_to else 200.
  self.ht=field+gain
  self.to_gamma=8. if self.mountain_to else 0.
  self.to_ias=400.-(gain-200)*56/260
 def takeoff_vy(self,s,x,v):
  if not self.mountain_to:return clamp((self.ht-s.height)/1.5,-.8,v*m.tan(rad(5)))
  # Blend in the steeper climb only after building airspeed. Retain climb
  # through TO instead of levelling off as soon as the target is reached.
  limit=5+5*clamp((s.ias-280)/40,0,1)
  slope=m.tan(rad(self.to_gamma));ref=self.ht-max(0.,5000-x)*slope
  # Keep the initial climb positive even when liftoff precedes station 1500.
  return clamp(v*slope+(ref-s.height)/5,v*m.tan(rad(5)),v*m.tan(rad(limit)))
 def plan_cd(self,aircraft=None):
  angles=np.arange(72)*m.pi/36; distances=np.linspace(0,5000,314)
  if aircraft is None and getattr(self,'previous',None) is not None:aircraft=xy(self.previous)
  near=aircraft is not None and norm(aircraft-self.D)<=NEAR_TARGET_M
  if near:
   # Use actual position, not the virtual TO. Include both exact perpendiculars.
   delta=aircraft-self.D
   axis=hd(delta) if norm(delta)>1e-6 else hd(self.TO-self.D)
   angles=np.r_[angles,axis-m.pi/2,axis+m.pi/2]
  peaks=np.array([self.z(self.D+distances[:,None]*u(a)).max() for a in angles]);ref=hd(self.TO-self.D)
  eligible=np.flatnonzero(np.isfinite(peaks) & (peaks<=peaks.min()+100))
  if not len(eligible):raise ValueError('任务区地形覆盖不足')
  if near:
   def score(i):
    deviation=abs(abs(wrap(angles[i]-axis))-m.pi/2)
    return round(deviation,10),peaks[i],abs(wrap(angles[i]-ref))
   beta=angles[min(eligible,key=score)]
  else:beta=min(angles[eligible],key=lambda a:abs(wrap(a-ref)))
  self.cd=wrap(beta+m.pi);self.C=self.D-5000*u(self.cd)
  self.base_hc=self.hc=self.cd_peak()+150.
  self.bomb_entry=tuple(self.C);self.bomb_heading=self.cd;self.bomb_level_altitude=self.hc
 def cd_peak(self):
  # Intersect native terrain cells with the swept disc, not a rotated sample grid.
  r=2000.;cell=self.tr.cell;half=cell/2
  origin=np.array([self.tr.meta['origin_x'],self.tr.meta['origin_z']])
  lo=np.floor((np.minimum(self.C,self.D)-r-origin)/cell).astype(int)
  hi=np.floor((np.maximum(self.C,self.D)+r-origin)/cell).astype(int)
  mid=(self.C+self.D)/2;axis=u(self.cd);normal=right(self.cd)
  extent=2500*abs(axis)+r*abs(normal)+half
  pad=half*abs(axis).sum();peak=-m.inf
  e=origin[0]+(np.arange(lo[0],hi[0]+1)+.5)*cell
  for j in range(lo[1],hi[1]+1,128):
   n=origin[1]+(np.arange(j,min(j+128,hi[1]+1))[:,None]+.5)*cell
   x,y=e-mid[0],n-mid[1]
   # Separating axes of the cell and the central 5 km x 4 km rectangle.
   mask=(abs(x)<=extent[0]) & (abs(y)<=extent[1])
   mask &= (abs(x*axis[0]+y*axis[1])<=2500+pad) & (abs(x*normal[0]+y*normal[1])<=r+pad)
   for p in (self.C,self.D):
    mask |= np.maximum(abs(e-p[0])-half,0)**2+np.maximum(abs(n-p[1])-half,0)**2<=r*r
   rows,cols=np.nonzero(mask)
   if len(rows):peak=max(peak,float(self.z(np.column_stack((e[cols],n[rows,0]))).max()))
  return peak
 def z(self,p):return terrain_at(self.tr,p[...,0],p[...,1])
 def mark(self,name,s,p,h):
  self.markers[name]=[round(s.at,2),*map(float,p),float(h),round(norm(xy(s)-p),1),round(s.height-h,1),round(s.ias,1)]
  print(self.map_level,name,self.markers[name],flush=True)
 def stop(self,why):
  self.fail=why;self.phase='中止';self.note=why;self.release(why);return self.attitude(self.previous,self.previous.yaw,0,False,0)
 def rope(self,s,p,h,*,end_step_m=None):
  if norm(p-xy(s))<400 or abs(gamma(s))>5.00001:return None
  pr=taut_profile(self.tr,state(s),point(p,h),clearance_m=PLAN_CLEARANCE,sample_terrain=lambda e,n:terrain_at(self.tr,e,n),end_step_m=end_step_m)
  return pr if pr['feasible'] else None
 def arc_ok(self,o,a,side,turn,h):
  th=a+side*np.linspace(0,turn,max(3,int(turn*R/50)+1));v=np.stack((np.cos(th),-np.sin(th)),axis=1)
  return all(self.z(o-side*r*v).max()+PLAN_CLEARANCE<=h for r in (1900,2000,2100))
 def ab(self,s,limit=LIVE_JOIN):
  candidates=[]
  for sign in (-1,1):
   o=self.C+sign*R*right(self.cd);v=o-xy(s);d=norm(v)
   if d<=R:continue
   course=wrap(hd(v)-sign*m.asin(R/d));turn=(sign*(self.cd-course))%m.tau
   if turn>m.tau-1e-7:turn=0
   B=o-sign*R*right(course)
   if abs(wrap(course-s.yaw))>rad(limit)+1e-10 or turn>m.pi:continue
   if not self.arc_ok(o,course,sign,turn,self.hc):continue
   candidates.append((norm(B-xy(s))+R*turn,sign,B,course,turn))
  for _,sign,B,course,turn in sorted(candidates,key=lambda q:q[0]):
   if self.hc-s.height>norm(B-xy(s))*m.tan(rad(5))+1e-6:continue
   p=self.rope(s,B,self.hc,end_step_m=100.)
   if p is not None:
    self.hc=self.bomb_level_altitude=float(p['H'][-1])
    self.B,self.sign,self.turn,self.course,self.pr=B,sign,turn,course,p;self.origin=xy(s);self.stage='AB';self.mark('A',s,xy(s),s.height);return True
  return False
 def search(self,s):
  # Expand the departure probe's beam, testing for an admissible A rather than a fixed Afghan exit ring.
  cfg=SearchConfig(early_clearance=PLAN_CLEARANCE,width=512,horizon_seconds=240,throttle=.96,max_ias=800,min_ias=0,pitch_limit_deg=DEPARTURE_PITCH_DEG)
  active=np.array([[s.east,s.north,s.height,s.tas/3.6,s.yaw,s.roll,rad(gamma(s))]])
  cmds=np.radians([(b,g) for b in DEPARTURE_BANKS for g in (0,2,4,8,13)])
  max_climb=cmds[:,1].max()
  banks=cmds[cmds[:,1]==max_climb,0]
  # Follow each protected lineage by its index in the previous beam.
  protected=np.zeros(len(banks),dtype=int)
  self.departure_ref=None
  paths=[[]];cost=np.zeros(1)
  for t in range(0,240,5):
   if hasattr(self,'cancelled') and self.cancelled.is_set():return []
   parents=np.repeat(np.arange(len(active)),len(cmds));controls=np.tile(cmds,(len(active),1));initial=active[parents]
   st,clear,ok,_=propagate(self.tr,initial,controls,t,cfg)
   if not ok.any():break
   st,parents,controls,clear=st[ok],parents[ok],controls[ok],clear[ok]
   diff=self.C-st[:,:2];dist=np.linalg.norm(diff,axis=1);err=abs((np.arctan2(diff[:,0],diff[:,1])-st[:,4]+m.pi)%m.tau-m.pi)
   c=cost[parents]+.08*abs(np.degrees(controls[:,0]))+.025*abs(np.degrees(controls[:,0]-active[parents,5]))+.025*np.maximum(0,200-clear)
   score=dist/125+np.maximum(0,self.hc-st[:,2])/12+c-.06*(airspeed(st)-300)+err*15
   order=np.argsort(score);bins=np.floor(st/[350,350,45,5,rad(12),rad(10),rad(2)])
   _,ix=np.unique(bins[order],axis=0,return_index=True);normal=order[np.sort(ix)]
   # Reserve only valid maximum-climb continuations, even if a shallower
   # command wins their bin. Replace a failed lineage with the best valid
   # maximum-climb candidate at the same bank, never an invalid trajectory.
   climb=order[controls[order,1]==max_climb]
   reserved=[];protected_next=np.full(len(banks),-1,dtype=int)
   for j,bank in enumerate(banks):
    choices=climb[controls[climb,0]==bank]
    if not choices.size:continue
    continuation=choices[parents[choices]==protected[j]]
    protected_next[j]=len(reserved)
    reserved.append(continuation[0] if continuation.size else choices[0])
   protected=protected_next
   other=normal[~np.isin(normal,reserved)]
   keep=np.concatenate((np.asarray(reserved,dtype=int),other[:cfg.width-len(reserved)]))
   # Keep the original score order for A checks; the beam prefix is reserved.
   ranked=keep[np.argsort(score[keep])]
   eligible=err[ranked]<rad(33)
   # Don't spend the five expensive profile checks on states that rope() rejects.
   if self.tracking_mode!='old':eligible &= abs(st[ranked,6])<=rad(5.00001)
   for i in ranked[eligible][:5]:
    e,n,h,v,y,b,g=st[i];q=SimpleNamespace(east=e,north=n,height=h,yaw=y,vy=v*m.tan(g),tas=v*3.6,ias=airspeed(st[i]),at=s.at+t+5)
    if self.ab(q,PLAN_JOIN):
     path=paths[parents[i]]+[(controls[i],st[i])]
     self.departure_ref=np.array([[s.east,s.north,s.yaw]]+[[row[0],row[1],row[4]] for _,row in path])
     self.markers.pop('A');self.stage='离场';return [cmd for cmd,_ in path]
   active,cost=st[keep],c[keep];paths=[paths[parents[i]]+[(controls[i].copy(),st[i].copy())] for i in keep]
  return []
 def departure_bank(self,s,j,bank):
  # Nominal bank feedforward plus cross-track PD. Stop correcting after the last action.
  a,b=self.departure_ref[j:j+2];f=clamp((s.at-self.t0)/5-j,0.,1.)
  yaw=a[2]+f*wrap(b[2]-a[2]);length=norm(b[:2]-a[:2])
  # Hermite interpolation keeps the tangent continuous across five-second knots.
  ref=a[:2]+f*f*(3-2*f)*(b[:2]-a[:2])+length*f*(1-f)*((1-f)*u(a[2])-f*u(b[2]))
  correction=self.path_error(s,ref,yaw)
  limit=rad(max(DEPARTURE_BANKS))
  return clamp(bank-clamp(correction,-rad(12),rad(12)),-limit,limit)
 def path_error(self,s,ref,yaw):
  cross=float((xy(s)-ref)@right(yaw))
  track=s.yaw
  if getattr(s,'map_dx',None) is not None and getattr(s,'map_dy',None) is not None and (s.map_dx or s.map_dy):
   lo,hi=s.map_key[:2];track=m.atan2(s.map_dx*(hi[0]-lo[0]),-s.map_dy*(hi[1]-lo[1]))
  rate=s.tas/3.6*m.sin(track-yaw)
  return m.atan2(.016*cross+.22*rate,9.81)
 def line_course(self,s,ref,yaw,limit=30):
  bank=-clamp(self.path_error(s,ref,yaw),-rad(limit),rad(limit))
  return wrap(s.yaw+bank/1.6)
 def arc_bank(self,s,center,side,radius,nominal,limit):
  radial=hd(xy(s)-center);tangent=radial+side*m.pi/2
  correction=self.path_error(s,center+radius*u(radial),tangent)
  if self.tracking_mode!='old':
   v2=max(0.,(s.tas/3.6)**2-s.vy**2)
   lateral=v2/radius-side*9.81*m.tan(correction)
   vertical=9.81+clamp(-.4*s.vy,-1.5,3.)
   return clamp(deg(m.atan2(lateral,vertical)),0,min(limit,73))
  return clamp(nominal-side*clamp(deg(correction),-12,12),0,limit)
 def landing(self,s,*,retry=False):
  fields=self.mission['airfields']
  if not retry:self.failed_fields=set();self.field_attempts=[]
  for idx in sorted(range(len(fields)),key=lambda i:norm(xy(s)-fields[i]['center'])):
   if idx in self.failed_fields:continue
   if hasattr(self,'cancelled') and self.cancelled.is_set():return False
   if self.plan_field(s,idx):
    self.field_attempts.append((idx,'可用'));return True
   self.field_attempts.append((idx,self.field_failure))
   self.failed_fields.add(idx)
  return False
 def plan_field(self,s,idx):
  rw=self.mission['airfields'][idx]
  self.field_failure='DE回转无解'
  near,far=sorted(map(np.array,rw['endpoints']),key=lambda p:norm(xy(s)-p));self.land=hd(far-near)
  self.G=far-4000*u(self.land);self.hg=rw['elevation']+200
  self.rw=Runway(near[1],near[0],self.land,norm(far-near),rw['elevation']);self.idx=idx
  self.fs=[]
  # Minimum constant gradient covering every preceding sample, including G.
  q=np.arange(0,30001,100);axis=self.G-q[:,None]*u(self.land)
  floor=np.maximum.reduce([self.z(axis+w*right(self.land)) for w in np.linspace(-100,100,7)])+PLAN_CLEARANCE
  if floor[0]>self.hg:
   self.field_failure=f'G点净空 {self.hg-floor[0]+PLAN_CLEARANCE:.0f}m';return False
  slope=0.
  for i,length in enumerate(q):
   if length:slope=max(slope,(floor[i]-self.hg)/length)
   if slope>MAX_SLOPE:break
   if i%5==0:self.fs.append((axis[i],self.hg+length*slope))
  for f,hf in self.fs:
   opts=[]
   for sign in (-1,1):
    o=xy(s)+sign*R*right(s.yaw);v=f-o
    if norm(v)<=R:continue
    course=wrap(hd(v)+sign*m.asin(R/norm(v)));turn=(sign*(course-s.yaw))%m.tau
    if self.arc_ok(o,s.yaw,sign,turn,s.height):opts.append((turn,sign,course))
   if opts:
    self.field_failure='EF剖面无解'
    for self.turn,self.sign,self.course in sorted(opts):
     self.de_center=xy(s)+self.sign*R*right(s.yaw)
     self.planned_e=self.de_center-self.sign*R*right(self.course)
     nominal=SimpleNamespace(east=self.planned_e[0],north=self.planned_e[1],height=s.height,
                             yaw=self.course,vy=0.,tas=s.tas)
     # Check through F before committing to DE; don't mark an E not yet flown.
     if self.find_f(nominal,PLAN_JOIN) is None:continue
     self.stage='DE';self.rolling=False;self.hc=s.height
     self.turn_left=self.turn;self.turn_yaw=s.yaw;return True
    return False
  return False
 def ef(self,s,limit=LIVE_JOIN):
  candidate=self.find_f(s,limit)
  return self.set_f(s,*candidate) if candidate is not None else False
 def find_f(self,s,limit):
  fallback=None
  for f,hf in self.fs:
   if hasattr(self,'cancelled') and self.cancelled.is_set():return None
   course=hd(f-xy(s));length=norm(f-self.G)
   if abs(wrap(hd(f-self.planned_e)-self.course))>rad(PLAN_JOIN)+1e-10:continue
   if abs(wrap(course-s.yaw))>rad(limit)+1e-10:continue
   # Allow space to line up after the circle; no runway extension for an aligned exit.
   delta=abs(wrap(course-self.land))
   if delta>rad(10) and length<4000*delta:continue
   if fallback is None:
    p=self.rope(s,f,hf)
    if p is not None:fallback=(f,hf,p,0)
   options=[]
   for side in (1,-1):
    height=max(hf,self.circle_floor(f,course,side))
    if height<=self.hg+length*MAX_SLOPE+1e-6:options.append((height,side))
   for height,side in sorted(options,key=lambda item:item[0]):
    p=self.rope(s,f,height)
    if p is not None:return f,height,p,side
  return fallback
 def set_f(self,s,f,hf,p,side):
  self.F,self.hf,self.origin,self.pr=f,hf,xy(s),p;self.course=hd(f-xy(s));self.stage='EF';self.mark('E',s,xy(s),s.height)
  self.circle_side=side;length=norm(f-self.G)
  self.fg_slope=(hf-self.hg)/length if length else 0.
  return True
 def circle_floor(self,f,a,side):
  th=np.linspace(0,m.tau,361);vec=np.stack((np.cos(th),np.sin(th)),axis=1);o=f+side*4000*right(a)
  return max(self.z(o+r*vec).max() for r in (3900,4000,4100))+120
 def circle_clear(self,f,a,h,side):
  return self.circle_floor(f,a,side)<=h
 def fly(self,s,a,h,speed,limit=30,feed=0):
  self.expected_altitude=h;self.bank_limit=limit;self.power(clamp(55+2.2*(speed-s.ias),0,96))
  if self.tracking_mode!='old' and self.stage!='CD':
   correction=clamp(.32*(h-s.height)-.12*(s.vy-feed),-9,9)
   return self.attitude(s,a,feed+correction,False,0)
  return self.attitude(s,a,feed+clamp((h-s.height)/2.5,-3,3),False,0)
 def touchdown_reached(self,s,h):
  return bool(self.joy.harness.telemetry['ground'])
 def final_approach(self,s,x,y,h):
  if s.agl is not None and s.agl<50:self.radar=True
  height=s.agl if self.radar and s.agl is not None else h
  self.bank_limit=30
  v=m.sqrt(max(1,(s.tas/3.6)**2-s.vy**2))
  course=self.strip.heading+clamp(m.atan2(y,5*v),-.5,.5)
  self.configure(True,100 if s.ias<275 else 33)
  dynamic=self.flare_height is None
  trigger=(height<12 and self.landing_touchdown-x<500) if dynamic else height<=self.flare_height
  if self.radar and trigger and self.phase!='拉平':
   self.phase='拉平';self.initial_sink=max(.3,-s.vy)
  if self.phase=='拉平':
   self.glide_error_m=None;self.expected_altitude=None
   self.power(-1)
   if dynamic:
    self.profile_status='原动态拉平'
    sink=clamp(1.8+.13*(height-3.5),1.8,2.9)
   else:
    self.profile_status=f'{self.flare_height}m拉平'
    sink=m.sqrt(.3**2+(self.initial_sink**2-.3**2)*clamp(height/self.flare_height,0,1))
  else:
   self.profile_status='雷达下滑' if self.radar else '5°下滑'
   # x is measured from the landing threshold; at G, x = -join_distance.
   slope=m.tan(rad(5))
   nominal=v*slope
   ref=max(0.,self.arrival.join_altitude-self.strip.height-(x+self.arrival.join_distance)*slope)
   self.expected_altitude=self.strip.height+ref
   self.glide_error_m=height-ref
   descent_cap=clamp(nominal+2.5,7.,18.)
   sink=clamp(nominal+.18*self.glide_error_m,-4.,descent_cap) if dynamic else nominal
   speed=self.final if dynamic else 250
   self.power(clamp(55+2*(speed-s.ias)-5*self.accel-2*sink,0,100))
  self.sink_ref=sink
  return self.attitude(s,course,-sink,True,height)
 cd_gain=4.0
 def preturn(self,s):
  self.pre_options=[]
  if (self.C-xy(s))@u(s.yaw)>=0:return False
  for side in (-1,1):
   center=xy(s)+side*R*right(s.yaw);delta=self.C-center
   if norm(delta)<=R:continue
   course=wrap(hd(delta)+side*m.asin(R/norm(delta)))
   angle=(side*(course-s.yaw))%m.tau
   exit_xy=center-side*R*right(course)
   if not self.arc_ok(center,s.yaw,side,angle,s.height):continue
   bank=deg(m.atan((s.tas/3.6)**2/(9.81*R)))
   if bank>65:continue
   self.pre_options.append((R*angle+norm(self.C-exit_xy),side,angle,center,course,exit_xy))
  if not self.pre_options:return False
  _,self.pside,self.pangle,self.pc,self.pcourse,self.pexit=min(self.pre_options,key=lambda x:x[0])
  self.pstart=s.yaw;self.ph=s.height;self.pt=s.at;self.stage='TO回转'
  return True
 def preguide(self,s):
  v=s.tas/3.6;offset=xy(s)-self.pc;radius=norm(offset)
  err=deg(wrap(hd(self.C-xy(s))-s.yaw))
  if abs(err)<2 and abs(deg(s.roll))<5 and abs(gamma(s))<=5:
   self.mark('延伸转出' if self.extended else '转出',s,self.pexit,self.ph);return None
  if s.at-self.pt>160 or (s.agl is not None and s.agl<GUARD_CLEARANCE):return self.stop('TO回转超时或净空不足')
  bank=self.arc_bank(s,self.pc,self.pside,R,deg(m.atan(v*v/(9.81*R))),65)
  if self.pside*err<-90:err+=self.pside*360
  target=clamp(4*err,-bank,bank)
  return self.fly(s,s.yaw+rad(target/1.6),self.ph,400,65)
 def extend_after_failure(self,s):
  if self.extended or norm(self.C-self.TO)>=5000:return self.stop('离场束搜索无解')
  self.extended=True
  self.ext_origin=xy(s);self.ext_heading=s.yaw;self.ext_height=s.height
  axis=self.ext_origin+np.linspace(0,5000,501)[:,None]*u(s.yaw)
  corridor=axis[:,None,:]+np.linspace(-100,100,7)[None,:,None]*right(s.yaw)
  z=self.z(corridor)
  if not np.isfinite(z).all() or self.ext_height-z.max()<PLAN_CLEARANCE:
   return self.stop('前方5km地形覆盖不足或净空不足100m')
  self.stage='平飞延伸';self.ext_end=axis[-1]
  self.mark('延伸起点',s,self.ext_origin,self.ext_height)
  return self.guide(s,0,0,0)
 def cd_course(self,s):
  delta=self.D-xy(s)
  if self.lock_heading is None and norm(delta)<=1000:
   self.lock_heading=s.yaw
   self.lock_time=s.at
  if self.lock_heading is not None:return self.lock_heading
  track=s.yaw
  if None not in (s.map_dx,s.map_dy) and (s.map_dx or s.map_dy):
   low,high=s.map_key[:2]
   track=m.atan2(s.map_dx*(high[0]-low[0]),-s.map_dy*(high[1]-low[1]))
  return wrap(s.yaw+clamp(self.cd_gain*wrap(hd(delta)-track),-rad(30),rad(30)))
 def guide(self,s,x,y,h):
  if self.stage=='final':return self.final_approach(s,x,y,h)
  self.phase=self.stage;v=max(30,s.tas/3.6);pos=xy(s)
  if self.stage=='TO':
   if h>20 and s.vy>0:self.configure(False,0)
   if x<5000:
    self.power(96);self.bank_limit=25;return self.attitude(s,hd(self.TO-pos),self.takeoff_vy(s,x,v),False,h)
   self.mark('TO',s,self.TO,self.ht);self._open_bay(s)
   if not self.preturn(s):self.stage='检查A'
  if self.stage=='平飞延伸':
   delta=pos-self.ext_origin;cross=float(delta@right(self.ext_heading))
   if s.agl is None or s.agl<GUARD_CLEARANCE or abs(cross)>100:return self.stop('平飞延伸超出净空走廊')
   if delta@u(self.ext_heading)<5000:
    return self.fly(s,self.line_course(s,self.ext_origin,self.ext_heading,25),self.ext_height,400,25)
   self.mark('延伸终点',s,self.ext_end,self.ext_height)
   if not self.preturn(s):self.stage='检查A'
  if self.stage=='TO回转':
   out=self.preguide(s)
   if out is not None:return out
   self.stage='检查A'
  if self.stage=='检查A':
   self.t0=s.at;self.check=s.at+1
   if not self.ab(s):
    self.actions=self.search(s)
    if not self.actions:return self.extend_after_failure(s)
  if self.stage=='离场':
   if s.at>=self.check:
    self.check+=1;self.ab(s)
   if self.stage=='离场':
    j=int((s.at-self.t0)/5)
    if j>=len(self.actions)+4:return self.stop('实际离场未捕获A')
    # End the probe command at its scheduled time. Do not keep turning
    # while waiting for actual gamma to settle inside the profile limit.
    b,g=self.actions[j] if j<len(self.actions) else (0.,0.)
    if j<len(self.actions):b=self.departure_bank(s,j,b)
    self.bank_limit=max(DEPARTURE_BANKS)
    self.power(96);return self.attitude(s,s.yaw+b/1.6,v*m.tan(g),False,h)
  if self.stage in ('AB','EF'):
   ab=self.stage=='AB';p=self.pr;along=float((pos-self.origin)@u(self.course));left=p['D']-along;self.profile_status='绷紧绳'
   if left>(650 if ab and self.turn>rad(6) else 0):
    i=int(clamp(along/p['ds'],0,p['M']-2));href=float(np.interp(along,p['s'],p['H']));feed=v*m.tan(rad(p['gamma_deg'][i]))
    speed=(600 if left<=10000 else 800) if ab else (800 if self.circle_side else min(800,280+100*m.ceil(left/5000)))
    if self.tracking_mode!='old':
     # Tracking reserve on the interior only; keep both prescribed endpoints.
     href+=10*clamp(min(along,left)/2000,0,1)
    return self.fly(s,self.line_course(s,self.origin,self.course),href,speed,30,feed)
   self.profile_status='转向衔接'
   if ab:self.stage='BC';self.rolling=False;self.mark('B',s,self.B,self.hc)
   else:
    self.mark('F',s,self.F,self.hf);self.stage='FG';self.exit_lap=1
    if self.circle_side:
     self.exit_course=s.yaw
     self.stage='减速圈';self.center=pos+4000*self.circle_side*right(s.yaw);self.theta=hd(pos-self.center);self.progress=0;self.entry=s.height
  if self.stage in ('BC','DE'):
   bc=self.stage=='BC';tar=self.cd if bc else self.course;err=self.sign*deg(wrap(tar-s.yaw));hh=s.height
   if not bc:
    # A directed arc can exceed 180 degrees; signed shortest error would
    # immediately trigger rollout before any turning has taken place.
    self.turn_left-=self.sign*wrap(s.yaw-self.turn_yaw);self.turn_yaw=s.yaw
    err=deg(self.turn_left)
   if self.turn>rad(6):
    lead=6 if bc else 7.8555+.000190858*hh+1.28298e-7*hh**2
    if self.tracking_mode!='old':
     lead=max(1.,deg(9.81*m.tan(min(abs(s.roll),rad(71)))/v)*(1.32 if self.predict_roll else 1.5))
    if err<=lead:self.rolling=True
    bank=min(76,deg(m.atan(v*v/(9.81*R)))) if bc else min(85,55.086745+.00198484853*hh+7.12370126e-7*hh**2)
    center=self.C+self.sign*R*right(self.cd) if bc else self.de_center
    bank=self.arc_bank(s,center,self.sign,R,bank,76 if bc else 85)
    if not self.rolling or self.sign*deg(s.roll)>.5:
     return self.fly(s,s.yaw+rad(self.sign*(-30 if self.rolling else bank)/1.6),self.hc,600,85)
   elif abs(err)>1:return self.fly(s,self.line_course(s,self.C if bc else self.planned_e,tar,15),self.hc,600,15)
   if bc:
    if (pos-self.C)@u(self.cd)<0:return self.fly(s,self.line_course(s,self.C,self.cd),self.hc,600)
    self.mark('C',s,self.C,self.hc);self.stage='CD';self.bomb_run=True
    self.lock_heading=None;self.lock_time=None
   elif not self.ef(s):
    self.field_attempts.append((self.idx,'实际E到F无解'))
    self.failed_fields.add(self.idx)
    if not self.landing(s,retry=True):return self.stop('实际E到F无解，其他友方机场也不可行')
    return self.guide(s,x,y,h)
   else:return self.guide(s,x,y,h)
  if self.stage=='CD':
   if (pos-self.D)@u(self.cd)<0:
    if not self.drops:self._attempt_bomb(s,self.bomb_target)
    return self.fly(s,self.cd_course(s),self.hc,600)
   self.mark('D',s,self.D,self.hc);self.bomb_run=False
   if not self.landing(s):return self.stop('无可行回转或F候选')
   return self.guide(s,x,y,h)
  if self.stage=='减速圈':
   r=pos-self.center;theta=hd(r);self.progress+=self.circle_side*wrap(theta-self.theta);self.theta=theta
   if self.progress>=self.exit_lap*m.tau and (s.ias>EXIT_IAS or norm(pos-self.F)>150 or abs(wrap(s.yaw-self.exit_course))>rad(10)):
    self.exit_lap+=1
   if self.progress<self.exit_lap*m.tau:
    self.configure(s.ias<320,33 if s.ias<=300 else 0)
    bank=self.circle_side*self.arc_bank(s,self.center,self.circle_side,4000,deg(m.atan(v*v/39240)),70)
    return self.fly(s,s.yaw+rad(bank/1.6),self.entry,250,70)
   self.stage='FG'
  if self.stage=='FG':
   dist=norm(self.G-pos);self.configure(s.ias<320,33 if s.ias<=300 else 0)
   if dist>100 and (self.G-pos)@u(self.land)>0:
    return self.fly(s,self.line_course(s,self.G,self.land,28),self.hg+dist*self.fg_slope,250,28,-v*self.fg_slope)
   self.mark('G',s,self.G,self.hg);self.strip=self.rw;self.phase='五边';self.stage='final';self.radar=False
   self.arrival=ApproachPlan(self.rw,self.idx,False,*self.G,4000-self.rw.length,self.hg,0,0)
   # Intersect the G-anchored glide path with the runway plane for the distance gate.
   self.course_pointer=None;self.landing_left=0
   self.landing_touchdown=self.rw.length-4000+(self.hg-self.rw.height)/m.tan(rad(5))
   return self.final_approach(s,*self.strip.position(s))
  raise ValueError(self.stage)

def run(i):
 rr.OUT=OUT
 original=rr.build_mission
 def build(*args):
  mm,info=original(*args);Chain.mission=mm;return mm,info
 rr.build_mission=build
 class Harness(rr.ReplayHarness):
  def run(self,limit,**kw):
   def factory(*a,**k):self.c=Chain(*a,**k);return self.c
   result=super().run(limit,pilot_factory=factory)
   (OUT/f'{i}-marks.json').write_text(json.dumps(dict(marks=self.c.markers,fail=self.c.fail,reason=result['reason']),ensure_ascii=False),encoding='utf8');return result
  def record(self,s,t,c,j,o):
   super().record(s,t,c,j,o)
   if c.stage=='final':
    x,y,_=c.strip.position(s)
    self.trace[-1].update(sink=-s.vy,sink_ref=c.sink_ref,remaining=c.strip.length-x,cross=y,brake=j.throttle_dir<0)
   if c.bomb_run:self.trace[-1]['impact']=c.impact_error
 old=rr.ReplayHarness;rr.ReplayHarness=Harness
 try:rr.run(i-1)
 finally:rr.build_mission=original;rr.ReplayHarness=old
if __name__=='__main__':
 with ProcessPoolExecutor(3) as pool:list(pool.map(run,list(map(int,sys.argv[1:])) or range(1,6)))
