"""War Thunder single-player IL-28 ground and airborne recording trial."""
import csv
import json
import math
import sys
import time
from .battle_join import BattleJoin
from concurrent.futures import ThreadPoolExecutor
from threading import Event
from collections import deque
from pathlib import Path
from types import SimpleNamespace

import numpy as np
from .__main__ import build_parser
from .autopilot import Autopilot, CircuitApp, Runway
from .combined_runtime import CombinedApp
from .console import log
from .control import parse_profiles
from .dynamic_flight import (DynamicApp, DynamicPilot, DynamicOptions, airfield_endpoints,
                             bomb_targets, forward_target, nearest_target, ground_start_runway,
                             is_airborne, runways, runway_at_start)
from .geometry import clamp, wrap
from .preferences import load_preferences
from tools.compass.terrain_data import load_grid
from .field_journal import FieldJournal

LAB = Path(__file__).resolve().parents[2] / 'experiments' / 'modular_route_lab_20261225'
sys.path.insert(0, str(LAB))
from chain_sim import Chain, xy, u, right, hd, R, PLAN_CLEARANCE, GUARD_CLEARANCE, PLAN_JOIN, NEAR_TARGET_M
from .air_map import draw_air_map


class SearchPending(Exception):
    pass


class DepartureProbe(Chain):
    """Planner-only state. No joystick, UI, or shared mutable pilot state."""
    def __init__(self, pilot):
        self.tr = pilot.tr
        self.C, self.hc, self.cd = pilot.C.copy(), pilot.hc, pilot.cd
        self.markers = {}
        self.cancelled = Event()

    def mark(self, name, s, p, h):
        self.markers[name] = tuple(xy(s))

    def solve(self, sample):
        actions = self.search(sample)
        return actions, tuple(self.origin) if actions else None


def track_of(s):
    if None not in (s.map_dx, s.map_dy) and (s.map_dx or s.map_dy):
        lo, hi = s.map_key[:2]
        return math.atan2(s.map_dx*(hi[0]-lo[0]), -s.map_dy*(hi[1]-lo[1]))
    return s.yaw


def runway_peak(grid, start, end):
    """Maximum of the bilinear map within the full runway, 100 m each side."""
    a,b=np.asarray(start,float),np.asarray(end,float)
    length=math.dist(a,b)
    if not length or grid is None:return None
    axis=(b-a)/length
    side=np.array([-axis[1],axis[0]])
    origin=np.array([grid.origin_x,grid.origin_z])
    corners=(np.array([a+100*side,b+100*side,b-100*side,a-100*side])-origin)/grid.cell_size
    if (corners<0).any() or (corners>=grid.image.size).any():return None
    lo=np.floor(corners.min(axis=0)).astype(int)
    hi=np.minimum(np.ceil(corners.max(axis=0)).astype(int),np.array(grid.image.size)-1)
    pixels=np.asarray(grid.image.crop((*lo,*(hi+1))),dtype=float)
    rows,cols=np.indices(pixels.shape)
    x=(cols+lo[0])*grid.cell_size+origin[0]-a[0]
    y=(rows+lo[1])*grid.cell_size+origin[1]-a[1]
    along=x*axis[0]+y*axis[1]
    mask=(along>=0)&(along<=length)&(abs(x*side[0]+y*side[1])<=100)
    if not grid.fully_covered and (pixels[mask]==0).any():return None
    peak=pixels[mask].max(initial=0.)
    # Inside a grid cell a bilinear surface has no strict interior maximum.
    # On each clipped rectangle edge it is quadratic: test ends and vertex.
    def sample(pts):
        x,y=np.clip(pts-lo,0,hi-lo).T
        i,j=x.astype(int),y.astype(int)
        ii,jj=np.minimum(i+1,pixels.shape[1]-1),np.minimum(j+1,pixels.shape[0]-1)
        dx,dy=x-i,y-j
        values=np.zeros(len(x))
        for raw,weight in ((pixels[j,i],(1-dx)*(1-dy)),(pixels[j,ii],dx*(1-dy)),
                           (pixels[jj,i],(1-dx)*dy),(pixels[jj,ii],dx*dy)):
            if not grid.fully_covered and ((raw==0)&(weight>1e-10)).any():return None
            values+=raw*weight
        return values
    for p,q in zip(corners,np.roll(corners,-1,axis=0)):
        cuts=[0.,1.]
        for l,r in zip(p,q):
            if l!=r:cuts.extend((np.arange(math.floor(min(l,r))+1,math.ceil(max(l,r)))-l)/(r-l))
        pts=p+np.unique(cuts)[:,None]*(q-p)
        edge=sample(pts);mid=sample((pts[1:]+pts[:-1])/2)
        if edge is None or mid is None:return None
        peak=max(peak,edge.max())
        quad=2*(edge[1:]+edge[:-1]-2*mid)
        linear=edge[1:]-edge[:-1]-quad
        inside=(quad<0)&(linear>0)&(linear<-2*quad)
        if inside.any():peak=max(peak,(edge[:-1][inside]-linear[inside]**2/(4*quad[inside])).max())
    height=float(grid.height_min+peak*grid.height_scale)
    return height if grid.water_level is None else max(grid.water_level,height)


def runway_data(s, objects, level, grid):
    result = []
    for _, e, n, x, y in airfield_endpoints(s, objects):
        center = ((e+x)/2, (n+y)/2)
        height = runways.lookup(level, center)
        if height is None:
            height = runway_peak(grid,(e,n),(x,y))
        if height is not None and math.isfinite(height):
            result.append(dict(center=center, endpoints=((e,n),(x,y)), elevation=height))
    return result


class RouteProbe(DepartureProbe):
    """Independent nominal geometry. No joystick access or replacement of live state."""
    def __init__(self, pilot):
        self.cancelled=Event()
        self.tr=pilot.tr
        self.mission=pilot.mission
        self.markers={}
        self.extended=False
        self.anchor=pilot.anchor.copy()
        self.origin0=pilot.startpos.copy()
        self.ht,self.track=pilot.ht,pilot.track
        self.target=pilot.bomb_target
        self.air=pilot.stage=='空中介入'
        self.ias=pilot.previous.ias if self.air else pilot.to_ias
        self.to_gamma=0. if self.air else pilot.to_gamma
        self.segments={}
        self.nodes={}
        if self.target is not None:
            self.C,self.D=pilot.C.copy(),pilot.D.copy()
            self.cd,self.hc=pilot.cd,pilot.hc

    def state_at(self,point,height,heading,speed=600):
        return SimpleNamespace(east=point[0],north=point[1],height=height,yaw=heading,
            roll=0.,vy=0.,ias=speed,tas=speed*math.exp(height/18000),at=0.)

    def arc(self,key,start,heading,side,turn,radius=R):
        center=start+side*radius*right(heading)
        points=[tuple(center-side*radius*right(heading+side*a)) for a in np.linspace(0,turn,49)]
        self.segments[key]=points
        return np.array(points[-1])

    def departure(self,s):
        for attempt in range(2):
            if self.cancelled.is_set():return False
            if self.preturn(s):
                self.arc('预转'+str(attempt),xy(s),s.yaw,self.pside,self.pangle)
                s=self.state_at(self.pexit,s.height,self.pcourse,400)
            if self.ab(s,PLAN_JOIN):return True
            actions=self.search(s)
            if actions:
                self.segments['离场']=[tuple(row[:2]) for row in self.departure_ref]
                return True
            if attempt or math.dist(self.anchor,self.C)>=5000:return False
            axis=xy(s)+np.linspace(0,5000,501)[:,None]*u(s.yaw)
            z=self.z(axis[:,None,:]+np.linspace(-100,100,7)[None,:,None]*right(s.yaw))
            if not np.isfinite(z).all() or s.height-z.max()<PLAN_CLEARANCE:return False
            self.segments['延伸']=[tuple(xy(s)),tuple(axis[-1])]
            s=self.state_at(axis[-1],s.height,s.yaw,400)
        return False

    def build(self):
        self.segments['介入']=[tuple(self.origin0),tuple(self.anchor)]
        if not self.air or self.target is not None:self.nodes['TO']=tuple(self.anchor)
        if self.target is not None:
            self.nodes.update(C=tuple(self.C),D=tuple(self.D))
            self.segments['CD']=[self.nodes['C'],self.nodes['D']]
            initial=self.state_at(self.anchor,self.ht,self.track,self.ias)
            initial.vy=initial.tas/3.6*math.tan(math.radians(self.to_gamma))
            if not self.departure(initial):
                return self.nodes,self.segments,'离场预估无解'
            self.nodes.update(A=tuple(self.origin),B=tuple(self.B))
            self.segments['AB']=[self.nodes['A'],self.nodes['B']]
            self.arc('BC',self.B,self.course,self.sign,self.turn)
            s=self.state_at(self.D,self.hc,self.cd)
        else:
            self.nodes['D']=tuple(self.anchor)
            s=self.state_at(self.anchor,self.ht,self.track,self.ias)
        if self.cancelled.is_set() or not self.landing(s):return self.nodes,self.segments,'返航预估无解'
        e=self.arc('DE',xy(s),s.yaw,self.sign,self.turn)
        self.nodes.update(E=tuple(e),G=tuple(self.G))
        if not self.ef(self.state_at(e,s.height,self.course),PLAN_JOIN):
            return self.nodes,self.segments,'返航剖面预估无解'
        self.nodes['F']=tuple(self.F)
        self.segments['EF']=[tuple(e),tuple(self.F)]
        if self.circle_side:self.arc('减速圈',self.F,self.course,self.circle_side,math.tau,4000)
        self.segments['FG']=[tuple(self.F),tuple(self.G)]
        self.segments['进近']=[tuple(self.G),tuple(xy(self.rw)),tuple(xy(self.rw)+self.rw.length*u(self.land))]
        return self.nodes,self.segments,'全程预估'


class AirPilot(Chain):
    # D: direction capture on long straights, coordinated attitude on arcs/FG.
    @property
    def attitude_variant(self):
        if self.stage in ('AB','EF'):return 'C'
        if self.stage in ('BC','DE','减速圈','FG'):return 'B'
        return 'A'

    return_only=False
    stopped_sample=None
    preview_pool=None
    preview_job=None

    def clear_preview(self):
        if self.preview_job:
            probe,future=self.preview_job
            probe.cancelled.set();future.cancel()
        self.preview_job=None
        self.route_nodes={};self.route_lines={};self.route_status=''

    def request_preview(self):
        self.clear_preview()
        if self.preview_pool is None:
            self.preview_pool=ThreadPoolExecutor(max_workers=1,thread_name_prefix='route-overview')
        probe=RouteProbe(self)
        self.route_status='全程预计算中'
        self.route_lines['介入']=[tuple(self.startpos),tuple(self.anchor)]
        self.preview_job=probe,self.preview_pool.submit(probe.build)

    def poll_preview(self):
        if self.preview_job and self.preview_job[1].done():
            probe,future=self.preview_job;self.preview_job=None
            if probe.cancelled.is_set():return
            try:
                self.route_nodes,self.route_lines,self.route_status=future.result()
                if probe.target is not None and 'A' in self.route_nodes:
                    self.route_status+=f' · 预估CD {probe.hc:.0f}m'
            except Exception as exc:
                self.route_status='预估失败';log(f'航线预估失败：{exc}')

    def select_ground(self,s,target):
        self.bomb_target=target
        if target is not None:
            self.D=xy(target);self.plan_cd(xy(s))
            if not math.isfinite(self.hc):raise ValueError('任务区地形覆盖不足')
        else:
            self.D=self.TO.copy();self.hc=self.ht
        self.request_preview()

    def available_targets(self,s,objects):
        return bomb_targets(s,objects)

    def can_retarget(self,s,target):
        return True

    def refresh_mission(self,s):
        if self.return_only:return
        if self.drops or self.pending_drops or self.stage not in ('TO','空中介入','TO回转','检查A','平飞延伸','搜索A','离场','AB','BC','CD'):return
        objects=getattr(self.raw,'objects',None)
        if not isinstance(objects,list) or not airfield_endpoints(s,objects):
            self.missing_since=None
            return
        stamp=getattr(self.raw,'objects_at',None)
        if stamp is not None:
            if stamp==self.last_objects_at:return
            self.last_objects_at=stamp
        fresh=self.available_targets(s,objects);best=nearest_target(fresh);old=self.bomb_target
        if old is None:
            if self.stage=='TO' and best is not None:self.select_ground(s,best)
            return
        live=next((t for t in fresh if t.key==old.key),None)
        # A close contact must not hide an eligible replacement farther away.
        distant=nearest_target([t for t in fresh if t.distance>NEAR_TARGET_M])
        if live is None:
            if self.missing_since is None:self.missing_since=s.at
            if s.at-self.missing_since<1:return
            if distant is not None:best=distant
            reason='原目标消失'
        else:
            self.missing_since=None
            self.bomb_target=live
            best=distant
            if (self.stage!='AB' or best is None or best.key==live.key or live.distance-best.distance<5000
                    or math.dist(xy(s),self.B)<=10000):return
            if not self.can_retarget(s,best):return
            reason=f'新目标近{live.distance-best.distance:.0f}m，距旧B {math.dist(xy(s),self.B):.0f}m'
        self.missing_since=None
        if self.stage=='TO':
            self.select_ground(s,best)
        else:
            trail=self.trail
            self.joy.throttle_stop()
            self.begin_live(self.joy,self.mission['airfields'],self.tr,selected=best)
            self.trail=trail
        self.note=reason+('，重算目标航线' if best is not None else '，无目标返航')
        log(self.note)

    departure_job = None
    departure_pool = None
    candidate_a = None

    def cancel_search(self):
        if self.departure_job is not None:
            probe, future, *_ = self.departure_job
            probe.cancelled.set()
            future.cancel()
            self.departure_job = None
        self.candidate_a = None

    def _reset_dynamic(self):
        self.stopped_sample=None
        self.cancel_search()
        self.clear_preview()
        self.missing_since=None
        self.last_objects_at=None
        super()._reset_dynamic()
        self.replans = 0
        self.trail = deque(maxlen=1200)

    def release(self, reason):
        self.cancel_search()
        self.clear_preview()
        super().release(reason)
    branch = '待命'
    stage = '待命'
    auto_drop = False
    anchor = None
    track = None
    selection_angle = None
    fallback = None
    segment_id = 0
    note = ''
    start_kind = '待命'

    def begin_ground(self, joystick):
        # Also used by DynamicPilot after a confirmed runway respawn.
        s = self.previous
        strip = ground_start_runway(s, self._objects())
        if strip is None or not hasattr(self, 'tr') or self.bounds != s.map_key[:2]:
            raise ValueError('跑道或地图变化，请重新接管')
        if self.respawn_confirmed and self.phase=='停稳' and getattr(self,'record_fields',None):
            self.record_fields(self.map_level,s,self._objects())
            fields=runway_data(s,self._objects(),self.map_level,self.grid)
            if not fields:raise ValueError('重生后没有可用的友方跑道')
            self.mission=dict(airfields=fields)
        DynamicPilot.begin_ground(self, joystick)
        self.return_only=False
        self.strip = strip
        self.start_kind = '地面'
        self.segment_id += 1
        self.markers = {}
        self.fail = self.fallback = None
        self.extended = False
        self.stage = 'TO'
        self.profile_status = '起飞'
        self.takeoff_power = 96
        self.startpos = xy(s)
        self.track = strip.heading
        self.anchor = self.TO = xy(strip) + 5000*u(strip.heading)
        self.plan_takeoff()
        self.selection_angle = None
        self.select_ground(s,nearest_target(self.available_targets(s,self._objects())))
        self.branch = '地面起飞'
        self.note = '地面接管，已按当前地图预选目标'
        self.mark('地面接管',s,self.startpos,s.height)
        log(f'地面接管：前方 5000 m，TO 预估 {self.ht:.1f} m / IAS {self.to_ias:.0f} / {self.to_gamma:g}°')

    def prepare(self, s, fields, terrain, selected=...):
        if self.return_only:selected=None
        target = forward_target(s, self.available_targets(s, self._objects())) if selected is ... else selected
        if target is None:self.return_only=True
        track = track_of(s)
        origin = xy(s)
        along = np.arange(0,1001,10)
        axis = origin + along[:,None]*u(track)
        self.tr = terrain
        z = self.z(axis[:,None,:] + np.linspace(-100,100,7)[None,:,None]*right(track))
        if not np.isfinite(z).all():
            raise ValueError('前方1 km地形覆盖不足')
        # Virtual TO and D: never descend on engagement, resume or retarget.
        rise = max(0.0, float(z[-1, 3]) + 150.0 - s.height)
        if np.min(s.height+rise*along/1000-z.max(axis=1))<GUARD_CLEARANCE:
            raise ValueError('前方1 km地形缺失或净空低于80 m')
        self.mission = dict(airfields=fields)
        self.startpos, self.track, self.anchor, self.ht = origin, track, axis[-1], s.height+rise
        self.anchor_rise = rise
        self.bomb_target = target
        self.selection_angle = None
        if target is None:
            self.branch = '直接返航'
            self.D, self.hc = self.anchor, self.ht
        else:
            self.branch = '继续轰炸'
            self.selection_angle = math.degrees(wrap(math.atan2(target.east-s.east,target.north-s.north)-s.yaw))
            self.TO, self.D = self.anchor, xy(target)
            self.plan_cd(xy(s))
            if not math.isfinite(self.hc):
                raise ValueError('任务区地形覆盖不足')

    def begin_live(self, joy, fields, terrain, selected=...):
        s = self.previous
        self.start_kind = '空中'
        Autopilot.start(self, joy)
        self._reset_dynamic()
        self.engine_pressed = True
        self.extended = False
        self.markers = {}
        self.fail = self.fallback = None
        self.segment_id += 1
        self.prepare(s, fields, terrain, selected)
        self.strip = Runway(s.north,s.east,self.track,1000,s.height)
        self.stage = self.phase = '空中介入'
        self.note = self.branch + (' · 虚拟 D' if self.bomb_target is None else ' · 虚拟 TO')
        self.mark('介入',s,self.startpos,s.height)
        self.request_preview()
        log(f'{self.note} · 航迹 {math.degrees(self.track)%360:.1f}° · E{self.anchor[0]:.1f} N{self.anchor[1]:.1f} H{self.ht:.1f}')

    def enter_mouse_control(self):
        # Preserve mission intent through mouse mode without inventing drop commands.
        if self.drops or self.stage in ('DE','EF','减速圈','FG','final'):self.return_only=True
        super().enter_mouse_control()
        self.stage = self.branch = '鼠标指向'
        self.anchor = self.track = self.selection_angle = self.fallback = None

    def touchdown_reached(self,s,h):
        return DynamicPilot.touchdown_reached(self,s,h)

    def landing(self,s,*,retry=False):
        found=super().landing(s,retry=retry)
        self.note='返航选场：'+'；'.join(f'机场 {i+1} {reason}' for i,reason in self.field_attempts)
        log(self.note)
        return found

    def _open_bay(self,s):
        if self.auto_drop and self.bomb_target is not None and not self.manual_mouse and not self.drops:
            super()._open_bay(s)

    def _attempt_bomb(self,s,target):
        if not self.auto_drop or self.manual_mouse or self.branch!='继续轰炸' or self.stage!='CD':
            return False
        if not any(t.key==target.key for t in self.available_targets(s,self._objects())):
            return False
        return super()._attempt_bomb(s,target)

    def stop(self,why):
        raise ValueError(why)

    def search(self,s):
        if self.departure_pool is None:
            self.departure_pool = ThreadPoolExecutor(max_workers=1,thread_name_prefix='departure')
        probe = DepartureProbe(self)
        future = self.departure_pool.submit(probe.solve,s)
        self.departure_job = probe,future,s,self.plan_epoch,self.bomb_target.key
        self.phase=self.stage='搜索A'
        self.note='后台搜索离场轨迹'
        log(self.note)
        raise SearchPending

    def _waiting(self,s):
        _,_,start,_,_=self.departure_job
        if s.at-start.at>20:self.stop('离场搜索超时')
        # No blind level flight into a ridge while the worker is busy.
        ahead=xy(s)+np.linspace(0,max(500,s.tas/3.6*5),51)[:,None]*u(start.yaw)
        heights=self.z(ahead[:,None,:]+np.linspace(-100,100,7)[None,:,None]*right(start.yaw))
        climb=clamp(start.vy,0,start.tas/3.6*math.tan(math.radians(8))) if self.start_kind=='地面' and self.mountain_to else 0.
        progress=np.linalg.norm(ahead-xy(s),axis=1)/max(1,s.tas/3.6)
        available=s.height+progress*min(climb,max(0,s.vy)) if climb else min(s.height,start.height)
        if not np.isfinite(heights).all() or np.min(available-heights.max(axis=1))<GUARD_CLEARANCE:
            self.stop('等待搜索时前方净空不足')
        return self.fly(s,self.line_course(s,xy(start),start.yaw,25),start.height+climb*(s.at-start.at),start.ias,25,feed=climb)

    def _poll_departure(self,s,x,y,h):
        probe,future,start,epoch,key=self.departure_job
        if epoch is not self.plan_epoch or s.map_key!=start.map_key or self.bomb_target.key!=key:
            self.stop('离场搜索场景已变化')
        if not future.done():return self._waiting(s)
        self.departure_job=None
        try:actions,candidate=future.result()
        except Exception as exc:raise ValueError(f'离场求解失败：{exc}') from exc
        if self.ab(s):
            self.note='等待期间已可直接交接 A'
        elif not actions:
            self.note='未找到 A，检查近场延伸条件'
            log(self.note)
            self.replans=0
            return self.extend_after_failure(s)
        elif (s.at-start.at>3 or math.dist(xy(s),xy(start))>350 or
              abs(s.height-start.height)>30 or abs(wrap(s.yaw-start.yaw))>math.radians(8)):
            self.replans+=1
            if self.replans>2:self.stop('离场结果反复过期')
            self.search(s)
        else:
            self.stage=self.phase='离场'
            self.actions=actions
            self.departure_ref=probe.departure_ref
            self.t0=s.at;self.check=s.at+1
            self.candidate_a=candidate
            self.note=f'离场搜索完成：{len(actions)} 段，按实时状态复核 A'
            log(self.note)
        return super().guide(s,x,y,h)

    def guide(self,s,x,y,h):
        before=self.stage
        if self.stage=='TO' and x>=5000:
            # The ±10° restriction belongs only to airborne engagement.
            # Retain the target selected when the ground plan was requested.
            if self.bomb_target is None:
                self.return_only=True
                self.branch='直接返航'
                self.note='地面起飞后无目标，从 TO 返航'
                self.mark('TO',s,self.TO,self.ht)
                self.D,self.hc=self.TO,self.ht
                self.mark('D',s,self.D,self.hc)
                if not self.landing(s):self.stop('返航无可行回转或 F')
            else:
                self.branch='继续轰炸'
                self.note='沿用地面接管时的任务规划'
        if self.stage=='空中介入':
            delta=xy(s)-self.startpos
            if delta@u(self.track)<1000:
                course=self.line_course(s,self.startpos,self.track)
                if self.anchor_rise:
                    progress=clamp(float(delta@u(self.track))/1000,0,1)
                    ref=self.ht-self.anchor_rise*(1-progress)
                    slope=clamp(self.anchor_rise/1000,-math.tan(math.radians(5)),math.tan(math.radians(5)))
                    feed=(s.tas/3.6)*slope
                    return self.fly(s,course,ref,600,feed=feed)
                return self.fly(s,course,self.ht,600)
            if self.bomb_target is None:
                self.mark('D',s,self.anchor,self.ht)
                if not self.landing(s):self.stop('返航无可行回转或 F')
            else:
                self.mark('TO',s,self.anchor,self.ht)
                if not self.preturn(s):self.stage='检查A'
        try:
            if self.stage=='搜索A':result=self._poll_departure(s,x,y,h)
            else:result=super().guide(s,x,y,h)
        except SearchPending:
            return self._waiting(s)
        if self.stage=='AB':
            self._open_bay(s)
            if before!='AB' and self.hc>self.base_hc+.01:
                self.note=f'AB下降距离不足，CD海拔 {self.base_hc:.0f} → {self.hc:.0f} m（+{self.hc-self.base_hc:.0f} m）'
                log(self.note)
        return result

    def moved_since_stop(self,s):
        old=self.stopped_sample
        return (old is not None and s is not None and s.model==old.model and
                s.map_key==old.map_key and math.dist(xy(s),xy(old))>35)

    def check_respawn(self,sample,objects,now):
        if not self.moved_since_stop(sample):return False
        return super().check_respawn(sample,objects,now)

    def step(self):
        if self.manual_mouse:
            return super().step()
        try:
            self.poll_preview()
            self.refresh_mission(self.previous)
            result=super().step()
            if self.awaiting_respawn and self.stopped_sample is None and self.stage=='final':
                self.stopped_sample=self.previous
            return result
        except (ValueError,RuntimeError,ArithmeticError,KeyError,IndexError) as exc:
            self.cancel_search()
            self.pending_drops=0
            self.joy.throttle_stop()
            self.fallback=str(exc)
            self.note=self.fallback
            log('地空接管：'+self.note+'，退回鼠标指向')
            return None


class AirApp(DynamicApp):
    quick_controller=AirPilot
    # Do not run the legacy preview, which predicts the old dynamic route.
    def draw(self, *, clear=True):
        CombinedApp.draw(self,clear=clear)
        if self.area and self.control.engaged and self.control.previous is not None:
            draw_air_map(self.canvas,self.area[-2:],self.control)

    def run(self):
        try:CombinedApp.run(self)
        finally:
            if self._journal is not None:self._journal.close()
            if getattr(self.control,'air_pool',None) is not None:
                self.control.cancel_air_plan()
                self.control.air_pool.shutdown(wait=False,cancel_futures=True)
            self.control.cancel_search()
            self.control.clear_preview()
            if self.control.preview_pool is not None:
                self.control.preview_pool.shutdown(wait=False,cancel_futures=True)
            if getattr(self.control,'preflight_pool',None) is not None:
                self.control.preflight_pool.shutdown(wait=False,cancel_futures=True)
            if self.control.departure_pool is not None:
                self.control.departure_pool.shutdown(wait=False,cancel_futures=True)

    def __init__(self,args,profiles):
        self.battle_join=BattleJoin()
        CircuitApp.__init__(self,args,profiles)
        self.control.auto_drop=not args.no_auto_drop
        self.control.record_fields=self.record_fields
        self.control.options=DynamicOptions(drop_count=args.drop_count,bay_button=args.bay_button)
        self._terrain_key=None
        self._terrain=None
        self._battle_snapshot_path=None
        self._journal=None
        self.snapshot_dir=Path(args.log).parent/'airfields'

    def before_engagement(self,area,pressed):
        if (area!=self.area or self.args.observe or
                pressed & {'escape','release','quit'}):
            self.battle_join.cancel()

    def auto_engage(self):
        c=self.control
        join=self.battle_join
        if join.area is not None:
            if self.keys & {'map','scoreboard','escape','release'}:return False
            s=c.previous
            ready=(c.reason=='就绪' and s is not None and s.model=='il_28_china' and
                   not is_airborne(s) and runway_at_start(s,c._objects()) is not None)
            if join.poll(self.display_status()=='等待完整飞行遥测',ready,time.monotonic()):
                return True
            if join.resume_at is not None:return False
        if not (c.awaiting_respawn or c.respawn_confirmed):return False
        if not c.moved_since_stop(c.previous) or c.reason!='就绪':return False
        if not super().auto_engage():return False
        return c.respawn_confirmed and runway_at_start(c.previous,c.raw.objects) is not None

    def may_engage(self):
        s=self.control.previous
        if s is None or s.model!='il_28_china':
            log('等待中国 IL-28 遥测')
            return False
        if not is_airborne(s) and ground_start_runway(s,self.control._objects()) is None:
            log('请在友方跑道起点停稳对正，或离地后接管')
            return False
        return True

    def receive_frame(self,sample,raw):
        super().receive_frame(sample,raw)
        if (sample is not None and raw is not None and self._battle_snapshot_path and self.control.engaged
                and sample.at>=getattr(self,'_snapshot_due',0) and isinstance(raw.objects,list)):
            self._snapshot_due=sample.at+1
            if sample.map_key==self._last_field_map:
                self.record_fields(self.control.map_level,sample,raw.objects,changes_only=True)

    def record_fields(self,level,s,objects,*,new_battle=False,changes_only=False):
        # Live only. Offline harnesses use AirPilot without this callback.
        try:
            point=None if is_airborne(s) else (s.east,s.north)
            level_log=getattr(getattr(self,'compass',None),'level_log',None)
            token=(getattr(level_log,'pid',None),getattr(level_log,'load_offset',None))
            key=(level,s.map_key,token)
            self.control.battle_key=key
            if getattr(self,'_journal',None) is None:self._journal=FieldJournal(self.snapshot_dir)
            snapshot=self._journal.record(key,s,objects,runways,point,changes_only,new_battle)
            if snapshot is None:return
            self._battle_snapshot_path=self._journal.path
            self._last_field_map=s.map_key
            self.control.player_side=snapshot['player_side']
            self.control.airfield_snapshot=json.dumps(snapshot,ensure_ascii=False,separators=(',',':'))
            log(f'机场登记：{level}，{self._battle_snapshot_path.name}，固定跑道 {len(snapshot["airfields"])} 条')
        except (OSError,ValueError) as exc:
            log(f'机场登记失败：{exc}')

    def _start(self,*,register=False):
        c=self.control;s=c.previous
        if not self.may_engage():return False
        try:
            if not isinstance(getattr(c.raw,'objects',None),list):raise ValueError('地图对象未就绪')
            level=self.compass.level_log.current_level(self.area[0]) if self.area else None
            if not level:raise ValueError('无法识别当前地图')
            if register:
                self.record_fields(level,s,c.raw.objects)
                # This re-engagement path has already registered the new spawn.
                c.respawn_confirmed=False
            grid=load_grid(level)
            if grid is None:raise ValueError('缺少当前地图的地形网格')
            fields=runway_data(s,c.raw.objects,level,grid)
            if not fields:raise ValueError('没有可用的友方跑道')
            if self._terrain_key!=level:
                self._terrain=SimpleNamespace(meta={'origin_x':grid.origin_x,'origin_z':grid.origin_z},
                    cell=grid.cell_size,img=np.asarray(grid.image),height_min=grid.height_min,
                    height_range=grid.height_scale*65535,water_level=grid.water_level,fully_covered=grid.fully_covered)
                self._terrain_key=level
            c.grid,c.map_level,c.bounds=grid,level,s.map_key[:2]
            if is_airborne(s):
                c.begin_live(self.joystick,fields,self._terrain)
            else:
                c.tr=self._terrain
                c.mission=dict(airfields=fields)
                c.begin_ground(self.joystick)
            return True
        except (ValueError,OSError,RuntimeError,ArithmeticError,KeyError,IndexError) as exc:
            log(f'地空规划未就绪：{exc}')
            return False

    def on_engaged(self):
        c=self.control
        c.return_only=False
        c.bay=None;c.drops=0
        c.strip=Runway(c.previous.north,c.previous.east,c.previous.yaw,1000,c.previous.height)
        c.joy=self.joystick;c.throttle=0
        if not self._start(register=True):
            self.battle_join.cancel()
            self._automatic_mouse_fallback()
        elif 'engage' in self.keys or self.battle_join.area is not None:
            self.battle_join.arm(self.area)

    def _automatic_mouse_fallback(self):
        self._mouse_enter()
        try:
            import winsound
            winsound.PlaySound(str(Path(__file__).with_name('mouse_fallback.wav')),
                               winsound.SND_FILENAME | winsound.SND_ASYNC)
        except (ImportError, RuntimeError, OSError) as exc:
            log(f'鼠标接管提示音不可用：{exc}')

    def _mouse_resume_auto(self):
        if not self._start():
            self.control.enter_mouse_control()
            return False
        self.cursor=None;self.mouse_filter.reset()
        return True

    def handle_mode_keys(self,pressed):
        if self.control.engaged and self.control.fallback:
            self._automatic_mouse_fallback()
            return
        super().handle_mode_keys(pressed)

    def mode_status(self):
        c=self.control
        if not c.engaged and self.battle_join.resume_at is not None:
            left=math.ceil(self.battle_join.resume_at-time.monotonic())
            return f' · 加入战斗后等待 {left} 秒' if left>0 else ' · 等待跑道重生就绪'
        if self.battle_join.area and self.display_status()=='等待完整飞行遥测':
            return ' · 每 10 秒检查加入战斗'
        if c.awaiting_respawn and c.stopped_sample is not None:return ' · 已停稳，等待位置跳变并确认跑道起点'
        if c.respawn_confirmed:return ' · 跑道重生已确认，等待接管'
        if not c.engaged:return ' · 地空记录待命'
        phase=c.profile_status if c.phase=='五边' and c.stage=='final' else c.phase
        level=f' · CD海拔 {c.hc:.0f}m' if c.stage in ('AB','BC','CD') else ''
        return f' · {c.branch} · {phase}{level} · 已发指令 {c.drops}'


COLUMNS='receive_s model phase branch segment_id map_level east_m north_m altitude_m agl_m ias_kmh tas_kmh vy_m_s yaw_rad pitch_rad roll_rad map_dx map_dy gear_pct flaps_pct throttle_pct track_rad anchor_east_m anchor_north_m target_angle_deg bomb_east_m bomb_north_m bomb_run impact_error_m drop_commands manual_mouse roll_sent pitch_sent yaw_sent note markers'.split()
def record(c,output):
    s=c.previous;b=c.bomb_target
    anchor=c.anchor if c.anchor is not None else (None,None)
    return [s.at,s.model,c.phase,c.branch,c.segment_id,c.map_level,s.east,s.north,s.height,s.agl,s.ias,s.tas,s.vy,s.yaw,s.pitch,s.roll,s.map_dx,s.map_dy,s.gear,s.flaps,c.throttle,c.track,*anchor,c.selection_angle,b and b.east,b and b.north,c.bomb_run,c.impact_error,c.drops,c.manual_mouse,*output,c.note,json.dumps(getattr(c,'markers',{}),ensure_ascii=False,default=float)]


def main(argv=None,*,app_type=AirApp,version='D'):
    parser=build_parser(True)
    parser.description=f'战雷 IL-28 {version} 版自动飞控 · 地面停稳起飞，空中按机头 ±10° 自动分支'
    parser.add_argument('--no-auto-drop',action='store_true',help='关闭自动开舱与投放')
    parser.add_argument('--drop-count',type=int,default=2)
    parser.add_argument('--bay-button',type=int,default=11)
    if hasattr(app_type,'choose_lobby_mode'):
        parser.add_argument('--lobby-mode',choices=('choose','always','pausable'),default='pausable',
                            help='局外循环：启动时选择 / 始终循环 / 允许暂停')
    parser.set_defaults(route=False,start_now=False)
    args=parser.parse_args(argv)
    if not args.quick_turn or not args.unrestricted:parser.error('需要快速转向和全包线模式')
    if not args.log:parser.error('请使用记录启动脚本或指定 --log')
    args.hotkeys,saved=load_preferences(args.settings)
    path=args.profiles or Path(__file__).with_name('profiles_combined_snapshot.json')
    raw=json.loads(path.read_text(encoding='utf8')) if args.profiles or saved is None else saved
    if args.configure:
        from .settings_ui import open_settings
        open_settings(args.settings,args.hotkeys,raw);return 0
    import ctypes
    ctypes.windll.user32.SetProcessDpiAwarenessContext(ctypes.c_void_p(-4))
    keys=args.hotkeys
    if hasattr(args,'lobby_mode') and not args.observe:
        args.lobby_mode=app_type.choose_lobby_mode(args.lobby_mode,keys)
    log(f'地空记录试飞：{keys["engage"]} 地面停稳对正起飞，空中机头±10°有目标继续任务，否则返航。{keys["release"]} 鼠标/重新规划，Esc 释放，{keys["quit"]} 关闭。')
    log(f'日志：{args.log}；自动投放：{not args.no_auto_drop and not args.observe}；只读：{args.observe}')
    with args.log.open('x',encoding='utf-8',newline='') as stream:
        writer=csv.writer(stream);writer.writerow(COLUMNS+['start_kind','route_status','route_nodes','approach_mode','glide_ref_msl_m','glide_error_m','sink_ref_m_s','descent_deg','pitch_cmd_deg','player_side','airfield_snapshot']);stream.flush()
        def log_sample(c,output):
            s=c.previous
            final=c.phase in ('五边','拉平') and c.stage=='final'
            angle=math.degrees(math.atan2(-s.vy,math.sqrt(max(0,(s.tas/3.6)**2-s.vy**2)))) if final else None
            extra=[c.profile_status,c.expected_altitude,c.glide_error_m,c.sink_ref,angle,math.degrees(s.pitch)+c.pitch_error_deg] if final else [None]*6
            writer.writerow(record(c,output)+[c.start_kind,c.route_status,json.dumps(c.route_nodes,ensure_ascii=False,default=float)]+extra+[getattr(c,'player_side',None),getattr(c,'airfield_snapshot',None)]);stream.flush()
            c.airfield_snapshot=None
        args.on_sample=log_sample
        app_type(args,parse_profiles(raw)).run()
    return 0

if __name__=='__main__':raise SystemExit(main())
