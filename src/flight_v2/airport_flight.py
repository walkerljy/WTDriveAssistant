"""E: IL-28 airport avoidance, extending the D controller without importing grid fixtures."""
import math as m
import time
from copy import copy
from concurrent.futures import ThreadPoolExecutor
from threading import Event
from types import SimpleNamespace
import numpy as np
from .air_record import (AirApp, AirPilot, main as run_app, xy, hd, right, u, R, wrap,
                         NEAR_TARGET_M, log, PLAN_CLEARANCE, GUARD_CLEARANCE)
from .airport_routes import LIMIT, EXIT_MARGIN, ESCAPE_BANK, escape_course, candidates, clearance, curve, enemy_runways, same_runway, legs, runway_end
from .air_record import Chain, RouteProbe, DynamicPilot, ground_start_runway, runway_data, forward_target, Autopilot, Runway, track_of
from .link_recovery import LinkRecovery, invalid_frame
from .control import flight_changed
from .dynamic_flight import BAY_OPEN_SECONDS
from .lobby import ARENA, ROOM, SPAWN, TEAM_ERROR, TEAM_BACK, PANEL_CLOSE, Lobby
import win32gui

WAIT='地面待规划'
AIR_WAIT='空中待规划'
ESCAPE='脱离防区'
RETRY=30.
RECOVERY_INTERVAL=.5
PLAN_ERRORS=(ValueError,RuntimeError,ArithmeticError,KeyError,IndexError)


class AirportPilot(AirPilot):
    circle_drops=0
    circle_next=0.
    resume_runway=None
    auto_recover=False
    replan_due=None
    enemies = ()
    bend = None
    preferred = None
    back = None
    outbound = None
    pending_switch = None
    rejected_switch = None
    preflight_pool = None
    preflight_job = None
    temporary_return = False
    landing_committed = False
    retry_at = 0.
    airport_session = None
    preview_tail = None
    air_pool = air_job = None
    event_sink = None
    radar_last = radar_since = None

    def _reset_dynamic(self):
        self.replan_due=None
        self.radar_last=self.radar_since=None
        super()._reset_dynamic()

    def check_radar(self,s):
        # Only bridge a sudden, short discrepancy on a straight cruise leg.
        last=self.radar_last
        self.radar_last=s
        if self.stage in ('TO','final','停稳'):
            self.radar_since=None
            return
        if s.agl is None or not m.isfinite(s.agl):
            if self.radar_since is not None:raise ValueError('雷达复核期间高度丢失')
            return
        if s.agl>=GUARD_CLEARANCE:
            if self.radar_since is not None:
                self.plan_event(f'雷达恢复 {s.agl:.1f} m，复核 {s.at-self.radar_since:.2f} 秒，继续原航段')
                self.radar_since=None
            return
        reason=f'E：航路离地 {s.agl:.1f} m，低于80 m'
        if (self.stage not in ('AB','EF') or self.bend=='arc' or last is None or last.agl is None
                or not 0<s.at-last.at<=.15 or abs(s.height-last.height)>5 or s.vy is None
                or not -6<=s.vy<=10 or s.agl<20 or abs(s.roll)>m.radians(20)
                or (self.radar_since is None and not (last.agl>=110 and last.agl-s.agl>=60))
                or (self.radar_since is not None and s.at-self.radar_since>=RECOVERY_INTERVAL)):
            raise ValueError(reason)
        track=track_of(s)
        axis=xy(s)+np.arange(0,161,10)[:,None]*u(track)
        heights=self.z(axis[:,None,:]+np.linspace(-35,35,5)[None,:,None]*right(track))
        clearance_m=s.height-float(np.max(heights))
        if not m.isfinite(clearance_m) or clearance_m<PLAN_CLEARANCE or s.height-heights[0,2]-s.agl<60:
            raise ValueError(f'{reason}，前方网格净空 {clearance_m:.1f} m')
        if self.radar_since is None:
            self.radar_since=s.at
            self.plan_event(f'雷达突变 {last.agl:.1f}→{s.agl:.1f} m，前方网格净空 {clearance_m:.1f} m，短时防下降')

    def cancel_air_plan(self):
        if self.air_job is not None:
            job,self.air_job=self.air_job,None
            job.trial.cancelled.set();job.future.cancel()

    def plan_event(self,text):
        if self.event_sink:self.event_sink(text)
        else:log(text)

    def submit_air_plan(self,s,fields,terrain,selected,optional):
        self.cancel_air_plan()
        trial=copy(self);trial.joy=trial.record_fields=trial.event_sink=None
        trial.air_pool=trial.air_job=trial.preview_job=trial.departure_job=trial.pending_switch=None
        trial.cancelled=Event();trial.previous=s
        trial.raw=SimpleNamespace(objects=[dict(o) for o in self._objects() if isinstance(o,dict)])
        trial.route_lines={};trial.route_nodes={};trial.markers={}
        def solve():
            if optional:
                trial.reset_airports();trial.prepare_target(s,fields,terrain,selected)
            else:trial.prepare(s,fields,terrain,selected)
        self.air_job=SimpleNamespace(trial=trial,sample=s,epoch=self.plan_epoch,stage=self.stage,
            session=getattr(self,'battle_key',None),optional=optional,selected=selected,
            started=time.monotonic(),future=self.air_pool.submit(solve))

    def begin_live(self,joy,fields,terrain,selected=...):
        s=self.previous
        self.remember_runways(s,self._objects())
        if self.needs_escape(s,3000):
            self.start_escape(s,joy,fields,terrain)
            return
        if self.air_pool is None or self.pending_switch is not None:
            return super().begin_live(joy,fields,terrain,selected)
        # Only a 1 km terrain/airport check runs synchronously on initial capture.
        s=self.previous;self.reset_airports();locked=self.return_only
        try:AirPilot.prepare(self,s,fields,terrain,None)
        finally:self.return_only=locked
        self.check_line(self.startpos,self.anchor)
        self.start_kind='空中';Autopilot.start(self,joy);self._reset_dynamic()
        self.engine_pressed=True;self.extended=False;self.markers={};self.fail=self.fallback=None
        self.strip=Runway(s.north,s.east,self.track,1000,s.height)
        self.phase=self.stage=self.branch=AIR_WAIT;self.note=self.route_status='后台预检空中航线'
        self.submit_air_plan(s,fields,terrain,selected,False)

    def poll_air_plan(self,s):
        job=self.air_job
        if job is None:return
        trial=job.trial;start=job.sample
        stale=(job.epoch is not self.plan_epoch or job.stage!=self.stage or s.map_key!=start.map_key
               or s.model!=start.model or job.session!=getattr(self,'battle_key',None)
               or s.at-start.at>2 or m.dist(xy(s),xy(start))>350
               or abs(s.height-start.height)>40 or abs(wrap(s.yaw-start.yaw))>m.radians(10))
        if not stale and not job.future.done():return
        self.cancel_air_plan()
        elapsed=(time.monotonic()-job.started)*1000
        try:
            if stale:raise ValueError('规划起点或航段已变化')
            job.future.result()
            if trial.enemies!=self.enemies:raise ValueError('机场列表已变化')
            target=trial.bomb_target
            if target is not None and not any(t.key==target.key for t in self.available_targets(s,self._objects())):
                raise ValueError('目标已变化')
            if job.optional and (self.drops or self.pending_drops or self.return_only):raise ValueError('已锁定返航')
            self.check_line(xy(s),trial.anchor)
        except Exception as exc:
            self.plan_event(f'空中预检未采用，耗时 {elapsed:.0f} ms：{exc}')
            if job.optional:
                self.rejected_switch=((self.segment_id,job.selected.key),s.at+10);return
            if self.needs_escape(s,3000):
                self.start_escape(s,self.joy,self.mission['airfields'],self.tr)
                return
            if self.auto_recover and self.stage==AIR_WAIT:
                # Keep guidance active only inside the already checked corridor.
                self.replan_due=s.at+RECOVERY_INTERVAL
                self.note=self.route_status='保持已检查航迹，0.5秒后重试规划'
                return
            raise ValueError(f'空中预检失败：{exc}') from exc
        names=('temporary_return return_only enemies airport_session bend preferred back last_position tr mission '
               'startpos track anchor ht anchor_rise bomb_target selection_angle branch D hc retry_at preview_tail')
        if target is not None:
            names+=' outbound TO cd C base_hc bomb_level_altitude bomb_heading bomb_entry preview_g alternatives'
        self.pending_switch=(s,target,{name:getattr(trial,name) for name in names.split()})
        self.plan_event(f'空中预检通过，耗时 {elapsed:.0f} ms')
        trail=self.trail;self.joy.throttle_stop()
        super().begin_live(self.joy,trial.mission['airfields'],trial.tr,target)
        self.trail=trail

    def remember_runways(self,s,objects):
        session=(getattr(self,'battle_key',None),s.map_key)
        if self.airport_session!=session:
            if self.airport_session is not None:self.enemies=()
            self.airport_session=session
        added=tuple(r for r in enemy_runways(objects,s.map_key[:2])
                    if not any(same_runway(r,old) for old in self.enemies))
        if added:self.enemies+=added
        return added

    def stationary_allowed(self,sample):
        if self.stage==WAIT:return sample.ias<15
        return super().stationary_allowed(sample)

    def cancel_preflight(self):
        if self.preflight_job:
            trial,future=self.preflight_job
            trial.cancelled.set();future.cancel();self.preflight_job=None

    def release(self,reason):
        self.cancel_air_plan()
        self.cancel_preflight()
        self.temporary_return=False
        self.pending_switch=None
        super().release(reason)

    def enter_mouse_control(self):
        self.cancel_air_plan()
        self.cancel_preflight()
        self.landing_committed=bool(self.landing_committed or self.drops or self.pending_drops
                                    or self.stage in ('减速圈','FG','final'))
        super().enter_mouse_control()
        self.return_only=self.landing_committed
        self.temporary_return=False
        self.pending_switch=None

    def reset_airports(self):
        self.remember_runways(self.previous,self._objects())
        self.preview_tail=None
        self.bend = self.preferred = self.back = self.outbound = None
        self.last_position = xy(self.previous)
        self.check_line(self.last_position,self.last_position)
        log(f'E：识别 {len(self.enemies)} 条红方跑道，沿全长避让9 km' if self.enemies else 'E：未见红方跑道，暂不限制机场间距')

    def begin_ground(self,joystick):
        self.circle_drops=0;self.circle_next=0.
        self.resume_runway=None
        self.cancel_air_plan()
        self.cancel_preflight()
        s=self.previous
        if self.respawn_confirmed and self.phase=='停稳' and getattr(self,'record_fields',None):
            self.record_fields(self.map_level,s,self._objects())
        # Initializes control state only. Never enter Autopilot.step until approved.
        DynamicPilot.begin_ground(self,joystick)
        self.landing_committed=self.return_only=self.temporary_return=False
        self.pending_switch=None;self.markers={};self.fail=self.fallback=None
        self.start_kind='地面';self.segment_id+=1;self.selection_angle=None
        self.extended=False;self.takeoff_power=96;self.anchor=self.track=None
        self.remember_runways(s,self._objects());self.retry_at=s.at;self.wait_reason='检查完整航线'
        self.phase=self.stage=self.branch=WAIT
        self.route_status=self.note=self.wait_reason
        joystick.throttle_stop()
        self.ground_tick(s)

    def ground_tick(self,s):
        self.remember_runways(s,self._objects())
        if s.at<self.retry_at:
            self.note=self.route_status=f'{self.wait_reason} · {m.ceil(self.retry_at-s.at)}秒后重试'
            return
        try:
            if not self.preflight_job:
                trial=copy(self);trial.cancelled=Event();trial.joy=None
                trial.raw=SimpleNamespace(objects=[dict(o) for o in self._objects() if isinstance(o,dict)])
                trial.route_lines={};trial.route_nodes={};trial.markers={};trial.preview_job=None
                self.route_status=self.note='地面全程预检中，发动机待命'
                if self.preflight_pool is None:
                    self.preflight_pool=ThreadPoolExecutor(max_workers=1,thread_name_prefix='E-ground')
                self.preflight_job=trial,self.preflight_pool.submit(trial.preflight)
            trial,future=self.preflight_job
            if not future.done():return
            self.preflight_job=None
            future.result()
            objects=self._objects();strip=ground_start_runway(s,objects)
            if (strip is None or s.map_key!=trial.previous.map_key or m.dist(xy(s),trial.startpos)>30
                    or m.dist(xy(strip),xy(trial.strip))>20 or abs(wrap(strip.heading-trial.track))>m.radians(1)
                    or self.airport_session!=trial.airport_session or self.enemies!=trial.enemies
                    or not any(t.key==trial.bomb_target.key for t in trial.available_targets(s,objects))):
                raise ValueError('机场或目标变化')
            if getattr(self,'grid',None) is not None and runway_data(s,objects,self.map_level,self.grid)!=trial.mission['airfields']:
                raise ValueError('友方跑道变化')
            for name in ('strip mission enemies startpos track anchor TO ht mountain_to to_gamma to_ias '
                         'bomb_target D cd C base_hc hc bomb_level_altitude bomb_heading bomb_entry '
                         'outbound preferred back preview_g preview_tail alternatives route_nodes route_lines').split():
                setattr(self,name,getattr(trial,name))
            self.last_position=xy(s);self.started=s.at;self.bend=None
            self.stage='TO';self.phase='启动';self.branch='地面起飞';self.profile_status='起飞'
            self.note=self.route_status='全程预检通过 · '+('9 km胶囊区' if self.enemies else '未见红方跑道，未启用避让')
            self.mark('地面接管',s,self.startpos,s.height);log(self.note)
        except PLAN_ERRORS as exc:
            self.cancel_preflight();self.retry_at=s.at+RETRY;self.wait_reason=str(exc)
            self.remember_runways(s,self._objects())
            self.route_status=self.note=f'{exc} · 30秒后重试';log(self.note)

    def step(self):
        if self.stage=='TO' and self.phase=='启动' and not self.manual_mouse:
            s=self.previous
            if self.remember_runways(s,self._objects()):
                self.joy.throttle_stop();self.drive=0
                self.phase=self.stage=self.branch=WAIT
                self.retry_at=s.at;self.wait_reason='启动期间新增跑道，复核全程'
                self.bomb_target=None;self.clear_preview()
            elif self.bomb_target is None or not any(t.key==self.bomb_target.key for t in self.available_targets(s,self._objects())):
                self.joy.throttle_stop();self.drive=0
                self.bomb_target=None;self.clear_preview()
                self.phase=self.stage=self.branch=WAIT
                self.wait_reason='启动期间目标消失';self.retry_at=s.at+RETRY
        if self.stage==WAIT and not self.manual_mouse:
            self.ground_tick(self.previous)
            if self.stage==WAIT:
                self.dt=None
                return (0.,0.,0.)
        output=super().step()
        if output is not None and self.stage=='减速圈' and self.auto_drop and not self.manual_mouse:
            self.circle_backup(self.previous)
        return output

    def circle_backup(self,s):
        # Once per sortie, independent of CD commands: 8111 cannot confirm stores.
        if self.circle_drops>=3 or self.pending_drops:return
        if self.jet and self.bay is None:
            if self.options.bay_button:DynamicPilot._open_bay(self,s)
            return
        if self.progress<m.pi or s.at<self.circle_next:return
        if self.jet and s.at-self.bay<BAY_OPEN_SECONDS:return
        if self.joy.drop_bomb_series():
            self.circle_drops+=1;self.circle_next=s.at+.20
            self.note=f'减速圈补投 {self.circle_drops}/3 · {m.degrees(self.progress):.1f}°（指令已发，余弹未知）'
            self.plan_event(self.note)

    def preflight(self):
        s=self.previous;self.reset_airports()
        self.strip=ground_start_runway(s,self._objects())
        if self.strip is None or self.bounds!=s.map_key[:2]:raise ValueError('请在友方跑道起点停稳对正')
        if getattr(self,'grid',None) is not None:
            self.mission=dict(airfields=runway_data(s,self._objects(),self.map_level,self.grid))
        if not self.mission['airfields']:raise ValueError('无可用返航机场')
        self.startpos=xy(s);self.track=self.strip.heading
        self.anchor=self.TO=xy(self.strip)+5000*u(self.track)
        self.plan_takeoff();self.stage='TO'
        self.select_ground(s,None)

    def complete_route(self,air=False):
        # Work on a detached copy: the solver writes stage, marks, field and controls.
        probe=copy(self);probe.markers={};probe.route_nodes={};probe.route_lines={};probe.joy=None
        probe.preview_job=None;probe.extended=False
        speed=self.previous.ias if air else self.to_ias
        a=RouteProbe.state_at(probe,self.anchor,self.ht,self.track,speed)
        if not air:a.vy=a.tas/3.6*m.tan(m.radians(self.to_gamma))
        if probe.preturn(a):
            a=RouteProbe.state_at(probe,probe.pexit,self.ht,probe.pcourse,speed)
        probe.stage='检查A'
        if not probe.ab(a,20):
            if air or not Chain.search(probe,a):raise ValueError('离场或AB无解')
            probe.check_line(*[v[:2] for v in probe.departure_ref])
        probe.previous=RouteProbe.state_at(probe,probe.D,probe.hc,probe.cd)
        if not probe.landing(probe.previous):raise ValueError('无完整返航路线')
        for name in ('cd C base_hc hc bomb_level_altitude bomb_heading bomb_entry outbound').split():
            setattr(self,name,getattr(probe,name))
        self.preferred=probe.idx;self.back=probe.leg;self.preview_g=probe.G
        self.preview_tail=probe.planned_tail

    def prepare(self,s,fields,terrain,selected=...):
        pending,self.pending_switch=self.pending_switch,None
        if pending and pending[0] is s and pending[1] is selected:
            self.__dict__.update(pending[2])
            return
        self.reset_airports()
        targets=sorted(self.available_targets(s,self._objects()),key=lambda t:t.distance)
        if selected is ... and not self.return_only:
            # F8/F9 should not pick an off-axis target when the nose points elsewhere.
            targets=[t for t in targets if forward_target(s,[t]) is not None]
            log(f'E：机头±10°可选目标 {len(targets)} 个')
        if not self.return_only:
            if selected is not ... and selected is not None:
                targets.sort(key=lambda t:t.key!=selected.key)
            for t in targets:
                try:
                    self.prepare_target(s,fields,terrain,t)
                    return
                except PLAN_ERRORS as exc:log(f'E：空中跳过目标，{exc}')
            self.temporary_return=True
            self.retry_at=s.at+RETRY
        else:self.temporary_return=False
        super().prepare(s,fields,terrain,None)
        self.back=self.preferred=None
        self.return_only=not self.temporary_return
        if self.temporary_return:self.branch='暂时返航'
        self.check_line(self.startpos,self.anchor)
        if self.temporary_return:
            # Test the whole return at the virtual handoff, within the 1 km climb envelope.
            probe=copy(self);probe.route_lines={};probe.route_nodes={};probe.joy=None
            ceiling=s.height+1000*m.tan(m.radians(5))
            for height in np.arange(self.ht,ceiling+1e-6,10.):
                probe.previous=RouteProbe.state_at(probe,self.anchor,height,self.track,s.ias)
                if probe.landing(probe.previous):
                    self.ht=self.hc=float(height);self.anchor_rise=self.ht-s.height
                    self.back=probe.leg;self.preferred=probe.idx
                    self.preview_g=probe.G;self.preview_tail=probe.planned_tail
                    break
            else:raise ValueError('暂返无安全航线，请手动接管')

    def prepare_target(self,s,fields,terrain,target):
        self.temporary_return=self.return_only=False
        super().prepare(s,fields,terrain,target)
        self.check_line(self.startpos,self.anchor)
        self.complete_route(air=True)

    def can_retarget(self,s,target):
        # No joystick, throttle, or active route changes until the new AB is feasible.
        key=(self.segment_id,target.key)
        if self.rejected_switch and self.rejected_switch[0]==key and s.at<self.rejected_switch[1]:return False
        if self.air_pool is not None:
            if self.air_job is None:self.submit_air_plan(s,self.mission['airfields'],self.tr,target,True)
            return False
        trial=copy(self)
        trial.pending_switch=None
        try:
            trial.reset_airports()
            trial.prepare_target(s,self.mission['airfields'],self.tr,target)
        except (ValueError,RuntimeError,ArithmeticError,KeyError,IndexError) as exc:
            self.rejected_switch=(key,s.at+10)
            log(f'E：新目标预检失败，保留当前航线：{exc}')
            return False
        names=('temporary_return return_only enemies bend preferred back outbound last_position tr mission startpos track anchor ht '
               'anchor_rise bomb_target selection_angle branch TO D cd C base_hc hc bomb_level_altitude '
                'bomb_heading bomb_entry preview_g preview_tail alternatives')
        self.pending_switch=(s,target,{name:getattr(trial,name) for name in names.split()})
        self.rejected_switch=None
        return True

    def allowed(self,pos):
        return clearance(self.enemies,[pos])>LIMIT

    def available_targets(self,s,objects):
        return [t for t in super().available_targets(s,objects) if self.allowed(xy(t))]

    def check_line(self,*points):
        if clearance(self.enemies,points)<=LIMIT:raise ValueError('E：航迹进入跑道9 km胶囊区')

    @staticmethod
    def _remaining_arc(pos,arc):
        # Skip the already flown portion, retaining the chord from the actual position.
        arc=np.asarray(arc)
        i=int(np.argmin(np.linalg.norm(arc-pos,axis=1)))
        return arc[i:]

    def outbound_conflict(self,s,added):
        pos=xy(s);points=[pos];stage=self.stage
        if stage in ('TO','空中介入'):points.append(self.anchor)
        if stage=='TO回转':
            points.extend(self._remaining_arc(pos,curve(self.pc,self.pside,R,self.pstart,self.pangle)))
        if stage=='平飞延伸':points.append(self.ext_end)
        if stage=='离场':points.extend(self._remaining_arc(pos,np.asarray(self.departure_ref)[:,:2]))
        if self.bomb_target is not None:
            if stage!='CD':
                bc=np.asarray(self.route_lines.get('BC',self.outbound.arc[::-1]))
                if stage=='BC':bc=self._remaining_arc(pos,bc)
                points.extend(bc)
            points.append(self.D)
        return clearance(added,points)<=LIMIT+1

    def return_conflict(self,s,added,active):
        pos=xy(s);stage=self.stage if active else 'planned'
        leg=self.leg if active else self.back
        if leg is None:return False  # Actual D will solve with all known runways.
        points=[pos] if active else []
        if stage in ('planned','DE'):
            points.extend(leg.arc if not active else self._remaining_arc(pos,leg.arc))
        if leg.side and stage in ('planned','DE','EF'):
            if stage!='EF' or self.bend=='line':points.extend(leg.bend)
            elif self.bend=='arc':points.extend(self._remaining_arc(pos,leg.bend))
        if stage in ('planned','DE') or (stage=='EF' and self.bend in ('line','arc')):
            tail=self.planned_tail if active else self.preview_tail
            if tail is None:return True
            f,g,far,center=tail
            points.extend((f,g,far))
        else:
            center=None
            if stage in ('EF','减速圈'):
                points.append(self.F)
                if stage=='减速圈':center=self.center
                elif self.circle_side:center=self.F+4000*self.circle_side*right(self.course)
            if stage!='final':points.append(self.G)
            points.append(xy(self.rw)+self.rw.length*u(self.land))
        if center is not None and clearance(added,[center])<=LIMIT+4000:return True
        return clearance(added,points)<=LIMIT+1

    def update_route_for_fields(self,s,added):
        active=self.stage in ('DE','EF','减速圈','FG','final')
        outbound=not active and self.outbound_conflict(s,added)
        inbound=self.return_conflict(s,added,active)
        self.route_status=f'E · {len(self.enemies)} 条跑道 · 9 km胶囊区'
        self.rejected_switch=None
        if not outbound and not inbound:
            self.note='新增跑道不影响剩余航线，继续当前航段';log(self.note);return
        if not active and not outbound and self.bomb_target is not None:
            probe=copy(self);probe.route_lines={};probe.route_nodes={};probe.joy=None
            probe.previous=RouteProbe.state_at(probe,self.D,self.hc,self.cd)
            if probe.landing(probe.previous):
                self.back,self.preferred,self.preview_g=probe.leg,probe.idx,probe.G
                self.preview_tail=probe.planned_tail;self.show_return(self.back,self.preview_g)
                self.note='新增跑道仅影响返程，已更新返航预案';log(self.note);return
        if self.stage=='TO':
            self.select_ground(s,None);return
        if self.stage=='final' and self.phase in ('刹车','停稳'):return
        # Reuse E's complete-route check. Never re-arm a completed payload or
        # interrupt a committed return to pursue a different target.
        locked=bool(self.drops or self.pending_drops or self.return_only or self.landing_committed
                    or self.stage in ('减速圈','FG','final') or (active and not self.temporary_return))
        if active:
            self.return_only=locked;self.temporary_return=not locked
            if self.stage=='final' and (s.agl is None or s.agl<GUARD_CLEARANCE):
                self.stop('新增跑道影响低空进近，请手动接管')
            self.bend=None;self.back=self.preferred=None
            if self.landing(s):
                self.bomb_target=None;self.branch='直接返航' if locked else '暂时返航'
                self.phase='DE'
                self.note='新增跑道影响返程，已重新选场或绕行';log(self.note);return
        trail=self.trail;self.joy.throttle_stop();self.return_only=locked
        self.begin_live(self.joy,self.mission['airfields'],self.tr,selected=None if locked else self.bomb_target)
        self.trail=trail;self.note='新增跑道冲突，已重算：'+self.branch;log(self.note)

    def needs_escape(self,s,lookahead=0):
        if not self.enemies or s.agl is None or not m.isfinite(s.agl) or s.agl<GUARD_CLEARANCE:return False
        pos=xy(s)
        if not lookahead:return clearance(self.enemies,[pos])<=LIMIT
        return clearance(self.enemies,[pos,pos+lookahead*u(track_of(s))])<=LIMIT

    def start_escape(self,s,joy,fields,terrain):
        locked=bool(self.return_only or self.drops or self.pending_drops or self.landing_committed
                    or self.stage in ('减速圈','FG','final') or (self.stage in ('DE','EF') and not self.temporary_return))
        trail=getattr(self,'trail',None)
        self.cancel_air_plan();self.pending_switch=None
        self.tr=terrain;self.mission=dict(airfields=fields)
        self.joy=joy;joy.throttle_stop();Autopilot.start(self,joy);self._reset_dynamic()
        if trail is not None:self.trail=trail
        self.return_only=locked;self.temporary_return=False;self.engine_pressed=True
        self.strip=Runway(s.north,s.east,track_of(s),1000,s.height)
        self.bend=self.anchor=self.selection_angle=self.fallback=self.fail=None
        self.start_kind='空中';self.markers={};self.last_position=xy(s)
        self.phase=self.stage=self.branch=ESCAPE
        self.escape_turn=None;self.escape_height=s.height;self.escape_due=s.at
        self.plan_event(f'进入脱离防区，距最近跑道 {clearance(self.enemies,[xy(s)]):.0f} m')
        self.escape_tick(s)

    def escape_tick(self,s):
        if s.agl is None or not m.isfinite(s.agl) or s.agl<GUARD_CLEARANCE:
            raise ValueError('脱离防区：离地高度不足或缺失')
        pos=xy(s);track=track_of(s);gap=clearance(self.enemies,[pos])
        self.last_position=pos
        if (gap>=LIMIT+EXIT_MARGIN and clearance(self.enemies,[pos+1000*u(track)])>gap
                and not self.needs_escape(s,3000) and abs(s.roll)<m.radians(15)):
            self.plan_event(f'已脱离全部防区，距最近跑道 {gap:.0f} m，重新规划')
            trail=self.trail
            self.begin_live(self.joy,self.mission['airfields'],self.tr)
            self.trail=trail
            return
        if s.at<self.escape_due:return
        self.escape_course,self.escape_turn,path,floor=escape_course(
            self.enemies,pos,track,s.tas/3.6,s.height,self.z,self.escape_turn,s.vy)
        self.escape_height=max(self.escape_height,floor+150)
        self.escape_due=s.at+.25
        self.route_lines[ESCAPE]=path.tolist()
        self.route_status=self.note=f'脱离防区 · 最近跑道 {gap/1000:.2f} km'

    def refresh_mission(self,s):
        if self.awaiting_respawn or self.respawn_confirmed:return
        objects=self._objects()
        added=self.remember_runways(s,objects)
        if added and getattr(self,'record_fields',None):
            self.record_fields(self.map_level,s,objects,changes_only=True)
        if self.stage==ESCAPE:
            if added:self.escape_due=s.at
            self.escape_tick(s);return
        if self.needs_escape(s) or (added and self.needs_escape(s,3000)):
            self.start_escape(s,self.joy,self.mission['airfields'],self.tr);return
        self.check_line(self.last_position,xy(s));self.last_position=xy(s)
        self.check_radar(s)
        if self.stage==AIR_WAIT and self.replan_due is not None:
            if added or s.at>=self.replan_due:
                trail=self.trail
                self.begin_live(self.joy,self.mission['airfields'],self.tr)
                self.trail=trail
            return
        if self.air_job is not None:
            if added:
                self.cancel_air_plan()
                if self.stage==AIR_WAIT:
                    self.begin_live(self.joy,self.mission['airfields'],self.tr);return
            else:
                self.poll_air_plan(s)
                if self.stage in (AIR_WAIT,ESCAPE):return
        if added:
            self.update_route_for_fields(s,added)
            return
        if self.temporary_return:
            if self.drops or self.pending_drops or self.stage in ('减速圈','FG','final'):
                self.temporary_return=False;self.return_only=True
            elif self.stage=='EF' and s.at>=self.retry_at:
                self.retry_at=s.at+RETRY
                for target in sorted(self.available_targets(s,objects),key=lambda t:t.distance):
                    if not self.can_retarget(s,target):continue
                    trail=self.trail;self.joy.throttle_stop()
                    self.begin_live(self.joy,self.mission['airfields'],self.tr,selected=target)
                    self.trail=trail;self.note='暂返结束，恢复任务';log(self.note);break
            return
        super().refresh_mission(s)

    def select_ground(self,s,target):
        self.check_line(self.startpos,self.anchor)
        for t in sorted(self.available_targets(s,self._objects()),key=lambda t:t.distance):
            if self.stage=='TO' and getattr(self,'cancelled',None) and self.cancelled.is_set():raise ValueError('已取消')
            try:
                super().select_ground(s,t)
                self.complete_route();self.request_preview()
                return
            except ValueError as exc:log(f'E：跳过目标，{exc}')
        if self.phase==WAIT:raise ValueError('E：没有可用的圈外航线')
        self.bomb_target=None;self.temporary_return=True;self.retry_at=s.at+RETRY
        self.back=self.preferred=None;self.clear_preview()

    def plan_cd(self,aircraft=None):
        if not self.allowed(self.D):raise ValueError('目标在机场圈内')
        angles=np.radians(np.arange(0,360,5))
        near=aircraft is not None and m.dist(aircraft,self.D)<=NEAR_TARGET_M
        if near:
            axis=hd(aircraft-self.D);angles=np.r_[angles,axis-m.pi/2,axis+m.pi/2]
        distances=np.linspace(0,5000,314)[:,None]
        peaks=np.array([self.z(self.D-distances*u(h)).max() for h in angles])
        if not np.any(np.isfinite(peaks)):raise ValueError('地形覆盖不足')
        angles=angles[np.isfinite(peaks)&(peaks<=np.nanmin(peaks)+100)]
        fields=self.mission['airfields']
        for idx in sorted(range(len(fields)),key=lambda i:m.dist(self.D,fields[i]['center'])):
            g,far=runway_end(fields[idx],self.D)
            if clearance(self.enemies,[g,far])<=LIMIT:continue
            choices=candidates(self.enemies,self.anchor,self.track,self.D,g,angles)
            def rank(item):
                deviation=abs(abs(wrap(item[1]-axis))-m.pi/2) if near else 0
                return round(deviation,10),item[0]
            unique={}
            for score,h,out,back in sorted(choices,key=rank):
                unique.setdefault((h,out.sign),(h,out,back,idx,g,score))
            self.alternatives=list(unique.values())
            raised=[]
            for candidate in self.alternatives:
                if raised and candidate[-1]>=1e6:break
                if not self.select_direction(candidate):continue
                if self.hc<=self.base_hc or candidate[-1]>=1e6 or near:return
                raised.append((self.hc-self.base_hc,candidate))
            if raised:
                self.select_direction(min(raised,key=lambda pair:pair[0])[1]);return
        raise ValueError('未找到满足机场间距的进入与返航方向')

    def bc_height(self,center,course,sign,turn,base):
        # Same three corridors and sample spacing as Chain.arc_ok, including endpoints.
        angles=course+sign*np.linspace(0,turn,max(3,int(turn*R/50)+1))
        vec=np.column_stack((np.cos(angles),-np.sin(angles)))
        samples=center-sign*np.array([R-100,R,R+100])[:,None,None]*vec
        floor=float(self.z(samples).max())+PLAN_CLEARANCE
        if not m.isfinite(floor):return m.inf
        return base+100*max(0,m.ceil((floor-base)/100))

    def select_direction(self,candidate):
        h,out,back,idx,g,_=candidate
        self.cd=wrap(h);self.C=self.D-5000*u(h)
        base=self.cd_peak()+150
        if not m.isfinite(base):return False
        sign=-out.sign;center=self.C+sign*R*right(self.cd)
        height=self.bc_height(center,self.cd-sign*out.turn,sign,out.turn,base)
        if not m.isfinite(height):return False
        self.base_hc=base;self.hc=self.bomb_level_altitude=height
        self.bomb_heading=self.cd;self.bomb_entry=tuple(self.C)
        self.outbound=out;self.preferred=idx;self.back=back;self.preview_g=g
        return True

    def request_preview(self):
        self.clear_preview()
        self.route_status=f'E · {len(self.enemies)} 条跑道 · 9 km胶囊区' if self.enemies else 'E · 未见红方跑道，未启用避让'
        self.route_lines['介入']=[tuple(self.startpos),tuple(self.anchor)]
        if self.bomb_target is not None:
            self.route_nodes.update(A=tuple(self.anchor),B=tuple(self.outbound.arc[-1]),C=tuple(self.C),D=tuple(self.D))
            self.route_lines['BC']=self.outbound.arc.tolist()
            self.show_return(self.back,self.preview_g)

    def show_return(self,leg,g):
        self.route_lines['DE']=leg.arc.tolist()
        self.route_nodes.update(E=tuple(leg.arc[-1]),G=tuple(g))
        self.route_lines.pop('绕行',None)
        self.route_lines.pop('返航预计',None)
        for label in ('P','Q','F'):self.route_nodes.pop(label,None)
        tail=self.planned_tail if self.stage=='DE' else self.preview_tail
        if tail is not None:self.route_nodes['F']=tuple(tail[0])
        if leg.side:
            self.route_nodes.update(P=tuple(leg.bend[0]),Q=tuple(leg.bend[-1]))
            self.route_lines['绕行']=np.vstack((leg.arc[-1],leg.bend,self.route_nodes.get('F',g))).tolist()
        elif tail is None:self.route_lines['返航预计']=[tuple(leg.arc[-1]),tuple(g)]

    def arc_ok(self,o,a,side,turn,h):
        return clearance(self.enemies,curve(o,side,R,a,turn))>LIMIT+1 and super().arc_ok(o,a,side,turn,h)

    def connection(self,s,limit):
        sign=-self.outbound.sign
        c=self.C+sign*R*right(self.cd);v=c-xy(s)
        if m.hypot(*v)<=R:return None
        a=hd(v)-sign*m.asin(R/m.hypot(*v));turn=(sign*(self.cd-a))%m.tau
        if turn>m.tau-1e-7:turn=0
        b=c-sign*R*right(a)
        if turn>m.pi or abs(wrap(a-s.yaw))>m.radians(limit):return None
        if clearance(self.enemies,[xy(s),b])<=LIMIT:return None
        height=self.bc_height(c,a,sign,turn,self.base_hc)
        if not m.isfinite(height) or not self.arc_ok(c,a,sign,turn,height):return None
        profile=self.rope(s,b,height,end_step_m=100.)
        if profile is None:return None
        return b,sign,turn,a,profile,c

    def ab(self,s,limit=30):
        result=self.connection(s,limit)
        if result is None and self.stage=='检查A' and getattr(self,'alternatives',None):
            trial=copy(self)
            for candidate in self.alternatives:
                if candidate[1] is self.outbound or candidate[-1]>=1e6:continue
                if not trial.select_direction(candidate):continue
                result=trial.connection(s,limit)
                if result is not None:
                    self.select_direction(candidate);self.request_preview();break
        if result is None:return False
        b,sign,turn,a,profile,c=result
        self.hc=self.bomb_level_altitude=float(profile['H'][-1])
        self.B,self.sign,self.turn,self.course,self.pr=b,sign,turn,a,profile
        self.origin=xy(s);self.stage='AB';self.mark('A',s,xy(s),s.height)
        self.route_lines['BC']=curve(c,sign,R,a,turn).tolist()
        return True

    def _poll_departure(self,s,x,y,h):
        result=super()._poll_departure(s,x,y,h)
        if self.stage=='离场':self.check_line(xy(s),*[v[:2] for v in self.departure_ref])
        return result

    def plan_field(self,s,idx):
        g,far=runway_end(self.mission['airfields'][idx],xy(s))
        self.field_failure='E：返航间距或地形不可行'
        if clearance(self.enemies,[g,far])<=LIMIT:return False
        options=legs(self.enemies,xy(s),s.yaw,g)
        def rank(leg):
            b=self.back
            prefer=idx==self.preferred and b is not None and (leg.sign,leg.side,leg.radius)==(b.sign,b.side,b.radius) and (not leg.side or m.dist(leg.obstacle,b.obstacle)<20)
            return not prefer,leg.cost
        for leg in sorted(options,key=rank):
            self.leg=leg;self.bend=None;self.nominal=True
            if super().plan_field(s,idx):
                self.nominal=False
                self.show_return(leg,g)
                return True
        return False

    def landing(self,s,*,retry=False):
        # Keep the previous airport only if the current live approach is feasible.
        if not retry and self.resume_runway is not None and self.return_only:
            point,self.resume_runway=self.resume_runway,None
            for idx,field in enumerate(self.mission['airfields']):
                if min(m.dist(point,end) for end in field['endpoints'])<=20:
                    self.failed_fields=set();self.field_attempts=[]
                    if self.plan_field(s,idx):
                        self.field_attempts.append((idx,'重接原机场'))
                        self.note=f'重接原返航机场 {idx+1}'
                        return True
                    break
        return super().landing(s,retry=retry)

    def find_f(self,s,limit):
        leg=self.leg
        if self.nominal:
            if self.sign!=leg.sign:return None
            self.course,self.turn,self.planned_e=leg.course,leg.turn,leg.arc[-1]
            if not self.arc_ok(self.de_center,self.previous.yaw,self.sign,self.turn,s.height):return None
            s=SimpleNamespace(east=self.planned_e[0],north=self.planned_e[1],height=s.height,yaw=self.course,vy=0.,tas=s.tas)
            if leg.side:
                self.enter=leg.bend[0];self.exit_angle=leg.exit
                self.arc_floor=float(self.z(leg.bend).max())+PLAN_CLEARANCE
                if not m.isfinite(self.arc_floor):return None
                entry=self.entry_profile(s,s.height)
                if entry is None:return None
                # Verify Q→F, deceleration circle, FG and runway before committing to DE.
                tail=copy(self);tail.nominal=False;tail.planned_e=leg.bend[-1];tail.course=leg.exit
                q=RouteProbe.state_at(tail,tail.planned_e,float(entry['H'][-1]),leg.exit)
                if tail.find_f(q,limit) is None:return None
                self.planned_tail=tail.planned_tail
                return entry
        result=super().find_f(s,limit)
        if result is None:return None
        f,_,_,side=result
        if clearance(self.enemies,[xy(s),f,self.G])<=LIMIT:return None
        center=None
        if side:
            center=f+side*4000*right(hd(f-xy(s)))
            if clearance(self.enemies,[center])<=LIMIT+4000:return None
        self.planned_tail=(f,self.G,xy(self.rw)+self.rw.length*u(self.land),center)
        return result

    def entry_profile(self,s,base):
        target=base if base>=self.arc_floor else m.ceil(self.arc_floor/10)*10
        return self.rope(s,self.enter,target,end_step_m=10.)

    def ef(self,s,limit=30):
        if not self.leg.side:return super().ef(s,limit)
        self.origin=xy(s);self.course=hd(self.enter-self.origin)
        if clearance(self.enemies,[self.origin,self.enter])<=LIMIT:return False
        self.pr=self.entry_profile(s,self.hc)
        if self.pr is None:return False
        self.bend='line';self.arc_height=float(self.pr['H'][-1]);self.stage='EF'
        self.route_status=f'E · 绕行 {self.leg.radius/1000:g} km · 海拔 {self.arc_height:.0f} m'
        log(self.route_status);self.mark('E',s,self.origin,s.height)
        return True

    @property
    def attitude_variant(self):
        return 'B' if self.bend=='arc' or self.stage==ESCAPE else super().attitude_variant

    def guide(self,s,x,y,h):
        if self.stage==ESCAPE:
            return self.fly(s,self.escape_course,max(s.height,self.escape_height),600,ESCAPE_BANK)
        if self.radar_since is not None and self.stage in ('AB','EF'):
            return self.fly(s,s.yaw,s.height+10,s.ias,feed=4.)
        if self.stage==AIR_WAIT:
            along=float((xy(s)-self.startpos)@u(self.track))
            if along>=1000 or abs((xy(s)-self.startpos)@right(self.track))>100:
                self.stop('空中规划等待超出已检查走廊')
            slope=min(m.tan(m.radians(5)),self.anchor_rise/1000)
            height=self.ht-self.anchor_rise+max(0.,along)*slope
            return self.fly(s,self.line_course(s,self.startpos,self.track),height,600,feed=s.tas/3.6*slope)
        if self.stage=='TO' and x>=5000 and self.temporary_return:
            result=super().guide(s,x,y,h)
            self.return_only=False
            return result
        if self.stage=='EF' and self.bend in ('line','arc'):
            pos=xy(s);v=s.tas/3.6
            o,side,r=self.leg.obstacle,self.leg.side,self.leg.radius
            if self.bend=='line':
                self.phase='绕行直线';along=(pos-self.origin)@u(self.course)
                if self.pr['D']-along>v*1.2:
                    height=float(np.interp(along,self.pr['s'],self.pr['H']))
                    i=int(np.clip(along/self.pr['ds'],0,self.pr['M']-2))
                    feed=v*m.tan(m.radians(self.pr['gamma_deg'][i]))
                    height+=10*np.clip(min(along,self.pr['D']-along)/2000,0,1)
                    return self.fly(s,self.line_course(s,self.origin,self.course),height,600,feed=feed)
                self.bend='arc';self.radial=hd(pos-o)
                self.remaining=(side*(self.exit_angle-self.radial-side*m.pi/2))%m.tau
            self.phase='绕行圆弧';radial=hd(pos-o)
            self.remaining-=side*wrap(radial-self.radial);self.radial=radial
            if self.remaining>v*1.2/r:
                bank=self.arc_bank(s,o,side,r,25,55)
                self.course=radial+side*m.pi/2;self.origin=o+r*u(radial)
                return self.fly(s,s.yaw+m.radians(side*bank/1.6),self.arc_height,600,55)
            self.bend='done';self.planned_e=pos;self.course=self.exit_angle
            entry=self.markers['E']
            if not super().ef(s):return self.stop('绕行后无法接回 F')
            self.markers['E']=entry
            self.route_lines['绕行'][-1]=tuple(self.F)
        return super().guide(s,x,y,h)


class AirportApp(LinkRecovery,AirApp):
    quick_controller=AirportPilot
    join_paused=False
    lobby=None
    retry_auto=None

    @staticmethod
    def choose_lobby_mode(mode,keys):
        if mode=='choose':
            print('局外循环模式：\n  1  始终循环：退出接管后自动继续识别，Esc 不暂停局外循环'
                  f'\n  2  允许暂停：待命时 {keys["release"]} 暂停/恢复，Esc 暂停')
            while mode=='choose':
                choice=input('请选择 1 或 2，回车选 1：').strip()
                if choice in ('','1'):mode='always'
                elif choice=='2':mode='pausable'
        log('局外模式：'+('始终循环' if mode=='always' else '允许暂停')+f' · {keys["quit"]} 退出程序')
        return mode

    def __init__(self,args,profiles):
        super().__init__(args,profiles)
        self.always_lobby=args.lobby_mode=='always'
        self.control.auto_recover=self.always_lobby
        self.control.air_pool=ThreadPoolExecutor(max_workers=1,thread_name_prefix='E-air')
        self.control.event_sink=self.link_event

    def before_engagement(self,area,pressed):
        # A foreground loss suspends polling without disarming the current window.
        join=self.battle_join
        if pressed & {'escape','quit','release'} or self.args.observe:self.rejoin=None
        if not self.control.engaged or pressed & {'escape','quit'}:self.retry_auto=None
        if self.args.observe or pressed & {'escape','quit'}:
            join.cancel()
            if area is not None:self.join_paused=not self.always_lobby
            return
        if area is None:return
        if not self.always_lobby and 'release' in pressed and not self.control.engaged:
            self.join_paused=not self.join_paused
            self.link_event('F9：局外识别及重生循环'+('暂停' if self.join_paused else '恢复'))
        if join.area is None:return
        if area[0]!=join.area[0] or win32gui.GetForegroundWindow()!=self.game_hwnd:
            join.cancel()
            self.link_event('游戏窗口已更换，取消加入战斗循环')
            return
        join.area=area

    def rejoin_ready(self,hwnd):
        job=self.rejoin;c=self.control;s=c.previous;now=time.monotonic()
        if job is None:return False
        if (not self.always_lobby or now>job.expires or hwnd!=job.hwnd or self.area[0]!=job.pid
                or (s is not None and (s.model!=job.sample.model or s.map_key!=job.sample.map_key))):
            self.rejoin=None;self.link_event('取消重接：等待超时或窗口、机型、地图变化');return False
        if s is None or now<job.due or self.keys or c.dt is None or c.reason!='就绪':return False
        job.due=now+RECOVERY_INTERVAL
        if invalid_frame(c,s,c.raw,now,require_engine=True):return False
        if s.agl is None or not m.isfinite(s.agl):return False
        if s.agl<=12:
            self.rejoin=None;self.link_event('取消空中重接：已接近地面');return False
        if s.agl<GUARD_CLEARANCE or s.at<=job.sample.at or flight_changed(job.sample,s):return False
        level_log=self.compass.level_log
        level=level_log.current_level(job.pid)
        if not level:return False
        if job.battle!=(level,s.map_key,(level_log.pid,level_log.load_offset)):
            self.rejoin=None;self.link_event('取消重接：地图加载记录变化');return False
        return True

    def auto_engage(self):
        join=self.battle_join
        if self.join_paused or self.area is None or self.args.observe or self.control.engaged:return False
        hwnd=win32gui.GetForegroundWindow()
        if not hwnd or (join.area is not None and (self.area!=join.area or hwnd!=self.game_hwnd)):
            return False
        # Lobby recognition is independent of F8, respawn arming and 8111 status.
        if not self.keys & {'map','scoreboard','escape','release','quit','engage'}:
            if self.lobby is None:self.lobby=Lobby()
            scan_spawn=join.area is None or (self.always_lobby and not join.from_arena and join.resume_at is None
                                             and self.display_status()!='等待完整飞行遥测')
            if self.lobby.poll(self.area,hwnd,spawn=scan_spawn):
                self.rejoin=None
                self.link_event(f'局外：{self.lobby.last_action}，已发送系统点击')
                if self.lobby.last_action in (TEAM_ERROR,TEAM_BACK,PANEL_CLOSE):
                    join.cancel()
                elif self.lobby.last_action==SPAWN:
                    self.game_hwnd=hwnd
                    join.arm(self.area)
                    join.clicked()
                elif self.lobby.last_action in (ARENA,ROOM):
                    self.game_hwnd=hwnd
                    join.arm(self.area,from_arena=True)
                    self.link_event('局外加入已发送，开启左上角加入战斗检查')
                return False
        if self.rejoin_ready(hwnd):return True
        attempts=join.attempts
        ready=super().auto_engage()
        if ready or join.attempts!=attempts:self.rejoin=None
        if join.attempts!=attempts:self.link_event(f'加入战斗：第 {join.attempts} 次系统点击已发送')
        return ready

    def on_engaged(self):
        self.retry_auto=None
        self.game_hwnd=win32gui.GetForegroundWindow()
        self.lost_at=None
        self.join_paused=False
        c=self.control
        job,self.rejoin=self.rejoin,None
        c.resume_runway=None
        if job is not None and c.previous.agl is not None and c.previous.agl>12:
            s=c.previous
            level_log=self.compass.level_log
            level=level_log.current_level(self.area[0])
            if (job.hwnd==self.game_hwnd and self.area[0]==job.pid and time.monotonic()<=job.expires
                    and job.battle==(level,s.map_key,(level_log.pid,level_log.load_offset))
                    and not flight_changed(job.sample,s)):
                c.drops,c.bay=job.drops,job.bay
                c.landing_committed=c.return_only=job.locked
                c.temporary_return=False;c.resume_runway=job.runway
                c.joy=self.joystick;c.throttle=0;c.fallback=None
                self.link_event(f'模式1：同局空中重接，保留投放 {c.drops} 次')
                if not self._start(register=True):
                    self.rejoin=job;job.due=time.monotonic()+RECOVERY_INTERVAL
                    c.release('重接预检未就绪，保持中立');self.drop_outputs()
                else:self.battle_join.arm(self.area)
                return
            if 'engage' not in self.keys:
                c.release('重接复核未通过，取消旧任务');self.drop_outputs();return
        c.landing_committed=False
        if c.previous.agl is not None and c.previous.agl<=12:
            c.circle_drops=0;c.circle_next=0.
        super().on_engaged()

    def _automatic_mouse_fallback(self):
        c=self.control;s=c.previous
        if (self.always_lobby and not self.args.observe and s is not None and c.fallback
                and getattr(c,'battle_key',None) and s.agl is not None and s.agl>=GUARD_CLEARANCE
                and c.stage not in ('TO','final','停稳',WAIT) and not c.manual_mouse):
            self.link_event('模式1：航线异常，保持中立重试：'+c.fallback)
            self.queue_rejoin(time.monotonic())
            if self.rejoin is not None:
                self.rejoin.due=time.monotonic()+RECOVERY_INTERVAL
                c.fallback=None;c.release('等待空中预检重试');self.drop_outputs();return
        self.link_event('自动回退：'+str(c.fallback or '接管预检未就绪'))
        super()._automatic_mouse_fallback()
        if self.always_lobby and s is not None and not self.args.observe:
            self.retry_auto=(s.at+RECOVERY_INTERVAL,s.map_key,s.model,self.game_hwnd,getattr(c,'battle_key',None))
            self.link_event('模式1：每0.5秒复核自动接管，F9 保持手动')

    def retry_automatic(self):
        c=self.control;s=c.previous
        due,key,model,hwnd,battle=self.retry_auto
        if (not self.always_lobby or not c.engaged or not c.manual_mouse or self.args.observe
                or self.game_hwnd!=hwnd or getattr(c,'battle_key',None)!=battle
                or (s is not None and (s.map_key!=key or s.model!=model))):
            self.retry_auto=None;return
        if (s is None or s.at<due or c.dt is None or self.lost_at is not None or self.area is None
                or self.keys or win32gui.GetForegroundWindow()!=hwnd):return
        self.retry_auto=(s.at+RECOVERY_INTERVAL,key,model,hwnd,battle)
        if invalid_frame(c,s,c.raw,time.monotonic(),require_engine=True):return
        if s.agl is None or not m.isfinite(s.agl):return
        if s.agl<GUARD_CLEARANCE and (s.agl>12 or ground_start_runway(s,c._objects()) is None):return
        if self._mouse_resume_auto():
            self.retry_auto=None
            if self.battle_join.area is None:self.battle_join.arm(self.area)
            self.link_event('模式1：重新进入自动预检')

    def handle_mode_keys(self,pressed):
        if self.retry_auto is not None:
            if 'release' in pressed:
                self.retry_auto=None
                self.link_event('F9：停止自动重试，保持手动')
                return
            self.retry_automatic()
            return
        if 'release' in pressed and self.control.engaged and self.control.fallback:
            self.control.fallback=None
        super().handle_mode_keys(pressed)
        if self.control.engaged and self.battle_join.area is not None:
            self.join_paused=not self.always_lobby and self.control.manual_mouse
        if 'release' in pressed and self.control.engaged:
            self.link_event('F9：'+self.control.branch)

    def mode_status(self):
        c=self.control
        if self.rejoin is not None and not c.engaged:return ' · 等待同局重接，F9 取消'
        if self.retry_auto is not None and c.engaged:return ' · 每0.5秒重试自动，F9 保持手动'
        if not c.engaged and not self.args.observe:
            if self.join_paused:return ' · 局外识别已暂停，F9 恢复'
            if self.always_lobby:
                if self.battle_join.from_arena:return ' · 始终循环 · 每 10 秒检查加入战斗'
                if self.battle_join.resume_at is None:return ' · 局外识别中 · 始终循环'
                return ' · 始终循环'+super().mode_status()
            if self.battle_join.area is None:return ' · 局外识别中，F9 暂停'
            if self.battle_join.from_arena:return ' · 局外已请求加入，每 10 秒检查加入战斗'
        if c.engaged and c.stage==WAIT:return ' · '+c.route_status
        return super().mode_status()+(' · 暂返，等待可用目标' if c.engaged and c.temporary_return else '')


if __name__=='__main__':
    raise SystemExit(run_app(app_type=AirportApp,version='E · 机场避让'))
