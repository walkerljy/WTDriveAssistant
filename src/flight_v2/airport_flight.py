"""E: IL-28 airport avoidance, extending the D controller without importing grid fixtures."""
import math as m
from types import SimpleNamespace
import numpy as np
from .air_record import (AirApp, AirPilot, main as run_app, xy, hd, right, u, R, wrap,
                         NEAR_TARGET_M, log, PLAN_CLEARANCE, GUARD_CLEARANCE)
from .airport_routes import LIMIT, candidates, clearance, curve, enemy_centres, legs, runway_end


class AirportPilot(AirPilot):
    enemies = ()
    bend = None
    preferred = None
    back = None
    outbound = None

    def reset_airports(self):
        self.enemies = enemy_centres(self._objects(),self.previous.map_key[:2])
        if not self.enemies:raise ValueError('E：未识别红方机场，无法验证5公里间距')
        self.bend = self.preferred = self.back = self.outbound = None
        self.last_position = xy(self.previous)
        self.check_line(self.last_position,self.last_position)
        log(f'E：识别 {len(self.enemies)} 座红方机场，按水平距离避让5 km')

    def begin_ground(self,joystick):
        self.reset_airports()
        super().begin_ground(joystick)

    def prepare(self,s,fields,terrain,selected=...):
        self.reset_airports()
        if selected is not ... and selected is not None and not self.allowed(xy(selected)):
            selected=None
        super().prepare(s,fields,terrain,selected)
        self.check_line(self.startpos,self.anchor)

    def allowed(self,pos):
        return bool(self.enemies) and all(m.dist(pos,o)>LIMIT for o in self.enemies)

    def available_targets(self,s,objects):
        return [t for t in super().available_targets(s,objects) if self.allowed(xy(t))]

    def check_line(self,*points):
        if clearance(self.enemies,points)<=LIMIT:raise ValueError('E：航迹进入机场5 km限制范围')

    def refresh_mission(self,s):
        if self.awaiting_respawn or self.respawn_confirmed:return
        objects=self._objects()
        current=enemy_centres(objects,s.map_key[:2])
        if any(all(m.dist(o,p)>20 for p in self.enemies) for o in current):
            raise ValueError('E：发现新敌方机场，请重新接管规划')
        self.check_line(self.last_position,xy(s));self.last_position=xy(s)
        if self.stage not in ('TO','final','停稳') and s.agl is not None and s.agl<GUARD_CLEARANCE:
            raise ValueError('E：航路离地高度低于80 m')
        super().refresh_mission(s)

    def select_ground(self,s,target):
        self.check_line(self.startpos,self.anchor)
        if target is None:raise ValueError('E：没有5 km圈外目标，暂不起飞')
        for t in sorted(self.available_targets(s,self._objects()),key=lambda t:t.distance):
            try:
                super().select_ground(s,t)
                return
            except ValueError as exc:log(f'E：跳过目标，{exc}')
        raise ValueError('E：没有可用的圈外航线')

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
            for _,h,out,back in sorted(choices,key=rank):
                self.cd=wrap(h);self.C=self.D-5000*u(h)
                height=self.cd_peak()+150
                if not m.isfinite(height):continue
                self.base_hc=self.hc=self.bomb_level_altitude=height
                self.bomb_heading=self.cd;self.bomb_entry=tuple(self.C)
                self.outbound=out;self.preferred=idx;self.back=back;self.preview_g=g
                return
        raise ValueError('未找到满足机场间距的进入与返航方向')

    def request_preview(self):
        self.clear_preview()
        self.route_status=f'E · {len(self.enemies)} 座机场 · 5 km'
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
        for label in ('P','Q'):self.route_nodes.pop(label,None)
        if leg.side:
            self.route_nodes.update(P=tuple(leg.bend[0]),Q=tuple(leg.bend[-1]))
            self.route_lines['绕行']=np.vstack((leg.arc[-1],leg.bend,g)).tolist()
        else:self.route_lines['返航预计']=[tuple(leg.arc[-1]),tuple(g)]

    def arc_ok(self,o,a,side,turn,h):
        return clearance(self.enemies,curve(o,side,R,a,turn))>LIMIT+1 and super().arc_ok(o,a,side,turn,h)

    def ab(self,s,limit=30):
        sign=-self.outbound.sign
        c=self.C+sign*R*right(self.cd);v=c-xy(s)
        if m.hypot(*v)<=R:return False
        a=hd(v)-sign*m.asin(R/m.hypot(*v));turn=(sign*(self.cd-a))%m.tau
        if turn>m.tau-1e-7:turn=0
        b=c-sign*R*right(a)
        if turn>m.pi or abs(wrap(a-s.yaw))>m.radians(limit) or not self.arc_ok(c,a,sign,turn,self.hc):return False
        if clearance(self.enemies,[xy(s),b])<=LIMIT:return False
        profile=self.rope(s,b,self.hc,end_step_m=100.)
        if profile is None:return False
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
                return self.entry_profile(s,s.height)
        result=super().find_f(s,limit)
        if result is None:return None
        f,_,_,side=result
        if clearance(self.enemies,[xy(s),f,self.G])<=LIMIT:return None
        if side:
            center=f+side*4000*right(hd(f-xy(s)))
            if any(abs(m.dist(center,o)-4000)<=LIMIT for o in self.enemies):return None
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
        return 'B' if self.bend=='arc' else super().attitude_variant

    def guide(self,s,x,y,h):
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


class AirportApp(AirApp):
    quick_controller=AirportPilot


if __name__=='__main__':
    raise SystemExit(run_app(app_type=AirportApp,version='E · 机场避让'))
