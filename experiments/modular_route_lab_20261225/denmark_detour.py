"""Offline only: Denmark screenshot obstacles (metres), fixed target 3."""
import math as m
import sys
import os
import numpy as np
import check_tracking as ct
from src.flight_v2.air_record import AirPilot, RouteProbe, xy, u, right, wrap, R

AIR=np.array([[-54007,-39919],[10809,-38839],[40768,-37831]])
def dist(ps):
    v=np.diff(ps,axis=0);r=AIR[:,None,:]-np.array(ps)[None,:-1]
    f=np.clip((v*r).sum(2)/np.maximum((v*v).sum(1),1e-10),0,1)
    return np.linalg.norm(r-f[:,:,None]*v,axis=2).min()
class Stop(Exception):pass
class Other(RouteProbe):
    def find_f(self,s,limit):
        if dist([self.planned_e,self.G])<5500:return None
        return super().find_f(s,limit)
class P(AirPilot):
    def plan_cd(self,aircraft=None):
        super().plan_cd(aircraft)
        assert dist([self.D,self.D])>5000
        for angle in range(0,360,5):
            self.cd=m.radians(angle);self.C=self.D-5000*u(self.cd);self.hc=self.cd_peak()+150.
            q=Other(self);s=q.state_at(q.anchor,q.ht,q.track,q.ias)
            if q.preturn(s):s=q.state_at(q.pexit,q.ht,q.pcourse)
            if not q.ab(s,20):continue
            q.departure=lambda *a:True;n,segs,status=q.build()
            if status.startswith('全程') and dist(segs['AB'])>5500:
                print(angle,*(round(dist(segs[k])/1000,2) for k in ['AB','BC','CD','DE','EF']),np.round(self.C/1000,1))
        raise Stop
if __name__=='__main__' and len(sys.argv)==1:
    try:ct.run('denmark3','offline',P)
    except Stop:pass

def hd(v):return m.atan2(*v)
class Detour(AirPilot):
    bend=None
    @property
    def attitude_variant(self):
        if self.bend=='arc' and os.getenv('ARC_B'):return 'B'
        return super().attitude_variant
    def plan_cd(self,aircraft=None):
        super().plan_cd(aircraft)
        self.cd=m.radians(float(sys.argv[1]));self.C=self.D-5000*u(self.cd)
        self.base_hc=self.hc=self.cd_peak()+150
        self.bomb_entry=tuple(self.C);self.bomb_heading=self.cd;self.bomb_level_altitude=self.hc
        assert dist([self.C,self.D])>5500
    def find_f(self,s,limit):
        if self.bend=='done':return super().find_f(s,limit)
        self.O=AIR[1].astype(float);self.radius=float(sys.argv[2]);v=self.O-self.de_center
        k=(self.sign*R-self.radius)/m.hypot(*v)
        if abs(k)>=1:return None
        angle=hd(v)+m.asin(k);turn=(self.sign*(angle-self.previous.yaw))%m.tau
        e=self.de_center-self.sign*R*right(angle);p=self.O-self.radius*right(angle)
        b=hd(self.G-self.O)+m.asin(self.radius/m.dist(self.G,self.O))
        q=self.O-self.radius*right(b)
        if not (0<b-angle<m.pi and (p-e)@u(angle)>2500):return None
        # Round the intersection of both tangents, keeping each straight tangent.
        if len(sys.argv)>3:
            radius=float(sys.argv[3]);shift=(self.radius-radius)/m.cos((b-angle)/2)
            self.O=self.O-shift*right((angle+b)/2);self.radius=radius
            p=self.O-radius*right(angle);q=self.O-radius*right(b)
        arc=np.array([self.O-self.radius*right(a) for a in np.linspace(angle,b,101)])
        # For concentric arcs the central distance is exact. Chords cut inside
        # by the sagitta, so use them only against the other two airports.
        if len(sys.argv)==3:
            clearance=min(dist([e,p]),dist([q,self.G]),self.radius,
                          np.linalg.norm(AIR[[0,2]]-self.O,axis=1).min()-self.radius)
        else:clearance=dist([e,*arc,self.G])
        if clearance<5500-1e-6 or self.z(arc).max()+120>s.height:return None
        if not self.arc_ok(self.de_center,self.previous.yaw,self.sign,turn,s.height):return None
        self.turn,self.course,self.planned_e=turn,angle,e
        self.enter,self.leave,self.exit_angle=p,q,b
        print('TANGENT',e,p,q,'deg',m.degrees(angle),m.degrees(b),'alt',s.height)
        return True
    def ef(self,s,limit=30):
        self.bend='line';self.origin=xy(s);self.course=hd(self.enter-self.origin)
        self.pr=self.rope(s,self.enter,self.hc)
        if self.pr is None:return False
        self.stage='EF';self.mark('E',s,self.origin,s.height);return True
    def guide(self,s,x,y,h):
        if self.stage=='EF' and self.bend in ('line','arc'):
            self.phase='绕行直线' if self.bend=='line' else '绕行圆弧'
            pos=xy(s);v=s.tas/3.6
            if self.bend=='line':
                along=(pos-self.origin)@u(self.course)
                if self.pr['D']-along>v*1.2:
                    height=float(np.interp(along,self.pr['s'],self.pr['H']))
                    return self.fly(s,self.line_course(s,self.origin,self.course),height,600)
                self.bend='arc'
            radial=hd(pos-self.O);a=radial+m.pi/2
            if wrap(self.exit_angle-a)>v*1.2/self.radius:
                bank=self.arc_bank(s,self.O,1,self.radius,25,55)
                self.course=a;self.origin=self.O+self.radius*u(radial)
                return self.fly(s,s.yaw+m.radians(bank/1.6),self.hc,600,55)
            self.bend='done';self.planned_e=pos;self.course=self.exit_angle
            if not super().ef(s):return self.stop('绕行后无法接回 F')
            print('JOIN',pos,self.F,'min',dist([pos,self.F]))
        return super().guide(s,x,y,h)
if __name__=='__main__' and len(sys.argv)>1:
    ct.run('denmark3',('arcB' if os.getenv('ARC_B') else 'arc')+'-'.join(sys.argv[1:]),Detour)
