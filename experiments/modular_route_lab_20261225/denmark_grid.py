"""Offline only. Set DENMARK_GRID=20 for the independent 400-cell experiment."""
import math as m, json, sys, os, contextlib, concurrent.futures as cf
from denmark_detour import AIR, dist, ct, AirPilot, xy, right, u, R, wrap, hd, np
O=AIR[1]; A=np.array([57492.,24681.9]);F=np.array([58151.75,25435.74]);OUT=ct.ROOT/'flight_records/sim/denmark-grid'
N=int(os.environ.get('DENMARK_GRID','10'))
if N not in (10,20):raise ValueError(N)
if N==20:OUT=OUT.with_name('denmark-grid400')
width=len(str(N-1));offset=(N-1)*500
points={f'{j:0{width}}{i:0{width}}':O+[i*1000-offset,offset-j*1000] for j in range(N) for i in range(N)}

def options(d,h,end):
    # From D, with directed initial heading, via a 2km turn then optionally a tangent arc.
    for sign in [-1,1]:
        c=d+sign*R*right(h)
        for side,r in [(0,0)]+([] if end is A else [(s,r) for r in [6000,5500,5200] for s in (-1,1)]):
            v=(O if side else end)-c;k=(sign*R-side*r)/m.hypot(*v)
            if abs(k)>=1:continue
            a=hd(v)+m.asin(k);turn=(sign*(a-h))%m.tau
            if turn>m.radians(245):continue
            e=c-sign*R*right(a);p=O-side*r*right(a) if side else end
            if (p-e)@u(a)<2200:continue
            b=hd(end-O)+m.asin(side*r/m.dist(end,O)) if side else a
            arc=(side*(b-a))%m.tau
            if side and not .1<arc<3.8:continue
            q=O-side*r*right(b) if side else end
            t=np.linspace(h,h+sign*turn,100);curve=c-sign*R*np.column_stack((np.cos(t),-np.sin(t)))
            if side:
                t=np.linspace(a,a+side*arc,150);curve=np.vstack((curve,O-side*r*np.column_stack((np.cos(t),-np.sin(t)))))
            clearance=dist(np.vstack((curve,end)));length=R*turn+m.dist(e,p)+r*arc+m.dist(q,end)
            yield dict(sign=sign,a=a,b=b,side=side,r=r,turn=turn,clearance=float(clearance),length=length)

def plan(d):
    if dist([d,d])<=5000:return None
    best=None
    for deg in range(0,360,5):
        h=m.radians(deg);c=d-5000*u(h);cd=dist([c,d])
        if cd<5040:continue
        def cost(v):return v['length']+2000*bool(v['side'])+max(0,5600-v['clearance'])*10
        outs=[v for v in options(c,h+m.pi,A) if v['turn']<=m.pi and not v['side']]
        if not outs:continue
        back=list(options(d,h,F))
        if not back:continue
        for x in outs:
            if abs(wrap(x['b']+m.pi-m.radians(221.192)))>m.radians(20):continue
            for y in back:
                gap=min(x['clearance'],cd,y['clearance']);score=cost(x)+cost(y)+max(0,5500-gap)*100
                if best is None or score<best['score']:best=dict(score=score,deg=deg,out=x,back=y,gap=gap)
    return best

def screen(key):
    d=points[key];row=dict(key=key,east=int(d[0]),north=int(d[1]),distance=m.dist(d,O),plan=plan(d));(OUT/f'{key}.json').write_text(json.dumps(row));return key,round(row['distance']),None if not row['plan'] else (row['plan']['deg'],round(row['plan']['gap']),row['plan']['out']['side'],row['plan']['back']['side'])
if __name__=='__main__' and sys.argv[1]=='plan':
    OUT.mkdir(exist_ok=True,parents=True)
    with cf.ProcessPoolExecutor(5) as pool:
        for v in pool.map(screen,points):
            if v[1]>5000:print(v,flush=True)

class Grid(AirPilot):
    bend=None
    @property
    def attitude_variant(self):return 'B' if self.bend=='arc' else super().attitude_variant
    def plan_cd(self,aircraft=None):
        assert m.dist(self.D,self.goal)<.1
        self.cd=m.radians(self.plan['deg']);self.C=self.D-5000*u(self.cd)
        self.base_hc=self.hc=self.cd_peak()+150
        self.bomb_entry=tuple(self.C);self.bomb_heading=self.cd;self.bomb_level_altitude=self.hc
    def ab(self,s,limit=30):
        sign=-self.plan['out']['sign'];c=self.C+sign*R*right(self.cd);v=c-xy(s)
        a=hd(v)-sign*m.asin(R/m.hypot(*v));turn=(sign*(self.cd-a))%m.tau;b=c-sign*R*right(a)
        if abs(wrap(a-s.yaw))>m.radians(limit) or not self.arc_ok(c,a,sign,turn,self.hc):return False
        p=self.rope(s,b,self.hc,end_step_m=100.)
        if p is None:return False
        self.hc=self.bomb_level_altitude=float(p['H'][-1]);self.B,self.sign,self.turn,self.course,self.pr=b,sign,turn,a,p
        self.origin=xy(s);self.stage='AB';self.mark('A',s,xy(s),s.height);return True
    def find_f(self,s,limit):
        if self.bend=='done':return super().find_f(s,limit)
        opt=self.plan['back'];self.side=side=opt['side'];self.radius=r=opt['r']
        if self.sign!=opt['sign']:return None
        if not side:return super().find_f(s,limit)
        v=O-self.de_center;k=(self.sign*R-side*r)/m.hypot(*v)
        if abs(k)>=1:return None
        a=hd(v)+m.asin(k);turn=(self.sign*(a-self.previous.yaw))%m.tau
        if not self.arc_ok(self.de_center,self.previous.yaw,self.sign,turn,s.height):return None
        self.turn,self.course,self.planned_e=turn,a,self.de_center-self.sign*R*right(a)
        self.enter=O-side*r*right(a);self.exit_angle=hd(self.G-O)+m.asin(side*r/m.dist(self.G,O))
        arc=(side*(self.exit_angle-a))%m.tau
        samples=np.array([O-side*r*right(t) for t in np.linspace(a,a+side*arc,300)])
        self.arc_floor=float(self.z(samples).max())+100
        if not m.isfinite(self.arc_floor):return None
        if self.arc_floor<=s.height:return True
        # Keep CD and DE untouched. Check the climb from nominal E before turning.
        return True if self.entry_profile(s,s.height) is not None else None
    def entry_profile(self,s,base):
        target=base if base>=self.arc_floor else m.ceil(self.arc_floor/10)*10
        return self.rope(s,self.enter,target,end_step_m=10.)
    def ef(self,s,limit=30):
        if not self.side:return super().ef(s,limit)
        self.bend='line';self.origin=xy(s);self.course=hd(self.enter-self.origin);self.pr=self.entry_profile(s,self.hc)
        if self.pr is None:return False
        self.arc_height=float(self.pr['H'][-1])
        print('ARC_HEIGHT',self.hc,self.arc_floor,self.arc_height,self.pr['max_gamma_deg'])
        self.stage='EF';self.mark('E',s,self.origin,s.height);return True
    def guide(self,s,x,y,h):
        if self.stage=='EF' and self.bend in ('line','arc'):
            pos=xy(s);v=s.tas/3.6
            if self.bend=='line':
                self.phase='绕行直线';along=(pos-self.origin)@u(self.course)
                if self.pr['D']-along>v*1.2:
                    height=float(np.interp(along,self.pr['s'],self.pr['H']))
                    i=int(np.clip(along/self.pr['ds'],0,self.pr['M']-2))
                    feed=v*m.tan(m.radians(self.pr['gamma_deg'][i]))
                    height+=10*np.clip(min(along,self.pr['D']-along)/2000,0,1)
                    return self.fly(s,self.line_course(s,self.origin,self.course),height,600,feed=feed)
                self.bend='arc';self.radial=hd(pos-O);self.remaining=(self.side*(self.exit_angle-self.radial-self.side*m.pi/2))%m.tau
            self.phase='绕行圆弧';radial=hd(pos-O);self.remaining-=self.side*wrap(radial-self.radial);self.radial=radial
            if self.remaining>v*1.2/self.radius:
                bank=self.arc_bank(s,O,self.side,self.radius,25,55)
                self.course=radial+self.side*m.pi/2;self.origin=O+self.radius*u(radial)
                return self.fly(s,s.yaw+m.radians(self.side*bank/1.6),self.arc_height,600,55)
            self.bend='done';self.planned_e=pos;self.course=self.exit_angle
            if not super().ef(s):return self.stop('绕行后无法接回 F')
        return super().guide(s,x,y,h)

RUN=OUT.with_name(OUT.name+'-lift')
def fly(key):
    row=json.loads((OUT/f'{key}.json').read_text());p=row['plan']
    if not p:return
    class Pilot(Grid):plan=p;goal=points[key]
    with (RUN/f'{key}.log').open('w',encoding='utf8') as stream,contextlib.redirect_stdout(stream):
        path=ct.run('denmark3',f'lift{N}_'+key,Pilot,target_xy=points[key])
    data=json.loads(path.read_text(encoding='utf8'));t=data['trace'];pos=np.array([[a['east'],a['north']] for a in t]);gap=dist(pos)
    assert m.dist(t[0]['target'],points[key])<.1
    near=np.linalg.norm(pos[:,None]-AIR,axis=2).min(1);mid=[a for a in t if a['stage'] in ('AB','BC','CD','DE','EF','减速圈','FG')]
    result=dict(trace=path.name,gap=float(gap),closest=t[int(near.argmin())]['stage'],inside=sum(b['t']-a['t'] for a,b,d in zip(t,t[1:],near) if d<=5000),duration=t[-1]['t'],length=float(np.linalg.norm(np.diff(pos,axis=0),axis=1).sum()),agl=min((a['agl'] for a in mid),default=0),drops=max(a['drops'] for a in t),stopped=data['reason'].startswith('stopped') and not any(a['crashed'] for a in t),reason=data['final_note'],frames=len(t))
    (RUN/f'{key}-result.json').write_text(json.dumps(result,ensure_ascii=False),encoding='utf8');return key,round(gap),result['closest'],result['drops'],result['stopped'],round(result['agl'],1)
if __name__=='__main__' and sys.argv[1]=='fly':
    RUN.mkdir(exist_ok=True)
    with cf.ProcessPoolExecutor(8 if N==20 else 5) as pool:
        futures={pool.submit(fly,k):k for k in (sys.argv[2:] or points) if m.dist(points[k],O)>5000}
        errors=[]
        for i,fut in enumerate(cf.as_completed(futures),1):
            try:
                result=fut.result()
                if N==10 or not result or result[1]<=5000 or not result[4] or i%40==0:print(i,result,flush=True)
            except Exception as exc:
                errors.append(futures[fut]);print(futures[fut],repr(exc),flush=True)
        if errors:raise RuntimeError(errors)
