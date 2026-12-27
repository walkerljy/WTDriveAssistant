"""Paired airborne navigation checks with inert waypoint overflight, no game input."""
import json, math as m
from concurrent.futures import ProcessPoolExecutor
from types import SimpleNamespace
import numpy as np
import three_maps as tm
from three_maps import rr,sim
from src.flight_v2.sim_dynamic import DT
from src.flight_v2.autopilot import Autopilot,Runway
from src.flight_v2.control import load_profiles
from src.flight_v2.dynamic_flight import bomb_targets
from chain_sim import xy,hd,u,right,rad,deg,clamp
OUT=rr.HERE/'out'/'chain_sim'/'denmark_air'

class Air(tm.CaptureAll):
    def _open_bay(self,s):pass
    def _attempt_bomb(self,s,target):return False
    def start_air(self,joy,track,rtb):
        s=self.previous
        Autopilot.start(self,joy)
        self._reset_dynamic();self.engine_pressed=True;self.extended=False
        self.stage=self.phase='空中介入';self.profile_status='空中接管';self.markers={};self.fail=None
        self.tr=sim.Terrain(self.map_level);self.track=track;self.rtb=rtb
        self.startpos=xy(s);self.anchor=self.startpos+1000*u(track);self.ht=s.height
        self.strip=Runway(s.north,s.east,track,1000,s.height)
        self.plan={'介入→'+('D' if rtb else 'TO'):[[*self.startpos,s.height],[*self.anchor,s.height]]}
        self.mark('介入',s,self.startpos,s.height)
        self.corridor=self.startpos+np.arange(0,1001,10)[:,None]*u(track)
        z=self.z(self.corridor[:,None,:]+np.linspace(-100,100,7)[None,:,None]*right(track))
        if not np.isfinite(z).all() or s.height-z.max()<80:
            self.fail='介入段净空不足';self.release(self.fail);return
        if rtb:
            self.D=self.anchor;self.hc=self.ht
        else:
            self.TO=self.anchor
            self.bomb_target=bomb_targets(s,self._objects())[0];self.D=xy(self.bomb_target)
            self.plan_cd()
            self.plan['C→D']=[[*self.C,self.hc],[*self.D,self.hc]]
    def guide(self,s,x,y,h):
        if self.stage=='空中介入':
            delta=xy(s)-self.startpos
            if delta@u(self.track)<1000:
                course=self.track-m.atan2(float(delta@right(self.track)),1200)
                return self.fly(s,course,self.ht,600)
            if self.rtb:
                self.mark('D',s,self.anchor,self.ht)
                if not self.landing(s):return self.stop('无可行回转或F候选')
            else:
                self.mark('TO',s,self.anchor,self.ht)
                if not self.preturn(s):self.stage='检查A'
        return super().guide(s,x,y,h)

def run(case):
    tm.cp.OUT=OUT
    Air.index_id=2*case[0]+int(case[1])
    idx,rtb=case;spec=rr.SPECS[idx+2];rows=rr.parse_file(spec[0]);mission,info=rr.build_mission(spec,rows,spec[2]);delay=(150,250,350)[idx]
    j=min(range(len(rows)),key=lambda j:abs(float(rows[j]['receive_s'])-info['start_time']-delay));q=rows[j];v=lambda k:float(q[k]);assert q['phase']=='前往目标' and not v('gear_pct') and not v('flaps_pct')
    track=m.atan2(*(v(k)-float(rows[j-10][k]) for k in ('east_m','north_m')))
    lo,hi=map(tuple,mission['bounds']);grid=rr.load_grid(spec[2]);objects=[]
    def uv(e,n):return (e-lo[0])/(hi[0]-lo[0]),(hi[1]-n)/(hi[1]-lo[1])
    for rw in mission['airfields']:
        (sx,sy),(ex,ey)=[uv(*p) for p in rw['endpoints']];objects.append(dict(type='airfield',color='#174DFF',sx=sx,sy=sy,ex=ex,ey=ey))
    if not rtb:
        x,y=uv(v('bomb_east_m'),v('bomb_north_m'));objects.append(dict(type='bombing_point',x=x,y=y))
    state={'gear, %':0,'flaps, %':0,'throttle 1, %':v('throttle_pct'),'RPM 1':2220,'RPM 2':2154}
    snap={'state':state,'indicators':{},'map_info.json':{'map_min':lo,'map_max':hi},'map_obj.json':objects}
    init=rr.Sample(0,q['model'],v('yaw_rad'),v('pitch_rad'),v('roll_rad'),v('ias_kmh'),v('tas_kmh'),v('altitude_m'),v('east_m'),v('north_m'),(lo,hi,None,(0,0)),v('agl_m'),0,0,v('aoa_deg'),v('aos_deg'),v('vy_m_s'),(0,0,0),None,None,1)
    h=rr.Harness(snap,spec[2],rr.DynamicOptions(),None,initial=init,grid=grid);h.ground_offset=0;h.runway_surfaces=[]
    for rw in mission['airfields']:
        (e,n),(x,y)=rw['endpoints'];length=m.hypot(x-e,y-n);h.runway_surfaces.append((e,n,(x-e)/length,(y-n)/length,length,rw['elevation']))
    joy=h.joystick;c=Air(load_profiles(rr.ROOT/'src/flight_v2/profiles.json'),unrestricted=True);c.grid=grid;c.bounds=(lo,hi);c.map_level=spec[2];c.mission=mission;c.raw=SimpleNamespace(state=state,objects=objects)
    axes=tuple(v(k+'_sent') for k in ('roll','pitch','yaw'));sink=None;pts=[];reason='超时';stopped=0
    with h.open_bridge() as h.proc:
        h.telemetry=h.node_call(dict(cmd='init',ground=False,groundHeight=h.true_ground(init.east,init.north),model=q['model'],east=init.east,north=init.north,yaw=init.yaw,pitch=init.pitch,roll=init.roll,track=track,height=init.height,ias=init.ias,tas=init.tas,vy=init.vy,throttle=joy.throttle,flaps=0,axes=axes,rates=[deg(v(k+'_rad_s')) for k in 'pqr'],controls=[v(k+'_pct')/100 for k in ('aileron','elevator','rudder')]))
        for frame in range(48000):
            s,c.raw.state=h.sample(h.telemetry);c.ingest(s,s.at)
            if frame==5:
                if not c.engage(s.at):raise ValueError(c.reason)
                c.start_air(joy,track,rtb)
            if frame>=5:
                if not c.engaged:reason=c.fail or c.reason;break
                out=c.step()
                if out is not None:axes=joy.send(out);c.feedback(axes)
                pts.append([round(s.at,2),s.east,s.north,s.height,round(s.agl,1),round(s.ias,1),c.phase,0])
                if c.phase=='停稳' and s.ias<.5:reason='停稳';break
                joy.advance(DT)
            tel=h.step_physics(axes,joy.throttle,joy.flap_target,joy.throttle_dir<0)
            if sink is None:sink=tel.get('contactSink')
            if tel['crashed']:reason='模拟撞地';break
    assert not any(e['event'] in ('toggle_bay','drop_bomb_series','toggle_engine') for e in joy.events)
    marks=c.markers;key='D' if rtb else 'TO';assert key in marks
    if rtb:assert not any(k in marks for k in ('TO','A','B','C'))
    assert abs(m.dist(marks['介入'][1:3],marks[key][1:3])-1000)<.001
    margin=c.rw.length-c.rw.position(s)[0] if reason=='停稳' else None
    label=['11941①','11941②','27944'][idx]+' +'+str(delay)+'s · '+('直接返航' if rtb else '继续任务')
    data=dict(label=label,points=pts,plan=c.plan,marks=marks,runways=mission['airfields'],contact=sink,margin=margin,reason=reason,rtb=rtb,source=spec[0],logtime=v('receive_s'),track=deg(track)%360)
    (OUT/f'{idx}-{int(rtb)}.json').write_text(json.dumps(data,ensure_ascii=False,allow_nan=False),encoding='utf8');print('RESULT',label,reason,marks[key],list(marks),sink,margin,flush=True)
if __name__=='__main__':
    OUT.mkdir(exist_ok=True,parents=True)
    with ProcessPoolExecutor(3) as pool:list(pool.map(run,[(i,b) for i in range(3) for b in (False,True)]))
