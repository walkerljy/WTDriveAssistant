"""Replay the Sinai G handoff in JS; compare only the automatic approach."""
import csv,json,math as m,sys
from pathlib import Path
from types import SimpleNamespace
HERE=Path(__file__).resolve().parent
ROOT=HERE.parents[1];sys.path.insert(0,str(ROOT))
from src.flight_v2.air_record import AirPilot,load_grid
from src.flight_v2.autopilot import Autopilot,Runway
from src.flight_v2.dynamic_flight import DynamicOptions,ApproachPlan
from src.flight_v2.sim_dynamic import Harness,DT
from src.flight_v2.control import load_profiles
from src.flight_v2.telemetry import Sample
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
out=HERE/'out'/'sinai_final';out.mkdir(exist_ok=True,parents=True)
with (ROOT/'flight_records/ground-air-26256-5886.csv').open(encoding='utf-8-sig') as f:rows=list(csv.DictReader(f))
j=next(i for i,r in enumerate(rows) if r['phase']=='五边');q=rows[j];v=lambda k:float(q[k]);start=v('receive_s');live=[]
for r in rows[j:]:
 if r['phase']!='五边':break
 live.append([float(r[k]) for k in ('receive_s','altitude_m','vy_m_s','tas_kmh','ias_kmh','flaps_pct','pitch_rad','pitch_sent','agl_m','throttle_pct')])
live=np.array(live);live[:,0]-=start
level=q['map_level'];grid=load_grid(level);G=json.loads(q['markers'])['G'][1:4];e,n=G[:2];h=G[2]-200
from tools.compass.runway_heights import runways
center=min((r for r in runways.fields(level) if r.get('height') is not None),key=lambda a:m.dist(G[:2],a['center']))['center'];de,dn=center[0]-e,center[1]-n;yaw=m.atan2(de,dn);length=2*(4000-m.hypot(de,dn));x0=e+(4000-length)*m.sin(yaw);y0=n+(4000-length)*m.cos(yaw);rw=Runway(y0,x0,yaw,length,h)
print('G, runway',G,rw,'initial',q['map_dx'],q['map_dy'],v('yaw_rad'),v('pitch_rad'),v('roll_rad'))
bounds=((-65536.,-65536.),(65536.,65536.));track=m.atan2(v('map_dx'),-v('map_dy'))
init=Sample(0,q['model'],v('yaw_rad'),v('pitch_rad'),v('roll_rad'),v('ias_kmh'),v('tas_kmh'),v('altitude_m'),v('east_m'),v('north_m'),( *bounds,None,(0,0)),v('agl_m'),v('gear_pct'),v('flaps_pct'),0,0,v('vy_m_s'),(0,0,0),None,None,1)
state={'gear, %':init.gear,'flaps, %':init.flaps,'throttle 1, %':v('throttle_pct'),'RPM 1':2220,'RPM 2':2154}
snap={'state':state,'indicators':{},'map_info.json':{'map_min':bounds[0],'map_max':bounds[1]},'map_obj.json':[]}
def simulate(trim):
 a=Harness(snap,level,DynamicOptions(),None,initial=init,grid=grid);a.ground_offset=0;a.runway_surfaces=[(x0,y0,m.sin(yaw),m.cos(yaw),length,h)]
 joy=a.joystick;c=AirPilot(load_profiles(ROOT/'src/flight_v2/profiles.json'),unrestricted=True);c.grid=grid;c.bounds=bounds;c.map_level=level;c.raw=SimpleNamespace(state=state,objects=[])
 axes=tuple(v(k+'_sent') for k in ('roll','pitch','yaw'));data=[];sink=None
 with a.open_bridge() as a.proc:
  a.telemetry=a.node_call(dict(cmd='init',ground=False,groundHeight=a.true_ground(init.east,init.north),model=q['model'],east=init.east,north=init.north,yaw=init.yaw,pitch=init.pitch,roll=init.roll,track=track,height=init.height,ias=init.ias,tas=init.tas,vy=init.vy,throttle=joy.throttle,flaps=init.flaps,axes=axes,controls=[x*trim for x in axes]))
  for frame in range(2000):
   s,c.raw.state=a.sample(a.telemetry);c.ingest(s,s.at)
   if frame==5:
    assert c.engage(s.at),c.reason
    Autopilot.start(c,joy);c.strip=rw;c.stage='final';c.phase='五边';c.radar=False;c.branch='直接返航';c.arrival=ApproachPlan(rw,0,False,e,n,4000-length,G[2],0,0);c.landing_touchdown=length-4000+200/m.tan(m.radians(5));c.landing_left=0;c.engine_pressed=True;c.throttle=joy.throttle;c.markers={}
   if frame>=5:
    outaxes=c.step();assert c.engaged and not c.fallback,(c.reason,c.fallback)
    if outaxes is not None:axes=joy.send(outaxes);c.feedback(axes)
    data.append([s.at,s.height,s.vy,s.tas,s.ias,s.flaps,s.pitch,axes[1],s.agl,joy.throttle,c.phase,c.sink_ref]);joy.advance(DT)
    if c.phase=='停稳' and s.ias<.5:break
   tel=a.step_physics(axes,joy.throttle,joy.flap_target,joy.throttle_dir<0)
   if sink is None:sink=tel.get('contactSink')
   if tel['crashed']:break
 print('init',trim,'flare',next((x[0] for x in data if x[10]=='拉平'),None),'sink',sink,'end',c.phase,'crash',tel['crashed'],'margin',length-rw.position(s)[0]);return data
plt.rcParams['font.family']='Microsoft YaHei';plt.rcParams['axes.unicode_minus']=False;fig,ax=plt.subplots(2,1,sharex=True,figsize=(10,6),layout='constrained')
for name,data,col in [('Flight',live,'#bd5526'),('JS',simulate(0),'#126998'),('JS initial surfaces',simulate(1),None)]:
 if name=='JS':(out/'trace.json').write_text(json.dumps(data,ensure_ascii=False),encoding='utf8')
 ar=np.array([r[:10] for r in data],float);ang=np.degrees(np.arcsin(np.clip(-ar[:,2]*3.6/np.maximum(1,ar[:,3]),-1,1)));mask=(ar[:,0]>=10)&(ar[:,0]<=30);print(name,'10-30s angle / sink / IAS / flaps / pitch / sent / throttle',np.round([ang[mask].mean(),-ar[mask,2].mean(),ar[mask,4].mean(),ar[mask,5].mean(),np.degrees(ar[mask,6]).mean(),ar[mask,7].mean(),ar[mask,9].mean()],3));
 if col:
  for axis,y in zip(ax,[ang,ar[:,1]-h]):axis.plot(ar[:,0],y,label='实飞' if name=='Flight' else '离线模拟',color=col,lw=2)
ax[0].axhline(5,ls='--',color='gray',label='5° 指令');ax[0].set_ylabel('下滑角 (°)');ax[1].set_ylabel('相对跑道高度 (m)');ax[1].set_xlabel('从 G 交接开始计时 (s)');ax[0].legend(ncol=3);ax[0].set_xlim(0,live[-1,0]);ax[0].set_title('西奈 IL-28  |  实飞与 G 点初始状态模拟对比');
for a in ax:a.grid(alpha=.2);a.axvspan(10,30,color='#55b98e',alpha=.1)
fig.savefig(out/'sinai.png',dpi=140)
