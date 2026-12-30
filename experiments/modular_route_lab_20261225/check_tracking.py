"""Offline JS closed-loop comparison. No live input or game connection."""
import json, math, sys, time
from types import SimpleNamespace
from pathlib import Path
import numpy as np
import replay_recorded as rr
from src.flight_v2.air_record import AirPilot, runway_data, xy, u, right, wrap, R
from src.flight_v2.sim_dynamic import Harness, load_grid
from src.flight_v2.dynamic_flight import DynamicOptions

ROOT=rr.ROOT

def run(case,mode,pilot_type=AirPilot,*,target_xy=None,enemy_xy=()):
    strips=[(.078389,.123859,.10108945458984381,.1328441860351563),
            (.0712,.413282,.09543055419921881,.41029435498046873),
            (.070724,.267572,.09497881982421874,.26479341748046875)]
    fields=[dict(type='airfield',color='#174DFF',sx=a,sy=b,ex=c,ey=d) for a,b,c,d in strips]
    snap={'state':{'throttle 1, %':0,'gear, %':100,'flaps, %':0},'indicators':{},
          'map_info.json':{'map_min':[-65536.,-65536.],'map_max':[65536.,65536.]},
          'map_obj.json':fields+[dict(type='bombing_point',x=.673769,y=.344446)]}
    level='air_grand_canyon'
    objects=snap['map_obj.json']
    lo,hi=map(tuple,[snap['map_info.json']['map_min'],snap['map_info.json']['map_max']])
    if case in ('canyon_south','zhengzhou_north','canyon_refresh'):
        import csv
        source='16409-14452' if case=='zhengzhou_north' else '16489-24971'
        if case=='canyon_refresh':source='18862-23601'
        with (ROOT/f'flight_records/airport-E-{source}.csv').open(encoding='utf-8-sig') as f:
            reader=csv.DictReader(f)
            row=next(r for r in reader if r['segment_id']=='3') if case=='canyon_refresh' else next(reader)
            if case=='canyon_refresh':
                target=next(r for r in reader if r['bomb_east_m'])
                target_xy=float(target['bomb_east_m']),float(target['bomb_north_m'])
        level=row['map_level'];snapshot=json.loads(row['airfield_snapshot']);snap_fields=snapshot['airfields']
        if case=='canyon_refresh':snap_fields.sort(key=lambda f:f['center']==snapshot['spawn'])
        if case=='zhengzhou_north':
            lo,hi=(-32768.,-32768.),(32768.,32768.)
            snap['map_info.json'].update(map_min=list(lo),map_max=list(hi))
            snap_fields.sort(key=lambda field:field['center']==snapshot['spawn'])
        def uv(p):return (p[0]-lo[0])/(hi[0]-lo[0]),(hi[1]-p[1])/(hi[1]-lo[1])
        objects.clear()
        enemy_xy=[a['center'] for a in snap_fields if a['last_relation']=='enemy']
        for field in sorted(snap_fields,key=lambda f:f['last_relation']=='friendly'):
            (sx,sy),(ex,ey)=map(uv,field['endpoints'])
            objects.append(dict(type='airfield',color=field['last_color'],sx=sx,sy=sy,ex=ex,ey=ey))
        x,y=uv(target_xy if target_xy is not None else (float(row['bomb_east_m']),float(row['bomb_north_m'])))
        objects.append(dict(type='bombing_point',x=x,y=y))
        east,north,H=map(float,(row['east_m'],row['north_m'],row['altitude_m']))
    elif case in ('flat','denmark','denmark2','denmark3'):
        level='air_denmark'
        import csv
        source='10578-28478' if case=='flat' else '15573-1257'
        with (ROOT/f'flight_records/ground-air-{source}.csv').open(encoding='utf-8-sig') as f:
            reader=csv.DictReader(f);a=next(reader);target=a
            if case in ('denmark2','denmark3'):target=next(row for row in reader if row['segment_id']==case[-1])
        start=np.array([float(a['anchor_east_m']),float(a['anchor_north_m'])])-5000*u(float(a['track_rad']))
        end=2*np.array([-55863.7,36941.1] if case=='flat' else [59732.3,27241.7])-start
        def uv(p):return float((p[0]-lo[0])/(hi[0]-lo[0])),float((hi[1]-p[1])/(hi[1]-lo[1]))
        sx,sy=uv(start);ex,ey=uv(end);x,y=uv([float(target['bomb_east_m']),float(target['bomb_north_m'])]);objects[:]=[dict(type='airfield',color='#174DFF',sx=sx,sy=sy,ex=ex,ey=ey),dict(type='bombing_point',x=x,y=y)]
        if target_xy is not None:
            x,y=uv(target_xy);objects[-1].update(x=x,y=y)
        for e,n in enemy_xy:
            sx,sy=uv((e-1600,n));ex,ey=uv((e+1600,n))
            objects.insert(0,dict(type='airfield',color='#fa0C00',sx=sx,sy=sy,ex=ex,ey=ey))
        east,north,H=float(a['east_m']),float(a['north_m']),float(a['altitude_m'])
    else:
        east,north,H=-56186.503168,30472.92928,1369.
        if case=='east':objects[-1].update(x=(38406.193152+65536)/131072,y=(65536-26102.33344)/131072)
    grid=load_grid(level);rw=objects[-2];yaw=math.atan2(rw['ex']-rw['sx'],rw['sy']-rw['ey'])
    init=rr.Sample(0,'il_28_china',yaw,0,0,0,0,H,east,north,(lo,hi,None,(0,0)),2,100,0,0,0,0,(0,0,0),None,None,1)
    out=ROOT/'flight_records/sim'/f'tracking-{case}-{mode}-{time.time_ns()}.json'
    class Pilot(pilot_type):
        tracking_mode=mode if pilot_type is AirPilot else 'unified'
        def begin_ground(self,joy):
            self.auto_drop=True;self.mission=dict(airfields=runway_data(self.previous,objects,level,grid))
            assert len(self.mission['airfields'])==len(objects)-1-len(enemy_xy)
            self.tr=SimpleNamespace(meta={'origin_x':grid.origin_x,'origin_z':grid.origin_z},cell=grid.cell_size,img=np.asarray(grid.image),height_min=grid.height_min,height_range=grid.height_scale*65535,water_level=grid.water_level,fully_covered=grid.fully_covered)
            self.preflight_pool=rr.InlineSolver()
            self.departure_pool=rr.InlineSolver();super().begin_ground(joy)
        def request_preview(self):
            if enemy_xy or case=='zhengzhou_north':super().request_preview()
        def search(self,s):
            before=time.monotonic()
            try:return super().search(s)
            finally:print('solver ms',round((time.monotonic()-before)*1000,2))
        def step(self):
            output=super().step()
            if self.fallback:self.release(self.fallback)
            return output
    class Test(Harness):
        def record(self,s,t,c,j,o):
            super().record(s,t,c,j,o);row=self.trace[-1];phase=c.stage;pos=xy(s);err=None
            if phase=='DE':err=math.dist(pos,c.de_center)-R
            elif phase=='BC':err=math.dist(pos,c.C+c.sign*R*right(c.cd))-R
            elif phase=='减速圈':err=math.dist(pos,c.center)-4000
            elif phase in ('AB','EF'):err=float((pos-c.origin)@right(c.course))
            elif phase=='FG':err=float((pos-c.G)@right(c.land))
            elif phase=='CD':err=float((pos-c.C)@right(c.cd))
            elif phase in ('TO','final'):err=c.strip.position(s)[1]
            row.update(cross=err,dh=s.height-c.expected_altitude if c.expected_altitude is not None else None,vy=s.vy,stage=phase,bank=c.bank_cmd_deg)
            if phase=='DE':row.update(e_dist=math.dist(pos,c.planned_e),e_angle=math.degrees(wrap(s.yaw-c.course)))
    h=Test(snap,level,DynamicOptions(),out,initial=init,grid=grid);result=h.run(2400,pilot_factory=Pilot)
    print('RESULT',case,mode,result['reason'],round(h.time,1),result['final_note'],out.name)
    for phase in dict.fromkeys(v['phase'] for v in h.trace):
        rows=[v for v in h.trace if v['phase']==phase and v['stage']==('final' if phase in ('五边','拉平','刹车','停稳') else phase)]
        if not rows:continue
        peak=lambda key:round(max([abs(r[key]) for r in rows if r[key]!=None] or [0]),2)
        print(phase,'t minAGL cross dh bank sink lastdh',round(rows[0]['t'],2),round(min(r['agl'] for r in rows),1),peak('cross'),peak('dh'),round(math.degrees(peak('roll')),1),round(min(r['vy'] for r in rows),2),round(rows[-1]['dh'] or 0,1), 'E '+str((rows[-1]['e_dist'],rows[-1]['e_angle'])) if phase=='DE' else '')
    return out
if __name__=='__main__':run(*sys.argv[1:])
