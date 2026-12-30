"""Offline E regression: inject a runway at the late BC transition."""
import csv,json,math,sys
import check_tracking as ct
from src.flight_v2.airport_flight import AirportPilot,xy
from src.flight_v2.airport_routes import clearance

with (ct.ROOT/'flight_records/airport-E-18862-23601.csv').open(encoding='utf-8-sig') as stream:
    row=next(r for r in csv.DictReader(stream) if r['segment_id']=='3' and r['airfield_snapshot'] and r['phase']=='BC')
    fields=json.loads(row['airfield_snapshot'])['airfields']
runways=[(f['a'],f['b']) for f in fields if f['last_relation']=='enemy']
late='past' in sys.argv
conflict='conflict' in sys.argv or late
if conflict:runways[-1]=((3800,-14600),(6800,-14600)) if late else ((9500,-17200),(12500,-17200))
(a,b),(c,d)=runways[-1]
added=dict(type='airfield',color='#FA0C00',sx=(a+65536)/131072,sy=(65536-b)/131072,ex=(c+65536)/131072,ey=(65536-d)/131072)
class Pilot(AirportPilot):
    injected=None
    def step(self):
        s=self.previous
        if self.injected is None and self.stage=='BC' and math.dist(xy(s),self.C)<205:
            Pilot.injected=s.at;self.raw.objects.append(added);old=self.segment_id
            print('INJECT',s.at,math.dist(xy(s),self.C),clearance([runways[-1]],[xy(s)]))
            result=super().step()
            print('DECISION',self.stage,self.note,self.segment_id,self.fallback)
            if not conflict:assert self.segment_id==old and self.stage in ('BC','CD') and not self.fallback
            return result
        if self.injected is not None:
            if 1<s.at-self.injected<2 and added in self.raw.objects:self.raw.objects.remove(added)
            if s.at-self.injected>=2 and added not in self.raw.objects:self.raw.objects.append(added)
            assert len(self.enemies)==2
        return super().step()

path=ct.run('canyon_refresh','past' if late else 'blocked' if conflict else 'late',Pilot)
data=json.loads(path.read_text(encoding='utf8'));rows=data['trace']
assert Pilot.injected is not None
points=[(r['east'],r['north']) for r in rows]
print('ALL',clearance(runways,points))
gap=min(clearance(runways[:-1],points),clearance(runways,points[next(i for i,r in enumerate(rows) if r['t']>=Pilot.injected):]));drops=max(r['drops'] for r in rows)
if not late:assert clearance(runways,points)>9000
print('CHECK',path.name,round(gap,1),drops,data['reason'])
assert data['reason'].startswith('stopped') and gap>9000 and drops==(0 if conflict else 2)
