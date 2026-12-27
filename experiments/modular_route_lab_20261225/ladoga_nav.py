"""Ladoga navigation-only replay of the four distinct observed destinations."""
import math,json
from concurrent.futures import ProcessPoolExecutor
import three_maps as tm
from three_maps import rr

OUT=rr.HERE/'out'/'chain_sim'/'ladoga_extend'
LOGS=['modular-2614-28101.csv','modular-5412-31677.csv']
fixture=rr.OLD/'out/adaptive_suite/air_ladoga_plain_ground_s1_scenario.json'

def inputs():
    pts=[];history=[]
    for name in LOGS:
        rows=rr.parse_file(name)
        for r in rows:
            if r['bomb_east_m']:
                point=(float(r['bomb_east_m']),float(r['bomb_north_m']))
                if point not in pts:pts.append(point)
        history.append([[float(row[k]) for k in ('east_m','north_m','altitude_m')] for row in rows[::10]])
    return pts,history,rows[0]

class Nav(tm.CaptureAll):
    def preturn(self,s):
        ok=super().preturn(s)
        print(self.index_id,'pre',[(side,round(math.degrees(a),1),round(cost)) for cost,side,a,*_ in self.pre_options],flush=True)
        return ok
    def _open_bay(self,s):pass
    def _attempt_bomb(self,s,target):return False

def run(i):
    points,history,start=inputs()
    def build(*args):
        sc=json.loads(fixture.read_text(encoding='utf8'))
        a,b=sc['airfields'][0]['endpoints']
        sc['ground_start'].update(east=float(start['east_m']),north=float(start['north_m']),
            heading_deg=math.degrees(math.atan2(b[0]-a[0],b[1]-a[1])))
        e,n=points[i-1]
        sc['targets']=[dict(east=e,north=n,name=f'T{i}',elevation=rr.terrain_elevation(rr.load_grid('air_ladoga'),sc['bounds'],e,n))]
        return sc,None
    rr.build_mission=build
    tm.OUT=OUT;tm.CaptureAll=Nav
    tm.SPECS=[(LOGS[0],k,'air_ladoga') for k in range(1,len(points)+1)]
    tm.run(i)
    path=OUT/f'{i}-view.json'
    v=json.loads(path.read_text(encoding='utf8'))
    assert not v['drops'] and not any('bay' in e['event'] or 'drop' in e['event'] for e in v['events'])
    v.update(label=f'拉多加 · T{i}　距出生点 {math.dist(history[0][0][:2],points[i-1])/1000:.2f} km',history=history,known=points)
    coord=history[0]+history[1]+points+[q[1:3] for q in v['points']]+[q for seg in json.loads((OUT/f'{i}-extra.json').read_text(encoding='utf8'))['plan'].values() for q in seg]
    xs,ys=zip(*[q[:2] for q in coord]);x0,x1=min(xs)-1200,max(xs)+1200;y0,y1=min(ys)-1200,max(ys)+1200
    grid=rr.load_grid('air_ladoga');bounds=json.loads(fixture.read_text(encoding='utf8'))['bounds']
    v['bounds']=[x0,y0,x1,y1]
    v['terrain']=[[rr.terrain_elevation(grid,bounds,x0+(x1-x0)*x/60,y0+(y1-y0)*y/60) for x in range(61)] for y in range(61)]
    path.write_text(json.dumps(v,ensure_ascii=False),encoding='utf8')

if __name__=='__main__':
    OUT.mkdir(exist_ok=True,parents=True)
    with ProcessPoolExecutor(4) as pool:list(pool.map(run,range(1,len(inputs()[0])+1)))
