"""Per-map runway catalogue shared by the HUD and flight planners.

Coordinates are world east/north metres. A/B are persistent local labels,
not 8111 colour names. A blue runway may belong to either side after a swap.
"""
import json
import math
import time
from pathlib import Path
from tempfile import NamedTemporaryFile
from functools import wraps
from threading import RLock

SHORT_RUNWAY_M = 500.0


def synchronized(fn):
    @wraps(fn)
    def call(self,*args,**kwargs):
        with self.lock:return fn(self,*args,**kwargs)
    return call


def other(side):
    return {'A':'B', 'B':'A'}.get(side)


def entry(center, height=None, side=None, source=None):
    return dict(center=list(center), height=height, side=side, side_source=source,
                heading_deg=None, length_m=None, endpoints=None, geometry_source=None)


def load_catalog(path):
    data=json.loads(path.read_text(encoding='utf-8-sig')) if path.exists() else {}
    for level, group in data.items():
        if isinstance(group,list):
            data[level]={'airfields':[entry(r['center'],r['height'],'B','legacy_assumed') for r in group]}
        elif not isinstance(group,dict) or not isinstance(group.get('airfields'),list):
            raise ValueError('Invalid runway data: '+level)
    return data


def match(rows,center):
    return min((r for r in rows if math.dist(r['center'],center)<20),
               key=lambda r:math.dist(r['center'],center),default=None)


def set_geometry(row,a,b,source):
    # Canonical axis: reversing sx/ex must not change the stored course.
    a,b=sorted(([round(float(x),2) for x in p] for p in (a,b)))
    angle=math.degrees(math.atan2(b[0]-a[0],b[1]-a[1]))%360
    if angle>=180:a,b=b,a;angle-=180
    row.pop('geometry_record',None)
    row.update(endpoints=[a,b],heading_deg=round(angle,3)%180,
               length_m=round(math.dist(a,b),2),geometry_source=source)


def contains(point,a,b):
    length=math.dist(a,b)
    if length<1:return False
    x,y=point[0]-a[0],point[1]-a[1]
    dx,dy=(b[0]-a[0])/length,(b[1]-a[1])/length
    return 0<=x*dx+y*dy<=length and abs(x*dy-y*dx)<=30


def scan_fields(objects,bounds):
    low,high=bounds
    for obj in objects or ():
        if not isinstance(obj,dict) or obj.get('type')!='airfield':continue
        color=str(obj.get('color','')).upper()
        relation={'#174DFF':'friendly','#FA0C00':'enemy','#FF0000':'enemy'}.get(color,'unknown')
        try:
            sx,sy,ex,ey=(float(obj[k]) for k in ('sx','sy','ex','ey'))
            if not all(math.isfinite(t) for t in (sx,sy,ex,ey)):continue
            def world(x,y):return (low[0]+x*(high[0]-low[0]),high[1]-y*(high[1]-low[1]))
            a,b=world(sx,sy),world(ex,ey)
        except (KeyError,ValueError,TypeError):continue
        if math.dist(a,b)<1:continue
        yield a,b,relation,color


class RunwayHeights:
    def __init__(self,path):
        self.path=Path(path)
        self.lock=RLock()
        self.values={}
        self.checked=-math.inf
        self.stop=None
        self.persist=True
        self.measured={}

    def reload(self):
        self.values=load_catalog(self.path)
        for (level,center),sample in self.measured.items():
            rows=self.values.setdefault(level,{'airfields':[]})['airfields']
            row=match(rows,center)
            if row is None:rows.append(sample.copy())
            else:row['height']=sample['height']
        self.checked=time.monotonic()

    def save(self):
        if not self.persist:return
        with NamedTemporaryFile('w',encoding='utf8',dir=self.path.parent,delete=False,suffix='.tmp') as tmp:
            json.dump(self.values,tmp,indent=2,ensure_ascii=False,allow_nan=False)
            tmp.write('\n')
        Path(tmp.name).replace(self.path)

    @synchronized
    def fields(self,level):
        if time.monotonic()-self.checked>=2:self.reload()
        return self.values.get(level,{}).get('airfields',[])

    def lookup(self,level,center,fallback=None):
        row=match(self.fields(level),center) if level else None
        return row['height'] if row and row.get('height') is not None else fallback

    @synchronized
    def register(self,level,objects,bounds,point=None,model=None,*,save=True):
        """Record one live snapshot. Infer our side from previously labelled strips only."""
        strips=list(scan_fields(objects,bounds))
        if not level or not strips:return None
        self.reload()
        group=self.values.setdefault(level,{'airfields':[]})
        before=json.dumps(group,sort_keys=True)
        rows=group['airfields'];seen=[];votes=set();spawn=None
        for a,b,relation,color in strips:
            center=[round((u+v)/2,1) for u,v in zip(a,b)]
            row=match(rows,center)
            if row is None:
                row=entry(center);rows.append(row)
            set_geometry(row,a,b,'8111')
            row.update(last_relation=relation,last_color=color)
            seen.append((row,relation))
            if relation=='friendly' and point is not None and contains(point,a,b):spawn=row
            if row.get('side') in ('A','B') and relation!='unknown':
                votes.add(row['side'] if relation=='friendly' else other(row['side']))
        side=None;source='unknown'
        if len(votes)==1:
            side=votes.pop();source='known_runway'
        elif len(votes)>1:
            source='conflict'
        elif spawn is not None and model=='il_28_china':
            side='B';source='il28_assumed'
        if side:
            for row,relation in seen:
                if row.get('side') is None and relation!='unknown':
                    row['side']=side if relation=='friendly' else other(side)
                    row['side_source']=source
        group.update(last_player_side=side,last_side_source=source,
                     last_spawn_center=spawn['center'] if spawn else None,
                     last_visible_centers=[list(c) for c in sorted({tuple(r['center']) for r,_ in seen})])
        if save and before!=json.dumps(group,sort_keys=True):self.save()
        return side

    @synchronized
    def observe(self,level,point,strips,height,now):
        """Only a stable ground measurement may fill or change height."""
        if not math.isfinite(height):self.stop=None;return
        for a,b in strips:
            if math.dist(a,b)<500 or not contains(point,a,b):continue
            center=[round((u+v)/2,1) for u,v in zip(a,b)]
            if (not self.stop or self.stop[:2]!=(level,center) or math.dist(point,self.stop[2])>1
                    or abs(height-self.stop[3])>1 or not 0<=now-self.last<=2):
                self.stop=(level,center,point,height,now)
            self.last=now
            if now-self.stop[4]<1:return
            old=self.lookup(level,center)
            if old is not None and abs(height-old)<1.5:return
            self.reload()
            rows=self.values.setdefault(level,{'airfields':[]})['airfields']
            row=match(rows,center)
            if row is None:row=entry(center);rows.append(row)
            set_geometry(row,a,b,'8111')
            row['height']=round(height,1)
            if not self.persist:self.measured[level,tuple(center)]=row.copy()
            self.save()
            print(f'[{time.strftime("%H:%M:%S")}] 已测得机场海拔 {level} {center} {height:.1f} m',flush=True)
            return
        self.stop=None


runways=RunwayHeights(Path(__file__).resolve().parents[2]/'runway-heights.json')
runways.persist=False
