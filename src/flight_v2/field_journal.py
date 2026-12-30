"""Per-battle append-only snapshots. The writer never accesses the pilot."""
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path
import json
import math
import time

from .console import log
from tools.compass.runway_heights import scan_fields, set_geometry, entry, match, contains, other, SHORT_RUNWAY_M


def read_snapshots(path):
    path=Path(path)
    with path.open(encoding='utf-8-sig') as stream:
        if path.suffix=='.jsonl':
            for line in stream:
                if line.strip():yield json.loads(line)
        else:
            yield from json.load(stream)['snapshots']


def append(path,record):
    try:
        path.parent.mkdir(parents=True,exist_ok=True)
        line=json.dumps(record,ensure_ascii=False,allow_nan=False,separators=(',',':'))
        with path.open('a',encoding='utf8') as stream:stream.write(line+'\n')
    except (OSError,ValueError,TypeError) as exc:
        log(f'机场快照写入失败 {path.name}：{exc}')


def unchanged(old,new):
    if len(old)!=len(new):return False
    remaining=list(old)
    for row in new:
        prev=match(remaining,row['center'])
        if not prev or (prev['color'],prev['height'])!=(row['color'],row['height']):return False
        a,b=prev['endpoints'];c,d=row['endpoints']
        if min(max(math.dist(a,c),math.dist(b,d)),max(math.dist(a,d),math.dist(b,c)))>20:return False
        remaining.remove(prev)
    return True


class FieldJournal:
    def __init__(self,directory):
        self.directory=Path(directory)
        self.pool=ThreadPoolExecutor(max_workers=1,thread_name_prefix='airport-journal')
        self.key=self.path=None
        self.fixed=[];self.short_due=0.

    def close(self):
        self.pool.shutdown(wait=True)

    def record(self,key,s,objects,store,point,changes_only=False,force=False):
        level,map_key,token=key
        now=s.at if hasattr(s,'at') else time.monotonic()
        if force or key!=self.key:
            self.key=key;self.fixed=[];self.short_due=0.
            stamp=time.strftime('%Y%m%d-%H%M%S')+'-'+str(time.time_ns())
            self.path=self.directory/f'airfields-{stamp}.jsonl'
            changes_only=False;event='new_battle'
        else:event='change' if changes_only else 'engage_or_respawn'
        fixed=[];short=[];votes=set();spawn=None
        # Only consult the in-memory view. Never reload the catalogue on this path.
        known=store.values.get(level,{}).get('airfields',[])
        for a,b,relation,color in scan_fields(objects,map_key[:2]):
            small=math.dist(a,b)<SHORT_RUNWAY_M
            if small and now<self.short_due:continue
            center=[round((x+y)/2,1) for x,y in zip(a,b)]
            prior=match(known,center) if not small else None
            row=entry(center,(prior or {}).get('height'),(prior or {}).get('side'),(prior or {}).get('side_source'))
            set_geometry(row,a,b,'8111')
            row.update(last_relation=relation,last_color=color,relation=relation,color=color,a=list(a),b=list(b))
            if small:
                short.append(row);continue
            fixed.append(row)
            if point is not None and relation=='friendly' and contains(point,a,b):spawn=center
            if row['side'] in ('A','B') and relation!='unknown':
                votes.add(row['side'] if relation=='friendly' else other(row['side']))
        meta=dict(version=3,level=level,map_level=level,load_token=token,map_key=map_key,
                  captured_at=time.time(),receive_s=now,position=[s.east,s.north],model=s.model)
        if short:
            self.pool.submit(append,self.path.with_suffix('.short.jsonl'),dict(meta,event='short',airfields=short))
            self.short_due=now+30
        if changes_only and unchanged(self.fixed,fixed):return None
        self.fixed=fixed
        side=None;source='unknown'
        if len(votes)==1:side=votes.pop();source='known_runway'
        elif votes:source='conflict'
        elif spawn and s.model=='il_28_china':side='B';source='il28_assumed'
        record=dict(meta,event=event,airfields=fixed,spawn=spawn,player_side=side,side_source=source)
        self.pool.submit(append,self.path,record)
        return record
