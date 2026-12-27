"""Exercise real E selection and guidance, not precomputed grid choices."""
import json
import sys
from concurrent.futures import ProcessPoolExecutor
import contextlib
import check_tracking as ct
from src.flight_v2.airport_flight import AirportPilot
from src.flight_v2.airport_routes import clearance

FIELDS=((-54007,-39919),(10809,-38839),(40768,-37831))


def test_case(key):
    i,j=int(key[:2]),int(key[2:])
    target=(10809+j*1000-9500,-38839+9500-i*1000)
    with (ct.ROOT/'flight_records/sim'/f'E-{key}.log').open('w',encoding='utf8') as stream,contextlib.redirect_stdout(stream):
        path=ct.run('denmark3','E'+key,AirportPilot,target_xy=target,enemy_xy=FIELDS)
    data=json.loads(path.read_text(encoding='utf8'));t=data['trace']
    gap=clearance(FIELDS,[(a['east'],a['north']) for a in t])
    agl=min(a['agl'] for a in t if a['stage'] not in ('TO','final'))
    ok=(data['reason'].startswith('stopped') and gap>5000 and agl>=80
        and max(a['drops'] for a in t)==2 and not any(a['crashed'] for a in t))
    return key,ok,round(gap,2),round(agl,2),any(a['phase']=='绕行圆弧' for a in t),path.name


if __name__=='__main__':
    with ProcessPoolExecutor(5) as pool:
        results=list(pool.map(test_case,sys.argv[1:] or ['0512','1601','1802','1205','1902']))
    for result in results:print(*result)
    assert all(r[1] for r in results)
