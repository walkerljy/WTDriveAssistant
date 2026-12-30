"""Exercise real E selection and guidance, not precomputed grid choices."""
import json
import sys
from concurrent.futures import ProcessPoolExecutor
import contextlib
import check_tracking as ct
from src.flight_v2.airport_flight import AirportPilot, WAIT
from src.flight_v2.airport_routes import LIMIT, clearance

FIELDS=((-54007,-39919),(10809,-38839),(40768,-37831))
STRIPS=tuple(((x-1600,y),(x+1600,y)) for x,y in FIELDS)
NO_DIRECT={'1601','1802','1900','1902'}  # Outside, but no safe straight AB with BC/CD.


def test_case(key):
    i,j=int(key[:2]),int(key[2:])
    target=(10809+j*1000-9500,-38839+9500-i*1000)
    if clearance(STRIPS,[target])<=LIMIT:
        raise ValueError(f'{key}: target inside runway capsule')
    with (ct.ROOT/'flight_records/sim'/f'E9-{key}.log').open('w',encoding='utf8') as stream,contextlib.redirect_stdout(stream):
        class WaitChecked(Exception):pass
        class WaitingPilot(AirportPilot):
            def step(self):
                result=super().step()
                assert self.stage==WAIT and not self.joy.engine_on and not self.engine_pressed
                if self.previous.at>=31:
                    assert self.retry_at>60
                    raise WaitChecked
                return result
        try:
            pilot=WaitingPilot if key in NO_DIRECT else AirportPilot
            path=ct.run('denmark3','E9-'+key,pilot,target_xy=target,enemy_xy=FIELDS)
        except WaitChecked:
            return key,True,'地面保持关车，30秒重试仍无解'
    data=json.loads(path.read_text(encoding='utf8'));t=data['trace']
    gap=clearance(STRIPS,[(a['east'],a['north']) for a in t])
    agl=min(a['agl'] for a in t if a['stage'] not in ('TO','final'))
    ok=(data['reason'].startswith('stopped') and gap>LIMIT and agl>=80
        and max(a['drops'] for a in t)==2 and not any(a['crashed'] for a in t))
    return key,ok,round(gap,2),round(agl,2),any(a['phase']=='绕行圆弧' for a in t),path.name


if __name__=='__main__':
    with ProcessPoolExecutor(5) as pool:
        results=list(pool.map(test_case,sys.argv[1:] or ['0006','1400','1500','1909','1911','1919',*sorted(NO_DIRECT)]))
    for result in results:print(*result)
    assert all(r[1] for r in results)
