"""Offline JS closure: a new red runway appears ahead during AB."""
import json
from check_airport_e import AirportPilot,ct,FIELDS,clearance
from src.flight_v2.airport_flight import ESCAPE
from src.flight_v2.air_record import xy,u,right


class EscapePilot(AirportPilot):
    injected=False

    def step(self):
        s=self.previous
        if s.at>240 and self.stage=='AB' and not self.injected:
            self.injected=True
            mid=xy(s)+6200*u(s.yaw)
            a,b=mid-1600*right(s.yaw),mid+1600*right(s.yaw)
            EscapePilot.strip_injected=(a,b)
            self.raw.objects.append(dict(type='airfield',color='#FA0C00',sx=(a[0]+65536)/131072,
                sy=(65536-a[1])/131072,ex=(b[0]+65536)/131072,ey=(65536-b[1])/131072))
        return super().step()


if __name__=='__main__':
    path=ct.run('denmark3','escape',EscapePilot,target_xy=(7309,-29339),enemy_xy=FIELDS)
    data=json.loads(path.read_text(encoding='utf8'));rows=data['trace']
    stages=[(round(a['t'],2),a['stage']) for a,b in zip(rows[1:],rows) if a['stage']!=b['stage']]
    print('STAGES',stages[:25]);escaped=[a for a in rows if a['stage']==ESCAPE]
    assert escaped and min(a['agl'] for a in escaped)>=80
    assert any(a['stage']=='空中介入' and a['t']>escaped[-1]['t'] for a in rows)
    after=[(a['east'],a['north']) for a in rows if a['t']>escaped[-1]['t']]
    print('EXIT',clearance([EscapePilot.strip_injected],after),min(a['agl'] for a in escaped))
    assert clearance([EscapePilot.strip_injected],after)>9000
    assert not any(a['crashed'] for a in rows)
