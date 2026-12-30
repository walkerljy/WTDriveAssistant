"""Offline E: delayed target, lost target and recoverable return."""
import json
import sys
import time
from concurrent.futures import ThreadPoolExecutor
from check_airport_e import AirportPilot, FIELDS, STRIPS, clearance, ct


class Recovery(AirportPilot):
    def begin_ground(self,joy):
        self.saved=self.raw.objects.pop()
        self.changes=0
        super().begin_ground(joy)

    def step(self):
        if self.air_job is not None:
            time.sleep(.05)  # 20 Hz while a real worker is running; no waiting for its result.
        t=self.previous.at
        if t<30:assert not self.joy.engine_on
        if t>=12 and self.changes==0:
            self.raw.objects.append(self.saved);self.changes=1
        if t>240 and self.changes==1:
            self.raw.objects.remove(self.saved);self.changes=2
        if t>260 and self.changes==2 and self.temporary_return and self.stage=='EF' and 'stay' not in sys.argv:
            self.raw.objects.append(dict(self.saved,x=(self.previous.east+17000+65536)/131072,
                                        y=(65536-self.previous.north-21000)/131072))
            self.changes=3
        return super().step()


if __name__=='__main__':
    stay='stay' in sys.argv
    with ThreadPoolExecutor(1) as pool:
        Recovery.air_pool=pool
        path=ct.run('denmark3','stay9' if stay else 'resume9',Recovery,target_xy=(7309,-29339),enemy_xy=FIELDS)
    data=json.loads(path.read_text(encoding='utf8'));rows=data['trace']
    gap=clearance(STRIPS,[(a['east'],a['north']) for a in rows])
    stages=[(round(a['t'],2),a['stage']) for a,b in zip(rows[1:],rows) if a['stage']!=b['stage']]
    print('CHECK',stages,gap,max(a['drops'] for a in rows),path.name)
    assert data['reason'].startswith('stopped') and gap>9000
    assert stages[0][0]>=30 and sum(k=='AB' for _,k in stages)==(1 if stay else 2)
    assert max(a['drops'] for a in rows)==(0 if stay else 2)
