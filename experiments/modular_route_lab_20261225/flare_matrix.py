"""Offline height sweep; capture contact before JS zeroes vertical velocity."""
import json
from concurrent.futures import ProcessPoolExecutor
import chain_sim as sim

ROOT = sim.rr.HERE/'out'/'flare_matrix'
HEIGHTS = (10,15,20,25,30)

def trial(args):
    h,i=args
    sim.OUT=ROOT/str(h)
    sim.OUT.mkdir(parents=True,exist_ok=True)
    sim.Chain.flare_height=h
    base=sim.rr.ReplayHarness
    class Measure(base):
        def step_physics(self,*a,**kw):
            tel=super().step_physics(*a,**kw)
            if self.trace and 'remaining' in self.trace[-1] and 'contactSink' in tel and not hasattr(self,'contact'):
                self.contact=tel['contactSink']
                (sim.OUT/f'{i}-contact.json').write_text(json.dumps(dict(sink=self.contact,ias=tel['ias'],time=tel['time'])),encoding='utf8')
            return tel
    sim.rr.ReplayHarness=Measure
    try:sim.run(i)
    finally:sim.rr.ReplayHarness=base

if __name__=='__main__':
    with ProcessPoolExecutor(5) as pool:
        list(pool.map(trial,[(h,i) for h in HEIGHTS for i in range(1,6)]))
