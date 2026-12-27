"""Run all recovered sorties and export even incomplete mission geometry."""
from concurrent.futures import ProcessPoolExecutor
import json,sys
import capture_plan as cp
import chain_sim as sim
import replay_recorded as rr

OUT=rr.HERE/'out'/'chain_sim'/'cd_gain_4'
SPECS=rr.SPECS+[s for s in rr.SELECTED if s[2]=='air_afghan']

class CaptureAll(cp.Capture):
    def begin_ground(self,joy):
        super().begin_ground(joy)
        self.plan['C→D']=[[*self.C,self.hc],[*self.D,self.hc]]

    def guide(self,s,x,y,h):
        result=super().guide(s,x,y,h)
        if self.stage=='AB' and 'A→B' not in self.plan:
            self.plan['A→B']=cp.np.column_stack([self.pr[k] for k in ('east','north','H')]).tolist()
            self.plan['B→C']=cp.arc(self.B,self.course,self.sign,self.turn,2000,self.hc)
        if self.stage=='EF' and 'E→F' not in self.plan:
            self.plan['E→F']=cp.np.column_stack([self.pr[k] for k in ('east','north','H')]).tolist()
        return result

def run(i):
    rr.SPECS=SPECS
    cp.OUT=sim.OUT=OUT
    sim.Chain=CaptureAll
    CaptureAll.index_id=i
    base=rr.ReplayHarness
    class Record(base):
        contact=None
        def step_physics(self,*a,**kw):
            tel=super().step_physics(*a,**kw)
            if self.trace and 'remaining' in self.trace[-1] and 'contactSink' in tel and self.contact is None:
                self.contact=tel['contactSink']
            return tel
        def run(self,*a,**kw):
            result=super().run(*a,**kw)
            meta=dict(plan=self.c.plan,contact=self.contact,fail=self.c.fail,
                      lock=getattr(self.c,'lock_time',None),heading=getattr(self.c,'lock_heading',None))
            (OUT/f'{i}-extra.json').write_text(json.dumps(meta,ensure_ascii=False,allow_nan=False),encoding='utf8')
            return result
    rr.ReplayHarness=Record
    try:sim.run(i)
    finally:rr.ReplayHarness=base

if __name__=='__main__':
    OUT.mkdir(parents=True,exist_ok=True)
    with ProcessPoolExecutor(4) as pool:
        list(pool.map(run,list(map(int,sys.argv[1:])) or [6,7,8,1,2,3,4,5]))
