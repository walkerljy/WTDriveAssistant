"""Capture nominal geometry without changing the original replay or its controls."""
import chain_sim as sim
import math
import numpy as np
import json
from concurrent.futures import ProcessPoolExecutor
from lab.departure_search import SearchConfig, propagate
from chain_sim import right, xy

OUT = sim.OUT / 'comparison'

def arc(start, heading, sign, angle, radius, altitude):
    center = start + sign*radius*right(heading)
    return [[*(center-sign*radius*right(heading+sign*t)), altitude]
            for t in np.linspace(0,angle,max(20,int(angle*100)))]

class Capture(sim.Chain):
    def begin_ground(self, joy):
        super().begin_ground(joy)
        self.plan = {'S→TO': [[*xy(self.strip), self.strip.height],[*self.TO,self.ht]]}

    def preturn(self,s):
        ok=super().preturn(s)
        if ok:self.plan['延伸回转' if self.extended else 'TO回转']=arc(xy(s),s.yaw,self.pside,self.pangle,2000,s.height)
        return ok

    def search(self, s):
        actions = super().search(s)
        cfg = SearchConfig(width=512,horizon_seconds=240,throttle=.96,max_ias=800,min_ias=0)
        states = np.array([[s.east,s.north,s.height,s.tas/3.6,s.yaw,s.roll,sim.rad(sim.gamma(s))]])
        path = [states[0,:3].tolist()]
        for i,cmd in enumerate(actions):
            states,_,_,samples = propagate(self.tr,states,cmd[None,:],5*i,cfg,record=True)
            path.extend(row[0][:3].tolist() for row in samples)
        self.plan['TO→A'] = path
        return actions

    def mark(self,name,s,p,h):
        super().mark(name,s,p,h)
        if name=='延伸起点':self.plan['平飞延伸']=[[*self.ext_origin,h],[*self.ext_end,h]]
        if name in ('B','F'):
            key = 'A→B' if name=='B' else 'E→F'
            self.plan[key] = np.column_stack([self.pr[k] for k in ('east','north','H')]).tolist()
        if name=='B':
            self.plan['B→C']=arc(self.B,self.course,self.sign,self.turn,2000,self.hc)
            self.plan['C→D']=[[*self.C,self.hc],[*self.D,self.hc]]
        if name=='F':
            if self.circle_side:
                self.plan['F 减速圈']=arc(self.F,self.course,self.circle_side,math.tau,4000,self.hf)
            self.plan['F→G']=[[*self.F,self.hf],[*self.G,self.hg]]
        if name=='G':
            (OUT/f'{self.index_id}-plan.json').write_text(json.dumps(self.plan,ensure_ascii=False,allow_nan=False),encoding='utf8')

    def landing(self,s):
        ok=super().landing(s)
        if ok:self.plan['D→E']=arc(xy(s),s.yaw,self.sign,self.turn,2000,s.height)
        return ok

def capture(i):
    sim.OUT=OUT
    sim.Chain=Capture
    Capture.index_id=i
    sim.run(i)

if __name__=='__main__':
    OUT.mkdir(exist_ok=True)
    with ProcessPoolExecutor(3) as pool:list(pool.map(capture,range(1,6)))
