"""Offline comparison against the original vector runs; no game connection."""
from concurrent.futures import ProcessPoolExecutor
import json,math,sys
import three_maps as tm

ROOT=tm.rr.HERE/'out'/'chain_sim'
def folder(g):return ROOT/('three_maps_vector' if g==1 else f'cd_gain_{g}')

def trial(pair):
    gain,i=pair
    tm.OUT=folder(gain)
    tm.OUT.mkdir(exist_ok=True)
    tm.CaptureAll.cd_gain=gain
    tm.run(i)

def analyze(gain,i):
    def load(key):return json.loads((folder(gain)/f'{i}-{key}.json').read_text(encoding='utf8'))
    r=load('trace')['trace']; marks=load('marks')['marks'];v=load('view');lock=load('extra')['lock']
    c=marks['C'][0];d=marks['D'];err=[];roll=[]
    for j,q in enumerate(r):
        if not c-.001<=q['t']<lock-.001:continue
        l,b=r[j-1],r[j+1]
        track=math.atan2(b['east']-l['east'],b['north']-l['north'])
        az=math.atan2(d[1]-q['east'],d[2]-q['north'])
        err.append(math.degrees(math.remainder(az-track,math.tau)))
        roll.append(math.degrees(q['roll']))
    def flips(values,eps):
        z=[x>0 for x in values if abs(x)>eps]
        return sum(a!=b for a,b in zip(z,z[1:]))
    return [gain,i,v['impact'],v['drops'],round(err[-1],2),flips(err,.1),flips(roll,.5),round(max(map(abs,roll)),1),v['phase']]

if __name__=='__main__':
    gains=[2,4,6]
    if '--report' not in sys.argv:
        with ProcessPoolExecutor(5) as pool:list(pool.map(trial,[(g,i) for g in gains for i in (1,6,8)]))
    for g in [1,*gains]:
        for i in (1,6,8):print('RESULT',*analyze(g,i))
