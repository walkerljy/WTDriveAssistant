"""Report last airborne sample: the JS contact frame resets vertical speed."""
import json
from pathlib import Path

root=Path(__file__).parent/'out'/'chain_sim'
for i in range(1,6):
    def marks(folder):
        return json.loads((root/folder/f'{i}-marks.json').read_text(encoding='utf8'))['marks']
    d=json.loads((root/'flare10'/f'{i}-trace.json').read_text(encoding='utf8'))
    rows=[r for r in d['trace'] if 'remaining' in r]
    print(i,d['reason'],'same through G',marks('free_f')==marks('flare10'))
    if not rows:continue
    assert not any(r['phase']=='复飞' for r in rows)
    radar=next((r for r in rows if r['profile']=='雷达下滑'),None)
    flare=next((r for r in rows if r['phase']=='拉平'),None)
    k=next((k for k,r in enumerate(rows) if r['ground']),None)
    print('radar/flare',radar and radar['agl'],flare and flare['agl'])
    if not k:
        print('last',[(r['agl'],r['sink'],r['remaining']) for r in rows[-3:]])
        continue
    air,td,end=rows[k-1],rows[k],rows[-1]
    print('pre AGL/sink/ref',*[round(air[key],3) for key in ('agl','sink','sink_ref')],
          'td IAS/remain/cross',*[round(td[key],2) for key in ('ias','remaining','cross')],
          'roll',round(td['remaining']-end['remaining'],1),'stop margin',round(end['remaining'],1),
          'final IAS/flaps',end['ias'],end['flaps'],'bounce',sum(a['ground'] and not b['ground'] for a,b in zip(rows[k:],rows[k+1:])),
          'continuous brake',all(r['brake'] for r in rows if flare and r['t']>=flare['t']))
