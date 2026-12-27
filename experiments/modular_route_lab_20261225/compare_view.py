"""Join captured plan geometry to original full-rate simulation frames."""
from pathlib import Path
import json, math, sys

HERE=Path(__file__).resolve().parent
OUT=HERE/'out'/'chain_sim'
if '--free-f' in sys.argv:OUT=OUT/'free_f'
vector='--vector' in sys.argv or '--cd4' in sys.argv
three='--three-maps' in sys.argv or vector
if '--cd4' in sys.argv:OUT=OUT/'cd_gain_4'
elif three:OUT=OUT/('three_maps_vector' if vector else 'three_maps')
def load(name):return json.loads((OUT/name).read_text(encoding='utf8'))
views=[]
for i in range(1,9 if three else 6):
    v=load(f'{i}-view.json')
    marks=load(f'{i}-marks.json')['marks']
    if three:
        extra=load(f'{i}-extra.json')
        plan=extra['plan']
        v.update(contact=extra['contact'],fail=extra['fail'])
    else:
        assert marks==load(f'comparison/{i}-marks.json')['marks'], 'Replay differs before G'
        plan=load(f'comparison/{i}-plan.json')
    rows=load(f'{i}-trace.json')['trace']
    def pos(r):return [r['east'],r['north'],r['height']]
    def stamp(r):return [round(r['t'],2),*pos(r)]
    events={}
    for k,m in marks.items():
        actual=min(rows,key=lambda r:abs(r['t']-m[0]))
        assert abs(actual['t']-m[0])<.01
        nearby=[r for r in rows if abs(r['t']-m[0])<30]
        closest=min(nearby,key=lambda r:math.dist(pos(r)[:2],m[1:3]))
        ref=m[1:4]
        if k=='E' and 'D→E' in plan:
            ref=plan['D→E'][-1]
            closest=min(nearby,key=lambda r:math.dist(pos(r)[:2],ref[:2]))
        events[k]=dict(ref=ref,actual=stamp(actual),near=stamp(closest))
    if vector and extra.get('lock') is not None:
        frame=min(rows,key=lambda r:abs(r['t']-extra['lock']))
        v['lock']=stamp(frame)
        v['heading']=round(math.degrees(extra['heading'])%360,2)
    circle_end=next((r for prev,r in zip(rows,rows[1:]) if prev['phase']=='减速圈' and r['phase']!='减速圈' and r['t']<=marks.get('G',[math.inf])[0]+.01),None)
    if circle_end:events['出圈']=dict(ref=marks['F'][1:4],actual=stamp(circle_end),near=None)
    if three:
        v['landing']=[]
        for label,phase in [('拉平','拉平'),('接地','刹车'),('停稳','停稳')]:
            hit=next((r for r in rows if 'remaining' in r and r['phase']==phase and (phase!='停稳' or r['ias']<.5)),None)
            if hit:v['landing'].append([label,stamp(hit),round(hit['ias'],1),round(hit['remaining']),round(hit['cross'],1)])
        v['margin']=round(rows[-1]['remaining']) if 'remaining' in rows[-1] else None
        v['endCross']=round(rows[-1].get('cross',0),1)
        print(v['label'],v['contact'],v['margin'],v['endCross'],v['landing'],v['drops'])
    points=[]
    exact={event[field][0] for event in events.values() for field in ('actual','near') if event[field]}
    exact.update(row[1][0] for row in v.get('landing',[]))
    if v.get('lock'):exact.add(v['lock'][0])
    for j,r in enumerate(rows):
        if j%5 and j!=len(rows)-1 and r['phase']==rows[j-1]['phase'] and r['drops']==rows[j-1]['drops'] and round(r['t'],2) not in exact:continue
        points.append([round(x,2) for x in stamp(r)]+[round(r['agl'],1),round(r['ias'],1),r['phase'],r['drops']])
    v.update(plan=plan,points=points,events=events)
    views.append(v)
    if not three:print(i, list(plan), 'C nearest / handoff',events['C']['near'][0],events['C']['actual'][0])
text=(HERE/'compare_view.html').read_text(encoding='utf8')
payload=json.dumps(views,ensure_ascii=False,allow_nan=False,separators=(',',':')).replace('<','\\u003c')
filename='三图八架次-3D对照.html' if three else 'TO-G-3D-对照.html'
(OUT/filename).write_text(text.replace('__DATA__',payload),encoding='utf8')
