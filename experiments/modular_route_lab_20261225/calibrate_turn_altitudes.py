"""标定不同高度下“IAS目标600、R目标2km”的局部半圆控制律。

每个候选高度/坡度为真正的JS运行。第一遍粗略提前改出，根据实际过冲/欠冲
修正提前角后再跑；中间数据仅保留指标，最终选定工况保留全遥测。
"""
import json,math,statistics,sys,time
from pathlib import Path
HERE=Path(__file__).resolve().parent
if str(HERE) not in sys.path:sys.path.insert(0,str(HERE))
from local_turn_lab import run
OUT=HERE/'out'/'local_turn_alt';OUT.mkdir(parents=True,exist_ok=True)

def metrics(r,bank_cmd):
 tr=r['trace'];ev=r['events'];trig=next((e for e in ev if e['event']=='rollout_trigger'),None);zero=next((e for e in ev if e['event']=='bank_returned_zero'),None)
 rs=[];mid=[]
 if trig:
  for a,b in zip(tr[:-1],tr[1:]):
   if 15<=a['t']<=min(28,trig['t']-1) and a['roll_deg']>0.97*bank_cmd:
    dyaw=((b['yaw_deg']-a['yaw_deg']+180)%360)-180;rate=math.radians(dyaw/(b['t']-a['t']));v=math.hypot((b['east']-a['east'])/(b['t']-a['t']),(b['north']-a['north'])/(b['t']-a['t']))
    if rate>0:rs.append(v/rate/1000)
  mid=[x for x in tr if 15<=x['t']<=trig['t']]
 return dict(reason=r['reason'],duration=r['duration'],trigger_t=trig['t'] if trig else None,remaining=trig['remaining'] if trig else None,bank_trigger=trig['bank'] if trig else None,zero_t=zero['t'] if zero else None,turn_zero=zero['turned'] if zero else None,residual_at_zero=zero['heading'] if zero else None,max_bank=max(x['roll_deg'] for x in tr),Rmedian=statistics.median(rs) if rs else None,Rmin=min(rs) if rs else None,Rmax=max(rs) if rs else None,IASmedian=statistics.median(x['ias'] for x in mid) if mid else None,IASmin=min(x['ias'] for x in tr),IASmax=max(x['ias'] for x in tr),IASfinal=tr[-1]['ias'],altmin=min(x['altitude'] for x in tr),altmax=max(x['altitude'] for x in tr),altfinal=tr[-1]['altitude'],nymax=max(x['ny'] for x in tr),capture_t=next((e['t'] for e in ev if e['event']=='captured'),None))

def tuned(H,bank,rl_guess=10.0,maxsec=75.0):
 r1=run(0.,180.,bank,rl_guess,0.,600.,maxsec,altitude_m=H);m1=metrics(r1,bank)
 if m1['residual_at_zero'] is None:return r1,m1,[dict(try_lead=rl_guess,residual=None)]
 rl2=max(0.0,rl_guess+m1['residual_at_zero'])
 r2=run(0.,180.,bank,rl2,0.,600.,maxsec,altitude_m=H);m2=metrics(r2,bank)
 return r2,m2,[dict(try_lead=rl_guess,residual=m1['residual_at_zero']),dict(try_lead=rl2,residual=m2['residual_at_zero'])]

if __name__=='__main__':
 tests={500:[55.,56.,57.,58.],1000:[56.,57.,58.,59.,60.],2000:[62.,63.,64.,65.,66.,67.],3000:[68.,69.,70.,71.,72.,73.],4000:[73.,74.,75.,76.,77.,78.],4586.56:[78.,79.,80.,81.],5000:[79.,81.,83.,84.,85.],5500:[82.,84.,85.]}
 allrows=[];selected={};t0=time.time()
 for H,banks in tests.items():
  print('ALT',H,flush=True);cands=[]
  for bank in banks:
   t=time.time()
   try:r,m,debug=tuned(H,bank)
   except Exception as e:
    print('  ERROR bank',bank,type(e).__name__,e,flush=True);continue
   m.update(altitude_target=H,bank_cmd=bank,debug=debug,wall_s=round(time.time()-t,2));cands.append((m,r));allrows.append(m)
   print(f"  b{bank:.0f}: {m['reason']} R={m['Rmedian']} IASmed={m['IASmedian']} min/max {m['IASmin']:.1f}/{m['IASmax']:.1f} final{m['IASfinal']:.1f} alt[{m['altmin']:.1f},{m['altmax']:.1f}] maxroll={m['max_bank']:.1f} ny{m['nymax']:.2f} residual={m['residual_at_zero']} debug={m['debug']} wall={time.time()-t:.2f}",flush=True)
  good=[(m,r) for m,r in cands if m['reason']=='heading_captured' and m['Rmedian']]
  if good:
   # target R=2km; if saturation floor>2 choose smallest radius achieved among captured
   chosen=min(good,key=lambda mr:abs(mr[0]['Rmedian']-2.0));selected[str(H)]=chosen[0]
   (OUT/f'selected_H{H:g}.json').write_text(json.dumps(chosen[1],ensure_ascii=False,allow_nan=False),encoding='utf8')
   print('  SELECTED',chosen[0]['bank_cmd'],'R',chosen[0]['Rmedian'],'lead',chosen[0]['debug'][-1]['try_lead'],flush=True)
  else:print('  NO captured candidate',flush=True)
 (OUT/'calibration_all_runs.json').write_text(json.dumps(allrows,ensure_ascii=False,indent=1),encoding='utf8');(OUT/'selected_summary.json').write_text(json.dumps(selected,ensure_ascii=False,indent=1),encoding='utf8');print('DONE wall',time.time()-t0)
