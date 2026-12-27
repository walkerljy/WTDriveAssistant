"""用同一真实JS控制律跑12个目标航向（30°间隔）的180°半圆局部试验，并汇总对称性。"""
import json,math,statistics,sys,time
from pathlib import Path
HERE=Path(__file__).resolve().parent
if str(HERE) not in sys.path:sys.path.insert(0,str(HERE))
from local_turn_lab import run
OUT=HERE/'out'/'local_turn_test'/'matrix';OUT.mkdir(parents=True,exist_ok=True)
BANK=79.0;LEAD=11.2;COUNTER=0.0;SPEED=600.0
summ=[]
for hd in range(0,360,30):
    r=run(float(hd),180.0,BANK,LEAD,COUNTER,SPEED,80.0)
    (OUT/f'heading_{hd:03d}.json').write_text(json.dumps(r,ensure_ascii=False,allow_nan=False),encoding='utf8')
    tr=r['trace'];rs=[];mid=[]
    trig=next(e for e in r['events'] if e['event']=='rollout_trigger');zero=next(e for e in r['events'] if e['event']=='bank_returned_zero')
    # steady turn samples: after bank has settled, before rollout trigger
    for a,b in zip(tr[:-1],tr[1:]):
        if 14.0<=a['t']<=trig['t']-1.0 and a['roll_deg']>60:
            dyaw=((b['yaw_deg']-a['yaw_deg']+180)%360)-180
            rate=math.radians(dyaw/(b['t']-a['t']))
            v=math.hypot((b['east']-a['east'])/(b['t']-a['t']),(b['north']-a['north'])/(b['t']-a['t']))
            if rate>0:rs.append(v/rate/1000)
    mid=[x for x in tr if 15<=x['t']<=trig['t']-1]
    end=tr[-1]
    fh=end['yaw_deg']%360;herr=((fh-hd+180)%360)-180
    zherr=((zero['heading']-hd+180)%360)-180
    rec=dict(target_heading_deg=hd,start_heading_deg=(hd+180)%360,reason=r['reason'],duration_s=r['duration'],capture_t=next(e['t'] for e in r['events'] if e['event']=='captured'),
             rollout_trigger_t=trig['t'],remaining_at_trigger_deg=trig['remaining'],bank_at_trigger_deg=trig['bank'],bank_zero_t=zero['t'],turn_at_bank_zero_deg=zero['turned'],bank_zero_heading_error_deg=zherr,
             final_heading_deg=fh,final_heading_error_deg=herr,final_bank_deg=end['roll_deg'],final_ias=end['ias'],final_altitude_m=end['altitude'],
             max_bank_deg=max(x['roll_deg'] for x in tr),ias_min_kmh=min(x['ias'] for x in tr),ias_max_kmh=max(x['ias'] for x in tr),ias_at_steady_median=statistics.median(x['ias'] for x in mid),altitude_min_m=min(x['altitude'] for x in tr),altitude_max_m=max(x['altitude'] for x in tr),
             steady_radius_km_median=statistics.median(rs),steady_radius_km_min=min(rs),steady_radius_km_max=max(rs),max_ny=max(x['ny'] for x in tr),max_abs_aoa_deg=max(abs(x['aoa_deg']) for x in tr),max_abs_pitch_deg=max(abs(x['pitch_deg']) for x in tr))
    # endpoint compared with same-heading reference(0deg) rotated clockwise; right-turn displacement transform.
    summ.append(rec);print(f"{hd:3d}°: {r['reason']} dur={r['duration']:.2f}s headingErr={herr:+.3f}° steadyR={rec['steady_radius_km_median']:.4f}km IASsteady={rec['ias_at_steady_median']:.1f} finalIAS={rec['final_ias']:.1f} alt[{rec['altitude_min_m']:.1f},{rec['altitude_max_m']:.1f}] maxbank={rec['max_bank_deg']:.2f}",flush=True)
(OUT.parent/'matrix_summary.json').write_text(json.dumps(dict(config=dict(bank_cmd=BANK,rollout_lead_deg=LEAD,counter_bank=COUNTER,speed_target=SPEED,altitude_m=4586.56),rows=summ),ensure_ascii=False,indent=1),encoding='utf8')
