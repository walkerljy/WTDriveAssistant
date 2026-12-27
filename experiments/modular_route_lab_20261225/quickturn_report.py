"""Summarize saved offline comparisons, using the last DE frame before handoff."""
import csv,json,sys
from pathlib import Path
import numpy as np


def stats(values):
    if not len(values):return [None,None]
    a=np.abs(values)
    return [round(float(a.mean()),2),round(float(a.max()),2)]


def jitter(rows,key):
    # Mean absolute departure from 1-second moving average, degrees.
    x=np.degrees([r[key] for r in rows])
    if len(x)<21:return None
    return round(float(np.mean(np.abs(x[10:-10]-np.convolve(x,np.ones(21)/21,'valid')))),4)


def report(paths,output):
    with output.open('w',encoding='utf-8-sig',newline='') as stream:
        w=csv.writer(stream)
        w.writerow('场景 版本 结果 航段 时长秒 平均绝对横偏m 最大绝对横偏m 平均绝对高度偏差m 最大绝对高度偏差m 最小离地m 滚转短周期偏差度 俯仰短周期偏差度 E交接位置偏差m E交接航向差度 接地中线偏差m 接地前下沉m/s 接地表速km/h 轨迹文件'.split())
        for name in paths:
            path=Path(name);_,case,mode,_=path.stem.split('-');result=json.loads(path.read_text(encoding='utf8'));t=result['trace'];touch=next((i for i,r in enumerate(t) if r['ground'] and r['phase']=='刹车'),None)
            passed=touch and t[-1]['ground'] and t[-1]['ias']<1 and result['final_phase']=='停稳' and not any(r['crashed'] for r in t)
            status='停稳' if passed else result['reason']+' / '+result['final_note']
            last=[round(abs(t[touch]['cross']),2),round(-t[touch-1]['vy'],2),round(t[touch]['ias'],1)] if touch else [None]*3
            print(case,mode,status,round(result['duration'],1),last)
            for phase in ['TO','离场','AB','BC','CD','DE','EF','减速圈','FG','五边','拉平']:
                rows=[r for r in t if r['phase']==phase and r['stage']==('final' if phase in ('五边','拉平') else phase)]
                if not rows:continue
                data=[round(len(rows)*.05,2),*stats([r['cross'] for r in rows if r['cross'] is not None]),*stats([r['dh'] for r in rows if r['dh'] is not None]),round(min(r['agl'] for r in rows),2),jitter(rows,'roll'),jitter(rows,'pitch')]
                e=[round(rows[-1]['e_dist'],2),round(rows[-1]['e_angle'],2)] if phase=='DE' else [None]*2
                w.writerow([case,mode,status,phase,*data,*e,*last,path.name]);
                if phase in ('AB','BC','DE','EF','减速圈','FG'):print(phase,*data,*e)

if __name__=='__main__':report(sys.argv[2:],Path(sys.argv[1]))
