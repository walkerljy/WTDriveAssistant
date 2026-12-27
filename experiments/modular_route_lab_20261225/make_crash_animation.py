"""把旧 R4/270 方案首次接地(241 km/h)后的真实JS致命弹跳做慢放动画。

输入只读已保存的 dev_circle_R4000_right_s270.json / trace，不修改遥测。
输出 out/full_mission/crash_241_touchdown_animation.gif（约10秒数据+末帧停留）。
"""
from pathlib import Path
import json, math
from PIL import Image, ImageDraw, ImageFont

ROOT = Path(__file__).resolve().parents[2]; HERE = Path(__file__).resolve().parent
OUT = HERE / 'out/full_mission/crash_241_touchdown_animation.gif'
SRC = HERE / 'out/full_mission/dev_circle_R4000_right_s270.json'
W, H = 1280, 760
FONT_R = r'C:\Windows\Fonts\msyh.ttc'; FONT_B = r'C:\Windows\Fonts\msyhbd.ttc'

def font(sz, bold=False):
    return ImageFont.truetype(FONT_B if bold else FONT_R, sz)

F_TITLE = font(29, True); F_SUB = font(15); F_STATUS = font(17, True); F_AXIS = font(13); F_SMALL = font(12); F_VAL = font(22, True); F_TAG = font(13, True)

def col(h): h=h.lstrip('#'); return tuple(int(h[i:i+2],16) for i in (0,2,4))
BG_TOP=col('#081521'); BG_BOT=col('#0b1f2c'); PANEL=col('#0d2130'); GRID=col('#1b384b'); TEXT=col('#e4f2fb'); MUTED=col('#8eaabc')
CYAN=col('#5eead4'); ORANGE=col('#fbbf24'); RED=col('#fb7185'); PINK=col('#f472b6'); BLUE=col('#7dd3fc'); DIM=col('#315164'); WHITE=col('#fff7dc')

def lerp(a,b,u): return a+(b-a)*u

def rounded(draw,box,r,fill,outline=None,width=1): draw.rounded_rectangle(box,radius=r,fill=fill,outline=outline,width=width)

def main():
    r=json.loads(SRC.read_text(encoding='utf8')); tr=r['trace']; idx=next(i for i,q in enumerate(tr) if q['ground'] and q['t']>1000)
    t0=tr[idx]['t']; seg=tr[idx-20:]; rel=[q['t']-t0 for q in seg]
    agl=[q['agl'] for q in seg]; ias=[q['ias'] for q in seg]; sink=[max(0.0,-q['vertical_speed']) for q in seg]
    # 第一次接触前最后一空中帧下沉0.694m/s；GIF曲线从t0起归零，文字另注明。
    crash_rel=seg[-1]['t']-t0; final_sink=5.402
    # ---------- plot mappings ----------
    PX0,PX1,PY0,PY1=96,1203,150,421  # top AGL plot
    TMIN,TMAX=-0.8,10.0
    def tx(t): return PX0+(t-TMIN)/(TMAX-TMIN)*(PX1-PX0)
    def ty(z): return PY1-z/9.0*(PY1-PY0)
    BX0,BX1,BY0,BY1=97,610,520,680
    def txb(t): return BX0+(t-TMIN)/(TMAX-TMIN)*(BX1-BX0)
    def iy(v): return BY1-(v-180)/(255-180)*(BY1-BY0)
    SX0,SX1,SY0,SY1=715,1212,520,680
    def txs(t): return SX0+(t-TMIN)/(TMAX-TMIN)*(SX1-SX0)
    def sy(v): return SY1-v/6.2*(SY1-SY0)
    times=list(range(0))
    import numpy as np
    tt=list(np.arange(TMIN,crash_rel-0.005,0.075)); tt.append(crash_rel)

    def state(t):
        z=float(np.interp(t,rel,agl)); v=float(np.interp(t,rel,ias)); sk=float(np.interp(t,rel,sink))
        if t>=crash_rel-1e-6: z=0.0; v=seg[-1]['ias']; sk=final_sink
        return z,v,sk

    title='241 km/h 轻触后，为什么最后坠机？'
    subtitle='旧方案：R=4 km圈 · 圈内目标270 · 满襟翼100% · 真实 JS 逐帧遥测回放（约1×时间，不是本轮250方案）'

    def background():
        img=Image.new('RGB',(W,H),BG_TOP); d=ImageDraw.Draw(img)
        for yy in range(H):
            u=yy/(H-1); d.line([(0,yy),(W,yy)],fill=tuple(int(lerp(BG_TOP[i],BG_BOT[i],u)) for i in range(3)))
        return img,d

    def polyline(d,pts,fill,width):
        if len(pts)>1: d.line(pts,fill=fill,width=width,joint='curve')

    frames=[]; durations=[]
    for ti,t in enumerate(tt):
        img,d=background(); final=t>=crash_rel-1e-6
        d.text((49,16),title,font=F_TITLE,fill=TEXT)
        d.text((51,57),subtitle,font=F_SUB,fill=MUTED)
        # status banner
        if t<0.0:
            st='接近地面：满襟翼100%，油门约40–45%，仍在下沉'
            sc=BLUE
        elif t<0.05:
            st='① 第一次轻触地：IAS 241.24，下沉 0.694 m/s ＜ 5 → 此刻未坠机'
            sc=CYAN
        elif t<0.9:
            st='② 紧接着的物理步：油门 45%→50%，ground 变 false，向上速度 0.005 m/s → 弹起'
            sc=ORANGE
        elif t<6.55:
            z,v,_=state(t); st=f'③ 已离地却仍按地面滑跑处理：慢车、杆舵回中、满襟翼 → AGL {z:.2f} m，IAS {v:.0f}'
            sc=ORANGE
        elif t<crash_rel-0.01:
            z,v,sk=state(t); st=f'④ 满襟翼无推力越飘越慢：IAS {v:.0f}，下沉率升至 {sk:.2f} m/s'
            sc=RED
        else:
            st='⑤ 第二次接地：IAS 189.04，下沉 5.40 m/s ＞ JS阈值 5.0 → crashed=true'
            sc=RED
        rounded(d,(49,83,1230,117),8,(15,37,50),sc,1); d.text((62,88),st,font=F_STATUS,fill=TEXT)
        d.text((1040,88),f'相对首触 {t:+.2f} s',font=F_AXIS,fill=MUTED)
        # ---------- top AGL ----------
        rounded(d,(PX0-10,PY0-14,PX1+12,PY1+24),10,PANEL)
        d.text((PX0,PY0-2),'离地高度 AGL / m（垂直方向放大显示）',font=F_AXIS,fill=MUTED)
        for z in range(0,10,2):
            yy=ty(z); d.line([(PX0,yy),(PX1,yy)],fill=GRID,width=1); d.text((PX0-43,yy-9),f'{z}',font=F_AXIS,fill=MUTED)
        for tsec in range(0,11):
            xx=tx(tsec); d.line([(xx,PY0),(xx,PY1)],fill=tuple(int(lerp(PANEL[i],GRID[i],.55)) for i in range(3)),width=1); d.text((xx-5,PY1+6),f'{tsec}',font=F_AXIS,fill=MUTED)
        d.text((PX1-190,PY1+7),'秒（0 = 首次接地）',font=F_AXIS,fill=MUTED)
        # runway slab
        d.rectangle((PX0,PY1,PX1,PY1+7),fill=col('#334c5d')); d.line([(PX0,PY1),(PX1,PY1)],fill=col('#d6edf9'),width=2)
        d.text((PX0+510,PY1-23),'H=1969 m 跑道面',font=F_AXIS,fill=col('#9dc4d9'))
        full=[(tx(rel[i]),ty(agl[i])) for i in range(len(rel))]
        polyline(d,full,DIM,2)
        passed=[(tx(rel[i]),ty(agl[i])) for i in range(len(rel)) if rel[i]<=t]
        if passed: polyline(d,passed,CYAN if not final else RED,4)
        # static annotations
        a0=tx(0); d.line([(a0,PY1),(a0,PY1-74)],fill=CYAN,width=1); d.ellipse((a0-5,PY1-5,a0+5,PY1+5),fill=CYAN)
        d.text((a0+10,PY1-90),'① 241.24 km/h 轻触，crash=false',font=F_TAG,fill=CYAN if t>=0 else DIM)
        pk=max(range(len(rel)),key=lambda i:agl[i]); tp=rel[pk]; zp=agl[pk]; xp,yp=tx(tp),ty(zp)
        d.line([(xp,PY0+20),(xp,PY1)],fill=col('#416579'),width=1); d.line([(PX0,yp),(PX1,yp)],fill=col('#416579'),width=1)
        d.ellipse((xp-4,yp-4,xp+4,yp+4),fill=ORANGE if t>=tp else DIM)
        d.text((xp-232,yp-14),'AGL峰值 8.18 m @ +6.55 s',font=F_TAG,fill=ORANGE if t>=tp else DIM)
        xe,ye=tx(crash_rel),ty(0); d.ellipse((xe-6,ye-6,xe+6,ye+6),fill=RED if final else DIM,outline=WHITE if final else None)
        if final: d.text((xe-348,ye-78),'② 二次接地：下沉5.40 ＞ 5 → crashed',font=F_TAG,fill=RED)
        # current marker
        z,v,sk=state(t); x,y=tx(t),ty(z); cc=RED if final else (CYAN if t<=0.05 else ORANGE if t<6.55 else RED)
        d.line([(x,y),(x,PY1)],fill=col('#5c7c8f'),width=1)
        for rr,co in [(13,col('#3b5262')),(9,cc)]: d.ellipse((x-rr,y-rr,x+rr,y+rr),fill=co)
        d.ellipse((x-4,y-4,x+4,y+4),fill=WHITE)
        tagx=min(x+16,PX1-170); tagy=max(PY0-3,y-31)
        rounded(d,(tagx,tagy,tagx+150,tagy+23),4,col('#132f41'),col('#355b70'))
        d.text((tagx+7,tagy+1),f'AGL {z:5.2f} m',font=F_TAG,fill=TEXT)
        # ---------- bottom IAS ----------
        rounded(d,(BX0-12,BY0-32,BX1+12,BY1+23),10,PANEL)
        d.text((BX0,BY0-28),'IAS 表速 km/h',font=F_AXIS,fill=MUTED); d.text((BX1-95,BY0-34),f'{v:5.1f}',font=F_TAG,fill=ORANGE)
        for val in [190,210,230,250]:
            yy=iy(val); d.line([(BX0,yy),(BX1,yy)],fill=GRID,width=1); d.text((BX0-33,yy-8),str(val),font=F_SMALL,fill=MUTED)
        for ts in [0,2,4,6,8,10]:
            xx=txb(ts); d.line([(xx,BY0),(xx,BY1)],fill=tuple(int(lerp(PANEL[i],GRID[i],.45)) for i in range(3)),width=1); d.text((xx-4,BY1+5),str(ts),font=F_SMALL,fill=MUTED)
        fulli=[(txb(rel[i]),iy(ias[i])) for i in range(len(rel))]; polyline(d,fulli,DIM,2)
        passi=[(txb(rel[i]),iy(ias[i])) for i in range(len(rel)) if rel[i]<=t]
        if passi: polyline(d,passi,ORANGE,3)
        xi,yi=txb(t),iy(v); d.ellipse((xi-5,yi-5,xi+5,yi+5),fill=ORANGE,outline=WHITE,width=1)
        # ---------- bottom sink ----------
        rounded(d,(SX0-12,SY0-32,SX1+12,SY1+23),10,PANEL)
        d.text((SX0,SY0-28),'下沉率 m/s（向下为正）',font=F_AXIS,fill=MUTED); d.text((SX1-75,SY0-34),f'{sk:4.2f}',font=F_TAG,fill=RED)
        for val in [0,1,2,3,4,5,6]:
            yy=sy(val); d.line([(SX0,yy),(SX1,yy)],fill=GRID,width=1); d.text((SX0-24,yy-8),str(val),font=F_SMALL,fill=MUTED)
        y5=sy(5.0)
        for xk in range(SX0,SX1,12): d.line([(xk,y5),(min(xk+7,SX1),y5)],fill=RED,width=2)
        d.text((SX1-192,y5-20),'JS坠机阈值：下沉 > 5 m/s',font=F_TAG,fill=RED)
        for ts in [0,2,4,6,8,10]:
            xx=txs(ts); d.line([(xx,SY0),(xx,SY1)],fill=tuple(int(lerp(PANEL[i],GRID[i],.45)) for i in range(3)),width=1); d.text((xx-4,SY1+5),str(ts),font=F_SMALL,fill=MUTED)
        fulls=[(txs(rel[i]),sy(sink[i])) for i in range(len(rel))]; polyline(d,fulls,DIM,2)
        passs=[(txs(rel[i]),sy(sink[i])) for i in range(len(rel)) if rel[i]<=t]
        if passs: polyline(d,passs,RED,3)
        xs,ys=txs(t),sy(sk); d.ellipse((xs-5,ys-5,xs+5,ys+5),fill=RED,outline=WHITE,width=1)
        # bottom note
        d.text((51,723),'证据：旧 trace t=1112.35 首次软触 → 下一行 ground=false（油门45→50%）→ 9.8 s 空中“滑跑分支”满襟翼无推力 → t=1122.17 二次接地。来源：dev_circle_R4000_right_s270.json',font=F_SMALL,fill=MUTED)
        frames.append(img.convert('P',palette=Image.ADAPTIVE,colors=128)); durations.append(75)
    # hold final result readable
    for _ in range(14): frames.append(frames[-1].copy()); durations.append(75)
    frames[0].save(OUT,save_all=True,append_images=frames[1:],duration=durations,loop=0,optimize=True,disposal=1)
    print('frames',len(frames),'bytes',OUT.stat().st_size,'crash_rel',crash_rel,'peakAGL',zp,'tpeak',tp)
if __name__=='__main__': main()
