"""Allow-listed Chinese lobby screens. No generic OK-button matching."""
from functools import lru_cache
from pathlib import Path
import time

import numpy as np
from PIL import Image, ImageGrab
from .battle_join import system_click,find_join
from .console import log


@lru_cache(maxsize=23)
def template(name):
    stem=name if name.startswith(('arena_','room_','result_','spawn_')) else 'reward_'+name
    with Image.open(Path(__file__).with_name(f'{stem}_zh.png')) as im:
        return np.array(im.convert('L'))


def find_reward(image):
    import cv2
    w,h=image.size
    gray=np.asarray(image.convert('L'))
    title=template('title');actions=template('actions')
    # Relative to the window centre; allow changes in aspect ratio and UI scale.
    for scale in dict.fromkeys([1.,round(h/1200,3),.75,.8,.9,1.1,1.2,1.25,1.5,1.6,2.]):
        if scale<.55 or 775*scale>w or 660*scale>h:continue
        def match(ref,x,y,pad):
            patch=cv2.resize(ref,None,fx=scale,fy=scale,interpolation=cv2.INTER_LINEAR)
            ph,pw=patch.shape
            left=max(0,round(x)-pad);top=max(0,round(y)-pad)
            roi=gray[top:round(y)+ph+pad,left:round(x)+pw+pad]
            if roi.shape[0]<ph or roi.shape[1]<pw:return None
            _,score,_,(dx,dy)=cv2.minMaxLoc(cv2.matchTemplate(roi,patch,cv2.TM_CCOEFF_NORMED))
            if score>=.84:return (left+dx,top+dy)
        anchor=match(title,w/2-378*scale,h/2-324*scale,round(55*scale))
        if anchor is None:continue
        x,y=anchor
        warehouse=match(actions[:,:144],x+468*scale,y+372*scale,round(12*scale))
        if warehouse is None:continue
        # Match the glyphs separately so a different right-hand action never qualifies.
        ok=match(actions[:,196:246],warehouse[0]+196*scale,warehouse[1],round(4*scale))
        if ok is not None:return round(ok[0]+25*scale),round(ok[1]+15*scale)
    return None


def find_arena(image):
    return _find_join(image,'arena_',(.43,.06,.84,.22))


def find_room(image):
    return _find_join(image,'room_',(.39,.06,.85,.20))


def find_countdown_back(image):
    return _find_join(image,'room_',(.39,.06,.85,.20),countdown=True)


def _find_join(image,prefix,header_box,*,countdown=False,return_only=False,too_few=False):
    import cv2
    w,h=image.size
    rgb=np.asarray(image.convert('RGB'))
    gray=cv2.cvtColor(rgb,cv2.COLOR_RGB2GRAY)
    for scale in dict.fromkeys([1.,round(h/1200,3),.75,.8,.9,1.1,1.2,1.25,1.5,1.6,2.]):
        if scale<.55 or scale>2:continue
        def match(name,box):
            x,y,r,b=[round(n*f) for n,f in zip(box,(w,h,w,h))]
            ref=cv2.resize(template(prefix+name),None,fx=scale,fy=scale)
            rh,rw=ref.shape
            if rh>b-y or rw>r-x:return None
            roi=gray[y:b,x:r]
            _,score,_,(dx,dy)=cv2.minMaxLoc(cv2.matchTemplate(roi,ref,cv2.TM_CCOEFF_NORMED))
            if score<.86 and prefix=='room_' and name in ('mode','countdown'):
                # The standby HUD can cover rows 10..25 of the 39 px header.
                # Require both unobscured bands at the same origin and scale.
                top,bottom=round(9*scale),round(27*scale)
                upper=cv2.matchTemplate(roi[:roi.shape[0]-rh+top],ref[:top],cv2.TM_CCOEFF_NORMED)
                lower=cv2.matchTemplate(roi[bottom:],ref[bottom:],cv2.TM_CCOEFF_NORMED)
                _,score,_,(dx,dy)=cv2.minMaxLoc(np.minimum(upper,lower))
            if score>=.86:return (x+dx+rw//2,y+dy+rh//2)
        if not match('title',(.01,.025,.33,.16)):continue
        if return_only or too_few:
            # The right-hand warning stays clear of the HUD and the changing timer.
            if match('too_few',(.66,.06,.99,.20)) or (return_only and (
                    match('mode',header_box) or match('countdown',header_box))):
                back=match('back',(.01,.69,.24,.91))
                if back:return back
            continue
        # Only the fixed 战斗将在 prefix is stable as the timer changes.
        if not match('countdown' if countdown else 'mode',header_box):continue
        point=match('ready' if countdown else 'join',(.76,.69,.99,.91))
        if point is None:continue
        x,y=point;dx,dy=round(70*scale),round(13*scale)
        if x+dx>=w:continue
        r,g,b=rgb[y-dy:y+dy,x-dx:x+dx].astype(np.int16).transpose(2,0,1)
        if np.mean((r>85)&(r>g+35)&(r>b+40))<=.53:continue
        if not countdown:return point
        back=match('back',(.01,.69,.24,.91))
        if back and abs(back[1]-y)<=round(6*scale):return back
    return None


def find_room_list_close(image):
    """Close the air simulator room list regardless of team availability."""
    import cv2
    w,h=image.size
    gray=np.asarray(image.convert('L'))
    for scale in dict.fromkeys([1.,round(h/1200,3),.75,.8,.9,1.1,1.2,1.25,1.5,1.6,2.]):
        if not .55<=scale<=2:continue
        def match(name,box):
            x,y,r,b=[round(n*f) for n,f in zip(box,(w,h,w,h))]
            ref=cv2.resize(template('arena_panel_'+name),None,fx=scale,fy=scale)
            rh,rw=ref.shape
            if rh>b-y or rw>r-x:return None
            _,score,_,(dx,dy)=cv2.minMaxLoc(cv2.matchTemplate(gray[y:b,x:r],ref,cv2.TM_CCOEFF_NORMED))
            if score>=.86:return x+dx+rw//2,y+dy+rh//2
        title=match('title',(.02,.045,.27,.15))
        if not title:continue
        if not match('list',(.06,.70,.36,.88)):continue
        close=match('close',(.84,.045,.985,.15))
        if close and abs(close[1]-title[1])<=round(5*scale):return close
    return None


def find_result_ok(image):
    """Only inspect the fixed bottom-centre slot, independent of the result text."""
    import cv2
    w,h=image.size
    scale=h/1200
    if not .5<=scale<=3:return None
    x,y=round(w/2),round(1097*scale)
    dx,dy=round(36*scale),round(21*scale)
    roi=np.asarray(image.crop((x-dx,y-dy,x+dx,y+dy)).convert('L'))
    ref=cv2.resize(template('result_ok'),None,fx=scale,fy=scale)
    _,score,_,(i,j)=cv2.minMaxLoc(cv2.matchTemplate(roi,ref,cv2.TM_CCOEFF_NORMED))
    cx,cy=i+ref.shape[1]//2,j+ref.shape[0]//2
    if score>=.88 and max(abs(cx-dx),abs(cy-dy))<=round(5*scale):
        return x-dx+cx,y-dy+cy
    return None


RESULT='底部正中 → 确定'
REWARD='已验收作战物资 → 确定'
ARENA='军事行动与竞技场 · 空战全真模拟 → 加入'
ROOM='房间大厅 · 战斗正在进行中 → 加入战斗！'
COUNTDOWN='房间大厅 · 开战倒计时且未准备 → 返回'
COUNTDOWN_ENABLED=False
SPAWN='重生地图 → 左上角加入战斗'
TEAM_ERROR='另一支队伍的玩家数量不足 → 确定'
TEAM_BACK='人数不足 · 房间大厅 → 返回'
TEAM_LEAVE='人数不足 · 确定离开吗？ → 是'
PANEL_CLOSE='空战·全真模拟 → 关闭房间列表'


def find_team_error(image,*,leave=False):
    import cv2
    w,h=image.size
    gray=np.asarray(image.convert('L'))
    for scale in dict.fromkeys([1.,round(h/1200,3),.75,.8,.9,1.1,1.2,1.25,1.5,1.6,2.]):
        if not .55<=scale<=2:continue
        def near(name,cx,cy,pad):
            ref=cv2.resize(template('room_team_'+name),None,fx=scale,fy=scale)
            rh,rw=ref.shape
            x=max(0,round(cx)-rw//2-pad);y=max(0,round(cy)-rh//2-pad)
            roi=gray[y:y+rh+2*pad,x:x+rw+2*pad]
            if roi.shape[0]<rh or roi.shape[1]<rw:return None
            scores=cv2.matchTemplate(roi,ref,cv2.TM_CCOEFF_NORMED)
            # Hover can reverse the foreground/background contrast of 确定.
            _,score,_,(dx,dy)=cv2.minMaxLoc(abs(scores) if name in ('ok','yes','no') else scores)
            if score>=.87:return x+dx+rw//2,y+dy+rh//2
        if leave:
            text=near('leave',w/2,h/2-33*scale,round(24*scale))
            if text:
                x,y=text; y+=62*scale
                yes=near('yes',x-74*scale,y,round(8*scale))
                if yes and near('no',x+75*scale,y,round(8*scale)):return yes
            continue
        text=near('error',w/2-4*scale,h/2-33*scale,round(24*scale))
        if text:
            point=near('ok',text[0]+4*scale,text[1]+62*scale,round(8*scale))
            if point:return point


def find_spawn(image):
    import cv2
    w,h=image.size
    roi=np.asarray(image.crop((w//3,round(.84*h),round(.86*w),h)).convert('L'))
    for scale in dict.fromkeys([1.,round(h/1200,3),.75,.8,.9,1.1,1.2,1.25,1.5,1.6,2.]):
        if not .55<=scale<=2:continue
        ref=cv2.resize(template('spawn_hint'),None,fx=scale,fy=scale)
        if any(a>b for a,b in zip(ref.shape,roi.shape)):continue
        if cv2.minMaxLoc(cv2.matchTemplate(roi,ref,cv2.TM_CCOEFF_NORMED))[1]>=.86:
            return find_join(image.crop((0,0,min(w,max(480,w//4)),min(h,max(180,h//6)))))


def identify(image,arena=True,*,spawn=True,return_only=False,leave_only=False):
    if leave_only:
        point=find_team_error(image,leave=True)
        return (TEAM_LEAVE,point) if point else None
    if return_only:
        point=_find_join(image,'room_',(.39,.06,.85,.20),return_only=True)
        return (TEAM_BACK,point) if point else None
    if arena:
        point=find_result_ok(image)
        if point:return RESULT,point
        point=find_team_error(image)
        if point:return TEAM_ERROR,point
    point=find_reward(image)
    if point:return REWARD,point
    if arena:
        point=find_room_list_close(image)
        if point:return PANEL_CLOSE,point
        point=find_arena(image)
        if point:return ARENA,point
        point=_find_join(image,'room_',(.39,.06,.85,.20),too_few=True)
        if point:return TEAM_BACK,point
        point=find_room(image)
        if point:return ROOM,point
        if COUNTDOWN_ENABLED:
            point=find_countdown_back(image)
            if point:return COUNTDOWN,point
        if spawn:
            point=find_spawn(image)
            if point:return SPAWN,point
    return None


def click_once(area,hwnd,*,arena=True,spawn=True,return_only=False,leave_only=False):
    import win32gui
    from .runtime import client_area
    _,x,y,w,h=area
    def locate():
        if win32gui.GetForegroundWindow()!=hwnd or client_area()!=area:return None
        im=ImageGrab.grab(bbox=(x,y,x+w,y+h),all_screens=True)
        return identify(im,arena,spawn=spawn,return_only=return_only,leave_only=leave_only) if im.size==(w,h) else None
    match=locate()
    if match is None:return None
    label,point=match
    def verify():
        current=locate()
        return current is not None and current[0]==label and all(abs(a-b)<=2 for a,b in zip(point,current[1]))
    if system_click(area,hwnd,point,label,verify):return label
    return None


def reward_once(area,hwnd):
    return bool(click_once(area,hwnd,arena=False))


class Lobby:
    def __init__(self):
        self.due=0.
        self.last_action=None
        self.pending_back=None

    def poll(self,area,hwnd,*,spawn=True):
        now=time.monotonic()
        if self.pending_back is not None:
            pid,window,deadline,step=self.pending_back
            if (pid,window)!=(area[0],hwnd) or now>=deadline:
                self.pending_back=None
                log('人数不足：窗口变化或等待超时，取消离开流程')
                return False
        if now<self.due:return False
        self.due=now+2
        try:
            step=self.pending_back[3] if self.pending_back else None
            self.last_action=click_once(area,hwnd,spawn=spawn,return_only=step==TEAM_BACK,leave_only=step==TEAM_LEAVE)
            if self.last_action in (TEAM_ERROR,TEAM_BACK):
                next_step=TEAM_BACK if self.last_action==TEAM_ERROR else TEAM_LEAVE
                self.pending_back=(area[0],hwnd,time.monotonic()+12,next_step)
                self.due=time.monotonic()+.5
                return True
            if self.last_action:
                self.pending_back=None
                self.due=time.monotonic()+10
                return True
        except Exception as exc:
            log(f'局外弹窗检查失败：{exc}')
        return False


if __name__=='__main__':
    import argparse,ctypes,win32gui
    from .runtime import client_area
    parser=argparse.ArgumentParser(description='仅测试已验收作战物资弹窗，最多确认一次')
    parser.add_argument('--click-once',action='store_true',required=True)
    parser.parse_args()
    ctypes.windll.user32.SetProcessDpiAwarenessContext(ctypes.c_void_p(-4))
    print('8 秒后检查前台战雷的奖励弹窗；未匹配不点击，Ctrl+C 取消。',flush=True)
    time.sleep(8)
    area=client_area()
    if not area or not reward_once(area,win32gui.GetForegroundWindow()):
        print('未点击：请检查窗口、奖励标题和按钮。')
        raise SystemExit(1)
