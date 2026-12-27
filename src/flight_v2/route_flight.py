"""Published War Thunder test-flight routes. The planner never owns the joystick."""
import json
import math
import time
from tools.compass.impact_prediction import predict_impact
from tools.compass.terrain_data import load_grid
from .console import log
from .autopilot import Autopilot, CircuitApp, Runway
from .geometry import clamp, wrap
from .route import DECEL, turn_lead
from .planner_server import STORE, save


def runway(key, plan, arrival, height):
    a,b = key[3][plan['arrival' if arrival else 'departure']]
    if plan['reverseArrival' if arrival else 'reverse']:
        a,b = b,a
    (l,bottom),(r,t) = key[2]
    east,north = l+a[0]*(r-l),t-a[1]*(t-bottom)
    de,dn = (b[0]-a[0])*(r-l),(a[1]-b[1])*(t-bottom)
    return Runway(north,east,math.atan2(de,dn),math.hypot(de,dn),height)


class RoutePilot(Autopilot):
    def start(self,joy):
        super().start(joy)
        departure=self.mission['plan']['points'][0]
        self.takeoff_power=departure['value'] if departure['power']=='throttle' else 96
        self.index=0
        self.drops=0
        self.second_drop=None
        self.run_id=time.time_ns()//1000
        self.last_refresh=0
        self.bay=None
        self.waiting=False
        self.note='弹舱默认关闭，状态未经遥测确认'
        self.home=self.strip

    def refresh(self,s):
        if s.at-self.last_refresh<.4:
            return
        self.last_refresh=s.at
        path=STORE/'active.json'
        if path.stat().st_mtime_ns!=self.stamp:
            stamp=path.stat().st_mtime_ns
            item=json.loads(path.read_text(encoding='utf8'))
            self.apply_update(item)
            self.stamp=stamp
        try:
            save(STORE/'status.json',dict(time=time.time(),run=self.run_id,revision=self.mission['revision'],
                 index=self.index,phase=self.phase,note=self.note,waiting=self.waiting))
        except OSError:
            # Windows may hold the status file open during a web poll. Retry next tick.
            pass

    def apply_update(self,item):
        old,new=self.mission['plan'],item['plan']
        keys=['departure','reverse','seed','bayButton']
        if self.index>=len(old['points'])-2:
            keys+=['arrival','reverseArrival','angle','approachDistance']
        if (item['key']!=self.mission['key'] or any(a['block'] for a in item['issues'])
                or self.index>=len(old['points'])-2 and item.get('landing')!=self.mission.get('landing')
                or any(old[k]!=new[k] for k in keys)
                or old['points'][:self.index+1]!=new['points'][:self.index+1]):
            self.note='更新未采用：当前及已飞航段、随机种子和按键锁定，或有阻断风险'
            return
        self.mission=item
        self.note='后续航段已更新'

    def step(self):
        self.refresh(self.previous)
        output=super().step()
        if output is not None and self.second_drop is not None:
            if self.previous.at-self.second_drop>.5:
                self.note='第二次投放超时，已取消'
                self.second_drop=None
            elif self.previous.at-self.second_drop>=.16 and self.joy.drop_bomb_series():
                self.drops+=1
                self.second_drop=None
                self.note='已发两次 C1-1，投放结果未知'
                log(self.note)
        if self.phase=='刹车' and self.previous.gear>=99:
            self.configure(True,0)
        return output

    def pass_bomb(self,s,dest):
        key=self.mission['plan']['bayButton']
        if self.jet and self.bay is None:
            if key:
                self.joy.toggle_bay(key)
                self.bay=s.at
                self.note='已发送开舱指令（推定，8111 无反馈）'
                log(self.note)
            else:
                self.waiting=True
                self.note='等待手动开舱确认'
                path=STORE/'confirm.json'
                if path.exists():
                    ack=json.loads(path.read_text(encoding='utf8'))
                    if (ack['run'],ack['index'],ack['revision'])==(self.run_id,self.index,self.mission['revision']):
                        self.bay=s.at-2
                        self.waiting=False
        if self.jet and (self.bay is None or s.at-self.bay<2):
            return False
        level,_,bounds,_=self.mission['key']
        grid=load_grid(level)
        (l,b),(r,t)=bounds
        def surface(e,n):
            if grid:
                return grid.surface_at(((s.east+e-l)/(r-l),(t-s.north-n)/(t-b)),bounds)
            return s.height-s.agl if s.agl is not None else None
        track=math.atan2(s.map_dx,-s.map_dy) if None not in (s.map_dx,s.map_dy) else s.yaw
        point=predict_impact(s.height,math.degrees(track),s.tas/3.6,s.vy,surface,grid.cell_size if grid else None)
        if point is None:
            return False
        error=math.dist((s.east+point[0],s.north+point[1]),dest)
        self.note=f'预测落点距目标 {error:.0f} m'
        if error<=40 and self.second_drop is None and self.joy.drop_bomb_series():
            self.drops+=1
            if self.mission['plan']['points'][self.index].get('multiplier',1)==2:
                self.second_drop=s.at
            self.note+=f'，节点 {self.index+1} 已发 C1-1，投放结果未知'
            log(self.note)
            return True
        return False

    def guide(self,s,x,y,h):
        plan=self.mission['plan']
        nodes=plan['points']
        v=max(s.tas/3.6,30)
        pos=(s.east,s.north)
        seg=self.mission['segments'][self.index]
        node=nodes[self.index]
        kind=node['kind']
        path=seg['path']
        dest=path[-1][:2]
        # Path coordinates are monotone in the original leg direction, including offsets.
        dx,dy=dest[0]-path[0][0],dest[1]-path[0][1]
        f=((pos[0]-path[0][0])*dx+(pos[1]-path[0][1])*dy)/(dx*dx+dy*dy)
        self.bank_limit=32
        if self.jet and kind in ('waypoint','bomb') and h>100:
            self.bank_limit=clamp(32+(s.ias-300)*.22,32,52)
        turn_v=v
        if kind=='waypoint' and node['power']=='throttle' and self.bank_limit>32:
            # Anticipate acceleration during roll-in, up to the next speed constraint.
            turn_v+=min(clamp(self.accel,0,5)*6,max(0,seg.get('exitLimit',950)-s.ias)/3.6)
        lead=turn_lead(seg['turn'],turn_v,self.bank_limit) if 'turn' in seg else seg['lead']
        near=max(90,min(lead,.94*math.hypot(dx,dy)))
        passed=(1-f)*math.hypot(dx,dy)<=near
        if kind=='takeoff':
            passed=passed and h>60
        if kind=='bomb':
            passed=self.pass_bomb(s,dest)
            if not passed and f>1 and (f-1)*math.hypot(dx,dy)>110:
                self.note='已越过节点，未满足投放条件，跳过'
                passed=True
            if passed:
                self.waiting=False
        if passed and kind!='land':
            self.index+=1
            if kind=='approach':
                self.phase='五边'
                same=plan['departure']==plan['arrival']
                z=self.home.height if same else self.mission['segments'][-1]['path'][-1][2]
                self.strip=runway(self.mission['key'],plan,True,z)
            else:
                self.phase='航路'
            return self.guide(s,*self.strip.position(s))

        landing=kind=='land'
        if kind=='approach' and s.ias>=320:
            self.note=f'进近超速 {s.ias:.0f} km/h，暂缓放轮和襟翼'
        if landing and x>-3000 and (s.ias>=320 or abs(y)>450 or self.phase=='复飞'):
            if self.phase!='复飞':
                self.note=f'进近不稳定，复飞，请手动接管。IAS {s.ias:.0f}，偏离 {y:.0f} m'
                log(self.note)
            self.phase='复飞'
            self.power(85 if s.ias<310 else 30)
            self.configure(h<30,33 if h<60 else 0)
            return self.attitude(s,self.strip.heading,clamp((350-h)/8,0,8),True,h)
        if landing:
            offset=self.mission['landing']
            remaining=offset['touchdown']-x
            course=self.strip.heading+clamp(math.atan2(y-offset['left'],5*v),-.5,.5)
            slope=math.tan(math.radians(plan['angle']))
            target=max(0,remaining)*slope
            vy=clamp(-v*slope+.18*(target-h),-7,4)
            if h<12 and remaining<500:
                self.phase='拉平'
                vy=-clamp(.25*h,.6,2.6)
        else:
            last=len(path)-1
            k=round(clamp(f,0,1)*last)
            look=clamp(k+round(6*v/30),1,last)
            aim=path[look]
            course=math.atan2(aim[0]-s.east,aim[1]-s.north)
            if kind in ('waypoint','bomb'):
                # Limit the intercept angle and unwind the bank before crossing the track.
                bearing=math.atan2(dx,dy)
                cross=((aim[0]-s.east)*dy-(aim[1]-s.north)*dx)/math.hypot(dx,dy)
                course=bearing+clamp(math.atan2(cross,7*v),-.28,.28)
            target=aim[2]
            if kind=='approach' and plan['arrival']==plan['departure']:
                target+=(self.home.height-self.mission['segments'][-1]['path'][-1][2])*look/last
            vy=clamp((target-s.height)/6,-7,min(12,max(2,(s.ias-self.final)*.18)))
        gear=kind=='approach' or landing
        flap=0
        if kind=='takeoff':
            gear=h<15
            flap=33 if h<60 else 0
        if kind=='approach':
            gear=True
            if s.ias<self.final+75: flap=33
        if landing: flap=100 if s.ias<self.final+50 else 33
        self.configure(gear,flap)
        if self.phase=='拉平':
            self.power(0)
        elif node['power']=='throttle':
            power=node['value']
            if not landing and kind!='approach':
                limit=seg.get('exitLimit',950)
                length=math.hypot(dx,dy)
                remaining=max(0,(1-max(f,0))*length-seg.get('brakeLead',0)-v*3)
                ceiling=math.sqrt((limit/3.6)**2+2*remaining*DECEL)*3.6
                if self.index:
                    prev=self.mission['segments'][self.index-1]
                    if f*length<prev.get('brakeLead',0):
                        ceiling=min(ceiling,prev['exitLimit'])
                if s.ias>ceiling-12:
                    power=min(power,clamp(18+1.6*(ceiling-s.ias)-6*self.accel,0,100))
            self.power(power)
        elif kind=='takeoff' and s.ias<seg['speed'] and h<self.level*.8:
            self.power(self.takeoff_power)
        else:
            self.power(clamp(55+2*(seg['speed']-s.ias)-5*self.accel+2*vy,0,100))
        return self.attitude(s,course,vy,landing,h)


class RouteApp(CircuitApp):
    quick_controller=RoutePilot

    def draw(self, *, clear=True):
        super().draw(clear=clear)
        c=self.control
        if not c.engaged or c.previous is None:
            return
        s=c.previous
        segments=c.mission['segments']
        canvas=self.canvas
        w,h=self.area[-2:]
        size=min(280,round(h*.29),round(w*.26))
        x,y=w-size-20,h-size-32
        canvas.create_rectangle(x,y,x+size,y+size,outline='#94dfcf',fill='#10212c',stipple='gray75')
        canvas.create_text(x+9,y+12,anchor='w',fill='#a9ffdf',text=f'↑ N     {c.phase}    {c.index+1}/{len(segments)}    IAS {s.ias:.0f}')
        paths=[a['path'][:-1:8]+[a['path'][-1]] for a in segments]
        east,north=zip(*[(p[0],p[1]) for path in paths for p in path],(s.east,s.north))
        scale=(size-56)/max(max(east)-min(east),max(north)-min(north),1)
        cx=x+size/2-(max(east)+min(east))*scale/2
        cy=y+size/2+8+(max(north)+min(north))*scale/2
        def xy(e,n):
            return cx+e*scale,cy-n*scale
        r=c.home
        canvas.create_line(*xy(r.east,r.north),*xy(r.east+r.length*math.sin(r.heading),
                           r.north+r.length*math.cos(r.heading)),fill='#599cff',width=8)
        for i,path in enumerate(paths):
            color='#ffdb70' if i==c.index else '#749997' if i<c.index else '#63ffe1'
            canvas.create_line(*[v for p in path for v in xy(*p[:2])],fill=color,width=3 if i==c.index else 2)
            u,v=xy(*path[-1][:2])
            if c.mission['plan']['points'][i]['kind']=='bomb':
                color='#ff795c'
            canvas.create_oval(u-4,v-4,u+4,v+4,fill=color,outline='#122337')
            canvas.create_text(u+11,v,text=str(i+1),fill=color)
        u,v=xy(s.east,s.north)
        a,b=math.sin(s.yaw),math.cos(s.yaw)
        canvas.create_polygon(u+11*a,v-11*b,u-7*a+7*b,v+7*b+7*a,u-4*a,v+4*b,
                              u-7*a-7*b,v+7*b-7*a,fill='white',outline='#10212c')

    def may_engage(self):
        if not super().may_engage():
            return False
        c=self.control
        path=STORE/'active.json'
        if not path.exists():
            log('请先在航线工作台发布计划')
            return False
        c.stamp=path.stat().st_mtime_ns
        item=json.loads(path.read_text(encoding='utf8'))
        s=c.previous
        level,model,bounds,_=item['key']
        if (model!=s.model or level!=self.compass.level_log.current_level(self.area[0])
                or bounds!=[list(k) for k in s.map_key[:2]] or any(a['block'] for a in item['issues'])):
            log('地图、机型不匹配或存在阻断风险，拒绝执行')
            return False
        strip=runway(item['key'],item['plan'],False,s.height)
        if math.hypot(strip.north-c.strip.north,strip.east-c.strip.east)>50 or abs(wrap(strip.heading-c.strip.heading))>.1:
            log('当前跑道或朝向与计划不符')
            return False
        c.mission=item
        return True

    def mode_status(self):
        c=self.control
        if not c.engaged: return '  ·  网页航线'
        return f'  ·  {c.phase} {c.index+1}/{len(c.mission["plan"]["points"])}  {c.note}'

