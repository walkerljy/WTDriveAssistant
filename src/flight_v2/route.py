"""War Thunder map coordinates: normalized x east, y south. Compiled tracks: metres EN, MSL."""
import math
import random
from tools.compass.runway_heights import runways
from dataclasses import dataclass
from .quick_turn import AIRCRAFT
from .geometry import clamp, minimum_runway

@dataclass
class World:
    level: str
    bounds: tuple
    grid: object
    strips: list
    targets: list
    model: str
    fuel: float

    def en(self, xy):
        (l,b),(r,t) = self.bounds
        return (l+xy[0]*(r-l), t-xy[1]*(t-b))

    def xy(self, pos):
        (l,b),(r,t) = self.bounds
        return [(pos[0]-l)/(r-l), (t-pos[1])/(t-b)]

    def terrain(self, pos):
        return self.grid.surface_at(self.xy(pos), self.bounds) if self.grid else None

    def airport(self, index, reverse):
        a,b = map(self.en, self.strips[index])
        if reverse:
            a,b = b,a
        length = math.dist(a,b)
        direction = [(q-p)/length for p,q in zip(a,b)]
        def at(x,y=0):
            e,n = direction
            return (a[0]+e*x-n*y, a[1]+n*x+e*y)
        center = at(length/2)
        return at,length,runways.lookup(self.level, center, self.terrain(center)),math.atan2(*direction)

    @property
    def key(self):
        return [self.level,self.model,self.bounds,self.strips]


def defaults(w):
    jet = w.model=='il_28_china'
    final,level,width = (225,350,5000) if jet else (195,280,3600)
    at,length,z,_ = w.airport(0,False)
    def node(kind, pos, alt, speed=None):
        x,y=w.xy(pos)
        return dict(kind=kind,x=x,y=y,mode='direct',height=alt,lateral=0,vertical=0,spacing=1000,
                    power='speed' if speed else 'throttle',value=speed or 96)
    top=(z or 0)+level
    points=[node('takeoff',at(length+1800),top)]
    for x,y in [(length+3700,0),(length+3700,width),(-7500,width)]:
        points.append(node('waypoint',at(x,y),top))
    points.extend([node('approach',at(-7500),top,final+35),node('land',at(280),z,final)])
    points[-1].update(lateral=4,longitudinal=80)
    return dict(seed=7,model=w.model,level=w.level,departure=0,reverse=False,arrival=0,
                reverseArrival=False,angle=3.15,approachDistance=7500,points=points,
                fuel=w.fuel,burn=1.1 if jet else .14,reserve=15,clearance=60,bayButton=11)


def num(obj,key,lo,hi):
    v=obj.get(key)
    if type(v) not in (int,float) or not lo<=v<=hi:
        raise ValueError(f'{key} 须在 {lo} 至 {hi} 之间')
    return v


DECEL = .78  # Estimated coasting deceleration in the game, m/s².


def offsets(n,dist,seed):
    lateral=num(n,'lateral',0,5000)
    vertical=num(n,'vertical',0,2000)
    spacing=num(n,'spacing',100,50000) if 'spacing' in n else 1000
    rng=random.Random(seed)
    knots=[(0,0,0)]
    if n['kind'] in ('waypoint','bomb') and (lateral or vertical):
        # Avoid a short, abrupt return to the endpoint.
        x=dist/2 if dist<1.5*spacing else spacing
        while x<=dist-min(spacing,dist)/2:
            knots.append((x,rng.uniform(-lateral,lateral),rng.uniform(-vertical,vertical)))
            x+=spacing
    knots.append((dist,0,0))
    return knots


def turn_lead(turn,v,bank):
    if turn<.05:
        return 0
    return v*v/(9.81*math.tan(math.radians(bank)))*math.tan(turn/2)+1.7*v


def speed_limits(segments,nodes,jet):
    # Work backwards from each turn entry and the start of the approach.
    lengths=[s['path'][-1][4]-s['path'][0][4] for s in segments]
    for i in reversed(range(len(segments)-2)):
        s,nxt=segments[i:i+2]
        limit=950
        lead=0
        if s['turn']>=.05 and nodes[i]['kind']!='bomb':
            room=.44*min(lengths[i],lengths[i+1])
            if i and segments[i-1]['turn']<.05:
                room=min(.9*lengths[i],.44*lengths[i+1])
            bank=52 if jet else 32
            a=math.tan(s['turn']/2)/(9.81*math.tan(math.radians(bank)))
            limit=max(280 if jet else 220,3.6*2*room/(1.7+math.sqrt(1.7**2+4*a*room)))
            lead=room
        if nodes[i+1]['power']=='speed' or nodes[i+1]['kind']=='approach':
            limit=min(limit,nxt['speed'])
        else:
            free=max(0,lengths[i+1]-nxt['brakeLead']-.5*lead)
            limit=min(limit,math.sqrt(nxt['exitLimit']**2+2*DECEL*free*3.6**2))
        s.update(exitLimit=limit,brakeLead=lead)


def compile_plan(w,p):
    if not isinstance(p,dict) or (p.get('model'),p.get('level'))!=(w.model,w.level):
        raise ValueError('地图或机型不一致')
    nodes=p['points']
    if not isinstance(nodes,list) or not 3<=len(nodes)<=64:
        raise ValueError('路线需要 3 至 64 个节点')
    kinds=[n['kind'] for n in nodes]
    if kinds[0]!='takeoff' or kinds[-2:]!=['approach','land'] or any(k not in ('waypoint','bomb') for k in kinds[1:-2]):
        raise ValueError('顺序应为起飞、途中点、进近、降落')
    for k in ('departure','arrival','seed','bayButton'):
        if type(p[k]) is not int: raise ValueError(k+' 须为整数')
    for k in ('departure','arrival'):
        num(p,k,0,len(w.strips)-1)
    for k in ('reverse','reverseArrival'):
        if type(p[k]) is not bool: raise ValueError(k+' 须为布尔值')
    button=num(p,'bayButton',0,128)
    if button in (1,3,4,5,7,8,9,10,12,13,15,16):
        raise ValueError('弹舱键与已知 C1 功能冲突')
    margin=num(p,'clearance',0,1000)
    fuel=num(p,'fuel',0,50000)
    burn=num(p,'burn',.001,50)
    reserve=num(p,'reserve',0,95)
    angle=math.tan(math.radians(num(p,'angle',1,10)))
    approach=num(p,'approachDistance',1500,30000)
    start,length,z0,_=w.airport(p['departure'],p['reverse'])
    end,runway,z1,_=w.airport(p['arrival'],p['reverseArrival'])
    land=nodes[-1]
    side_max=num(land,'lateral',0,12)
    along_max=num(land,'longitudinal',0,180) if 'longitudinal' in land else 0
    rng=random.Random(f"landing-{p['seed']}")
    left=rng.uniform(-side_max,side_max)
    touchdown=280+rng.uniform(-along_max,along_max)
    model=AIRCRAFT[w.model]
    jet=w.model=='il_28_china'
    issues={}
    def warn(i,tag,msg,block=False):
        issues.setdefault((i,tag),dict(index=i,tag=tag,message=msg,block=block))
    if z0 is None or z1 is None:
        warn(0,'高程','机场中心高程未知，禁止执行',True)
    z0,z1=z0 or 0,z1 or 0
    if min(length,runway)<minimum_runway(w.model):
        warn(0,'跑道','起降跑道过短',True)
    if 'bomb' in kinds and not button and jet:
        warn(kinds.index('bomb'),'弹舱','未配置弹舱键，须手动开舱并在网页确认')
    prev=start(0)
    h=z0
    total=seconds=used=0.
    segments=[]
    for i,n in enumerate(nodes):
        kind=n['kind']
        if kind=='bomb':
            count=n.get('multiplier',1)
            if type(count) is not int or count not in (1,2):
                raise ValueError('轰炸当量须为 1 或 2')
        if n['mode'] not in ('direct','msl','agl') or n['power'] not in ('speed','throttle'):
            raise ValueError('未知高度或动力模式')
        value=num(n,'value',100,950) if n['power']=='speed' else num(n,'value',0,110)
        speed=value if n['power']=='speed' else ((225 if jet else 195) if kind=='land' else (360 if jet else 285))
        if speed < (210 if jet else 170): warn(i,'失速','目标速度偏低，存在失速风险')
        if kind=='takeoff':
            dest=start(length+1800)
        elif kind=='approach':
            dest=end(-approach,left)
        elif kind=='land':
            dest=end(touchdown,left)
        else:
            dest=w.en([num(n,k,0,1) for k in ('x','y')])
        dist=math.dist(prev,dest)
        if dist<10: raise ValueError(f'第 {i+1} 段长度不足 10 米')
        if total+dist>600000: raise ValueError('总航程超过 600 km')
        alt=num(n,'height',-500,15000) if kind not in ('approach','land') else z1+((approach+touchdown)*angle if kind=='approach' else 0)
        if kind=='takeoff' and alt<=z0+60: warn(i,'起飞','起飞目标海拔过低',True)
        knots=offsets(n,dist,p['seed']+i)
        k=0
        dx,dy=[(b-a)/dist for a,b in zip(prev,dest)]
        count=max(2,math.ceil(dist/30))
        path=[]
        v=speed/3.6
        if kind=='land' and v*angle>7: warn(i,'下滑','下滑所需下降率超过飞控 7 m/s 限制')
        if n['power']=='throttle' and kind!='land' and value<30:
            warn(i,'动力','低油门可能无法维持空速')
        if kind=='land' and n['power']=='throttle' and value>65:
            warn(i,'动力','进近油门较高，可能无法减速')
        for j in range(count+1):
            f=j/count
            while f*dist>knots[k+1][0]:
                k+=1
            (a,u,z_a),(b,w_side,z_b)=knots[k:k+2]
            t=(f*dist-a)/(b-a)
            blend=t*t*(3-2*t)
            side=u+(w_side-u)*blend
            up=z_a+(z_b-z_a)*blend
            pos=(prev[0]+dx*f*dist-dy*side,prev[1]+dy*f*dist+dx*side)
            ground=w.terrain(pos)
            if not all(0<=k<=1 for k in w.xy(pos)): warn(i,'越界','航线超出地图',True)
            if ground is None:
                warn(i,'缺测','缺少地形数据，无法验证净空',True)
            if kind=='takeoff':
                z=z0+(alt-z0)*max(0,(f*dist-length*.45)/(dist-length*.45))
            elif kind=='land':
                z=z1+(1-f)*dist*angle
            else:
                target=alt
                fixed=kind in ('waypoint','bomb') and n['mode']!='direct'
                if fixed and n['mode']=='agl': target+=(ground or 0)
                # Blend into a level/terrain leg instead of teleporting at its start.
                blend=min(1,f*dist/max(400,v*abs(target-h)/8)) if fixed else f
                z=h+(target-h)*blend+up
            if ground is not None:
                clearance=z-ground
                if clearance<0 and not (kind=='takeoff' and dist*f<length or kind=='land' and dist*(1-f)<300):
                    warn(i,'撞地','计划高度低于地形',True)
                elif clearance<margin and kind not in ('takeoff','land'):
                    warn(i,'净空',f'离地距离低于 {margin:g} m')
            if path:
                ds=math.dist(path[-1][:2],pos)
                dt=ds/v
                climb=(z-path[-1][2])/dt
                ratio=speed/model.lift.referenceKmh
                drag=9.81*(model.drag.base*ratio**2+model.drag.induced/ratio**2)
                available=model.thrust.acceleration*math.exp(-max(0,z)/model.thrust.heightScaleM)*(1-model.thrust.speedLoss*min(1,speed/model.referenceKmh))
                fraction=value/100 if n['power']=='throttle' else 1
                if climb>12 or drag+9.81*climb/v>available*fraction+.05:
                    warn(i,'爬升','估计推力或爬升能力不足')
                if climb < -7: warn(i,'下降','下降率超出限制')
                total+=ds
                seconds+=dt
                used+=burn*dt*(.25+.75*fraction)
            path.append([*pos,z,ground,total])
        segments.append(dict(path=path,speed=speed,lead=0))
        prev,h=dest,path[-1][2]
    for i,(a,b) in enumerate(zip(segments,segments[1:])):
        def heading(s,idx):
            x,y=s['path'][idx:idx+2] if idx==0 else s['path'][-2:]
            return math.atan2(y[1]-x[1],y[0]-x[0])
        turn=abs(math.remainder(heading(b,0)-heading(a,-1),math.tau))
        v=max(a['speed'],b['speed'])/3.6
        a['turn']=turn
        bank=52 if jet and kinds[i]=='waypoint' else 32
        a['lead']=turn_lead(turn,v,bank)
        if kinds[i]=='bomb' and turn>math.radians(20):
            warn(i,'投弹转弯','投弹点后转弯较急，建议增加直飞退出点')
    speed_limits(segments,nodes,jet)
    for i,s in enumerate(segments):
        if s['lead']+(segments[i-1]['lead'] if i else 0)>s['path'][-1][4]-s['path'][0][4]:
            warn(i,'转弯','前后转弯所需距离重叠，需提前减速或拉长航段')
    seconds+=45
    used+=burn*45
    if used>fuel*(1-reserve/100): warn(0,'燃油','预计油量不足或侵入预留油量')
    return dict(segments=segments,issues=list(issues.values()),distance=total,seconds=seconds,used=used,
                landing=dict(left=left,touchdown=touchdown))

