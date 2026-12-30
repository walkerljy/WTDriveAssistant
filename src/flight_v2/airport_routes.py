"""E route geometry. World east/north in metres, heading clockwise from north."""
import math as m
from dataclasses import dataclass
import numpy as np
from tools.compass.runway_heights import scan_fields, SHORT_RUNWAY_M
from .air_record import hd, right, u, wrap, R

LIMIT = 9000.
EXIT_MARGIN = 600.
ESCAPE_BANK = 55.


def escape_course(fields,pos,track,speed,height,terrain,previous=None,vy=0.):
    """Compare short roll-in/turn/straight tracks against all live capsules."""
    speed=max(45.,speed)
    radius=speed**2/(9.81*m.tan(m.radians(ESCAPE_BANK)))
    turns=np.radians([0,45,-45,90,-90,135,-135,180,-180])[:,None]
    distance=np.arange(0, max(6000.,m.pi*radius+2000.),80.)[None,:]
    delay=speed*1.5
    angle=np.minimum(np.maximum(distance-delay,0)/radius,abs(turns))
    straight=np.maximum(distance-delay-radius*angle,0)
    forward=np.minimum(distance,delay)+radius*np.sin(angle)+straight*np.cos(angle)
    lateral=np.sign(turns)*(radius*(1-np.cos(angle))+straight*np.sin(angle))
    paths=pos+forward[...,None]*u(track)+lateral[...,None]*right(track)
    gaps=np.full(paths.shape[:2],np.inf);blocked=np.zeros_like(gaps,dtype=bool)
    for a,b in fields:
        d=np.sqrt(_point_d2(paths,np.asarray(a),np.subtract(b,a)))
        gaps=np.minimum(gaps,d)
        if d[0,0]>LIMIT:blocked|=d<=LIMIT
    # Recheck the next kilometre on every update; do not assume instant turning.
    near=paths[:,:14];normal=np.stack((np.cos(track+np.sign(turns)*angle[:,:14]),
                                       -np.sin(track+np.sign(turns)*angle[:,:14])),axis=-1)
    z=terrain(near[:,:,None,:]+normal[:,:,None,:]*np.linspace(-100,100,7)[None,None,:,None])
    floors=np.max(z,axis=(1,2))
    # Credit only part of an established climb; account for descent during roll-in.
    rise=np.minimum(distance[:,:14]/speed,3.)*min(0.,vy)+distance[:,:14]*min(.04,max(0.,vy)*.6/speed)
    gaps_z=np.min(height+rise-np.max(z,axis=2),axis=1)
    scores=[]
    for i,turn in enumerate(turns[:,0]):
        if not m.isfinite(gaps_z[i]) or gaps_z[i]<80:continue
        # End at the first buffered exit that is still moving away.
        exits=np.flatnonzero((gaps[i]>=LIMIT+EXIT_MARGIN)&(gaps[i]>gaps[i,0]+100))
        end=int(exits[0]) if len(exits) else len(gaps[i])-1
        crosses=bool(blocked[i,:end+1].any())
        loss=gaps[i,0]-gaps[i,:end+1].min()
        cost=distance[0,end]+3*loss+100*abs(turn)
        if not len(exits):cost+=20000+max(0,LIMIT+EXIT_MARGIN-gaps[i,end])
        if previous is not None and previous*turn<0:cost+=1500
        scores.append((crosses,cost,i,end))
    if not scores:raise ValueError('脱离防区：前方地形覆盖或净空不足')
    _,_,i,end=min(scores)
    turn=float(turns[i,0]);course=track+max(-1.,min(1.,turn))
    return course,turn,paths[i,:end+1],float(floors[i])


def same_runway(first,second):
    c,d=second
    return any(max(m.dist(a,c),m.dist(b,d))<=20 for a,b in (first,first[::-1]))


def enemy_runways(objects, bounds):
    strips = []
    for a,b,relation,_ in scan_fields(objects,bounds):
        # Filter before session memory: moving carrier decks would leave a trail of zones.
        if relation == 'enemy' and m.dist(a,b)>=SHORT_RUNWAY_M:
            strip=tuple(sorted((tuple(a),tuple(b))))
            if not any(same_runway(strip,q) for q in strips):strips.append(strip)
    return tuple(sorted(strips))


def capsule_outline(strip):
    a,b=strip
    angle=m.atan2(b[1]-a[1],b[0]-a[0])
    outline=[]
    for (x,y),start in ((b,angle-m.pi/2),(a,angle+m.pi/2)):
        for i in range(33):
            t=start+i*m.pi/32
            outline.append((x+LIMIT*m.cos(t),y+LIMIT*m.sin(t)))
    return outline+[outline[0]]


def _point_d2(point,origin,vector):
    rel=point-origin
    t=np.clip((rel*vector).sum(-1)/np.maximum((vector*vector).sum(-1),1e-20),0,1)
    residual=rel-t[...,None]*vector
    return (residual*residual).sum(-1)


def _cross(a,b):return a[...,0]*b[...,1]-a[...,1]*b[...,0]


def clearance(fields, points):
    """Minimum horizontal distance from a point or polyline to any finite runway axis."""
    pts = np.asarray(points, dtype=float)
    strips=np.asarray(fields,dtype=float)
    if not len(pts) or not np.isfinite(pts).all() or not np.isfinite(strips).all():return 0.
    if not len(fields):return m.inf
    a,b=strips[:,0,None,:],strips[:,1,None,:]
    axis=b-a
    best=_point_d2(pts,a,axis).min()
    if len(pts)==1:return m.sqrt(best)
    p=pts[:-1];v=np.diff(pts,axis=0)
    # Interior crossings need a separate test: all four endpoints may be far away.
    den=_cross(v,axis);t=_cross(a-p,axis);s=_cross(a-p,v)
    lo=np.minimum(0,den);hi=np.maximum(0,den)
    if np.any((den!=0)&(lo<=t)&(t<=hi)&(lo<=s)&(s<=hi)):return 0.
    return m.sqrt(min(best,_point_d2(a,p,v).min(),_point_d2(b,p,v).min()))


def curve(center,side,radius,start,turn):
    angles = np.linspace(start,start+side*turn,max(2,int(turn*radius/80)+2))
    return center-side*radius*np.column_stack((np.cos(angles),-np.sin(angles)))


def runway_end(field, start):
    near,far = sorted(map(np.asarray,field['endpoints']),key=lambda p:m.dist(start,p))
    return far-4000*u(hd(far-near)),far


@dataclass
class Leg:
    sign: int
    course: float
    exit: float
    turn: float
    side: int
    radius: float
    obstacle: object
    arc: np.ndarray
    bend: np.ndarray
    gap: float
    cost: float


def legs(fields, start, heading, end, outbound=False):
    # Outbound geometry is constructed backwards, from C to A.
    trials = [(0,0,None)]
    if not outbound:
        for field in fields:
            if clearance([field],[start,end]) < LIMIT+5500:
                a,b=np.asarray(field,dtype=float)
                # The controller tracks one arc. Try either cap and a conservative
                # enclosing circle; every leg is checked against the exact capsules.
                for o,extra in ((a,0),(b,0),((a+b)/2,m.dist(a,b)/2)):
                    trials.extend((side,LIMIT+extra+pad,o) for pad in (1000,500,200) for side in (-1,1))
    for sign in (-1,1):
        center = start+sign*R*right(heading)
        for side,r,o in trials:
            v = (o if side else end)-center
            if m.hypot(*v)<=abs(sign*R-side*r):continue
            a = hd(v)+m.asin((sign*R-side*r)/m.hypot(*v))
            turn = (sign*(a-heading))%m.tau
            if turn>m.tau-1e-7:turn=0.
            if turn>(m.pi if outbound else m.radians(245)):continue
            e = center-sign*R*right(a)
            p = o-side*r*right(a) if side else end
            if (p-e)@u(a)<2200:continue
            if side and m.dist(end,o)<=r:continue
            b = hd(end-o)+m.asin(side*r/m.dist(end,o)) if side else a
            total = (side*(b-a))%m.tau
            if side and not .1<total<3.8:continue
            arc = curve(center,sign,R,heading,turn)
            bend = curve(o,side,r,a,total) if side else np.empty((0,2))
            gap = clearance(fields,np.vstack((arc,bend,end)))
            if gap<=LIMIT+1:continue
            length = R*turn+m.dist(e,p)+r*total+(m.dist(bend[-1],end) if side else 0)
            cost = length+2000*bool(side)+10*max(0,LIMIT+600-gap)
            yield Leg(sign,a,b,turn,side,r,o,arc,bend,gap,cost)


def candidates(fields,anchor,track,d,g,angles):
    for h in angles:
        c = d-5000*u(h)
        cd = clearance(fields,[c,d])
        if cd<LIMIT+40:continue
        outgoing = list(legs(fields,c,h+m.pi,anchor,True))
        if not outgoing:continue
        for back in legs(fields,d,h,g):
            for out in outgoing:
                error = abs(wrap(out.course+m.pi-track))
                gap = min(cd,out.gap,back.gap)
                score = out.cost+back.cost+100*max(0,LIMIT+500-gap)
                # Prefer a direct handoff; D can still search for a new A.
                if error>m.radians(20):score+=1e6
                yield score,h,out,back
