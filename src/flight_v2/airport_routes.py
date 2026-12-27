"""E route geometry. World east/north in metres, heading clockwise from north."""
import math as m
from dataclasses import dataclass
import numpy as np
from tools.compass.runway_heights import scan_fields
from .air_record import hd, right, u, wrap, R

LIMIT = 5000.


def enemy_centres(objects, bounds):
    centres = []
    for a,b,relation,_ in scan_fields(objects,bounds):
        if relation == 'enemy':
            p = tuple((x+y)/2 for x,y in zip(a,b))
            if all(m.dist(p,q)>=20 for q in centres):
                centres.append(p)
    return tuple(sorted(centres))


def clearance(fields, points):
    pts = np.asarray(points, dtype=float)
    if not len(fields) or not np.isfinite(pts).all():return 0.
    delta = np.diff(pts,axis=0)
    rel = np.asarray(fields)[:,None,:] - pts[None,:-1,:]
    t = np.clip((rel*delta).sum(2)/np.maximum((delta*delta).sum(1),1e-12),0,1)
    return float(np.linalg.norm(rel-t[:,:,None]*delta,axis=2).min())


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
            if clearance([field],[start,end]) < 10500:
                trials.extend((side,r,np.asarray(field)) for r in (6000,5500,5200) for side in (-1,1))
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
            cost = length+2000*bool(side)+10*max(0,5600-gap)
            yield Leg(sign,a,b,turn,side,r,o,arc,bend,gap,cost)


def candidates(fields,anchor,track,d,g,angles):
    for h in angles:
        c = d-5000*u(h)
        cd = clearance(fields,[c,d])
        if cd<5040:continue
        outgoing = list(legs(fields,c,h+m.pi,anchor,True))
        if not outgoing:continue
        for back in legs(fields,d,h,g):
            for out in outgoing:
                error = abs(wrap(out.course+m.pi-track))
                gap = min(cd,out.gap,back.gap)
                score = out.cost+back.cost+100*max(0,5500-gap)
                # Prefer a direct handoff; D can still search for a new A.
                if error>m.radians(20):score+=1e6
                yield score,h,out,back
