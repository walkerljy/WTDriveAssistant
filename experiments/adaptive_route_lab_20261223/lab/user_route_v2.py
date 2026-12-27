"""Experimental implementation of the user's start/end/recursive-ray recipe."""
from dataclasses import asdict, dataclass
import math
import random

from scipy.optimize import linprog

from .dubins import dubins_path
from .planner import PlanConfig, bearing_deg_to_std, dir_from_bearing
from .terrain import Terrain


@dataclass(frozen=True)
class UserPlanConfig:
    clearance_m: float = 100.0
    takeoff_height_m: float = 200.0
    airborne_forward_m: float = 500.0
    bomb_scan_radius_m: float = 5000.0
    bomb_heading_step_deg: float = 5.0
    bomb_heading_slack_m: float = 100.0
    bomb_square_length_m: float = 5000.0
    bomb_square_width_m: float = 4000.0
    bomb_altitude_extra_m: float = 100.0
    landing_offset_m: float = 400.0
    glide_deg: float = 10.0
    landing_reference_final_m: float = 5000.0
    landing_min_final_m: float = 2000.0
    approach_scan_sector_deg: float = 60.0
    approach_scan_step_deg: float = 5.0
    recursive_step_m: float = 2000.0
    recursive_angle_deg: float = 20.0
    recursive_span_deg: float = 90.0
    recursive_max_depth: int = 5
    climb_deg: float = 8.0
    descent_deg: float = 10.0
    profile_step_m: float = 2000.0
    profile_smooth_weight: float = 15.0
    corner_radius_m: float = 2000.0
    speed_limit_kmh: float = 800.0
    bomb_level_limit_kmh: float = 600.0
    throttle_pct: float = 96.0
    seed: int = 0


def norm_deg(x):
    return x % 360.0


def azimuth(x):
    return x % 360.0


def bearing(a, b):
    return norm_deg(math.degrees(math.atan2(b[0]-a[0], b[1]-a[1])))


def dist(a, b):
    return math.hypot(b[0]-a[0], b[1]-a[1])


def interpolate(a, b, f):
    return (a[0]+(b[0]-a[0])*f, a[1]+(b[1]-a[1])*f, a[2]+(b[2]-a[2])*f)


class UserRoutePlannerV2:
    def __init__(self, scenario, config=None, terrain=None):
        self.sc = scenario
        self.cfg = config or UserPlanConfig()
        self.terrain = terrain or Terrain(scenario['level'])
        self.reject_log = []

    def surface(self, e, n):
        z = self.terrain.at(e, n)
        if z is None:
            raise RuntimeError(f'terrain missing at ({e:.0f},{n:.0f})')
        return float(z)

    def line_samples(self, a, b, step=100.0):
        d = dist(a, b)
        count = max(1, math.ceil(d / step))
        return [(a[0]+(b[0]-a[0])*i/count, a[1]+(b[1]-a[1])*i/count,
                 a[2]+(b[2]-a[2])*i/count) for i in range(count+1)]

    def line_clear(self, a, b):
        d = dist(a, b)
        angle = math.degrees(math.atan2(b[2]-a[2], max(1e-6,d)))
        if not self.cfg.descent_deg >= -angle >= -self.cfg.climb_deg:
            return False
        try:
            return min(p[2]-self.surface(p[0],p[1]) for p in self.line_samples(a,b,100)) >= self.cfg.clearance_m
        except RuntimeError:
            return False

    def ground_start(self):
        gs = self.sc['ground_start']
        af = next(a for a in self.sc['airfields'] if a['name'] == gs['airfield'])
        h = math.radians(af['heading_deg'])
        far = (af['center'][0]+math.sin(h)*af['length']/2,
               af['center'][1]+math.cos(h)*af['length']/2)
        return dict(mode='ground', pose=(far[0],far[1],af['elevation']+self.cfg.takeoff_height_m),
                    runway=af, heading_deg=af['heading_deg'],
                    takeoff_wp=dict(name='RWY-END+200m', east=far[0], north=far[1],
                                    altitude=af['elevation']+self.cfg.takeoff_height_m,
                                    heading_deg=af['heading_deg']))

    def air_start(self, pose=None):
        p = pose or self.sc['air_start']
        h = math.radians(p['heading_deg'])
        return dict(mode='air', pose=(p['east']+self.cfg.airborne_forward_m*math.sin(h),
                                      p['north']+self.cfg.airborne_forward_m*math.cos(h),
                                      p['altitude']),
                    heading_deg=p['heading_deg'], source_pose=dict(p))

    def choose_start(self, mode, override_start=None):
        if override_start is not None:
            return self.air_start(override_start)
        return self.ground_start() if mode == 'ground' else self.air_start()

    def bombing_endpoint(self, start, target):
        center=(target['east'],target['north'])
        rows=[]
        for deg in range(0,360,int(self.cfg.bomb_heading_step_deg)):
            dx,dy=dir_from_bearing(deg); values=[]
            try:
                for d in range(0,int(self.cfg.bomb_scan_radius_m)+1,100):
                    values.append(self.surface(center[0]-dx*d,center[1]-dy*d))
            except RuntimeError:
                continue
            if values:rows.append((max(values),float(deg)))
        if not rows:raise RuntimeError('no complete terrain rays in 5km target disc')
        zmin=min(x[0] for x in rows)
        acceptable=[x for x in rows if x[0]<=zmin+self.cfg.bomb_heading_slack_m]
        wanted=bearing(start[:2],center)
        zline,heading=min(acceptable,key=lambda x:abs(math.remainder(math.radians(x[1]-wanted),2*math.pi)))
        h=math.radians(heading);dx,dy=math.sin(h),math.cos(h)
        L=self.cfg.bomb_scan_radius_m
        entry=(center[0]-dx*L,center[1]-dy*L)
        # 5 x 4 km rectangle aligned with the selected bomb heading.
        ux,uy=dx,dy; vx,vy=dy,-dx
        zbox=-math.inf
        try:
            for along in range(-2500,2501,100):
                for cross in range(-2000,2001,100):
                    zbox=max(zbox,self.surface(center[0]+along*ux+cross*vx,
                                               center[1]+along*uy+cross*vy))
        except RuntimeError as exc:
            raise RuntimeError('5x4km target altitude square has missing terrain') from exc
        return dict(kind='bombing',entry=entry,target=center,heading_deg=heading,
                    level_length_m=L,
                    altitude=zbox+self.cfg.bomb_altitude_extra_m,
                    bearing_choices=[dict(heading_deg=x[1],max_height=x[0]) for x in rows],
                    square_max=zbox)

    def _glide_margin(self, entry, touchdown, elevation):
        length=dist(entry,touchdown)
        h=math.radians(self.cfg.glide_deg)
        margins=[]
        for p in self.line_samples((entry[0],entry[1],elevation+length*math.tan(h)),
                                   (touchdown[0],touchdown[1],elevation),100):
            margins.append(p[2]-self.surface(p[0],p[1]))
        return min(margins)

    def landing_endpoint(self,start):
        candidates=[]
        for af in self.sc['airfields']:
            base=math.radians(af['heading_deg']);u=(math.sin(base),math.cos(base))
            # The closer runway threshold is the default landing direction.
            ends=[((af['center'][0]-u[0]*af['length']/2,af['center'][1]-u[1]*af['length']/2),af['heading_deg']),
                  ((af['center'][0]+u[0]*af['length']/2,af['center'][1]+u[1]*af['length']/2),norm_deg(af['heading_deg']+180))]
            threshold,heading=min(ends,key=lambda q:dist(start,q[0]))
            dx,dy=dir_from_bearing(heading)
            touchdown=(threshold[0]+dx*self.cfg.landing_offset_m,
                       threshold[1]+dy*self.cfg.landing_offset_m)
            runway_start=threshold
            base_len=max(self.cfg.landing_min_final_m,self.cfg.landing_reference_final_m+self.cfg.landing_offset_m)
            bestline=None
            for extension in range(0,20001,2000):
                length=base_len+extension
                alternatives=[]
                for offset in range(-30,31,int(self.cfg.approach_scan_step_deg)):
                    hd=norm_deg(heading+offset);sx,sy=dir_from_bearing(hd)
                    fan_entry=(touchdown[0]-sx*length,touchdown[1]-sy*length)
                    margins=[]
                    try:
                        for d in range(0,int(length)+1,100):
                            e=fan_entry[0]+sx*d;n=fan_entry[1]+sy*d;remain=length-d
                            z=af['elevation']+remain*math.tan(math.radians(self.cfg.glide_deg))
                            required=self.cfg.clearance_m*min(1.0,remain/500.0)
                            margins.append(z-self.surface(e,n)-required)
                    except RuntimeError:
                        continue
                    if margins:alternatives.append((min(margins),offset,fan_entry,length))
                if alternatives:
                    margin,offset,fan_entry,path_length=max(alternatives)
                    if margin>=0:
                        bestline=(fan_entry,touchdown,path_length,margin,float(offset));break
            if bestline:
                entry,touchdown,length,margin,offset=bestline
                candidates.append(dict(kind='landing',airfield=af,reverse=heading!=af['heading_deg'],
                    heading_deg=heading,threshold=threshold,touchdown=touchdown,entry=entry,
                    final_distance=length,margin=margin,scan_offset_deg=offset,
                    touchdown_offset_m=self.cfg.landing_offset_m,
                    score=dist(start,entry)+length))
        if not candidates:raise RuntimeError('no terrain-clear landing/glide endpoint')
        return min(candidates,key=lambda q:q['score'])

    def initial_turn(self,start,target,heading):
        radius=self.cfg.corner_radius_m
        for retry in (0.0,2000.0):
            origin=(start[0]+retry*math.sin(heading),start[1]+retry*math.cos(heading),start[2])
            for sign,name in ((1,'右转'),(-1,'左转')):
                # Find the first arc end whose target lies in the forward hemisphere.
                for deg in range(5,361,5):
                    turn=sign*math.radians(deg);hh=heading+turn
                    right=(math.cos(heading),-math.sin(heading))
                    center=(origin[0]+sign*radius*right[0],origin[1]+sign*radius*right[1])
                    right2=(math.cos(hh),-math.sin(hh))
                    e=center[0]-sign*radius*right2[0];n=center[1]-sign*radius*right2[1]
                    endpoint=(e,n,origin[2]);bearing_to=math.atan2(target[0]-e,target[1]-n)
                    if abs(math.remainder(bearing_to-hh,2*math.pi))>math.pi/2:continue
                    count=max(2,math.ceil(deg/5));points=[];safe=True
                    for j in range(count+1):
                        a=turn*j/count;hhj=heading+a
                        rj=(math.cos(hhj),-math.sin(hhj))
                        ex=center[0]-sign*radius*rj[0];ny=center[1]-sign*radius*rj[1]
                        along=retry+radius*abs(a)
                        z=origin[2]+along*math.tan(math.radians(self.cfg.climb_deg))
                        try:terrain=self.surface(ex,ny)
                        except RuntimeError:safe=False;break
                        if terrain>z-self.cfg.clearance_m:safe=False;break
                        points.append((ex,ny,z))
                    if safe:return points,dict(retry_straight_m=retry,direction=name,
                                               radius_m=radius,sweep_deg=deg)
        return None,None

    def recursive_corridor(self,start,end,heading,depth=0):
        if self._segment_clear(start,end):return [start,end],[]
        if depth>=self.cfg.recursive_max_depth:raise RuntimeError('起飞递归失败')
        choices=[];half=self.cfg.recursive_span_deg
        angles=[0] if depth==0 else list(range(-int(half),int(half)+1,int(self.cfg.recursive_angle_deg)))
        for offset in angles:
            h=heading+math.radians(offset);dx,dy=math.sin(h),math.cos(h)
            remaining=dist(start,end)
            if remaining<=self.cfg.recursive_step_m:
                p=end
                action_h=math.atan2(end[0]-start[0],end[1]-start[1])
                offset=math.degrees(math.remainder(action_h-heading,2*math.pi))
            else:
                e=start[0]+self.cfg.recursive_step_m*dx;n=start[1]+self.cfg.recursive_step_m*dy
                p=(e,n,0)
                action_h=h
            e,n=p[:2]
            if remaining>self.cfg.recursive_step_m:
                z=max(start[2]+self.cfg.recursive_step_m*math.tan(math.radians(self.cfg.climb_deg)),
                      self.surface(e,n)+self.cfg.clearance_m)
                if z>start[2]+self.cfg.recursive_step_m*math.tan(math.radians(self.cfg.climb_deg))+1e-6:
                    continue
                point=(e,n,z)
            else:
                point=end
            if not self._segment_clear(start,point):continue
            score=(depth+1,dist(point,end),abs(offset))
            choices.append((score,point,action_h,offset))
        for _,point,h,offset in sorted(choices,key=lambda q:q[0]):
            try:
                tail,notes=self.recursive_corridor(point,end,h,depth+1)
                return [start]+tail,[dict(depth=depth+1,east=point[0],north=point[1],altitude=point[2],
                                          heading_deg=norm_deg(math.degrees(h)),relative_deg=offset)]+notes
            except RuntimeError as exc:
                self.reject_log.append(dict(depth=depth+1,heading_deg=norm_deg(math.degrees(h)),error=str(exc)))
        raise RuntimeError('起飞递归失败')

    def _segment_clear(self,a,b):
        d=dist(a,b);angle=math.degrees(math.atan2(b[2]-a[2],max(1e-6,d)))
        if angle < -self.cfg.descent_deg-1e-6 or angle > self.cfg.climb_deg+1e-6:return False
        try:return min(p[2]-self.surface(p[0],p[1]) for p in self._sample_segment(a,b,100))>=self.cfg.clearance_m
        except RuntimeError:return False

    def fillet_route(self, points):
        """Round polyline corners into variable-radius tangent arcs.

        The requested 2 km is an upper bound, not a command to force a 2 km
        circle at each corner. Radius shrinks only when adjacent 2 km legs
        cannot fit a full 2 km fillet. Altitude is assigned after geometry.
        """
        if len(points)<3:return points
        out=[points[0]]
        for i in range(1,len(points)-1):
            a,b,c=points[i-1],points[i],points[i+1]
            v1=(b[0]-a[0],b[1]-a[1]);v2=(c[0]-b[0],c[1]-b[1])
            l1=math.hypot(*v1);l2=math.hypot(*v2)
            if l1<1 or l2<1:continue
            u=(v1[0]/l1,v1[1]/l1);v=(v2[0]/l2,v2[1]/l2)
            cross=u[0]*v[1]-u[1]*v[0];dot=max(-1,min(1,u[0]*v[0]+u[1]*v[1]))
            angle=math.atan2(cross,dot)
            if abs(angle)<math.radians(3):out.append(b);continue
            # Tangent offset is R*tan(|turn|/2). Keep room for adjacent corners.
            max_tangent=.42*min(l1,l2)
            radius=min(self.cfg.corner_radius_m,max_tangent/max(1e-8,math.tan(abs(angle)/2)))
            if radius<150:out.append(b);continue
            tangent=radius*math.tan(abs(angle)/2)
            p0=(b[0]-u[0]*tangent,b[1]-u[1]*tangent)
            p1=(b[0]+v[0]*tangent,b[1]+v[1]*tangent)
            sign=1 if angle>0 else -1
            normal=(-u[1]*sign,u[0]*sign)
            center=(p0[0]+normal[0]*radius,p0[1]+normal[1]*radius)
            a0=math.atan2(p0[1]-center[1],p0[0]-center[0])
            arc_len=abs(angle)*radius;n=max(2,math.ceil(arc_len/100))
            arc=[]
            for j in range(n+1):
                aa=a0+angle*j/n
                arc.append((center[0]+radius*math.cos(aa),center[1]+radius*math.sin(aa),b[2]))
            # Check the full arc against terrain at the conservative maximum
            # altitude available at this corner, not after interpolation.
            safe=True
            for k,p in enumerate(arc):
                f=k/max(1,n);z=p0[2] if False else b[2]
                try:terr=self.surface(p[0],p[1])
                except RuntimeError:safe=False;break
                if z-terr<self.cfg.clearance_m:safe=False;break
            if not safe:raise RuntimeError('递归路径转弯弧线净空不足')
            out.extend(arc[:-1])
        out.append(points[-1])
        return out

    def _sample_segment(self,a,b,step):
        n=max(1,math.ceil(dist(a,b)/step))
        return [(a[0]+(b[0]-a[0])*i/n,a[1]+(b[1]-a[1])*i/n,a[2]+(b[2]-a[2])*i/n) for i in range(n+1)]

    def smooth_profile(self,points,start_alt,end_alt):
        # Use ~2 km knots, also retaining turn endpoints, then solve a minimum-
        # altitude LP with terrain floors and asymmetric climb/descent slopes.
        # First uniformly resample every geometric piece at ≤100 m; otherwise
        # PathPilot's local index window can mistake a long gap for route end.
        dense=[points[0]]
        for a,b in zip(points,points[1:]):
            n=max(1,math.ceil(dist(a,b)/100))
            for j in range(1,n+1):dense.append(interpolate(a,b,j/n))
        raw=[dense[0]];lengths=[0.0];total=0.0;next_station=self.cfg.profile_step_m
        for a,b in zip(dense,dense[1:]):
            d=dist(a,b);n=max(1,math.ceil(d/100))
            for j in range(1,n+1):
                f=j/n;p=interpolate(a,b,f);total+=d/n
                if total+1e-6>=next_station or j==n:
                    p=(p[0],p[1],p[2]);raw.append(p);lengths.append(total)
                    while next_station<=total+1e-6:next_station+=self.cfg.profile_step_m
        raw[-1]=points[-1]
        m=len(raw)
        floors=[self.surface(p[0],p[1])+self.cfg.clearance_m for p in raw]
        # Terrain-required altitude envelope, propagated both forward and back
        # so a downstream ridge is visible before approaching it.
        for i in range(m-1):
            for j in range(i,m):
                ds=lengths[j]-lengths[i]
                floors[i]=max(floors[i],floors[j]-ds*math.tan(math.radians(self.cfg.climb_deg)))
        for i in range(1,m):
            ds=lengths[i]-lengths[i-1]
            floors[i]=max(floors[i],floors[i-1]-ds*math.tan(math.radians(self.cfg.descent_deg)))
        bounds=[(floors[i],None) for i in range(m)];bounds[0]=(start_alt,start_alt);bounds[-1]=(end_alt,end_alt)
        A=[];bub=[]
        for i in range(m-1):
            ds=max(1.0,lengths[i+1]-lengths[i]);up=ds*math.tan(math.radians(self.cfg.climb_deg));down=ds*math.tan(math.radians(self.cfg.descent_deg))
            A.extend(([{i:-1,i+1:1},{i:1,i+1:-1}]));bub.extend((up,down))
        from scipy.sparse import lil_matrix
        mat=lil_matrix((len(A),m))
        for r,row in enumerate(A):
            for c,v in row.items():mat[r,c]=v
        # Add absolute second-difference epigraphs to discourage saw-tooth
        # altitude paths while still minimizing altitude/energy.
        mu=max(0,m-2);A2=lil_matrix((len(A)+2*mu,m+mu));b2=list(bub)
        A2[:len(A),:m]=mat.tocsr()
        for i in range(mu):
            r=len(A)+2*i
            A2[r,i]=1;A2[r,i+1]=-2;A2[r,i+2]=1;A2[r,m+i]=-1
            A2[r+1,i]=-1;A2[r+1,i+1]=2;A2[r+1,i+2]=-1;A2[r+1,m+i]=-1
            b2.extend((0,0))
        objective=[1.0]*m+[self.cfg.profile_smooth_weight]*mu
        result=linprog(objective,A_ub=A2.tocsr(),b_ub=b2,
                       bounds=bounds+[(0,None)]*mu,method='highs')
        if not result.success:raise RuntimeError('height profile infeasible with ±10/+8deg and 100m clearance')
        out=[]
        heights=result.x[:m]
        for a,b,ha,hb,s0,s1 in zip(raw,raw[1:],heights,heights[1:],lengths,lengths[1:]):
            d=max(1e-9,s1-s0);n=max(1,math.ceil(d/100))
            for j in range(n):
                f=j/n;e=a[0]+(b[0]-a[0])*f;nn=a[1]+(b[1]-a[1])*f;z=ha+(hb-ha)*f
                out.append((e,nn,z,s0+d*f))
        out.append((raw[-1][0],raw[-1][1],float(heights[-1]),lengths[-1]))
        if len(out)>2 and out[1][0]==out[0][0] and out[1][1]==out[0][1]:out.pop(1)
        return out

    def plan(self,mode='ground',override_start=None,kind='bombing',target=None,removed=()):
        self.reject_log=[]
        start_info=self.choose_start(mode,override_start);start=tuple(start_info['pose']);start_h=math.radians(start_info['heading_deg'])
        selected=None;target_rejects=[]
        if kind=='bombing':
            targets=[t for t in self.sc['targets'] if t['name'] not in set(removed)]
            if target is not None:targets=[t for t in targets if t['name']==target]
            targets.sort(key=lambda t:dist(start,(t['east'],t['north'])))
            for t in targets:
                try:selected=(t,self.bombing_endpoint(start,t));break
                except RuntimeError as exc:target_rejects.append(dict(name=t['name'],error=str(exc)))
            if selected is None:raise RuntimeError('no feasible bombing endpoint: '+str(target_rejects))
            tgt,end=selected;endpoint=(end['entry'][0],end['entry'][1],end['altitude'])
        else:
            tgt=None;end=self.landing_endpoint(start)
            endpoint=(end['entry'][0],end['entry'][1],end['airfield']['elevation']+
                      dist(end['entry'],end['touchdown'])*math.tan(math.radians(self.cfg.glide_deg)))
        points=[];notes=[];turn=None
        actual_start=None;roll_len=0;gs=None;af=None;dx=dy=0
        if start_info['mode']=='ground':
            af=start_info['runway'];gs=self.sc['ground_start'];h=math.radians(af['heading_deg']);dx,dy=math.sin(h),math.cos(h)
            # Ground reference begins at threshold, with points along the runway.
            roll_len=af['length'];count=max(1,math.ceil(roll_len/100))
            for j in range(count+1):
                f=j/count;e=gs['east']+dx*roll_len*f;n=gs['north']+dy*roll_len*f
                points.append((e,n,af['elevation']))
            # connect runway end to the exact +200m takeoff waypoint in 3-D.
            start=(points[-1][0],points[-1][1],af['elevation']+self.cfg.takeoff_height_m)
            points.append(start)
            actual_start=(gs['east'],gs['north'],af['elevation'])
            wp=dict(name='RWY-END+200m',east=start[0],north=start[1],altitude=start[2],
                    heading_deg=af['heading_deg'],s=roll_len+100)
        else:
            # Simulator starts at actual current pose; the chosen planning start is +500m.
            pose=start_info['source_pose'];actual=(pose['east'],pose['north'],pose['altitude'])
            points=[actual,start]
            start=points[-1]
            wp=None
        # Retain the runway/actual-pose prefix, but build a separate corridor
        # whose geometry is later filleted before assigning the height profile.
        prefix_points=points[:]
        route_points=[points[-1]]
        delta=math.remainder(math.radians(bearing(route_points[-1],endpoint))-start_h,2*math.pi)
        if abs(delta)>math.pi/2:
            turn_points,turn=self.initial_turn(route_points[-1],endpoint,start_h)
            if turn_points is None:raise RuntimeError('起飞递归失败：2km右/左转及2km前推均被地形阻挡')
            route_points.extend(turn_points[1:]);start=turn_points[-1]
            start_h=math.radians(bearing(turn_points[-2],turn_points[-1])) if len(turn_points)>1 else start_h
        corridor,corridor_notes=self.recursive_corridor(route_points[-1],endpoint,start_h)
        route_points.extend(corridor[1:]);notes+=corridor_notes
        route_points=self.fillet_route(route_points)
        profile_start_alt=prefix_points[-1][2]
        route_profile=self.smooth_profile(route_points,profile_start_alt,endpoint[2])
        route_nodes=[];s_offset=0.0;prior_xy=None
        for i,(e,n,z,local_s) in enumerate(route_profile):
            if prior_xy is not None:s_offset+=dist(prior_xy,(e,n))
            terr=self.surface(e,n);idx=len(route_nodes)
            if i<len(route_profile)-1:hdg=math.atan2(route_profile[i+1][1]-n,route_profile[i+1][0]-e)
            elif i:hdg=math.atan2(n-route_profile[i-1][1],e-route_profile[i-1][0])
            else:hdg=0
            route_nodes.append(dict(east=e,north=n,altitude=z,bearing_deg=azimuth(math.degrees(math.pi/2-hdg)),heading_std=hdg,s=s_offset,
                                    kappa=0,tag='enroute',terrain=terr,clearance=z-terr,speed_kmh=self.cfg.speed_limit_kmh,
                                    throttle=self.cfg.throttle_pct))
            prior_xy=(e,n)
        if start_info['mode']=='ground':
            prefix=[];r_n=max(1,math.ceil(roll_len/100))
            for i in range(r_n):
                f=i/r_n;prefix.append(dict(east=gs['east']+dx*roll_len*f,north=gs['north']+dy*roll_len*f,
                    altitude=af['elevation'],bearing_deg=af['heading_deg'],heading_std=bearing_deg_to_std(af['heading_deg']),
                    s=roll_len*f,kappa=0,tag='takeoff',terrain=af['elevation'],clearance=0,
                    speed_kmh=0 if i==0 else 238*f,throttle=96,ias_envelope=self.cfg.speed_limit_kmh))
            route_nodes=prefix+route_nodes
            cumulative=0.0
            for i,p in enumerate(route_nodes):
                if i:cumulative+=dist((route_nodes[i-1]['east'],route_nodes[i-1]['north']),(p['east'],p['north']))
                p['s']=cumulative
            wp['s']=roll_len
        else:
            actual=(pose['east'],pose['north'],pose['altitude'])
            lead=self.line_samples(actual,prefix_points[-1],100)
            for p in route_nodes:p['s']+=self.cfg.airborne_forward_m
            prefix=[]
            for e,n,z in lead[:-1]:
                terr=self.surface(e,n)
                if z-terr<self.cfg.clearance_m:raise RuntimeError('前推500米净空不足')
                prefix.append(dict(east=e,north=n,altitude=z,s=dist(actual,(e,n)),tag='climb',
                    bearing_deg=pose['heading_deg'],heading_std=bearing_deg_to_std(pose['heading_deg']),
                    kappa=0,terrain=terr,clearance=z-terr,speed_kmh=pose['ias_kmh'],throttle=self.cfg.throttle_pct))
            route_nodes=prefix+route_nodes
        entry_s=route_nodes[-1]['s'];task_start=len(route_nodes);task_end=task_start-1
        if kind=='bombing':
            dx,dy=dir_from_bearing(end['heading_deg']);distance=end['level_length_m']
            num=max(1,math.ceil(distance/100))
            z=end['altitude']
            for i in range(1,num+1):
                f=i/num;e=end['entry'][0]+dx*distance*f;n=end['entry'][1]+dy*distance*f;terr=self.surface(e,n)
                if z-terr<self.cfg.clearance_m:raise RuntimeError('轰炸平飞段高度+100m仍净空不足')
                s=entry_s+distance*f
                route_nodes.append(dict(east=e,north=n,altitude=z,bearing_deg=end['heading_deg'],
                    heading_std=bearing_deg_to_std(end['heading_deg']),s=s,kappa=0,tag='bomb_run',terrain=terr,
                    clearance=z-terr,speed_kmh=self.cfg.bomb_level_limit_kmh,throttle=self.cfg.throttle_pct))
            task_end=len(route_nodes)-1;target_s=route_nodes[-1]['s'];route_origin=(tgt['east'],tgt['north'],z)
        else:
            target_s=entry_s;route_origin=route_nodes[-1]
        # Dynamic route always continues to the landing endpoint found above;
        # for bombing, the terminal of the search is the attack-entry; return
        # start is the target, then recurse to the scanned glide-entry.
        target_for_return=route_origin if kind=='bombing' else route_nodes[-1]
        landing=end if kind=='landing' else self.landing_endpoint(target_for_return[:2])
        landing_entry_z=landing['airfield']['elevation']+dist(landing['entry'],landing['touchdown'])*math.tan(math.radians(self.cfg.glide_deg))
        landing_entry=(landing['entry'][0],landing['entry'][1],landing_entry_z)
        return_start_heading=(math.radians(end['heading_deg']) if kind=='bombing' else start_h)
        # The raw return corridor may be a single direct segment.  A direct
        # segment ignores the arriving bomb-run heading and creates a sharp
        # >100 deg corner exactly at the target.  First make a terrain-safe
        # climbing turn from the bomb-run exit heading toward the landing
        # entry, then recurse from the turn exit.  This is the same right/left
        # 2 km-radius search used at the start of the outbound route.
        landing_bearing=math.atan2(landing_entry[0]-target_for_return[0],
                                   landing_entry[1]-target_for_return[1])
        delta_return=abs(math.remainder(landing_bearing-return_start_heading,2*math.pi))
        ret_turn_points=None
        if delta_return>math.radians(20.0):
            ret_turn_points,turn_info=self.initial_turn(target_for_return,landing_entry,return_start_heading)
            if ret_turn_points is None:
                raise RuntimeError('返场转向失败：目标航向右侧/左侧2km弧线及前推2km均不净空')
            ret_start=ret_turn_points[-1]
            ret_start_h=math.atan2(ret_start[0]-ret_turn_points[-2][0],
                                   ret_start[1]-ret_turn_points[-2][1])
            ret_tail,ret_notes=self.recursive_corridor(ret_start,landing_entry,ret_start_h)
            ret=ret_turn_points+ret_tail[1:]
        else:
            ret,ret_notes=self.recursive_corridor(target_for_return,landing_entry,return_start_heading)
        # The return corridor starts at the bomb-run exit heading, but its
        # recursive fan can turn up to 90 deg per 2 km point.  Without the
        # same tangent-arc filleting used outbound, the profile's first point
        # after the target can jump ~120 deg within 100 m; PathPilot then
        # cannot acquire the next point and flies off-map.  Fillet every
        # return corner before assigning heights, and keep the exact target
        # and landing-entry endpoints.
        ret_filled=self.fillet_route(ret)
        return_profile=self.smooth_profile(ret_filled,target_for_return[2],landing_entry_z)
        return_offset=route_nodes[-1]['s'];return_nodes=[]
        for e,n,z,ss in return_profile:
            terr=self.surface(e,n);p_heading=0
            return_nodes.append(dict(east=e,north=n,altitude=z,bearing_deg=p_heading,heading_std=0,
                s=return_offset+ss,kappa=0,tag='return',terrain=terr,clearance=z-terr,
                speed_kmh=self.cfg.speed_limit_kmh,throttle=self.cfg.throttle_pct))
        route_nodes.extend(return_nodes[1:]);prep_s=route_nodes[-1]['s'];touch=landing['touchdown'];dx,dy=dir_from_bearing(landing['heading_deg'])
        total=dist(landing_entry[:2],touch)
        final_start_s=max(prep_s,prep_s+max(0,total-2000))
        for i in range(1,math.ceil(total/100)+1):
            f=min(1,i*100/total);e=landing_entry[0]+(touch[0]-landing_entry[0])*f;n=landing_entry[1]+(touch[1]-landing_entry[1])*f
            z=landing['airfield']['elevation']+(1-f)*(total*math.tan(math.radians(self.cfg.glide_deg)))
            terr=self.surface(e,n)
            if z-terr < 0:raise RuntimeError('glide path intersects terrain')
            route_nodes.append(dict(east=e,north=n,altitude=z,bearing_deg=landing['heading_deg'],
                heading_std=bearing_deg_to_std(landing['heading_deg']),s=prep_s+total*f,kappa=0,
                tag='final' if prep_s+total*f>=final_start_s else 'prep',terrain=terr,clearance=z-terr,
                speed_kmh=260,throttle=96))
        landmarks=dict(s_takeoff=roll_len if start_info['mode']=='ground' else 0.0,
                       s_entry=entry_s,s_target=target_s,s_prep_arrival=prep_s,s_prep_straight=prep_s,
                       s_final_fix=final_start_s,s_threshold=prep_s+max(0,total-landing['touchdown_offset_m']),s_aim=prep_s+total)
        ld=dict(airfield=landing['airfield']['name'],reverse=landing['reverse'],heading_deg=landing['heading_deg'],
                threshold=list(landing['threshold']),prep_start=list(landing['entry']),final_fix=list(landing['entry']),
                aim=list(landing['touchdown']),touchdown_offset_m=landing['touchdown_offset_m'],
                prep_altitude=landing_entry_z,min_terrain_margin=landing['margin'],airfield_elevation=landing['airfield']['elevation'])
        cfg=asdict(PlanConfig(speed_limit_kmh=self.cfg.speed_limit_kmh,cruise_throttle=self.cfg.throttle_pct,
                             glide_angle_deg=self.cfg.glide_deg,final_distance=self.cfg.landing_reference_final_m,
                             prep_distance=0,turn_radius=self.cfg.corner_radius_m,max_energy_turns=0,
                             takeoff_waypoint_agl_m=self.cfg.takeoff_height_m))
        entry_station=landmarks['s_entry'];target_station=landmarks['s_target']
        for i,p in enumerate(route_nodes):
            station=p['s']
            if 0<i<len(route_nodes)-1 and p['tag'] in ('enroute','return'):
                a,b=route_nodes[i-1],route_nodes[i+1]
                ae,an=p['east']-a['east'],p['north']-a['north']
                be,bn=b['east']-p['east'],b['north']-p['north']
                d1,d2=math.hypot(ae,an),math.hypot(be,bn)
                if min(d1,d2)>1:
                    dh=math.atan2(ae*bn-an*be,ae*be+an*bn)
                    p['bearing_deg']=norm_deg(math.degrees(math.atan2(be,bn)))
                    p['heading_std']=bearing_deg_to_std(p['bearing_deg'])
                    p['kappa']=dh/((d1+d2)/2)
            if p['tag'] in ('prep','final'):
                p['throttle']=35
            if station<entry_station:
                p['ias_envelope']=self.cfg.speed_limit_kmh
            elif station<=target_station:
                p['ias_envelope']=self.cfg.bomb_level_limit_kmh
            else:
                p['ias_envelope']=self.cfg.speed_limit_kmh
        # First energy/deceleration pass for the return leg: the 5 km final
        # approach alone cannot shed cruise energy.  Start reducing throttle
        # on the last 14 km of the return leg and command approach speed from
        # there.  This is deliberately conservative and is the hook where the
        # potential/kinetic energy calculation will choose the actual start.
        decel_start_s=max(0.0, prep_s-14000.0)
        for p in route_nodes:
            if p['tag']=='return' and p['s']>=decel_start_s:
                p['throttle']=0.0
                p['speed_kmh']=max(260.0,self.cfg.bomb_level_limit_kmh*0+260.0)
        for p in route_nodes:p.setdefault('ias_envelope',self.cfg.speed_limit_kmh)
        return dict(title=self.sc['title'],scenario=self.sc['level'],mode=start_info['mode'],random_seed=self.cfg.seed,
                    flight_only=True,speed_policy=dict(route_cap_kmh=self.cfg.speed_limit_kmh,
                        level_cap_kmh=self.cfg.bomb_level_limit_kmh,transition_s=max(0,entry_station-5000)),
                    config=cfg,start=start_info.get('source_pose',start_info.get('pose')),start_in_air=start_info['mode']=='air',
                    takeoff_waypoint=wp,target=tgt,bomb_entry=dict(east=end['entry'][0],north=end['entry'][1]) if kind=='bombing' else None,
                    bomb_target=tgt,bomb_run_length=self.cfg.bomb_scan_radius_m if kind=='bombing' else 0,
                    landing=ld,landmarks=landmarks,energy_turns=0,energy=dict(prep_speed_kmh=260),warnings=[],
                     path_length_m=route_nodes[-1]['s'],points=route_nodes,route_algorithm='用户递归射线/区域端点')
