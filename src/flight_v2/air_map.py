"""North-up schematic from current live chain geometry, not the old simulator preview."""
import math
from tools.compass.runway_heights import SHORT_RUNWAY_M


def draw_air_map(canvas, size, pilot):
    w,h=size
    s=pilot.previous
    side=min(340,round(h*.32),round(w*.28))
    if side<150:return
    left,top=w-side-20,h-side-36
    canvas.create_rectangle(left,top,left+side,top+side,fill='#102333',outline='#85c9dd',stipple='gray75')
    current=(s.east,s.north)
    trail=pilot.trail
    if not trail or math.dist(trail[-1],current)>60:trail.append(current)
    nodes=dict(pilot.route_nodes)
    lines=pilot.route_lines
    circles=[]
    strips=[]
    if not pilot.manual_mouse:
        marks=getattr(pilot,'markers',{})
        nodes.update((k,tuple(v[1:3])) for k,v in marks.items())
        if pilot.anchor is not None:
            nodes['D' if pilot.branch=='直接返航' and pilot.start_kind=='空中' else 'TO']=tuple(pilot.anchor)
        if pilot.bomb_target is not None:
            nodes['C']=tuple(pilot.C);nodes['D']=tuple(pilot.D)
        if pilot.stage=='离场' and pilot.candidate_a:nodes['A?']=pilot.candidate_a
        if 'A' in marks:nodes['B']=tuple(pilot.B)
        if 'E' in marks and hasattr(pilot,'F') and getattr(pilot,'bend',None) not in ('line','arc'):
            nodes['F']=tuple(pilot.F)
        if 'D' in marks and hasattr(pilot,'G'):nodes['G']=tuple(pilot.G)
        if pilot.stage=='平飞延伸':nodes['延伸终点']=tuple(pilot.ext_end)
        if pilot.stage=='TO回转':
            nodes['转出点']=tuple(pilot.pexit);circles.append((pilot.pc,2000))
        if pilot.stage=='减速圈':circles.append((pilot.center,4000))
        fields=[f for f in pilot.mission['airfields'] if math.dist(*f['endpoints'])>=SHORT_RUNWAY_M]
        if fields:strips.append(min(fields,key=lambda f:math.dist(current,f['center']))['endpoints'])
    points=[current,*nodes.values(),*trail,*[v for pair in strips for v in pair],*[v for seg in lines.values() for v in seg]]
    for (e,n),r in circles:points.extend([(e-r,n-r),(e+r,n+r)])
    enemies=getattr(pilot,'enemies',()) if not pilot.manual_mouse else ()
    outlines=[]
    if enemies:
        from .airport_routes import capsule_outline
        outlines=[capsule_outline(strip) for strip in enemies]
        for outline in outlines:points.extend(outline)
    east,north=zip(*points)
    mid_e=(max(east)+min(east))/2;mid_n=(max(north)+min(north))/2
    scale=(side-64)/max(3000,max(east)-min(east),max(north)-min(north))
    def screen(p):return left+side/2+(p[0]-mid_e)*scale,top+side/2+4-(p[1]-mid_n)*scale
    def path(points,**style):
        if len(points)>1:canvas.create_line(*(v for p in points for v in screen(p)),**style)
    for strip,outline in zip(enemies,outlines):
        path(outline,fill='#ff6259',width=2)
        path(strip,fill='#ff6259',width=3)
    for key,seg in lines.items():
        if key=='返航预计' and 'F' in nodes:continue
        if key in ('AB','CD','EF','FG') and all(k in nodes for k in key):continue
        if key=='减速圈' and pilot.stage=='减速圈':continue
        path(seg,fill='#bb92e9' if key=='减速圈' else '#ffce65',dash=(4,3),width=2)
    for pair in strips:path(pair,fill='#ffffff',width=4)
    for center,r in circles:
        x,y=screen(center);r*=scale
        canvas.create_oval(x-r,y-r,x+r,y+r,outline='#ce9aff',width=2)
    for a,b in [('A','B'),('C','D'),('E','F'),('F','G'),('延伸起点','延伸终点')]:
        if a=='E' and '绕行' in lines:continue
        if a in nodes and b in nodes:path([nodes[a],nodes[b]],fill='#ffce65',dash=(4,3),width=2)
    path(trail,fill='#5de4cf',width=2)
    labels=[]
    for k,p in nodes.items():
        x,y=screen(p);color='#ffce65' if k not in getattr(pilot,'markers',{}) else '#bde9ff'
        canvas.create_oval(x-3,y-3,x+3,y+3,fill=color,outline='#0c1825')
        for dy in (-9,9,-22,22):
            if any(abs(x-X)<24 and abs(y+dy-Y)<12 for X,Y in labels):continue
            labels.append((x,y+dy));canvas.create_text(x,y+dy,text=k,fill=color,font=('Microsoft YaHei',9,'bold'));break
    x,y=screen(current);a,b=math.sin(s.yaw),math.cos(s.yaw)
    canvas.create_polygon(x+10*a,y-10*b,x-6*a+6*b,y+6*b+6*a,x-3*a,y+3*b,x-6*a-6*b,y+6*b-6*a,fill='white',outline='#102333')
    canvas.create_text(left+9,top+12,text=f'北 ↑  {pilot.phase}  ·  IAS {s.ias:.0f}',anchor='w',fill='#ddf8ff')
    canvas.create_text(left+9,top+side-12,text=pilot.route_status or '青：航迹   黄：规划   紫：转弯圈',anchor='w',fill='#b7e6ed')
