import json,math,subprocess
from denmark_air import OUT,rr
from pathlib import Path
views=[]
grid=rr.load_grid('air_denmark')
for i in range(3):
 for b in (0,1):
  d=json.loads((OUT/f'{i}-{b}.json').read_text(encoding='utf8'));p=d['points'];marks=d['marks'];ev={}
  if b:assert p[0]==views[-1]['points'][0] and marks['D'][1:4]==views[-1]['marks']['TO'][1:4]
  for key,v in marks.items():
   ref=d['plan']['D→E'][-1] if key=='E' else v[1:4];a=min(p,key=lambda q:abs(q[0]-v[0]));n=min((q for q in p if abs(q[0]-v[0])<30),key=lambda q:math.dist(ref[:2],q[1:3]));ev[key]=dict(ref=ref,actual=a[:4],near=n[:4])
  coords=[q[1:3] for q in p]+[q[:2] for seg in d['plan'].values() for q in seg]+[q for rw in d['runways'] for q in rw['endpoints']];xs,ys=zip(*coords);x,X=min(xs)-2500,max(xs)+2500;y,Y=min(ys)-2500,max(ys)+2500
  d['bounds']=[x,y,X,Y];d['terrain']=[[rr.terrain_elevation(grid,((x,y),(X,Y)),x+(X-x)*j/50,y+(Y-y)*k/50) for j in range(51)] for k in range(51)]
  d['events']=ev;d['duration']=p[-1][0];d['margin']=round(d['margin']) if d['margin'] else None
  print(d['label'],p[-1][0],d['reason'],'cruise AGL',[(k,min((q[4] for q in p if q[6]==k),default=None)) for k in ('AB','EF')], 'min D',math.dist(ev['D']['near'][1:3],ev['D']['ref'][:2]),'roll',d['margin'], 'stages',list(dict.fromkeys(q[6] for q in p)))
  views.append(d)
s=(rr.HERE/'compare_view.html').read_text(encoding='utf8')
def sub(a,b,text):
 global s
 i=s.index(a);j=s.index(b,i);s=s[:i]+text+s[j:]
sub('<title>','</title>','<title>丹麦 · 空中介入双分支')
sub('<h1>','</h1>','<h1>丹麦 · 空中介入双分支')
sub('<p>规划线按','<script id="payload"','''<p>三组历史遥测，六次无投放导航模拟。+秒数为相对架次启动时间。水平航迹向前 1 km，维持介入高度。虚拟 D 是返航交接点，不是任务目标。跑道长度为重建值；G 后仅画模拟线。灰紫线为另一分支的完整模拟，非同步位置。</p>''')
sub(" $('summary').textContent="," $('key').innerHTML=", """ $('summary').textContent=`${d.reason} · ${fmt(d.duration)} · 余 ${d.margin} m · 仅导航`;
 $('bc').disabled=!d.events.C;$('fg').disabled=!d.events.G;
 $('sorties').replaceChildren();all.forEach((v,i)=>{let el=document.createElement('button');el.textContent=v.label;el.classList.toggle('active',v===d);el.onclick=()=>{$('mission').value=i;choose()};$('sorties').append(el)});
""")
sub(' const order=', 'function draw(now)',""" $('segments').textContent=`介入航迹 ${d.track.toFixed(1)}° · ${d.rtb?'虚拟 D → 直接返航':'虚拟 TO → 继续任务'} · 接地下沉率 ${d.contact?.toFixed(2)??'—'} m/s`;focus(d.rtb?'D':'TO');home();seek(pts[0][0])}
""")
s=s.replace('TO → G　规划与模拟对照','丹麦 · 空中介入').replace(' const path=pts.map'," if($('other').checked)line(all[(+$('mission').value)^1].points.map(q=>proj(q.slice(1,4))),'#a39cce',1.7,[4,3]);const path=pts.map").replace('<div class="tools">','<div class="tools"><label style="color:#c2bce7"><input id="other" type="checkbox" checked>另一分支</label>',1).replace('window.onresize=queue;',"$('other').onchange=queue;window.onresize=queue;").replace("(k==='C'||k==='D'?", "(!d.rtb&&(k==='C'||k==='D')?").replace('　累计投放 ${q[7]}','　仅导航')
subprocess.run(['node','--check'],input=s.split('<script>')[-1].split('</script>')[0],text=True,encoding='utf8',check=True)
(OUT/'丹麦-空中接管3D.html').write_text(s.replace('__DATA__',json.dumps(views,ensure_ascii=False,allow_nan=False,separators=(',',':'))),encoding='utf8')
