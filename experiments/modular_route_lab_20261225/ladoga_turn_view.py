import json,math
from pathlib import Path
here=Path(__file__).resolve().parent
out=here/'out/chain_sim/ladoga_turn'
views=[]
for i in (4,3,1,2):
 def load(k):return json.loads((out/f'{i}-{k}.json').read_text(encoding='utf8'))
 v=load('view');marks=load('marks')['marks'];extra=load('extra');rows=load('trace')['trace']
 assert not v['drops'] and not any('drop' in e['event'] or 'bay' in e['event'] for e in v['events'])
 v.update(plan={k:a for k,a in extra['plan'].items() if len(a)>1},events={},id=i,fail=extra['fail'],contact=extra['contact'],margin=round(rows[-1].get('remaining',0)))
 def stamp(r):return [round(r['t'],2),r['east'],r['north'],r['height']]
 for k,m in marks.items():
  ref=v['plan']['D→E'][-1] if k=='E' else m[1:4]
  actual=min(rows,key=lambda r:abs(r['t']-m[0]));near=min((r for r in rows if abs(r['t']-m[0])<30),key=lambda r:math.dist(stamp(r)[1:3],ref[:2]))
  v['events'][k]=dict(ref=ref,actual=stamp(actual),near=stamp(near))
 v['points']=[stamp(r)+[round(r['agl'],1),round(r['ias'],1),r['phase'],0] for r in rows]
 v['end']=stamp(rows[-1]);v['outcome']=v['fail'] or '返航停稳';v['tc']=math.dist(v['plan']['C→D'][0][:2],marks['TO'][1:3]);v['turn']='未触发 · C 在前方'
 if '转出' in marks:
  arc=v['plan']['TO回转'];a,b=arc[0],arc[len(arc)//2];side='右' if b[0]>a[0] else '左';v['turn']=f'{side}转 · {marks["转出"][0]-marks["TO"][0]:.2f} 秒';v['minagl']=round(min(r['agl'] for r in rows if r['phase']=='TO回转'),1)
 print(i,v['turn'],v['outcome'],v['end'],v['margin']);views.append(v)
s=(here/'compare_view.html').read_text(encoding='utf8')
def section(a,b,t):
 global s
 i=s.index(a);j=s.index(b,i);s=s[:i]+t+s[j:]
section('<title>','</title>','<title>拉多加 · TO 回转验证')
section('<h1>','</h1>','<h1>拉多加　TO 回转验证')
section('<div id="sorties"','<div class="tools">','''<div id="sorties" class="tools"></div><div class="tools"><label style="color:#ffb4a1"><input id="old1" type="checkbox">旧试飞一</label><label style="color:#c7adff"><input id="old2" type="checkbox">旧试飞二</label><button id="turn">回转特写</button><button id="end">模拟终点</button></div>''')
section('<p>规划线按','<script id="payload"','''<p>四个历史坐标分别进行单点、无投放离线导航。金色虚线为规划，起飞用示意线；C→D 独立预生成，不代表已飞抵。转出为实际交接与理想切点的对照，G 后只显示模拟。红叉为规划中止。旧试飞为静态参考，不随时间轴播放。</p>''')
section(" $('summary').textContent="," $('key').innerHTML=", """ $('summary').textContent=`${d.outcome} · ${fmt(d.end[0])} · 无投放`;
 $('sorties').replaceChildren();all.forEach((v,i)=>{const el=document.createElement('button');el.textContent=`T${v.id} · ${v.turn} · ${v.outcome}`;el.classList.toggle('active',v===d);el.onclick=()=>{$('mission').value=i;choose()};$('sorties').append(el)});
 $('bc').disabled=!d.events.C;$('fg').disabled=!d.events.G;$('turn').disabled=!d.events['转出'];
 $('turn').onclick=()=>{focus('转出');const seg=d.plan['TO回转'];center=seg[0].map((x,k)=>(x+seg[Math.floor(seg.length/2)][k])/2);zoom=Math.max(d.bounds[2]-d.bounds[0],d.bounds[3]-d.bounds[1])/8200;seek(d.events.TO.actual[0]);queue()};
 $('end').onclick=()=>{seek(d.end[0]);center=d.end.slice(1);zoom=4;dx=dy=0;queue()};
 for(const k of ['old1','old2'])$(k).onchange=queue;
""")
section(' const order=', 'function draw(now)',""" $('segments').textContent='距 C '+(d.tc/1000).toFixed(2)+' km（从 TO 量起） · '+d.turn+(d.minagl?' · 回转最低 AGL '+d.minagl+' m':'')+(d.contact!=null?' · 接地下沉率 '+d.contact.toFixed(2)+' m/s · 停稳余量 '+d.margin+' m':'');focus(d.events['转出']?'转出':'TO');home();seek(d.events.TO.actual[0]);}
""")
s=s.replace(' const path=pts.map'," d.history.forEach((hist,j)=>{if($('old'+(j+1)).checked)line(hist.map(proj),j?'#c7adff':'#ffb4a1',1.6,[4,3])});const path=pts.map").replace('const colors={',"const colors={'TO回转':'#ff9148',").replace('　累计投放 ${q[7]}','　仅导航')
s=s.replace(' if(d.lock&&',""" if($('plan').checked&&!d.events.C){const [C,D]=d.plan['C→D'];points.push([proj(C),'入口 C',gold,'plan'],[proj(D),'D 未飞抵',gold,'plan'])}
 if($('sim').checked){const [x,y]=path.at(-1);if(d.fail){for(const k of [-1,1])line([[x-7,y-7*k],[x+7,y+7*k]],'#ff7969',3)}points.unshift([[x,y],d.fail?'中止':'停稳',d.fail?'#ff7969':'#78ffaf','seg'])}
 if(d.lock&&""")
(out/'拉多加-TO回转3D.html').write_text(s.replace('__DATA__',json.dumps(views,ensure_ascii=False,allow_nan=False,separators=(',',':'))),encoding='utf8')
