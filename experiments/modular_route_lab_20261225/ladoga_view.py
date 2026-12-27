"""Build a self-contained navigation-only comparison with both log overlays."""
import json, math
from pathlib import Path
HERE=Path(__file__).resolve().parent
out=HERE/'out'/'chain_sim'/'ladoga_nav'
views=[]
for i in range(1,5):
    def read(k):return json.loads((out/f'{i}-{k}.json').read_text(encoding='utf8'))
    v=read('view');m=read('marks')['marks']['TO'];extra=read('extra');r=read('trace')['trace']
    assert extra['fail']=='离场束搜索无解' and not v['drops'] and not v['events'][-1].get('event','').startswith('drop')
    v['plan']={k:seg for k,seg in extra['plan'].items() if len(seg)>1}
    v['points']=[[round(q['t'],2),q['east'],q['north'],q['height'],round(q['agl'],1),round(q['ias'],1),q['phase'],0] for q in r]
    q=v['points'][-1];v['events']={'TO':dict(ref=m[1:4],actual=q[:4],near=None)}
    v.update(fail=extra['fail'],id=i,tc=math.dist(m[1:3],v['plan']['C→D'][0][:2]),td=math.dist(m[1:3],v['plan']['C→D'][1][:2]))
    views.append(v)
html=(HERE/'compare_view.html').read_text(encoding='utf8')
def replace(start,end,value):
    global html
    i=html.index(start);j=html.index(end,i);html=html[:i]+value+html[j:]
replace('<title>','</title>','<title>拉多加 · 四点导航复盘')
replace('<h1>','</h1>','<h1>拉多加　近距离导航验证')
replace('<div id="sorties"','<div class="tools">','''<div id="sorties" class="tools"></div>
<div class="tools"><label style="color:#fda594"><input type="checkbox" id="old1" checked>旧试飞 ① · 多次换点</label><label style="color:#c6b1ff"><input type="checkbox" id="old2" checked>旧试飞 ② · 返航停稳</label><label><input id="known" type="checkbox" checked>四个记录点</label></div>''')
replace('<button id="bc"','<button id="minus"','<button id="local">放大 TO 与入口</button>')
replace('<h3>航点对照','</aside>','''<h3>离场诊断</h3><div id="jump"></div><div id="info"></div><div id="detail"></div><p>黄色虚线是已生成的参考段，C→D 未执行。红色叉号是新模拟终点，不表示撞地。历史航迹不随新模拟时间轴变化。</p><p>拖动旋转 · Shift + 拖动平移 · 滚轮缩放 · 高度放大 4 倍。</p>''')
replace('<p>规划线按','<script id="payload"','''<p>按两份旧试飞日志中依次出现的四个坐标分别建立单点导航场景，不代表完整的同局目标列表。使用拉多加地图地形与记录跑道，关闭开舱与投放。四条新模拟都在 TO 处停止，未生成 A→B、B→C 或返航航迹。无解仅指本次有限搜索未找到可行分支。</p>\n''')
replace(" $('summary').textContent="," $('key').innerHTML=", """ $('summary').textContent='无投放 · '+d.fail+' · '+fmt(pts.at(-1)[0]);
 $('sorties').replaceChildren();all.forEach((v,i)=>{const el=document.createElement('button');el.textContent='T'+(i+1)+' · '+(v.td/1000).toFixed(2)+' km';el.classList.toggle('active',v===d);el.onclick=()=>{$('mission').value=i;choose()};$('sorties').append(el)});
 $('detail').innerHTML=`<h3 style="color:#ffaf9d">中止于 TO → A</h3><p>本次导航点 T${d.id}，距 TO ${(d.td/1000).toFixed(2)} km<br>入口 C 距 TO ${(d.tc/1000).toFixed(2)} km<br>TO 帧 IAS ${pts.at(-1)[5]} km/h</p>`;
""")
replace(' const order=', 'function draw(now)',""" $('segments').textContent='生成的规划段：S→TO、C→D（未衔接）';focus('TO');home();seek(pts.at(-1)[0]);}
""")
replace(' const path=pts.map',' if($(\'sim\').checked){let start=',""" const path=pts.map(q=>proj(q.slice(1,4))),labels=[];
 d.history.forEach((hist,j)=>{if($('old'+(j+1)).checked)line(hist.map(proj),j?'#c6b1ff':'#fda594',1.6,[4,3])});
""")
replace(" if(d.lock&&$('sim')",' let lo=0',""" if($('known').checked)d.known.forEach(([x,y],i)=>points.push([proj([x,y,67]),'T'+(i+1)+(i+1===d.id?' 当前':''),i+1===d.id?'#f8fc89':'#aac1d4','sim']));
 if($('plan').checked){const [C,D]=d.plan['C→D'];points.push([proj(C),'入口 C',gold,'plan'],[proj(D),'D · 未飞抵',gold,'plan']);}
 if($('sim').checked){const [x,y]=path.at(-1);for(const s of [-1,1])line([[x-8,y-s*8],[x+8,y+s*8]],'#ff6b62',3);points.unshift([[x,y],'中止','#ff8677','seg'])}
""")
replace("$('bc').onclick=",'function scale(f)',"""$('local').onclick=()=>{focus('TO');const C=d.plan['C→D'][0];center=d.events.TO.ref.map((v,i)=>(v+C[i])/2);zoom=Math.max(d.bounds[2]-d.bounds[0],d.bounds[3]-d.bounds[1])/Math.max(2600,d.tc*1.3);queue()};
for(let k of ['old1','old2','known'])$(k).onchange=queue;
""")
html=html.replace(' · 累计投放',' · 累计投放').replace('　累计投放 ${q[7]}','　仅导航')
(out/'拉多加-近距离导航3D.html').write_text(html.replace('__DATA__',json.dumps(views,ensure_ascii=False,allow_nan=False,separators=(',',':'))),encoding='utf8')
