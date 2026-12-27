import json
from pathlib import Path
HERE=Path(__file__).resolve().parent
out=HERE/'out'/'chain_sim'
views=[]
for i in range(1,6):
 v=json.loads((out/f'{i}-view.json').read_text(encoding='utf8'))
 info=json.loads((out/f'{i}-marks.json').read_text(encoding='utf8'));v.update(info)
 if v['fail']:v['reason']=v['fail']
 print(v['label'],v['reason'],v['duration'],v['drops'],v['impact'],v['points'][-1][:7],list(v['marks']))
 views.append(v)
html=(HERE/'recorded_replay_view.html').read_text(encoding='utf8').replace('模块航线','TO → G 全流程实验').replace('当前模块飞控','独立实验控制器').replace('高度在画面中有夸张','高度放大4倍。标记为规划点，按钮跳到实际交接帧；B 为入弯指令帧，G 为交给旧进近的时刻。未到达的点不显示').replace('<canvas id="scene"','<div id="jumps" class="tools"></div><canvas id="scene"')
html=html.replace("$('legend').replaceChildren", """$('jumps').replaceChildren(...Object.entries(d.marks).map(([key,q])=>{const el=document.createElement('button');el.textContent=key+' · '+fmt(q[0]);el.onclick=()=>{if(playing)toggle();t=q[0];$('time').value=t;queue()};return el}));$('legend').replaceChildren""")
html=html.replace('const target=project',"for(const [key,q] of Object.entries(d.marks)){mark(project(q[1],q[2],q[3]),key,'#ffe39f')} const target=project").replace('const colors={',"const colors={'TO':'#5bbef8','离场':'#94d1ff','AB':'#f8bd51','BC':'#f7907d','CD':'#ff72ac','DE':'#db86ff','EF':'#40ebae','FG':'#64b4ff',")
html=html.replace('__REPLAY_DATA__',json.dumps(views,ensure_ascii=False,allow_nan=False,separators=(',',':')).replace('<','\\u003c'))
(out/'TO-G-3D.html').write_text(html,encoding='utf8')
