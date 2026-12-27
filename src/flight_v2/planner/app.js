const $=id=>document.getElementById(id), chart=$('chart'),profile=$('profile')
const names={takeoff:'起飞',waypoint:'航点',bomb:'轰炸点',approach:'进近起点',land:'降落'}
const base=new Image(),relief=new Image()
let world,plan,route,revision,idx=1,dirty=false,mode='',drag,player,timer,notice,version=0,focus
let cx=0,cy=0,scale=1,W,H,flat=[]
let serviceBoot='',serviceBusy=false,pollTimer
const km=x=>(x/1000).toFixed(1)+' km'
function tell(t){$('msg').textContent=t;clearTimeout(notice);notice=setTimeout(()=>$('msg').textContent='',4300)}
async function api(action,body){
 const r=await fetch('/api/'+action,body?{method:'POST',headers:{'Content-Type':'application/json'},body:JSON.stringify(body)}:{})
 const d=await r.json();if(!r.ok){const e=Error(d.error||r.status);e.status=r.status;throw e}return d
}
function en([x,y]){const [[l,b],[r,t]]=world.bounds;return [l+x*(r-l),t-y*(t-b)]}
function xy([x,y]){const [[l,b],[r,t]]=world.bounds;return [(x-l)/(r-l),(t-y)/(t-b)]}
function screen([x,y]){return [W/2+(x-cx)*scale,H/2-(y-cy)*scale]}
function inverse(x,y){return [cx+(x-W/2)/scale,cy-(y-H/2)/scale]}
function ctx(el){const r=devicePixelRatio||1;el.width=el.clientWidth*r;el.height=el.clientHeight*r;const c=el.getContext('2d');c.scale(r,r);return c}
function fit(all=false){
 const pts=all?world.bounds:flat
 const [xs,ys]=[0,1].map(k=>pts.map(p=>p[k]))
 cx=(Math.min(...xs)+Math.max(...xs))/2;cy=(Math.min(...ys)+Math.max(...ys))/2
 scale=.78*Math.min(chart.clientWidth/(Math.max(...xs)-Math.min(...xs)||1),chart.clientHeight/(Math.max(...ys)-Math.min(...ys)||1))
 draw()
}
function path(c,pts,color,width){
 c.beginPath();pts.forEach(([x,y])=>c.lineTo(x,y));c.lineJoin='round';c.strokeStyle=color;c.lineWidth=width;c.stroke()
}
function draw(){
 if(!world||!route)return
 const c=ctx(chart);W=chart.clientWidth;H=chart.clientHeight
 const [l,b]=screen(world.bounds[0]),[r,t]=screen(world.bounds[1])
 for(const [img,a] of [[base,1],[relief,+$('mix').value/100]]){
  c.globalAlpha=a;if(img.naturalWidth)c.drawImage(img,l,t,r-l,b-t)
 }
 c.globalAlpha=1;c.fillStyle='#00152238';c.fillRect(0,0,W,H)
 const step=[100,250,500,1000,2000,5000,10000,20000,50000].find(x=>x*scale>65)||50000
 for(let i=Math.ceil(inverse(0,0)[0]/step)*step;i<inverse(W,0)[0];i+=step)path(c,[screen([i,cy-H/scale]),screen([i,cy+H/scale])],'#dcf4ff23',1)
 for(let j=Math.ceil(inverse(0,H)[1]/step)*step;j<inverse(0,0)[1];j+=step)path(c,[screen([cx-W/scale,j]),screen([cx+W/scale,j])],'#dcf4ff23',1)
 world.strips.forEach(s=>{path(c,s.map(p=>screen(en(p))),'#18375c',9);path(c,s.map(p=>screen(en(p))),'#85bcff',5)})
 world.targets.forEach(p=>{const [x,y]=screen(en(p));c.fillStyle='#ff755d';c.beginPath();c.moveTo(x,y-9);c.lineTo(x+8,y);c.lineTo(x,y+9);c.lineTo(x-8,y);c.closePath();c.fill();c.strokeStyle='#66251c';c.lineWidth=2;c.stroke()})
 route.segments.forEach((s,i)=>{
  const pts=s.path.map(screen),col=route.issues.some(a=>a.index===i&&a.block)?'#ff6e67':i===idx?'#ffdb79':'#5af3d9'
  path(c,pts,'#0c2532be',6);path(c,pts,col,i===idx?4:2.5)
  const k=Math.floor(pts.length/2),[x,y]=pts[k],next=pts[k+1]
  c.save();c.translate(x,y);c.rotate(Math.atan2(next[1]-y,next[0]-x));c.fillStyle=col;c.beginPath();c.moveTo(8,0);c.lineTo(-6,5);c.lineTo(-6,-5);c.fill();c.restore()
 })
 c.font='bold 12px sans-serif';c.textAlign='center';c.textBaseline='middle'
 route.segments.forEach((s,i)=>{
  const [x,y]=screen(s.path.at(-1))
  c.fillStyle='#112435';c.strokeStyle=i===idx?'#ffdb79':plan.points[i]?.kind==='bomb'?'#ff8868':'#6aeedc';c.lineWidth=2.5
  c.beginPath();c.arc(x,y,i===idx?14:11,0,7);c.fill();c.stroke();c.fillStyle='white';c.fillText(i+1,x,y)
 })
 if(player){const [x,y]=screen(en([player.x,player.y]));c.save();c.translate(x,y);c.rotate(Math.atan2(player.dy,player.dx));c.fillStyle='white';c.strokeStyle='#16456c';c.beginPath();c.moveTo(15,0);c.lineTo(-8,9);c.lineTo(-4,0);c.lineTo(-8,-9);c.closePath();c.fill();c.stroke();c.restore()}
 if(focus){const [x,y]=screen(focus);c.strokeStyle='#fff';c.beginPath();c.arc(x,y,6,0,7);c.stroke()}
 $('coord').textContent='网格 '+step+' m'
 const v=ctx(profile),w=profile.clientWidth,h=profile.clientHeight
 const max=Math.max(100,...flat.map(p=>Math.max(p[2],p[3]||0)))*1.1
 const min=Math.min(0,...flat.map(p=>Math.min(p[2],p[3]||0)))
 const map=(p,k)=>[p[4]/route.distance*w,h-4-(p[k]-min)/(max-min)*(h-14)]
 for(let i=1;i<4;i++)path(v,[[0,i*h/4],[w,i*h/4]],'#334657',1)
 path(v,flat.map(p=>map(p,3)),'#93a9bd',1);v.lineTo(w,h);v.lineTo(0,h);v.fillStyle='#395166';v.fill()
 path(v,flat.map(p=>map(p,2)),'#57ddca',2)
 if(route.segments[idx])path(v,route.segments[idx].path.map(p=>map(p,2)),'#ffdb79',3)
 if(focus){let x=map(focus,2)[0];path(v,[[x,0],[x,h]],'white',1)}
}
function field(parent,obj,k,label,choices,step=1){
 const l=document.createElement('label');l.textContent=label
 const el=document.createElement(choices?'select':'input')
 if(choices)for(const [v,t] of Object.entries(choices))el.add(new Option(t,v))
 else {el.type='number';el.step=step}
 el.value=obj[k]??({spacing:1000,multiplier:1,longitudinal:0}[k]??'')
 el.onchange=()=>{
  if(!choices||typeof obj[k]==='number')obj[k]=Number(el.value)
  else if(typeof obj[k]==='boolean')obj[k]=el.value==='true'
  else obj[k]=el.value
  if(k==='power')obj.value=el.value==='throttle'?(obj.kind==='land'?40:96):route.segments[idx]?.speed||300
  change();render()
 }
 l.append(el);$(parent).append(l)
}
function pick(i){idx=i;mode='';render();draw()}
function button(parent,label,fn,cls=''){
 const b=document.createElement('button');b.className=cls;b.textContent=label;b.onclick=fn;$(parent).append(b);return b
}
function render(){
 const pts=plan.points,n=pts[idx],free=['waypoint','bomb'].includes(n.kind)
 for(const k of ['list','actions','form','settings'])$(k).replaceChildren()
 pts.forEach((p,i)=>{
  const b=button('list','',()=>pick(i),'node'+(i===idx?' selected':''))
  b.innerHTML='<i>'+String(i+1).padStart(2,'0')+'</i>'+names[p.kind]+(p.kind==='bomb'?' ×'+Number(p.multiplier??1):'')+'<small>'+Number(p.value)+(p.power==='speed'?' km/h':' %')+'</small>'
 })
 $('version').textContent=dirty?'有未发布修改':pts.length+' 个节点'
 $('title').textContent=(idx+1)+' · '+names[n.kind]
 if(free){
  for(const [txt,k] of [['↑',-1],['↓',1]])if(idx+k>=1&&idx+k<pts.length-2)button('actions',txt,()=>{[pts[idx],pts[idx+k]]=[pts[idx+k],pts[idx]];pick(idx+k);change()})
  button('actions','删除',()=>{pts.splice(idx,1);pick(idx-1);change()})
  field('form',n,'kind','节点',{waypoint:'航点',bomb:'轰炸点'})
  if(n.kind==='bomb')field('form',n,'multiplier','轰炸当量',{1:'1 倍 · 按一次',2:'2 倍 · 连按两次'})
  field('form',n,'x','地图 X',null,.00001);field('form',n,'y','地图 Y',null,.00001)
  field('form',n,'mode','高度模式',{direct:'直线插值',msl:'固定海拔',agl:'贴地飞行'})
 }
 if(free||!idx)field('form',n,'height',n.mode==='agl'?'离地 m':'海拔 m')
 if(free){
  field('form',n,'lateral','横向随机 ±m');field('form',n,'vertical','垂直随机 ±m')
  field('form',n,'spacing','随机间距 m')
 }
 const airports=Object.fromEntries(world.strips.map((s,i)=>[i,'机场 '+(i+1)]))
 if(!idx||idx>=pts.length-2){
  field('form',plan,idx?'arrival':'departure','跑道',airports)
  field('form',plan,idx?'reverseArrival':'reverse','方向',{false:'起点 → 终点',true:'终点 → 起点'})
  if(idx){field('form',plan,'approachDistance','入口前 m');field('form',plan,'angle','下滑角 °',null,.05)}
 }
 if(n.kind==='land'){
  field('form',n,'lateral','落点左右 ±m',null,.5)
  field('form',n,'longitudinal','落点前后 ±m')
 }
 field('form',n,'power','动力',{speed:'固定表速',throttle:'固定油门'})
 field('form',n,'value',n.power==='speed'?'表速 km/h':'油门 %')
 for(const [k,l,s] of [['seed','随机种子'],['clearance','净空警戒 m'],['fuel','可用燃油 kg'],['burn','满油门 kg/s',.01],['reserve','保留油量 %'],['bayButton','弹舱 C1 键']])field('settings',plan,k,l,null,s)
 $('tip').textContent=mode?'点击地图放置'+names[mode]+' · Esc 取消':'拖动航点 · 滚轮缩放 · 红色菱形添加轰炸点'
}
function results(data){
 route=data;flat=route.segments.flatMap(s=>s.path);focus=null
 $('stats').textContent=km(route.distance)+'　约 '+Math.ceil(route.seconds/60)+' 分钟　估耗 '+Math.ceil(route.used)+' kg'
 $('checks').replaceChildren()
 if(data.landing){
  const {left,touchdown}=data.landing
  const side=Math.abs(left)<.05?'中线':(left>0?'左偏 ':'右偏 ')+Math.abs(left).toFixed(1)+' m'
  button('checks','接地参考 · 入口后 '+Math.round(touchdown)+' m · '+side,()=>pick(plan.points.length-1),'issue')
 }
 if(!route.issues.length)button('checks','✓ 未发现明显冲突',()=>{},'issue ok')
 for(const a of route.issues)button('checks',(a.index+1)+' · '+a.tag+'　'+a.message,()=>pick(a.index),'issue '+(a.block?'bad':'warn'))
 const p=document.createElement('p');p.textContent='高速转弯最大坡度 '+(plan.model==='il_28_china'?52:32)+'°，约每 30 m 采样。固定油门为巡航目标，必要时提前收油。航速及耗油量为估值。\n出发跑道中心地形 '+Math.round(flat[0][2])+' m。执行时同场起降按停机海拔校准。';$('checks').append(p)
 draw()
}
function change(){
 dirty=true;$('version').textContent='有未发布修改';const v=++version;clearTimeout(timer)
 timer=setTimeout(async()=>{try{const d=await api('check',{plan});if(v===version)results(d)}catch(e){if(v===version){$('checks').textContent='草稿无效，地图保留上一次预览。'+e.message;tell(e.message)}}},110)
}
async function load(initial=false,draft=false){
 const d=await api('route')
 if(draft){
  d.plan=structuredClone(world.draft)
  Object.assign(d,await api('check',{plan:d.plan}))
  idx=Math.max(0,d.plan.points.findIndex(n=>n.kind==='bomb'))
 }
 version++;revision=d.revision;dirty=draft;plan=d.plan;idx=Math.min(idx,plan.points.length-1)
 history.replaceState(null,'',draft?'/?draft':'/')
 results(d);render();if(initial)fit()
}
$('publish').onclick=async()=>{try{
 const d=await api('route',{revision,plan});version++;revision=d.revision;dirty=false;plan=d.plan;results(d);render()
 history.replaceState(null,'','/')
 tell(d.issues.some(a=>a.block)?'已保存，存在阻断问题，飞控不会采用':'航线已发布')
}catch(e){tell(e.message)}}
$('reload').onclick=()=>load();$('all').onclick=()=>fit(true);$('fit').onclick=()=>fit()
$('mix').oninput=draw
function addPoint(kind,pt){
 const i=Math.min(idx+1,plan.points.length-2)
 const [x,y]=pt
 plan.points.splice(i,0,{kind,x,y,mode:'direct',height:500,lateral:0,vertical:0,spacing:1000,power:'throttle',value:96})
 idx=i;mode='';change();render()
}
$('add').onclick=()=>{mode='waypoint';render()};$('bomb').onclick=()=>{mode='bomb';render()}
window.onkeydown=e=>{if(e.key==='Escape'){mode='';render()}}
chart.onpointerdown=e=>{
 const hit=p=>Math.hypot(p[0]-e.offsetX,p[1]-e.offsetY)<15
 const i=route.segments.findIndex(s=>hit(screen(s.path.at(-1))))
 const pt=world.targets.find(t=>hit(screen(en(t))))
 if(mode||i<0&&pt)return addPoint(mode||'bomb',pt||xy(inverse(e.offsetX,e.offsetY)))
 if(i>=0)pick(i)
 drag={x:e.offsetX,y:e.offsetY,cx,cy,point:i>0&&i<plan.points.length-2}
 chart.setPointerCapture(e.pointerId)
}
chart.onpointermove=e=>{
 if(!drag)return
 if(drag.point){
  const p=plan.points[idx];[p.x,p.y]=xy(inverse(e.offsetX,e.offsetY)).map(v=>Math.max(0,Math.min(1,v)))
  route.segments[idx].path.at(-1).splice(0,2,...en([p.x,p.y]));change()
 }else{cx=drag.cx-(e.offsetX-drag.x)/scale;cy=drag.cy+(e.offsetY-drag.y)/scale}
 draw()
}
chart.onlostpointercapture=()=>{drag=null;render()}
chart.onwheel=e=>{e.preventDefault();const [x,y]=inverse(e.offsetX,e.offsetY);scale=Math.min(5,Math.max(.001,scale*Math.exp(-e.deltaY*.0015)));cx=x-(e.offsetX-W/2)/scale;cy=y+(e.offsetY-H/2)/scale;draw()}
profile.onmousemove=e=>{
 const p=focus=flat.find(p=>p[4]>=e.offsetX/profile.clientWidth*route.distance)||flat.at(-1)
 $('readout').textContent=km(p[4])+' · 海拔 '+Math.round(p[2])+' m · '+(p[3]==null?'地形未知':'离地 '+Math.round(p[2]-p[3])+' m');draw()
}
profile.onmouseleave=()=>{focus=null;$('readout').textContent='';draw()}
let flight
async function poll(){
 if(serviceBusy)return
 try{
  const s=await api('status');if(serviceBusy)return
  player=s.player;flight=s.flight;serviceBoot=s.boot||serviceBoot
  if(s.revision!==revision){if(!dirty)await load();else $('version').textContent='远端已更新'}
  $('live').textContent=player?'● 8111 在线':'○ 离线快照'
  $('state').textContent=(player?'IAS '+player.speed+' km/h　海拔 '+player.altitude+' m\n燃油 '+player.fuel+' kg\n':'')+(flight?flight.phase+' · 节点 '+(flight.index+1)+'\n'+flight.note:'路线飞控未接管')
  $('confirm').hidden=!flight?.waiting
  draw()
 }catch(e){if(!serviceBusy)$('live').textContent='服务断开'}
}
$('confirm').onclick=async()=>{try{await api('confirm',{revision,index:flight.index});tell('已确认')}catch(e){tell(e.message)}}
const wait=ms=>new Promise(resolve=>setTimeout(resolve,ms))
function serviceButtons(disabled){serviceBusy=disabled;for(const id of ['reload','publish','restart','shutdown'])$(id).disabled=disabled}
async function probeStatus(timeout=1500){
 const c=new AbortController(),t=setTimeout(()=>c.abort(),timeout)
 try{const r=await fetch('/api/status',{cache:'no-store',signal:c.signal});return r.ok?await r.json():null}
 catch(e){return null}finally{clearTimeout(t)}
}
$('restart').onclick=async()=>{
 if(serviceBusy)return
 let m='重启服务会重新读取当前游戏地图和飞机，页面随后自动刷新。'
 if(dirty)m+='\n当前有未发布的修改，重启后将丢失。'
 if(flight)m+='\n航线飞控状态：'+flight.phase+'，重启期间 API 会短暂中断。'
 if(!confirm(m+'\n\n确定重启服务？'))return
 let oldBoot=serviceBoot||(await probeStatus())?.boot||''
 const previous=$('live').textContent
 serviceButtons(true);$('live').textContent='↻ 服务重启中…';tell('服务重启中，正在重新加载地图…')
 let rejected
 try{await api('restart',{})}catch(e){rejected=e}
 if(rejected?.status){serviceButtons(false);$('live').textContent=previous;return tell('重启失败：'+rejected.message)}
 const deadline=Date.now()+45000
 await wait(300)
 while(Date.now()<deadline){
  const s=await probeStatus()
  if(s&&(oldBoot?s.boot&&s.boot!==oldBoot:true)){location.reload();return}
  await wait(300)
 }
 serviceButtons(false);$('live').textContent='服务未恢复'
 tell('服务未在 45 秒内恢复，请查看启动窗口或 flight_records/planner/server.log')
}
$('shutdown').onclick=async()=>{
 if(serviceBusy)return
 let m='关闭后本机工作台服务将停止，需要重新双击“启动航线工作台.cmd”才能再次使用。'
 if(dirty)m+='\n当前有未发布的修改，关闭后将丢失。'
 if(flight)m+='\n航线飞控状态：'+flight.phase+'，关闭服务会中断它的状态同步。'
 if(!confirm(m+'\n\n确定关闭服务？'))return
 serviceButtons(true);$('live').textContent='… 正在关闭服务';tell('正在关闭服务…')
 try{await api('shutdown',{})}catch(e){
  if(e.status||await probeStatus(600)){serviceButtons(false);$('live').textContent='● 服务在线';return tell('关闭失败：'+e.message)}
 }
 clearInterval(pollTimer);$('live').textContent='○ 服务已关闭';$('state').textContent='';$('confirm').hidden=true
 tell('服务已关闭，可以关闭此页面')
}
async function init(){
 world=await api('world')
 $('identity').textContent=world.level+'  /  '+world.model
 $('legend').textContent=world.range.join(' – ')+' m'
 base.onload=relief.onload=draw;base.src='/map.jpg';relief.src='/relief.png'
 if(world.draft)button('targets','预览未发布草案',()=>load(true,true).catch(e=>tell(e.message)))
 world.targets.forEach((p,i)=>button('targets','◇ 轰炸点 '+(i+1)+'　＋',()=>addPoint('bomb',p)))
 await load(true,!!world.draft && location.search==='?draft');await poll();pollTimer=setInterval(poll,1200);window.onresize=draw
}
init().catch(e=>tell(e.message))
