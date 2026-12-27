const el = id => document.getElementById(id);
const mint = '#58e4ce', amber = '#ffb25f';
const rad = Math.PI / 180;
const clamp = (x, a, b) => Math.max(a, Math.min(x, b));
let samples, predictions, duration, cursor = 0, playing = false, compare = true, axis = 0;
let orbit = .46, elevation = .32, zoom = 1;
let trial = null;
const sliders = [...el('trial').querySelectorAll('input')];
function simulate(start, steps, controls) {
    const initial = samples[start];
    let q = initial.slice(5,9), state = initial.slice(9,14);
    const path = [[...q,...state.slice(0,3),0,0]];
    for(let h=1;h<=steps;h++) {
        const base = [...state,...controls(h-1),1];
        const features = base.concat(base.map(v=>v*(initial[4]/500-1)));
        state = state.map((_,col)=>features.reduce((sum,v,k)=>sum+v*model[k][col],0));
        const rates = state.slice(0,3);
        q = integrate(q,rates);
        const truth = samples[start+h].slice(5,9);
        const cosHalf = Math.abs(q.reduce((sum,v,i)=>sum+v*truth[i],0))/(Math.hypot(...q)*Math.hypot(...truth));
        path.push([...q,...rates,2*Math.acos(Math.min(1,cosHalf))/rad,h]);
    }
    return path;
}

function preview() {
    setPlaying(false);
    const commands = sliders.map(slider=>{
        slider.nextElementSibling.textContent=slider.value+'%';
        return Number(slider.value)/100;
    });
    const path=simulate(trial.start,trial.steps,()=>commands);
    predictions=new Array(samples.length).fill(null);
    path.forEach((p,i)=>predictions[trial.start+i]=p);
    seek((trial.start+trial.steps)/10);
}
function exitTrial() {
    trial=null;
    el('trial').hidden=true;
    el('try').textContent='试操纵';
    el('compare').hidden=false;
    el('seek').min=0;
    el('seek').max=duration;
}
el('try').onclick=()=>{
    if(trial) {
        const start=trial.start;
        changeWindow();
        seek(start/10);
        return;
    }
    const start=Math.round(cursor*10);
    trial={start,steps:Number(el('window').value)};
    el('seek').min=start/10;
    el('seek').max=(start+trial.steps)/10;
    el('trial').hidden=false;
    el('try').textContent='退出试操纵';
    if(!compare) el('compare').click();
    el('compare').hidden=true;
    sliders.forEach((slider,i)=>slider.value=Math.round(samples[start][14+i]*100));
    preview();
};
sliders.forEach(slider=>slider.oninput=preview);
el('runTrial').onclick=()=>{seek(trial.start/10);setPlaying(true);};
const metrics = ['表速 km/h','海拔 m','航向 °','滚转 °','俯仰 °','迎角 °'];
el('metrics').innerHTML = metrics.map(label => '<div><small>'+label+'</small><b></b></div>').join('');
el('meters').innerHTML = ['副翼','升降','方向'].map(label =>
    '<div class="meter">'+label+'<div class="track"><div class="fill"></div></div><b></b></div>').join('');

function canvas(id) {
    const node = el(id), ctx = node.getContext('2d');
    const w = node.clientWidth, h = node.clientHeight, ratio = Math.min(devicePixelRatio, 2);
    if (node.width !== Math.round(w*ratio) || node.height !== Math.round(h*ratio)) {
        node.width = Math.round(w*ratio);
        node.height = Math.round(h*ratio);
    }
    ctx.setTransform(ratio, 0, 0, ratio, 0, 0);
    ctx.clearRect(0,0,w,h);
    return [ctx,w,h];
}

function line(ctx, points, color, width=1) {
    ctx.beginPath();
    points.forEach(([x,y]) => ctx.lineTo(x,y));
    ctx.strokeStyle = color;
    ctx.lineWidth = width;
    ctx.stroke();
}

function interpolate(a,b,t,offset) {
    const row = a.map((v,i) => v + t*(b[i]-v));
    const q = a.slice(offset,offset+4);
    const sign = q.reduce((sum,v,i) => sum+v*b[offset+i],0) < 0 ? -1 : 1;
    const mix = q.map((v,i) => v*(1-t)+sign*b[offset+i]*t);
    const length = Math.hypot(...mix);
    mix.forEach((v,i) => row[offset+i] = v/length);
    return row;
}

/*AIRFRAME*/
function scene(row,rotation,pred,yaw) {
    const [ctx,w,h]=canvas('scene');
    const bearing=yaw+orbit, c=Math.cos(bearing), s=Math.sin(bearing);
    const tilt=Math.sin(elevation), flat=Math.cos(elevation);
    const scale=Math.min(w/32,h/23)*zoom;
    function project([n,e,d]) {
        const along=n*c+e*s, depth=along*flat+d*tilt;
        const ratio=scale*48/(48+depth);
        return [w/2+(e*c-n*s)*ratio,h*.5+(d*flat-along*tilt)*ratio,depth];
    }
    const horizon=h*(.47-tilt*.65);
    const sky=ctx.createLinearGradient(0,Math.min(-1,horizon-h*.6),0,horizon+1);
    sky.addColorStop(0,'#20446b'); sky.addColorStop(.72,'#699fc4'); sky.addColorStop(1,'#ffdbb5');
    ctx.fillStyle=sky;
    ctx.fillRect(0,0,w,h);
    for (let j=0;j<3;j++) {
        ctx.beginPath();
        ctx.moveTo(0,h);
        for(let x=0;x<=w+3;x+=3) {
            const a=x/w+bearing*.64+j;
            let y=horizon+h*(.026*j-.036);
            for(let k=1;k<6;k++) y+=h*.045/k*Math.sin(a*2*Math.PI*(k*k+2+j)+k);
            ctx.lineTo(x,y);
        }
        ctx.lineTo(w,h);
        ctx.fillStyle=['#849ab0','#617d98','#405d76'][j];
        ctx.fill();
    }
    const ground=ctx.createLinearGradient(0,horizon,0,h);
    ground.addColorStop(0,'#45627c'); ground.addColorStop(1,'#102535');
    ctx.fillStyle=ground;
    ctx.fillRect(0,horizon+h*.055,w,h);
    // Perspective grid on a horizontal reference plane under the aircraft.
    const height=Math.max(30,row[3]), focal=h*.65;
    function groundPoint(n,e) {
        const distance=Math.max(1,n*c+e*s);
        return [w/2+focal*(e*c-n*s)/distance,horizon+height*focal/distance];
    }
    ctx.save();
    ctx.beginPath();ctx.rect(0,horizon+.055*h,w,h);ctx.clip();
    const spacing=height>500?250:100;
    for(let j=-36;j<=36;j++) {
        const north=j*spacing-row[1]%spacing, east=j*spacing-row[2]%spacing;
        const far=spacing*40;
        for(const pair of [[[north,-far],[north,far]],[[-far,east],[far,east]]]) {
            const depth=pair.map(([n,e])=>n*c+e*s);
            if(Math.max(...depth)<1) continue;
            const behind=depth[0]<1?0:1;
            if(depth[behind]<1) {
                const t=(1-depth[behind])/(depth[1-behind]-depth[behind]);
                pair[behind]=pair[behind].map((v,i)=>v+t*(pair[1-behind][i]-v));
            }
            line(ctx,pair.map(p=>groundPoint(...p)),'#b6dcf326');
        }
    }
    ctx.restore();
    aircraft(ctx,rotation,project,false);
    if(pred) aircraft(ctx,matrix(pred),project,true);
}

function route(row) {
    const [ctx,w,h]=canvas('map');
    const north=samples.map(r=>r[1]), east=samples.map(r=>r[2]);
    const scale=Math.min((w-14)/(Math.max(...east)-Math.min(...east)),(h-14)/(Math.max(...north)-Math.min(...north)));
    const cx=(Math.min(...east)+Math.max(...east))/2, cy=(Math.min(...north)+Math.max(...north))/2;
    const point=r=>[w/2+(r[2]-cx)*scale,h/2-(r[1]-cy)*scale];
    const path=samples.map(point);
    line(ctx,path,'#49647a',1.6);
    line(ctx,path.slice(0,Math.floor(cursor*10)+1),mint,2);
    ctx.beginPath();ctx.arc(...point(row),4,0,Math.PI*2);ctx.fillStyle='white';ctx.fill();
}

const timeLabel=t=>[Math.floor(t/60),Math.floor(t%60)].map(n=>String(n).padStart(2,'0')).join(':');
const chartStart=()=>clamp(cursor-10,0,duration-20);
function plot() {
    const [ctx,w,h]=canvas('plot');
    const start=chartStart(), first=Math.ceil(start*10), end=Math.floor((start+20)*10);
    const x=t=>43+(t-start)*(w-68)/20;
    const limit=[90,40,30][axis];
    const y=v=>h/2-10-v*(h-44)/(2*limit);
    ctx.font='11px Consolas,monospace';ctx.fillStyle='#91a8bb';
    for(const v of [-limit,-limit/2,0,limit/2,limit]) {
        line(ctx,[[41,y(v)],[w-23,y(v)]],v?'#263645':'#43576a');
        ctx.fillText(v,4,y(v)+4);
    }
    for(let t=Math.ceil(start/5)*5;t<=start+20;t+=5) ctx.fillText(timeLabel(t),x(t)-16,h-3);
    const actual=[];
    let path=[];
    for(let i=first;i<=end && i<samples.length;i++) {
        actual.push([x(i/10),y(samples[i][9+axis])]);
        const p=predictions[i];
        if(!p || (!trial && p[8]===1)) {
            if(compare) line(ctx,path,amber,2);
            path=[];
        }
        if(p) path.push([x(i/10),y(p[4+axis])]);
    }
    if(compare) line(ctx,path,amber,2);
    line(ctx,actual,mint,1.7);
    line(ctx,[[x(cursor),3],[x(cursor),h-20]],'#e5f1ff99');
}

function draw() {
    const n=cursor*10, i=Math.min(Math.floor(n),samples.length-2), t=n-i;
    const row=interpolate(samples[i],samples[i+1],t,5);
    const rotation=matrix(row.slice(5,9));
    const [yaw,pitch,roll]=angles(rotation);
    const p=predictions[i], next=predictions[i+1];
    const pred=compare && (p && next && (trial || next[8]>1) ? interpolate(p,next,t,0) : predictions[Math.round(n)]);
    const values=[row[4],row[3],(yaw/rad+360)%360,roll/rad,pitch/rad,row[12]];
    document.querySelectorAll('#metrics b').forEach((b,k)=>b.textContent=values[k].toFixed(k<2?0:1));
    document.querySelectorAll('.meter').forEach((node,k)=>{
        const value=row[14+k]*100, bar=node.querySelector('.fill');
        bar.style.width=Math.abs(value)/2+'%';
        bar.style.left=Math.min(50,50+value/2)+'%';
        node.querySelector('b').textContent=Math.round(value)+'%';
    });
    const start=Math.round(n), end=start+Number(el('window').value);
    el('try').disabled=!trial && (end>=samples.length || !predictions.slice(start,end+1).every(Boolean));
    el('mode').textContent=trial?'恒定舵量试验':pred?'实测 + 预测叠加':'实测回放';
    const label=trial?'与实测姿态相差 ':'姿态误差 ';
    el('err').textContent=pred?label+pred[7].toFixed(2)+'°':compare?'当前时段无预测':'';
    el('readout').textContent='实测 '+row[9+axis].toFixed(1)+(pred?'   预测 '+pred[4+axis].toFixed(1):'');
    el('stamp').textContent='T + '+row[0].toFixed(1)+' s';
    el('seek').value=cursor;
    el('now').textContent=trial?(cursor-trial.start/10).toFixed(2)+'s':timeLabel(cursor);
    el('total').textContent=trial?(trial.steps/10).toFixed(2)+'s':timeLabel(duration);
    scene(row,rotation,pred,yaw);
    route(row);
    plot();
}

function load() {
    const flight=flights[Number(el('flight').value)];
    samples=flight.samples;
    duration=(samples.length-1)/10;
    el('seek').max=duration;
    cursor=el('flight').value==='0'?81:110;
    setPlaying(false);
    changeWindow();
}
function changeWindow() {
    exitTrial();
    predictions=flights[Number(el('flight').value)].predictions[el('window').value];
    draw();
}
function setPlaying(value) {
    playing=value;
    el('play').textContent=value?'Ⅱ':'▶';
}
function seek(t) {
    cursor=clamp(t,Number(el('seek').min),Number(el('seek').max));
    if(cursor===Number(el('seek').max)) setPlaying(false);
    draw();
}
function toggle() {
    if(cursor===Number(el('seek').max)) cursor=Number(el('seek').min);
    setPlaying(!playing);
}
el('flight').onchange=load;
el('window').onchange=changeWindow;
el('play').onclick=toggle;
el('home').onclick=()=>seek(0);
el('seek').oninput=e=>seek(Number(e.target.value));
el('compare').onclick=()=>{
    compare=!compare;
    el('compare').textContent=compare?'隐藏预测':'显示预测';
    document.querySelector('.legend').style.visibility=compare?'visible':'hidden';
    draw();
};
el('reset').onclick=()=>{orbit=.46;elevation=.32;zoom=1;draw();};
el('axis').querySelectorAll('button').forEach((button,k)=>button.onclick=()=>{
    el('axis').children[axis].classList.remove('active');
    axis=k;
    button.classList.add('active');
    draw();
});
el('plot').onclick=e=>seek(chartStart()+20*(e.offsetX-43)/(el('plot').clientWidth-68));
const view=el('scene');
view.onpointerdown=e=>view.setPointerCapture(e.pointerId);
view.onpointermove=e=>{
    if(!view.hasPointerCapture(e.pointerId)) return;
    orbit-=e.movementX*.008;
    elevation=clamp(elevation+e.movementY*.007,-.25,1.3);
    draw();
};
view.onwheel=e=>{
    e.preventDefault();
    zoom=clamp(zoom*Math.exp(-e.deltaY*.001),.5,2);
    draw();
};
window.onkeydown=e=>{
    if(e.target.tagName==='SELECT') return;
    if(e.code==='Space') {e.preventDefault();toggle();}
    if(['ArrowLeft','ArrowRight'].includes(e.code)) {
        e.preventDefault();
        setPlaying(false);
        seek(cursor+(e.code==='ArrowLeft'?-.1:.1));
    }
};
window.onresize=draw;
let previous=performance.now();
function frame(now) {
    if(playing) seek(cursor+Math.min(.2,(now-previous)/1000)*parseFloat(el('speed').value));
    previous=now;
    requestAnimationFrame(frame);
}
load();
requestAnimationFrame(frame);
