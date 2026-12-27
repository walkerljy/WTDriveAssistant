const el = id=>document.getElementById(id);
const canvas=el('world'), ctx=canvas.getContext('2d');
const axes=[['A','D','左滚','右滚'],['W','S','低头','抬头'],['Q','E','左舵','右舵']];
const held=new Set();
const flaps=el('flaps'), selector=el('model');
const models=[IL28,P47D30];
for(const model of models) selector.add(new Option(model.name,model.model));
let jet, running=false, orbit=0, elevation=.21, distance=1, heading=0;
let inside=true, assist=null;
let width, height, focal, horizon;
const bars=axes.map(([negative,positive,left,right])=>{
    const group=document.createElement('div');
    group.innerHTML='<div class="keys">'+left+'<kbd>'+negative+'</kbd><kbd>'+positive+'</kbd>'+right+'</div><div class="track"><i></i></div>';
    el('keys').append(group);
    return group.querySelector('i');
});

function setRunning(value) {
    running=value;
    if(!value) {
        held.clear();
        release();
    }
    el('play').textContent=jet.crashed?'重新试飞':running?'暂停':'开始试飞';
    updateHud();
}
function release() {
    assist=null;
    if(document.pointerLockElement===canvas) document.exitPointerLock();
    el('assist').classList.remove('on');
    el('assist').textContent='接管 F8';
    canvas.style.cursor='';
    el('hint').innerHTML='空格 暂停 / 继续　·　V 切换视角<br>F8 鼠标接管　·　松键回舵';
}
function engage() {
    if(jet.crashed || assist) return;
    assist=el('controller').value==='turn'?new TurnAssist(jet):new Assist(jet);
    setRunning(true);
    el('assist').classList.add('on');
    el('assist').textContent='退出 F9';
    el('hint').innerHTML='移动绿圈后停鼠标　·　按键覆盖对应轴<br>F9 / Esc 退出接管';
    canvas.style.cursor='none';
    // Relative motion still works inside the canvas if pointer lock is unavailable.
    canvas.requestPointerLock?.()?.catch(()=>{});
}
function switchView() {
    inside=!inside;
    heading=jet.yaw;
    orbit=0;
    el('view').textContent=inside?'外部视角 V':'舱内视角 V';
    render();
}
function reset() {
    const model=models[selector.selectedIndex];
    if (jet?.model!==model) {
        flaps.replaceChildren(...model.flaps.map(node=>new Option('襟翼 '+node.pct+'%',node.pct)));
        document.title=model.name+' · 自由试飞';
        buildAirframe(model===P47D30);
    }
    jet=new Jet(...el('start').value.split(',').map(Number),Number(flaps.value),model);
    orbit=heading=0;
    elevation=.21;
    distance=1;
    setRunning(false);
    resize();
}
function toggle() {
    if(jet.crashed) reset();
    setRunning(!running);
}
function resize() {
    width=canvas.clientWidth;
    height=canvas.clientHeight;
    const ratio=Math.min(devicePixelRatio,2);
    canvas.width=Math.round(width*ratio);
    canvas.height=Math.round(height*ratio);
    ctx.setTransform(ratio,0,0,ratio,0,0);
    render();
}
function updateHud() {
    el('ias').textContent=Math.round(jet.ias);
    el('tas').textContent='TAS '+Math.round(jet.speed*3.6);
    el('height').textContent=Math.round(jet.height);
    el('climb').textContent=(-jet.velocity[2]).toFixed(1)+' m/s';
    el('hdg').textContent=String((Math.round(jet.yaw/rad)+360)%360).padStart(3,'0')+'°';
    el('roll').textContent=(jet.roll/rad).toFixed(1)+'°';
    el('pitch').textContent=(jet.pitch/rad).toFixed(1)+'°';
    el('aoa').textContent=(jet.alpha/rad).toFixed(1)+'°';
    el('load').textContent=jet.load.toFixed(1)+' G';
    if(jet.flaps!==jet.flapTarget) el('load').textContent+=' · 襟翼 '+Math.round(jet.flaps)+'%';
    let note=assist?'目标偏差 '+(Math.acos(clamp(dot(jet.body[0],assist.target),-1,1))/rad).toFixed(1)+'°':'';
    if(jet.ground) note=jet.ias<jet.model.rotation.fullKmh?'滑跑 · 加速中':'轻按 S 抬轮';
    else if(Math.abs(jet.alpha)>jet.model.lift.stallDeg*rad) note='大迎角 · 失速区';
    else if(jet.ias>850) note='高速区';
    else if(jet.height<100 && jet.velocity[2]>4) note='注意高度';
    if(!running) note=jet.time?'已暂停 · 空格继续':'按空格或操纵键开始';
    if(jet.crashed) note='撞地 · 按 R 重置';
    el('notice').textContent=note;
    document.querySelectorAll('kbd').forEach(key=>key.classList.toggle('on',held.has(key.textContent)));
    bars.forEach((bar,i)=>{
        const offset=jet.controls[i]*50;
        bar.style.left=Math.min(50,50+offset)+'%';
        bar.style.width=Math.abs(offset)+'%';
    });
}

function sky(bearing) {
    const skyHeight=canvas.clientHeight;
    const gradient=ctx.createLinearGradient(0,horizon-skyHeight*.64,0,horizon);
    gradient.addColorStop(0,'#194065');
    gradient.addColorStop(.65,'#579acd');
    gradient.addColorStop(.94,'#b0d9ea');
    gradient.addColorStop(1,'#ffe4bd');
    ctx.fillStyle=gradient;
    ctx.fillRect(0,0,width,height);
    const sunX=width*(.73-.71*Math.sin(bearing));
    const glow=ctx.createRadialGradient(sunX,horizon-skyHeight*.17,3,sunX,horizon-skyHeight*.17,skyHeight*.52);
    glow.addColorStop(0,'#fff9dbaa');
    glow.addColorStop(1,'#fff9db00');
    ctx.fillStyle=glow;
    ctx.fillRect(0,0,width,height);
    for(let layer=0;layer<4;layer++) {
        ctx.beginPath();
        ctx.moveTo(0,height);
        for(let x=0;x<=width+3;x+=3) {
            const azimuth=bearing+Math.atan((x-width/2)/focal)+layer*2;
            let ridge=.095-.021*layer;
            for(let k=1;k<=7;k++) ridge+=.046/k*Math.sin(azimuth*(k*k*3+2)+k*layer);
            ctx.lineTo(x,horizon-skyHeight*ridge);
        }
        ctx.lineTo(width,height);
        ctx.fillStyle=['#bacbd2','#91aab8','#73909e','#587884'][layer];
        ctx.fill();
    }
}

function terrain(c,s,tilt,flat,range) {
    // Clip horizontal ground polygons to the near plane before projecting.
    const altitude=jet.height+2+range*tilt;
    const originN=jet.north-range*flat*c, originE=jet.east-range*flat*s;
    function polygon(points,color) {
        const corners=points.map(([n,e])=>{
            n-=originN;
            e-=originE;
            const along=n*c+e*s;
            return [e*c-n*s,along*flat+altitude*tilt];
        });
        if(corners.every(p=>p[1]<1)) return;
        const visible=[];
        for(let i=0;i<corners.length;i++) {
            const [x,z]=corners[i], [u,v]=corners[(i+1)%corners.length];
            if(z>=1) visible.push([x,z]);
            if((z>=1)!==(v>=1)) visible.push([x+(u-x)*(1-z)/(v-z),1]);
        }
        ctx.beginPath();
        for(const [x,z] of visible) ctx.lineTo(width/2+focal*x/z,horizon+focal*altitude/(flat*z));
        ctx.closePath();
        ctx.fillStyle=ctx.strokeStyle=color;
        ctx.lineWidth=.65;
        ctx.fill();
        ctx.stroke();
    }
    function rect(n,e,l,w,color) {
        polygon([[n,e],[n+l,e],[n+l,e+w],[n,e+w]],color);
    }
    ctx.fillStyle='#627e71';
    ctx.fillRect(0,horizon,width,height);
    const size=600;
    const colors=['#758553','#637953','#526f50','#728263','#88905c','#546e52','#7c8856','#637955'];
    const radius=Math.min(33,Math.ceil(altitude/400)+13);
    for(let i=-radius;i<=radius;i++) {
        const n=(Math.floor(originN/size)+i)*size;
        for(let j=-radius;j<=radius;j++) {
            const e=(Math.floor(originE/size)+j)*size;
            const ahead=i*c+j*s;
            if(ahead < -2 || Math.abs(j*c-i*s)>ahead*width/(2*focal)+3+altitude/size) continue;
            const hash=Math.abs(Math.round(Math.sin(n*1.27+e*2.25)*9231));
            rect(n,e,size,size,colors[hash%8]);
            if(hash%3===0) rect(n,e,size,160,colors[(hash+3)%8]);
            if(n%2400===0) rect(n,e,8,size,'#b1a680');
        }
    }
    function river(n) {return 1900+730*Math.sin(n/2050)+240*Math.cos(n/680);}
    for(let n=Math.floor(originN/200)*200-radius*size;n<originN+radius*size;n+=200) {
        polygon([[n,river(n)],[n+200,river(n+200)],[n+200,river(n+200)+225],[n,river(n)+225]],'#437e9b');
    }
    rect(-250,-75,5500,150,'#8f916d');
    rect(-140,-33,5250,66,'#464e54');
    for(const sign of [-1,1]) rect(-140,sign*31,5250,1,'#eff0dc');
    for(let n=-90;n<5100;n+=60) rect(n,-.65,29,1.3,'#eff0dc');
    for(let i=-6;i<=6;i++) if(i) rect(-120,i*4-1,27,2,'white');
    if(jet.height<55) {
        const shadow=([x,y])=>[jet.north+x*Math.cos(jet.yaw)-y*Math.sin(jet.yaw),
            jet.east+x*Math.sin(jet.yaw)+y*Math.cos(jet.yaw)];
        ctx.globalAlpha=.42*(1-jet.height/55);
        const scale=jet.model===P47D30 ? .62 : 1;
        polygon([[9,0],[2,1],[1,10],[-1,10],[-1,1],[-6,1],[-8,4],[-9,4],
            [-9,-4],[-8,-4],[-6,-1],[-1,-1],[-1,-10],[1,-10],[2,-1]].map(([x,y])=>shadow([x*scale,y*scale])),'#0b1522');
        ctx.globalAlpha=1;
    }
    const far=(radius-2)*size;
    const farDepth=far*flat+altitude*tilt;
    if(farDepth<=0) return;
    const fade=height/2+focal*(altitude*flat-far*tilt)/farDepth;
    const fog=ctx.createLinearGradient(0,fade,0,fade+canvas.clientHeight*.23);
    fog.addColorStop(0,'#aec5ce');
    fog.addColorStop(.25,'#b5ced988');
    fog.addColorStop(1,'#c5d5e500');
    ctx.fillStyle=fog;
    ctx.fillRect(0,horizon,width,height);
}

function render() {
    document.body.classList.toggle('inside',inside);
    if(inside) {
        focal=Math.max(height*.68,width*.5);
        outside();
        cockpitPanel();
        reticle();
        updateHud();
        return;
    }
    const bearing=heading+orbit, c=Math.cos(bearing), s=Math.sin(bearing);
    const tilt=Math.sin(elevation), flat=Math.cos(elevation);
    focal=Math.max(height*.93,width*.65);
    horizon=height*.5-focal*tilt/flat;
    const range=Math.max(32,32*width/height)*distance*(jet.model===P47D30 ? .64 : 1);
    sky(bearing);
    terrain(c,s,tilt,flat,range);
    function project([n,e,d]) {
        const along=n*c+e*s;
        const depth=range+along*flat+d*tilt;
        return [width/2+focal*(e*c-n*s)/depth,height/2+focal*(d*flat-along*tilt)/depth,depth];
    }
    aircraft(ctx,jet.rotation,project,false);
    if(assist) reticle();
    updateHud();
}

selector.onchange=el('start').onchange=event=>{event.target.blur();reset();};
el('controller').onchange=()=>{el('controller').blur();release();};
flaps.onchange=()=>{
    jet.flapTarget=Number(flaps.value);
    flaps.blur();
    updateHud();
};
el('reset').onclick=reset;
el('play').onclick=toggle;
el('view').onclick=switchView;
el('assist').onclick=()=>assist?release():engage();
document.onpointerlockchange=()=>{
    if(!document.pointerLockElement && assist) release();
};
window.onresize=resize;
window.onblur=()=>setRunning(false);
window.onkeydown=event=>{
    if(event.target.tagName==='SELECT' && event.code==='Space') return;
    if(event.ctrlKey || event.altKey || event.metaKey) return;
    const key=event.code.slice(3);
    if(['F8','F9','Escape','KeyV','KeyF'].includes(event.code)) {
        event.preventDefault();
        if(event.repeat) return;
        if(event.code==='KeyF') {
            flaps.selectedIndex=(flaps.selectedIndex+1)%flaps.length;
            flaps.onchange();
        } else if(event.code==='KeyV') switchView();
        else if(event.code==='F8') engage();
        else release();
    } else if(event.code==='Space' || event.code==='KeyR') {
        event.preventDefault();
        if(!event.repeat) event.code==='Space'?toggle():reset();
    } else if(event.code.startsWith('Key') && ['W','A','S','D','Q','E'].includes(key)) {
        if(event.repeat || jet.crashed) return;
        held.add(key);
        if(!running) setRunning(true);
    }
};
window.onkeyup=event=>held.delete(event.code.slice(3));
canvas.onpointerdown=e=>{
    if(!inside && !assist) canvas.setPointerCapture(e.pointerId);
};
canvas.onmousemove=e=>{
    if(assist) assist.aim(jet.body,e.movementX,e.movementY);
};
canvas.onpointermove=e=>{
    if(inside || assist || !canvas.hasPointerCapture(e.pointerId)) return;
    orbit-=e.movementX*.006;
    elevation=clamp(elevation+e.movementY*.005,.03,1.2);
    render();
};
canvas.ondblclick=()=>{orbit=0;elevation=.21;distance=1;render();};
canvas.onwheel=e=>{
    e.preventDefault();
    distance=clamp(distance*Math.exp(e.deltaY*.001),.55,2);
    render();
};
let previous=performance.now(), elapsed=0;
function frame(now) {
    if(running) {
        elapsed+=Math.min(.15,(now-previous)/1000);
        const input=axes.map(([a,b])=>Number(held.has(b))-Number(held.has(a)));
        while(elapsed>=step) {
            const automatic=assist?.control(jet,step);
            jet.advance(automatic ? input.map((value,i)=>value || automatic[i]) : input);
            const delta=jet.yaw-heading;
            heading+=Math.atan2(Math.sin(delta),Math.cos(delta))*.06;
            elapsed-=step;
        }
        if(jet.crashed) setRunning(false);
        render();
    }
    previous=now;
    requestAnimationFrame(frame);
}
selector.selectedIndex=0;
reset();
requestAnimationFrame(frame);
