// Rotate the outside view about the optical axis. The dashboard stays body-fixed.
function outside() {
    const w=width, h=height;
    ctx.save();
    ctx.translate(w/2,h/2);
    ctx.rotate(-jet.roll);
    width=height=Math.ceil(Math.hypot(w,h))+2;
    ctx.translate(-width/2,-height/2);
    const tilt=-Math.sin(jet.pitch), flat=Math.max(.001,Math.cos(jet.pitch));
    horizon=height/2-focal*tilt/flat;
    sky(jet.yaw);
    terrain(Math.cos(jet.yaw),Math.sin(jet.yaw),tilt,flat,0);
    width=w;
    height=h;
    ctx.restore();
}

function disk(x,y,r,fill) {
    ctx.beginPath();
    ctx.arc(x,y,r,0,2*Math.PI);
    ctx.fillStyle=fill;
    ctx.fill();
}
function gauge(x,y,size,title,value,min,max,precision=0) {
    ctx.save();
    ctx.translate(x,y);
    ctx.scale(size/60,size/60);
    disk(0,0,60,'#101820');
    disk(0,0,57,'#57646a');
    disk(0,0,55,'#050a0e');
    disk(0,0,50,'#182329');
    ctx.strokeStyle='#c6dfd4';
    for(let i=0;i<=30;i++) {
        ctx.save();
        ctx.rotate((i-15)*.15);
        ctx.lineWidth=i%5?1:2.4;
        ctx.beginPath();
        ctx.moveTo(0,-47);
        ctx.lineTo(0,i%5?-43:-38);
        ctx.stroke();
        ctx.restore();
    }
    ctx.fillStyle='#bedaD0';
    ctx.textAlign='center';
    ctx.font='bold 10px Consolas,monospace';
    ctx.fillText(title,0,32);
    ctx.save();
    ctx.rotate((clamp((value-min)/(max-min),0,1)-.5)*4.5);
    ctx.fillStyle='#ffad62';
    ctx.beginPath();
    ctx.moveTo(-2,6);ctx.lineTo(0,-43);ctx.lineTo(2,6);ctx.fill();
    ctx.restore();
    disk(0,0,5,'#85999a');
    ctx.font='bold 15px Consolas,monospace';
    ctx.fillText(value.toFixed(precision),0,19);
    ctx.restore();
}

function cockpitPanel() {
    const w=width,h=height;
    ctx.save();
    const steel=ctx.createLinearGradient(0,0,0,h);
    steel.addColorStop(0,'#14232e');
    steel.addColorStop(.65,'#3f5259');
    steel.addColorStop(1,'#111c23');
    for(const side of [-1,1]) {
        ctx.save();
        ctx.translate(w/2,0);
        ctx.scale(side,1);
        ctx.beginPath();
        ctx.moveTo(w*.31,-5);
        ctx.bezierCurveTo(w*.4,h*.21,w*.425,h*.59,w*.46,h*.8);
        ctx.lineTo(w*.54,h*.89);
        for(const [line,color] of [[34,'#101b22'],[28,steel],[2,'#65757a']]) {
            ctx.lineWidth=line;
            ctx.strokeStyle=color;
            ctx.stroke();
        }
        ctx.restore();
    }
    ctx.fillStyle=steel;
    ctx.beginPath();
    ctx.moveTo(0,h*.82);
    ctx.lineTo(w*.24,h*.76);
    ctx.quadraticCurveTo(w*.5,h*.68,w*.76,h*.76);
    ctx.lineTo(w,h*.82);
    ctx.lineTo(w,h);ctx.lineTo(0,h);ctx.closePath();
    ctx.fill();
    ctx.strokeStyle='#09131a';ctx.lineWidth=8;ctx.stroke();
    const r=Math.min(w/12,h*.086);
    gauge(w/2-2.18*r,h*.84,r,'IAS KM/H',jet.ias,0,1000);
    gauge(w/2,h*.84,r,'V/S M/S',-jet.velocity[2],-100,100,1);
    gauge(w/2+2.18*r,h*.84,r,'ALT M',jet.height,0,10000);
    ctx.restore();
}

function reticle() {
    const x=width/2,y=height/2;
    ctx.save();
    ctx.translate(x,y);
    ctx.shadowColor='#061a28';ctx.shadowBlur=3;
    ctx.lineWidth=2;
    ctx.strokeStyle='#fbf7c6';
    ctx.beginPath();
    ctx.moveTo(-40,0);ctx.lineTo(-15,0);ctx.lineTo(-8,8);
    ctx.moveTo(40,0);ctx.lineTo(15,0);ctx.lineTo(8,8);
    ctx.stroke();
    disk(0,0,2,'#fbf7c6');
    if(assist) {
        const [f,r,d]=jet.body.map(v=>dot(v,assist.target));
        const dx=focal*r/Math.max(f,.001),dy=focal*d/Math.max(f,.001);
        if(f<=0) {
            ctx.fillStyle='#76ffcf';
            ctx.font='bold 14px "Microsoft YaHei UI"';
            ctx.textAlign='center';
            ctx.fillText('目标在后方',0,-32);
        }
        const scale=Math.max(1,Math.abs(dx)/(width*.34),Math.abs(dy)/(height*.19));
        ctx.translate(dx/scale,dy/scale);
        ctx.strokeStyle='#76ffcf';
        ctx.beginPath();ctx.arc(0,0,15,0,Math.PI*2);ctx.stroke();
        disk(0,0,3,'#76ffcf');
        if(scale>1) {
            ctx.rotate(Math.atan2(dy,dx));
            ctx.beginPath();ctx.moveTo(19,-6);ctx.lineTo(26,0);ctx.lineTo(19,6);ctx.stroke();
        }
    }
    ctx.restore();
}
