function integrate([x,y,z,w], rates, dt=.1) {
    const halfAngle = Math.hypot(...rates)*rad*dt/2;
    const scale = halfAngle ? Math.sin(halfAngle)*rad*dt/(2*halfAngle) : 0;
    const [a,b,c] = rates.map(v=>v*scale), d = Math.cos(halfAngle);
    return [w*a+x*d+y*c-z*b, w*b+y*d+z*a-x*c, w*c+z*d+x*b-y*a, w*d-x*a-y*b-z*c];
}

// Body to north, east, down. Quaternion storage is x,y,z,w.
function matrix([x,y,z,w]) {
    return [
        [1-2*(y*y+z*z),2*(x*y-z*w),2*(x*z+y*w)],
        [2*(x*y+z*w),1-2*(x*x+z*z),2*(y*z-x*w)],
        [2*(x*z-y*w),2*(y*z+x*w),1-2*(x*x+y*y)]
    ];
}
function dot(a,b) { return a[0]*b[0]+a[1]*b[1]+a[2]*b[2]; }
function angles(m) {
    return [Math.atan2(m[1][0],m[0][0]), Math.asin(clamp(-m[2][0],-1,1)), Math.atan2(m[2][1],m[2][2])];
}

// Faceted airframes in body coordinates.
const faces = [], outlines = [];
function face(points, color, trace=false) {
    faces.push({points,color});
    if (trace) outlines.push([...points,points[0]]);
}
function hull(y,z,sections,palette) {
    const rings = sections.map(([x,r]) => Array.from({length:16},(_,i) =>
        [x,y+r*Math.cos(i*Math.PI/8),z+r*Math.sin(i*Math.PI/8)]));
    for (let k=1;k<rings.length;k++) {
        for (let i=0;i<16;i++) {
            const j = (i+1)%16;
            const light = Math.round((1-Math.sin((i+.5)*Math.PI/8))*(palette.length-1)/2);
            face([rings[k-1][i],rings[k-1][j],rings[k][j],rings[k][i]],palette[light]);
        }
    }
    face(rings[0],'#152531');
    face(rings.at(-1),'#1a3042');
    for (const i of [0,4,8,12]) outlines.push(rings.map(r=>r[i]));
}
const metal = ['#435a71','#657d91','#93aaba','#bbcdd6','#e2eff2','#f8f9ee'];
function buildAirframe(thunderbolt=false) {
    faces.length = outlines.length = 0;
    if (thunderbolt) return buildThunderbolt();
    hull(0,0,[[-9,.32],[-7,.54],[-3,.9],[2,.98],[6,.83],[8,.59],[8.7,.12]],metal);
    hull(0,-.78,[[3,.14],[4.6,.57],[5.6,.55],[6.5,.1]],['#0a1c29','#173a50','#3f738d','#85b2c3']);
    face([[-8,0,-.2],[-9.5,0,-4.3],[-8.2,0,-4.3],[-4,0,-.4]],'#92aabf',true);
    face([[-9.45,0,-4.2],[-8.15,0,-4.2],[-7.8,0,-3.86],[-9.32,0,-3.86]],'#e46345');
    for (const side of [-1,1]) {
        const point = (x,y,z) => [x,y*side,z];
        for (let i=0;i<10;i++) {
            const wing = y => [point(2.5-.18*y,y,-.46+.035*y),point(-1.55+.085*y,y,-.35+.035*y)];
            face([...wing(i),...wing(i+1).reverse()],i===9?'#de5c44':'#c0d4df');
        }
        outlines.push([point(2.5,0,-.46),point(.7,10,-.11),point(-.7,10,0),point(-1.55,0,-.35)]);
        face([point(-5.4,0,-.55),point(-8,4.2,-.85),point(-9,4.2,-.85),point(-8.4,0,-.55)],'#b7cbd9',true);
        hull(side*3.55,.18,[[-3.25,.52],[-2.7,.63],[-1.5,.85],[1,.87],[2.7,.72],[3,.65]],metal);
        hull(side*3.55,.18,[[-3.52,.44],[-3.24,.52]],['#243447','#566876','#a9b2ba']);
    }
}

function buildThunderbolt() {
    const olive = ['#323d37','#596249','#728057','#8b9568','#aab18a'];
    hull(0,0,[[-5.4,.12],[-3.7,.37],[-1,.77],[1,.86],[2.9,.82],[3.3,.74]],olive);
    hull(0,-.72,[[-2,.06],[-.95,.44],[.2,.5],[1,.13]],['#173044','#407082','#81b5c7']);
    hull(0,0,[[2.9,.84],[3.35,.76]],['#b27017','#eaa72a','#ffda74']);
    hull(0,0,[[3.35,.25],[3.85,.05]],metal);
    face([[-5.3,0,0],[-5.5,0,-1.9],[-4.8,0,-2],[-3,0,0]],'#65734d',true);
    for(const sign of [-1,1]) {
        const pt=(x,y,z)=>[x,y*sign,z];
        const wing=y=>{
            const chord=1.53*Math.sqrt(1-(y/6.3)**2);
            return [pt(.5+chord,y,.44-.09*y),pt(.5-chord,y,.44-.09*y)];
        };
        for(let i=0;i<12;i++) face([...wing(i*.52),...wing((i+1)*.52).reverse()],i===11?'#edb53d':'#778560',true);
        face([pt(-3,0,0),pt(-4,2.4,-.12),pt(-5,2.4,-.12),pt(-5.3,0,0)],'#76845a',true);
        for(const axis of [1,2]) {
            const blade=(r,w)=>axis===1?pt(3.5,r,w):pt(3.5,w,r*sign);
            face([blade(.15,-.08),blade(1.8,-.11),blade(1.8,.09),blade(.15,.07)],'#273031');
            face([blade(1.8,-.11),blade(1.94,-.08),blade(1.94,.07),blade(1.8,.09)],'#ffc044');
        }
    }
}

function aircraft(ctx,rotation,project,ghost) {
    if (!faces.length) buildAirframe();
    const transform = point => project(rotation.map(row=>dot(row,point)));
    if (ghost) {
        for (const path of outlines) line(ctx,path.map(transform),'#ffb157dd',1.6);
        return;
    }
    const sorted = faces.map(({points,color}) => {
        const vertices = points.map(transform);
        return {vertices,color,depth:vertices.reduce((sum,p)=>sum+p[2],0)/vertices.length};
    }).sort((a,b)=>b.depth-a.depth);
    for (const {vertices,color} of sorted) {
        ctx.beginPath();
        vertices.forEach(([x,y])=>ctx.lineTo(x,y));
        ctx.closePath();
        ctx.fillStyle=color;
        ctx.fill();
        ctx.strokeStyle='#15293644';
        ctx.lineWidth=.65;
        ctx.stroke();
    }
}

