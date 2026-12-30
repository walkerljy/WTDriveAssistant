// Offline WTDriveAssistant IL-28 model only. No game or controller I/O.
const fs=require('node:fs'), path=require('node:path'),vm=require('node:vm');
const root=path.resolve(__dirname,'../..');
const code=['aircraft/il28.js','simulator/airframe.js','simulator/flight.js'].map(f=>fs.readFileSync(path.join(root,f),'utf8')).join('\n');
const {Jet,rad,clamp,gravity:g}=vm.runInThisContext('(()=>{'+code+'\nreturn {Jet,rad,clamp,gravity}})()');
const out=path.join(__dirname,'out');fs.mkdirSync(out,{recursive:true});
function trial(n,cap=10.5){
 const j=new Jet(100,700),rows=[];
 const trim=(1/(700/360)**2-.36)/.18;
 j.q=[0,Math.sin(trim*rad/2),0,Math.cos(trim*rad/2)];j.measure();
 let phase=0,rollAt=null,levelAt=null,peak=0,alphaMax=0,minIAS=700,cmd=[0,0,0];
 for(let i=0;i<5500;i++){
  const t=i*.01-5,[vx,ve,vz]=j.velocity,vy=-vz,[p,q,r]=j.rates;
  let gamma=Math.atan2(vy,vx)/rad;if(gamma< -90)gamma+=360;
  if(t>=0&&!phase)phase=1;
  if(phase===1&&gamma>=180){phase=2;rollAt=t;}
  if(phase===2&&Math.abs(j.roll/rad)<8&&Math.abs(p)<15){phase=3;levelAt=t;}
  if(i%5===0){
   const up=Math.cos(j.roll),v=j.speed,pr=(j.ias/360)**2,bonus=.16*clamp((470-j.ias)/110,0,1);
   const levelG=clamp(1-vy*.105,-.5,3.5);
   let goal=phase===1?n:levelG*up;
   const desired=clamp((goal/pr-.36-bonus)/.18,-8,cap);
   const rate=(j.load-Math.cos(gamma*rad))*g/v/rad;
   const targetRate=phase===1?rate:((j.load-Math.cos(j.pitch)*up)*g/v/rad);
   const error=desired-j.alpha/rad;
   const gain=Math.min(1,(606/j.ias)**2.23);
   const needed=(18.8*desired+3*(j.ias/500)**2/j.pitchGain+2.35*targetRate/(j.ias/500)+5*error-3.6*(q-targetRate));
   const elevator=needed/(needed>0?330:158)/gain;
   let roll=0,yaw=0;
   if(phase>=2){
    const bank=j.roll/rad,rateGoal=clamp(-bank*1.65,-65,65);
    roll=(rateGoal-p*.65)/Math.max(12,j.rollGain*.34);
    yaw=(-j.beta/rad*.05-r*.02-p*.001);
   }
   cmd=[roll,elevator,yaw].map(x=>clamp(x,-1,1));
   j.throttle=phase?1:clamp(.58+(700-j.ias)*.15,0,1);
  }
  if(t>=0){peak=Math.max(peak,j.load);alphaMax=Math.max(alphaMax,Math.abs(j.alpha/rad));minIAS=Math.min(minIAS,j.ias);}
  rows.push({t,x:j.north,y:j.east,h:j.height,ias:j.ias,tas:j.speed*3.6,vx,vy,gamma,pitch:j.pitch/rad,roll:j.roll/rad,yaw:j.yaw/rad,load:j.load,alpha:j.alpha/rad,phase});
  if(j.ground||j.ias<140||levelAt&&t>levelAt+10)break;
  j.advance(cmd);
 }
 const origin=rows[500].x;for(const a of rows)a.x-=origin;
 const end=rows.at(-1),valid=!!levelAt&&!j.ground&&Math.abs(end.roll)<5&&Math.abs(end.vy)<3&&Math.abs(end.yaw)>165&&end.vx<0&&alphaMax<12;
 return {n,cap,valid,rollAt,levelAt,peak,alphaMax,minIAS,end,rows};
}
const summary=[];
for(const n of Array.from({length:66},(_,i)=>(15+i)/10)){
 const {rows,...s}=trial(n);summary.push(s);const e=s.end;
 console.log(n,s.valid,...[s.rollAt,s.levelAt,s.peak,s.alphaMax,s.minIAS,e.h,e.yaw,e.roll,e.vy,e.gamma].map(x=>x==null?'-':x.toFixed(2)));
 fs.writeFileSync(path.join(out,n+'.json'),JSON.stringify(rows));
}
fs.writeFileSync(path.join(out,'summary.json'),JSON.stringify(summary));
