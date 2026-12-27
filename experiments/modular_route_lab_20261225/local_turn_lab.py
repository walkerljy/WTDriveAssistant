"""局部验证：平地上空约4586.56m MSL，用JS IL-28模型做180°半圆转弯。

无地形/边界影响（仅保留该高度的空气密度、真实滚转/俯仰响应、正常推阻力）。
从中线反方向进入，目标是以指定坡度压入圆弧，并提前改出对准目标轰炸航向。
自动油门目标IAS600。
"""
import argparse,json,math,subprocess,sys,time
from pathlib import Path
import numpy as np
ROOT=Path(__file__).resolve().parents[2];HERE=Path(__file__).resolve().parent
for p in (ROOT,HERE,ROOT/'experiments'/'adaptive_route_lab_20261223'):
    if str(p) not in sys.path:sys.path.insert(0,str(p))
from takeoff_lab import TakeoffHarness,SimJoystick,MODEL,DT,PHYSICS_STEPS,load_afghan_scenario
from src.flight_v2.autopilot import Autopilot,Runway
from src.flight_v2.control import load_profiles
from src.flight_v2.geometry import clamp,wrap

G=9.81;H0=4586.56;IAS_TARGET=600.0

class LocalTurnPilot(Autopilot):
    def __init__(self,profiles,*,start_heading,target_heading,turn_deg,R=2000.,bank_cmd=67.,rollout_lead=7.,counter_bank=30.,speed_target=IAS_TARGET,altitude_m=H0):
        super().__init__(profiles,unrestricted=True)
        self.start_heading=start_heading%360;self.target_heading=target_heading%360;self.turn_deg=turn_deg;self.R=R
        self.bank_cmd=bank_cmd;self.rollout_lead=rollout_lead;self.counter_bank=counter_bank;self.speed_target=speed_target
        self.altitude_m=altitude_m
        self.bank_limit=85.;self.phase='空中转弯';self.turned=0.;self.prev_yaw=None;self.stage='入弯压坡度';self.done=False;self.events=[];self.t=0.;self.stable=0
        self.waypoint=dict(east=0.0,north=0.0,altitude=altitude_m)
        self.note='局部半圆试验待开始'
    def power(self,target):
        if target<=0:
            self.joy.throttle_down(hold=True);self.drive=-1
        elif self.joy.throttle>target+.05:
            self.joy.throttle_down(hold=True);self.drive=-1
        elif self.joy.throttle<target-.05:
            self.joy.throttle_up(hold=True);self.drive=1
        else:
            self.joy.throttle_stop();self.drive=0
    def _bank_hold(self,sample,desired_bank):
        v=max(sample.tas/3.6,30.);desired=clamp(desired_bank,-self.bank_limit,self.bank_limit);syn=sample.yaw+math.radians(desired/1.6)
        vy=clamp((self.altitude_m-sample.height)/2.0,-2.0,2.0);_,bank,pitch=self.attitude(sample,syn,vy,False,0.0)
        return syn,bank,pitch
    def guide(self,sample,x,y,h):
        if self.prev_yaw is None:self.prev_yaw=sample.yaw
        dyaw=math.degrees(wrap(sample.yaw-self.prev_yaw));self.prev_yaw=sample.yaw
        if self.turned<self.turn_deg-0.01 or self.stage!='入弯压坡度':self.turned+=dyaw
        # throttle simple proportional around target IAS (same family as main run)
        thr=clamp(55.+2.2*(self.speed_target-sample.ias),0.,96.);self.power(thr)
        remaining=self.turn_deg-self.turned
        if self.stage=='入弯压坡度' and remaining<=self.rollout_lead:
            self.stage='提前改出';self.events.append(dict(t=sample.at,event='rollout_trigger',turned=self.turned,remaining=remaining,heading=math.degrees(sample.yaw),bank=math.degrees(sample.roll),ias=sample.ias,alt=sample.height))
        if self.stage=='入弯压坡度':desired=self.bank_cmd
        elif self.stage=='提前改出':
            # counter-roll early; release near wings level then nonlinear heading capture
            desired=-self.counter_bank if math.degrees(sample.roll)>0.5 else 0.0
            if math.degrees(sample.roll)<=0.5:
                self.stage='对准改出';self.events.append(dict(t=sample.at,event='bank_returned_zero',turned=self.turned,heading=math.degrees(sample.yaw),roll=math.degrees(sample.roll),ias=sample.ias,alt=sample.height))
        if self.stage=='对准改出':
            desired=clamp(0.9*(self.turn_deg-self.turned),-25.,25.)
            if abs(self.turn_deg-self.turned)<0.25 and abs(math.degrees(sample.roll))<1.0:self.stable+=DT
            else:self.stable=0
            if self.stable>=1.0:
                self.done=True;self.events.append(dict(t=sample.at,event='captured',turned=self.turned,heading=math.degrees(sample.yaw),roll=math.degrees(sample.roll),ias=sample.ias,alt=sample.height))
        self.note=f'{self.stage} turned={self.turned:.2f}/{self.turn_deg}deg bankcmd={desired:.1f} bank={math.degrees(sample.roll):.1f} IAS={sample.ias:.1f} alt={sample.height:.1f} thr={thr:.0f}'
        return self._bank_hold(sample,desired)

def run(heading,turn_deg,bank_cmd,rollout_lead,counter_bank,speed_target=IAS_TARGET,max_seconds=160.,out=None,altitude_m=H0):
    h=TakeoffHarness(load_afghan_scenario('recorded'),{},max_seconds=max_seconds)
    # 局部验证明确忽略地形：连底层地面高度也设为0，而不只是不检查山峰。
    # 这使H低于机场地形网格数值时仍能进行真正的高空动力学试验。
    h.true_ground=lambda east,north: 0.0
    h.proc=subprocess.Popen(['node',str(ROOT/'simulator'/'dynamic_bridge.js')],stdin=subprocess.PIPE,stdout=subprocess.PIPE,stderr=subprocess.PIPE,text=True,encoding='utf8',bufsize=1,creationflags=getattr(subprocess,'CREATE_NO_WINDOW',0))
    try:
        start=(heading+180)%360
        tas=speed_target*math.exp(altitude_m/18000.)
        h.joy=SimJoystick({'throttle 1, %':55.0,'RPM 1':2220.,'RPM 2':2154.,'gear, %':0.0,'flaps, %':0.0})
        tel=h.node_call(dict(cmd='init',north=0.,east=0.,height=altitude_m,groundHeight=0.,ground=False,yaw=math.radians(start),pitch=0.,roll=0.,ias=speed_target,tas=tas,throttle=55.,flaps=0.,vy=0.,model=MODEL))
        h.telemetry=tel;h.time=tel['time']
        profiles=load_profiles(ROOT/'src'/'flight_v2'/'profiles.json')
        pilot=LocalTurnPilot(profiles,start_heading=start,target_heading=heading,turn_deg=turn_deg,bank_cmd=bank_cmd,rollout_lead=rollout_lead,counter_bank=counter_bank,speed_target=speed_target,altitude_m=altitude_m)
        pilot.takeoff_strip=h.runway;pilot.strip=Runway(0,0,math.radians(start),3200.,H0);pilot.joy=h.joy;pilot.raw=type('Raw',(),{})();pilot.raw.state={}
        sample,state=h.raw_and_sample(tel);pilot.raw.state=state;pilot.ingest(sample,sample.at)
        for _ in range(5):
            h.step_physics((0,0,0),h.joy.throttle,h.joy.flap_target,False);sample,state=h.raw_and_sample(h.telemetry);pilot.raw.state=state;pilot.ingest(sample,sample.at)
        # 本局部试验本来就是空中初始状态；绕过仅针对地面起飞的就绪门槛。
        # 姿态/舵面仍走与真实自动航路相同的 Autopilot.step 和动态JS模型。
        pilot.engaged=True;pilot.target=(1.0,0.0,0.0);pilot.armed_at=sample.at;pilot.reason='局部空中试验已启用'
        pilot.start(h.joy);pilot.phase='空中转弯'
        pilot.last_speed=pilot.previous.ias;pilot.accel=0.0;pilot.started=pilot.previous.at
        if pilot.dt is None:pilot.dt=DT
        rows=[];reason='timeout';lastphase=None;phases=[]
        while h.time<=max_seconds:
            sample,state=h.raw_and_sample(h.telemetry);pilot.raw.state=state
            if sample.at>pilot.previous.at+1e-9:pilot.ingest(sample,sample.at)
            row=h.make_row(pilot,sample,h.telemetry);row['route_t']=round(h.time,3);row['turned_deg']=round(pilot.turned,3);row['roll_cmd_deg']=round(pilot.bank_cmd_deg,2);row['segment']=pilot.stage;rows.append(row)
            if pilot.stage!=lastphase:lastphase=pilot.stage;phases.append(dict(t=row['t'],stage=lastphase,note=pilot.note))
            if h.telemetry['crashed']:reason='crashed';break
            if pilot.done:reason='heading_captured';break
            if pilot.turned>turn_deg+35:reason='excessive_overshoot_timeout';break
            outaxes=pilot.step()
            if outaxes is not None:applied=h.joy.send(outaxes);pilot.feedback(applied)
            h.joy.advance(DT);h.step_physics(applied if outaxes is not None else h.joy.axes,h.joy.throttle,h.joy.flap_target,False)
        # metrics
        res=dict(heading=heading,start_heading=start,turn_deg=turn_deg,reason=reason,duration=round(h.time,2),bank_cmd=bank_cmd,rollout_lead=rollout_lead,counter_bank=counter_bank,speed_target=speed_target,altitude_m=altitude_m,
                 events=pilot.events,phases=phases,trace=rows)
        return res
    finally:
        try:h.proc.stdin.close()
        except Exception:pass
        try:h.proc.terminate()
        except Exception:pass

if __name__=='__main__':
    ap=argparse.ArgumentParser();ap.add_argument('--heading',type=float,default=0.);ap.add_argument('--turn',type=float,default=180.);ap.add_argument('--bank',type=float,default=67.);ap.add_argument('--rollout-lead',type=float,default=7.);ap.add_argument('--counter-bank',type=float,default=30.);ap.add_argument('--speed-target',type=float,default=600.);ap.add_argument('--altitude',type=float,default=H0);ap.add_argument('--out',default='out/local_turn_test.json');ap.add_argument('--max-seconds',type=float,default=160.);a=ap.parse_args()
    r=run(a.heading,a.turn,a.bank,a.rollout_lead,a.counter_bank,a.speed_target,a.max_seconds,altitude_m=a.altitude);out=HERE/a.out;out.parent.mkdir(parents=True,exist_ok=True);out.write_text(json.dumps(r,ensure_ascii=False,allow_nan=False),encoding='utf8');print('reason',r['reason'],'dur',r['duration'],'events',r['events']);print('saved',out)
