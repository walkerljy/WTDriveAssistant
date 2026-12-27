"""按用户新规则进行真实JS自动化联仿验证。

程序链：JS起飞到P → 执行自动A所在离场搜索轨迹至t=105s → 从实际A在线求
“到轰炸入口005°切线的R=2km左转弧”上游端点B → LP生成A→B受限绷紧绳 →
自动油门：距B10km以前目标800km/h IAS，其后至轰炸结束目标600 → 跟踪并验证。
无人工在线干预；失败保留真实原因与轨迹。
"""
import argparse,json,math,sys,time
from pathlib import Path
import numpy as np
from scipy.optimize import brentq

ROOT=Path(__file__).resolve().parents[2];HERE=Path(__file__).resolve().parent
for p in (ROOT,HERE,ROOT/'experiments'/'adaptive_route_lab_20261223'):
    if str(p) not in sys.path:sys.path.insert(0,str(p))
from cone_route_sim import ConeRoutePilot,ConeRouteHarness
from taut_planner import taut_profile
from src.flight_v2.geometry import clamp,wrap

G=9.81;R_ARC=2000.0;BOMB_HEADING=5.0

def tangent_point_and_heading(A,bomb):
    C=np.array([bomb['entry']['east'],bomb['entry']['north']]);hr=math.radians(BOMB_HEADING)
    O=C+R_ARC*np.array([-math.cos(hr),math.sin(hr)])
    def Bpt(dd):
        hb=BOMB_HEADING+dd;r=math.radians(hb);return O+R_ARC*np.array([math.cos(r),-math.sin(r)]),hb
    def f(dd):
        p,hb=Bpt(dd);br=math.degrees(math.atan2(p[0]-A['east'],p[1]-A['north']))%360
        return (br-hb+180)%360-180
    delta=brentq(f,.01,90.0)
    p,hb=Bpt(delta)
    return dict(east=float(p[0]),north=float(p[1]),altitude=float(bomb['bombing_altitude_msl_m']),heading_deg=float(hb)),delta,O,C

class ProgramPilot(ConeRoutePilot):
    PREROLL_LEAD_M = 0.0
    ROLLOUT_LEAD_DEG = 0.15
    ROLLOUT_COUNTER_BANK_DEG = 30.0
    def __init__(self,*a,**kw):
        super().__init__(*a,**kw)
        self.program_info=None;self.done_reason=None;self.plan_ctx=None;self.prof_data=None
        self.rollout_active=False
        self.segment='起飞→P'

    def guide(self,sample,x,y,h):
        if not self.route_started:
            p=self.waypoint;dx,dy=sample.east-p['east'],sample.north-p['north'];along_delta=dx*math.sin(self.strip.heading)+dy*math.cos(self.strip.heading)
            if along_delta < -1e-6:return super(ConeRoutePilot,self).guide(sample,x,y,h) if False else super().guide(sample,x,y,h)
            self.route_started=True;self.route_t0=sample.at;self.phase='离场衔接'
            self.crossing_state=dict(t=sample.at,east=sample.east,north=sample.north,altitude=sample.height,ias=sample.ias,tas=sample.tas,yaw_deg=math.degrees(sample.yaw),gamma_deg=math.degrees(math.atan2(sample.vy,max(sample.tas/3.6,1))),roll_deg=math.degrees(sample.roll),gear=sample.gear,flaps=sample.flaps)
        self.route_time=sample.at-self.route_t0
        if self.plan_ctx is None:
            if self.route_time < 105.0-1e-9:
                idx=min(len(self.actions)-1,int((self.route_time+1e-7)//5.0));bank,gamma=self.actions[idx]['bank_deg'],self.actions[idx]['gamma_deg']
                self.segment=f'P→自动A(t105)·动作{idx}';self.phase='离场衔接';self.power(96.);self.note=f'route t {self.route_time:.2f}s bank{bank:+.0f} gamma{gamma:.1f}'
                return self.command_bank_gamma(sample,bank,gamma)
            self._start_program(sample)
        if self.plan_ctx is None:return self.command_bank_gamma(sample,0,0)
        return self._guide_program(sample)

    def _start_program(self,sample):
        """All geometric choices below are computed from actual state and fixed mission data."""
        A=dict(east=sample.east,north=sample.north,altitude=sample.height,ias=sample.ias,tas=sample.tas,gamma=math.degrees(math.atan2(sample.vy,max(sample.tas/3.6,1.0))),heading=math.degrees(sample.yaw))
        B,delta,O,C=tangent_point_and_heading(A,self.route_plan['bomb'])
        prof=taut_profile(self.terrain,A,B)
        self.program_info=dict(A_actual=A,A_nominal_source=self.route_plan['auto']['A'],B_arc=B,arc_delta_deg=delta,arc_center=[float(O[0]),float(O[1])],R_arc_m=R_ARC,arc_length_m=R_ARC*math.radians(delta),planner_feasible=prof['feasible'],bomb=self.route_plan['bomb'],speed_policy='target IAS 800 until s_B-10km, then 600 through arc+entry+target',chronology=[])
        if not prof['feasible']:
            self.done_reason='taut_LP_infeasible';return
        # profile numeric arrays retained in pilot, concise summary in output
        self.prof_data=prof;D=prof['D'];self.program_info.update(D_AB_m=D,course_deg=prof['course_deg'],peak=prof['peak_altitude_m'],contacts=prof['contact_count'])
        self.segment='A→B绷紧绳';self.phase='自动绷紧绳+自动油门'
        target=self.route_plan['bomb']['target'];self.plan_ctx=dict(B=B,D=D,crs=math.radians(prof['course_deg']),ux=prof['ux'],uy=prof['uy'])

    def _guide_program(self,sample):
        p=self.plan_ctx;B=p['B'];prof=self.prof_data;D=p['D'];s=(sample.east-self.program_info['A_actual']['east'])*p['ux']+(sample.north-self.program_info['A_actual']['north'])*p['uy'];v=max(sample.tas/3.6,30.0)
        if self.segment=='A→B绷紧绳':
            remaining=D-s
            if self.PREROLL_LEAD_M>0 and remaining<=self.PREROLL_LEAD_M and remaining>=-100.0:
                phi=math.degrees(math.atan(v*v/(G*R_ARC)));self.bank_limit=76.0
                self.program_info['chronology'].append(dict(event='preroll_started',t=sample.at,east=sample.east,north=sample.north,altitude=sample.height,ias=sample.ias,heading=math.degrees(sample.yaw),bank=math.degrees(sample.roll),remaining_to_B_m=remaining,target_bank=-min(phi,76.0)))
                self.segment='2km左转弧';self.phase='提前压坡度入弯'
            # continue this same call in arc branch if just triggered
        if self.segment=='A→B绷紧绳':
            if s>=D:
                self.program_info['chronology'].append(dict(event='reached_B_tangent',t=sample.at,east=sample.east,north=sample.north,altitude=sample.height,ias=sample.ias,heading=math.degrees(sample.yaw),gamma=math.degrees(math.atan2(sample.vy,v)),s=s))
                self.segment='2km左转弧';self.phase='R=2km左转弧';self.bank_limit=76.0
            else:
                i=min(len(prof['H'])-2,max(0,int(s/prof['ds'])))
                frac=max(0,min(1,(s-prof['s'][i])/prof['ds']));href=prof['H'][i]*(1-frac)+prof['H'][i+1]*frac
                # reference flight-path angle at current section
                gamref=math.radians(float(prof['gamma_deg'][i]))
                vy=v*math.tan(gamref)+clamp((href-sample.height)/2.5,-3.0,3.0)
                target_speed=600.0 if D-s<=10000.0 else 800.0
                thr=clamp(55.0+2.2*(target_speed-sample.ias),0.0,96.0)
                self.power(thr);crs=p['crs'];_,bank,pitch=self.attitude(sample,crs,vy,False,0.0)
                self.note=f'taut s={s:.0f}/{D:.0f}m Href={href:.1f} actual={sample.height:.1f} gammaRef={math.degrees(gamref):.2f} speedTgt={target_speed:.0f} thrCmd={thr:.0f}'
                return crs,bank,pitch
        if self.segment=='2km左转弧':
            # level turn, radius target R; bank from current TAS, left turn negative bank.
            phi=math.degrees(math.atan(v*v/(G*R_ARC)));desired_bank=-min(phi,76.0)
            target_speed=600.0
            thr=clamp(55.0+2.2*(target_speed-sample.ias),0.0,96.0);self.power(thr)
            vy=clamp((B['altitude']-sample.height)/2.0,-3.0,3.0)
            err=math.degrees(wrap(math.radians(BOMB_HEADING)-sample.yaw))
            self.note=f'arc R2000 target bank {desired_bank:.1f}deg, IAS {sample.ias:.1f}, hdgErr {err:.2f}deg, alt {sample.height:.1f}'
            if not self.program_info.get('crossed_B_plane') and s>=D:
                self.program_info['crossed_B_plane']=True
                self.program_info['chronology'].append(dict(event='crossed_B_plane',t=sample.at,east=sample.east,north=sample.north,altitude=sample.height,ias=sample.ias,heading=math.degrees(sample.yaw),bank=math.degrees(sample.roll),desired_bank=desired_bank))
            if err>=-self.ROLLOUT_LEAD_DEG:
                self.program_info['chronology'].append(dict(event='arc_heading_captured',t=sample.at,east=sample.east,north=sample.north,altitude=sample.height,ias=sample.ias,heading=math.degrees(sample.yaw),bank=math.degrees(sample.roll),target_bank=desired_bank))
                self.segment='轰炸平飞 C→T';self.phase='005°轰炸平飞';self.bank_limit=30.0
                self.rollout_active=True
            else:
                return self.command_bank_gamma(sample,desired_bank,0.0,gamma_feedback=vy)
        if self.segment=='轰炸平飞 C→T':
            thr=clamp(55.0+2.2*(600.0-sample.ias),0.0,96.0);self.power(thr)
            vy=clamp((B['altitude']-sample.height)/2.0,-2.0,2.0)
            if self.rollout_active:
                if math.degrees(sample.roll) >= -0.5:
                    self.rollout_active=False
                    self.program_info['chronology'].append(dict(event='rollout_bank_zero',t=sample.at,east=sample.east,north=sample.north,heading=math.degrees(sample.yaw),bank=math.degrees(sample.roll),altitude=sample.height))
                else:
                    self.note=f'主动反向滚转改出：目标+{self.ROLLOUT_COUNTER_BANK_DEG:.0f}°，当前坡{math.degrees(sample.roll):.1f}°'
                    return self.command_bank_gamma(sample,self.ROLLOUT_COUNTER_BANK_DEG,0.0,gamma_feedback=vy)
            crs=math.radians(BOMB_HEADING);_,bank,pitch=self.attitude(sample,crs,vy,False,0.0)
            self.note=f'bomb-level target600 IAS {sample.ias:.1f} alt {sample.height:.1f}'
            bomb=self.route_plan['bomb'];Craw=bomb['entry']
            along_from_entry=(sample.east-Craw['east'])*math.sin(math.radians(BOMB_HEADING))+(sample.north-Craw['north'])*math.cos(math.radians(BOMB_HEADING))
            if along_from_entry>=5000.0:
                tgt=bomb['target'];self.program_info['chronology'].append(dict(event='virtual_bomb_end_crossed',t=sample.at,east=sample.east,north=sample.north,altitude=sample.height,ias=sample.ias,heading=math.degrees(sample.yaw),along_from_entry_m=float(along_from_entry),distance_to_target_horizontal_m=math.hypot(sample.east-tgt['east'],sample.north-tgt['north'])))
                self.done_reason='reached_bomb_end_virtual'
            return crs,bank,pitch
        raise RuntimeError('bad program segment')

def main():
    ap=argparse.ArgumentParser();ap.add_argument('--out',default='out/auto_program_test/run_v1.json');ap.add_argument('--max-seconds',type=float,default=950.);ap.add_argument('--preroll-lead',type=float,default=0.0,help='距B还有多少米开始提前压坡度（0=到B才压）');ap.add_argument('--rollout-lead-deg',type=float,default=0.15,help='提前改出：距目标航向还差多少度时触发');ap.add_argument('--rollout-counter-bank',type=float,default=30.0);args=ap.parse_args()
    probe=json.loads((HERE/'out'/'departure_direction_probe'/'gate_mode_cap5_free_b000.json').read_text(encoding='utf8'))
    route_plan=dict(bomb=json.loads((HERE/'out'/'bomb_run_plan_RECORDED_T1.json').read_text(encoding='utf8')),auto=json.loads((HERE/'out'/'auto_taut_plan.json').read_text(encoding='utf8'))['chosen'])
    h=ConeRouteHarness(__import__('takeoff_lab').load_afghan_scenario('recorded'),{},max_seconds=args.max_seconds)
    class TunedProgramPilot(ProgramPilot):
        PREROLL_LEAD_M=args.preroll_lead
        ROLLOUT_LEAD_DEG=args.rollout_lead_deg
        ROLLOUT_COUNTER_BANK_DEG=args.rollout_counter_bank
    res=h.run_route(probe['commands'],stage='program',route_plan=route_plan,max_seconds=args.max_seconds,pilot_cls=TunedProgramPilot)
    out=HERE/args.out;out.parent.mkdir(parents=True,exist_ok=True);out.write_text(json.dumps(res,ensure_ascii=False,allow_nan=False),encoding='utf8')
    tr=res['trace'];last=tr[-1];print('reason',res['reason'],'duration',res['duration_s'],'rows',len(tr));print('last',{k:last[k] for k in ['t','east','north','altitude','ias','tas','yaw_deg','roll_deg','pitch_deg','gamma_deg','throttle','phase','segment']});
    if res.get('program'):
        q=res['program'];print('Aactual',q['A_actual']);print('Barc',q['B_arc'],'delta',q['arc_delta_deg']);print('chronology',q['chronology'])
    print('saved',out)
if __name__=='__main__':main()
