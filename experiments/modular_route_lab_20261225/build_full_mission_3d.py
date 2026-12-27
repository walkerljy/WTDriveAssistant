"""从最终连续真实 JS 遥测构建离线可交互 3D 回放（无外部依赖）。

输入：out/full_mission/run_full_t80_c120.json
输出：out/full_mission/full_mission_3d.html + trace_preview.json(精简)
所有航迹点直接取 JSON trace；不插值成“漂亮轨迹”，时间轴插值只用于帧间显示。
"""
import json, math, sys
from pathlib import Path
import numpy as np

ROOT = Path(__file__).resolve().parents[2]
HERE = Path(__file__).resolve().parent
OLD = ROOT / 'experiments' / 'adaptive_route_lab_20261223'
for p in (ROOT, OLD, HERE):
    if str(p) not in sys.path:
        sys.path.insert(0, str(p))
from lab.terrain import Terrain
from lab.departure_search import terrain_at


def build(run_path=None, out_html=None):
    run_path = Path(run_path) if run_path else HERE / 'out/full_mission/run_circle_R4000_s250_flap300.json'
    out_html = Path(out_html) if out_html else HERE / 'out/full_mission/full_mission_3d.html'
    r = json.loads(run_path.read_text(encoding='utf8'))
    tr = r['trace']; m = r['program']['return_mission']; ev = {e['name']: e for e in m['events']}
    to = r['crossing_at_P']
    b = r['program']['chronology']; ba = {e['event']: e for e in b}
    tD = ev['D_turn_started_left']['t']; tE = ev['E_captured_begin_EF']['t']; tF = ev['F_reached']['t']; tG = ev['G_reached']['t']; tflare = ev['flare_started']['t']; ttd = ev['touchdown_on_runway_brake_started']['t']
    tB = ba['preroll_started']['t']
    liftoff_t = next(q['t'] for q in tr if not q['ground'])
    tA = to['t'] + 105.0  # ProgramPilot 在 route_time>=105 的首个 20Hz 控制帧启动 A→B 程序
    circle_start = ev.get('circle_started')
    circle_exit = ev.get('circle_exit_at_lap')
    phases_def = [
        ('起飞滑跑 · 松刹车→离地', 0.0, liftoff_t, '#5eead4', '真实 JS 地面滑跑，自动油门96%，速度到抬轮门限由模型离地。'),
        ('离地→TO→离场→自动A', liftoff_t, tA, '#7dd3fc', '真实姿态内环；TO固定点在跑道延长线上，后段沿用已验证的离场控制序列。'),
        ('A→B 去程受限绷紧绳', tA, tB, '#fbbf24', '从实际A状态在线重算B切点与LP剖面；自动油门先800，B前10km目标600 km/h。'),
        ('B转向→005°轰炸平飞→D', tB, tD, '#fb7185', '真实JS滚转/提前改出，飞越记录目标区域；无武器投放。'),
        ('D→E 返航2 km左回转', tD, tE, '#e879f9', '用实际D状态，负坡度指令左转约177°，提前改出后交接。'),
        ('E→F 返航绷紧绳', tE, tF, '#34d399', '从实际E状态在线重算至选定F，规划净空120m；优先减速圈分支：E→F自动油门目标800，不提前阶梯降速。'),
    ]
    if circle_start and circle_exit:
        phases_def.append((f'F处 R={m["circle"]["radius_target_m"]/1000:g} km 减速圈', tF, circle_exit['t'], '#a78bfa', f'真实JS从实际F相切进入，{m["circle"]["direction"]}一圈，目标IAS {m["circle"]["target_speed_ias"]:.0f}；真实完成减速后才在本圈末退出。'))
    phases_def += [
        ('F→G 地形感知下降', circle_exit['t'] if circle_exit else tF, tG, '#60a5fa', '从圈出口实际状态朝G点转弯下降，参考面对准当前位置到G的方向；实际因慢车+无襟翼再次加速，偏热。'),
        ('G→5°进近→拉平', tG, tflare, '#facc15', 'G后指令5°下滑，对准跑道中线；低于18m AGL 转拉平，速度门限下选100%襟翼。'),
        ('拉平→接地', tflare, ttd, '#fde68a', '用拉平律收小下沉率，等待真实JS地面接触。'),
        ('接地刹车→跑道内停稳', ttd, r['duration_s'], '#f97316', '地面模型积分：油门0、杆舵回中、持续brake=true，直到IAS≈0.4。'),
    ]
    phases = []
    for i, (name, t0, t1, color, desc) in enumerate(phases_def):
        pts = []
        for q in tr:
            if q['t'] + 1e-7 < t0 or q['t'] > t1 + 1e-7:
                continue
            # 边界帧只归前一段，保证回放线连续且无重复。
            if i > 0 and q['t'] < t0 - 1e-7:
                continue
            if i + 1 < len(phases_def) and q['t'] >= t1 - 1e-7:
                continue
            pts.append([round(q['t'], 3), round(q['east'], 2), round(q['north'], 2), round(q['altitude'], 2), round(q['agl'], 2),
                        round(q['ias'], 2), round(q['tas'], 2), round(q['gamma_deg'], 3), round(q['roll_deg'], 2), round(q['pitch_deg'], 2),
                        round(q['throttle'], 1), round(q['gear'], 1), round(q['flaps'], 1), 1 if q['ground'] else 0])
        phases.append(dict(id=i, name=name, t0=t0, t1=t1, color=color, desc=desc, points=pts))
    # 确保最后一行恰好在末尾航迹中（边界处理可能把等于t1的最后一帧排入下一段；最后一段取到end）。
    # 检查首尾覆盖，打印给调用者。
    assert abs(phases[0]['points'][0][0] - tr[0]['t']) < 0.01
    # 最后一段最后一个点是 trace 的末帧 t=1006.7，而上界 duration_s 同值；上面排除条件是 i+1<len，所以不排除。
    assert abs(phases[-1]['points'][-1][0] - tr[-1]['t']) < 0.01
    print('phase rows', [len(p['points']) for p in phases], 'sum', sum(len(p['points']) for p in phases), 'trace', len(tr))

    # 地形：仍用 air_afghan 高程网格做局部显示；跑道附近只做视觉压平，不用于物理。
    terrain = Terrain('air_afghan')
    lo = np.array([33000.0, -59000.0]); hi = np.array([58000.0, 31000.0]); cols, rows = 61, 131
    ee, nn = np.meshgrid(np.linspace(lo[0], hi[0], cols), np.linspace(lo[1], hi[1], rows))
    raw = terrain_at(terrain, ee, nn); display = raw.copy()
    af = r['target'] if False else None
    # 与 takeoff_lab 的 recorded 场景一致：中心/朝向/长度来自该场景；仅显示。
    center = (41588.6, -52899.4); elev = 1969.0; heading = 345.3; length = 3200.0
    rh = math.radians(heading); sx, sy = math.sin(rh), math.cos(rh)
    de, dn = ee - center[0], nn - center[1]; along, cross = de * sx + dn * sy, de * sy - dn * sx
    outside = np.hypot(np.maximum(np.abs(along) - length / 2, 0), np.maximum(np.abs(cross) - 100, 0))
    w = np.clip(1 - outside / 1800.0, 0, 1); display -= w * np.maximum(0, display - elev)

    # 记录各段位置的关键点（取实际遥测，不把名义点当实际到达点）
    def pt(t, off=0):
        q = min(tr, key=lambda q: abs(q['t'] - t))
        return [round(q['east'] + off, 2), round(q['north'], 2), round(q['altitude'], 2)]
    Apos = r['program']['A_actual']
    markers = [
        dict(key='TO', label='TO 固定交接', t=to['t'], e=round(to['east'], 1), n=round(to['north'], 1), alt=round(to['altitude'], 1), color='#e6f1ff'),
        dict(key='A', label='A 实际自动交接', t=tA, e=round(Apos['east'], 2), n=round(Apos['north'], 2), alt=round(Apos['altitude'], 2), color='#fde68a'),
        dict(key='D', label='D 飞越记录目标区域', t=tD, e=round(ev['D_turn_started_left']['east'], 2), n=round(ev['D_turn_started_left']['north'], 2), alt=round(ev['D_turn_started_left']['altitude'], 2), color='#fda4af'),
        dict(key='E', label='E 返航绳起点', t=tE, e=round(ev['E_captured_begin_EF']['east'], 2), n=round(ev['E_captured_begin_EF']['north'], 2), alt=round(ev['E_captured_begin_EF']['altitude'], 2), color='#f0abfc'),
        dict(key='F', label='F 返航高交接', t=tF, e=round(ev['F_reached']['east'], 2), n=round(ev['F_reached']['north'], 2), alt=round(ev['F_reached']['altitude'], 2), color='#6ee7b7'),
        dict(key='G', label='G 高于跑道200 m', t=tG, e=round(ev['G_reached']['east'], 2), n=round(ev['G_reached']['north'], 2), alt=round(ev['G_reached']['altitude'], 2), color='#93c5fd'),
        dict(key='FLARE', label='拉平', t=tflare, e=round(ev['flare_started']['east'], 2), n=round(ev['flare_started']['north'], 2), alt=round(ev['flare_started']['altitude'], 2), color='#fde68a'),
        dict(key='TD', label='接地/刹车', t=ttd, e=round(ev['touchdown_on_runway_brake_started']['east'], 2), n=round(ev['touchdown_on_runway_brake_started']['north'], 2), alt=1969.0, color='#fdba74'),
        dict(key='STOP', label='跑道内停稳', t=r['duration_s'], e=round(tr[-1]['east'], 2), n=round(tr[-1]['north'], 2), alt=1969.0, color='#fb923c'),
    ]
    if circle_exit:
        markers.append(dict(key='CIRCLE_EXIT', label='减速圈出口≈F', t=circle_exit['t'], e=round(circle_exit['east'], 2),
                            n=round(circle_exit['north'], 2), alt=round(circle_exit['altitude'], 2), color='#c4b5fd'))
    # runway endpoints S/N from known recorded geometry
    S = [41994.61, -54447.03]; N = [41182.6, -51351.7]

    summary = dict(
        duration_s=r['duration_s'], rows=len(tr), reason=r['reason'], crashed=bool(r['final_telemetry']['crashed']),
        final_ias=round(r['final_telemetry']['ias'], 3), final=[round(tr[-1]['east'], 2), round(tr[-1]['north'], 2), 1969.0],
        stop_along=round(tr[-1]['along_m'], 2), stop_cross=round(tr[-1]['cross_m'], 2),
        liftoff_t=round(liftoff_t, 2), liftoff_ias=next(q['ias'] for q in tr if not q['ground']),
        D_t=round(tD, 2), D_dist_target=round(ba['virtual_bomb_end_crossed']['distance_to_target_horizontal_m'], 2),
        E_t=round(tE, 2), F_t=round(tF, 2), G_t=round(tG, 2), flare_t=round(tflare, 2), td_t=round(ttd, 2),
        td_ias=round(ev['touchdown_on_runway_brake_started']['ias'], 2), td_along=round(ev['touchdown_on_runway_brake_started']['along_m'], 2),
        td_cross=round(ev['touchdown_on_runway_brake_started']['cross_m'], 2), rollout_s=round(r['duration_s'] - ttd, 2),
        rollout_m=round(ev['touchdown_on_runway_brake_started']['along_m'] - tr[-1]['along_m'], 2),
        max_ias=round(max(q['ias'] for q in tr), 2), max_abs_roll=round(max(abs(q['roll_deg']) for q in tr), 2),
        F=dict(east=round(ev['F_reached']['east'], 2), north=round(ev['F_reached']['north'], 2), altitude=round(ev['F_reached']['altitude'], 2), ias=round(ev['F_reached']['ias'], 2)),
        G=dict(east=round(ev['G_reached']['east'], 2), north=round(ev['G_reached']['north'], 2), altitude=round(ev['G_reached']['altitude'], 2), ias=round(ev['G_reached']['ias'], 2), dist_point=round(math.hypot(ev['G_reached']['east'] - 40979.5682, ev['G_reached']['north'] + 50577.929), 1)),
        touchdown_heading=round(ev['touchdown_on_runway_brake_started']['heading'], 2),
        circle=dict(direction=m.get('circle', {}).get('direction'), radius_target_m=m.get('circle', {}).get('radius_target_m'),
                    target_ias=m.get('circle', {}).get('target_speed_ias'), duration_s=round((circle_exit['t'] - circle_start['t']), 2) if circle_exit else None,
                    exit_t=round(circle_exit['t'], 2) if circle_exit else None, exit_ias=round(circle_exit['ias'], 2) if circle_exit else None,
                    exit_east=round(circle_exit['east'], 2) if circle_exit else None, exit_north=round(circle_exit['north'], 2) if circle_exit else None),
    )
    data = dict(title='IL-28 · 阿富汗记录任务全流程', subtitle='真实JS离线闭环 | 起飞→目标区域→返航→接地→滑停',
        duration_s=r['duration_s'], phases=phases, markers=markers, summary=summary,
        terrain=dict(bounds=[lo.tolist(), hi.tolist()], cols=cols, rows=rows, heights=np.round(display, 1).tolist(), raw_min=round(float(raw.min()), 1), raw_max=round(float(raw.max()), 1), base=round(float(raw.min()), 1), exag=5.5),
        runway=dict(S=S, N=N, center=list(center), elevation=elev, length=length, heading=heading),
        notes=[
            '本页轨迹逐帧取自 simulator/dynamic_bridge.js + src/flight_v2 IL-28 的连续离线联仿，无风、无游戏/8111/vJoy连接、无武器。',
            '这是“到达目标区域并返航”，不是命中或投弹验证。',
            '最新配置：R=4 km圈，圈内目标IAS250，33%襟翼最大放出速度300 km/h，F→G目标250。本页从实际F IAS679.1/H3296.6右转相切进圈，1整圈194.60 s，减到IAS245.47后退圈；高度3291.4~3299.6 m、半径3901~4242 m、实际最大坡57.47°，圈内稳定。',
            '33%襟翼在IAS299.74开始放出，IAS283.86达到33%；G时IAS286.81、拉平开始262.23、接地239.80，满襟翼100%。首次接地后有约0.38 m的小弹跳，3.05 s后重新接地并刹车至停稳；最终ground=true、crashed=false，总时长1145.10 s，停在距S端607.10 m、横向+0.91 m。',
            '进近目标设定：G→拉平前IAS250、拉平后235；最新实际仍高于设定但在最后一圈降得更低。旧“圈目标270且未改300门槛”的241 km/h接地曾因接地后弹跳至8.18 m、二次下沉5.40 m/s>5而坠机，专用动画说明了该次失败。',
            '严格规则验收仍有偏差：F→G实际γ最低−9.06°、全程路径平均8.009°；G→拉平平均约5.03°但G后前段仍从−8°过渡。E→F实际瞬时γ约−5.91°~+6.10°（规划±5°）。',
            'E→F规划净空120m，真实轨迹横向±100m swath最低净空约108.8m（≥80m）。F→G仍有过渡偏差：实际IAS245.5→286.8，γ最低约−9.19°，所以“圈成功”不等于整个进近严格合格。',
            '跑道3200m是旧场景合成值；标高1969m沿用场景，日志地面读数约1971m。3D地形是局部显示网格，垂直夸张×5.5，不用于判定。'
        ])
    template = (HERE / 'full_mission_3d_template.html').read_text(encoding='utf8')
    html = template.replace('__VIEWER_DATA__', json.dumps(data, ensure_ascii=False, separators=(',', ':')).replace('</', '<\\/'))
    out_html.parent.mkdir(parents=True, exist_ok=True); out_html.write_text(html, encoding='utf8')
    slim = dict(run_json=str(run_path.relative_to(HERE)).replace('\\', '/'), summary=summary, phases=[{k: v for k, v in p.items() if k not in ('points',)} | {'n_points': len(p['points'])} for p in phases], notes=data['notes'])
    (out_html.parent / 'full_mission_summary.json').write_text(json.dumps(slim, ensure_ascii=False, indent=2), encoding='utf8')
    print('saved', out_html, 'bytes', out_html.stat().st_size)
    print('summary', json.dumps(summary, ensure_ascii=False))


if __name__ == '__main__':
    import argparse
    ap = argparse.ArgumentParser(); ap.add_argument('--run', default=None); ap.add_argument('--out', default=None); a = ap.parse_args(); build(a.run, a.out)
