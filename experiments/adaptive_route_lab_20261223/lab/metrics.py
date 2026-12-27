"""Metrics shared by the experiment runner, report and viewer."""
import bisect
import math


def compare(plan, result):
    P = plan['points']
    ss = [p['s'] for p in P]
    trace = result['trace']
    horiz, vert = [], []
    for row in trace[::5]:
        # Ground roll / takeoff roll / rollout do not track the airborne path
        # reference; exclude them from plan-vs-sim airborne fidelity metrics.
        if row['phase'] in ('启动', '滑跑', '一边', '刹车', '停稳'):
            continue
        s = row.get('path_s', 0.0)
        i = min(len(P) - 1, bisect.bisect_left(ss, s))
        q = P[i]
        horiz.append(math.hypot(row['east'] - q['east'], row['north'] - q['north']))
        vert.append(row['height'] - q['altitude'])
    phases = []
    seen = set()
    for row in trace:
        if row['phase'] not in seen:
            seen.add(row['phase'])
            phases.append(dict(phase=row['phase'], time=row['t']))
    air = [r for r in trace if r['phase'] not in ('刹车', '停稳')]
    enroute = [r for r in trace if r['phase'] in ('航线', '一边', '滑跑', '启动')]
    cruise_agl = [r['agl'] for r in trace if r['phase'] == '航线' and not r['ground']
                  and r['agl'] is not None]
    throttle_air = [r['throttle'] for r in air]
    terrain_rows = [p for p in P if p.get('tag') in ('enroute', 'bomb_run', 'return', 'energy_turn', 'prep')
                    and p.get('clearance') is not None]
    # stop position relative to landing aim in along-runway coordinates
    ld = plan['landing']
    h = math.radians(ld['heading_deg'])
    dx = trace[-1]['east'] - ld['threshold'][0] if trace else 0.0
    dy = trace[-1]['north'] - ld['threshold'][1] if trace else 0.0
    stop_x = dx * math.sin(h) + dy * math.cos(h)
    aim_x = math.hypot(ld['aim'][0] - ld['threshold'][0], ld['aim'][1] - ld['threshold'][1])
    return dict(
        reason=result['reason'], duration=result['duration'],
        final_phase=result.get('final_phase'),
        phases=phases,
        path_length_km=round(plan['path_length_m'] / 1000.0, 2),
        energy_turns=plan['energy_turns'],
        planned_min_clearance_m=round(min(p['clearance'] for p in terrain_rows), 1) if terrain_rows else None,
        sim_min_agl_cruise_m=round(min(cruise_agl), 1) if cruise_agl else None,
        sim_max_bank_deg=round(max(abs(r['roll']) for r in trace), 1) if trace else None,
        sim_max_ias_kmh=round(max(r['ias'] for r in trace), 1) if trace else None,
        sim_mean_throttle_pct=round(sum(r['throttle'] for r in trace) / len(trace), 1) if trace else None,
        sim_median_throttle_pct=round(sorted(r['throttle'] for r in trace)[len(trace) // 2], 1) if trace else None,
        sim_mean_air_throttle_pct=round(sum(throttle_air) / len(throttle_air), 1) if throttle_air else None,
        sim_near_full_throttle_pct=(round(100.0 * sum(1 for x in enroute if x['throttle'] >= 85.0) / len(enroute), 1)
                                    if enroute else None),
        planned_near_full_throttle_pct_before_decel=plan['energy'].get('near_full_throttle_fraction_before_decel'),
        horiz_avg_m=round(sum(horiz) / len(horiz), 1) if horiz else None,
        horiz_max_m=round(max(horiz), 1) if horiz else None,
        vert_avg_m=round(sum(abs(v) for v in vert) / len(vert), 1) if vert else None,
        vert_max_m=round(max(abs(v) for v in vert), 1) if vert else None,
        stop_x_after_threshold_m=round(stop_x, 1), aim_x_after_threshold_m=round(aim_x, 1),
        stop_minus_aim_m=round(stop_x - aim_x, 1),
        target=plan['target']['name'],
        airfield=plan['landing']['airfield'],
        events=[e for e in result.get('events', []) if e['event'] == 'drop_bomb_series'],
    )
