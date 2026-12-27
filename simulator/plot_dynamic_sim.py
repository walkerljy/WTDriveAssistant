"""Plot a dynamic-sim JSON produced by src/flight_v2/sim_dynamic.py."""
import argparse
import json
import math
from pathlib import Path

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np
from matplotlib.collections import LineCollection
from matplotlib.lines import Line2D
from PIL import Image, ImageEnhance

ROOT = Path(__file__).resolve().parents[1]

COLORS = {
    '启动': '#9aa8b8', '滑跑': '#9aa8b8', '爬升': '#6ec6ff',
    '前往目标': '#ffb347', '返航': '#45d6e8', '程序转弯': '#e879f9',
    '五边': '#9ccc65', '拉平': '#ffd54f', '刹车': '#ff7043', '停稳': '#ff5252',
}
MAJOR = [
    ('起飞 / 爬升', '#6ec6ff'), ('前往目标 / 5 km 平飞', '#ffb347'),
    ('返航 / 进近', '#45d6e8'), ('程序转弯', '#e879f9'),
    ('五边', '#9ccc65'), ('拉平 / 刹车 / 停稳', '#ff7043'),
]


def load_world_xy(snapshot):
    info = snapshot['map_info.json']
    low, high = info['map_min'], info['map_max']
    result = []
    for obj in snapshot['map_obj.json']:
        if obj.get('type') == 'bombing_point':
            result.append((low[0] + obj['x'] * (high[0] - low[0]),
                           high[1] - obj['y'] * (high[1] - low[1])))
    return result


def local_xy(east, north, arrival):
    re, rn, heading = arrival[0], arrival[1], arrival[2]
    dx, dn = east - re, north - rn
    return dn * math.cos(heading) + dx * math.sin(heading), dn * math.sin(heading) - dx * math.cos(heading)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('input', nargs='?', type=Path, default=ROOT / 'flight_records/sim/dynamic_sim.json')
    parser.add_argument('--output', type=Path, default=ROOT / 'flight_records/sim/dynamic_sim_trajectory.png')
    args = parser.parse_args()
    data = json.loads(args.input.read_text(encoding='utf8'))
    rows = data['trace']
    t = np.array([r['t'] for r in rows])
    east = np.array([r['east'] for r in rows])
    north = np.array([r['north'] for r in rows])
    height = np.array([r['height'] for r in rows])
    agl = np.array([r['agl'] if r['agl'] is not None else np.nan for r in rows])
    ias = np.array([r['ias'] for r in rows])
    throttle = np.array([r['throttle'] for r in rows])
    phases = [r['phase'] for r in rows]
    arrival = next(r['arrival'] for r in rows if r.get('arrival'))
    landing_aim = next(r['landing'] for r in rows if r.get('landing') and (r.get('arrival') or r['landing'] != [280.0, 0.0]))

    plt.rcParams['font.sans-serif'] = ['Microsoft YaHei UI', 'Microsoft YaHei', 'SimHei', 'DejaVu Sans']
    plt.rcParams['axes.unicode_minus'] = False
    bg, panel, fg, grid = '#0b1622', '#122131', '#dbe9f4', '#ffffff1c'
    fig = plt.figure(figsize=(16, 10.5), facecolor=bg)
    gs = fig.add_gridspec(3, 2, width_ratios=[1.0, 2.25], height_ratios=[1.15, .85, 1.18],
                          wspace=.18, hspace=.32, left=.035, right=.955, top=.86, bottom=.065)
    ax_map = fig.add_subplot(gs[:, 0])
    ax_alt = fig.add_subplot(gs[0, 1])
    ax_speed = fig.add_subplot(gs[1, 1])
    ax_zoom = fig.add_subplot(gs[2, 1])

    # ---------- map panel ----------
    E0, E1 = east.min() - 800, east.max() + 900
    N0, N1 = north.min() - 900, north.max() + 850
    map_file = ROOT / 'flight_records/planner/map.img'
    if map_file.exists():
        img = Image.open(map_file).convert('RGB')
        info = data['snapshot']['map_info.json']
        low, high = info['map_min'], info['map_max']
        sx, sy = img.width / (high[0] - low[0]), img.height / (high[1] - low[1])
        box = (max(0, int((E0 - low[0]) * sx)), max(0, int((high[1] - N1) * sy)),
               min(img.width, int((E1 - low[0]) * sx)), min(img.height, int((high[1] - N0) * sy)))
        crop = img.crop(box)
        crop = ImageEnhance.Brightness(crop).enhance(1.15)
        crop = ImageEnhance.Contrast(crop).enhance(1.18)
        crop = ImageEnhance.Color(crop).enhance(1.35)
        ax_map.imshow(np.array(crop)[::-1], extent=(E0, E1, N0, N1), origin='lower', alpha=.95, zorder=1)
        ax_map.add_patch(plt.Rectangle((E0, N0), E1 - E0, N1 - N0, facecolor='#08121d', alpha=.12, zorder=1.2))
    else:
        ax_map.set_facecolor(panel)
    ax_map.set_xlim(E0, E1)
    ax_map.set_ylim(N0, N1)
    ax_map.set_aspect('equal', adjustable='box')
    ax_map.set_title('轨迹总览（东 / 北，米）', color=fg, fontsize=13, pad=7, loc='left')
    ax_map.tick_params(colors='#a9bccd', labelsize=8)
    for spine in ax_map.spines.values():
        spine.set_color('#4b6178')

    # runway from arrival threshold in landing direction
    re, rn, rheading, rlength = arrival[:4]
    re2, rn2 = re + math.sin(rheading) * rlength, rn + math.cos(rheading) * rlength
    ax_map.plot([re, re2], [rn, rn2], color='#06131f', lw=7, solid_capstyle='round', zorder=3)
    ax_map.plot([re, re2], [rn, rn2], color='#63b3ff', lw=3.5, solid_capstyle='round', zorder=4)
    ax_map.annotate('跑道', ((re + re2) / 2, (rn + rn2) / 2), xytext=(10, 0), textcoords='offset points',
                    color='#cfe9ff', fontsize=9, weight='bold', zorder=7)

    # trajectory, colored by phase
    points = np.column_stack([east, north])
    step = 3
    idx = list(range(0, len(points) - 1, step)) + [len(points) - 1]
    segments = np.stack([points[idx[:-1]], points[idx[1:]]], axis=1)
    phase_for_segment = [phases[idx[i + 1]] for i in range(len(idx) - 1)]
    ax_map.plot(east, north, color='#04101b', lw=4.4, alpha=.7, zorder=4.5)
    collection = LineCollection(segments, colors=[COLORS.get(p, '#ffffff') for p in phase_for_segment],
                                linewidths=2.25, alpha=.98, zorder=5)
    ax_map.add_collection(collection)

    # targets
    targets = load_world_xy(data['snapshot'])
    chosen = next((tuple(r['target']) for r in rows if r.get('target')), None)
    for i, (te, tn) in enumerate(targets):
        is_chosen = chosen is not None and math.hypot(te - chosen[0], tn - chosen[1]) < 10
        ax_map.scatter([te], [tn], marker='*' if is_chosen else 'D', s=160 if is_chosen else 46,
                       facecolor='#ff4d5a' if is_chosen else '#ff8b8b', edgecolor='#3a0711',
                       linewidth=.8, zorder=8)
        if is_chosen:
            ax_map.annotate('最近目标 2.3 km', (te, tn), xytext=(10, -26), textcoords='offset points',
                            color='#ffd3d6', fontsize=9, ha='left',
                            bbox=dict(facecolor='#24121a', edgecolor='#ff6b78', alpha=.85, boxstyle='round,pad=.25'), zorder=9)

    # key markers
    def first_row(predicate):
        return next(r for r in rows if predicate(r))

    start = rows[0]
    run_start = first_row(lambda r: r['bomb_run'] and r['phase'] == '前往目标')
    drop_event = next(e for e in data['events'] if e['event'] == 'drop_bomb_series')
    drop = drop_event['detail']
    proc = first_row(lambda r: r['phase'] == '程序转弯')
    final = first_row(lambda r: r['phase'] == '五边')
    markers = [
        (start['east'], start['north'], '① 起飞', '#7fe7ff', (-8, 20)),
        (run_start['east'], run_start['north'], '② 进入 5 km 平飞段', '#ffd27a', (-115, 20)),
        (drop['east'], drop['north'], '③ 投弹', '#ff6b6b', (-25, -32)),
        (proc['east'], proc['north'], '④ 程序转弯', '#f0a6ff', (12, -4)),
        (final['east'], final['north'], '⑤ 五边 / 5 km 进近', '#b7e77a', (12, -8)),
    ]
    for me, mn, label, color, offset in markers:
        ax_map.scatter([me], [mn], s=46, color=color, edgecolor='#07121c', linewidth=1, zorder=9)
        ax_map.annotate(label, (me, mn), xytext=offset, textcoords='offset points', color=color, fontsize=8.5,
                        bbox=dict(facecolor='#07131f', edgecolor=color, alpha=.82, boxstyle='round,pad=.22'), zorder=10)

    # legend for phases on map
    handles = [Line2D([0], [0], color=c, lw=3, label=l) for l, c in MAJOR]
    legend = ax_map.legend(handles=handles, loc='lower right', fontsize=8, frameon=True, facecolor='#07131fee',
                           edgecolor='#3b5369', labelcolor=fg, borderpad=.6, handlelength=1.8)
    legend.set_zorder(20)

    # ---------- dark styling helper ----------
    def style(ax, title):
        ax.set_facecolor(panel)
        ax.set_title(title, color=fg, fontsize=12, loc='left', pad=8)
        ax.tick_params(colors='#a9bccd', labelsize=8.5)
        ax.grid(color=grid, lw=.7)
        for spine in ax.spines.values():
            spine.set_color('#40566c')

    # phase span shading
    phase_changes = data['phases']
    spans = []
    for i, entry in enumerate(phase_changes):
        start_t = entry['time']
        end_t = phase_changes[i + 1]['time'] if i + 1 < len(phase_changes) else data['duration']
        spans.append((start_t, end_t, entry['phase']))
    for ax in (ax_alt, ax_speed):
        for s, e, ph in spans:
            ax.axvspan(s, e, color=COLORS.get(ph, '#ffffff'), alpha=.055, lw=0)
        ax.set_xlim(0, data['duration'])

    # ---------- altitude ----------
    style(ax_alt, '高度与雷达高度')
    ax_alt.plot(t, height, color='#6ec6ff', lw=1.6, label='海拔 H（8111/m）')
    ax_alt.plot(t, agl, color='#ffb347', lw=1.5, label='雷达高度 AGL（8111/m）')
    ax_alt.axhline(50, color='#ff6b81', lw=.9, ls='--', alpha=.9)
    ax_alt.text(5, 58, '50 m：以下改用雷达高度', color='#ff9aaa', fontsize=8, ha='left')
    ax_alt.set_ylabel('米', color='#a9bccd')
    ax_alt.legend(loc='upper left', fontsize=8, framealpha=.35, facecolor=panel, edgecolor='#40566c', labelcolor=fg)
    ax_alt.set_ylim(0, max(height.max(), 100) * 1.10)
    for entry in phase_changes:
        if entry['phase'] in ('程序转弯', '五边', '刹车', '停稳'):
            ax_alt.axvline(entry['time'], color=COLORS.get(entry['phase'], '#fff'), alpha=.45, lw=.8, ls=':')

    # ---------- speed / throttle ----------
    style(ax_speed, '表速与油门指令')
    ax_speed.plot(t, ias, color='#8fd3ff', lw=1.5, label='IAS 表速 km/h')
    ax_speed.axhline(data['options']['speed_limit'], color='#ff7a90', lw=1, ls='--', alpha=.9)
    ax_speed.text(1, data['options']['speed_limit'] + 8, '限速 600', color='#ff9aaa', fontsize=8)
    ax_speed.set_ylabel('km/h', color='#a9bccd')
    ax_speed.set_ylim(0, 650)
    ax_speed.set_xlabel('仿真时间 (s)', color='#a9bccd')
    ax_speed2 = ax_speed.twinx()
    ax_speed2.plot(t, throttle, color='#ffb347', lw=1.2, alpha=.9, label='油门 %')
    ax_speed2.set_ylim(0, 112)
    ax_speed2.set_ylabel('油门 %', color='#e6b266')
    ax_speed2.tick_params(colors='#c8a77a', labelsize=8)
    for spine in ax_speed2.spines.values():
        spine.set_color('#40566c')
    h1, l1 = ax_speed.get_legend_handles_labels()
    h2, l2 = ax_speed2.get_legend_handles_labels()
    ax_speed.legend(h1 + h2, l1 + l2, loc='lower left', fontsize=8, framealpha=.35, facecolor=panel,
                    edgecolor='#40566c', labelcolor=fg)
    ax_speed.annotate('投弹', (drop_event['time'], ias.max() * .93), color='#ff9aa4', fontsize=8, ha='center')
    ax_speed.axvline(drop_event['time'], color='#ff8a9a', lw=.8, ls=':', alpha=.6)

    # ---------- landing zoom ----------
    style(ax_zoom, '着陆段局部放大（跑道坐标，米）')
    runway_l, runway_h = local_xy(re2, rn2, arrival)
    ax_zoom.plot([0, rlength], [0, 0], color='#63b3ff', lw=7, solid_capstyle='butt', alpha=.85, zorder=2)
    ax_zoom.plot([0, rlength], [0, 0], color='#e7f4ff', lw=1, ls='--', alpha=.7, zorder=3)
    # landing-phase trail
    idx_final = [i for i, r in enumerate(rows) if r['phase'] in ('五边', '拉平', '刹车', '停稳')]
    lx, ly, lt = [], [], []
    for i in idx_final:
        x, y = local_xy(rows[i]['east'], rows[i]['north'], arrival)
        if x >= -1800:
            lx.append(x); ly.append(y); lt.append(i)
    for a, b in zip(range(len(lt) - 1), range(1, len(lt))):
        ax_zoom.plot(lx[a:b + 1], ly[a:b + 1], color=COLORS.get(rows[lt[b]]['phase'], '#ffffff'), lw=2.2, zorder=4)
    aim_x, aim_y = landing_aim
    ax_zoom.scatter([aim_x], [aim_y], marker='*', s=190, color='#ffd54f', edgecolor='#4e3700', zorder=7, label=f'随机瞄准落点 ({aim_x:.1f}, {aim_y:.1f})')
    brake = first_row(lambda r: r['phase'] == '刹车')
    bx, by = local_xy(brake['east'], brake['north'], arrival)
    flare = first_row(lambda r: r['phase'] == '拉平')
    wheel = next(r for r in rows if r['t'] >= flare['t'] and r['ground'])
    wx, wy = local_xy(wheel['east'], wheel['north'], arrival)
    stop = rows[-1]
    sx, sy = local_xy(stop['east'], stop['north'], arrival)
    ax_zoom.scatter([bx], [by], marker='v', s=55, color='#ff9e6b', edgecolor='#3a1800', zorder=8, label=f'雷达刹车判定 ({bx:.1f}, {by:.1f})')
    ax_zoom.scatter([wx], [wy], marker='X', s=80, color='#ff6b6b', edgecolor='#300000', zorder=8, label=f'实际触地 ({wx:.1f}, {wy:.1f})')
    ax_zoom.scatter([sx], [sy], marker='s', s=45, color='#9ccc65', edgecolor='#132000', zorder=8, label=f'停稳 ({sx:.1f}, {sy:.1f})')
    fx, fy = local_xy(flare['east'], flare['north'], arrival)
    ax_zoom.scatter([fx], [fy], s=40, color='#ffd54f', zorder=8, label=f'拉平开始 ({fx:.1f}, {fy:.1f})')
    ax_zoom.set_xlim(-1650, 1450)
    ax_zoom.set_ylim(-25, 25)
    ax_zoom.set_xlabel('x：沿着陆方向距跑道入口 (m)', color='#a9bccd')
    ax_zoom.set_ylabel('y：左偏 (m)', color='#a9bccd')
    ax_zoom.legend(loc='upper left', fontsize=7.6, framealpha=.4, facecolor=panel, edgecolor='#40566c',
                   labelcolor=fg, ncol=2, columnspacing=1.1, handletextpad=.4)
    ax_zoom.axvline(0, color='#9bd0ff', lw=.8, ls=':', alpha=.8)
    ax_zoom.text(12, 18.5, '跑道入口 x=0', color='#9bd0ff', fontsize=8)

    # ---------- title / summary ----------
    fig.suptitle('动态航线 · air_ladoga · IL-28 — 当前 8111 快照在 JS 自由试飞模型中的联仿轨迹',
                 color='#f1f7ff', fontsize=17, weight='bold', x=.035, ha='left', y=.974)
    max_bank = max(abs(r['roll']) for r in rows) * 180 / math.pi
    summary = (f"快照 {data['captured_at']}　|　仿真 {data['duration']:.1f} s（{data['duration']/60:.1f} 分钟）　|　"
               f"最近目标 2.3 km → 投弹（预测误差 37 m）→ 返航 → 程序转弯（最大坡度 {max_bank:.1f}°）→ 5 km 五边 → 着陆停稳\n"
               f"油门 96% 巡航 / 600 km/h 限速；进入 5 km 轰炸平飞段后降至攻击速度　|　"
               f"随机瞄准点 x={aim_x:.1f} m, y={aim_y:+.1f} m；实际触地 x={wx:.1f} m（偏长 {wx-aim_x:.0f} m）；拉平起持续按住 C1-10")
    fig.text(.035, .948, summary, color='#a9c2d8', fontsize=9.2, va='top', linespacing=1.45)

    args.output.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(args.output, dpi=150, facecolor=bg)
    plt.close(fig)
    print('saved', args.output)


if __name__ == '__main__':
    main()
