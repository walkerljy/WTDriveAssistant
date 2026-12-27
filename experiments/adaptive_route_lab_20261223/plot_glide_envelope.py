"""Plot the glide-angle x IAS acceptance matrix from out/glide_matrix/results.json."""
import json
from pathlib import Path

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np

HERE = Path(__file__).resolve().parent
OUT = HERE / 'out' / 'glide_matrix'
plt.rcParams['font.sans-serif'] = ['Microsoft YaHei', 'SimHei', 'DejaVu Sans']
plt.rcParams['axes.unicode_minus'] = False


def acceptable(r):
    return (r['full_stop'] and not r['runway_excursion']
            and r['mean_abs_ias_error_kmh'] <= 10
            and r['mean_abs_vert_error_m'] <= 30)


def main():
    rows = json.loads((OUT / 'results.json').read_text(encoding='utf8'))
    airports = ['ladoga_67', 'vietnam_465', 'sinai_1029', 'sinai_1446', 'afghan_1969', 'afghan_2220']
    angles = sorted({r['angle_deg'] for r in rows})
    speeds = sorted({r['speed_kmh'] for r in rows})
    fig, axes = plt.subplots(2, 3, figsize=(14.5, 8.2), facecolor='#0b1420')
    for ax, ap in zip(axes.flat, airports):
        rs = {(r['angle_deg'], r['speed_kmh']): r for r in rows if r['airport'] == ap}
        sample = next(iter(rs.values()))
        grid = np.zeros((len(angles), len(speeds)))
        txt = [[None] * len(speeds) for _ in angles]
        colors = {0: '#2e7d52', 1: '#8b6f25', 2: '#a3542a', 3: '#8e2f2f'}
        for i, a in enumerate(angles):
            for j, s in enumerate(speeds):
                r = rs[(a, s)]
                if r['crashed'] or not r['full_stop']:
                    code = 3
                elif r['runway_excursion']:
                    code = 2
                elif not acceptable(r):
                    code = 1
                else:
                    code = 0
                grid[i, j] = code
                txt[i][j] = ('OK' if code == 0 else ('TRK' if code == 1 else ('OUT' if code == 2 else 'CR'))) + f" {r['mean_throttle_pct']:.0f}%"
        ax.imshow(grid, cmap=matplotlib.colors.ListedColormap(['#2e7d52', '#8b6f25', '#a3542a', '#8e2f2f']),
                  vmin=-.5, vmax=3.5, aspect='auto')
        # imshow reverses columns above to keep left-to-right speed ascending; undo text indexing
        for i, a in enumerate(angles):
            for j, s in enumerate(speeds):
                ax.text(j, i, txt[i][j], ha='center', va='center', color='white', fontsize=7.4)
        ax.set_xticks(range(len(speeds)), [f'{s:.0f}' for s in speeds])
        ax.set_yticks(range(len(angles)), [f'{a:g}°' for a in angles])
        ax.set_title(f"{ap.replace('_', ' ')} · {sample['elevation_m']:.0f} m", color='#eaf4ff', fontsize=11, pad=7)
        ax.set_facecolor('#0f1d29')
        ax.tick_params(colors='#b8ccde', labelsize=8)
        for sp in ax.spines.values():
            sp.set_color('#344d61')
        ax.set_xlabel('目标进近表速 km/h', color='#9fb9ce', fontsize=8)
        if ap in ('ladoga_67', 'sinai_1029', 'afghan_1969'):
            ax.set_ylabel('下滑角', color='#9fb9ce', fontsize=9)
    fig.suptitle('全襟翼/起落架放下 · 5 km 五边 · 6 机场 × 6 下滑角 × 5 速度 = 180 次 JS 模型模拟', color='#f2f8ff', fontsize=15, x=.02, ha='left', y=.985)
    fig.text(.02, .947, 'OK 可接受（停稳在跑道内、速度误差≤10 km/h、高度误差≤30 m）   TRK 停稳但跟踪超限   OUT 冲出/未落在跑道内   CR 坠毁；格内数字=五边平均油门', color='#a9c2d8', fontsize=9.5)
    fig.patch.set_facecolor('#0b1420')
    fig.tight_layout(rect=(0.015, 0.015, 0.985, 0.925))
    target = OUT / 'envelope.png'
    fig.savefig(target, dpi=140, facecolor=fig.get_facecolor())
    print('saved', target)


if __name__ == '__main__':
    main()
