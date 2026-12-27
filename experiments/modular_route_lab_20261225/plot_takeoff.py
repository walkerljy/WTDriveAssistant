"""把起飞联仿结果画成可复核的平面航迹与垂向状态图。"""
import argparse
import json
from pathlib import Path

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt

HERE = Path(__file__).resolve().parent


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--input', default='out/recorded_takeoff/takeoff_P_F1800_H200.json')
    parser.add_argument('--output', default='out/recorded_takeoff/takeoff_P_F1800_H200.png')
    args = parser.parse_args()
    src = HERE / args.input
    r = json.loads(src.read_text(encoding='utf8'))
    rows = r['trace']
    t = [x['t'] for x in rows]
    s = [x['along_m'] for x in rows]
    alt = [x['altitude'] for x in rows]
    gamma = [x['gamma_deg'] for x in rows]
    throttle = [x['throttle'] for x in rows]
    target = r['target']
    af = r['airfield']
    lift = r['liftoff']
    fig, axes = plt.subplots(3, 1, figsize=(12, 9), height_ratios=[2.2, 1.15, .85],
                             constrained_layout=True)
    ax = axes[0]
    ax.axvspan(0, af['length'], color='#d9e2ef', label='runway (synthetic length)')
    ax.plot(s, alt, color='#1464b4', lw=2.2, label='JS simulation')
    ax.scatter([lift['along_from_threshold_m']], [af['elevation']], color='#1b8a5a', zorder=4,
               label=f"liftoff: {lift['along_from_threshold_m']:.0f} m, {lift['ias_kmh']:.1f} km/h IAS")
    ax.scatter([target['along_m']], [target['altitude']], color='#d6352a', marker='D', zorder=5,
               label=f"fixed P: {target['height_above_runway_elevation_m']:.0f} m above runway elevation")
    ax.scatter([r['crossing']['along_m']], [r['max_altitude_m']], color='#8e44ad', marker='v', zorder=4,
               label=f"max altitude overshoot: {r['altitude_overshoot_m']:.2f} m")
    ax.set_ylabel('altitude / m MSL')
    ax.set_xlabel('distance along runway direction from threshold / m')
    ax.set_title(f"IL-28 takeoff to fixed point P | {af['name']} | offline JS model")
    ax.grid(alpha=.25)
    ax.legend(loc='upper left', fontsize=8.5)
    ax.set_xlim(-100, max(s) + 200)
    ax.set_ylim(af['elevation'] - 15, target['altitude'] + 25)
    ax = axes[1]
    ax.plot(t, gamma, color='#b65a00', lw=1.8, label='actual flight-path angle (velocity vector)')
    ax.axhline(5.0, color='#777777', ls='--', lw=1, label='nominal 5 deg climb reference')
    ax.axhline(0.0, color='#333333', ls=':', lw=1)
    ax.set_ylabel('gamma / deg')
    ax.set_xlabel('simulation time / s')
    ax.grid(alpha=.25)
    ax.legend(loc='lower left', fontsize=8.5)
    ax.set_xlim(0, max(t) + 1)
    ax.set_ylim(-1.5, 9.5)
    ax = axes[2]
    ax.plot(t, throttle, color='#1464b4', lw=1.8, label='actual throttle feedback')
    ax.axhline(96.0, color='#777777', ls='--', lw=1, label='target 96%')
    ax.set_ylabel('throttle / %')
    ax.set_xlabel('simulation time / s')
    ax.grid(alpha=.25)
    ax.legend(loc='lower right', fontsize=8.5)
    ax.set_xlim(0, max(t) + 1)
    ax.set_ylim(-5, 105)
    out = HERE / args.output
    out.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(out, dpi=150)
    print(out)


if __name__ == '__main__':
    main()
