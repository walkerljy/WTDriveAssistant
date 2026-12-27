"""96% throttle, 20 m/s steady ROC: minimum sustained climbing-turn radius.

Model: JS IL-28 clean configuration (gear up, flaps 0), coordinated level-turn
load factor n=cos(gamma)/cos(bank), induced drag scales with n^2, thrust lapse
with pressure altitude.  Speed is held at the listed initial IAS; altitude is
held constant for this instantaneous capability lookup.  Radius is the
horizontal projection of the climbing turn.  A dash means 96% throttle cannot
sustain 20 m/s ROC even wings-level at that state.
"""
import argparse
import json
import math
from pathlib import Path

from lab.energy_model import drag_accel, thrust_accel, tas_ms

HERE = Path(__file__).resolve().parent
OUT = HERE / 'out' / 'climb_tables'
ALTITUDES = [0, 1000, 2000, 3000, 4000, 5000]
SPEEDS = [300, 350, 400, 450, 500, 550, 600, 650, 700, 750, 800]
THROTTLE = .96
G = 9.81
ROC = 20.0


def straight_roc(ias, h):
    v_tas = tas_ms(ias, h)
    sin_g = (thrust_accel(ias, h, THROTTLE) - drag_accel(ias, h)) / G
    return v_tas * sin_g


def bank_and_radius(ias, h, roc=ROC):
    v_tas = tas_ms(ias, h)
    target_sin = roc / v_tas
    if target_sin >= math.sin(math.radians(85)):
        return None
    target_gamma = math.asin(target_sin)
    target_accel = G * target_sin

    def excess(bank_deg):
        phi = math.radians(bank_deg)
        n = math.cos(target_gamma) / math.cos(phi)
        return thrust_accel(ias, h, THROTTLE) - drag_accel(ias, h, load_factor=n) - target_accel

    if excess(0.0) <= 0:
        return None
    if excess(85.0) > 0:
        raise RuntimeError('bank bracket insufficient')
    lo, hi = 0.0, 85.0
    for _ in range(55):
        mid = (lo + hi) / 2
        if excess(mid) > 0:
            lo = mid
        else:
            hi = mid
    bank = (lo + hi) / 2
    v_h = v_tas * math.cos(target_gamma)
    radius = v_h * v_h / (G * math.tan(math.radians(bank)))
    return bank, radius


def fmt_r(v):
    return '—' if v is None else f'{v[1]/1000:.2f}'


def md_table(table):
    lines = ['| 初始海拔 \\ 初速IAS km/h | ' + ' | '.join(str(x) for x in SPEEDS) + ' |',
             '|---:|' + '---:|' * len(SPEEDS)]
    for h, row in zip(ALTITUDES, table):
        lines.append(f'| {h} m | ' + ' | '.join(fmt_r(x) for x in row) + ' |')
    return '\n'.join(lines)


def bank_table(table):
    lines = ['| 初始海拔 \\ 初速IAS km/h | ' + ' | '.join(str(x) for x in SPEEDS) + ' |',
             '|---:|' + '---:|' * len(SPEEDS)]
    for h, row in zip(ALTITUDES, table):
        lines.append(f'| {h} m | ' + ' | '.join('—' if x is None else f'{x[0]:.1f}°' for x in row) + ' |')
    return '\n'.join(lines)


def main():
    global ROC
    ap = argparse.ArgumentParser()
    ap.add_argument('--roc', type=float, default=ROC, help='required climb rate m/s')
    args = ap.parse_args()
    ROC = args.roc
    roc_label = f'{ROC:g}'
    OUT.mkdir(parents=True, exist_ok=True)
    table = [[bank_and_radius(s, h, ROC) for s in SPEEDS] for h in ALTITUDES]
    roc = [[straight_roc(s, h) for s in SPEEDS] for h in ALTITUDES]
    data = dict(assumptions=dict(throttle_pct=96, configuration='clean: gear up/flaps 0',
                                  roc_m_s=ROC, speed='constant IAS listed, instantaneous altitude',
                                  radius='horizontal climb-turn radius metres',
                                  altitudes_m=ALTITUDES, speeds_kmh=SPEEDS),
                table=[dict(altitude_m=h, cells=[
                    dict(ias_kmh=s, radius_m=None if x is None else round(x[1], 1),
                         bank_deg=None if x is None else round(x[0], 2),
                         straight_max_roc_m_s=round(roc[j][i], 2))
                    for i, (s, x) in enumerate(zip(SPEEDS, row))]) for j, (h, row) in enumerate(zip(ALTITUDES, table))])
    (OUT / f'il28_turn_radius_{roc_label}ms_96.json').write_text(json.dumps(data, ensure_ascii=False, indent=2), encoding='utf8')
    md = [f'# IL-28 96%油门：{roc_label} m/s爬升率盘旋最小半径', '',
          '干净构型（起落架/襟翼收起），96%油门，协调转弯，载荷因子n=cosγ/cosφ，诱导阻力按n²；'
          '保持表列初速IAS不变，在当前高度做瞬时性能计算；半径为水平圆半径（km）。'
          f'`—`：96%油门连直线都保持不了{roc_label} m/s爬升率，转弯只会更差。', '',
          '## 最小半径（km）', '', md_table(table), '',
          '## 对应最大允许坡度（°）', '', bank_table(table), '',
          '## 直线最大爬升率（m/s，参考）', '',
          '| 高度 \\ 初始IAS | ' + ' | '.join(map(str, SPEEDS)) + ' |',
          '|---:|' + '---:|' * len(SPEEDS)]
    for h, row in zip(ALTITUDES, roc):
        md.append(f'| {h} m | ' + ' | '.join(f'{x:.1f}' for x in row) + ' |')
    (OUT / f'il28_turn_radius_{roc_label}ms_96.md').write_text('\n'.join(md) + '\n', encoding='utf8')
    print('\n'.join(md))


if __name__ == '__main__':
    main()
