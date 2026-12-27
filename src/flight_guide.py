"""Read-only WT test-flight checklist. Replay uses the recorder's CSV field names."""
import argparse
import csv
from pathlib import Path

AXES = ('副翼', '升降', '方向')
SURFACES = ('aileron_pct', 'elevator_pct', 'rudder_pct')
BANDS = ('低速', '中速', '高速')
PROP_STEPS = (100, 30, 100, 60, 100, 30, 100, 60, 100)


def options(parser):
    parser.add_argument('--bands', type=int, nargs=2, default=(300, 500), metavar=('LOW', 'HIGH'),
                        help='低/中、中/高分界 IAS km/h，默认 300 500')
    parser.add_argument('--flaps', type=int, nargs='*', default=[100], help='要测的襟翼百分比，留空表示无襟翼')
    parser.add_argument('--brake', action='store_true', help='加测减速板')
    parser.add_argument('--fixed-gear', action='store_true', help='固定起落架')
    parser.add_argument('--acro', action='store_true', help='加测近垂直爬升、倒飞和负过载')
    parser.add_argument('--prop', action='store_true', help='仅测试螺旋桨负载和转速变化')


def make_guide(parser, args):
    low, high = args.bands
    if not 0 < low < high or any(not 0 < f <= 100 for f in args.flaps):
        parser.error('需要 0 < LOW < HIGH，襟翼档位范围为 1~100')
    return Guide(low, high, sorted(set(args.flaps)), args.brake, args.fixed_gear, args.acro, args.prop)


def tasks():
    return ['稳飞', *(axis + sign for axis in AXES for sign in '+-')]


class Guide:
    def __init__(self, low, high, flaps, brake, fixed, acro=False, prop=False):
        self.low, self.high, self.fixed = low, high, fixed
        self.has_flaps = bool(flaps)
        self.plan = {'起飞': ['滑跑', '离地'], '中速': tasks(), '高速': tasks(),
                     '机动': ['左压坡度', '右压坡度', '大角度爬升', '俯冲', '大迎角', '收油滑翔'],
                     '低速': tasks()}
        if acro:
            self.plan['特技'] = ['近垂直爬升', '倒飞', '负过载']
        if brake:
            self.plan['减速板'] = tasks()
        for f in flaps:
            self.plan[f'襟翼{f}%'] = tasks()
        if not fixed:
            self.plan['进近'] = ['放轮下降']
        self.prop = prop
        if prop:
            self.plan = {'螺旋桨': [f'{i}步 {v}%' for i, v in enumerate(PROP_STEPS, 1)]}
        self.model = self.segment = None
        self.hits = {}
        self.held = {}
        self.group = None
        self.armed = False
        self.pulse = None
        self.runway = None
        self.in_air = False
        self.hint = ''
        self.saved = None

    def update(self, row):
        if self.model is None:
            self.model = row['model']
        if row['model'] != self.model:
            self.hint = f'机型已切换，清单仅统计 {self.model}，请重开记录器'
            self.segment = None
            return

        def val(k):
            return float(row[k]) if row.get(k) not in ('', None) else None

        t = val('t_s')
        dt = val('dt_s')
        if self.segment != row['segment_id'] or not dt or dt > .15:
            self.segment = row['segment_id']
            self.held.clear()
            self.group = self.pulse = None
            self.armed = False
            self.runway = None
            self.in_air = False
            self.hint = '等待连续遥测'
            return

        def hold(group, name, condition, seconds):
            key = group, name
            if not condition:
                self.held.pop(key, None)
                return False
            start = self.held.setdefault(key, t)
            if t - start < seconds:
                return False
            if group in self.plan:
                self.hits.setdefault(key, (start, t, self.segment))
            return True

        v, h, agl, vy = map(val, ('ias_kmh', 'up_m', 'agl_m', 'vu_m_s'))
        gear, flap, brake = map(val, ('gear_pct', 'flaps_pct', 'airbrake_pct'))
        roll, pitch, aoa, power = map(val, ('roll_deg', 'pitch_deg', 'aoa_deg', 'throttle_1_pct'))
        axes = list(map(val, SURFACES))
        down = self.fixed or (gear is not None and gear >= 99)
        rolling = not self.in_air and down and 15 < v < self.low and vy is not None and abs(vy) < 1 and (agl is None or agl < 3)
        if hold('起飞', '滑跑', rolling, 1):
            self.runway = h
        hold('起飞', '离地', self.runway is not None and h > self.runway + 10, .5)
        if agl is not None:
            self.in_air = agl > 8
        elif self.runway is not None:
            self.in_air = h > self.runway + 8
        elif not self.fixed and gear == 0:
            self.in_air = True
        elif down and v < 40:
            self.in_air = False
        airborne = self.in_air
        hold('进近', '放轮下降', airborne and down and vy is not None and vy < -1, 2)

        band = BANDS[int(v >= self.low) + int(v >= self.high)]
        group = None
        if flap is None and not self.has_flaps:
            flap = 0
        if airborne and (self.fixed or gear == 0) and flap is not None:
            if not brake:
                group = band if flap == 0 else f'襟翼{flap:g}%'
            elif brake >= 95 and flap == 0:
                group = '减速板'
        clean = group in BANDS
        if self.prop:
            rpm, blade = val('rpm_1'), val('prop_pitch_1_deg')
            todo = self.missing().get('螺旋桨', [])
            prompt = '采集结束，右键退出'
            if todo:
                target = PROP_STEPS[len(self.hits)]
                prompt = todo[0] + ' 油门保持 5 秒'
                if not clean:
                    prompt = '离地，收轮、收襟翼、关减速板'
                elif rpm is None or blade is None:
                    prompt = '缺少转速或桨距，请检查 8111/state'
                hold('螺旋桨', todo[0], clean and None not in (rpm, blade, power)
                     and abs(power-target) <= 5, 5)
            self.hint = (f'IAS {v:.0f}  油门 {power}%  RPM {rpm}  桨距 {blade}°'
                         f'\n{prompt}  |  尽量平稳，少打副翼')
            return
        for name, condition in zip(self.plan['机动'], (
                -80 < roll < -40, 40 < roll < 80, pitch > 40, pitch < -20,
                aoa is not None and aoa > 10, power is not None and power < 15)):
            hold('机动', name, clean and condition, 3 if name == '收油滑翔' else 1)
        if '特技' in self.plan:
            ny = val('ny_g')
            hold('特技', '近垂直爬升', clean and pitch > 75, .4)
            hold('特技', '倒飞', clean and abs(roll) > 150 and abs(pitch) < 35, .6)
            hold('特技', '负过载', clean and ny is not None and ny < -.2, .5)

        if group != self.group or None in axes:
            self.group = group
            self.armed = False
            self.pulse = None
            for key in list(self.held):
                if key[1] in ('稳飞', '回中'):
                    del self.held[key]
        if group in self.plan and None not in axes:
            hold(group, '稳飞', abs(roll) < 12 and vy is not None and abs(vy) < 4, 3)
            neutral = max(map(abs, axes)) < 20
            if hold('_', '回中', neutral, .35):
                if self.pulse and self.pulse[2] >= .15:
                    name, start, _ = self.pulse
                    self.hits.setdefault((group, name), (start, t, self.segment))
                self.pulse = None
                self.armed = True
            if self.armed and not neutral:
                i = max(range(3), key=lambda j: abs(axes[j]))
                name = AXES[i] + ('+' if axes[i] > 0 else '-')
                if any(abs(a) >= 25 for j, a in enumerate(axes) if j != i):
                    self.armed = False
                    self.pulse = None
                elif abs(axes[i]) >= 30:
                    if not self.pulse:
                        self.pulse = [name, t, 0]
                    if name != self.pulse[0]:
                        self.armed = False
                        self.pulse = None
                    elif self.pulse[2] < .15:
                        self.pulse[2] = t - self.pulse[1]
            if self.pulse and self.pulse[2] < .15 and max(map(abs, axes)) < 30:
                self.pulse = None

        missing = self.missing()
        advice = '清单完成，可结束记录'
        if missing:
            target = group if group in missing else next(iter(missing))
            if airborne and target == '起飞' and len(missing) > 1:
                target = list(missing)[1]
            advice = target + '待测  ' + ' '.join(missing[target])
            if target == group and None in axes:
                advice = '缺少实际舵量，无法判定单轴动作'
            elif target == group and self.pulse and self.pulse[2] < .15:
                advice = '保持 ' + self.pulse[0]
            elif target == group and (self.pulse or not self.armed):
                advice = '三轴回中保持半秒  |  ' + advice
        values = ' '.join(f'{a:+.0f}' if a is not None else '?' for a in axes)
        self.hint = (f'IAS {v:.0f}  {group or "过渡/地面"}  副/升/方 {values}  已采 {len(self.hits)}/{sum(map(len,self.plan.values()))}'
                     f'\n{advice}\n低速 <{self.low}   高速 ≥{self.high}   当前襟翼 {flap}%  轮 {gear}%  板 {brake}%')

    def missing(self):
        return {g: left for g, names in self.plan.items()
                if (left := [n for n in names if (g, n) not in self.hits])}

    def report(self):
        lines = [f'{self.model} | IAS 分界 {self.low} / {self.high} km/h | 仅检查采样覆盖',
                 '待补测']
        lines.extend(f'{g}  {" ".join(names)}' for g, names in self.missing().items())
        if not self.missing():
            lines.append('无')
        lines.append('首次有效片段（CSV t_s）')
        for (g, n), (start, end, segment) in self.hits.items():
            lines.append(f'{g} {n}  段{segment}  {start:.2f}–{end:.2f}s')
        return '\n'.join(lines)

    def save(self, path):
        if self.saved != len(self.hits):
            path.with_suffix('.guide.txt').write_text(self.report(), encoding='utf-8-sig')
            self.saved = len(self.hits)


if __name__ == '__main__':
    parser = argparse.ArgumentParser()
    parser.add_argument('csv', type=Path)
    options(parser)
    args = parser.parse_args()
    guide = make_guide(parser, args)
    with args.csv.open(encoding='utf-8-sig', newline='') as stream:
        reader = csv.DictReader(stream)
        if 'flaps_pct' not in reader.fieldnames:
            parser.error('需要新版飞行记录器 CSV')
        for row in reader:
            guide.update(row)
    print(guide.report())
