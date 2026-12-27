"""Standalone read-only WT telemetry recorder for Windows."""
import argparse
import csv
import ctypes as c
from datetime import datetime
import math
from pathlib import Path
from threading import Event, Thread
import time
import tkinter as tk

from flight_v2.control import MAX_AGE, MAX_BODY_RATE, MAX_GAP, MIN_DT, MOTION_TIMEOUT, flight_changed
from flight_v2.geometry import body_rates, norm, quaternion
from flight_v2.telemetry import Poller, number

OUT = Path(__file__).resolve().parents[1] / 'flight_records'
EMPTY = (None,) * 3
HEADER = ('local_time t_s map_t_s stick_t_s model device stick_x_pct stick_y_pct stick_z_pct '
          'aileron_pct elevator_pct rudder_pct aoa_deg aos_deg roll_deg pitch_deg yaw_deg '
          'p_deg_s q_deg_s r_deg_s dp_deg_s2 dq_deg_s2 dr_deg_s2 '
          'east_m north_m up_m ve_m_s vn_m_s vu_m_s ias_kmh tas_kmh segment_id dt_s '
          'state_t_s agl_m gear_pct flaps_pct map_dx map_dy').split()

# t_s is the indicators receipt time. Keep cockpit values in their native units.
STATE_FIELDS = {
    'wx_deg_s': 'Wx, deg/s', 'ny_g': 'Ny', 'mach': 'M', 'fuel_kg': 'Mfuel, kg',
    'airbrake_pct': 'airbrake, %',
    'throttle_1_pct': 'throttle 1, %', 'throttle_2_pct': 'throttle 2, %',
    'rpm_1': 'RPM 1', 'rpm_2': 'RPM 2',
    'thrust_1_kgf': 'thrust 1, kgs', 'thrust_2_kgf': 'thrust 2, kgs',
    'prop_pitch_1_deg': 'pitch 1, deg', 'power_1_hp': 'power 1, hp',
    'prop_efficiency_1_pct': 'efficiency 1, %',
}
INSTRUMENT_FIELDS = {
    'cockpit_aileron': 'stick_ailerons', 'cockpit_elevator': 'stick_elevator',
    'cockpit_pedals': 'pedals', 'cockpit_pedals1': 'pedals1',
    'cockpit_throttle_1': 'throttle', 'cockpit_throttle_2': 'throttle1',
    'cockpit_altitude': 'altitude_hour', 'cockpit_g': 'g_meter',
    'cockpit_turn': 'turn', 'cockpit_vario': 'vario',
    'clock_hour': 'clock_hour', 'clock_min': 'clock_min', 'clock_sec': 'clock_sec',
}
HEADER.extend(STATE_FIELDS)
HEADER.extend(INSTRUMENT_FIELDS)


class Caps(c.Structure):
    _fields_ = [('ids', c.c_ushort * 2), ('name', c.c_wchar * 32),
                ('limits', c.c_uint * 6), ('other', c.c_uint * 3),
                ('extra', c.c_uint * 6), ('flags', c.c_uint), ('counts', c.c_uint * 3),
                ('key', c.c_wchar * 32), ('oem', c.c_wchar * 260)]


def devices():
    api = c.windll.winmm
    for i in range(api.joyGetNumDevs()):
        caps = Caps()
        if not api.joyGetDevCapsW(i, c.byref(caps), c.sizeof(caps)):
            yield i, caps


def stick(device):
    if device is None:
        return EMPTY
    i, caps = device
    data = (c.c_uint * 13)(52, 7)
    if c.windll.winmm.joyGetPosEx(i, c.byref(data)):
        return EMPTY
    def axis(j):
        lo, hi = caps.limits[2*j:2*j+2]
        if hi <= lo or (j == 2 and not caps.flags & 1):
            return None
        return round(200 * (data[j+2] - lo) / (hi - lo) - 100, 4)
    return tuple(axis(j) for j in range(3))


class Motion:
    def __init__(self):
        self.prev = None
        self.paused = False

    def start_segment(self, s, mt, quat):
        self.prev, self.quat, self.paused = s, quat, False
        self.xy = mt, s.east, s.north
        self.rate = None
        return None, (*EMPTY, *EMPTY, s.east, s.north, s.height, None, None, s.vy)

    def update(self, s, mt):
        last = self.prev
        quat = quaternion(s.yaw, s.pitch, s.roll)
        if last is None or flight_changed(last, s):
            return self.start_segment(s, mt, quat)
        dt = s.at - last.at
        if s.motion_key() == last.motion_key():
            self.paused = dt >= MOTION_TIMEOUT
            return None
        if dt < MIN_DT:
            return None
        if self.paused or dt > MAX_GAP:
            return self.start_segment(s, mt, quat)
        measured = body_rates(self.quat, quat, dt)
        if norm(measured) > MAX_BODY_RATE:
            return self.start_segment(s, mt, quat)

        self.prev, self.quat = s, quat
        rate = tuple(map(math.degrees, measured))
        mid = s.at - dt / 2
        accel = EMPTY
        if self.rate:
            previous_mid, previous_rate = self.rate
            accel = tuple((a-b)/(mid-previous_mid) for a,b in zip(rate, previous_rate))
        self.rate = mid, rate

        t, x, y = self.xy
        vx = vy = None
        if (x, y) != (s.east, s.north):
            if MIN_DT <= mt-t <= MAX_GAP:
                vx, vy = (s.east-x)/(mt-t), (s.north-y)/(mt-t)
            self.xy = mt, s.east, s.north
        return dt, (*rate, *accel, s.east, s.north, s.height, vx, vy, s.vy)


def record(stop, status, device, guide=None):
    poller = file = None
    try:
        OUT.mkdir(exist_ok=True)
        poller = Poller(-1)
        count = segment = 0
        motion = Motion()
        label = f'{device[0]} {device[1].name}' if device else ''
        while not stop.is_set():
            tick = time.monotonic()
            s, raw = poller.read_frame()
            if s is None or time.monotonic() - s.at > MAX_AGE:
                motion = Motion()
                if file:
                    file.flush()
                status[0] = f'等待游戏遥测  |  已写 {count} 行'
                stop.wait(.25)
                continue
            was_paused = motion.paused
            result = motion.update(s, raw.objects_at)
            if result is None:
                if motion.paused and not was_paused:
                    file.flush()
                    status[0] = f'遥测静止，疑似暂停  |  已写 {count} 行'
                stop.wait(max(0, .02 - (time.monotonic()-tick)))
                continue
            axes = stick(device)
            st = time.monotonic()
            dt, values = result
            if dt is None:
                segment += 1
            now = datetime.now().astimezone()
            if file is None:
                path = OUT / now.strftime('%Y%m%d_%H%M%S_%f.csv')
                file = path.open('x', newline='', encoding='utf-8-sig')
                writer = csv.writer(file)
                writer.writerow(HEADER)
                start = s.at
                flush = 0
            state = [number(raw.state, key) for key in STATE_FIELDS.values()]
            instruments = [number(raw.indicators, key) for key in INSTRUMENT_FIELDS.values()]
            row = [now.isoformat(timespec='milliseconds'), s.at-start,
                             raw.objects_at-start, st-start, s.model, label, *axes, *s.surfaces,
                             s.aoa, s.aos, *map(math.degrees, (s.roll,s.pitch,s.yaw)),
                             *values, s.ias, s.tas, segment, dt,
                             raw.state_at-start, s.agl, s.gear, s.flaps, s.map_dx, s.map_dy,
                             *state, *instruments]
            writer.writerow(row)
            if guide:
                guide.update(dict(zip(HEADER, row)))
            count += 1
            if st >= flush:
                file.flush()
                if guide:
                    guide.save(path)
                flush = st + .5
            info = label if None not in axes else '外接杆量缺失或不全'
            if None not in instruments[:3]:
                roll, pitch, pedals = instruments[:3]
                info = f'座舱 横杆 {roll:+.2f}  纵杆 {pitch:+.2f}  脚蹬 {pedals:+.2f}'
            status[0] = f'● REC  {s.model}  {st-start:.1f}s  {count} 行  |  {info}'
            if guide:
                status[0] = f'● REC  {s.model}  {count} 行\n{guide.hint}'
            stop.wait(max(0, .02 - (time.monotonic()-tick)))
    except Exception as exc:
        status[0] = f'记录停止  {exc}'
    finally:
        if file:
            file.close()
            if guide:
                guide.save(path)
        if poller:
            poller.close()


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--device', type=int, help='WinMM 设备编号')
    parser.add_argument('--list', action='store_true')
    from flight_guide import options, make_guide
    parser.add_argument('--guide', action='store_true', help='显示新机试飞提示')
    options(parser)
    args = parser.parse_args()
    guide = make_guide(parser, args) if args.guide else None
    available = list(devices())
    if args.list:
        for i, caps in available:
            print(i, caps.name, stick((i,caps)))
        return
    if args.device is None:
        choices = [d for d in available if 'vjoy' in d[1].name.lower()] or available
        device = choices[0] if len(choices) == 1 else None
    else:
        device = next((d for d in available if d[0] == args.device), None)
        if not device:
            parser.error('设备不可用，请用 --list 查看')
    stop, status = Event(), ['正在连接游戏']
    root = tk.Tk()
    root.overrideredirect(True)
    root.attributes('-topmost', True, '-transparentcolor', 'black')
    root.geometry('+30+65')
    label = tk.Label(root, bg='black', fg='#64ffac', font=('Microsoft YaHei UI', 12, 'bold'))
    label.pack()
    label.bind('<B1-Motion>', lambda e: root.geometry(f'+{max(0,e.x_root-25)}+{max(0,e.y_root-12)}'))
    label.bind('<Button-3>', lambda e: root.quit())
    root.bind('<Escape>', lambda e: root.quit())
    def refresh():
        label.configure(text=status[0] + '   [右键退出]', fg='#64ffac' if status[0].startswith('●') and '缺失' not in status[0] else '#ffbb44')
        root.after(150, refresh)
    worker = Thread(target=record, args=(stop,status,device,guide))
    worker.start()
    try:
        refresh()
        root.mainloop()
    finally:
        stop.set()
        worker.join()
        root.destroy()


if __name__ == '__main__':
    main()
