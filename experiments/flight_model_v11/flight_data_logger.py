# flight_data_logger.py
import time
import csv
import math
from pathlib import Path
import requests
import pyvjoy
from typing import Optional, Dict, List

# ============ 战雷数据读取 ============
def get_flight_data() -> Optional[Dict[str, float]]:
    try:
        state_resp = requests.get("http://127.0.0.1:8111/state", timeout=0.2)
        ind_resp = requests.get("http://127.0.0.1:8111/indicators", timeout=0.2)
        if state_resp.status_code == 200 and ind_resp.status_code == 200:
            state = state_resp.json()
            ind = ind_resp.json()
            yaw_raw = ind.get('compass', 0.0)
            if yaw_raw > 180:
                yaw_raw -= 360
            return {
                'time': time.time(),
                'altitude': state.get('H, m', 0.0),
                'speed_kmh': state.get('TAS, km/h', 0.0),
                'throttle': state.get('throttle 1, %', 0) / 100.0,
                'pitch': -ind.get('aviahorizon_pitch', 0.0),
                'roll': ind.get('aviahorizon_roll', 0.0),
                'yaw': yaw_raw,
                'AoA': state.get('AoA, deg', 0.0),
                'AoS': state.get('AoS, deg', 0.0),
                'aileron': state.get('aileron, %', 0.0),
                'elevator': state.get('elevator, %', 0.0),
                'rudder': state.get('rudder, %', 0.0),
            }
    except:
        return None

# ============ 虚拟摇杆控制 ============
class Joystick:
    def __init__(self):
        self.dev = pyvjoy.VJoyDevice(1)
    def set(self, pitch=0, roll=0, yaw=0, throttle=0.5):
        def map_axis(v):
            return int(16384 + v * 16384)
        self.dev.set_axis(pyvjoy.HID_USAGE_X, map_axis(roll))
        self.dev.set_axis(pyvjoy.HID_USAGE_Y, map_axis(pitch))
        self.dev.set_axis(pyvjoy.HID_USAGE_Z, map_axis(yaw))
        self.dev.set_axis(pyvjoy.HID_USAGE_RZ, map_axis(throttle*2-1))
    def reset(self):
        self.set(0, 0, 0, 0.5)

# ============ 激励生成 ============
def generate_excitation_signal(t: float, segment: int) -> Dict[str, float]:
    """根据不同段返回舵面输入（-1~1）"""
    # 段定义：0=平飞, 1=升降舵阶跃, 2=升降舵正弦, 3=副翼阶跃, 4=副翼正弦,
    # 5=方向舵阶跃, 6=方向舵正弦, 7=油门阶跃, 8=油门正弦, 9=配平测试
    elev = 0.0
    aileron = 0.0
    rudder = 0.0
    throttle = 0.5
    if segment == 0:  # 平飞
        pass
    elif segment == 1:  # 升降舵阶跃
        elev = 0.3 if t > 2 else 0.0
    elif segment == 2:  # 升降舵正弦
        elev = 0.3 * math.sin(2 * math.pi * 0.5 * t)
    elif segment == 3:  # 副翼阶跃
        aileron = 0.5 if t > 2 else 0.0
    elif segment == 4:  # 副翼正弦
        aileron = 0.5 * math.sin(2 * math.pi * 0.5 * t)
    elif segment == 5:  # 方向舵阶跃
        rudder = 0.5 if t > 2 else 0.0
    elif segment == 6:  # 方向舵正弦
        rudder = 0.5 * math.sin(2 * math.pi * 0.5 * t)
    elif segment == 7:  # 油门阶跃
        throttle = 0.8 if t > 2 else 0.5
    elif segment == 8:  # 油门正弦
        throttle = 0.5 + 0.3 * math.sin(2 * math.pi * 0.3 * t)
    elif segment == 9:  # 配平测试（无舵面输入，记录稳态）
        pass
    return {'elev': elev, 'aileron': aileron, 'rudder': rudder, 'throttle': throttle}

# ============ 主记录循环 ============
def main():
    joystick = Joystick()
    joystick.reset()
    print("正在连接战雷...")
    while get_flight_data() is None:
        time.sleep(1)
    print("连接成功！3秒后开始激励程序。")
    time.sleep(3)

    segments = 10  # 0~9
    segment_duration = 3.0  # 每段10秒
    csv_path = Path(__file__).resolve().with_name(f"flight_data_{time.strftime('%Y%m%d_%H%M%S')}.csv")
    csv_file = csv_path.open('w', newline='')
    writer = csv.writer(csv_file)
    writer.writerow(["time", "segment", "elev_cmd", "ail_cmd", "rud_cmd", "thr_cmd",
                     "altitude", "speed", "throttle", "pitch", "roll", "yaw",
                     "AoA", "AoS", "elevator", "aileron", "rudder"])

    start_time = time.time()
    for seg in range(segments):
        seg_start = time.time()
        print(f"段 {seg}: 开始")
        while time.time() - seg_start < segment_duration:
            t_rel = time.time() - seg_start
            cmd = generate_excitation_signal(t_rel, seg)
            data = get_flight_data()
            if data is None:
                print("数据丢失!")
                continue
            # 安全检查
            if data['altitude'] < 50:
                print("高度过低! 中止.")
                joystick.reset()
                return
            joystick.set(cmd['elev'], cmd['aileron'], cmd['rudder'], cmd['throttle'])
            writer.writerow([data['time'], seg, cmd['elev'], cmd['aileron'], cmd['rudder'], cmd['throttle'],
                             data['altitude'], data['speed_kmh'], data['throttle'],
                             data['pitch'], data['roll'], data['yaw'],
                             data['AoA'], data['AoS'],
                             data['elevator'], data['aileron'], data['rudder']])
            time.sleep(0.03)
        joystick.reset()
        time.sleep(1)  # 段间恢复

    joystick.reset()
    csv_file.close()
    print("数据记录完成。")

if __name__ == "__main__":
    main()
