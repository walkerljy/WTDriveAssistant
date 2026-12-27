# optimized_flight_controller.py
import json
import time
import math
import threading
import requests
import pyvjoy
import tkinter as tk
import ctypes
import sys
from pathlib import Path
from typing import Optional, Dict, Tuple

# ==================== 3D数学 ====================
class Vector3:
    def __init__(self, x=0.0, y=0.0, z=0.0):
        self.x, self.y, self.z = x, y, z
    def __add__(self, o): return Vector3(self.x+o.x, self.y+o.y, self.z+o.z)
    def __sub__(self, o): return Vector3(self.x-o.x, self.y-o.y, self.z-o.z)
    def __mul__(self, s): return Vector3(self.x*s, self.y*s, self.z*s)
    __rmul__ = __mul__
    def dot(self, o): return self.x*o.x + self.y*o.y + self.z*o.z
    def cross(self, o): return Vector3(self.y*o.z - self.z*o.y, self.z*o.x - self.x*o.z, self.x*o.y - self.y*o.x)
    def length(self): return math.sqrt(self.x**2 + self.y**2 + self.z**2)
    def normalized(self):
        l = self.length()
        return Vector3(self.x/l, self.y/l, self.z/l) if l > 0 else Vector3(0,0,0)

def euler_to_vector(pitch, yaw, roll=0):
    pr, yr, rr = math.radians(pitch), math.radians(yaw), math.radians(roll)
    fwd = Vector3(math.sin(yr)*math.cos(pr), math.sin(pr), math.cos(yr)*math.cos(pr))
    world_up = Vector3(0,1,0)
    right = fwd.cross(world_up).normalized()
    if right.length() < 0.1: right = Vector3(1,0,0)
    up = right.cross(fwd).normalized()
    if abs(roll) > 0.1:
        c, s = math.cos(rr), math.sin(rr)
        right = right*c + up*s
        up = up*c - right*s
    return fwd.normalized(), up.normalized(), right.normalized()

# ==================== 战雷数据读取 ====================
def get_flight_data():
    try:
        s = requests.get("http://127.0.0.1:8111/state", timeout=0.2).json()
        ind = requests.get("http://127.0.0.1:8111/indicators", timeout=0.2).json()
        yaw = ind.get('compass', 0.0)
        if yaw > 180: yaw -= 360
        return {
            'altitude': s.get('H, m', 0.0),
            'speed': s.get('TAS, km/h', 0.0),
            'throttle': s.get('throttle 1, %', 0)/100.0,
            'pitch': -ind.get('aviahorizon_pitch', 0.0),
            'roll': ind.get('aviahorizon_roll', 0.0),
            'yaw': yaw,
            'AoA': s.get('AoA, deg', 0.0),
            'AoS': s.get('AoS, deg', 0.0),
        }
    except:
        return None

# ==================== 增益调度器 ====================
class GainScheduler:
    def __init__(self, config_path=None):
        if config_path is None:
            config_path = Path(__file__).resolve().with_name("aircraft_config.json")
        with open(config_path, 'r', encoding='utf-8') as f:
            self.cfg = json.load(f)
        self.speed_bp = self.cfg['speed_breakpoints']
        self.pitch = self.cfg['pitch']
        self.roll = self.cfg['roll']
        self.yaw = self.cfg['yaw']
        self.sug_gains = self.cfg['suggested_gains']

    def _interp(self, speed, param_dict, key):
        # 线性插值
        values = param_dict[key]
        if not values:
            return 0.0
        if speed <= self.speed_bp[0]:
            return values[0]
        if speed >= self.speed_bp[-1]:
            return values[-1]
        for i in range(len(self.speed_bp)-1):
            if self.speed_bp[i] <= speed <= self.speed_bp[i+1]:
                t = (speed - self.speed_bp[i]) / (self.speed_bp[i+1] - self.speed_bp[i])
                return values[i] + t * (values[i+1] - values[i])
        return values[-1]

    def get_params(self, speed):
        return {
            'M_de': self._interp(speed, self.pitch, 'M_de'),
            'M_q': self._interp(speed, self.pitch, 'M_q'),
            'M_0': self._interp(speed, self.pitch, 'M_0'),
            'L_da': self._interp(speed, self.roll, 'L_da'),
            'L_p': self._interp(speed, self.roll, 'L_p'),
            'L_0': self._interp(speed, self.roll, 'L_0'),
            'N_dr': self._interp(speed, self.yaw, 'N_dr'),
            'N_r': self._interp(speed, self.yaw, 'N_r'),
            'N_0': self._interp(speed, self.yaw, 'N_0'),
            'N_thr': self._interp(speed, self.yaw, 'N_thr'),
        }

# ==================== 优化飞控 ====================
class OptimizedController:
    def __init__(self, scheduler: GainScheduler):
        self.sched = scheduler
        self.Kp_pitch = scheduler.sug_gains['pitch_Kp']
        self.Kd_pitch = scheduler.sug_gains['pitch_Kd']
        self.Kp_roll = scheduler.sug_gains['roll_Kp']
        self.Kd_roll = scheduler.sug_gains['roll_Kd']
        self.Kp_yaw = scheduler.sug_gains['yaw_Kp']
        self.Kd_yaw = scheduler.sug_gains['yaw_Kd']
        self.last_pitch_err = 0.0
        self.last_roll_err = 0.0
        self.last_yaw_err = 0.0

    def compute(self, local_x, local_y, speed, throttle, q, p, r, dt):
        params = self.sched.get_params(speed)
        # 姿态误差（local_x对应偏航，local_y对应俯仰）
        pitch_err = local_y   # 垂直方向
        roll_err = -local_x   # 水平方向（滚转为主）
        yaw_err = -local_x    # 偏航辅助

        # 期望角速度 = 比例增益 * 误差
        des_q = self.Kp_pitch * pitch_err
        des_p = self.Kp_roll * roll_err
        des_r = self.Kp_yaw * yaw_err

        # 角速度误差
        err_q = des_q - q
        err_p = des_p - p
        err_r = des_r - r

        # 模型逆解算 + 配平补偿
        # 升降舵： (期望角加速度) / M_de + 阻尼补偿 + 配平偏置
        elev = (self.Kd_pitch * err_q) / (params['M_de'] + 1e-6) \
               - (params['M_q'] * q) / (params['M_de'] + 1e-6) \
               + params['M_0'] / (params['M_de'] + 1e-6)
        # 副翼
        ail = (self.Kd_roll * err_p) / (params['L_da'] + 1e-6) \
              - (params['L_p'] * p) / (params['L_da'] + 1e-6) \
              + params['L_0'] / (params['L_da'] + 1e-6)
        # 方向舵
        rud = (self.Kd_yaw * err_r) / (params['N_dr'] + 1e-6) \
              - (params['N_r'] * r) / (params['N_dr'] + 1e-6) \
              + params['N_0'] / (params['N_dr'] + 1e-6) \
              + params['N_thr'] * (throttle - 0.5) / (params['N_dr'] + 1e-6)

        # 限制输出
        return (max(-1.0, min(1.0, ail)),
                max(-1.0, min(1.0, elev)),
                max(-1.0, min(1.0, rud)))

# ==================== 主程序 ====================
class FlightSystem:
    def __init__(self):
        self.joystick = pyvjoy.VJoyDevice(1)
        self.scheduler = GainScheduler()
        self.controller = OptimizedController(self.scheduler)
        self.mouse = MouseController()
        self.running = True

    def run(self):
        print("优化飞控已启动")
        last_time = time.time()
        last_data = None
        while self.running:
            wt_active = self.is_wt_active()
            if not wt_active:
                self.joystick.reset()
                time.sleep(0.1)
                continue
            data = get_flight_data()
            if data is None:
                time.sleep(0.1)
                continue

            # 计算角速度
            if last_data is not None:
                dt = time.time() - last_time
                if dt > 0:
                    q = (data['pitch'] - last_data['pitch']) / dt
                    p = (data['roll'] - last_data['roll']) / dt
                    r = (data['yaw'] - last_data['yaw']) / dt
                    # 处理偏航角穿越
                    if abs(data['yaw'] - last_data['yaw']) > 180:
                        r = 0
            else:
                q, p, r = 0, 0, 0

            # 鼠标目标方向更新
            fwd, up, right = euler_to_vector(data['pitch'], data['yaw'], data['roll'])
            self.mouse.update_target(fwd, up, right)  # 内部实现与之前类似
            target_dir = self.mouse.get_target_direction()
            local_x = -math.asin(target_dir.dot(right)) / math.pi * 180
            local_y = math.asin(target_dir.dot(up)) / math.pi * 180

            # 飞控计算
            ail, elev, rud = self.controller.compute(
                local_x, local_y, data['speed'], data['throttle'],
                q, p, r, time.time() - last_time
            )
            self.joystick.set_axis(pyvjoy.HID_USAGE_X, int(16384 + ail*16384))
            self.joystick.set_axis(pyvjoy.HID_USAGE_Y, int(16384 + elev*16384))
            self.joystick.set_axis(pyvjoy.HID_USAGE_Z, int(16384 + rud*16384))
            self.joystick.set_axis(pyvjoy.HID_USAGE_RZ, int(16384 + (0.5*2-1)*16384))

            last_data = data
            last_time = time.time()
            time.sleep(0.03)

    def is_wt_active(self):
        user32 = ctypes.windll.user32
        hwnd = user32.GetForegroundWindow()
        length = user32.GetWindowTextLengthW(hwnd)
        buff = ctypes.create_unicode_buffer(length+1)
        user32.GetWindowTextW(hwnd, buff, length+1)
        return "War Thunder" in buff.value or "战争雷霆" in buff.value

# 鼠标控制器（简化版，保留您原来的逻辑）
class MouseController:
    def __init__(self):
        self.center_x = ctypes.windll.user32.GetSystemMetrics(0)//2
        self.center_y = ctypes.windll.user32.GetSystemMetrics(1)//2
        self.target = Vector3(0,0,1)
        self.sensitivity = 0.002
        self.max_angle = 60
    def update_target(self, fwd, up, right):
        # 省略具体实现，与您原代码一致
        pass
    def get_target_direction(self): return self.target

if __name__ == "__main__":
    FlightSystem().run()
