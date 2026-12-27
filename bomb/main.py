import ctypes
import time
import threading
import math
import requests
from typing import Optional, Dict, Tuple
import pyvjoy
import tkinter as tk
from tkinter import ttk
import os
import configparser
import sys

wt_active = False
plane_active = False

# ==================== 配置文件管理 ====================
class ConfigManager:
    def __init__(self, config_file="settings.txt"):
        self.config_file = config_file
        self.config = configparser.ConfigParser()
        self.default_config = {
            'KEYS': {
                '切换键': '0xBB',      # =键
            },
            'MOUSE': {
                '灵敏度': '0.002',
                '最大偏角限制': '60.0',
            },
            'DISPLAY': {
                '画布宽度': '400',
                '画布高度': '400',
                '缩放系数': '620',
            },
            'FLIGHT_CONTROL': {
                '俯仰角速度比例增益': '0.4',
                '偏航角速度比例增益': '0.8',
                '滚转角速度比例增益': '2.0',
                '俯仰角比例增益': '8',
                '偏航角比例增益': '8',
                '滚转角比例增益': '8',
                '迎角控制增益': '0.0',
                '侧滑角抑制增益': '0.0',
                '俯仰角速度阻尼': '0',
                '偏航角速度阻尼': '0',
                '滚转角速度阻尼': '0',
                '目标X坐标': '0',
                '目标Y坐标': '0',
                '副翼限制': '100',
                '升降舵限制': '100',
                '方向舵限制': '100',
                '期望俯仰角速度限制': '100.0',
                '期望偏航角速度限制': '40.0',
                '期望滚转角速度限制': '40.0',
                '大正杆角度': '8',
                '大正杆增益': '0.16',
                '杆量减益速度': '300',
                '高速俯仰减益': '0.0025',
                '高速偏航减益': '0.0025',
                '高速滚转减益': '0.0025',
                '最小高速俯仰': '0.8',
                '最小高速偏航': '0.2',
                '最小高速滚转': '0.5',
            },
            'MAIN': {
                '更新间隔': '0.03',
                '调试模式': '否',
            }
        }
        
    def load_config(self):
        if not os.path.exists(self.config_file):
            self.create_default_config()
            print(f"已创建默认配置文件: {self.config_file}")
        self.config.read(self.config_file, encoding='utf-8')
        return self.config
    
    def create_default_config(self):
        for section, options in self.default_config.items():
            self.config[section] = options
        with open(self.config_file, 'w', encoding='utf-8') as f:
            self.config.write(f)
    
    def get_key_code(self, key_name):
        value = self.config['KEYS'].get(key_name, '0')
        if value.startswith('0x'):
            return int(value, 16)
        return int(value)
    
    def get_float(self, section, key):
        return float(self.config[section].get(key, '0.0'))
    
    def get_int(self, section, key):
        return int(self.config[section].get(key, '0'))
    
    def get_bool(self, section, key):
        value = self.config[section].get(key, '否')
        return value.lower() in ['是', 'yes', 'true', '1']

# ==================== 窗口检测 ====================
class WindowChecker:
    def __init__(self):
        self.user32 = ctypes.windll.user32
        self.wt_titles = ["War Thunder", "战争雷霆"]
    
    def is_war_thunder_active(self) -> bool:
        try:
            hwnd = self.user32.GetForegroundWindow()
            length = self.user32.GetWindowTextLengthW(hwnd)
            buff = ctypes.create_unicode_buffer(length + 1)
            self.user32.GetWindowTextW(hwnd, buff, length + 1)
            title = buff.value
            for wt_title in self.wt_titles:
                if wt_title in title:
                    return True
            return False
        except:
            return False

# ==================== 按键检测 ====================
class KeyChecker:
    def __init__(self, config_manager):
        self.user32 = ctypes.windll.user32
        self.VK_EQL = config_manager.get_key_code('切换键')  # =键
        
    def is_key_pressed(self, vk_code: int) -> bool:
        try:
            state = self.user32.GetAsyncKeyState(vk_code)
            return (state & 0x8000) != 0
        except:
            return False
    
    def is_eql_pressed(self) -> bool:
        return self.is_key_pressed(self.VK_EQL)

# ==================== 目标方向存储（不再使用鼠标） ====================
class TargetDirectionStore:
    """仅存储目标方向，不再处理鼠标移动"""
    def __init__(self, config_manager):
        self.target_direction = Vector3(0, 0, 1)  # 初始向前
        self.target_distance = 1000.0
        self.max_angle = config_manager.get_float('MOUSE', '最大偏角限制')
    
    def reset_to_forward(self, aircraft_forward: 'Vector3'):
        self.target_direction = aircraft_forward.normalized()
    
    def set_direction(self, direction: 'Vector3'):
        self.target_direction = direction.normalized()
    
    def get_target_direction(self) -> 'Vector3':
        return self.target_direction

# ==================== 3D数学库 ====================
class Vector3:
    def __init__(self, x=0.0, y=0.0, z=0.0):
        self.x = x
        self.y = y
        self.z = z
    
    def __add__(self, other):
        return Vector3(self.x + other.x, self.y + other.y, self.z + other.z)
    
    def __sub__(self, other):
        return Vector3(self.x - other.x, self.y - other.y, self.z - other.z)
    
    def __mul__(self, scalar):
        return Vector3(self.x * scalar, self.y * scalar, self.z * scalar)
    
    def __rmul__(self, scalar):
        return self.__mul__(scalar)
    
    def dot(self, other):
        return self.x * other.x + self.y * other.y + self.z * other.z
    
    def cross(self, other):
        return Vector3(
            self.y * other.z - self.z * other.y,
            self.z * other.x - self.x * other.z,
            self.x * other.y - self.y * other.x
        )
    
    def length(self):
        return math.sqrt(self.x * self.x + self.y * self.y + self.z * self.z)
    
    def normalized(self):
        length = self.length()
        if length > 0:
            return Vector3(self.x / length, self.y / length, self.z / length)
        return Vector3(0, 0, 0)
    
    def distance_to(self, other):
        return (other - self).length()
    
    def angle_to(self, other):
        dot = self.dot(other)
        return math.acos(max(-1.0, min(1.0, dot / (self.length() * other.length()))))

# ==================== 简化版Tkinter显示 ====================
class SimpleTkinterVisualizer:
    def enable_mouse_through(window):
        if sys.platform == "win32":
            try:
                import ctypes
                from ctypes import wintypes
                import win32gui
                hwnd = win32gui.FindWindow(None, u"战雷目标显示器")
                if hwnd != 0 and 'hwnd' in locals():
                    ex_style = ctypes.windll.user32.GetWindowLongW(hwnd, -20)
                    ctypes.windll.user32.SetWindowLongW(hwnd, -20, ex_style | 0x20)
                    return True
                else:
                    return False
            except Exception as e:
                print(f"[WARN] Win32 mouse-through failed: {e}")
        else:
            print("System not supported yet")
        
    def __init__(self, config_manager):
        self.canvas_width = config_manager.get_int('DISPLAY', '画布宽度')
        self.canvas_height = config_manager.get_int('DISPLAY', '画布高度')
        self.scale = config_manager.get_int('DISPLAY', '缩放系数')
        
        self.root = tk.Tk()
        self.root.title("战雷目标显示器")
        self.user32 = ctypes.windll.user32
        self.screen_width = self.user32.GetSystemMetrics(0)
        self.screen_height = self.user32.GetSystemMetrics(1)
        self.root.geometry(f"{self.canvas_width}x{self.canvas_width}+{int((self.screen_width-self.canvas_width)/2)}+{int((self.screen_height-self.canvas_height)/2)}")
        self.mouse_transparent = False
        
        self.root.attributes('-transparentcolor', 'black')
        self.root.attributes('-topmost', True)
        self.root.overrideredirect(True)
        self.window_visible = True
        self.root.attributes('-disabled', True)
        
        self.canvas = tk.Canvas(
            self.root, 
            width=self.canvas_width, 
            height=self.canvas_height, 
            bg='black',
            highlightthickness=0,
            relief='flat'
        )
        self.canvas.pack()
        
        self.center_x = self.canvas_width // 2
        self.center_y = self.canvas_height // 2
        self.lock_text = None
        
        self.enable_mouse_through()
        self.init_canvas_elements()
        self.root.after(50, self.update_loop)
    
    def init_canvas_elements(self):
        self.center_dot = self.canvas.create_oval(
            self.center_x - 2, self.center_y - 2,
            self.center_x + 2, self.center_y + 2,
            fill='white', outline='white', width=1
        )
        self.target_circle = self.canvas.create_oval(
            self.center_x - 15, self.center_y - 15,
            self.center_x + 15, self.center_y + 15,
            outline='white', width=2, fill=''
        )
        self.target_line = self.canvas.create_line(
            self.center_x, self.center_y,
            self.center_x, self.center_y,
            fill='white', width=1, dash=(5, 5)
        )
    
    def update_target_position(self, local_x, local_y, target_locked=False):
        local_x = math.sin(local_x/180*math.pi)
        local_y = math.sin(local_y/180*math.pi)
        screen_x = self.center_x + local_x * self.scale
        screen_y = self.center_y - local_y * self.scale
        margin = 20
        screen_x = max(margin, min(self.canvas_width - margin, screen_x))
        screen_y = max(margin, min(self.canvas_height - margin, screen_y))
        
        self.canvas.coords(
            self.target_circle,
            screen_x - 15, screen_y - 15,
            screen_x + 15, screen_y + 15
        )
        self.canvas.coords(
            self.target_line,
            self.center_x, self.center_y,
            screen_x, screen_y
        )
        
        distance = math.sqrt(local_x**2 + local_y**2)
        if target_locked:
            self.canvas.itemconfig(self.target_circle, outline='purple')
            self.canvas.itemconfig(self.target_line, fill='purple')
            if self.lock_text:
                self.canvas.delete(self.lock_text)
            self.lock_text = self.canvas.create_text(
                self.center_x, self.center_y - 40,
                text="目标锁定", fill='purple', font=('Arial', 12, 'bold')
            )
        else:
            if distance > 0.5:
                self.canvas.itemconfig(self.target_circle, outline='yellow')
                self.canvas.itemconfig(self.target_line, fill='yellow')
            elif distance > 0.2:
                self.canvas.itemconfig(self.target_circle, outline='orange')
                self.canvas.itemconfig(self.target_line, fill='orange')
            else:
                self.canvas.itemconfig(self.target_circle, outline='white')
                self.canvas.itemconfig(self.target_line, fill='white')
            if self.lock_text:
                self.canvas.delete(self.lock_text)
                self.lock_text = None
    
    def draw(self, local_x, local_y, aircraft_roll=0, target_locked=False):
        self.update_target_position(local_x, local_y, target_locked)
        self.root.update_idletasks()
    
    def update_loop(self):
        if not self.mouse_transparent:
            self.mouse_transparent = self.enable_mouse_through()
        global wt_active, plane_active
        if wt_active and plane_active:
            self.root.after(0, self.show_window)
        else:
            self.root.after(0, self.hide_window)
        self.root.after(50, self.update_loop)
    
    def run(self):
        try:
            self.root.mainloop()
        except Exception as e:
            print(f"Tkinter错误: {e}")
    
    def show_window(self):
        if not self.window_visible:
            self.root.deiconify()
            self.window_visible = True
    
    def hide_window(self):
        if self.window_visible:
            self.root.withdraw()
            self.window_visible = False
    
    def close(self):
        if self.root:
            self.root.quit()
            self.root.destroy()

# ==================== 虚拟摇杆控制器 ====================
class VirtualJoystick:
    def __init__(self, device_id=1):
        try:
            self.joystick = pyvjoy.VJoyDevice(device_id)
            self.axis_min = 1
            self.axis_max = 32768
            self.axis_center = 16384
            print(f"✓ 虚拟摇杆设备 {device_id} 初始化成功")
        except Exception as e:
            print(f"✗ 虚拟摇杆初始化失败: {e}")
            raise
    
    def _map_axis(self, value: float) -> int:
        scaled = (value + 1) / 2
        return int(self.axis_min + scaled * (self.axis_max - self.axis_min))
    
    def set_axes(self, pitch: float, roll: float, yaw: float = 0.0, throttle: float = 0.5):
        try:
            pitch = max(-1.0, min(1.0, pitch))
            roll = max(-1.0, min(1.0, roll))
            yaw = max(-1.0, min(1.0, yaw))
            throttle = max(0.0, min(1.0, throttle))
            pitch_axis = self._map_axis(pitch)
            roll_axis = self._map_axis(roll)
            yaw_axis = self._map_axis(yaw)
            throttle_axis = self._map_axis(throttle * 2 - 1)
            self.joystick.set_axis(pyvjoy.HID_USAGE_X, roll_axis)
            self.joystick.set_axis(pyvjoy.HID_USAGE_Y, pitch_axis)
            self.joystick.set_axis(pyvjoy.HID_USAGE_Z, yaw_axis)
            self.joystick.set_axis(pyvjoy.HID_USAGE_RZ, throttle_axis)
        except Exception as e:
            print(f"设置摇杆轴失败: {e}")
    
    def reset(self):
        try:
            center = self._map_axis(0.0)
            self.joystick.set_axis(pyvjoy.HID_USAGE_X, center)
            self.joystick.set_axis(pyvjoy.HID_USAGE_Y, center)
            self.joystick.set_axis(pyvjoy.HID_USAGE_Z, center)
        except:
            pass

# ==================== 战雷数据读取 ====================
def get_flight_data() -> Optional[Dict[str, float]]:
    global plane_active
    try:
        state_resp = requests.get("http://127.0.0.1:8111/state", timeout=0.2)
        ind_resp = requests.get("http://127.0.0.1:8111/indicators", timeout=0.2)
        if state_resp.status_code == 200 and ind_resp.status_code == 200:
            state = state_resp.json()
            ind = ind_resp.json()
            yaw_raw = ind.get('compass', 0.0)
            yaw_normalized = yaw_raw
            if yaw_normalized > 180:
                yaw_normalized -= 360
            pitch_raw = ind.get('aviahorizon_pitch', 0.0)
            pitch_with_sign = -pitch_raw
            plane_active = True
            return {
                'altitude': state.get('H, m', 0.0),
                'speed_kmh': state.get('TAS, km/h', 0.0),
                'pitch': pitch_with_sign,
                'roll': ind.get('aviahorizon_roll', 0.0),
                'yaw': yaw_normalized,
                'compass': ind.get('compass', 0.0),
                'AoA': state.get('AoA, deg', 0.0),
                'AoS': state.get('AoS, deg', 0.0),
                'aileron': state.get('aileron, %', 0.0),
                'elevator': state.get('elevator, %', 0.0),
                'rudder': state.get('rudder, %', 0.0),
            }
    except Exception as e:
        print(f"读取战雷数据失败: {e}")
        plane_active = False
    return None

def fetch_map_data() -> Optional[Dict]:
    """从 map_obj.json 获取玩家位置、朝向以及机场/轰炸点列表"""
    try:
        resp = requests.get("http://127.0.0.1:8111/map_obj.json", timeout=0.2)
        if resp.status_code != 200:
            return None
        objects = resp.json()
    except:
        return None

    airfields = []
    bomb_points = []
    player_x = player_y = 0.0
    heading = 0.0
    player_found = False

    for obj in objects:
        t = obj.get("type", "")
        if t == "aircraft" and obj.get("icon") == "Player":
            player_x = obj.get("x", 0.5)
            player_y = obj.get("y", 0.5)
            dx = obj.get("dx", 0.0)
            dy = obj.get("dy", 0.0)
            heading = math.degrees(math.atan2(dx, -dy)) % 360
            player_found = True
        elif t == "airfield":
            if "sx" in obj and "ex" in obj:
                x = (obj["sx"] + obj["ex"]) / 2
                y = (obj["sy"] + obj["ey"]) / 2
                airfields.append((x, y))
            elif "x" in obj:
                airfields.append((obj["x"], obj["y"]))
        elif t in ("bombing_point", "bombing_target", "bomb_point"):
            if "x" in obj:
                bomb_points.append((obj["x"], obj["y"]))

    if not player_found:
        try:
            ind = requests.get("http://127.0.0.1:8111/indicators", timeout=0.2).json()
            heading = ind.get("compass", 0.0) % 360
        except:
            pass

    return {
        'player_x': player_x,
        'player_y': player_y,
        'heading': heading,
        'airfields': airfields,
        'bomb_points': bomb_points
    }

# ==================== 数据记录 ====================
class DataTrack:
    def __init__(self):
        self.last_time = time.time()
        self.old_data = []
        self.last_pitch = 0.0
        self.last_roll = 0.0
        self.last_compass = 0.0
        self.pitch = 0.0
        self.roll = 0.0
        self.compass = 0.0
        self.pitch_d = 0.0
        self.roll_d = 0.0
        self.compass_d = 0.0

    def update(self, target_direction):
        now = time.time()
        dt = now - self.last_time
        data = get_flight_data()
        if not data:
            time.sleep(0.1)
            return None
        if self.old_data == []:
            self.old_data = data
            return None
        if dt > 0:
            current_pitch = data['pitch']
            current_roll = data['roll']
            current_yaw = data['yaw']
            data["aircraft_forward"], data["aircraft_up"], data["aircraft_right"] = euler_to_vector(
                current_pitch, current_yaw, current_roll
            )
            old_forward, old_up, old_right = euler_to_vector(
                self.old_data['pitch'], self.old_data['yaw'], self.old_data['roll']
            )
            data["target_direction"] = target_direction
            data['local_x'] = -math.asin(data["target_direction"].dot(data["aircraft_right"]))/math.pi*180
            data['local_y'] = math.asin(data["target_direction"].dot(data["aircraft_up"]))/math.pi*180
            delta_yaw = math.asin(old_forward.dot(data["aircraft_right"]))/math.pi*180
            delta_pitch = math.asin(old_forward.dot(data["aircraft_up"]))/math.pi*180
            delta_roll = self.old_data['roll'] - data['roll']
            data['d_yaw'] = -delta_yaw/dt
            data['d_pitch'] = -delta_pitch/dt
            data['d_roll'] = -delta_roll/dt
            self.last_time = time.time()
            self.old_data = data
            return data

# ==================== 方向向量计算 ====================
def euler_to_vector(pitch: float, yaw: float, roll: float = 0.0) -> Tuple[Vector3, Vector3, Vector3]:
    pitch_rad = math.radians(pitch)
    yaw_rad = math.radians(yaw)
    roll_rad = math.radians(roll)
    forward = Vector3(
        math.sin(yaw_rad) * math.cos(pitch_rad),
        math.sin(pitch_rad),
        math.cos(yaw_rad) * math.cos(pitch_rad)
    )
    world_up = Vector3(0, 1, 0)
    right_no_roll = forward.cross(world_up).normalized()
    if right_no_roll.length() < 0.1:
        right_no_roll = Vector3(1, 0, 0)
    up_no_roll = right_no_roll.cross(forward).normalized()
    if abs(roll) > 0.1:
        roll_rotation = Quaternion.from_axis_angle(forward, roll_rad)
        right = roll_rotation.rotate_vector(right_no_roll)
        up = roll_rotation.rotate_vector(up_no_roll)
    else:
        right = right_no_roll
        up = up_no_roll
    return forward.normalized(), up.normalized(), right.normalized()

def vector_to_euler(vector: Vector3) -> Tuple[float, float]:
    pitch_rad = math.asin(max(-1.0, min(1.0, vector.y)))
    yaw_rad = math.atan2(vector.x, vector.z)
    pitch = math.degrees(pitch_rad)
    yaw = math.degrees(yaw_rad)
    yaw = yaw % 360
    if yaw > 180:
        yaw -= 360
    return pitch, yaw

class Quaternion:
    @staticmethod
    def from_axis_angle(axis: Vector3, angle: float):
        class Rotation:
            def __init__(self, axis, angle):
                self.axis = axis.normalized()
                self.angle = angle
                self.cos_theta = math.cos(angle)
                self.sin_theta = math.sin(angle)
            def rotate_vector(self, v: Vector3) -> Vector3:
                cross = self.axis.cross(v)
                dot = self.axis.dot(v)
                return v * self.cos_theta + cross * self.sin_theta + self.axis * dot * (1 - self.cos_theta)
        return Rotation(axis, angle)

# ===================== 飞控 ====================
class FixedWingController:
    def __init__(self, config_manager):
        self.K_p_p = config_manager.get_float('FLIGHT_CONTROL', '俯仰角速度比例增益')
        self.K_p_y = config_manager.get_float('FLIGHT_CONTROL', '偏航角速度比例增益')
        self.K_p_r = config_manager.get_float('FLIGHT_CONTROL', '滚转角速度比例增益')
        self.K_att_pitch = config_manager.get_float('FLIGHT_CONTROL', '俯仰角比例增益')
        self.K_att_yaw = config_manager.get_float('FLIGHT_CONTROL', '偏航角比例增益')
        self.K_att_roll = config_manager.get_float('FLIGHT_CONTROL', '滚转角比例增益')
        self.K_aoa = config_manager.get_float('FLIGHT_CONTROL', '迎角控制增益')
        self.K_aos = config_manager.get_float('FLIGHT_CONTROL', '侧滑角抑制增益')
        self.K_d_p = config_manager.get_float('FLIGHT_CONTROL', '俯仰角速度阻尼')
        self.K_d_y = config_manager.get_float('FLIGHT_CONTROL', '偏航角速度阻尼')
        self.K_d_r = config_manager.get_float('FLIGHT_CONTROL', '滚转角速度阻尼')
        self.target_x = config_manager.get_float('FLIGHT_CONTROL', '目标X坐标')
        self.target_y = config_manager.get_float('FLIGHT_CONTROL', '目标Y坐标')
        self.delta_a_limit = config_manager.get_int('FLIGHT_CONTROL', '副翼限制')
        self.delta_e_limit = config_manager.get_int('FLIGHT_CONTROL', '升降舵限制')
        self.delta_r_limit = config_manager.get_int('FLIGHT_CONTROL', '方向舵限制')
        self.dp_desired_limit = config_manager.get_float('FLIGHT_CONTROL', '期望俯仰角速度限制')
        self.dy_desired_limit = config_manager.get_float('FLIGHT_CONTROL', '期望偏航角速度限制')
        self.dr_desired_limit = config_manager.get_float('FLIGHT_CONTROL', '期望滚转角速度限制')
        self.p_more_angle = config_manager.get_float('FLIGHT_CONTROL', '大正杆角度')
        self.K_p_more = config_manager.get_float('FLIGHT_CONTROL', '大正杆增益')
        self.less_control_speed = config_manager.get_float('FLIGHT_CONTROL', '杆量减益速度')
        self.high_speed_Kp_decrease = config_manager.get_float('FLIGHT_CONTROL', '高速俯仰减益')
        self.high_speed_Ky_decrease = config_manager.get_float('FLIGHT_CONTROL', '高速偏航减益')
        self.high_speed_Kr_decrease = config_manager.get_float('FLIGHT_CONTROL', '高速滚转减益')
        self.high_speed_Kp_min = config_manager.get_float('FLIGHT_CONTROL', '最小高速俯仰')
        self.high_speed_Ky_min = config_manager.get_float('FLIGHT_CONTROL', '最小高速偏航')
        self.high_speed_Kr_min = config_manager.get_float('FLIGHT_CONTROL', '最小高速滚转')

    def wrap_angle(self, angle):
        while angle > 180:
            angle -= 360
        while angle < -180:
            angle += 360
        return angle
    
    def clamp(self, value, min_val, max_val):
        return max(min_val, min(value, max_val))
    
    def control(self, dp, dy, dr, AoA, AoS, target_x_view, target_y_view, speed):
        error_x = target_x_view - self.target_x
        error_y = target_y_view - self.target_y
        
        if error_y > self.p_more_angle:
            Kp_temp = self.K_att_pitch + self.K_p_more * (error_y - self.p_more_angle) * self.K_att_pitch
        else:
            Kp_temp = self.K_att_pitch

        dp_desired = Kp_temp * error_y - self.K_aoa * AoA
        dy_desired = -self.K_att_yaw * error_x - self.K_aos * AoS
        # 滚转目标强制为0，使飞机归正
        dr_desired = 0.0

        dp_desired = self.clamp(dp_desired, -self.dp_desired_limit, self.dp_desired_limit)
        dy_desired = self.clamp(dy_desired, -self.dy_desired_limit, self.dy_desired_limit)
        dr_desired = self.clamp(dr_desired, -self.dr_desired_limit, self.dr_desired_limit)

        delta_a = self.K_p_r * (dr_desired - dr) - self.K_d_r * dr
        delta_e = self.K_p_p * (dp_desired - dp) - self.K_d_p * dp
        delta_r = self.K_p_y * (dy_desired - dy) - self.K_d_y * dy - self.K_aos * AoS

        delta_a = -self.clamp(delta_a, -self.delta_a_limit, self.delta_a_limit)
        delta_e = self.clamp(delta_e, -self.delta_e_limit, self.delta_e_limit)
        delta_r = -self.clamp(delta_r, -self.delta_r_limit, self.delta_r_limit)

        if speed > self.less_control_speed:
            additional_speed = speed - self.less_control_speed
            delta_a = delta_a * max((1 - additional_speed * self.high_speed_Kr_decrease), self.high_speed_Kr_min)
            delta_e = delta_e * max((1 - additional_speed * self.high_speed_Kp_decrease), self.high_speed_Kp_min)
            delta_r = delta_r * max((1 - additional_speed * self.high_speed_Ky_decrease), self.high_speed_Ky_min)
        
        return int(round(delta_a)), int(round(delta_e)), int(round(delta_r))

# ==================== 主控制器 ====================
class MouseFlightMainController:
    def __init__(self, config_manager):
        print("=== 战雷自动驾驶系统 ===")
        self.update_interval = config_manager.get_float('MAIN', '更新间隔')
        self.debug_mode = config_manager.get_bool('MAIN', '调试模式')
        self.last_active = False
        self.window_checker = WindowChecker()
        self.key_checker = KeyChecker(config_manager)
        self.target_store = TargetDirectionStore(config_manager)
        self.joystick = VirtualJoystick(device_id=1)
        self.controller = FixedWingController(config_manager)
        self.datatrack = DataTrack()
        self.running = False
        global wt_active, plane_active
        wt_active = False
        plane_active = False
        self.last_print_time = 0
        self.target_locked = False
        self.last_key_state = False
        self.tk_visualizer = None
        print("系统初始化完成")
        print("按 = 键切换锁定状态，初始为归中")
        print("按Ctrl+C停止")
    
    def _find_best_target(self, aircraft_yaw, player_x, player_y, airfields, bomb_points):
        """返回水平夹角最小的目标（方位角，地图坐标），以及水平距离（地图坐标差*100000）"""
        all_targets = airfields + bomb_points
        if not all_targets:
            return None, None, None
        
        best_target = None
        best_angle_diff = float('inf')
        best_dist = 0.0
        
        for tx, ty in all_targets:
            dx = tx - player_x
            dy = ty - player_y
            # 目标方位角（0°北，顺时针）
            azimuth = math.degrees(math.atan2(dx, -dy)) % 360
            # 飞机当前偏航角（0°北，顺时针）
            diff = abs((azimuth - aircraft_yaw + 180) % 360 - 180)  # 角度差
            # print(f"目标({tx:.3f}, {ty:.3f}) 方位角: {azimuth:.2f}° 与飞机偏航角: {aircraft_yaw:.2f}° 差值: {diff:.2f}°")
            if diff < best_angle_diff:
                best_angle_diff = diff
                best_target = (tx, ty)
                best_azimuth = azimuth
                best_dist = math.hypot(dx, dy) * 100000  # 转换为米
        # print(f"最佳目标: {best_target} 方位角: {best_azimuth:.2f}° 距离: {best_dist:.2f}米")
        return best_target, best_azimuth, best_dist
    
    def control_loop(self):
        self.running = True
        try:
            while self.running:
                global wt_active
                wt_active = self.window_checker.is_war_thunder_active()
                if wt_active != self.last_active:
                    pass  # 不再需要重置鼠标
                self.last_active = wt_active
                if not wt_active:
                    self.joystick.reset()
                    time.sleep(0.1)
                    continue
                
                # =键切换锁定状态
                if self.key_checker.is_eql_pressed():
                    if not self.last_key_state:
                        self.target_locked = not self.target_locked
                        print(f"锁定状态: {'锁定' if self.target_locked else '归中'}")
                self.last_key_state = self.key_checker.is_eql_pressed()
                
                # 获取飞行数据
                data = self.datatrack.update(self.target_store.get_target_direction())
                if not data:
                    if self.datatrack.old_data:
                        self.target_store.reset_to_forward(
                            euler_to_vector(self.datatrack.old_data['pitch'], self.datatrack.old_data['yaw'], self.datatrack.old_data['roll'])[0]
                        )
                    time.sleep(0.1)
                    continue
                
                # 锁定状态计算目标方向
                if self.target_locked:
                    map_data = fetch_map_data()
                    if map_data:
                        best_target, target_azimuth, dist = self._find_best_target(
                            data['yaw'], map_data['player_x'], map_data['player_y'],
                            map_data['airfields'], map_data['bomb_points']
                        )
                        # if best_target and dist < 2000:
                        #     # 水平距离小于2000米，脱锁
                        #     self.target_locked = False
                        #     print("目标距离过近，脱锁")
                        if best_target is not None:
                            # 根据高度设定俯仰目标
                            alt = data['altitude']
                            if alt > 2500:
                                target_pitch = -5.0
                            elif alt < 1000:
                                target_pitch = 5.0
                            else:
                                target_pitch = 0.0
                            # 目标方向向量（不考虑滚转）
                            target_dir, _, _ = euler_to_vector(target_pitch, target_azimuth, 0.0)
                            self.target_store.set_direction(target_dir)
                        else:
                            # 没有目标，归中
                            self.target_store.reset_to_forward(data['aircraft_forward'])
                    else:
                        # 无法获取地图数据，归中
                        self.target_store.reset_to_forward(data['aircraft_forward'])
                else:
                    # 归中状态，目标方向为飞机前向
                    self.target_store.reset_to_forward(data['aircraft_forward'])
                
                # 飞控
                output = {'a': 0, 'e': 0, 'r': 0}
                output['a'], output['e'], output['r'] = self.controller.control(
                    data['d_pitch'], data['d_yaw'], data['d_roll'],
                    data['AoA'], data['AoS'],
                    data['local_x'], data['local_y'], data['speed_kmh']
                )
                self.joystick.set_axes(
                    pitch=output['e']/100,
                    roll=output['a']/100,
                    yaw=output['r']/100,
                    throttle=0.5
                )
                
                current_time = time.time()
                if current_time - self.last_print_time > 0.05:
                    if self.tk_visualizer:
                        self.tk_visualizer.draw(data['local_x'], data['local_y'], data['roll'], self.target_locked)
                    if self.debug_mode:
                        print(f"pitch:{data['pitch']:.2f} yaw:{data['yaw']:.2f} roll:{data['roll']:.2f} "
                              f"target x:{data['local_x']:.2f} y:{data['local_y']:.2f} "
                              f"ail:{output['a']}% elev:{output['e']}% rud:{output['r']}%")
                    self.last_print_time = current_time
                
                time.sleep(self.update_interval)
                
        except KeyboardInterrupt:
            print("\n接收到停止信号...")
        except Exception as e:
            print(f"控制循环错误: {e}")
            import traceback
            traceback.print_exc()
        finally:
            self.stop()
    
    def start(self):
        print("正在连接到战雷...")
        retry_count = 0
        while retry_count < 10:
            data = get_flight_data()
            if data:
                print("✓ 成功连接到战雷")
                break
            else:
                retry_count += 1
                print(f"等待战雷连接... ({retry_count}/10)")
                time.sleep(1)
        if retry_count >= 10:
            print("✗ 无法连接到战雷，请确保游戏正在运行且开启了本地数据读取")
            return
        print("开始控制循环...")
        self.control_loop()
    
    def stop(self):
        self.running = False
        self.joystick.reset()
        if self.tk_visualizer:
            self.tk_visualizer.close()
        print("\n系统已停止")

if __name__ == "__main__":
    try:
        import pyvjoy
        import requests
    except ImportError as e:
        print(f"依赖缺失: {e}")
        exit(1)
    
    print("战雷自动驾驶系统 v3.0")
    print("=" * 50)
    config_manager = ConfigManager()
    config = config_manager.load_config()
    tk_visualizer = SimpleTkinterVisualizer(config_manager)
    controller = MouseFlightMainController(config_manager)
    controller.tk_visualizer = tk_visualizer
    controller_thread = threading.Thread(target=controller.start, daemon=True)
    controller_thread.start()
    tk_visualizer.run()

