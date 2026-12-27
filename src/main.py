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
from pathlib import Path

wt_active = False
plane_active = False

# ==================== 配置文件管理 ====================
class ConfigManager:
    def __init__(self, config_file=None):
        if config_file is None:
            if getattr(sys, "frozen", False):
                config_file = Path(sys.executable).resolve().with_name("settings.txt")
            else:
                config_file = Path(__file__).resolve().parents[1] / "settings.txt"
        self.config_file = config_file
        self.config = configparser.ConfigParser()
        self.default_config = {
            'KEYS': {
                '地图键': '0x4D',      # M键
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
        """加载配置文件，如果不存在则创建默认配置"""
        if not os.path.exists(self.config_file):
            self.create_default_config()
            print(f"已创建默认配置文件: {self.config_file}")
        
        self.config.read(self.config_file, encoding='utf-8')
        return self.config
    
    def create_default_config(self):
        """创建默认配置文件"""
        for section, options in self.default_config.items():
            self.config[section] = options
        
        with open(self.config_file, 'w', encoding='utf-8') as f:
            self.config.write(f)
    
    def get_key_code(self, key_name):
        """获取键码（支持十六进制和十进制）"""
        value = self.config['KEYS'].get(key_name, '0')
        if value.startswith('0x'):
            return int(value, 16)
        return int(value)
    
    def get_float(self, section, key):
        """获取浮点数值"""
        return float(self.config[section].get(key, '0.0'))
    
    def get_int(self, section, key):
        """获取整数值"""
        return int(self.config[section].get(key, '0'))
    
    def get_bool(self, section, key):
        """获取布尔值"""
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
        
        # 从配置文件读取键码
        self.VK_M = config_manager.get_key_code('地图键')  # M键
        self.VK_EQL = config_manager.get_key_code('切换键')  # =键
        
    def is_key_pressed(self, vk_code: int) -> bool:
        """检查指定按键是否被按下"""
        try:
            # 获取按键状态，高位为1表示按下
            state = self.user32.GetAsyncKeyState(vk_code)
            return (state & 0x8000) != 0
        except:
            return False
    
    def is_m_pressed(self) -> bool:
        """检查M键是否被按下"""
        return self.is_key_pressed(self.VK_M)
    
    def is_eql_pressed(self) -> bool:
        """检查=键是否被按下"""
        return self.is_key_pressed(self.VK_EQL)

# ==================== 鼠标控制器 ====================
class MouseController:
    def __init__(self, config_manager):
        self.user32 = ctypes.windll.user32
        self.screen_width = self.user32.GetSystemMetrics(0)
        self.screen_height = self.user32.GetSystemMetrics(1)
        self.center_x = self.screen_width // 2
        self.center_y = self.screen_height // 2
        
        # 鼠标目标方向（相对于飞机前向的单位向量）
        self.target_direction = Vector3(0, 0, 1)  # 初始向前
        self.target_distance = 1000.0  # 虚拟目标距离，用于显示
        
        # 从配置文件读取鼠标灵敏度
        self.sensitivity = config_manager.get_float('MOUSE', '灵敏度')
        
        # 鼠标移动量
        self.mouse_dx = 0
        self.mouse_dy = 0
        
        # 从配置文件读取最大偏角限制
        self.max_angle = config_manager.get_float('MOUSE', '最大偏角限制')
        
        # 锁定状态
        self.target_locked = False
        self.lock_key_pressed = False
        
    def update_mouse_position(self) -> Tuple[int, int]:
        """更新鼠标位置并返回移动量"""
        point = ctypes.wintypes.POINT()
        self.user32.GetCursorPos(ctypes.byref(point))
        current_x, current_y = point.x, point.y
        
        # 计算相对于中心的偏移
        dx = (current_x - self.center_x)
        dy = current_y - self.center_y

        if dx != 0 or dy != 0:
            self.user32.SetCursorPos(self.center_x, self.center_y)
        
        if dx**2 + dy**2 >10000:
            dx, dy = 0, 0

        # 保存移动量（Unity中Y轴是反的）
        self.mouse_dx = dx
        self.mouse_dy = -dy  # Y轴取反
        
        # 立即将鼠标拉回中心
        
        return self.mouse_dx, self.mouse_dy
    
    def update_target_direction(self, aircraft_forward: 'Vector3',
                               aircraft_up: 'Vector3',
                               aircraft_right: 'Vector3',
                               lock_target: bool = False):
        """
        根据鼠标移动更新目标方向（球面坐标）
        
        参数:
            lock_target: 如果为True，则锁定目标，不随鼠标移动
        """
        # 如果锁定目标，不更新目标方向
        if lock_target:
            # 重置鼠标移动量，但不更新目标方向
            self.mouse_dx = 0
            self.mouse_dy = 0
            return
        
        if abs(self.mouse_dx) < 1 and abs(self.mouse_dy) < 1:
            return
        
        # 将鼠标移动转换为角度变化
        delta_yaw = self.mouse_dx * self.sensitivity   # 绕上轴的旋转（偏航）
        delta_pitch = self.mouse_dy * self.sensitivity  # 绕右轴的旋转（俯仰）
        
        # 当前目标方向
        current_dir = self.target_direction
        
        # 1. 先绕飞机上轴旋转（偏航）
        if abs(delta_yaw) > 0.0001:
            yaw_rotation = self.rotate_around_axis(aircraft_up, delta_yaw)
            current_dir = yaw_rotation.rotate_vector(current_dir)
        
        # 2. 再绕飞机右轴旋转（俯仰）
        if abs(delta_pitch) > 0.0001:
            pitch_rotation = self.rotate_around_axis(aircraft_right, delta_pitch)
            current_dir = pitch_rotation.rotate_vector(current_dir)
        
        # 3. 确保目标方向是单位向量
        current_dir = current_dir.normalized()
        
        # 4. 限制最大偏角（相对于飞机前向）
        forward_dot = current_dir.dot(aircraft_forward)
        current_angle = math.degrees(math.acos(max(-1.0, min(1.0, forward_dot))))
        
        if current_angle > self.max_angle:
            # 将方向限制在最大角度内
            t = self.max_angle / current_angle
            # 在飞机前向和目标方向之间插值
            limited_dir = aircraft_forward * (1 - t) + current_dir * t
            current_dir = limited_dir.normalized()
        
        # 更新目标方向
        self.target_direction = current_dir
        
        # 重置鼠标移动量
        self.mouse_dx = 0
        self.mouse_dy = 0
    
    def rotate_around_axis(self, axis: 'Vector3', angle: float):
        """绕轴旋转"""
        class Rotation:
            def __init__(self, axis, angle):
                self.axis = axis.normalized()
                self.angle = angle
                self.cos_theta = math.cos(angle)
                self.sin_theta = math.sin(angle)
            
            def rotate_vector(self, v: Vector3) -> Vector3:
                # 罗德里格旋转公式
                cross = self.axis.cross(v)
                dot = self.axis.dot(v)
                return v * self.cos_theta + cross * self.sin_theta + self.axis * dot * (1 - self.cos_theta)
        
        return Rotation(axis, angle)
    
    def get_target_direction(self) -> 'Vector3':
        """获取鼠标指向的目标方向（单位向量）"""
        return self.target_direction
    
    def get_target_position(self, aircraft_position: 'Vector3') -> 'Vector3':
        """获取目标位置（用于显示）"""
        return aircraft_position + (self.target_direction * self.target_distance)
    
    def reset_target_to_forward(self, aircraft_forward: 'Vector3'):
        """将目标重置为飞机前向方向"""
        self.target_direction = aircraft_forward.normalized()

# ==================== 3D数学库 ====================
class Vector3:
    """3D向量类"""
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
        """计算与另一个向量的夹角（弧度）"""
        dot = self.dot(other)
        return math.acos(max(-1.0, min(1.0, dot / (self.length() * other.length()))))

# ==================== 简化版Tkinter显示 ====================
class SimpleTkinterVisualizer:
    def enable_mouse_through(window):
        """跨平台鼠标穿透启用函数"""
        if sys.platform == "win32":
            # Windows: 设置 WS_EX_TRANSPARENT
            try:
                import ctypes
                from ctypes import wintypes
                import win32gui
                hwnd = win32gui.FindWindow(None, u"战雷目标显示器")
                # print(hwnd)
                if hwnd != 0 and 'hwnd' in locals():
                    ex_style = ctypes.windll.user32.GetWindowLongW(hwnd, -20)  # GWL_EXSTYLE
                    ctypes.windll.user32.SetWindowLongW(hwnd, -20, ex_style | 0x20)  # WS_EX_TRANSPARENT
                    return True
                else:
                    return False
            except Exception as e:
                print(f"[WARN] Win32 mouse-through failed: {e}")
        else:
            print("System not supported yet")
        
    def __init__(self, config_manager):
        # 从配置文件读取显示参数
        self.canvas_width = config_manager.get_int('DISPLAY', '画布宽度')
        self.canvas_height = config_manager.get_int('DISPLAY', '画布高度')
        self.scale = config_manager.get_int('DISPLAY', '缩放系数')
        
        # 创建主窗口
        self.root = tk.Tk()
        self.root.title("战雷目标显示器")
        self.user32 = ctypes.windll.user32
        self.screen_width = self.user32.GetSystemMetrics(0)
        self.screen_height = self.user32.GetSystemMetrics(1)
        self.root.geometry(f"{self.canvas_width}x{self.canvas_width}+{int((self.screen_width-self.canvas_width)/2)}+{int((self.screen_height-self.canvas_height)/2)}")
        self.mouse_transparent = False
        
        # 设置窗口透明
        self.root.attributes('-transparentcolor', 'black')
        self.root.attributes('-topmost', True)  # 窗口置顶
        self.root.overrideredirect(True)  # 无边框窗口

        self.window_visible = True

        # 设置窗口点击穿透
        self.root.attributes('-disabled', True)             # 禁用窗口
        
        # 创建画布
        self.canvas = tk.Canvas(
            self.root, 
            width=self.canvas_width, 
            height=self.canvas_height, 
            bg='black',  # 黑色背景，会被透明化
            highlightthickness=0,  # 无边框
            relief='flat'          # 平面样式
        )
        self.canvas.pack()
        
        # 中心点
        self.center_x = self.canvas_width // 2
        self.center_y = self.canvas_height // 2

        # 锁定状态显示文本
        self.lock_text = None
        
        self.enable_mouse_through()
        
        # 初始化图形元素
        self.init_canvas_elements()
        
        # 启动更新循环
        self.root.after(50, self.update_loop)
    
    def init_canvas_elements(self):
        """初始化画布上的图形元素"""
        # 中心点（白色小点）
        self.center_dot = self.canvas.create_oval(
            self.center_x - 2, self.center_y - 2,
            self.center_x + 2, self.center_y + 2,
            fill='white', outline='white', width=1
        )
        
        # 目标点（半径15像素，粗2像素的空心圆）
        self.target_circle = self.canvas.create_oval(
            self.center_x - 15, self.center_y - 15,
            self.center_x + 15, self.center_y + 15,
            outline='white', width=2, fill=''  # 空心圆
        )
        
        # 目标方向线（白色虚线）
        self.target_line = self.canvas.create_line(
            self.center_x, self.center_y,
            self.center_x, self.center_y,
            fill='white', width=1, dash=(5, 5)  # 虚线
        )
    
    def update_target_position(self, local_x, local_y, target_locked=False):
        """更新目标点在画布上的位置"""
        # 计算屏幕坐标
        # 飞机参考系：X轴向右，Y轴向上
        # 画布坐标系：X轴向右，Y轴向下
        local_x=math.sin(local_x/180*math.pi)
        local_y=math.sin(local_y/180*math.pi)

        screen_x = self.center_x + local_x * self.scale
        screen_y = self.center_y - local_y * self.scale  # Y轴反转
        
        # 限制在画布内（留出边缘）
        margin = 20
        screen_x = max(margin, min(self.canvas_width - margin, screen_x))
        screen_y = max(margin, min(self.canvas_height - margin, screen_y))
        
        # 更新目标圆圈位置
        self.canvas.coords(
            self.target_circle,
            screen_x - 15, screen_y - 15,
            screen_x + 15, screen_y + 15
        )
        
        # 更新目标方向线
        self.canvas.coords(
            self.target_line,
            self.center_x, self.center_y,
            screen_x, screen_y
        )
        
        # 计算目标距离中心的距离
        distance = math.sqrt(local_x**2 + local_y**2)
        
        # 根据锁定状态和目标距离改变颜色
        if target_locked:
            # 锁定状态：使用紫色
            self.canvas.itemconfig(self.target_circle, outline='purple')
            self.canvas.itemconfig(self.target_line, fill='purple')
            
            # 显示锁定状态文本
            if self.lock_text:
                self.canvas.delete(self.lock_text)
            self.lock_text = self.canvas.create_text(
                self.center_x, self.center_y - 40,
                text="目标锁定", fill='purple', font=('Arial', 12, 'bold')
            )
        else:
            # 根据距离改变目标圆圈颜色
            if distance > 0.5:
                self.canvas.itemconfig(self.target_circle, outline='yellow')
                self.canvas.itemconfig(self.target_line, fill='yellow')
            elif distance > 0.2:
                self.canvas.itemconfig(self.target_circle, outline='orange')
                self.canvas.itemconfig(self.target_line, fill='orange')
            else:
                self.canvas.itemconfig(self.target_circle, outline='white')
                self.canvas.itemconfig(self.target_line, fill='white')
            
            # 清除锁定状态文本
            if self.lock_text:
                self.canvas.delete(self.lock_text)
                self.lock_text = None
    
    def draw(self, local_x, local_y, aircraft_roll=0, target_locked=False):
        """更新显示"""
        self.update_target_position(local_x, local_y, target_locked)
        
        # 更新Tkinter显示
        self.root.update_idletasks()
    
    def update_loop(self):
        if not self.mouse_transparent:
            self.mouse_transparent=self.enable_mouse_through()
        global wt_active,plane_active
        if wt_active and plane_active:
            # 在主线程中显示窗口
            self.root.after(0, self.show_window)
        else:
            # 在主线程中隐藏窗口
            self.root.after(0, self.hide_window)
        """定期更新的空循环"""
        self.root.after(50, self.update_loop)
    
    def run(self):
        """运行Tkinter主循环"""
        try:
            self.root.mainloop()
        except Exception as e:
            print(f"Tkinter错误: {e}")

    def show_window(self):
        """显示窗口"""
        if not self.window_visible:
            self.root.deiconify()  # 显示窗口
            self.window_visible = True
    
    def hide_window(self):
        """隐藏窗口"""
        if self.window_visible:
            self.root.withdraw()  # 隐藏窗口
            self.window_visible = False
    
    def close(self):
        """关闭窗口"""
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
        """将-1到1的值映射到vJoy轴范围"""
        scaled = (value + 1) / 2
        return int(self.axis_min + scaled * (self.axis_max - self.axis_min))
    
    def set_axes(self, pitch: float, roll: float, yaw: float = 0.0, throttle: float = 0.5):
        """设置摇杆轴位置"""
        try:
            pitch = max(-1.0, min(1.0, pitch))
            roll = max(-1.0, min(1.0, roll))
            yaw = max(-1.0, min(1.0, yaw))
            throttle = max(0.0, min(1.0, throttle))
            
            # 战雷轴映射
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
        """重置到中立位置"""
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

            # 获取偏航角（规范化到-180到180度）
            yaw_raw = ind.get('compass', 0.0)
            yaw_normalized = yaw_raw
            if yaw_normalized > 180:
                yaw_normalized -= 360
            
            # 获取俯仰角（加负号）
            pitch_raw = ind.get('aviahorizon_pitch', 0.0)
            pitch_with_sign = -pitch_raw  # 加负号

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

# ==================== 数据记录 ====================
class DataTrack:
    def __init__(self):
        self.last_time=time.time()
        self.old_data=[]
        self.last_pitch=0.0
        self.last_roll=0.0
        self.last_compass=0.0
        self.pitch=0.0
        self.roll=0.0
        self.compass=0.0
        self.pitch_d=0.0
        self.roll_d=0.0
        self.compass_d=0.0
        pass

    def update(self,mouse_direction):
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
            # 获取当前姿态
            current_pitch = data['pitch']
            current_roll = data['roll']
            current_yaw = data['yaw']
            
            # 计算飞机当前方向向量
            data["aircraft_forward"], data["aircraft_up"], data["aircraft_right"] = euler_to_vector(
                current_pitch, current_yaw, current_roll
            )

            old_forward, old_up, old_right =euler_to_vector(self.old_data['pitch'], self.old_data['yaw'], self.old_data['roll'])

            # print(data['aircraft_forward'],old_forward)

            # # 获取目标方向
            data["target_direction"] = mouse_direction
            # data["target_direction"] = euler_to_vector(00.2,-137.2,0)[0]

            # print(last_pos.x, data['target_direction'].x)
            
            # # # 计算目标方向的欧拉角
            # target_pitch, target_yaw = vector_to_euler(target_direction)
            
            # 计算目标在飞机本地坐标系中的位置
            data['local_x'] = -math.asin(data["target_direction"].dot(data["aircraft_right"]))/math.pi*180
            data['local_y'] = math.asin(data["target_direction"].dot(data["aircraft_up"]))/math.pi*180
            delta_yaw = math.asin(old_forward.dot(data["aircraft_right"]))/math.pi*180
            delta_pitch = math.asin(old_forward.dot(data["aircraft_up"]))/math.pi*180
            delta_roll = self.old_data['roll']-data['roll']
            data['d_yaw'] = - delta_yaw/dt
            data['d_pitch'] = - delta_pitch/dt
            data['d_roll'] = - delta_roll/dt
            self.last_time=time.time()
            self.old_data = data
            return data

# ==================== 方向向量计算 ====================
def euler_to_vector(pitch: float, yaw: float, roll: float = 0.0) -> Tuple[Vector3, Vector3, Vector3]:
    """将欧拉角转换为方向向量"""
    pitch_rad = math.radians(pitch)
    yaw_rad = math.radians(yaw)
    roll_rad = math.radians(roll)
    
    # 前向向量
    forward = Vector3(
        math.sin(yaw_rad) * math.cos(pitch_rad),
        math.sin(pitch_rad),
        math.cos(yaw_rad) * math.cos(pitch_rad)
    )
    
    # 右向向量（不考虑滚转时的初始右向）
    world_up = Vector3(0, 1, 0)
    right_no_roll = forward.cross(world_up).normalized()
    if right_no_roll.length() < 0.1:  # 如果前向几乎垂直向上或向下
        right_no_roll = Vector3(1, 0, 0)
    
    # 上向向量（不考虑滚转时的初始上向）
    up_no_roll = right_no_roll.cross(forward).normalized()
    
    # 应用滚转：绕前向轴旋转
    if abs(roll) > 0.1:
        roll_rotation = Quaternion.from_axis_angle(forward, roll_rad)
        right = roll_rotation.rotate_vector(right_no_roll)
        up = roll_rotation.rotate_vector(up_no_roll)
    else:
        right = right_no_roll
        up = up_no_roll
    
    return forward.normalized(), up.normalized(), right.normalized()

def vector_to_euler(vector: Vector3) -> Tuple[float, float]:
    """将方向向量转换为欧拉角（俯仰、偏航）"""
    # 俯仰角：asin(y)
    pitch_rad = math.asin(max(-1.0, min(1.0, vector.y)))
    
    # 偏航角：atan2(x, z)
    yaw_rad = math.atan2(vector.x, vector.z)
    
    # 转换为度
    pitch = math.degrees(pitch_rad)
    yaw = math.degrees(yaw_rad)
    
    # 规范化偏航角到-180到180度
    yaw = yaw % 360
    if yaw > 180:
        yaw -= 360
    
    return pitch, yaw

class Quaternion:
    """四元数类（简化版）"""
    @staticmethod
    def from_axis_angle(axis: Vector3, angle: float):
        """从轴角创建四元数"""
        class Rotation:
            def __init__(self, axis, angle):
                self.axis = axis.normalized()
                self.angle = angle
                self.cos_theta = math.cos(angle)
                self.sin_theta = math.sin(angle)
            
            def rotate_vector(self, v: Vector3) -> Vector3:
                # 罗德里格旋转公式
                cross = self.axis.cross(v)
                dot = self.axis.dot(v)
                return v * self.cos_theta + cross * self.sin_theta + self.axis * dot * (1 - self.cos_theta)
        
        return Rotation(axis, angle)

# ===================== 飞控 ====================
class FixedWingController:
    def __init__(self, config_manager):
        # 从配置文件读取控制参数
        
        # 角速度控制增益
        self.K_p_p = config_manager.get_float('FLIGHT_CONTROL', '俯仰角速度比例增益')
        self.K_p_y = config_manager.get_float('FLIGHT_CONTROL', '偏航角速度比例增益')
        self.K_p_r = config_manager.get_float('FLIGHT_CONTROL', '滚转角速度比例增益')
        
        # 姿态控制增益
        self.K_att_pitch = config_manager.get_float('FLIGHT_CONTROL', '俯仰角比例增益')
        self.K_att_yaw = config_manager.get_float('FLIGHT_CONTROL', '偏航角比例增益')
        self.K_att_roll = config_manager.get_float('FLIGHT_CONTROL', '滚转角比例增益')
        
        # 气动角控制增益
        self.K_aoa = config_manager.get_float('FLIGHT_CONTROL', '迎角控制增益')
        self.K_aos = config_manager.get_float('FLIGHT_CONTROL', '侧滑角抑制增益')
        
        # 角速度阻尼增益
        self.K_d_p = config_manager.get_float('FLIGHT_CONTROL', '俯仰角速度阻尼')
        self.K_d_y = config_manager.get_float('FLIGHT_CONTROL', '偏航角速度阻尼')
        self.K_d_r = config_manager.get_float('FLIGHT_CONTROL', '滚转角速度阻尼')
        
        # 期望目标
        self.target_x = config_manager.get_float('FLIGHT_CONTROL', '目标X坐标')
        self.target_y = config_manager.get_float('FLIGHT_CONTROL', '目标Y坐标')
        
        # 舵面限制
        self.delta_a_limit = config_manager.get_int('FLIGHT_CONTROL', '副翼限制')
        self.delta_e_limit = config_manager.get_int('FLIGHT_CONTROL', '升降舵限制')
        self.delta_r_limit = config_manager.get_int('FLIGHT_CONTROL', '方向舵限制')
        
        # 期望角速度限制
        self.dp_desired_limit = config_manager.get_float('FLIGHT_CONTROL', '期望俯仰角速度限制')
        self.dy_desired_limit = config_manager.get_float('FLIGHT_CONTROL', '期望偏航角速度限制')
        self.dr_desired_limit = config_manager.get_float('FLIGHT_CONTROL', '期望滚转角速度限制')
        
        # 大正杆增益
        self.p_more_angle = config_manager.get_float('FLIGHT_CONTROL', '大正杆角度')
        self.K_p_more = config_manager.get_float('FLIGHT_CONTROL', '大正杆增益')

        # 高速减益
        self.less_control_speed = config_manager.get_float('FLIGHT_CONTROL', '杆量减益速度')
        self.high_speed_Kp_decrease = config_manager.get_float('FLIGHT_CONTROL', '高速俯仰减益')
        self.high_speed_Ky_decrease = config_manager.get_float('FLIGHT_CONTROL', '高速偏航减益')
        self.high_speed_Kr_decrease = config_manager.get_float('FLIGHT_CONTROL', '高速滚转减益')
        self.high_speed_Kp_min = config_manager.get_float('FLIGHT_CONTROL', '最小高速俯仰')
        self.high_speed_Ky_min = config_manager.get_float('FLIGHT_CONTROL', '最小高速偏航')
        self.high_speed_Kr_min = config_manager.get_float('FLIGHT_CONTROL', '最小高速滚转')

        
    def wrap_angle(self, angle):
        """将角度包装到[-180, 180]范围"""
        while angle > 180:
            angle -= 360
        while angle < -180:
            angle += 360
        return angle
    
    def clamp(self, value, min_val, max_val):
        """限制值在范围内"""
        return max(min_val, min(value, max_val))
    
    def control(self, dp, dy, dr, AoA, AoS, 
                target_x_view, target_y_view, speed):
        """
        基于视觉反馈的固定翼飞机指向控制
        
        参数:
        pitch, yaw, roll: 当前姿态角（度）
        dp, dy, dr: 当前角速度（度/秒）
        AoA: 迎角（度）
        AoS: 侧滑角（度）
        target_x_view, target_y_view: 目标在飞机视野中的坐标
        target_pitch, target_yaw, target_roll: 目标姿态角（度）
        
        返回:
        delta_a: 副翼指令（-100到100）
        delta_e: 升降舵指令（-100到100）
        delta_r: 方向舵指令（-100到100）
        """
        
        # 1. 计算视觉误差
        error_x = target_x_view - self.target_x  # 水平方向误差
        error_y = target_y_view - self.target_y  # 垂直方向误差
        
        if error_y>self.p_more_angle:
            Kp_temp=self.K_att_pitch+self.K_p_more*(error_y-self.p_more_angle)*self.K_att_pitch
        else:
            Kp_temp=self.K_att_pitch

        dp_desired = Kp_temp * error_y -self.K_aoa * AoA
        dy_desired = -self.K_att_yaw * error_x -self.K_aos * AoS
        dr_desired =  - self.K_att_roll * error_x


        # 5. 限制期望角速度
        dp_desired = self.clamp(dp_desired, -self.dp_desired_limit, self.dp_desired_limit)
        dy_desired = self.clamp(dy_desired, -self.dy_desired_limit, self.dy_desired_limit)
        dr_desired = self.clamp(dr_desired, -self.dr_desired_limit, self.dr_desired_limit)

        # 6. 计算舵面指令
        # 副翼：控制滚转角速度
        delta_a = self.K_p_r * (dr_desired - dr) - self.K_d_r * dr
        
        # 升降舵：控制俯仰角速度，同时考虑迎角
        delta_e = self.K_p_p * (dp_desired - dp)  - self.K_d_p * dp 
        
        # 方向舵：控制偏航角速度，同时抑制侧滑
        delta_r = self.K_p_y * (dy_desired - dy) - self.K_d_y * dy - self.K_aos * AoS
        
        # 7. 限制舵面输出
        delta_a = -self.clamp(delta_a, -self.delta_a_limit, self.delta_a_limit)
        delta_e = self.clamp(delta_e, -self.delta_e_limit, self.delta_e_limit)
        delta_r = -self.clamp(delta_r, -self.delta_r_limit, self.delta_r_limit)

        if speed > self.less_control_speed:
            additional_speed = speed - self.less_control_speed
            delta_a = delta_a * max((1-additional_speed*self.high_speed_Kr_decrease),self.high_speed_Kr_min)
            delta_e = delta_e * max((1-additional_speed*self.high_speed_Kp_decrease),self.high_speed_Kp_min)
            delta_r = delta_r * max((1-additional_speed*self.high_speed_Ky_decrease),self.high_speed_Ky_min)
        
        # 8. 返回整数指令
        return int(round(delta_a)), int(round(delta_e)), int(round(delta_r))

# ==================== 主控制器修改 ====================
class MouseFlightMainController:
    def __init__(self, config_manager):
        print("=== 战雷自动驾驶系统 ===")
        
        # 从配置文件读取更新间隔
        self.update_interval = config_manager.get_float('MAIN', '更新间隔')
        self.debug_mode = config_manager.get_bool('MAIN', '调试模式')
        
        # 初始化组件
        self.last_active = False
        self.window_checker = WindowChecker()
        self.key_checker = KeyChecker(config_manager)  # 传入配置管理器
        self.mouse_controller = MouseController(config_manager)  # 传入配置管理器
        self.joystick = VirtualJoystick(device_id=1)
        self.controller = FixedWingController(config_manager)  # 传入配置管理器
        self.datatrack = DataTrack()
        
        # 控制参数
        self.running = False
        global wt_active,plane_active
        wt_active = False
        plane_active = False
        self.last_print_time = 0
        
        # 目标锁定状态
        self.target_locked = False
        self.last_key_state = False
        
        # Tkinter可视化器将在主程序中初始化
        self.tk_visualizer = None
        
        print("系统初始化完成")
        print("目标点是球面上的点，考虑飞机当前状态")
        print(f"按键码 {hex(config_manager.get_key_code('地图键'))} 键锁定目标（按住时目标不随鼠标移动）")
        print(f"按键码 {hex(config_manager.get_key_code('切换键'))} 键切换锁定状态")
        print("按Ctrl+C停止")
    
    def control_loop(self):
        """主控制循环"""
        self.running = True
        
        try:
            while self.running:
                global wt_active
                # 检查战雷窗口
                wt_active = self.window_checker.is_war_thunder_active()
                if wt_active != self.last_active:
                    self.mouse_controller.user32.SetCursorPos(self.mouse_controller.center_x, self.mouse_controller.center_y)
                self.last_active=wt_active
                if not wt_active:
                    # 不在战雷窗口，重置控制
                    self.joystick.reset()
                    time.sleep(0.1)
                    continue
                
                if self.key_checker.is_eql_pressed():
                    if self.target_locked:
                        self.mouse_controller.user32.SetCursorPos(self.mouse_controller.center_x, self.mouse_controller.center_y)
                    self.target_locked = not self.target_locked
                # 检查M键状态
                current_key_state = self.key_checker.is_m_pressed()
                
                # 检测按键状态变化
                if current_key_state and not self.last_key_state:
                    # 按键刚按下
                    print("地图键按下 - 目标锁定")
                    self.target_locked = True
                elif not current_key_state and self.last_key_state:
                    # 按键刚释放
                    print("地图键释放 - 目标解锁")
                    self.mouse_controller.user32.SetCursorPos(self.mouse_controller.center_x, self.mouse_controller.center_y)
                    self.target_locked = False
                
                self.last_key_state = current_key_state
                
                # 
                if not self.target_locked:
                    dx, dy = self.mouse_controller.update_mouse_position()
                
                # # 获取飞行数据
                data = self.datatrack.update(self.mouse_controller.get_target_direction())
                if not data:
                    # self.mouse_controller.user32.SetCursorPos(self.mouse_controller.center_x, self.mouse_controller.center_y)
                    if self.datatrack.old_data:
                        self.mouse_controller.target_direction=euler_to_vector(self.datatrack.old_data['pitch'], self.datatrack.old_data['yaw'], self.datatrack.old_data['roll'])[0]
                    time.sleep(0.1)
                    continue
                
                # # 根据鼠标移动更新目标方向（球面上的点）
                # # 如果目标锁定，不更新目标方向
                self.mouse_controller.update_target_direction(
                    data["aircraft_forward"], data["aircraft_up"], data["aircraft_right"],
                    lock_target=self.target_locked
                )
                
                # 飞控
                target_pitch, target_yaw = vector_to_euler(data['target_direction'])
                output = {"a":0, "e":0, "r":0}
                output['a'],output['e'],output['r']=self.controller.control(data['d_pitch'],data['d_yaw'],data['d_roll'],
                                                                                data['AoA'],data['AoS'],
                                                                                data["local_x"],data["local_y"],data['speed_kmh'])
                # 应用控制
                self.joystick.set_axes(
                    pitch=output['e']/100,
                    roll=output['a']/100,
                    yaw=output['r']/100,
                    throttle=0.5
                )
                current_time = time.time()
                if current_time - self.last_print_time > 0.05:  # 20Hz显示
                    
                    # 更新Tkinter显示（如果已初始化）
                    if self.tk_visualizer:
                        self.tk_visualizer.draw(data["local_x"], data["local_y"], data['roll'], self.target_locked)
                    
                    # 根据调试模式决定是否输出详细信息
                    if self.debug_mode:
                        print(f"""\
current: [pitch:{data['pitch']:.2f} yaw:{data['yaw']:.2f} roll:{data['roll']:.2f} speed:{data['speed_kmh']} AoA:{data['AoA']:.2f} AoS:{data['AoS']:.2f}] \
angular speed: [pitch:{data['d_pitch']:.2f} yaw:{data['d_yaw']:.2f} roll:{data['d_roll']:.2f}] \
target in plane's view: [x:{data["local_x"]:.2f} y:{data["local_y"]:.2f}] \
control output: [aileron:{data["aileron"]}% elevator:{data["elevator"]}% rudder:{data["rudder"]}%] \
my output: [aileron:{output['a']}% elevator:{output['e']}% rudder:{output['r']}%] \
""")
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
        """启动系统"""
        print("正在连接到战雷...")
        
        # 测试连接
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
            print("✗ 无法连接到战雷，请确保:")
            print("1. 战雷正在运行")
            print("2. 游戏内开启了'允许从本地端口读取数据'")
            print("3. 端口8111未被占用")
            return
        
        print("开始控制循环...")
        self.control_loop()
    
    def stop(self):
        """停止系统"""
        self.running = False
        self.joystick.reset()
        if self.tk_visualizer:
            self.tk_visualizer.close()
        print("\n系统已停止")

# ==================== 主函数修改 ====================
if __name__ == "__main__":
    try:
        # 检查依赖
        try:
            import pyvjoy
        except ImportError:
            print("错误: 需要安装pyvjoy")
            print("请运行: pip install pyvjoy")
            exit(1)
        
        try:
            import requests
        except ImportError:
            print("错误: 需要安装requests")
            print("请运行: pip install requests")
            exit(1)
        
        print("战雷自动驾驶系统 v2.2")
        print("=" * 50)
        print("修正版：目标点是球面上的点")
        print("正确计算目标方向相对于飞机方向的差值")
        print("考虑飞机当前姿态进行控制")
        print("=" * 50)
        
        # 加载配置文件
        config_manager = ConfigManager()
        config = config_manager.load_config()
        
        # 创建Tkinter可视化器（在主线程中）
        tk_visualizer = SimpleTkinterVisualizer(config_manager)
        
        # 创建主控制器
        controller = MouseFlightMainController(config_manager)
        controller.tk_visualizer = tk_visualizer
        
        # 在单独的线程中启动主控制器
        import threading
        controller_thread = threading.Thread(target=controller.start, daemon=True)
        controller_thread.start()
        
        # 在主线程中运行Tkinter
        tk_visualizer.run()
        
    except Exception as e:
        print(f"程序启动失败: {e}")
        import traceback
        traceback.print_exc()
        input("按Enter键退出...")
