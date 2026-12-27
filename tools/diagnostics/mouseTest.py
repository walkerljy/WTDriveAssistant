import ctypes
import time

class MouseController:
    """鼠标控制器 - 用于模拟杆量输入"""
    
    def __init__(self):
        self.user32 = ctypes.windll.user32
        
        # Windows API常量
        self.MOUSEEVENTF_MOVE = 0x0001
        self.MOUSEEVENTF_ABSOLUTE = 0x8000
        
        # 屏幕分辨率（需要根据实际屏幕设置）
        self.screen_width = ctypes.windll.user32.GetSystemMetrics(0)
        self.screen_height = ctypes.windll.user32.GetSystemMetrics(1)
        
        print(f"屏幕分辨率: {self.screen_width}x{self.screen_height}")
    
    def move_mouse_relative(self, dx: int, dy: int):
        """
        相对移动鼠标
        dx: 水平移动量（正数向右，负数向左）
        dy: 垂直移动量（正数向下，负数向上）
        """
        self.user32.mouse_event(
            self.MOUSEEVENTF_MOVE,
            dx,
            dy,
            0,
            0
        )
    
    def move_mouse_absolute(self, x: int, y: int):
        """
        绝对移动鼠标到屏幕坐标
        x: X坐标 (0-65535)
        y: Y坐标 (0-65535)
        """
        # 将像素坐标转换为0-65535范围
        x_scaled = int(x * 65535 / self.screen_width)
        y_scaled = int(y * 65535 / self.screen_height)
        
        self.user32.mouse_event(
            self.MOUSEEVENTF_MOVE | self.MOUSEEVENTF_ABSOLUTE,
            x_scaled,
            y_scaled,
            0,
            0
        )
    
    def test_mouse_movement(self):
        """测试鼠标移动功能"""
        print("=== 鼠标移动测试 ===")
        print("将进行以下测试：")
        print("1. 向右移动100像素")
        print("2. 向下移动100像素")
        print("3. 向左移动100像素")
        print("4. 向上移动100像素")
        print("5. 画一个正方形")
        print("按Ctrl+C停止测试")
        
        try:
            while True:
                # 测试1: 向右
                print("\n向右移动100像素...")
                self.move_mouse_relative(100, 0)
                time.sleep(1)
                
                # 测试2: 向下
                print("向下移动100像素...")
                self.move_mouse_relative(0, 100)
                time.sleep(1)
                
                # 测试3: 向左
                print("向左移动100像素...")
                self.move_mouse_relative(-100, 0)
                time.sleep(1)
                
                # 测试4: 向上
                print("向上移动100像素...")
                self.move_mouse_relative(0, -100)
                time.sleep(1)
                
                # 测试5: 画正方形
                print("画正方形（4秒）...")
                self.move_mouse_relative(100, 0)   # 右
                time.sleep(1)
                self.move_mouse_relative(0, 100)   # 下
                time.sleep(1)
                self.move_mouse_relative(-100, 0)  # 左
                time.sleep(1)
                self.move_mouse_relative(0, -100)  # 上
                time.sleep(1)
                
        except KeyboardInterrupt:
            print("\n测试结束")

# ==================== 主函数 ====================
if __name__ == "__main__":
    # 创建鼠标控制器
    mouse = MouseController()

    time.sleep(2)
    
    # 运行测试
    mouse.test_mouse_movement()