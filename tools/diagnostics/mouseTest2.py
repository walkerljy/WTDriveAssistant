import ctypes
import time
import threading
import math

class SmoothMouseController:
    """平滑鼠标控制器 - 模拟物理鼠标的连续移动"""
    
    def __init__(self):
        self.user32 = ctypes.windll.user32
        
        # Windows API常量
        self.MOUSEEVENTF_MOVE = 0x0001
        
        # 控制参数
        self.target_dx = 0  # 目标水平速度（像素/秒）
        self.target_dy = 0  # 目标垂直速度（像素/秒）
        
        # 平滑参数
        self.current_dx = 0  # 当前水平速度
        self.current_dy = 0  # 当前垂直速度
        self.acceleration = 2000  # 加速度（像素/秒²）
        self.deceleration = 3000  # 减速度（像素/秒²）
        self.max_speed = 1000     # 最大速度（像素/秒）
        
        # 控制线程
        self.running = False
        self.control_thread = None
        self.update_interval = 0.01  # 10ms更新间隔
        
        # 鼠标移动锁
        self.lock = threading.Lock()
        
        # 统计信息
        self.total_moved_x = 0
        self.total_moved_y = 0
        
        print("平滑鼠标控制器初始化完成")
        print(f"最大速度: {self.max_speed} 像素/秒")
        print(f"更新间隔: {self.update_interval*1000:.0f}ms")
    
    def set_target_speed(self, dx: float, dy: float):
        """
        设置目标移动速度
        dx: 水平速度（像素/秒，正向右，负向左）
        dy: 垂直速度（像素/秒，正向下，负向上）
        """
        with self.lock:
            # 限制最大速度
            speed = math.sqrt(dx*dx + dy*dy)
            if speed > self.max_speed:
                scale = self.max_speed / speed
                dx *= scale
                dy *= scale
            
            self.target_dx = dx
            self.target_dy = dy
    
    def stop_movement(self):
        """停止所有移动"""
        with self.lock:
            self.target_dx = 0
            self.target_dy = 0
    
    def _update_speed(self, dt: float):
        """更新当前速度（带加速度/减速度）"""
        with self.lock:
            # 计算到目标速度的距离
            dx_diff = self.target_dx - self.current_dx
            dy_diff = self.target_dy - self.current_dy
            
            # 选择加速度（加速或减速）
            accel = self.acceleration if abs(dx_diff) > 0 or abs(dy_diff) > 0 else self.deceleration
            
            # 计算最大速度变化
            max_change = accel * dt
            
            # 平滑更新水平速度
            if abs(dx_diff) > max_change:
                self.current_dx += math.copysign(max_change, dx_diff)
            else:
                self.current_dx = self.target_dx
            
            # 平滑更新垂直速度
            if abs(dy_diff) > max_change:
                self.current_dy += math.copysign(max_change, dy_diff)
            else:
                self.current_dy = self.target_dy
            
            # 如果目标速度为0，确保当前速度也趋近于0
            if self.target_dx == 0 and abs(self.current_dx) < 10:
                self.current_dx = 0
            if self.target_dy == 0 and abs(self.current_dy) < 10:
                self.current_dy = 0
    
    def _move_mouse(self):
        """执行鼠标移动"""
        # 计算本次移动的距离
        dx_pixels = int(self.current_dx * self.update_interval)
        dy_pixels = int(self.current_dy * self.update_interval)
        
        # 只有需要移动时才调用API
        if dx_pixels != 0 or dy_pixels != 0:
            self.user32.mouse_event(
                self.MOUSEEVENTF_MOVE,
                dx_pixels,
                dy_pixels,
                0,
                0
            )
            
            # 更新统计
            self.total_moved_x += dx_pixels
            self.total_moved_y += dy_pixels
    
    def _control_loop(self):
        """控制循环线程"""
        last_time = time.time()
        
        while self.running:
            current_time = time.time()
            dt = current_time - last_time
            
            if dt >= self.update_interval:
                # 更新速度
                self._update_speed(dt)
                
                # 移动鼠标
                self._move_mouse()
                
                last_time = current_time
            
            # 稍微休息，避免占用过多CPU
            time.sleep(0.001)
    
    def start(self):
        """启动鼠标控制"""
        if not self.running:
            self.running = True
            self.control_thread = threading.Thread(target=self._control_loop, daemon=True)
            self.control_thread.start()
            print("鼠标控制已启动")
    
    def stop(self):
        """停止鼠标控制"""
        self.running = False
        if self.control_thread:
            self.control_thread.join(timeout=1.0)
        print("鼠标控制已停止")
        print(f"总移动距离: X={self.total_moved_x}, Y={self.total_moved_y}")
    
    def test_smooth_movement(self):
        """测试平滑移动功能"""
        print("\n=== 平滑鼠标移动测试 ===")
        print("将进行以下测试：")
        print("1. 缓慢加速向右移动")
        print("2. 缓慢减速停止")
        print("3. 缓慢加速向下移动")
        print("4. 画圆形轨迹")
        print("按Ctrl+C停止测试")
        
        self.start()
        
        try:
            # 测试1: 缓慢加速向右
            print("\n1. 缓慢加速向右移动（3秒）...")
            for speed in range(0, 500, 10):
                self.set_target_speed(speed, 0)
                time.sleep(0.03)
            time.sleep(1)
            
            # 测试2: 缓慢减速停止
            print("2. 缓慢减速停止（2秒）...")
            for speed in range(500, 0, -10):
                self.set_target_speed(speed, 0)
                time.sleep(0.02)
            self.stop_movement()
            time.sleep(1)
            
            # 测试3: 缓慢加速向下
            print("3. 缓慢加速向下移动（3秒）...")
            for speed in range(0, 500, 10):
                self.set_target_speed(0, speed)
                time.sleep(0.03)
            time.sleep(1)
            
            # 测试4: 画圆形轨迹
            print("4. 画圆形轨迹（10秒）...")
            duration = 10.0
            start_time = time.time()
            radius = 300  # 像素/秒
            
            while time.time() - start_time < duration:
                t = (time.time() - start_time) * 2 * math.pi / 5  # 5秒一圈
                dx = radius * math.cos(t)
                dy = radius * math.sin(t)
                self.set_target_speed(dx, dy)
                time.sleep(0.01)
            
            # 缓慢停止
            print("缓慢停止...")
            for i in range(100):
                self.set_target_speed(0, 0)
                time.sleep(0.01)
            
        except KeyboardInterrupt:
            print("\n测试中断")
        finally:
            self.stop()

# ==================== 主函数 ====================
if __name__ == "__main__":
    # 创建平滑鼠标控制器
    mouse = SmoothMouseController()
    
    time.sleep(2)
    # 运行测试
    mouse.test_smooth_movement()