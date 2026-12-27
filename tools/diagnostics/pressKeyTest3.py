import ctypes
import time

# 使用vJoy虚拟手柄方案
def send_joystick_input():
    """模拟游戏手柄输入（战雷更可能接受）"""
    print("尝试游戏手柄输入...")
    
    # 战雷中W键通常对应"俯冲/低头"，在游戏手柄上是"前推摇杆"
    # 这里我们模拟键盘输入，但用不同的方法
    
    # 方法：使用DirectInput模拟
    try:
        import directinput
        # 按下W
        directinput.PressKey(0x11)  # W键
        time.sleep(0.5)
        directinput.ReleaseKey(0x11)
        print("已发送DirectInput W键")
        return True
    except:
        print("DirectInput不可用")
        return False

# 如果上面的不行，试试这个更底层的方案
def press_w_raw():
    """使用原始输入API"""
    import ctypes.wintypes
    
    # 定义常量
    WM_KEYDOWN = 0x0100
    WM_KEYUP = 0x0101
    VK_W = 0x57
    
    # 获取战雷窗口
    hwnd = ctypes.windll.user32.FindWindowW(None, "War Thunder")
    if not hwnd:
        hwnd = ctypes.windll.user32.FindWindowW(None, "aces")
    
    if hwnd:
        print(f"找到窗口句柄: {hwnd}")
        
        # 发送原始消息
        ctypes.windll.user32.PostMessageW(hwnd, WM_KEYDOWN, VK_W, 0)
        time.sleep(0.5)
        ctypes.windll.user32.PostMessageW(hwnd, WM_KEYUP, VK_W, 0)
        print("已发送原始按键消息")
        return True
    else:
        print("未找到战雷窗口")
        return False



# 主测试函数
def test_all_methods():
    """测试所有方法"""
    print("=== 战雷按键测试 ===")
    print("请确保战雷窗口在前台，进入测试模式...")
    time.sleep(3)
    
    methods = [
        ("物理按键模拟", press_w_physical),
        ("原始消息", press_w_raw),
    ]
    
    for name, func in methods:
        print(f"\n--- 测试: {name} ---")
        if func():
            print(f"{name}: 成功")
        else:
            print(f"{name}: 失败")
        time.sleep(2)

# 直接使用这个最简单的版本
def simple_w_press():
    """最简单的W键模拟（推荐先试这个）"""
    import ctypes
    
    user32 = ctypes.windll.user32
    
    # 方法1：使用虚拟键码
    VK_W = 0x57
    
    print("发送W键...")
    
    # 按下
    user32.keybd_event(VK_W, 0, 0, 0)
    time.sleep(0.5)
    # 释放
    user32.keybd_event(VK_W, 0, 2, 0)  # 2 = KEYEVENTF_KEYUP
    
    print("完成")
    return True

# 使用
if __name__ == "__main__":
    time.sleep(2)
    press_w_physical()
    # 先试最简单的
    # simple_w_press()
    
    # 如果不行，再试其他方法
    # test_all_methods()