import win32gui
import win32con
import win32api
import time

def press_w():
    """向战争雷霆窗口发送0.5秒的w按键"""
    # 找窗口
    hwnd = None
    def find(hwnd, ctx):
        if "war thunder" in win32gui.GetWindowText(hwnd).lower():
            ctx.append(hwnd)
    ctx = []
    win32gui.EnumWindows(find, ctx)
    
    if not ctx:
        print("没找到战雷窗口")
        return False
    
    hwnd = ctx[0]
    
    # 发送按键
    try:
        win32gui.SetForegroundWindow(hwnd)
        time.sleep(0.05)
        
        # 发送w键
        win32api.PostMessage(hwnd, win32con.WM_KEYDOWN, win32con.VK_UP, 0)
        time.sleep(0.5)
        win32api.PostMessage(hwnd, win32con.WM_KEYUP, win32con.VK_UP, 0)
        
        print("已发送0.5秒w键")
        return True
    except:
        print("发送失败")
        return False

# 使用
time.sleep(2)
press_w()