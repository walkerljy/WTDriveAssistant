import pyautogui
import time

def press_w_simple():
    """使用pyautogui发送按键"""
    print("2秒后发送W键...")
    time.sleep(2)
    
    # 按下W
    pyautogui.keyDown('w')
    print("W键按下")
    time.sleep(0.5)
    
    # 释放W
    pyautogui.keyUp('w')
    print("W键释放")
    
    return True

# 需要安装: pip install pyautogui
press_w_simple()