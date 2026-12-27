import tkinter as tk

def set_transparency(value):
    trans_win.wm_attributes("-alpha", float(value)/10)

# 创建主窗口
root = tk.Tk()
root.geometry("300x200")

# 创建透明窗口
trans_win = tk.Toplevel()
trans_win.geometry("300x200")

# 创建滑块
scale = tk.Scale(root, label="Transparency", from_=0, to=10, orient="horizontal", command=set_transparency)
scale.pack(pady=10)

# 运行主循环
root.mainloop()