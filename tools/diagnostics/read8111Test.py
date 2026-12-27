import requests
from typing import Optional, Dict, Any

def get_war_thunder_endpoints(host: str = "127.0.0.1", port: int = 8111) -> None:
    """
    获取战争雷霆8111端口所有可用的JSON端点
    
    Args:
        host: 游戏服务器地址
        port: 游戏数据端口
    """
    base_url = f"http://{host}:{port}"
    
    # 战争雷霆8111端口已知的端点列表
    endpoints = [
        "/",           # 根目录
        "/state",      # 飞机状态
        "/indicators", # 仪表数据
        "/map",        # 地图信息
        "/hudmsg",     # HUD消息
        "/gamechat",   # 游戏聊天
    ]
    
    print("可用的JSON端点:")
    print("-" * 30)
    
    for endpoint in endpoints:
        try:
            response = requests.get(f"{base_url}{endpoint}", timeout=0.2)
            if response.status_code == 200:
                data = response.json()
                print(f"✓ {endpoint}:")
                print(f"  返回数据键: {list(data.keys())[:3]}...")
        except Exception:
            print(f"✗ {endpoint}: 不可用")
    
    print("-" * 30)

# 使用示例
if __name__ == "__main__":
    get_war_thunder_endpoints()