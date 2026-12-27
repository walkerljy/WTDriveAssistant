import requests
from typing import Optional, Dict

def get_flight_data(host: str = "127.0.0.1", port: int = 8111) -> Optional[Dict[str, float]]:
    """
    获取飞机核心飞行数据：只包含高度、速度、姿态角
    
    Args:
        host: 游戏服务器地址
        port: 游戏数据端口
        
    Returns:
        包含高度、速度、姿态角的字典，失败返回None
    """
    try:
        # 获取状态数据
        state_response = requests.get(f"http://{host}:{port}/state", timeout=0.2)
        # 获取指示器数据
        ind_response = requests.get(f"http://{host}:{port}/indicators", timeout=0.2)
        
        if state_response.status_code == 200 and ind_response.status_code == 200:
            state_data = state_response.json()
            ind_data = ind_response.json()
            
            # 只提取高度、速度、姿态角
            flight_data = {
                # 高度
                'altitude': state_data.get('H, m', 0.0),
                
                # 速度
                'speed_kmh': state_data.get('TAS, km/h', 0.0),
                
                # 姿态角
                'pitch': ind_data.get('aviahorizon_pitch', 0.0),
                'roll': ind_data.get('aviahorizon_roll', 0.0),
                'yaw': ind_data.get('compass', 0.0),
            }
            
            return flight_data
            
    except Exception:
        pass
    
    return None

def print_simple_data(flight_data: Dict[str, float]) -> None:
    """
    打印简化飞行数据
    
    Args:
        flight_data: 飞行数据字典
    """
    print(f"高度: {flight_data['altitude']:.1f}m | "
          f"速度: {flight_data['speed_kmh']:.1f}km/h | "
          f"俯仰: {flight_data['pitch']:.1f}° | "
          f"滚转: {flight_data['roll']:.1f}° | "
          f"航向: {flight_data['yaw']:.1f}°")

# 使用示例
if __name__ == "__main__":
    data = get_flight_data()
    
    if data:
        print_simple_data(data)
    else:
        print("无法获取飞行数据")