import requests
import json
from typing import Optional, Dict, Any

def get_aircraft_state(host: str = "127.0.0.1", port: int = 8111) -> Optional[Dict[str, Any]]:
    """
    获取飞机完整状态数据
    
    Args:
        host: 游戏服务器地址
        port: 游戏数据端口
        
    Returns:
        飞机状态数据字典，失败返回None
    """
    url = f"http://{host}:{port}/state"
    
    try:
        response = requests.get(url, timeout=0.2)
        if response.status_code == 200:
            return response.json()
    except Exception as e:
        print(f"获取状态数据失败: {e}")
    
    return None

def print_aircraft_state_info(state_data: Dict[str, Any]) -> None:
    """
    打印飞机状态的关键信息
    
    Args:
        state_data: 飞机状态数据字典
    """
    if not state_data or 'valid' not in state_data or not state_data['valid']:
        print("无效的状态数据")
        return
    
    print("=" * 50)
    print("飞机状态信息")
    print("=" * 50)
    
    # 基本飞行参数
    basic_params = {
        'TAS, km/h': "空速 (km/h)",
        'IAS, km/h': "表速 (km/h)",
        'Mach': "马赫数",
        'AOA, deg': "攻角 (度)",
        'AOS, deg': "侧滑角 (度)",
        'G, units': "过载 (G)",
    }
    
    # 姿态参数
    attitude_params = {
        'roll, deg': "滚转角 (度)",
        'pitch, deg': "俯仰角 (度)",
        'yaw, deg': "偏航角 (度)",
        'aviahorizon_pitch, deg': "地平仪俯仰 (度)",
        'aviahorizon_roll, deg': "地平仪滚转 (度)",
    }
    
    # 高度和位置
    altitude_params = {
        'H, m': "海拔高度 (米)",
        'Vy, m/s': "垂直速度 (m/s)",
        'Ny, m/s²': "垂直加速度 (m/s²)",
    }
    
    # 控制面
    control_params = {
        'aileron, %': "副翼 (%)",
        'elevator, %': "升降舵 (%)",
        'rudder, %': "方向舵 (%)",
    }
    
    # 打印所有参数
    print("\n[基本飞行参数]")
    for key, desc in basic_params.items():
        if key in state_data:
            print(f"  {desc:20} {state_data[key]:.2f}")
    
    print("\n[姿态参数]")
    for key, desc in attitude_params.items():
        if key in state_data:
            print(f"  {desc:20} {state_data[key]:.2f}")
    
    print("\n[高度和位置]")
    for key, desc in altitude_params.items():
        if key in state_data:
            print(f"  {desc:20} {state_data[key]:.2f}")
    
    print("\n[控制面]")
    for key, desc in control_params.items():
        if key in state_data:
            print(f"  {desc:20} {state_data[key]:.2f}")
    
    # 打印其他未分类的参数
    other_keys = [k for k in state_data.keys() 
                  if k not in basic_params and 
                     k not in attitude_params and 
                     k not in altitude_params and 
                     k not in control_params and
                     k != 'valid' and k != 'type']
    
    if other_keys:
        print(f"\n[其他参数] (共{len(other_keys)}个)")
        for key in sorted(other_keys)[:10]:  # 只显示前10个
            print(f"  {key:30} {state_data[key]}")
        if len(other_keys) > 10:
            print(f"  ... 还有 {len(other_keys) - 10} 个参数")

# 使用示例
if __name__ == "__main__":
    state_data = get_aircraft_state()
    
    if state_data:
        print_aircraft_state_info(state_data)
    else:
        print("无法获取飞机状态数据")