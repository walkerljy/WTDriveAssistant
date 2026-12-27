# config_generator.py
import csv
import json
from pathlib import Path
import numpy as np
from sklearn.linear_model import LinearRegression

def load_data(csv_path):
    data = []
    with open(csv_path, 'r') as f:
        reader = csv.DictReader(f)
        for row in reader:
            data.append({k: float(v) for k, v in row.items()})
    return data

def compute_angular_acceleration(data):
    """计算角加速度（使用差分）"""
    times = np.array([d['time'] for d in data])
    # 需要先计算角速度（这里直接使用原始数据没有角速度，我们需要从姿态差分）
    # 在采集器中我们未记录角速度，但可以从战雷数据获取？采集器里没有记录角速度，需补充。
    # 我们修改采集器：记录角速度。这里假定data中有 'q','p','r' 字段。
    # 为简化，我们在此处假设数据已包含 'q','p','r'（需在采集器中加入）。
    # 在flight_data_logger中我们需要添加角速度，此处演示。
    q = np.array([d['q'] for d in data])
    p = np.array([d['p'] for d in data])
    r = np.array([d['r'] for d in data])
    dt = np.diff(times, prepend=times[0]-times[1])
    dq = np.gradient(q, dt)
    dp = np.gradient(p, dt)
    dr = np.gradient(r, dt)
    return dq, dp, dr

def identify_channel(data, seg, channel='pitch'):
    """辨识单个通道的线性模型"""
    # 提取指定段的数据
    seg_data = [d for d in data if d['segment'] == seg]
    if len(seg_data) < 50:
        return None
    t = np.array([d['time'] for d in seg_data])
    elev_cmd = np.array([d['elev_cmd'] for d in seg_data])
    ail_cmd = np.array([d['ail_cmd'] for d in seg_data])
    rud_cmd = np.array([d['rud_cmd'] for d in seg_data])
    thr_cmd = np.array([d['thr_cmd'] for d in seg_data])
    speed = np.array([d['speed'] for d in seg_data])

    # 实际角速度（需要从原始数据计算，若未记录则用姿态差分）
    # 这里假设我们已在采集器中记录了角速度，字段名为 'q','p','r'
    if channel == 'pitch':
        state = np.array([d['q'] for d in seg_data])
        cmd = elev_cmd
    elif channel == 'roll':
        state = np.array([d['p'] for d in seg_data])
        cmd = ail_cmd
    elif channel == 'yaw':
        state = np.array([d['r'] for d in seg_data])
        cmd = rud_cmd

    dt = np.diff(t, prepend=t[0]-t[1])
    dstate = np.gradient(state, dt)

    # 构建特征矩阵：舵面、角速度、常数项、油门（仅偏航使用）
    X = np.column_stack([cmd, state, np.ones_like(cmd)])
    if channel == 'yaw':
        X = np.column_stack([X, thr_cmd - 0.5])  # 油门偏离配平

    y = dstate
    model = LinearRegression().fit(X, y)
    coeffs = model.coef_
    intercept = model.intercept_
    return coeffs, intercept

def generate_config(data, speed_bins=5):
    """生成配置文件"""
    speeds = np.array([d['speed'] for d in data])
    min_speed = np.min(speeds)
    max_speed = np.max(speeds)
    speed_breakpoints = np.linspace(min_speed, max_speed, speed_bins + 1).tolist()

    # 简单按速度区间分割数据
    def get_speed_idx(sp):
        for i in range(len(speed_breakpoints)-1):
            if sp <= speed_breakpoints[i+1]:
                return i
        return len(speed_breakpoints)-2

    pitch_params = {'M_de': [], 'M_q': [], 'M_0': []}
    roll_params = {'L_da': [], 'L_p': [], 'L_0': []}
    yaw_params = {'N_dr': [], 'N_r': [], 'N_0': [], 'N_thr': []}

    for idx in range(speed_bins):
        # 筛选该速度区间的数据（所有段）
        bin_data = [d for d in data if get_speed_idx(d['speed']) == idx]
        if len(bin_data) < 100:
            # 如果数据不足，使用相邻插值
            continue
        # 俯仰辨识
        pitch_res = identify_channel(bin_data, seg=1, channel='pitch')  # 使用升降舵阶跃段
        if pitch_res:
            coeffs, _ = pitch_res
            pitch_params['M_de'].append(coeffs[0])
            pitch_params['M_q'].append(coeffs[1])
            pitch_params['M_0'].append(coeffs[2])
        # 滚转辨识
        roll_res = identify_channel(bin_data, seg=3, channel='roll')
        if roll_res:
            coeffs, _ = roll_res
            roll_params['L_da'].append(coeffs[0])
            roll_params['L_p'].append(coeffs[1])
            roll_params['L_0'].append(coeffs[2])
        # 偏航辨识
        yaw_res = identify_channel(bin_data, seg=5, channel='yaw')
        if yaw_res:
            coeffs, _ = yaw_res
            yaw_params['N_dr'].append(coeffs[0])
            yaw_params['N_r'].append(coeffs[1])
            yaw_params['N_0'].append(coeffs[2])
            yaw_params['N_thr'].append(coeffs[3] if len(coeffs)>3 else 0.0)

    # 建议PID增益（基于极点配置）
    # 简化：比例增益 = 0.5 / 舵效，微分增益 = 0.2 * 比例
    def safe_mean(arr):
        return float(np.mean(arr)) if arr else 0.0
    pitch_Kp = 0.5 / (safe_mean(pitch_params['M_de']) + 1e-6)
    roll_Kp = 0.5 / (safe_mean(roll_params['L_da']) + 1e-6)
    yaw_Kp = 0.5 / (safe_mean(yaw_params['N_dr']) + 1e-6)

    config = {
        "speed_breakpoints": speed_breakpoints,
        "pitch": pitch_params,
        "roll": roll_params,
        "yaw": yaw_params,
        "suggested_gains": {
            "pitch_Kp": pitch_Kp, "pitch_Kd": pitch_Kp * 0.2,
            "roll_Kp": roll_Kp, "roll_Kd": roll_Kp * 0.2,
            "yaw_Kp": yaw_Kp, "yaw_Kd": yaw_Kp * 0.2
        }
    }
    return config

if __name__ == "__main__":
    import sys
    if len(sys.argv) < 2:
        print("用法: python config_generator.py flight_data.csv")
        sys.exit(1)
    data = load_data(sys.argv[1])
    config = generate_config(data)
    config_path = Path(__file__).resolve().with_name("aircraft_config.json")
    with config_path.open("w", encoding="utf-8") as f:
        json.dump(config, f, indent=2)
    print(f"配置文件已生成: {config_path}")
