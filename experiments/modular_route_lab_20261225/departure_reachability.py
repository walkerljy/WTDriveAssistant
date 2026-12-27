"""从实际P状态出发的离场方向可达性探针。

借用旧实验已验证的点质量传播函数只作低维筛查；不读取旧路线、不生成飞控。
与旧搜索的区别：允许显式限制动作中的最大坡度/航迹角档位，以比较
“用普通爬升角能否过山”与“必须持续使用接近上限的爬升角才能过山”。
结果仍须由完整JS IL-28模型复核，不是适航或全包线证明。
"""
import math

import numpy as np

from lab.departure_search import (SearchConfig, airspeed, propagate, _result)


def directional_search(terrain, start, gate, cfg=SearchConfig(),
                       banks=(-25, -15, 0, 15, 25),
                       gammas=(0, 2, 4, 6, 8),
                       mode='free', prefix=(), mode_seconds=10.0):
    """有限宽度束搜索；未找到只说明该束/时间预算下未找到，不证明不可行。"""
    if mode not in ('free', 'left', 'right', 'straight'):
        raise ValueError('unknown mode')
    banks = np.asarray(banks, dtype=float)
    gammas = np.asarray(gammas, dtype=float)
    active = np.array([start], dtype=float)
    track = tuple(np.array([c['bank_deg'], c['gamma_deg']]) * math.pi / 180
                  for c in prefix)
    for i, action in enumerate(track):
        active, _, valid, _ = propagate(terrain, active, action[None, :],
                                        i * cfg.action_seconds, cfg)
        if not valid[0]:
            raise ValueError('prefix fails departure constraints')
    tracks = [track]
    costs = np.zeros(1)
    best = track
    best_key = (math.inf, math.inf)
    gx, gy, gz = gate
    t_start = len(track) * cfg.action_seconds
    for t in range(t_start, cfg.horizon_seconds - cfg.action_seconds + 1, cfg.action_seconds):
        options = banks
        if mode == 'straight':
            options = banks[banks == 0]
        elif t - t_start < mode_seconds and mode in ('left', 'right'):
            options = banks[banks < 0] if mode == 'left' else banks[banks > 0]
        actions = np.array([(b, g) for b in options for g in gammas]) * math.pi / 180
        parent = np.repeat(np.arange(len(active)), len(actions))
        control = np.tile(actions, (len(active), 1))
        state, hmin, valid, _ = propagate(terrain, active[parent],
                                          control, t, cfg)
        if not valid.any():
            break
        parent, control, state, hmin = parent[valid], control[valid], state[valid], hmin[valid]
        dist = np.hypot(gx - state[:, 0], gy - state[:, 1])
        altitude_left = np.maximum(0, gz - state[:, 2])
        # 代价只用于束内排序和多样性保留；不是完整最优性证书。
        step_cost = (.08 * np.abs(control[:, 0] / (math.pi / 180))
                     + .025 * np.abs(control[:, 0] - active[parent, 5]) / (math.pi / 180)
                     + np.maximum(0, cfg.clearance + 80 - hmin) * .025)
        cost = costs[parent] + step_cost
        progress_cost = dist / 125 + altitude_left / 12
        score = progress_cost + cost - .06 * (airspeed(state) - 300)
        hit = (dist <= 900) & (altitude_left <= 0)
        if hit.any():
            i = int(np.flatnonzero(hit)[np.argmin(cost[hit])])
            return _result(terrain, start, tracks[parent[i]] + (control[i],), cfg, True)
        i = int(np.argmin(score))
        key = (float(dist[i] / 125 + altitude_left[i] / 12), float(score[i]))
        if key < best_key:
            best_key = key
            best = tracks[parent[i]] + (control[i],)
        order = np.argsort(score, kind='stable')
        deg = math.pi / 180
        label_values = np.column_stack((state[:, 0] / 350, state[:, 1] / 350, state[:, 2] / 45,
                                        airspeed(state) / 18, state[:, 4] / (12 * deg),
                                        state[:, 5] / (10 * deg), state[:, 6] / (2 * deg)))
        _, unique = np.unique(np.floor(label_values[order]).astype(int), axis=0,
                              return_index=True)
        kept = order[np.sort(unique)[:cfg.width]]
        tracks = [tracks[parent[i]] + (control[i],) for i in kept]
        active, costs = state[kept], cost[kept]
    return _result(terrain, start, best or (), cfg, False)
