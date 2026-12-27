"""Local terrain/energy search for the game simulator, not the autopilot.

Each label carries airspeed, height, heading, flight-path angle and bank.
Different heights and headings may revisit the same map cell.  This is a
bounded beam search, not a proof of optimality or a flight-control solution.
"""
from dataclasses import dataclass
import math

import numpy as np

from .energy_model import MODEL

G = 9.81
E, N, H, V, YAW, BANK, GAMMA = range(7)
RAD = math.pi / 180


@dataclass(frozen=True)
class SearchConfig:
    action_seconds: int = 5
    steps_per_action: int = 25
    horizon_seconds: int = 200
    width: int = 256
    corridor_half_width: float = 90.0
    early_clearance: float = 35.0
    clearance: float = 120.0
    clearance_ramp_s: float = 25.0
    min_ias: float = 245.0
    max_ias: float = 600.0
    alpha_limit_deg: float = 10.5
    pitch_limit_deg: float = 13.0
    throttle: float = .95


def terrain_at(terrain, e, n):
    """Vectorized nearest-cell sampling matching Terrain.at inside coverage."""
    x = (e - terrain.meta['origin_x']) / terrain.cell
    y = (n - terrain.meta['origin_z']) / terrain.cell
    ny, nx = terrain.img.shape
    sample = terrain.img[np.clip(y.astype(int), 0, ny - 1),
                         np.clip(x.astype(int), 0, nx - 1)]
    valid = (x >= 0) & (x < nx) & (y >= 0) & (y < ny)
    if not terrain.fully_covered:
        valid &= sample != 0
    height = terrain.height_min + sample.astype(float) * terrain.height_range / 65535
    if terrain.water_level is not None:
        height = np.maximum(height, terrain.water_level)
    return np.where(valid, height, np.inf)


def airspeed(state):
    return state[..., V] * 3.6 * np.exp(-state[..., H] / 18000)


def forces(state, throttle, reserve_deg=10.5):
    """Coordinated clean-flight approximation to flight.js, with AoA drag.

    Solve lift for constant gamma and bank; the bounded gamma transitions
    are kinematic, not a simulation of pitch moments. Reserve below stall.
    """
    lift, drag, engine = MODEL['lift'], MODEL['drag'], MODEL['thrust']
    ias = airspeed(state)
    q = np.maximum(.01, (ias / lift['referenceKmh']) ** 2)
    base = lift['base'] + lift['lowSpeedBonus'] * np.clip(
        (lift['fadeEndKmh'] - ias) / lift['fadeWidthKmh'], 0, 1)
    load = np.cos(state[..., GAMMA]) / np.cos(state[..., BANK])
    alpha_deg = (load / q - base) / lift['alpha']
    a = np.clip(alpha_deg, lift['minDeg'], reserve_deg) * RAD
    d = G * q * (drag['base'] + drag['induced'] * (load / q)**2 + drag['alpha'] * np.sin(a)**2)
    thrust = engine['acceleration'] * np.exp(-state[..., H] / engine['heightScaleM']) * (
        1 - engine['speedLoss'] * np.minimum(1, ias / MODEL['referenceKmh'])) * throttle
    return thrust * np.cos(a) - d, alpha_deg


def clearance(terrain, states, half_width):
    # Clearance for tracking error, not just one ray along the centerline.
    offsets = np.linspace(-half_width, half_width, 7)
    x = states[..., E, None] + np.cos(states[..., YAW])[..., None] * offsets
    y = states[..., N, None] - np.sin(states[..., YAW])[..., None] * offsets
    return states[..., H] - np.max(terrain_at(terrain, x, y), axis=-1)


def propagate(terrain, initial, controls, t0, cfg, record=False):
    states = initial.copy()
    hmin = np.full(len(initial), np.inf)
    valid = np.ones(len(initial), dtype=bool)
    dt = cfg.action_seconds / cfg.steps_per_action
    samples = []
    for j in range(1, cfg.steps_per_action + 1):
        states[:, BANK] += np.clip(controls[:, 0] - states[:, BANK], -8 * RAD * dt, 8 * RAD * dt)
        states[:, GAMMA] += np.clip(controls[:, 1] - states[:, GAMMA], -1.5 * RAD * dt, 1.5 * RAD * dt)
        ias = airspeed(states)
        throttle = cfg.throttle * np.clip((cfg.max_ias - ias) / 20, 0, 1)
        excess, alpha = forces(states, throttle, cfg.alpha_limit_deg)
        accel = excess - G * np.sin(states[:, GAMMA])
        speed = np.maximum(15, states[:, V] + .5 * dt * accel)
        horiz = speed * np.cos(states[:, GAMMA])
        yaw_delta = dt * G * np.tan(states[:, BANK]) / speed
        yaw_mid = states[:, YAW] + .5 * yaw_delta
        states[:, E] += dt * horiz * np.sin(yaw_mid)
        states[:, N] += dt * horiz * np.cos(yaw_mid)
        states[:, H] += dt * speed * np.sin(states[:, GAMMA])
        states[:, V] = np.maximum(15, states[:, V] + dt * accel)
        states[:, YAW] = (states[:, YAW] + yaw_delta + math.pi) % (2 * math.pi) - math.pi
        clr = clearance(terrain, states, cfg.corridor_half_width)
        hmin = np.minimum(hmin, clr)
        required = cfg.early_clearance + (cfg.clearance - cfg.early_clearance) * min(
            1, (t0 + j * dt) / cfg.clearance_ramp_s)
        v = airspeed(states)
        _, alpha_end = forces(states, throttle, cfg.alpha_limit_deg)
        alpha = np.maximum(alpha, alpha_end)
        valid &= ((clr >= required) & (v >= cfg.min_ias) & (v <= cfg.max_ias + .05)
                  & (alpha <= cfg.alpha_limit_deg) & (states[:, GAMMA] / RAD + alpha <= cfg.pitch_limit_deg))
        if record:
            samples.append((states[0].copy(), float(clr[0]), float(alpha[0]), float(throttle[0])))
    return states, hmin, valid, samples


def search(terrain, start, gate, cfg=SearchConfig(), mode='free', *, prefix=()):
    """Find an admissible candidate to a local (east,north,height) exit gate.

    First turn can be biased for comparison; no turn is required after that.
    Later search layers can also revisit a cell at a new altitude or time.
    """
    if mode not in ('free', 'left', 'right', 'straight'):
        raise ValueError(f'unknown mode: {mode}')
    banks = np.array([-25, -15, 0, 15, 25])
    gammas = np.array([0, 2, 4, 6, 8])
    active = np.array([start], dtype=float)
    track = tuple(np.array([c['bank_deg'], c['gamma_deg']]) * RAD for c in prefix)
    for i, action in enumerate(track):
        active, _, valid, _ = propagate(terrain, active, action[None, :], i * cfg.action_seconds, cfg)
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
        elif t - t_start < 10 and mode in ('left', 'right'):
            options = banks[banks < 0] if mode == 'left' else banks[banks > 0]
        actions = np.array([(b, g) for b in options for g in gammas]) * RAD
        parent = np.repeat(np.arange(len(active)), len(actions))
        control = np.tile(actions, (len(active), 1))
        state, hmin, valid, _ = propagate(terrain, active[parent], control, t, cfg)
        if not valid.any():
            break
        parent, control, state, hmin = parent[valid], control[valid], state[valid], hmin[valid]
        dist = np.hypot(gx - state[:, E], gy - state[:, N])
        altitude_left = np.maximum(0, gz - state[:, H])
        # Bound beam preference, not an admissible A* heuristic. Preserve
        # diversity by deduplicating position AND airspeed / heading / energy.
        step_cost = (.08 * np.abs(control[:, 0] / RAD) +
                     .025 * np.abs(control[:, 0] - active[parent, BANK]) / RAD +
                     np.maximum(0, cfg.clearance + 80 - hmin) * .025)
        cost = costs[parent] + step_cost
        # If extending a validated lower gate, budget for turning back rather
        # than keeping the beam pointed away from the gate as altitude builds.
        if prefix:
            desired = np.arctan2(gx - state[:, E], gy - state[:, N])
            heading_error = np.abs((desired - state[:, YAW] + math.pi) % (2*math.pi) - math.pi)
            turn_time = state[:, V] * heading_error / (G * math.tan(25 * RAD))
            progress_cost = np.maximum(dist / 125 + .40 * turn_time, altitude_left / 12) + .20 * altitude_left / 12
        else:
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
        label_values = np.column_stack((state[:, E] / 350, state[:, N] / 350, state[:, H] / 45,
                                       airspeed(state) / 18, state[:, YAW] / (12 * RAD),
                                       state[:, BANK] / (10 * RAD), state[:, GAMMA] / (2 * RAD)))
        _, unique = np.unique(np.floor(label_values[order]).astype(int), axis=0, return_index=True)
        kept = order[np.sort(unique)[:cfg.width]]
        tracks = [tracks[parent[i]] + (control[i],) for i in kept]
        active, costs = state[kept], cost[kept]
    return _result(terrain, start, best or (), cfg, False)


def _result(terrain, start, track, cfg, reached):
    state = np.array([start], dtype=float)
    dt = cfg.action_seconds / cfg.steps_per_action
    rows = []

    def row(t, s, clr, alpha, throttle):
        return dict(t=round(t, 3), east=round(float(s[E]), 2), north=round(float(s[N]), 2),
                    height=round(float(s[H]), 2), ias=round(float(airspeed(s)), 2),
                    tas=round(float(s[V] * 3.6), 2), heading=round(s[YAW] / RAD % 360, 2),
                    bank=round(s[BANK] / RAD, 2), gamma=round(s[GAMMA] / RAD, 2),
                    alpha=round(alpha, 2), corridor_clearance=round(clr, 2), throttle=round(throttle, 3))

    clr = float(clearance(terrain, state, cfg.corridor_half_width)[0])
    _, alpha = forces(state, cfg.throttle, cfg.alpha_limit_deg)
    rows.append(row(0, state[0], clr, float(alpha[0]), cfg.throttle))
    commands = []
    for i, action in enumerate(track):
        t = i * cfg.action_seconds
        state, _, valid, sampled = propagate(terrain, state, action[None, :], t, cfg, record=True)
        if not valid[0]:
            raise AssertionError('stored branch no longer satisfies constraints')
        rows.extend(row(t + j * dt, s, c, a, u) for j, (s, c, a, u) in enumerate(sampled, 1))
        commands.append(dict(t=t, bank_deg=round(action[0] / RAD), gamma_deg=round(action[1] / RAD)))
    return dict(reached=reached, commands=commands, trace=rows)
