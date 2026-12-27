import math


def minimum_runway(model):
    return 1800 if model == 'il_28_china' else 1200


def clamp(value, low, high):
    return max(low, min(high, value))


def dot(a, b):
    return sum(x * y for x, y in zip(a, b))


def norm(vector):
    return math.hypot(*vector)


def unit(vector):
    size = norm(vector)
    return tuple(x / size for x in vector)


def wrap(angle):
    return (angle + math.pi) % math.tau - math.pi


def quaternion(yaw, pitch, roll):
    """Body -> world (north, east, down), positive right bank/nose up/right yaw."""
    cy, cp, cr = (math.cos(a / 2) for a in (yaw, pitch, roll))
    sy, sp, sr = (math.sin(a / 2) for a in (yaw, pitch, roll))
    return (cy * cp * cr + sy * sp * sr, cy * cp * sr - sy * sp * cr,
            cy * sp * cr + sy * cp * sr, sy * cp * cr - cy * sp * sr)


def axes(q):
    w, x, y, z = q
    return ((1 - 2 * (y*y + z*z), 2 * (x*y + w*z), 2 * (x*z - w*y)),
            (2 * (x*y - w*z), 1 - 2 * (x*x + z*z), 2 * (y*z + w*x)),
            (2 * (x*z + w*y), 2 * (y*z - w*x), 1 - 2 * (x*x + y*y)))


def body_rates(previous, current, dt):
    a, b, c, d = previous
    e, f, g, h = current
    w = a*e + b*f + c*g + d*h
    v = (a*f - b*e - c*h + d*g, a*g + b*h - c*e - d*f, a*h - b*g + c*f - d*e)
    if w < 0:
        w, v = -w, tuple(-x for x in v)
    size = norm(v)
    scale = (2 * math.atan2(size, w) / size if size > 1e-9 else 2) / dt
    return tuple(x * scale for x in v)


def aim_offset(target, basis, dx, dy, sensitivity, cone):
    forward, right, down = basis
    aim = unit(tuple(a + sensitivity * (dx * b + dy * c) for a, b, c in zip(target, right, down)))
    along = clamp(dot(aim, forward), -1, 1)
    if along >= math.cos(cone):
        return aim
    cross = tuple(a - along * b for a, b in zip(aim, forward))
    side = unit(cross) if norm(cross) > 1e-8 else right
    return tuple(math.cos(cone)*a + math.sin(cone)*b for a, b in zip(forward, side))
