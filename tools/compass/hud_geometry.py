import math


class FlightPath:
    """Estimate ground-relative velocity from successive map positions and vertical speed."""

    def __init__(self):
        self.reset()

    def reset(self):
        self.previous = None
        self.horizontal = None

    def update(self, map_key, position, at, vertical_speed, true_airspeed):
        if position is None or vertical_speed is None:
            self.reset()
            return None

        previous = self.previous
        current = (map_key, position, at)
        if previous is None or map_key != previous[0] or not 0 < at - previous[2] <= .65:
            self.previous = current
            self.horizontal = None
            return None

        elapsed = at - previous[2]
        if elapsed >= .18:
            self.previous = current
            east, north = ((coordinate - old) / elapsed for coordinate, old in zip(position, previous[1]))
            speed = math.hypot(east, north)
            # Reject position jumps, such as a respawn, and a stationary aircraft.
            speed_limit = 550 if true_airspeed is None else 2 * true_airspeed + 25
            if not 2 <= speed <= speed_limit:
                self.horizontal = None
            elif self.horizontal is None:
                self.horizontal = (east, north)
            else:
                alpha = -math.expm1(-elapsed / .22)
                self.horizontal = tuple(old + alpha * (new - old)
                                        for old, new in zip(self.horizontal, (east, north)))

        return (*self.horizontal, vertical_speed) if self.horizontal is not None else None


class Camera:
    """Perspective camera aligned with the aircraft axes."""

    def __init__(self, heading, pitch, roll, width, height, horizontal_fov):
        yaw, pitch, roll = map(math.radians, (heading, pitch, roll))
        self.yaw_sin, self.yaw_cos = math.sin(yaw), math.cos(yaw)
        self.pitch_sin, self.pitch_cos = math.sin(pitch), math.cos(pitch)
        self.roll_sin, self.roll_cos = math.sin(roll), math.cos(roll)
        self.cx, self.cy = width / 2, height / 2
        self.focal = self.cx / math.tan(math.radians(horizontal_fov) / 2)

    def transform(self, east, north, up):
        forward = east * self.yaw_sin + north * self.yaw_cos
        right = east * self.yaw_cos - north * self.yaw_sin
        depth = forward * self.pitch_cos + up * self.pitch_sin
        level_up = up * self.pitch_cos - forward * self.pitch_sin
        return (right * self.roll_cos + level_up * self.roll_sin,
                level_up * self.roll_cos - right * self.roll_sin, depth)

    def project(self, point):
        right, up, depth = point
        return self.cx + self.focal * (right / depth), self.cy - self.focal * (up / depth)

    def point(self, east, north, up):
        point = self.transform(east, north, up)
        if point[2] <= 1e-6:
            return None
        x, y = self.project(point)
        return (x, y) if 0 <= x < 2 * self.cx and 0 <= y < 2 * self.cy else None

    def clip_edge(self, first, second):
        """Clip a camera-space segment against the near plane and viewport."""
        def plane_values(point):
            x, y, z = point
            return (z - 1.0, self.cx * z + self.focal * x, self.cx * z - self.focal * x,
                    self.cy * z + self.focal * y, self.cy * z - self.focal * y)

        start, end = 0.0, 1.0
        for a, b in zip(plane_values(first), plane_values(second)):
            if a < 0 and b < 0:
                return None
            if a < 0:
                start = max(start, a / (a - b))
            elif b < 0:
                end = min(end, a / (a - b))
        if start >= end:
            return None

        def at(t):
            return self.project(tuple(a + (b - a) * t for a, b in zip(first, second)))

        return at(start), at(end)


def runway_corners(start, end, width, center_elevation):
    """Project all four runway corners at the midpoint elevation."""
    de, dn = end.east - start.east, end.north - start.north
    length = math.hypot(de, dn)
    if length < 1:
        return ()
    side_e, side_n = dn / length * width / 2, -de / length * width / 2
    return tuple(
        (point.east + sign * side_e, point.north + sign * side_n, center_elevation)
        for point, sign in ((start, 1), (end, 1), (end, -1), (start, -1))
    )


def pitch_rungs(camera, pitch):
    """Yield 5-degree pitch marks in a central window around the boresight."""
    radius = min(camera.cx, camera.cy)
    half_span = min(96, radius * 0.24)
    gap = half_span * 0.50
    window = radius * 0.45

    def position(across, down):
        return (camera.cx + across * camera.roll_cos - down * camera.roll_sin,
                camera.cy + across * camera.roll_sin + down * camera.roll_cos)

    for angle in range(-90, 91, 5):
        relative = pitch - angle
        if abs(relative) >= 90:
            continue
        down = camera.focal * math.tan(math.radians(relative))
        if abs(down) > window:
            continue
        major = angle % 10 == 0
        span = half_span * (1.3 if angle == 0 else 1.0 if major else 0.68)
        wings = [(position(sign * span, down), position(sign * gap, down)) for sign in (-1, 1)]
        labels = [position(sign * (span + 16), down) for sign in (-1, 1)] if major else []
        yield angle, wings, labels
