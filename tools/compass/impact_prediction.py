import math


GRAVITY_M_S2 = 9.81
MAX_FLIGHT_TIME_S = 60


def predict_impact(altitude, track, speed, vertical_speed, surface_at, cell_size=None):
    """Estimate a game marker from the current velocity and sampled map surface."""
    if speed <= 0 or abs(vertical_speed) > speed:
        return None
    start_surface = surface_at(0, 0)
    if start_surface is None or altitude <= start_surface:
        return None

    horizontal_speed = math.sqrt(speed**2 - vertical_speed**2)
    yaw = math.radians(track)
    east_speed = horizontal_speed * math.sin(yaw)
    north_speed = horizontal_speed * math.cos(yaw)
    step = 0.1
    if cell_size is not None and horizontal_speed > 0:
        step = max(0.01, min(step, cell_size / (2 * horizontal_speed)))

    def sample(time):
        east, north = east_speed * time, north_speed * time
        height = altitude + vertical_speed * time - 0.5 * GRAVITY_M_S2 * time**2
        surface = surface_at(east, north)
        return height, (east, north, surface)

    previous_time = 0.0
    while previous_time < MAX_FLIGHT_TIME_S:
        time = min(previous_time + step, MAX_FLIGHT_TIME_S)
        height, point = sample(time)
        if point[2] is None:
            return None
        if height <= point[2]:
            before, after = previous_time, time
            for _ in range(10):
                middle = (before + after) / 2
                middle_height, middle_point = sample(middle)
                if middle_point[2] is None:
                    return None
                if middle_height > middle_point[2]:
                    before = middle
                else:
                    after, point = middle, middle_point
            return point
        previous_time = time
    return None
