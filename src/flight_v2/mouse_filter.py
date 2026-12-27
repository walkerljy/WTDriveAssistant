import math


class MouseFilter:
    def __init__(self, quick_turn=False):
        self.quick_turn = quick_turn
        self.reset()

    def reset(self):
        self.last_poll = None
        self.resume_at = 0.0
        self.needs_center = False
        self.delta = (0, 0)

    def poll(self, now, menu_held, dx, dy, *, capture=True):
        """Return whether to recenter, and whether to suspend target updates."""
        elapsed = .015 if self.last_poll is None else now - self.last_poll
        self.last_poll = now
        if menu_held:
            self.resume_at = now + .18
            self.needs_center = True
            self.delta = (0, 0)
            return False, True  # Let the game's menu own the cursor.
        if now < self.resume_at:
            return False, True
        if not capture:
            self.needs_center = True
            self.delta = (0, 0)
            return False, False
        if self.needs_center:
            self.needs_center = False
            return True, True  # Discard the position left behind by the menu.
        if not (dx or dy):
            return False, False
        if self.quick_turn:
            self.delta = (self.delta[0]+dx, self.delta[1]+dy)
            return True, False
        limit = max(45, min(90, 2800 * max(elapsed, 0)))
        if math.hypot(dx, dy) > limit:
            self.delta = (0, 0)
            return True, True
        self.delta = tuple(max(-90, min(90, a + b)) for a, b in zip(self.delta, (dx, dy)))
        return True, False

    def take(self):
        result, self.delta = self.delta, (0, 0)
        return result
