"""Track turn progress without publishing motion."""
import math


class TurnWatch:
    def __init__(self):
        self.start = None
        self.last = self.rotated = -math.inf

    def update(self, now, pose, output, enabled):
        moving = not enabled or not output or abs(output.get("v", math.inf)) > .001
        if moving or now - self.last > .75:
            self.start = None
            self.rotated = -math.inf
        self.last = now
        if moving:
            return False
        if abs(output.get("w", 0)) >= .01:
            self.rotated = now
        if now - self.rotated > .75:
            self.start = None
            return False
        if self.start is not None:
            t, x, y, yaw = self.start
            if (math.hypot(pose["x"]-x, pose["y"]-y) < .10
                    and abs(math.remainder(pose["yaw"]-yaw, math.tau)) < .30):
                if now - t < 5.:
                    return False
                self.start = None
                return True
        self.start = now, pose["x"], pose["y"], pose["yaw"]
        return False


def cruise_turn(speed, turn, max_speed, threshold, clear):
    """Preserve slow turns, obstacle corrections and pivot commands."""
    if clear and speed >= .8 * max_speed and abs(turn) < threshold:
        return 0.
    return turn
