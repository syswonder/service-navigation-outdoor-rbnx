"""Map-relative steering preference for clear Ranger straight segments."""
import math


def steering_reference(guidance, pose, speed, accuracy):
    """Return rad/s, or None to retain the normal local-path preview."""
    i = guidance.index
    if (not guidance.segmented or i < 1 or i >= len(guidance.points)
            or i in guidance.checkpoints or i in guidance.skipped
            or i in guidance.adjusted or i - 1 in guidance.adjusted
            or not math.isfinite(speed) or speed < 0):
        return None
    a, b = guidance.points[i - 1], guidance.points[i]
    dx, dy = b['x'] - a['x'], b['y'] - a['y']
    length = math.hypot(dx, dy)
    if not math.isfinite(length) or length < 1e-6:
        return None
    tx, ty = dx / length, dy / length
    x, y = pose['x'] - b['x'], pose['y'] - b['y']
    cross = tx * y - ty * x
    remaining = -(tx * x + ty * y)
    heading = math.atan2(ty, tx) - pose['yaw']
    if not all(map(math.isfinite, (cross, remaining, heading))):
        return None
    if abs(cross) >= .45 or remaining < 0 or math.cos(heading) < math.cos(.45):
        return None
    if type(accuracy) not in (int, float) or not math.isfinite(accuracy) or accuracy <= 0:
        accuracy = .02
    # Conservative tracking estimate, separate from DWB trajectory prediction.
    delay = .9
    deadband = min(.10, 2 * accuracy)
    reach = max(.8, min(remaining, 1.2 + 2 * speed * delay))
    correction = min(math.radians(20), math.atan2(max(0., abs(cross) - deadband), reach))
    delta = heading - math.copysign(correction, cross)
    return math.atan2(math.sin(delta), math.cos(delta)) / (.9 + delay)
