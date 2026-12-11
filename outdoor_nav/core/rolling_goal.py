"""Footprint-safe goal candidates inside a live rolling costmap."""
from collections import deque
import math

import numpy as np


def candidates(grid, position, target, previous, radius, now, allow_unknown=True,
               required=False, limit=4):
    """Return (goal, temporary) pairs; NavFn must still validate every path."""
    if grid is None or grid.header.frame_id != 'map':
        return []
    stamp = grid.header.stamp
    if not -.1 <= now-(stamp.sec+stamp.nanosec/1e9) < 3.:
        return []
    m = grid.info
    q = m.origin.orientation
    if (not math.isfinite(m.resolution) or m.resolution <= 0 or radius <= 0
            or m.width < 1 or m.height < 1 or len(grid.data) != m.width*m.height
            or abs(q.x) > 1e-6 or abs(q.y) > 1e-6
            or abs(q.z*q.z+q.w*q.w-1) > 1e-5):
        return []
    res = m.resolution
    yaw = 2*math.atan2(q.z, q.w)
    co, si = math.cos(yaw), math.sin(yaw)
    ox, oy = m.origin.position.x, m.origin.position.y

    def local(p):
        x, y = p['x']-ox, p['y']-oy
        return co*x+si*y, -si*x+co*y

    tx, ty = local(target)
    sx, sy = local(position)
    if not all(math.isfinite(v) for v in (tx, ty, sx, sy, radius)):
        return []
    inside = radius <= tx <= m.width*res-radius and radius <= ty <= m.height*res-radius
    # Required goals stay exact; NavFn applies its configured arrival tolerance.
    result = [(dict(target), False)] if inside else []
    if inside and required:
        return result
    costs = np.asarray(grid.data).reshape(m.height, m.width)
    blocked = (costs >= 100) | ((costs < 0) & (not allow_unknown))
    margin = radius + res/math.sqrt(2)
    cells = math.ceil(margin/res)
    safe = (costs < 99) & ((costs >= 0) | allow_unknown)
    padded = np.pad(blocked, cells, constant_values=True)
    for dy in range(-cells, cells+1):
        for dx in range(-cells, cells+1):
            if math.hypot(dx, dy)*res <= margin:
                safe &= ~padded[cells+dy:cells+dy+m.height, cells+dx:cells+dx+m.width]
    row, col = math.floor(sy/res), math.floor(sx/res)
    if not (0 <= row < m.height and 0 <= col < m.width and safe[row, col]):
        return result
    # Connectivity prevents an enclosed but geometrically nearer goal from
    # consuming all NavFn retries. The planner still chooses the actual detour.
    reached = np.zeros(safe.shape, dtype=bool)
    reached[row, col] = True
    queue = deque([(row, col)])
    while queue:
        y, x = queue.popleft()
        for dy, dx in ((0,1),(0,-1),(1,0),(-1,0)):
            yy, xx = y+dy, x+dx
            if 0 <= yy < m.height and 0 <= xx < m.width and safe[yy, xx] and not reached[yy, xx]:
                reached[yy, xx] = True
                queue.append((yy, xx))
    rows, cols = np.nonzero(reached)
    lx, ly = (cols+.5)*res, (rows+.5)*res
    x, y = ox+co*lx-si*ly, oy+si*lx+co*ly
    dx, dy = target['x']-previous['x'], target['y']-previous['y']
    norm = math.hypot(dx, dy)
    if norm < 1e-6:
        return result
    distance_sq = (x-target['x'])**2+(y-target['y'])**2
    valid = ((x-position['x'])*dx+(y-position['y'])*dy > 0) & (
        (x-target['x'])*dx+(y-target['y'])*dy <= 1e-6)
    if inside:
        valid &= distance_sq <= 1.
    order = np.flatnonzero(valid)
    order = order[np.argsort(distance_sq[order], kind='stable')]
    for i in order:
        p = {'x':float(x[i]), 'y':float(y[i])}
        if all(math.hypot(p['x']-v['x'], p['y']-v['y']) >= max(radius, 2*res) for v,_ in result):
            result.append((p, not inside))
            if len(result) >= limit:
                break
    return result


def stops_before_guide(poses, previous, target, tolerance):
    """Reject paths that cross the next guide's end-plane before returning."""
    dx, dy = target['x']-previous['x'], target['y']-previous['y']
    length = math.hypot(dx, dy)
    return all(math.isfinite(p.pose.position.x) and math.isfinite(p.pose.position.y)
               and (p.pose.position.x-target['x'])*dx+(p.pose.position.y-target['y'])*dy
               <= tolerance*length+1e-6 for p in poses)
