"""Single source for the authored indoor map and 2D sensors."""
import math

WALLS = [
    (0., 0., 8., .15), (0., 7.85, 8., .15),
    (0., 0., .15, 8.), (7.85, 0., .15, 8.),
    (3.9, 1.7, .2, 1.4), (3.9, 4.9, .2, 1.4),
    (5.5, 3.6, .6, .8), (1.8, 3.7, .7, .6),
]
_WALL_BOUNDS = tuple((a, b, a + w, b + h) for a, b, w, h in WALLS)


def collides(x, y, radius=.18, walls=None):
    if not math.isfinite(x) or not math.isfinite(y):
        return True
    r2 = radius * radius
    bounds = _WALL_BOUNDS if walls is None else ((a, b, a + w, b + h) for a, b, w, h in walls)
    for x0, y0, x1, y1 in bounds:
        cx = x0 if x < x0 else (x1 if x > x1 else x)
        cy = y0 if y < y0 else (y1 if y > y1 else y)
        dx, dy = x - cx, y - cy
        if dx * dx + dy * dy < r2:
            return True
    return False


def raycast(x, y, angle, max_range=10., walls=None):
    dx, dy = math.cos(angle), math.sin(angle)
    inv_dx = (1.0 / dx) if abs(dx) >= 1e-12 else None
    inv_dy = (1.0 / dy) if abs(dy) >= 1e-12 else None
    distance = max_range
    bounds = _WALL_BOUNDS if walls is None else ((a, b, a + w, b + h) for a, b, w, h in walls)
    for x0, y0, x1, y1 in bounds:
        low, high = 0.0, distance
        if inv_dx is None:
            if not (x0 <= x <= x1):
                continue
        else:
            t1, t2 = (x0 - x) * inv_dx, (x1 - x) * inv_dx
            if t1 > t2:
                t1, t2 = t2, t1
            if t1 > low:
                low = t1
            if t2 < high:
                high = t2
            if low > high:
                continue
        if inv_dy is None:
            if not (y0 <= y <= y1):
                continue
        else:
            t1, t2 = (y0 - y) * inv_dy, (y1 - y) * inv_dy
            if t1 > t2:
                t1, t2 = t2, t1
            if t1 > low:
                low = t1
            if t2 < high:
                high = t2
            if low > high:
                continue
        distance = low
    return distance

def integrate(x, y, yaw, v, omega, dt, walls=None):
    """Small substeps prevent a fast command crossing a thin wall."""
    steps = max(1, math.ceil(abs(v)*dt/.025))
    moved = False
    for _ in range(steps):
        yaw += omega*dt/steps
        nx, ny = x+v*math.cos(yaw)*dt/steps, y+v*math.sin(yaw)*dt/steps
        if not collides(nx, ny, walls=walls):
            x, y, moved = nx, ny, True
    return x, y, math.atan2(math.sin(yaw), math.cos(yaw)), moved
