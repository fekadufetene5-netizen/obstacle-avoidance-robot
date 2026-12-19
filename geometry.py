"""Pure geometry helpers (no GUI, no state).

The simulated distance sensors work by *ray casting*: a ray is fired from the
robot in some direction and we compute how far it travels before it hits
something. These functions contain that mathematics so that it can be tested
on its own.

Angles are in degrees, measured counter-clockwise from the +x axis
(the same convention Turtle uses): 0 = east, 90 = north.
"""

import math

EPSILON = 1e-9


def heading_vector(angle_deg):
    """Return the unit vector (dx, dy) that points in direction ``angle_deg``."""
    rad = math.radians(angle_deg)
    return math.cos(rad), math.sin(rad)


def normalize_angle(angle_deg):
    """Wrap an angle into the range [-180, 180)."""
    return (angle_deg + 180.0) % 360.0 - 180.0


def clamp(value, low, high):
    """Limit ``value`` to the closed interval [low, high]."""
    return max(low, min(high, value))


def ray_circle_distance(ox, oy, angle_deg, cx, cy, radius, max_range):
    """Distance from (ox, oy) along ``angle_deg`` to a circle, or ``None``.

    ``None`` means the ray does not hit the circle within ``max_range``.
    If the ray starts inside the circle the distance is 0.
    """
    dx, dy = heading_vector(angle_deg)
    fx, fy = ox - cx, oy - cy
    b = fx * dx + fy * dy
    c = fx * fx + fy * fy - radius * radius
    discriminant = b * b - c
    if discriminant < 0:
        return None                       # ray misses the circle completely
    root = math.sqrt(discriminant)
    t = -b - root                         # nearest intersection
    if t < 0:
        if c <= 0:                        # starting point is inside the circle
            return 0.0
        return None                       # circle is behind the ray
    return t if t <= max_range else None


def ray_rect_distance(ox, oy, angle_deg, xmin, ymin, xmax, ymax, max_range):
    """Distance along a ray to an axis-aligned rectangle, or ``None``.

    Uses the classic "slab" method: the ray is clipped against the two
    vertical and the two horizontal edges and the overlap is examined.
    """
    dx, dy = heading_vector(angle_deg)
    t_near, t_far = -math.inf, math.inf
    for origin, direction, low, high in ((ox, dx, xmin, xmax), (oy, dy, ymin, ymax)):
        if abs(direction) < EPSILON:
            if origin < low or origin > high:
                return None               # parallel to the slab and outside it
        else:
            t1 = (low - origin) / direction
            t2 = (high - origin) / direction
            if t1 > t2:
                t1, t2 = t2, t1
            t_near = max(t_near, t1)
            t_far = min(t_far, t2)
    if t_near > t_far or t_far < 0:
        return None
    t = max(t_near, 0.0)                  # 0 when the ray starts inside
    return t if t <= max_range else None


def ray_exit_distance(ox, oy, angle_deg, xmin, ymin, xmax, ymax):
    """Distance a ray travels before leaving the box (used for the walls)."""
    dx, dy = heading_vector(angle_deg)
    best = math.inf
    if dx > EPSILON:
        best = min(best, (xmax - ox) / dx)
    elif dx < -EPSILON:
        best = min(best, (xmin - ox) / dx)
    if dy > EPSILON:
        best = min(best, (ymax - oy) / dy)
    elif dy < -EPSILON:
        best = min(best, (ymin - oy) / dy)
    return max(best, 0.0)


def point_rect_distance(px, py, xmin, ymin, xmax, ymax):
    """Shortest distance from a point to a rectangle (0 if inside)."""
    dx = max(xmin - px, 0.0, px - xmax)
    dy = max(ymin - py, 0.0, py - ymax)
    return math.hypot(dx, dy)
