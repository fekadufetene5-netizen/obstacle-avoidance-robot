"""Obstacle classes.

``Obstacle`` is an abstract base class. ``CircleObstacle`` and
``RectObstacle`` inherit from it and each implement the same methods in their
own way (polymorphism), so the rest of the program never needs to know which
kind of obstacle it is talking to.
"""

import math
from abc import ABC, abstractmethod

import geometry
from config import MAX_OBSTACLE_SIZE, MIN_OBSTACLE_SIZE


def _require_number(data, key):
    """Read a numeric field from a dict loaded from a file."""
    if key not in data:
        raise ValueError(f"obstacle is missing the field '{key}'")
    value = data[key]
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        raise ValueError(f"field '{key}' must be a number")
    if math.isnan(value) or math.isinf(value):
        raise ValueError(f"field '{key}' must be finite")
    return float(value)


def _check_size(value, name, high):
    """Reject sizes that are too small or too large to be useful."""
    if value < MIN_OBSTACLE_SIZE or value > high:
        raise ValueError(f"{name} must be between {MIN_OBSTACLE_SIZE} and {high}")


class Obstacle(ABC):
    """Common interface of every obstacle."""

    kind = "obstacle"

    @abstractmethod
    def ray_distance(self, ox, oy, angle_deg, max_range, margin=0.0):
        """Distance along a ray to the obstacle (grown by ``margin``) or None."""

    @abstractmethod
    def collides_with_circle(self, x, y, radius):
        """True if a circle of ``radius`` centred at (x, y) overlaps the obstacle."""

    @abstractmethod
    def contains_point(self, x, y, padding=0.0):
        """True if the point is inside the obstacle (grown by ``padding``)."""

    @abstractmethod
    def bounding_box(self):
        """Return (xmin, ymin, xmax, ymax)."""

    @abstractmethod
    def to_dict(self):
        """Convert to a plain dict so it can be saved as JSON."""

    @staticmethod
    def from_dict(data):
        """Rebuild an obstacle from a dict. Raises ValueError if it is invalid."""
        if not isinstance(data, dict):
            raise ValueError("obstacle entry must be an object")
        kind = data.get("type")
        if kind == "circle":
            return CircleObstacle(
                _require_number(data, "x"),
                _require_number(data, "y"),
                _require_number(data, "radius"),
            )
        if kind == "rect":
            return RectObstacle(
                _require_number(data, "x"),
                _require_number(data, "y"),
                _require_number(data, "width"),
                _require_number(data, "height"),
            )
        raise ValueError(f"unknown obstacle type '{kind}'")


class CircleObstacle(Obstacle):
    """A round obstacle given by its centre and radius."""

    kind = "circle"

    def __init__(self, x, y, radius):
        _check_size(radius, "radius", MAX_OBSTACLE_SIZE)
        self.x = float(x)
        self.y = float(y)
        self.radius = float(radius)

    def ray_distance(self, ox, oy, angle_deg, max_range, margin=0.0):
        return geometry.ray_circle_distance(
            ox, oy, angle_deg, self.x, self.y, self.radius + margin, max_range
        )

    def collides_with_circle(self, x, y, radius):
        return math.hypot(x - self.x, y - self.y) < self.radius + radius - geometry.EPSILON

    def contains_point(self, x, y, padding=0.0):
        return math.hypot(x - self.x, y - self.y) <= self.radius + padding

    def bounding_box(self):
        r = self.radius
        return (self.x - r, self.y - r, self.x + r, self.y + r)

    def to_dict(self):
        return {"type": "circle", "x": self.x, "y": self.y, "radius": self.radius}

    def __repr__(self):
        return f"CircleObstacle(x={self.x:.1f}, y={self.y:.1f}, radius={self.radius:.1f})"


class RectObstacle(Obstacle):
    """An axis-aligned rectangular obstacle given by centre, width and height."""

    kind = "rect"

    def __init__(self, x, y, width, height):
        _check_size(width, "width", MAX_OBSTACLE_SIZE * 2)
        _check_size(height, "height", MAX_OBSTACLE_SIZE * 2)
        self.x = float(x)
        self.y = float(y)
        self.width = float(width)
        self.height = float(height)

    def bounding_box(self):
        half_w, half_h = self.width / 2, self.height / 2
        return (self.x - half_w, self.y - half_h, self.x + half_w, self.y + half_h)

    def ray_distance(self, ox, oy, angle_deg, max_range, margin=0.0):
        xmin, ymin, xmax, ymax = self.bounding_box()
        return geometry.ray_rect_distance(
            ox, oy, angle_deg,
            xmin - margin, ymin - margin, xmax + margin, ymax + margin,
            max_range,
        )

    def collides_with_circle(self, x, y, radius):
        xmin, ymin, xmax, ymax = self.bounding_box()
        return geometry.point_rect_distance(x, y, xmin, ymin, xmax, ymax) < radius - geometry.EPSILON

    def contains_point(self, x, y, padding=0.0):
        xmin, ymin, xmax, ymax = self.bounding_box()
        return (xmin - padding <= x <= xmax + padding
                and ymin - padding <= y <= ymax + padding)

    def to_dict(self):
        return {"type": "rect", "x": self.x, "y": self.y,
                "width": self.width, "height": self.height}

    def __repr__(self):
        return (f"RectObstacle(x={self.x:.1f}, y={self.y:.1f}, "
                f"width={self.width:.1f}, height={self.height:.1f})")
