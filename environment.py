"""The arena: walls plus a list of obstacles.

The environment answers these questions for the robot:
  * ``cast_ray``      - "how far can I travel in this direction?"  (one sensor ray)
  * ``scan``          - the same question for a whole fan of directions (the scanner)
  * ``is_colliding``  - "would a robot of this size touch something here?"
"""

import math
import random

from config import ARENA_HEIGHT, ARENA_WIDTH, MAX_OBSTACLE_COUNT, PASSAGE_GAP
import geometry
from obstacle import CircleObstacle, Obstacle, RectObstacle


class Environment:
    """Rectangular arena centred on the origin."""

    def __init__(self, width=ARENA_WIDTH, height=ARENA_HEIGHT):
        if width <= 0 or height <= 0:
            raise ValueError("arena width and height must be positive")
        self.width = float(width)
        self.height = float(height)
        self.obstacles = []
        self.version = 0            # increases whenever the obstacle layout changes

    # ------------------------------------------------------------ geometry
    @property
    def bounds(self):
        """(xmin, ymin, xmax, ymax) of the arena walls."""
        return (-self.width / 2, -self.height / 2, self.width / 2, self.height / 2)

    # ------------------------------------------------------- obstacle list
    def add_obstacle(self, obstacle):
        """Add an obstacle; raises ValueError if it sticks out of the arena."""
        if not isinstance(obstacle, Obstacle):
            raise TypeError("obstacle must be an Obstacle instance")
        xmin, ymin, xmax, ymax = obstacle.bounding_box()
        wx0, wy0, wx1, wy1 = self.bounds
        if xmin < wx0 or ymin < wy0 or xmax > wx1 or ymax > wy1:
            raise ValueError("obstacle must be completely inside the arena")
        if len(self.obstacles) >= MAX_OBSTACLE_COUNT * 2:
            raise ValueError("too many obstacles in the arena")
        self.obstacles.append(obstacle)
        self.version += 1

    def remove_obstacle(self, obstacle):
        """Remove one obstacle (ValueError if it is not in the arena)."""
        self.obstacles.remove(obstacle)
        self.version += 1

    def clear_obstacles(self):
        """Remove every obstacle."""
        self.obstacles.clear()
        self.version += 1

    def set_obstacles(self, obstacles):
        """Replace all obstacles (used when a map is loaded)."""
        self.clear_obstacles()
        for obstacle in obstacles:
            self.add_obstacle(obstacle)

    # -------------------------------------------------------------- sensing
    def cast_ray(self, ox, oy, angle_deg, max_range, margin=0.0):
        """Free distance along a ray before something is hit.

        ``margin`` grows every obstacle and shrinks the walls by that amount.
        Passing the robot's radius therefore gives the distance the robot's
        *centre* can still travel before its *body* touches something.
        """
        return self._cast(ox, oy, angle_deg, max_range, margin, self.obstacles)

    def scan(self, ox, oy, angles_deg, max_range, margin=0.0):
        """Free distance for every angle in ``angles_deg`` (a list of floats).

        Obstacles that are too far away to be reached by any ray are skipped
        once, which makes scanning many rays much cheaper than calling
        ``cast_ray`` in a loop over all obstacles.
        """
        reach = max_range + margin
        near = []
        for obstacle in self.obstacles:
            xmin, ymin, xmax, ymax = obstacle.bounding_box()
            if geometry.point_rect_distance(ox, oy, xmin, ymin, xmax, ymax) <= reach:
                near.append(obstacle)
        return [self._cast(ox, oy, angle, max_range, margin, near) for angle in angles_deg]

    def _cast(self, ox, oy, angle_deg, max_range, margin, obstacles):
        xmin, ymin, xmax, ymax = self.bounds
        wall = geometry.ray_exit_distance(
            ox, oy, angle_deg, xmin + margin, ymin + margin, xmax - margin, ymax - margin
        )
        best = min(max_range, wall)
        for obstacle in obstacles:
            distance = obstacle.ray_distance(ox, oy, angle_deg, best, margin)
            if distance is not None and distance < best:
                best = distance
        return best

    def is_colliding(self, x, y, radius):
        """True if a circular robot at (x, y) overlaps a wall or an obstacle."""
        xmin, ymin, xmax, ymax = self.bounds
        if (x - radius < xmin - geometry.EPSILON or x + radius > xmax + geometry.EPSILON
                or y - radius < ymin - geometry.EPSILON or y + radius > ymax + geometry.EPSILON):
            return True
        return any(o.collides_with_circle(x, y, radius) for o in self.obstacles)

    def is_inside_obstacle(self, x, y, padding=0.0):
        """True if the point (x, y) lies inside any obstacle."""
        return any(o.contains_point(x, y, padding) for o in self.obstacles)

    # ------------------------------------------------------ random layouts
    def generate_random(self, count, rng=None, keep_clear=None):
        """Fill the arena with up to ``count`` random obstacles.

        ``keep_clear`` is an optional (x, y, radius) circle that must stay
        empty (the robot's start position). Obstacles are kept at least
        ``PASSAGE_GAP`` apart so the robot can always squeeze between them.
        Returns the number of obstacles that were actually placed.
        """
        if count < 0 or count > MAX_OBSTACLE_COUNT:
            raise ValueError(f"count must be between 0 and {MAX_OBSTACLE_COUNT}")
        rng = rng or random.Random()
        self.clear_obstacles()
        wx0, wy0, wx1, wy1 = self.bounds
        placed, attempts = 0, 0
        while placed < count and attempts < count * 60:
            attempts += 1
            if rng.random() < 0.5:
                candidate = CircleObstacle(0, 0, rng.uniform(14, 34))
            else:
                candidate = RectObstacle(0, 0, rng.uniform(24, 70), rng.uniform(24, 60))
            half_w = (candidate.bounding_box()[2] - candidate.bounding_box()[0]) / 2
            half_h = (candidate.bounding_box()[3] - candidate.bounding_box()[1]) / 2
            candidate.x = rng.uniform(wx0 + half_w + 4, wx1 - half_w - 4)
            candidate.y = rng.uniform(wy0 + half_h + 4, wy1 - half_h - 4)
            if not self._placement_ok(candidate, keep_clear):
                continue
            self.obstacles.append(candidate)
            placed += 1
        self.version += 1
        return placed

    def _placement_ok(self, candidate, keep_clear):
        """Check start-zone and spacing rules for a new random obstacle."""
        cx0, cy0, cx1, cy1 = candidate.bounding_box()
        if keep_clear is not None:
            kx, ky, kr = keep_clear
            nearest_x = geometry.clamp(kx, cx0, cx1)
            nearest_y = geometry.clamp(ky, cy0, cy1)
            if math.hypot(nearest_x - kx, nearest_y - ky) < kr:
                return False
        for other in self.obstacles:
            ox0, oy0, ox1, oy1 = other.bounding_box()
            if (cx0 - PASSAGE_GAP < ox1 and cx1 + PASSAGE_GAP > ox0
                    and cy0 - PASSAGE_GAP < oy1 and cy1 + PASSAGE_GAP > oy0):
                return False
        return True
