"""The simulated robot: a circular body with a distance scanner.

The scanner fires a fan of rays (every 2 degrees from -90 to +90 degrees
relative to the heading). Three of those rays - left (+50), front (0) and
right (-50) - are also reported separately because they are shown in the GUI.
"""

from dataclasses import dataclass

import geometry
from config import (DEFAULT_SENSOR_RANGE, ROBOT_RADIUS, ROBOT_START, SCAN_HALF_ANGLE,
                    SCAN_STEP, SENSOR_ANGLE)

# Relative angles (degrees) of all scan rays, e.g. (-90, -88, ..., 88, 90)
SCAN_ANGLES = tuple(range(-SCAN_HALF_ANGLE, SCAN_HALF_ANGLE + 1, SCAN_STEP))


@dataclass(frozen=True)
class SensorReading:
    """What the robot "sees": three main distances plus the full scan.

    ``scan`` is a tuple of ``(relative_angle, free_distance)`` pairs.
    """

    left: float
    front: float
    right: float
    scan: tuple = ()

    @classmethod
    def from_three(cls, left, front, right):
        """Build a coarse reading from three numbers (handy for tests).

        Rays within 25 degrees of straight ahead get ``front``; the rest of
        the left half gets ``left`` and the rest of the right half ``right``.
        """
        scan = tuple(
            (angle, front if abs(angle) <= 25 else (left if angle > 0 else right))
            for angle in SCAN_ANGLES
        )
        return cls(left, front, right, scan)


class Sensor:
    """One of the three main distance sensors, mounted at a fixed angle."""

    def __init__(self, name, angle_offset):
        self.name = name
        self.angle_offset = angle_offset

    def absolute_angle(self, heading):
        """Direction the sensor points to when the robot faces ``heading``."""
        return geometry.normalize_angle(heading + self.angle_offset)


class Robot:
    """Differential-drive style robot reduced to position, heading and speed.

    The robot moves "forward" along its heading and can turn on the spot.
    Its scanner reports the free distance until the robot's body would touch a
    wall or an obstacle.
    """

    def __init__(self, x=None, y=None, heading=None, radius=ROBOT_RADIUS,
                 sensor_range=DEFAULT_SENSOR_RANGE):
        start_x, start_y, start_heading = ROBOT_START
        self.radius = float(radius)
        self.sensor_range = float(sensor_range)
        self.sensors = [
            Sensor("left", +SENSOR_ANGLE),
            Sensor("front", 0.0),
            Sensor("right", -SENSOR_ANGLE),
        ]
        self.x = float(start_x if x is None else x)
        self.y = float(start_y if y is None else y)
        self.heading = geometry.normalize_angle(start_heading if heading is None else heading)
        self.distance_travelled = 0.0

    # --------------------------------------------------------------- state
    def place(self, x, y, heading=None):
        """Teleport the robot (used by reset and by 'set start position')."""
        self.x, self.y = float(x), float(y)
        if heading is not None:
            self.heading = geometry.normalize_angle(heading)
        self.distance_travelled = 0.0

    # ------------------------------------------------------------- sensing
    def read_sensors(self, environment):
        """Scan the fan in front of the robot and return a ``SensorReading``."""
        absolute = [geometry.normalize_angle(self.heading + a) for a in SCAN_ANGLES]
        distances = environment.scan(self.x, self.y, absolute, self.sensor_range, self.radius)
        scan = tuple(zip(SCAN_ANGLES, distances))
        by_angle = dict(scan)
        main = {s.name: by_angle[int(round(s.angle_offset))] for s in self.sensors}
        return SensorReading(main["left"], main["front"], main["right"], scan)

    # -------------------------------------------------------------- motion
    def turn(self, degrees):
        """Rotate on the spot (positive = left / counter-clockwise)."""
        self.heading = geometry.normalize_angle(self.heading + degrees)

    def try_move(self, distance, environment):
        """Move along the heading. Returns False (and stays) if blocked."""
        dx, dy = geometry.heading_vector(self.heading)
        new_x = self.x + dx * distance
        new_y = self.y + dy * distance
        if environment.is_colliding(new_x, new_y, self.radius):
            return False
        self.x, self.y = new_x, new_y
        self.distance_travelled += abs(distance)
        return True
