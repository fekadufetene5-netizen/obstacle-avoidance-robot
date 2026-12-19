"""The obstacle avoidance "brain" of the robot.

How it decides (every simulation step)
--------------------------------------
1. The scanner gives the free distance in many directions (-90..+90 degrees).
2. Every direction with enough free space is a *candidate*.
3. Each candidate gets a score:
       + more free space ahead is better            (clearance)
       + directions that are not next to an obstacle edge are better (safer)
       + going straight is better than turning      (smoothness)
       + leading to a place not visited often is better (exploration memory)
       + pointing at the target is better           (only when a target is set)
       + keeping the previous choice is better      (stops dithering)
4. The best candidate is the new target heading. The robot turns toward it and
   drives, but never farther than the free distance measured in the direction
   it is actually moving.

Because *every* free direction is a candidate, the robot also finds and drives
through narrow gaps that are only a few degrees wide.

States
------
    FORWARD   - moving along a free path
    AVOIDING  - turning away from an obstacle, or rotating because no direction is free
    REVERSING - the robot is stuck (it turned a full circle, or it was blocked):
                back up for a moment, then try again the other way round

The controller does not move anything itself. ``decide`` returns an ``Action``
(how far to move, how much to turn), which keeps the logic easy to test.
"""

import math
from dataclasses import dataclass

import geometry
from config import (CLEAR_DISTANCE, DEFAULT_CRUISE_SPEED, LOOKAHEAD, MIN_FREE_DISTANCE,
                    SAFETY_GAP, SCAN_STEP, TURN_IN_PLACE_ANGLE, TURN_STEP)

FORWARD = "FORWARD"
AVOIDING = "AVOIDING"
REVERSING = "REVERSING"

REVERSE_STEPS = 12                  # how long the robot backs up when stuck
FULL_CIRCLE_STEPS = int(360 / TURN_STEP) + 1

# Weights of the scoring terms (see the module description)
W_CLEARANCE = 1.0
W_STRAIGHT = 0.5
W_NOVELTY = 1.2
W_GOAL = 2.2
W_COMMIT = 0.35
COMMIT_WINDOW = 8.0                 # degrees: "same as the previous choice"
NOVELTY_PROBES = (30.0, 60.0)       # how far ahead the memory is consulted
NOVELTY_SCALE = 6.0                 # visits that make a spot look "half familiar"


@dataclass(frozen=True)
class Action:
    """What the robot should do during one simulation step."""

    move: float                     # distance to drive (negative = backwards)
    turn: float                     # degrees to rotate (positive = left)
    state: str                      # controller state that produced the action
    note: str = ""                  # short human readable reason (for the log)


class AvoidanceController:
    """Reactive controller driven by the distance scan and the visit memory."""

    def __init__(self, speed=DEFAULT_CRUISE_SPEED, memory=None):
        self.speed = speed
        self.memory = memory         # VisitMap or None (None = no exploration bonus)
        self.goal = None             # (x, y) of the target, or None
        self.state = FORWARD
        self.turn_direction = 1      # +1 = left, -1 = right (used when nothing is free)
        self.turn_steps = 0
        self.reverse_left = 0
        self.avoid_count = 0         # number of avoidance manoeuvres started
        self.target_heading = None   # absolute heading chosen in the previous step

    # ---------------------------------------------------------- properties
    @property
    def speed(self):
        return self._speed

    @speed.setter
    def speed(self, value):
        if value <= 0:
            raise ValueError("speed must be greater than zero")
        self._speed = float(value)

    def reset(self):
        """Return to the initial state (keeps the configured speed, memory and goal)."""
        self.state = FORWARD
        self.turn_direction = 1
        self.turn_steps = 0
        self.reverse_left = 0
        self.avoid_count = 0
        self.target_heading = None

    # -------------------------------------------------------------- decide
    def decide(self, reading, blocked=False, pose=None):
        """Return the next ``Action``.

        ``reading``  - the ``SensorReading`` (with its scan)
        ``blocked``  - True if the previous move was refused (robot would have touched something)
        ``pose``     - ``(x, y, heading)`` of the robot; needed for memory and target
        """
        if blocked:
            if self.state != REVERSING:
                self._start_reversing()
            else:
                # Something is behind the robot too (it has no rear sensor):
                # stop backing up instead of pushing against it again and again.
                self.reverse_left = 0

        if self.state == REVERSING:
            return self._reverse()

        x, y, heading = pose if pose is not None else (0.0, 0.0, 0.0)
        choice = self._choose_direction(reading, x, y, heading, pose is not None)
        if choice is None:
            return self._turn_in_place(reading)
        self.turn_steps = 0
        return self._drive_toward(choice, reading, heading)

    # ------------------------------------------------------ choosing a way
    def _choose_direction(self, reading, x, y, heading, has_pose):
        """Return the best ``(relative_angle, distance)`` or None if nothing is free.

        ``has_pose`` tells whether x, y and heading are real values; without a
        pose the memory and target terms are skipped.
        """
        scan = reading.scan
        distances = [d for _, d in scan]
        count = len(scan)
        best, best_score = None, -math.inf
        for index, (angle, distance) in enumerate(scan):
            if distance < MIN_FREE_DISTANCE:
                continue
            # "edge" = the smallest distance among the neighbouring rays (+-4 degrees)
            edge = min(distances[max(0, index - 2):min(count, index + 3)])
            clearance = (0.6 * min(distance, LOOKAHEAD) + 0.4 * min(edge, LOOKAHEAD)) / LOOKAHEAD
            score = W_CLEARANCE * clearance - W_STRAIGHT * abs(angle) / 90.0
            absolute = heading + angle
            if has_pose and self.memory is not None:
                score += W_NOVELTY * self._novelty(x, y, absolute)
            if has_pose and self.goal is not None:
                bearing = math.degrees(math.atan2(self.goal[1] - y, self.goal[0] - x))
                score += W_GOAL * math.cos(math.radians(bearing - absolute))
            if (self.target_heading is not None
                    and abs(geometry.normalize_angle(absolute - self.target_heading)) < COMMIT_WINDOW):
                score += W_COMMIT
            if score > best_score:
                best, best_score = (angle, distance), score
        return best

    def _novelty(self, x, y, absolute_angle):
        """1.0 for never-visited ground ahead, towards 0 for well-known ground."""
        dx, dy = geometry.heading_vector(absolute_angle)
        total = 0.0
        for probe in NOVELTY_PROBES:
            visits = self.memory.count_at(x + dx * probe, y + dy * probe)
            total += 1.0 / (1.0 + visits / NOVELTY_SCALE)
        return total / len(NOVELTY_PROBES)

    # ----------------------------------------------------------- behaviour
    def _drive_toward(self, choice, reading, heading):
        angle, _distance = choice
        self.target_heading = geometry.normalize_angle(heading + angle)
        turn = geometry.clamp(angle, -TURN_STEP, TURN_STEP)
        obstacle_near = reading.front < CLEAR_DISTANCE
        turning = abs(angle) > 6.0

        if abs(angle) > TURN_IN_PLACE_ANGLE:
            # The good direction is far off to the side: rotate first, then drive.
            self._enter(AVOIDING if obstacle_near else FORWARD)
            return Action(0.0, turn, self.state, "turning toward a free direction")

        ahead = self._free_distance_at(reading, turn)
        factor = 0.5 + 0.5 * min(1.0, ahead / CLEAR_DISTANCE)     # slow down near obstacles
        move = max(0.0, min(self.speed * factor, ahead - SAFETY_GAP))
        self._enter(AVOIDING if (obstacle_near and turning) else FORWARD)
        return Action(move, turn, self.state, self._explain(turning, obstacle_near))

    def _explain(self, turning, obstacle_near):
        if obstacle_near and turning:
            return "steering around obstacle"
        if self.goal is not None:
            return "heading to target"
        return "path clear"

    def _turn_in_place(self, reading):
        """Nothing is free in front: rotate (and eventually back up)."""
        if self.state != AVOIDING:
            self._enter(AVOIDING)
            self.turn_steps = 0
            left = sum(d for a, d in reading.scan if a > 0)
            right = sum(d for a, d in reading.scan if a < 0)
            self.turn_direction = 1 if left >= right else -1
        self.turn_steps += 1
        if self.turn_steps > FULL_CIRCLE_STEPS:
            self._start_reversing()
            return self._reverse()
        return Action(0.0, self.turn_direction * TURN_STEP, AVOIDING, "no free direction - turning")

    def _reverse(self):
        if self.reverse_left <= 0:
            # Backed up enough: try again, this time turning the other way.
            self._enter(AVOIDING)
            self.turn_direction *= -1
            self.turn_steps = 0
            return Action(0.0, self.turn_direction * TURN_STEP, AVOIDING,
                          "retry after reversing")
        self.reverse_left -= 1
        return Action(-self.speed * 0.5, 0.0, REVERSING, "backing up")

    # ------------------------------------------------------------- helpers
    def _enter(self, new_state):
        """Switch state and count a new avoidance manoeuvre when one begins."""
        if new_state == AVOIDING and self.state == FORWARD:
            self.avoid_count += 1
        self.state = new_state

    @staticmethod
    def _free_distance_at(reading, relative_angle):
        """Free distance of the scan ray that is closest to ``relative_angle``."""
        scan = reading.scan
        index = int(round((relative_angle - scan[0][0]) / SCAN_STEP))
        index = max(0, min(len(scan) - 1, index))
        return scan[index][1]

    def _start_reversing(self):
        self.state = REVERSING
        self.reverse_left = REVERSE_STEPS
