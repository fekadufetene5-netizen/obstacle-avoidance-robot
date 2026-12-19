"""The simulation: ties the robot, the environment and the controller together.

``Simulation.step()`` performs one "tick" of the sense -> think -> act loop:

    1. SENSE : the robot scans its surroundings
    2. THINK : the controller decides how to move / turn
    3. ACT   : the robot turns and tries to move (it may be blocked)
    4. LEARN : the visited cell is written to the memory, the target is checked

It also keeps statistics and a log that can be exported to CSV. It contains no
GUI code, so it can be run and tested without opening any window.
"""

import math
import random
from dataclasses import dataclass

from config import (FRAME_DELAY_MS, GOAL_RADIUS, MAX_LOG_ROWS, MAX_SENSOR_RANGE,
                    MIN_SENSOR_RANGE, ROBOT_START)
from controller import Action, AvoidanceController
from environment import Environment
from memory import VisitMap
from robot import Robot, SensorReading

SECONDS_PER_STEP = FRAME_DELAY_MS / 1000.0


@dataclass(frozen=True)
class Statistics:
    """Snapshot of the numbers shown in the GUI's statistics panel."""

    steps: int
    time_s: float
    distance: float
    collisions: int
    avoidances: int
    coverage: float          # fraction 0..1 of the reachable floor that was visited
    targets_reached: int


@dataclass(frozen=True)
class StepResult:
    """Everything that happened during one simulation step."""

    reading: SensorReading
    action: Action
    moved: bool
    blocked: bool
    target_reached: bool = False


class Simulation:
    """One simulated robot driving around one arena."""

    def __init__(self, environment=None, robot=None, controller=None):
        self.environment = environment or Environment()
        self.robot = robot or Robot()
        self.memory = VisitMap()
        self.controller = controller or AvoidanceController()
        self.controller.memory = self.memory
        self.start_pose = tuple(ROBOT_START)
        self.log = []
        self.steps = 0
        self.collisions = 0
        self.targets_reached = 0
        self._blocked = False
        self.reset()

    # ---------------------------------------------------------------- target
    @property
    def goal(self):
        """The current target ``(x, y)`` or None."""
        return self.controller.goal

    def set_goal(self, x, y):
        """Give the robot a target. Raises ValueError if the robot could never stand there."""
        if self.environment.is_colliding(x, y, self.robot.radius):
            raise ValueError("the target is inside an obstacle or too close to a wall")
        self.controller.goal = (float(x), float(y))

    def clear_goal(self):
        self.controller.goal = None

    # ------------------------------------------------------------- control
    def reset(self):
        """Put the robot back at the start pose and clear statistics and memory."""
        self.robot.place(*self.start_pose)
        self.controller.reset()
        self.memory.clear()
        self.memory.visit(self.robot.x, self.robot.y)
        self.log = []
        self.steps = 0
        self.collisions = 0
        self.targets_reached = 0
        self._blocked = False

    def set_start_pose(self, x, y, heading):
        """Change where the robot starts. Raises ValueError if it is blocked."""
        if self.environment.is_colliding(x, y, self.robot.radius):
            raise ValueError("the start position is blocked by a wall or obstacle")
        self.start_pose = (float(x), float(y), float(heading))
        self.reset()

    def set_speed(self, speed):
        """Distance the robot drives per step (must be > 0)."""
        self.controller.speed = speed

    def set_sensor_range(self, sensor_range):
        """Maximum sensing distance, limited to the allowed interval."""
        if not MIN_SENSOR_RANGE <= sensor_range <= MAX_SENSOR_RANGE:
            raise ValueError(
                f"sensor range must be between {MIN_SENSOR_RANGE:.0f} and {MAX_SENSOR_RANGE:.0f}"
            )
        self.robot.sensor_range = float(sensor_range)

    def can_place_obstacle(self, obstacle):
        """False if the obstacle would overlap the robot's current position."""
        return not obstacle.collides_with_circle(
            self.robot.x, self.robot.y, self.robot.radius + 4
        )

    def randomize_obstacles(self, count, seed=None):
        """Create a random layout that leaves the robot's start area free."""
        rng = random.Random(seed)
        x, y, _ = self.start_pose
        placed = self.environment.generate_random(
            count, rng, keep_clear=(x, y, self.robot.radius * 3.5)
        )
        self.reset()
        return placed

    # ---------------------------------------------------------------- step
    def step(self):
        """Advance the simulation by one tick and return a ``StepResult``."""
        robot = self.robot
        reading = robot.read_sensors(self.environment)
        action = self.controller.decide(
            reading, self._blocked, pose=(robot.x, robot.y, robot.heading))

        if action.turn:
            robot.turn(action.turn)

        moved, blocked = False, False
        if action.move:
            moved = robot.try_move(action.move, self.environment)
            blocked = not moved
            if blocked:
                self.collisions += 1
        self._blocked = blocked

        self.steps += 1
        self.memory.visit(robot.x, robot.y)
        reached = self._check_target()
        self._record(reading, action)
        return StepResult(reading, action, moved, blocked, reached)

    def run_steps(self, count):
        """Run ``count`` steps without drawing anything (used by the tests)."""
        if count < 0:
            raise ValueError("count must not be negative")
        for _ in range(count):
            self.step()

    def _check_target(self):
        goal = self.controller.goal
        if goal is None:
            return False
        if math.hypot(goal[0] - self.robot.x, goal[1] - self.robot.y) <= GOAL_RADIUS:
            self.controller.goal = None
            self.targets_reached += 1
            return True
        return False

    # ---------------------------------------------------------- statistics
    def coverage(self):
        """Fraction (0..1) of the reachable floor the robot has already visited."""
        return self.memory.coverage(self.environment, self.robot.radius, self.start_pose[:2])

    def statistics(self):
        return Statistics(
            steps=self.steps,
            time_s=self.steps * SECONDS_PER_STEP,
            distance=self.robot.distance_travelled,
            collisions=self.collisions,
            avoidances=self.controller.avoid_count,
            coverage=self.coverage(),
            targets_reached=self.targets_reached,
        )

    def _record(self, reading, action):
        if len(self.log) >= MAX_LOG_ROWS:
            del self.log[: MAX_LOG_ROWS // 10]     # drop the oldest 10 %
        self.log.append({
            "step": self.steps,
            "time_s": round(self.steps * SECONDS_PER_STEP, 3),
            "x": round(self.robot.x, 2),
            "y": round(self.robot.y, 2),
            "heading": round(self.robot.heading, 1),
            "left": round(reading.left, 1),
            "front": round(reading.front, 1),
            "right": round(reading.right, 1),
            "state": action.state,
            "action": action.note,
            "collisions": self.collisions,
        })
