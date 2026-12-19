"""Tests of the "smart" behaviour: scanning, gap finding, memory and target seeking.

Run from the project folder with:   python -m unittest discover -s tests -v
"""

import math
import os
import random
import sys
import unittest

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from config import GOAL_RADIUS, ROBOT_RADIUS, SAFETY_GAP       # noqa: E402
from controller import FORWARD, AvoidanceController           # noqa: E402
from environment import Environment                           # noqa: E402
from memory import VisitMap                                   # noqa: E402
from obstacle import CircleObstacle, RectObstacle             # noqa: E402
from robot import SCAN_ANGLES, Robot, SensorReading           # noqa: E402
from simulation import Simulation                             # noqa: E402

DIAMETER = 2 * ROBOT_RADIUS


def wall_with_gap(gap_centre, gap_width, y=0.0, thickness=14.0):
    """Obstacles that form a horizontal wall across the arena with one gap in it."""
    pieces = []

    def segment(x_start, x_end):
        while x_end - x_start > 10:
            width = min(140.0, x_end - x_start)
            pieces.append(RectObstacle(x_start + width / 2, y, width, thickness))
            x_start += width

    segment(-300.0, gap_centre - gap_width / 2)
    segment(gap_centre + gap_width / 2, 300.0)
    return pieces


class ScannerTests(unittest.TestCase):
    def test_scan_has_one_ray_every_two_degrees(self):
        reading = Robot(0, 0, 90).read_sensors(Environment(400, 400))
        self.assertEqual(len(reading.scan), len(SCAN_ANGLES))
        self.assertEqual(reading.scan[0][0], -90)
        self.assertEqual(reading.scan[-1][0], 90)

    def test_main_sensors_are_taken_from_the_scan(self):
        env = Environment(600, 600)
        env.add_obstacle(CircleObstacle(0, 100, 20))
        reading = Robot(0, 0, 90).read_sensors(env)
        by_angle = dict(reading.scan)
        self.assertEqual(reading.front, by_angle[0])
        self.assertEqual(reading.left, by_angle[50])
        self.assertEqual(reading.right, by_angle[-50])

    def test_scan_matches_single_ray_casting(self):
        env = Environment(500, 400)
        env.set_obstacles([CircleObstacle(60, 80, 25), RectObstacle(-90, 40, 60, 30)])
        angles = [0, 37, 90, 133, 180, -45]
        scanned = env.scan(0, 0, angles, 150, margin=18)
        single = [env.cast_ray(0, 0, a, 150, margin=18) for a in angles]
        for a, b in zip(scanned, single):
            self.assertAlmostEqual(a, b)

    def test_environment_version_changes_with_layout(self):
        env = Environment()
        before = env.version
        obstacle = CircleObstacle(0, 0, 20)
        env.add_obstacle(obstacle)
        env.remove_obstacle(obstacle)
        self.assertGreater(env.version, before + 1)


class MemoryTests(unittest.TestCase):
    def test_visits_are_counted_per_cell(self):
        memory = VisitMap(cell_size=20)
        memory.visit(5, 5)
        memory.visit(10, 15)           # same cell as (5, 5)
        memory.visit(25, 5)            # next cell
        self.assertEqual(memory.count_at(0, 0), 2)
        self.assertEqual(memory.count_at(30, 0), 1)
        self.assertEqual(memory.count_at(200, 200), 0)
        memory.clear()
        self.assertEqual(memory.count_at(0, 0), 0)

    def test_negative_coordinates_use_their_own_cells(self):
        memory = VisitMap(cell_size=20)
        memory.visit(-5, -5)
        self.assertEqual(memory.cell_of(-5, -5), (-1, -1))
        self.assertEqual(memory.count_at(-19, -19), 1)
        self.assertEqual(memory.count_at(5, 5), 0)

    def test_invalid_cell_size(self):
        with self.assertRaises(ValueError):
            VisitMap(cell_size=0)

    def test_coverage_grows_and_is_a_fraction(self):
        sim = Simulation()
        first = sim.coverage()
        sim.run_steps(300)
        self.assertGreater(sim.coverage(), first)
        self.assertLessEqual(sim.coverage(), 1.0)

    def test_closed_pockets_do_not_count_as_reachable(self):
        sim = Simulation()
        everything = len(sim.memory.reachable_cells(sim.environment, sim.robot.radius, sim.start_pose[:2]))
        # a sealed box (inner size well above the robot) far from the start
        sim.environment.set_obstacles([
            RectObstacle(150, 150, 100, 14), RectObstacle(150, 50, 100, 14),
            RectObstacle(100, 100, 14, 100), RectObstacle(200, 100, 14, 100)])
        reachable = sim.memory.reachable_cells(sim.environment, sim.robot.radius, sim.start_pose[:2])
        self.assertLess(len(reachable), everything)
        inside = sim.memory.cell_of(150, 100)
        self.assertNotIn(inside, reachable)

    def test_reachable_cells_refresh_when_layout_changes(self):
        sim = Simulation()
        before = len(sim.memory.reachable_cells(sim.environment, sim.robot.radius, sim.start_pose[:2]))
        sim.environment.add_obstacle(RectObstacle(0, 0, 140, 60))
        after = len(sim.memory.reachable_cells(sim.environment, sim.robot.radius, sim.start_pose[:2]))
        self.assertLess(after, before)


class ControllerBrainTests(unittest.TestCase):
    def test_never_drives_farther_than_the_measured_free_distance(self):
        """Safety rule: the step length never exceeds the free space in the moving direction."""
        rng = random.Random(7)
        controller = AvoidanceController()
        for _ in range(400):
            distances = [rng.choice([5, 20, 40, 60, 100, 150]) for _ in SCAN_ANGLES]
            reading = SensorReading(distances[70], distances[45], distances[20],
                                    tuple(zip(SCAN_ANGLES, distances)))
            controller.reset()
            action = controller.decide(reading, pose=(0, 0, 90))
            if action.move > 0:
                free = AvoidanceController._free_distance_at(reading, action.turn)
                self.assertLessEqual(action.move, free - SAFETY_GAP + 1e-9)

    def test_prefers_the_direction_pointing_to_the_target(self):
        controller = AvoidanceController()
        controller.goal = (-200.0, 0.0)                    # to the left of a robot facing north
        action = controller.decide(SensorReading.from_three(150, 150, 150), pose=(0, 0, 90))
        self.assertGreater(action.turn, 0)

    def test_prefers_less_visited_ground(self):
        memory = VisitMap()
        for _ in range(60):                                # the ground straight ahead is well known
            for y in range(20, 80, 5):
                memory.visit(0, y)
        controller = AvoidanceController(memory=memory)
        action = controller.decide(SensorReading.from_three(150, 150, 150), pose=(0, 0, 90))
        self.assertNotEqual(action.turn, 0)

    def test_goes_straight_when_nothing_is_special(self):
        controller = AvoidanceController(memory=VisitMap())
        action = controller.decide(SensorReading.from_three(150, 150, 150), pose=(0, 0, 90))
        self.assertEqual(action.turn, 0)
        self.assertEqual(action.state, FORWARD)

    def test_turns_in_place_when_the_free_direction_is_far_to_the_side(self):
        distances = [10 if abs(a) < 60 else 150 for a in SCAN_ANGLES]
        reading = SensorReading(distances[70], distances[45], distances[20],
                                tuple(zip(SCAN_ANGLES, distances)))
        action = AvoidanceController().decide(reading, pose=(0, 0, 90))
        self.assertEqual(action.move, 0)
        self.assertNotEqual(action.turn, 0)


class GapAndTargetTests(unittest.TestCase):
    def run_to_target(self, simulation, goal, limit=3000):
        simulation.set_goal(*goal)
        for step in range(limit):
            if simulation.step().target_reached:
                return step
        return None

    def test_reaches_a_target_through_gaps_at_different_positions(self):
        for centre in (-200, -80, 0, 120, 230):
            with self.subTest(gap_centre=centre):
                sim = Simulation()
                sim.environment.set_obstacles(wall_with_gap(centre, DIAMETER + 16))
                steps = self.run_to_target(sim, (0, 150))
                self.assertIsNotNone(steps, "the robot did not find the gap")
                self.assertEqual(sim.collisions, 0)

    def test_does_not_try_to_squeeze_through_a_gap_that_is_too_narrow(self):
        sim = Simulation()
        sim.environment.set_obstacles(wall_with_gap(0, DIAMETER - 8))     # gap < robot diameter
        steps = self.run_to_target(sim, (0, 150), limit=1200)
        self.assertIsNone(steps)
        self.assertEqual(sim.collisions, 0)
        self.assertLess(sim.robot.y, 0)                                   # still on the start side

    def test_reaches_targets_in_random_maps_without_collisions(self):
        for seed in range(8):
            with self.subTest(seed=seed):
                sim = Simulation()
                sim.randomize_obstacles(12, seed=seed)
                rng = random.Random(500 + seed)
                while True:
                    goal = (rng.uniform(-250, 250), rng.uniform(-190, 190))
                    if (not sim.environment.is_colliding(*goal, sim.robot.radius + 6)
                            and math.hypot(goal[0] - sim.robot.x, goal[1] - sim.robot.y) > 150):
                        break
                self.assertIsNotNone(self.run_to_target(sim, goal, limit=4000))
                self.assertEqual(sim.collisions, 0)

    def test_target_is_cleared_and_counted_when_reached(self):
        sim = Simulation()
        sim.environment.clear_obstacles()
        steps = self.run_to_target(sim, (0, -120))
        self.assertIsNotNone(steps)
        self.assertIsNone(sim.goal)
        self.assertEqual(sim.statistics().targets_reached, 1)
        robot = sim.robot
        self.assertLessEqual(math.hypot(robot.x - 0, robot.y + 120), GOAL_RADIUS + 3)

    def test_invalid_targets_are_rejected(self):
        sim = Simulation()
        sim.environment.set_obstacles([CircleObstacle(100, 100, 30)])
        with self.assertRaises(ValueError):
            sim.set_goal(100, 100)               # inside an obstacle
        with self.assertRaises(ValueError):
            sim.set_goal(5000, 0)                # outside the arena
        with self.assertRaises(ValueError):
            sim.set_goal(sim.environment.bounds[2] - 3, 0)   # touching the wall
        self.assertIsNone(sim.goal)

    def test_clear_goal(self):
        sim = Simulation()
        sim.set_goal(0, 100)
        sim.clear_goal()
        self.assertIsNone(sim.goal)


class ExplorationTests(unittest.TestCase):
    def test_explores_most_of_the_floor_without_collisions(self):
        """With its memory the robot should not keep driving the same loop."""
        for seed in (1, 2, 3):
            with self.subTest(seed=seed):
                sim = Simulation()
                sim.randomize_obstacles(12, seed=seed)
                sim.run_steps(4000)
                self.assertGreater(sim.coverage(), 0.6)
                self.assertEqual(sim.collisions, 0)

    def test_memory_explores_more_than_no_memory(self):
        def explored(use_memory):
            sim = Simulation()
            sim.randomize_obstacles(12, seed=4)
            if not use_memory:
                sim.controller.memory = None
            sim.run_steps(3000)
            return sim.coverage()
        self.assertGreater(explored(True), explored(False) + 0.1)


if __name__ == "__main__":
    unittest.main(verbosity=2)
