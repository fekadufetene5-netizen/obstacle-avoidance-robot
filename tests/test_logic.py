"""Unit tests for the simulation logic (no GUI needed).

Run from the project folder with:   python -m unittest discover -s tests -v
"""

import csv
import json
import math
import os
import sys
import tempfile
import unittest

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

import geometry, storage, validation          # noqa: E402
from config import MAX_OBSTACLE_SIZE, MIN_OBSTACLE_SIZE  # noqa: E402
from controller import (AVOIDING, FORWARD, REVERSING,  # noqa: E402
                                  AvoidanceController)
from environment import Environment                  # noqa: E402
from obstacle import CircleObstacle, Obstacle, RectObstacle  # noqa: E402
from robot import Robot, SensorReading               # noqa: E402
from simulation import Simulation                    # noqa: E402



class GeometryTests(unittest.TestCase):
    def test_heading_vector_cardinal_directions(self):
        for angle, expected in ((0, (1, 0)), (90, (0, 1)), (180, (-1, 0)), (270, (0, -1))):
            dx, dy = geometry.heading_vector(angle)
            self.assertAlmostEqual(dx, expected[0])
            self.assertAlmostEqual(dy, expected[1])

    def test_normalize_angle_wraps(self):
        self.assertEqual(geometry.normalize_angle(190), -170)
        self.assertEqual(geometry.normalize_angle(-190), 170)
        self.assertEqual(geometry.normalize_angle(360), 0)

    def test_ray_hits_circle_in_front(self):
        distance = geometry.ray_circle_distance(0, 0, 0, 100, 0, 20, 500)
        self.assertAlmostEqual(distance, 80)

    def test_ray_misses_circle_beside_it(self):
        self.assertIsNone(geometry.ray_circle_distance(0, 0, 0, 100, 50, 20, 500))

    def test_ray_ignores_circle_behind(self):
        self.assertIsNone(geometry.ray_circle_distance(0, 0, 180, 100, 0, 20, 500))

    def test_ray_out_of_range_returns_none(self):
        self.assertIsNone(geometry.ray_circle_distance(0, 0, 0, 100, 0, 20, 50))

    def test_ray_starting_inside_circle_is_zero(self):
        self.assertEqual(geometry.ray_circle_distance(0, 0, 0, 5, 0, 20, 500), 0.0)

    def test_ray_hits_rectangle(self):
        distance = geometry.ray_rect_distance(0, 0, 0, 50, -10, 90, 10, 500)
        self.assertAlmostEqual(distance, 50)

    def test_ray_parallel_to_rectangle_misses(self):
        self.assertIsNone(geometry.ray_rect_distance(0, 30, 0, 50, -10, 90, 10, 500))

    def test_ray_exit_distance_to_walls(self):
        self.assertAlmostEqual(geometry.ray_exit_distance(0, 0, 90, -100, -100, 100, 60), 60)
        self.assertAlmostEqual(geometry.ray_exit_distance(0, 0, 180, -100, -100, 100, 60), 100)

    def test_point_rect_distance(self):
        self.assertEqual(geometry.point_rect_distance(0, 0, -5, -5, 5, 5), 0)
        self.assertAlmostEqual(geometry.point_rect_distance(8, 9, -5, -5, 5, 5), 5.0)


class ObstacleTests(unittest.TestCase):
    def test_polymorphic_bounding_boxes(self):
        circle = CircleObstacle(10, 20, 15)
        rect = RectObstacle(0, 0, 40, 20)
        self.assertEqual(circle.bounding_box(), (-5, 5, 25, 35))
        self.assertEqual(rect.bounding_box(), (-20, -10, 20, 10))
        self.assertTrue(all(isinstance(o, Obstacle) for o in (circle, rect)))

    def test_base_class_cannot_be_instantiated(self):
        with self.assertRaises(TypeError):
            Obstacle()

    def test_size_limits_are_enforced(self):
        with self.assertRaises(ValueError):
            CircleObstacle(0, 0, MIN_OBSTACLE_SIZE - 1)
        with self.assertRaises(ValueError):
            CircleObstacle(0, 0, MAX_OBSTACLE_SIZE + 1)
        with self.assertRaises(ValueError):
            RectObstacle(0, 0, 5, 30)

    def test_collision_with_circle_robot(self):
        circle = CircleObstacle(0, 0, 20)
        self.assertTrue(circle.collides_with_circle(30, 0, 14))
        self.assertFalse(circle.collides_with_circle(40, 0, 14))
        rect = RectObstacle(0, 0, 40, 40)
        self.assertTrue(rect.collides_with_circle(30, 0, 14))
        self.assertFalse(rect.collides_with_circle(40, 0, 14))

    def test_dict_round_trip(self):
        for original in (CircleObstacle(5, -6, 20), RectObstacle(1, 2, 30, 40)):
            clone = Obstacle.from_dict(original.to_dict())
            self.assertEqual(type(clone), type(original))
            self.assertEqual(clone.to_dict(), original.to_dict())

    def test_from_dict_rejects_bad_data(self):
        bad = [
            "not a dict",
            {"type": "triangle"},
            {"type": "circle", "x": 0, "y": 0},                    # missing radius
            {"type": "circle", "x": "a", "y": 0, "radius": 10},    # text instead of number
            {"type": "circle", "x": True, "y": 0, "radius": 10},   # bool is not a number
            {"type": "circle", "x": float("nan"), "y": 0, "radius": 10},
        ]
        for data in bad:
            with self.subTest(data=data), self.assertRaises(ValueError):
                Obstacle.from_dict(data)


class EnvironmentTests(unittest.TestCase):
    def setUp(self):
        self.env = Environment(400, 300)

    def test_wall_distance(self):
        self.assertAlmostEqual(self.env.cast_ray(0, 0, 90, 1000), 150)
        self.assertAlmostEqual(self.env.cast_ray(0, 0, 0, 1000), 200)

    def test_max_range_limits_ray(self):
        self.assertAlmostEqual(self.env.cast_ray(0, 0, 0, 80), 80)

    def test_margin_shrinks_free_distance(self):
        self.assertAlmostEqual(self.env.cast_ray(0, 0, 0, 1000, margin=14), 186)

    def test_obstacle_closer_than_wall(self):
        self.env.add_obstacle(CircleObstacle(100, 0, 20))
        self.assertAlmostEqual(self.env.cast_ray(0, 0, 0, 1000), 80)

    def test_add_obstacle_outside_arena_rejected(self):
        with self.assertRaises(ValueError):
            self.env.add_obstacle(CircleObstacle(195, 0, 20))
        with self.assertRaises(TypeError):
            self.env.add_obstacle("circle")

    def test_is_colliding_with_wall_and_obstacle(self):
        self.assertTrue(self.env.is_colliding(190, 0, 14))
        self.assertFalse(self.env.is_colliding(0, 0, 14))
        self.env.add_obstacle(RectObstacle(0, 0, 40, 40))
        self.assertTrue(self.env.is_colliding(30, 0, 14))

    def test_random_layout_respects_count_and_start_zone(self):
        import random
        placed = self.env.generate_random(8, random.Random(1), keep_clear=(0, 0, 50))
        self.assertEqual(placed, len(self.env.obstacles))
        self.assertLessEqual(placed, 8)
        for obstacle in self.env.obstacles:
            self.assertFalse(obstacle.collides_with_circle(0, 0, 50))

    def test_random_layout_rejects_bad_count(self):
        with self.assertRaises(ValueError):
            self.env.generate_random(-1)
        with self.assertRaises(ValueError):
            self.env.generate_random(10_000)

    def test_invalid_arena_size(self):
        with self.assertRaises(ValueError):
            Environment(0, 100)


class RobotTests(unittest.TestCase):
    def test_turn_and_move(self):
        env = Environment(400, 400)
        robot = Robot(0, 0, 0)
        self.assertTrue(robot.try_move(10, env))
        self.assertAlmostEqual(robot.x, 10)
        robot.turn(90)
        self.assertAlmostEqual(robot.heading, 90)
        robot.try_move(10, env)
        self.assertAlmostEqual(robot.y, 10)
        self.assertAlmostEqual(robot.distance_travelled, 20)

    def test_move_blocked_by_obstacle(self):
        env = Environment(400, 400)
        env.add_obstacle(CircleObstacle(50, 0, 20))
        robot = Robot(0, 0, 0)
        while robot.try_move(5, env):
            pass
        self.assertLess(robot.x, 50 - 20)         # stopped before the obstacle
        self.assertTrue(math.isclose(robot.y, 0))

    def test_sensors_see_obstacle_ahead(self):
        env = Environment(600, 600)
        env.add_obstacle(RectObstacle(0, 100, 40, 40))
        robot = Robot(0, 0, 90)
        reading = robot.read_sensors(env)
        self.assertAlmostEqual(reading.front, 100 - 20 - robot.radius)
        self.assertGreater(reading.left, reading.front)


class ControllerTests(unittest.TestCase):
    def test_drives_forward_when_clear(self):
        action = AvoidanceController(3).decide(SensorReading.from_three(150, 150, 150))
        self.assertEqual(action.state, FORWARD)
        self.assertEqual(action.move, 3)
        self.assertEqual(action.turn, 0)

    def test_turns_toward_freer_side(self):
        left_free = AvoidanceController().decide(SensorReading.from_three(120, 10, 30))
        self.assertEqual(left_free.state, AVOIDING)
        self.assertGreater(left_free.turn, 0)
        right_free = AvoidanceController().decide(SensorReading.from_three(30, 10, 120))
        self.assertLess(right_free.turn, 0)

    def test_resumes_when_front_is_clear(self):
        controller = AvoidanceController()
        controller.decide(SensorReading.from_three(100, 10, 50))
        action = controller.decide(SensorReading.from_three(100, 100, 50))
        self.assertEqual(action.state, FORWARD)

    def test_reverses_after_being_blocked(self):
        controller = AvoidanceController()
        action = controller.decide(SensorReading.from_three(100, 100, 100), blocked=True)
        self.assertEqual(action.state, REVERSING)
        self.assertLess(action.move, 0)

    def test_blocked_while_reversing_stops_the_reverse(self):
        controller = AvoidanceController()
        controller.decide(SensorReading.from_three(100, 100, 100), blocked=True)     # start reversing
        controller.decide(SensorReading.from_three(100, 100, 100))                   # one step back
        action = controller.decide(SensorReading.from_three(100, 100, 100), blocked=True)
        self.assertEqual(action.state, AVOIDING)                          # gave up reversing
        self.assertEqual(action.move, 0)

    def test_enclosed_cell_gives_few_blocked_moves(self):
        sim = Simulation()
        sim.environment.set_obstacles([
            RectObstacle(-52, 0, 14, 104), RectObstacle(52, 0, 14, 104),
            RectObstacle(0, 52, 104, 14), RectObstacle(0, -52, 104, 14)])
        sim.set_start_pose(0, 0, 90)
        sim.run_steps(1500)
        self.assertLess(sim.collisions, 40)                               # was 220 before the fix
        self.assertFalse(sim.environment.is_colliding(sim.robot.x, sim.robot.y, sim.robot.radius))

    def test_reverse_then_retry_other_direction(self):
        controller = AvoidanceController()
        controller.decide(SensorReading.from_three(100, 10, 50))          # starts turning left
        first_direction = controller.turn_direction
        controller.decide(SensorReading.from_three(100, 10, 50), blocked=True)
        actions = [controller.decide(SensorReading.from_three(100, 10, 50)) for _ in range(20)]
        self.assertTrue(any(a.state == REVERSING for a in actions))
        self.assertEqual(controller.turn_direction, -first_direction)

    def test_speed_validation(self):
        with self.assertRaises(ValueError):
            AvoidanceController(0)
        controller = AvoidanceController()
        with self.assertRaises(ValueError):
            controller.speed = -2

    def test_stuck_in_full_circle_triggers_reverse(self):
        controller = AvoidanceController()
        walled_in = SensorReading.from_three(10, 10, 10)
        states = [controller.decide(walled_in).state for _ in range(120)]
        self.assertIn(REVERSING, states)


class SimulationTests(unittest.TestCase):
    def test_empty_arena_no_collisions(self):
        sim = Simulation()
        sim.run_steps(2000)
        self.assertEqual(sim.collisions, 0)
        self.assertGreater(sim.statistics().distance, 500)

    def test_many_random_layouts_have_no_collisions(self):
        """The robot must avoid every obstacle in 12 different random maps."""
        for seed in range(12):
            with self.subTest(seed=seed):
                sim = Simulation()
                sim.randomize_obstacles(15, seed=seed)
                sim.run_steps(1000)
                self.assertEqual(sim.collisions, 0)
                robot = sim.robot
                self.assertFalse(sim.environment.is_colliding(robot.x, robot.y, robot.radius))

    def test_robot_stays_inside_arena(self):
        sim = Simulation()
        sim.randomize_obstacles(10, seed=5)
        xmin, ymin, xmax, ymax = sim.environment.bounds
        for _ in range(1500):
            sim.step()
            self.assertTrue(xmin <= sim.robot.x <= xmax and ymin <= sim.robot.y <= ymax)

    def test_reset_restores_start_state(self):
        sim = Simulation()
        sim.run_steps(100)
        sim.reset()
        self.assertEqual((sim.robot.x, sim.robot.y), (sim.start_pose[0], sim.start_pose[1]))
        self.assertEqual(sim.steps, 0)
        self.assertEqual(sim.log, [])

    def test_log_rows_match_columns(self):
        sim = Simulation()
        sim.run_steps(5)
        self.assertEqual(len(sim.log), 5)
        self.assertEqual(list(sim.log[0].keys()), storage.LOG_COLUMNS)

    def test_start_pose_must_be_free(self):
        sim = Simulation()
        with self.assertRaises(ValueError):
            sim.set_start_pose(10_000, 0, 0)

    def test_sensor_range_limits(self):
        sim = Simulation()
        with self.assertRaises(ValueError):
            sim.set_sensor_range(5)
        sim.set_sensor_range(200)
        self.assertEqual(sim.robot.sensor_range, 200)

    def test_cannot_place_obstacle_on_robot(self):
        sim = Simulation()
        self.assertFalse(sim.can_place_obstacle(CircleObstacle(sim.robot.x, sim.robot.y, 20)))
        self.assertTrue(sim.can_place_obstacle(CircleObstacle(0, 100, 20)))

    def test_negative_run_steps_rejected(self):
        with self.assertRaises(ValueError):
            Simulation().run_steps(-1)


class StorageTests(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.addCleanup(self.tmp.cleanup)

    def path(self, name):
        return os.path.join(self.tmp.name, name)

    def test_map_round_trip(self):
        obstacles = [CircleObstacle(10, 10, 20), RectObstacle(-50, 40, 30, 30)]
        storage.save_map(self.path("m.json"), obstacles, (1, 2, 90))
        loaded, start = storage.load_map(self.path("m.json"))
        self.assertEqual([o.to_dict() for o in loaded], [o.to_dict() for o in obstacles])
        self.assertEqual(start, (1.0, 2.0, 90.0))

    def test_missing_file(self):
        with self.assertRaises(storage.StorageError):
            storage.load_map(self.path("nothing.json"))

    def test_corrupt_json(self):
        with open(self.path("bad.json"), "w") as handle:
            handle.write("{ this is not json")
        with self.assertRaises(storage.StorageError):
            storage.load_map(self.path("bad.json"))

    def test_wrong_structure(self):
        for content in ('[]', '{"obstacles": 5}', '{"obstacles": [{"type": "x"}]}',
                        '{"obstacles": [], "start": [1, 2]}',
                        '{"obstacles": [], "start": "abc"}'):
            with self.subTest(content=content):
                with open(self.path("w.json"), "w") as handle:
                    handle.write(content)
                with self.assertRaises(storage.StorageError):
                    storage.load_map(self.path("w.json"))

    def test_save_to_unwritable_location(self):
        with self.assertRaises(storage.StorageError):
            storage.save_map(self.path("no_folder/x.json"), [])
        with self.assertRaises(storage.StorageError):
            storage.save_log(self.path("no_folder/x.csv"), [])

    def test_log_round_trip(self):
        sim = Simulation()
        sim.run_steps(10)
        storage.save_log(self.path("log.csv"), sim.log)
        rows = storage.load_log(self.path("log.csv"))
        self.assertEqual(len(rows), 10)
        self.assertEqual(rows[0]["step"], "1")
        with open(self.path("log.csv"), newline="") as handle:
            self.assertEqual(next(csv.reader(handle)), storage.LOG_COLUMNS)

    def test_wrong_csv_rejected(self):
        with open(self.path("other.csv"), "w") as handle:
            handle.write("a,b,c\n1,2,3\n")
        with self.assertRaises(storage.StorageError):
            storage.load_log(self.path("other.csv"))

    def test_saved_map_is_valid_json(self):
        storage.save_map(self.path("m.json"), [CircleObstacle(0, 0, 20)])
        with open(self.path("m.json")) as handle:
            data = json.load(handle)
        self.assertEqual(data["obstacles"][0]["type"], "circle")


class ValidationTests(unittest.TestCase):
    def test_parse_int_accepts_valid(self):
        self.assertEqual(validation.parse_int(" 25 ", "Size", 10, 70), 25)

    def test_parse_int_rejects_invalid(self):
        for text in ("", "   ", "abc", "12.5", "9", "71", "-5", "1e3"):
            with self.subTest(text=text), self.assertRaises(ValueError):
                validation.parse_int(text, "Size", 10, 70)

    def test_parse_float(self):
        self.assertEqual(validation.parse_float("2.5", "Speed", 1, 8), 2.5)
        for text in ("", "x", "nan", "inf", "0", "9"):
            with self.subTest(text=text), self.assertRaises(ValueError):
                validation.parse_float(text, "Speed", 1, 8)

    def test_parse_optional_int(self):
        self.assertIsNone(validation.parse_optional_int("", "Seed"))
        self.assertEqual(validation.parse_optional_int("7", "Seed"), 7)
        with self.assertRaises(ValueError):
            validation.parse_optional_int("q", "Seed")


if __name__ == "__main__":
    unittest.main(verbosity=2)
