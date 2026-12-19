"""GUI tests: drive the real Tkinter/Turtle window through its public methods.

They need a display. On a machine without one run them under Xvfb:
    xvfb-run -a python -m unittest discover -s tests -v
If no display is available the tests are skipped instead of failing.
"""

import os
import sys
import tempfile
import tkinter as tk
import unittest
from unittest import mock

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

import storage                    # noqa: E402
from gui import CLICK_ADD, CLICK_TARGET, RobotApp  # noqa: E402
from obstacle import CircleObstacle    # noqa: E402


def display_available():
    try:
        root = tk.Tk()
        root.destroy()
        return True
    except tk.TclError:
        return False


@unittest.skipUnless(display_available(), "no display available for Tkinter")
class GuiTests(unittest.TestCase):
    def setUp(self):
        self.root = tk.Tk()
        self.app = RobotApp(self.root)
        patcher = mock.patch("gui.messagebox.showerror")
        self.showerror = patcher.start()
        self.addCleanup(patcher.stop)
        self.tmp = tempfile.TemporaryDirectory()
        self.addCleanup(self.tmp.cleanup)

    def tearDown(self):
        try:
            self.app.close()
        except tk.TclError:
            pass

    def path(self, name):
        return os.path.join(self.tmp.name, name)

    # ------------------------------------------------------- obstacle input
    def test_start_up_creates_random_obstacles(self):
        self.assertGreater(len(self.app.sim.environment.obstacles), 0)

    def test_add_valid_obstacle(self):
        self.app.sim.environment.clear_obstacles()
        self.app.var_size.set("30")
        self.assertTrue(self.app.add_obstacle_at(100, 100))
        self.assertEqual(len(self.app.sim.environment.obstacles), 1)

    def test_invalid_sizes_are_rejected_with_message(self):
        self.app.sim.environment.clear_obstacles()
        for text in ("", "abc", "5", "500", "-3", "2.5"):
            with self.subTest(size=text):
                self.app.var_size.set(text)
                self.assertFalse(self.app.add_obstacle_at(100, 100))
                self.assertIn("Cannot add obstacle", self.app.var_status.get())
        self.assertEqual(len(self.app.sim.environment.obstacles), 0)

    def test_cannot_add_obstacle_on_robot_or_outside_arena(self):
        self.app.var_size.set("20")
        robot = self.app.sim.robot
        self.assertFalse(self.app.add_obstacle_at(robot.x, robot.y))
        self.assertFalse(self.app.add_obstacle_at(5000, 5000))

    def test_remove_obstacle_by_right_click(self):
        self.app.sim.environment.set_obstacles([CircleObstacle(100, 100, 20)])
        self.assertTrue(self.app.remove_obstacle_at(100, 100))
        self.assertFalse(self.app.remove_obstacle_at(100, 100))      # nothing left

    def test_randomize_validates_count(self):
        for text in ("", "x", "-1", "999"):
            with self.subTest(count=text):
                self.app.var_count.set(text)
                self.assertFalse(self.app.randomize_obstacles())
        self.app.var_count.set("5")
        self.assertTrue(self.app.randomize_obstacles())
        self.assertLessEqual(len(self.app.sim.environment.obstacles), 5)

    def test_clear_obstacles(self):
        self.app.clear_obstacles()
        self.assertEqual(self.app.sim.environment.obstacles, [])

    # ------------------------------------------------------------ simulation
    def test_start_runs_and_pause_stops(self):
        self.app.toggle_run()
        self.assertTrue(self.app.running)
        for _ in range(30):                 # let the Tk event loop run the ticks
            self.root.update()
            self.root.after(5)
        self.assertGreater(self.app.sim.steps, 0)
        self.app.toggle_run()
        self.assertFalse(self.app.running)
        steps = self.app.sim.steps
        self.root.update()
        self.assertEqual(self.app.sim.steps, steps)

    def test_single_step_and_reset(self):
        self.app.single_step()
        self.app.single_step()
        self.assertEqual(self.app.sim.steps, 2)
        self.app.reset()
        self.assertEqual(self.app.sim.steps, 0)
        self.assertEqual(self.app.var_stats["steps"].get(), "0")

    def test_step_button_ignored_while_running(self):
        self.app.toggle_run()
        self.app.single_step()
        self.assertEqual(self.app.sim.steps, 0)
        self.app.pause()

    def test_settings_sliders_change_simulation(self):
        self.app.var_speed.set(6.0)
        self.app.var_range.set(200)
        self.app._apply_settings()
        self.assertEqual(self.app.sim.controller.speed, 6.0)
        self.assertEqual(self.app.sim.robot.sensor_range, 200)

    # ----------------------------------------------------------------- files
    def test_save_and_load_map(self):
        self.app.sim.environment.set_obstacles([CircleObstacle(50, 50, 20)])
        self.assertTrue(self.app.save_map(self.path("map.json")))
        self.app.clear_obstacles()
        self.assertTrue(self.app.load_map(self.path("map.json")))
        self.assertEqual(len(self.app.sim.environment.obstacles), 1)

    def test_load_missing_and_corrupt_map_shows_error_and_keeps_old_map(self):
        before = len(self.app.sim.environment.obstacles)
        self.assertFalse(self.app.load_map(self.path("missing.json")))
        with open(self.path("bad.json"), "w") as handle:
            handle.write("{{{ broken")
        self.assertFalse(self.app.load_map(self.path("bad.json")))
        self.assertEqual(self.showerror.call_count, 2)
        self.assertEqual(len(self.app.sim.environment.obstacles), before)

    def test_load_map_with_obstacle_outside_arena_keeps_old_map(self):
        storage.save_map(self.path("out.json"), [CircleObstacle(5000, 0, 20)])
        before = [o.to_dict() for o in self.app.sim.environment.obstacles]
        self.assertFalse(self.app.load_map(self.path("out.json")))
        self.assertEqual([o.to_dict() for o in self.app.sim.environment.obstacles], before)

    def test_load_map_with_obstacle_on_start_position_keeps_old_map(self):
        x, y, _ = self.app.sim.start_pose
        storage.save_map(self.path("blocked.json"), [CircleObstacle(x, y, 30)])
        before = [o.to_dict() for o in self.app.sim.environment.obstacles]
        self.assertFalse(self.app.load_map(self.path("blocked.json")))
        self.assertEqual([o.to_dict() for o in self.app.sim.environment.obstacles], before)
        self.assertEqual(self.app.sim.start_pose[:2], (x, y))

    def test_export_log(self):
        self.assertFalse(self.app.export_log(self.path("empty.csv")))   # nothing yet
        for _ in range(20):
            self.app.single_step()
        self.assertTrue(self.app.export_log(self.path("log.csv")))
        self.assertEqual(len(storage.load_log(self.path("log.csv"))), 20)

    def test_export_log_to_bad_folder_shows_error(self):
        self.app.single_step()
        self.assertFalse(self.app.export_log(self.path("nope/log.csv")))
        self.showerror.assert_called_once()

    # ---------------------------------------------------------------- target
    def test_click_mode_sets_a_target_instead_of_an_obstacle(self):
        self.app.sim.environment.clear_obstacles()
        self.app.var_click.set(CLICK_TARGET)
        self.app._on_left_click(120, 90)
        self.assertEqual(self.app.sim.goal, (120.0, 90.0))
        self.assertEqual(len(self.app.sim.environment.obstacles), 0)
        self.app.var_click.set(CLICK_ADD)
        self.app._on_left_click(-120, 90)
        self.assertEqual(len(self.app.sim.environment.obstacles), 1)

    def test_invalid_target_shows_a_warning(self):
        self.app.sim.environment.set_obstacles([CircleObstacle(100, 100, 30)])
        self.assertFalse(self.app.set_target_at(100, 100))
        self.assertIn("Cannot set target", self.app.var_status.get())
        self.assertFalse(self.app.set_target_at(9999, 9999))
        self.assertIsNone(self.app.sim.goal)

    def test_right_click_on_the_flag_removes_the_target(self):
        self.app.sim.environment.clear_obstacles()
        self.app.set_target_at(100, 100)
        self.app._on_right_click(102, 98)
        self.assertIsNone(self.app.sim.goal)

    def test_obstacle_cannot_cover_the_target(self):
        self.app.sim.environment.clear_obstacles()
        self.app.var_size.set("30")
        self.app.set_target_at(100, 100)
        self.assertFalse(self.app.add_obstacle_at(100, 100))
        self.assertIn("target", self.app.var_status.get())

    def test_target_is_dropped_when_new_obstacles_cover_it(self):
        self.app.sim.environment.clear_obstacles()
        self.app.set_target_at(100, 100)
        self.app.sim.environment.add_obstacle(CircleObstacle(100, 100, 30))
        self.app._drop_target_if_blocked()
        self.assertIsNone(self.app.sim.goal)

    def test_reaching_the_target_updates_statistics_and_status(self):
        self.app.sim.environment.clear_obstacles()
        self.app.sim.reset()
        self.app.set_target_at(0, -110)
        for _ in range(400):
            self.app.single_step()
            if self.app.sim.goal is None:
                break
        self.assertEqual(self.app.var_stats["targets"].get(), "1")
        self.assertIn("Target reached", self.app.var_status.get())

    # ---------------------------------------------------------------- drawing
    def test_robot_drawing_works_for_every_state_and_walk_phase(self):
        reading = self.app.sim.robot.read_sensors(self.app.sim.environment)
        for state in ("FORWARD", "AVOIDING", "REVERSING"):
            for phase in (0.0, 1.0, 2.5, -3.0):
                self.app._walk_phase = phase
                self.app._draw_robot(reading, state)
        self.app.var_show_rays.set(False)
        self.app._draw_robot(reading, "FORWARD")          # without scanner outline

    def test_arms_and_legs_animate_while_walking(self):
        self.app.single_step()
        before = self.app._walk_phase
        for _ in range(5):
            self.app.single_step()
        self.assertNotEqual(self.app._walk_phase, before)

    def test_coverage_statistic_is_shown_as_percent(self):
        for _ in range(30):
            self.app.single_step()
        self.assertTrue(self.app.var_stats["coverage"].get().endswith("%"))

    def test_close_while_running_is_clean(self):
        self.app.toggle_run()
        self.app.close()
        self.assertFalse(self.app.running)


if __name__ == "__main__":
    unittest.main(verbosity=2)
