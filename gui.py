"""Graphical user interface: Tkinter control panel + Turtle drawing area.

Layout
------
    +--------------------------------+-----------------------+
    |                                |  Simulation controls  |
    |      Turtle arena (canvas)     |  Settings (sliders)   |
    |                                |  Obstacles            |
    |                                |  Files                |
    +--------------------------------+  Live sensor readings |
    |  Status bar                    |  Statistics + event log|
    +--------------------------------+-----------------------+

Mouse: left click adds an obstacle (or sets the target - see the click mode box),
right click removes the obstacle or the target under the pointer.
Keyboard: <space> start / pause, <s> single step, <r> reset.
"""

import math
import os
import turtle
import tkinter as tk
from tkinter import filedialog, messagebox, ttk

import config, storage, validation
from controller import AVOIDING, FORWARD, REVERSING
from obstacle import CircleObstacle, RectObstacle
from simulation import Simulation

STATE_COLORS = {
    FORWARD: config.COLOR_ROBOT_FORWARD,
    AVOIDING: config.COLOR_ROBOT_AVOID,
    REVERSING: config.COLOR_ROBOT_REVERSE,
}
CLICK_ADD = "Click: add obstacle"
CLICK_TARGET = "Click: set target"
LIMB_COLOR = "#2c3e50"
MAPS_FOLDER = os.path.join(config.BASE_DIR, "maps")
LOGS_FOLDER = os.path.join(config.BASE_DIR, "logs")


class RobotApp:
    """Main application window."""

    def __init__(self, root, simulation=None):
        self.root = root
        self.sim = simulation or Simulation()
        self.running = False
        self._after_id = None
        self._trail_points = 0
        self._last_logged_state = None
        self._walk_phase = 0.0              # drives the arm / leg swing animation

        root.title("Intelligent Obstacle Avoidance Robot - Simulation")
        root.configure(bg=config.COLOR_BACKGROUND)
        root.resizable(False, False)

        self._build_variables()
        self._build_layout()
        self._build_turtles()
        self._bind_events()

        self.randomize_obstacles()
        self._draw_all()
        self.set_status("Ready. Press Start to run the robot, or click the arena to add obstacles.")

    # ============================================================ building
    def _build_variables(self):
        self.var_speed = tk.DoubleVar(value=config.DEFAULT_CRUISE_SPEED)
        self.var_range = tk.DoubleVar(value=config.DEFAULT_SENSOR_RANGE)
        self.var_shape = tk.StringVar(value="circle")
        self.var_size = tk.StringVar(value="24")
        self.var_count = tk.StringVar(value="10")
        self.var_click = tk.StringVar(value=CLICK_ADD)
        self.var_show_rays = tk.BooleanVar(value=True)
        self.var_show_trail = tk.BooleanVar(value=True)
        self.var_status = tk.StringVar()
        self.var_state = tk.StringVar(value=FORWARD)
        self.var_stats = {name: tk.StringVar(value="0") for name in
                          ("steps", "time", "distance", "collisions", "avoidances",
                           "coverage", "targets")}
        self.var_sensor = {name: tk.StringVar(value="-") for name in ("left", "front", "right")}
        self.sensor_bars = {}

    def _build_layout(self):
        outer = ttk.Frame(self.root, padding=8)
        outer.grid(row=0, column=0)

        # ---- left: arena + status bar
        left = ttk.Frame(outer)
        left.grid(row=0, column=0, sticky="n")
        self.canvas = tk.Canvas(
            left, width=config.CANVAS_WIDTH, height=config.CANVAS_HEIGHT,
            bg=config.COLOR_BACKGROUND, highlightthickness=1,
            highlightbackground=config.COLOR_ARENA_BORDER,
        )
        self.canvas.grid(row=0, column=0)
        ttk.Label(left, textvariable=self.var_status, anchor="w", wraplength=config.CANVAS_WIDTH,
                  relief="sunken", padding=4).grid(row=1, column=0, sticky="ew", pady=(6, 0))
        log_frame = ttk.LabelFrame(left, text="Event log (controller state changes)", padding=4)
        log_frame.grid(row=2, column=0, sticky="ew", pady=(6, 0))
        log_frame.columnconfigure(0, weight=1)
        self.event_log = tk.Text(log_frame, height=4, width=40, state="disabled", wrap="none",
                                 font=("TkFixedFont", 9), bg="#fdfefe")
        scrollbar = ttk.Scrollbar(log_frame, orient="vertical", command=self.event_log.yview)
        self.event_log.configure(yscrollcommand=scrollbar.set)
        self.event_log.grid(row=0, column=0, sticky="ew")
        scrollbar.grid(row=0, column=1, sticky="ns")

        # ---- right: control panel
        right = ttk.Frame(outer, padding=(10, 0, 0, 0))
        right.grid(row=0, column=1, sticky="n")
        self._build_controls(right)
        self._build_settings(right)
        self._build_obstacle_panel(right)
        self._build_file_panel(right)
        self._build_readout(right)

    def _build_controls(self, parent):
        frame = ttk.LabelFrame(parent, text="Simulation", padding=6)
        frame.grid(row=0, column=0, sticky="ew", pady=(0, 6))
        self.btn_start = ttk.Button(frame, text="Start", width=9, command=self.toggle_run)
        self.btn_start.grid(row=0, column=0, padx=2)
        ttk.Button(frame, text="Step", width=9, command=self.single_step).grid(row=0, column=1, padx=2)
        ttk.Button(frame, text="Reset", width=9, command=self.reset).grid(row=0, column=2, padx=2)
        ttk.Label(frame, text="State:").grid(row=1, column=0, sticky="e", pady=(6, 0))
        self.lbl_state = tk.Label(frame, textvariable=self.var_state, width=12, fg="white",
                                  bg=STATE_COLORS[FORWARD], font=("TkDefaultFont", 10, "bold"))
        self.lbl_state.grid(row=1, column=1, columnspan=2, sticky="w", pady=(6, 0), padx=2)

    def _build_settings(self, parent):
        frame = ttk.LabelFrame(parent, text="Robot settings", padding=6)
        frame.grid(row=1, column=0, sticky="ew", pady=(0, 6))
        frame.columnconfigure(1, weight=1)
        ttk.Label(frame, text="Speed").grid(row=0, column=0, sticky="w")
        ttk.Scale(frame, from_=1, to=8, variable=self.var_speed, length=150,
                  command=lambda _v: self._apply_settings()).grid(row=0, column=1, padx=4)
        self.lbl_speed = ttk.Label(frame, width=9)
        self.lbl_speed.grid(row=0, column=2)
        ttk.Label(frame, text="Sensor range").grid(row=1, column=0, sticky="w")
        ttk.Scale(frame, from_=config.MIN_SENSOR_RANGE, to=config.MAX_SENSOR_RANGE,
                  variable=self.var_range, length=150,
                  command=lambda _v: self._apply_settings()).grid(row=1, column=1, padx=4)
        self.lbl_range = ttk.Label(frame, width=9)
        self.lbl_range.grid(row=1, column=2)
        ttk.Checkbutton(frame, text="Show scanner and rays", variable=self.var_show_rays,
                        command=self._draw_rays_now).grid(row=2, column=0, columnspan=2, sticky="w")
        ttk.Checkbutton(frame, text="Show trail", variable=self.var_show_trail,
                        command=self._toggle_trail).grid(row=3, column=0, columnspan=2, sticky="w")
        self._apply_settings()

    def _build_obstacle_panel(self, parent):
        frame = ttk.LabelFrame(parent, text="Obstacles", padding=6)
        frame.grid(row=2, column=0, sticky="ew", pady=(0, 6))
        ttk.Label(frame, text="Shape").grid(row=0, column=0, sticky="w")
        ttk.Combobox(frame, textvariable=self.var_shape, values=("circle", "rect"),
                     state="readonly", width=8).grid(row=0, column=1, padx=4, pady=1)
        ttk.Label(frame, text="Size (10-70)").grid(row=0, column=2, sticky="e")
        ttk.Entry(frame, textvariable=self.var_size, width=5).grid(row=0, column=3, padx=4)
        ttk.Label(frame, text="Random count").grid(row=1, column=0, sticky="w")
        ttk.Entry(frame, textvariable=self.var_count, width=5).grid(row=1, column=1, padx=4, pady=1, sticky="w")
        ttk.Button(frame, text="Randomize", command=self.randomize_obstacles).grid(row=1, column=2, columnspan=2, sticky="ew")
        ttk.Button(frame, text="Clear all", command=self.clear_obstacles).grid(row=2, column=2, columnspan=2, sticky="ew", pady=(2, 0))
        ttk.Combobox(frame, textvariable=self.var_click, values=(CLICK_ADD, CLICK_TARGET),
                     state="readonly", width=17).grid(row=2, column=0, columnspan=2, sticky="w",
                                                      pady=(2, 0))

    def _build_file_panel(self, parent):
        frame = ttk.LabelFrame(parent, text="Files", padding=6)
        frame.grid(row=3, column=0, sticky="ew", pady=(0, 6))
        for column, (text, command) in enumerate((("Save map", self.save_map),
                                                   ("Load map", self.load_map),
                                                   ("Export log", self.export_log))):
            ttk.Button(frame, text=text, width=10, command=command).grid(row=0, column=column, padx=2)

    def _build_readout(self, parent):
        frame = ttk.LabelFrame(parent, text="Live data", padding=6)
        frame.grid(row=4, column=0, sticky="ew")
        frame.columnconfigure(1, weight=1)
        for row, name in enumerate(("left", "front", "right")):
            ttk.Label(frame, text=f"{name.title()} sensor").grid(row=row, column=0, sticky="w")
            bar = ttk.Progressbar(frame, maximum=config.MAX_SENSOR_RANGE, length=110)
            bar.grid(row=row, column=1, padx=4, pady=1)
            self.sensor_bars[name] = bar
            ttk.Label(frame, textvariable=self.var_sensor[name], width=7).grid(row=row, column=2)
        pairs = (("steps", "Steps"), ("time", "Time (s)"),
                 ("distance", "Distance"), ("collisions", "Collisions"),
                 ("avoidances", "Avoidances"), ("coverage", "Explored"),
                 ("targets", "Targets hit"))
        stats = ttk.Frame(frame)
        stats.grid(row=3, column=0, columnspan=3, sticky="ew", pady=(4, 0))
        for index, (key, text) in enumerate(pairs):
            row, column = divmod(index, 2)
            ttk.Label(stats, text=text).grid(row=row, column=column * 2, sticky="w",
                                             padx=(0 if column == 0 else 14, 4))
            ttk.Label(stats, textvariable=self.var_stats[key], width=6,
                      anchor="e").grid(row=row, column=column * 2 + 1, sticky="e")

    def _build_turtles(self):
        """Create the Turtle screen inside the Tkinter canvas and the pens."""
        self.screen = turtle.TurtleScreen(self.canvas)
        self.screen.bgcolor(config.COLOR_BACKGROUND)
        self.screen.tracer(0)               # we call screen.update() ourselves

        def make_pen():
            pen = turtle.RawTurtle(self.screen)
            pen.hideturtle()
            pen.speed(0)
            pen.penup()
            return pen

        self.pen_arena = make_pen()
        self.pen_obstacles = make_pen()
        self.pen_trail = make_pen()
        self.pen_target = make_pen()
        self.pen_rays = make_pen()
        self.pen_robot = make_pen()         # redraws the walking robot every frame

    def _bind_events(self):
        self.screen.onclick(self._on_left_click, btn=1)
        self.screen.onclick(self._on_right_click, btn=3)
        self.screen.onclick(self._on_right_click, btn=2)    # macOS right button
        self.root.bind("<space>", lambda _e: self.toggle_run())
        self.root.bind("<s>", lambda _e: self.single_step())
        self.root.bind("<r>", lambda _e: self.reset())
        self.root.protocol("WM_DELETE_WINDOW", self.close)

    # ============================================================= drawing
    def _draw_all(self):
        self._draw_arena()
        self._draw_obstacles()
        self._draw_target()
        self._reset_trail()
        self._draw_robot()
        self._update_readout(self.sim.robot.read_sensors(self.sim.environment))
        self.screen.update()

    def _draw_arena(self):
        pen = self.pen_arena
        pen.clear()
        xmin, ymin, xmax, ymax = self.sim.environment.bounds
        pen.color(config.COLOR_ARENA_BORDER)
        pen.pensize(4)
        pen.goto(xmin, ymin)
        pen.pendown()
        for corner in ((xmax, ymin), (xmax, ymax), (xmin, ymax), (xmin, ymin)):
            pen.goto(*corner)
        pen.penup()

    def _draw_obstacles(self):
        pen = self.pen_obstacles
        pen.clear()
        pen.color(config.COLOR_OBSTACLE_EDGE, config.COLOR_OBSTACLE)
        pen.pensize(2)
        for obstacle in self.sim.environment.obstacles:
            if isinstance(obstacle, CircleObstacle):
                pen.goto(obstacle.x, obstacle.y - obstacle.radius)
                pen.setheading(0)
                pen.pendown()
                pen.begin_fill()
                pen.circle(obstacle.radius)
                pen.end_fill()
                pen.penup()
            elif isinstance(obstacle, RectObstacle):
                xmin, ymin, xmax, ymax = obstacle.bounding_box()
                pen.goto(xmin, ymin)
                pen.pendown()
                pen.begin_fill()
                for corner in ((xmax, ymin), (xmax, ymax), (xmin, ymax), (xmin, ymin)):
                    pen.goto(*corner)
                pen.end_fill()
                pen.penup()

    def _reset_trail(self):
        self.pen_trail.clear()
        self.pen_trail.penup()
        self.pen_trail.color(config.COLOR_TRAIL)
        self.pen_trail.pensize(2)
        self.pen_trail.goto(self.sim.robot.x, self.sim.robot.y)
        if self.var_show_trail.get():
            self.pen_trail.pendown()
        self._trail_points = 0

    def _draw_robot(self, reading=None, state=FORWARD):
        """Draw the robot as a small walking humanoid seen from above.

        The coordinates below are *local*: x points where the robot faces and
        y to its left. ``world`` rotates them by the heading and moves them to
        the robot's position. Arms and legs swing with ``self._walk_phase``.
        """
        robot = self.sim.robot
        body_color = STATE_COLORS.get(state, config.COLOR_ROBOT_FORWARD)
        pen = self.pen_robot
        self._draw_rays(reading)            # drawn first so the robot stays on top of the rays
        pen.clear()
        heading = math.radians(robot.heading)
        cos_h, sin_h = math.cos(heading), math.sin(heading)
        scale = robot.radius / 14.0         # the drawing below was designed for radius 14

        def world(point):
            lx, ly = point[0] * scale, point[1] * scale
            return robot.x + lx * cos_h - ly * sin_h, robot.y + lx * sin_h + ly * cos_h

        def limb(start, end, width):
            pen.color(LIMB_COLOR)
            pen.pensize(width * scale)
            pen.goto(*world(start))
            pen.pendown()
            pen.goto(*world(end))
            pen.penup()

        def polygon(points, fill, outline="#1b2631"):
            pen.color(outline, fill)
            pen.pensize(1)
            pen.goto(*world(points[0]))
            pen.pendown()
            pen.begin_fill()
            for point in points[1:] + [points[0]]:
                pen.goto(*world(point))
            pen.end_fill()
            pen.penup()

        def disc(center, radius, fill):
            ring = [(center[0] + radius * math.cos(k * math.pi / 4),
                     center[1] + radius * math.sin(k * math.pi / 4)) for k in range(8)]
            polygon(ring, fill)

        swing = math.sin(self._walk_phase)
        # safety circle (the real collision size of the robot)
        pen.color("#c8d1d9")
        pen.pensize(1)
        pen.goto(robot.x + robot.radius, robot.y)
        pen.pendown()
        for k in range(1, 17):
            angle = k * math.pi / 8
            pen.goto(robot.x + robot.radius * math.cos(angle), robot.y + robot.radius * math.sin(angle))
        pen.penup()
        # legs (opposite phase), then arms, then torso, head and face on top
        limb((-1, 4.5), (-2 + 11 * swing, 4.5), 4.5)
        limb((-1, -4.5), (-2 - 11 * swing, -4.5), 4.5)
        disc((-2 + 11 * swing, 4.5), 2.6, "#566573")        # shoes
        disc((-2 - 11 * swing, -4.5), 2.6, "#566573")
        limb((2, 8), (2 - 6 * swing, 12.5), 3.5)
        limb((2, -8), (2 + 6 * swing, -12.5), 3.5)
        disc((2 - 6 * swing, 12.5), 2.0, "#d6eaf8")
        disc((2 + 6 * swing, -12.5), 2.0, "#d6eaf8")
        polygon([(-5, -8), (5, -8), (7, -5), (7, 5), (5, 8), (-5, 8), (-7, 5), (-7, -5)], body_color)
        disc((-1, 0), 2.2, "#fdfefe")                       # chest light
        disc((6.5, 0), 4.8, "#d6eaf8")                      # head
        disc((8.6, 2.1), 1.2, "#1b2631")                    # eyes
        disc((8.6, -2.1), 1.2, "#1b2631")

    def _draw_rays(self, reading):
        pen = self.pen_rays
        pen.clear()
        if not self.var_show_rays.get() or reading is None:
            return
        robot = self.sim.robot
        # outline of everything the scanner can see (the free fan in front of the robot)
        if reading.scan:
            pen.color("#7dcea0")
            pen.pensize(1)
            pen.goto(robot.x, robot.y)
            pen.pendown()
            for angle, distance in reading.scan[::2]:
                direction = math.radians(robot.heading + angle)
                reach = distance + robot.radius
                pen.goto(robot.x + reach * math.cos(direction), robot.y + reach * math.sin(direction))
            pen.goto(robot.x, robot.y)
            pen.penup()
        # the three main sensors as coloured rays
        pen.pensize(2)
        values = {"left": reading.left, "front": reading.front, "right": reading.right}
        for sensor in robot.sensors:
            length = values[sensor.name] + robot.radius
            if length >= robot.sensor_range:
                color = config.COLOR_RAY_FREE
            elif values[sensor.name] > config.CLEAR_DISTANCE * 0.6:
                color = config.COLOR_RAY_NEAR
            else:
                color = config.COLOR_RAY_DANGER
            pen.color(color)
            pen.goto(robot.x, robot.y)
            pen.setheading(sensor.absolute_angle(robot.heading))
            pen.pendown()
            pen.forward(length)
            pen.penup()

    def _draw_target(self):
        """Draw the flag that marks the target (nothing when there is none)."""
        pen = self.pen_target
        pen.clear()
        goal = self.sim.goal
        if goal is None:
            return
        gx, gy = goal
        pen.color(config.COLOR_TARGET)
        pen.pensize(2)
        pen.goto(gx + config.GOAL_RADIUS, gy)
        pen.pendown()
        for k in range(1, 25):
            angle = k * math.pi / 12
            pen.goto(gx + config.GOAL_RADIUS * math.cos(angle), gy + config.GOAL_RADIUS * math.sin(angle))
        pen.penup()
        pen.goto(gx, gy)
        pen.pendown()
        pen.goto(gx, gy + 24)
        pen.penup()
        pen.color(config.COLOR_TARGET, config.COLOR_TARGET)
        pen.goto(gx, gy + 24)
        pen.pendown()
        pen.begin_fill()
        pen.goto(gx + 15, gy + 19)
        pen.goto(gx, gy + 14)
        pen.goto(gx, gy + 24)
        pen.end_fill()
        pen.penup()

    def _draw_rays_now(self):
        reading = self.sim.robot.read_sensors(self.sim.environment)
        self._draw_rays(reading)
        self.screen.update()

    def _toggle_trail(self):
        if self.var_show_trail.get():
            self.pen_trail.pendown()
        else:
            self.pen_trail.penup()
            self.pen_trail.clear()
            self._trail_points = 0

    def _update_readout(self, reading, state=None):
        for name in ("left", "front", "right"):
            value = getattr(reading, name)
            self.var_sensor[name].set(f"{value:.0f}")
            self.sensor_bars[name]["value"] = value
        if state is not None:
            self.var_state.set(state)
            self.lbl_state.configure(bg=STATE_COLORS.get(state, config.COLOR_ROBOT_FORWARD))
        stats = self.sim.statistics()
        self.var_stats["steps"].set(str(stats.steps))
        self.var_stats["time"].set(f"{stats.time_s:.1f}")
        self.var_stats["distance"].set(f"{stats.distance:.0f}")
        self.var_stats["collisions"].set(str(stats.collisions))
        self.var_stats["avoidances"].set(str(stats.avoidances))
        self.var_stats["coverage"].set(f"{stats.coverage * 100:.0f}%")
        self.var_stats["targets"].set(str(stats.targets_reached))

    # =========================================================== main loop
    def toggle_run(self):
        """Start or pause the continuous simulation."""
        if self.running:
            self.pause()
        else:
            self.running = True
            self.btn_start.configure(text="Pause")
            self.set_status("Simulation running...")
            self._schedule_tick()

    def pause(self):
        self.running = False
        self.btn_start.configure(text="Start")
        if self._after_id is not None:
            self.root.after_cancel(self._after_id)
            self._after_id = None
        self.set_status("Paused.")

    def _schedule_tick(self):
        self._after_id = self.root.after(config.FRAME_DELAY_MS, self._tick)

    def _tick(self):
        self._after_id = None
        if not self.running:
            return
        self.single_step(from_loop=True)
        if self.running:
            self._schedule_tick()

    def single_step(self, from_loop=False):
        """Advance one step and redraw. Also bound to the Step button."""
        if self.running and not from_loop:
            return                                  # ignore Step while running
        try:
            result = self.sim.step()
        except Exception as error:                  # never let the GUI crash silently
            self.pause()
            messagebox.showerror("Simulation error", f"The simulation stopped:\n{error}")
            return
        robot = self.sim.robot
        self._walk_phase += result.action.move * 0.5 + abs(result.action.turn) * 0.05
        if self.var_show_trail.get():
            self.pen_trail.goto(robot.x, robot.y)
            self._trail_points += 1
            if self._trail_points > config.MAX_TRAIL_POINTS:
                self._reset_trail()                 # keeps memory use bounded
        self._draw_robot(result.reading, result.action.state)
        self._update_readout(result.reading, result.action.state)
        self._log_event(result)
        if result.target_reached:
            self._draw_target()
            self._append_event(f"#{self.sim.steps:<5} TARGET    reached")
            self.set_status(f"Target reached after {self.sim.steps} steps. "
                            "Choose 'Click: set target' and click the arena for a new one.")
        self.screen.update()

    def reset(self):
        """Stop, move the robot to its start pose and clear the trail."""
        if self.running:
            self.pause()
        self.sim.reset()
        self._walk_phase = 0.0
        self._last_logged_state = None
        self._clear_event_log()
        self._draw_all()
        self.var_state.set(FORWARD)
        self.lbl_state.configure(bg=STATE_COLORS[FORWARD])
        self.set_status("Robot reset to the start position.")

    # ========================================================== obstacles
    def _read_size(self):
        return validation.parse_int(self.var_size.get(), "Obstacle size",
                                    config.MIN_OBSTACLE_SIZE, config.MAX_OBSTACLE_SIZE)

    def _on_left_click(self, x, y):
        if self.var_click.get() == CLICK_TARGET:
            self.set_target_at(x, y)
        else:
            self.add_obstacle_at(x, y)

    def _on_right_click(self, x, y):
        goal = self.sim.goal
        if goal is not None and math.hypot(x - goal[0], y - goal[1]) <= config.GOAL_RADIUS + 4:
            self.clear_target()
        else:
            self.remove_obstacle_at(x, y)

    def set_target_at(self, x, y):
        """Place the target flag (the robot will drive there, avoiding obstacles)."""
        try:
            self.sim.set_goal(x, y)
        except ValueError as error:
            self.set_status(f"Cannot set target: {error}", error=True)
            return False
        self._draw_target()
        self.screen.update()
        self.set_status(f"Target set at ({x:.0f}, {y:.0f}). Press Start - the robot drives "
                        "there while avoiding obstacles.")
        return True

    def clear_target(self):
        """Remove the target; the robot goes back to exploring."""
        self.sim.clear_goal()
        self._draw_target()
        self.screen.update()
        self.set_status("Target removed - the robot explores freely again.")

    def _drop_target_if_blocked(self):
        """Forget the target if a new obstacle layout covers it."""
        goal = self.sim.goal
        if goal is not None and self.sim.environment.is_colliding(
                goal[0], goal[1], self.sim.robot.radius):
            self.sim.clear_goal()

    def add_obstacle_at(self, x, y):
        """Create an obstacle where the user clicked (with full validation)."""
        try:
            size = self._read_size()
            if self.var_shape.get() == "circle":
                obstacle = CircleObstacle(x, y, size)
            else:
                obstacle = RectObstacle(x, y, size * 1.6, size)
            if not self.sim.can_place_obstacle(obstacle):
                raise ValueError("an obstacle cannot be placed on top of the robot")
            goal = self.sim.goal
            if goal is not None and obstacle.collides_with_circle(
                    goal[0], goal[1], self.sim.robot.radius):
                raise ValueError("an obstacle cannot be placed on the target")
            self.sim.environment.add_obstacle(obstacle)
        except ValueError as error:
            self.set_status(f"Cannot add obstacle: {error}", error=True)
            return False
        self._draw_obstacles()
        self._draw_rays_now()
        self.set_status(f"Added {obstacle.kind} at ({x:.0f}, {y:.0f}). "
                        f"{len(self.sim.environment.obstacles)} obstacle(s) in the arena.")
        return True

    def remove_obstacle_at(self, x, y):
        """Remove the obstacle under the pointer (the topmost one)."""
        for obstacle in reversed(self.sim.environment.obstacles):
            if obstacle.contains_point(x, y):
                self.sim.environment.remove_obstacle(obstacle)
                self._draw_obstacles()
                self._draw_rays_now()
                self.set_status("Obstacle removed.")
                return True
        self.set_status("There is no obstacle at that position.", error=True)
        return False

    def randomize_obstacles(self):
        """Fill the arena with random obstacles (count read from the entry)."""
        try:
            count = validation.parse_int(self.var_count.get(), "Random count",
                                         0, config.MAX_OBSTACLE_COUNT)
        except ValueError as error:
            self.set_status(f"Cannot randomize: {error}", error=True)
            return False
        if self.running:
            self.pause()
        placed = self.sim.randomize_obstacles(count)
        self._drop_target_if_blocked()
        self._last_logged_state = None
        self._clear_event_log()
        self._draw_all()
        message = f"Created {placed} random obstacle(s)."
        if placed < count:
            message += f" Only {placed} of {count} fitted without blocking passages."
        self.set_status(message)
        return True

    def clear_obstacles(self):
        if self.running:
            self.pause()
        self.sim.environment.clear_obstacles()
        self.sim.reset()
        self._clear_event_log()
        self._draw_all()
        self.set_status("All obstacles removed.")

    # ============================================================== files
    def save_map(self, path=None):
        """Save obstacles to a JSON file (asks for a name if ``path`` is None)."""
        if path is None:
            path = filedialog.asksaveasfilename(
                parent=self.root, title="Save map", defaultextension=".json",
                filetypes=[("Map files", "*.json")], initialdir=self._folder(MAPS_FOLDER))
            if not path:
                return False
        try:
            storage.save_map(path, self.sim.environment.obstacles, self.sim.start_pose)
        except storage.StorageError as error:
            self._report_error("Save map", error)
            return False
        self.set_status(f"Map saved to {path}")
        return True

    def load_map(self, path=None):
        """Load obstacles from a JSON file."""
        if path is None:
            path = filedialog.askopenfilename(
                parent=self.root, title="Load map", filetypes=[("Map files", "*.json")],
                initialdir=self._folder(MAPS_FOLDER))
            if not path:
                return False
        try:
            obstacles, start = storage.load_map(path)
            if self.running:
                self.pause()
            previous_obstacles = list(self.sim.environment.obstacles)
            previous_start = self.sim.start_pose
            try:
                self.sim.environment.set_obstacles(obstacles)
                # set_start_pose also checks that the start is free and resets the run
                self.sim.set_start_pose(*(start if start is not None else previous_start))
            except ValueError:
                # Anything wrong with the new map: keep the old one untouched.
                self.sim.environment.set_obstacles(previous_obstacles)
                self.sim.start_pose = previous_start
                raise
        except storage.StorageError as error:
            self._report_error("Load map", error)
            return False
        except ValueError as error:
            self._report_error("Load map", f"The map cannot be used: {error}")
            return False
        self._drop_target_if_blocked()
        self._clear_event_log()
        self._draw_all()
        self.set_status(f"Loaded {len(obstacles)} obstacle(s) from {path}")
        return True

    def export_log(self, path=None):
        """Export the run log of the current simulation to CSV."""
        if not self.sim.log:
            self.set_status("Nothing to export yet - run the simulation first.", error=True)
            return False
        if path is None:
            path = filedialog.asksaveasfilename(
                parent=self.root, title="Export log", defaultextension=".csv",
                filetypes=[("CSV files", "*.csv")], initialdir=self._folder(LOGS_FOLDER))
            if not path:
                return False
        try:
            storage.save_log(path, self.sim.log)
        except storage.StorageError as error:
            self._report_error("Export log", error)
            return False
        self.set_status(f"Log with {len(self.sim.log)} rows saved to {path}")
        return True

    @staticmethod
    def _folder(name):
        try:
            return storage.default_path(name, "").rstrip("/\\") or "."
        except storage.StorageError:
            return "."

    # ============================================================= helpers
    def _apply_settings(self):
        speed = round(self.var_speed.get(), 1)
        sensor_range = round(self.var_range.get())
        try:
            self.sim.set_speed(speed)
            self.sim.set_sensor_range(sensor_range)
        except ValueError as error:
            self.set_status(str(error), error=True)
            return
        self.lbl_speed.configure(text=f"{speed:.1f} px")
        self.lbl_range.configure(text=f"{sensor_range} px")

    def _log_event(self, result):
        """Write a line to the event log when the controller changes state."""
        state = result.action.state
        if state == self._last_logged_state:
            return
        self._last_logged_state = state
        line = f"#{self.sim.steps:<5} {state:<9} {result.action.note}"
        self.event_log.configure(state="normal")
        self.event_log.insert("end", line + "\n")
        lines = int(self.event_log.index("end-1c").split(".")[0])
        if lines > config.MAX_LOG_LINES:
            self.event_log.delete("1.0", f"{lines - config.MAX_LOG_LINES}.0")
        self.event_log.see("end")
        self.event_log.configure(state="disabled")

    def _append_event(self, line):
        """Add one line to the event log (used for events that are not state changes)."""
        self.event_log.configure(state="normal")
        self.event_log.insert("end", line + "\n")
        self.event_log.see("end")
        self.event_log.configure(state="disabled")

    def _clear_event_log(self):
        self.event_log.configure(state="normal")
        self.event_log.delete("1.0", "end")
        self.event_log.configure(state="disabled")

    def set_status(self, message, error=False):
        self.var_status.set(("Warning: " if error else "") + message)

    def _report_error(self, title, error):
        self.set_status(f"{title} failed: {error}", error=True)
        messagebox.showerror(title, str(error), parent=self.root)

    def close(self):
        """Stop the loop cleanly before destroying the window."""
        self.running = False
        if self._after_id is not None:
            try:
                self.root.after_cancel(self._after_id)
            except tk.TclError:
                pass
        self.root.destroy()


def run():
    """Create the main window and start the Tk event loop."""
    root = tk.Tk()
    RobotApp(root)
    root.mainloop()


if __name__ == "__main__":
    run()
