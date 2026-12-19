# Intelligent Obstacle Avoidance Robot - Python Based Simulation

Course: Computer Programming II  |  Group 1  |  Language: Python 3 (Tkinter + Turtle)

A virtual walking robot drives around a rectangular arena. A scanner (a small
simulated LIDAR) measures the free distance in 91 directions, a controller picks
the best free direction, a memory remembers where the robot has been, and the
robot can be sent to a target while it avoids obstacles - even through narrow gaps.

## How to run

**In IDLE:** open `main.py` (File > Open) and press **F5**.
**In a terminal:** `python main.py`

Keep ALL the `.py` files in the same folder. `main.py` imports the others.
Needs Python 3.8 or newer. Only the standard library is used (no `pip install`).
Tkinter is included with Python on Windows and macOS. On Linux: `sudo apt install python3-tk`.

## Using the program

| Action | How |
|---|---|
| Start / pause the robot | **Start** button or `Space` |
| One step at a time | **Step** button or `S` |
| Back to start position | **Reset** button or `R` |
| Choose what a left click does | the box in the *Obstacles* panel: **Click: add obstacle** or **Click: set target** |
| Add an obstacle | shape + size (10-70), then left-click in the arena |
| Set a target | choose *Click: set target*, left-click a free spot - a red flag appears |
| Remove an obstacle / the target | **right-click** on it |
| Random obstacles | enter a count (0-40) and press **Randomize** |
| Speed / sensor range | sliders in *Robot settings* |
| Save / load an obstacle map | **Save map** / **Load map** (JSON, samples in `maps/`) |
| Export the run as a table | **Export log** (CSV) |

The robot's body colour shows what the controller is doing: blue = FORWARD,
orange = AVOIDING (turning away from an obstacle), red = REVERSING (backing up).
The thin green outline is what the scanner sees; the three thick rays are the
left / front / right sensors. Arms and legs swing while the robot walks.
*Explored* is the share of the reachable floor the robot has already visited.

## How the robot decides

Every step: **sense** (scan) -> **think** (score every free direction) -> **act** -> **learn** (memory).
A direction scores higher when it has more free space, is not right next to an obstacle
edge, needs little turning, leads to ground not visited often, points at the target
(if there is one) and matches the previous choice (no dithering). The robot never drives
farther than the free distance measured in the direction it moves. Because every free
direction is a candidate, it also finds gaps that are only a few degrees wide.

## Project structure (everything in one folder)

```
main.py          entry point - run this file
gui.py           Tkinter control panel + Turtle drawing (walking robot, target flag)
simulation.py    sense -> think -> act -> learn loop, statistics, log, target
controller.py    AvoidanceController (scoring of directions, FORWARD / AVOIDING / REVERSING)
memory.py        VisitMap: where the robot has been, explored percentage
robot.py         Robot, Sensor, SensorReading and the scanner fan
environment.py   arena, walls, scan / ray casting, random layouts
obstacle.py      Obstacle (abstract) -> CircleObstacle, RectObstacle
geometry.py      ray casting and angle maths
storage.py       JSON map and CSV log files, StorageError
validation.py    input validation helpers
config.py        constants (sizes, distances, colours)
tests/           109 unit and GUI tests
maps/            sample maps (corridor, dead_end, trapped_cell, dense_field, narrow_gaps)
screenshots/     screenshots used in the report
sample_run_log.csv   example of an exported log
```

## Measured results (same robot, same maps; old = first version with three sensors only)

| Test | Old version | This version |
|---|---|---|
| Crossing a wall through a gap (40-70 px wide, 5 positions each, no target) | 1 of 20 | 16 of 20 (all gaps from 44 px up) |
| Floor explored after 6000 steps (12 random obstacles, 10 maps) | 48 % | 90 % |
| Reaching a random target (40 random maps) | not possible | 40 of 40, median 88 steps |
| Collisions in all of the above | 0 | 0 |

The robot is 36 px wide, so a gap narrower than that can never be passed; gaps only a
few pixels wider than the robot are the hardest cases.

## Running the tests

```
python -m unittest discover -s tests -v
```

The GUI tests need a display. On a server without one use `xvfb-run -a python -m unittest discover -s tests`.
If no display exists they are skipped automatically.
