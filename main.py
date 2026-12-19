"""Entry point of the Obstacle Avoidance Robot simulation.

HOW TO RUN
    * IDLE : open this file (main.py) and press F5
    * Terminal : python main.py
All the other .py files must stay in the SAME folder as this file, because
main.py imports them (gui.py -> simulation.py -> robot.py, controller.py ...).
"""

import sys

if sys.version_info < (3, 8):
    sys.exit("This program needs Python 3.8 or newer.")

try:
    from gui import run
except ImportError as error:           # a file is missing, or Tkinter is not installed
    sys.exit(f"Could not start the application: {error}\n"
             "Check that ALL .py files are in the same folder as main.py.\n"
             "On Linux install Tkinter with:  sudo apt install python3-tk")

if __name__ == "__main__":
    run()
