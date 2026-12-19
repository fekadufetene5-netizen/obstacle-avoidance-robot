"""File handling: saving / loading maps (JSON) and run logs (CSV).

Every function converts low-level file problems (missing file, permission
denied, corrupt content) into a single ``StorageError`` with a readable
message, so the GUI only needs one ``except`` clause.
"""

import csv
import json
import os

from obstacle import Obstacle

LOG_COLUMNS = ["step", "time_s", "x", "y", "heading", "left", "front", "right",
               "state", "action", "collisions"]


class StorageError(Exception):
    """Raised when a file cannot be read, written or understood."""


# ------------------------------------------------------------------ maps
def save_map(path, obstacles, start=None):
    """Write the obstacle layout (and optional start pose) to a JSON file."""
    data = {
        "version": 1,
        "start": list(start) if start is not None else None,
        "obstacles": [o.to_dict() for o in obstacles],
    }
    try:
        with open(path, "w", encoding="utf-8") as handle:
            json.dump(data, handle, indent=2)
    except OSError as error:
        raise StorageError(f"Could not save map: {error.strerror or error}") from error


def load_map(path):
    """Read a map file. Returns ``(obstacles, start)``.

    ``start`` is ``(x, y, heading)`` or ``None`` when the file has none.
    """
    try:
        with open(path, "r", encoding="utf-8") as handle:
            data = json.load(handle)
    except FileNotFoundError:
        raise StorageError(f"Map file not found: {path}") from None
    except json.JSONDecodeError as error:
        raise StorageError(f"Map file is not valid JSON ({error.msg}).") from error
    except (OSError, UnicodeDecodeError) as error:
        raise StorageError(f"Could not read map: {error}") from error

    if not isinstance(data, dict) or not isinstance(data.get("obstacles"), list):
        raise StorageError("Map file must contain an 'obstacles' list.")
    try:
        obstacles = [Obstacle.from_dict(item) for item in data["obstacles"]]
    except ValueError as error:
        raise StorageError(f"Invalid obstacle in map file: {error}") from error

    start = data.get("start")
    if start is not None:
        valid = (isinstance(start, list) and len(start) == 3 and
                 all(isinstance(v, (int, float)) and not isinstance(v, bool)
                     for v in start))
        if not valid:
            raise StorageError("'start' must be a list of three numbers.")
        start = tuple(float(v) for v in start)
    return obstacles, start


# ------------------------------------------------------------------ logs
def save_log(path, rows):
    """Write the run log (list of dicts with ``LOG_COLUMNS`` keys) to CSV."""
    try:
        with open(path, "w", newline="", encoding="utf-8") as handle:
            writer = csv.DictWriter(handle, fieldnames=LOG_COLUMNS)
            writer.writeheader()
            writer.writerows(rows)
    except OSError as error:
        raise StorageError(f"Could not save log: {error.strerror or error}") from error


def load_log(path):
    """Read a CSV run log back as a list of dicts (all values are strings)."""
    try:
        with open(path, "r", newline="", encoding="utf-8") as handle:
            reader = csv.DictReader(handle)
            if reader.fieldnames != LOG_COLUMNS:
                raise StorageError("This is not a robot log file (wrong columns).")
            return list(reader)
    except FileNotFoundError:
        raise StorageError(f"Log file not found: {path}") from None
    except (OSError, UnicodeDecodeError) as error:
        raise StorageError(f"Could not read log: {error}") from error


def default_path(folder, name):
    """Join a folder and file name, creating the folder if needed."""
    try:
        os.makedirs(folder, exist_ok=True)
    except OSError as error:
        raise StorageError(f"Could not create folder '{folder}': {error}") from error
    return os.path.join(folder, name)
