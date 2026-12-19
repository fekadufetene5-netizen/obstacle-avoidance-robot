"""The robot's memory of where it has already been.

The arena is cut into small squares ("cells"). Every simulation step the robot
adds one visit to the cell it is standing in. The controller later asks "how
often have I been near this spot?" and prefers directions that lead to places
it has visited less. That is what stops the robot from driving the same loop
over and over.

The memory can also report what percentage of the *reachable free floor* the
robot has already explored.
"""

from collections import deque

from config import CELL_SIZE


class VisitMap:
    """Counts how many simulation steps the robot spent in each cell."""

    def __init__(self, cell_size=CELL_SIZE):
        if cell_size <= 0:
            raise ValueError("cell_size must be positive")
        self.cell_size = cell_size
        self.visits = {}
        self._free_cache_key = None
        self._free_cache = frozenset()

    # --------------------------------------------------------------- cells
    def cell_of(self, x, y):
        """Integer (column, row) of the cell that contains the point."""
        return (int(x // self.cell_size), int(y // self.cell_size))

    def visit(self, x, y):
        """Record one more step spent at (x, y)."""
        cell = self.cell_of(x, y)
        self.visits[cell] = self.visits.get(cell, 0) + 1

    def count_at(self, x, y):
        """How many steps the robot has spent in the cell that holds (x, y)."""
        return self.visits.get(self.cell_of(x, y), 0)

    def clear(self):
        self.visits.clear()

    # ------------------------------------------------------------ coverage
    def reachable_cells(self, environment, radius, start):
        """Cells the robot's centre can really get to, starting from ``start``.

        A cell is "free" when a robot of the given radius standing at its
        centre touches no wall or obstacle. A flood fill from the start cell
        then keeps only the cells that are connected to the start, so closed
        pockets that the robot can never enter do not count against it.
        The result is cached until the obstacle layout changes.
        """
        key = (environment.version, round(radius, 2), self.cell_of(*start), self.cell_size)
        if key == self._free_cache_key:
            return self._free_cache

        size = self.cell_size
        xmin, ymin, xmax, ymax = environment.bounds

        def is_free(cell):
            cx, cy = (cell[0] + 0.5) * size, (cell[1] + 0.5) * size
            return (xmin <= cx <= xmax and ymin <= cy <= ymax
                    and not environment.is_colliding(cx, cy, radius))

        first = self.cell_of(*start)
        reached = {first}                     # the start cell always counts
        queue = deque([first])
        while queue:
            col, row = queue.popleft()
            for d_col in (-1, 0, 1):
                for d_row in (-1, 0, 1):
                    neighbour = (col + d_col, row + d_row)
                    if neighbour not in reached and is_free(neighbour):
                        reached.add(neighbour)
                        queue.append(neighbour)
        self._free_cache_key = key
        self._free_cache = frozenset(reached)
        return self._free_cache

    def coverage(self, environment, radius, start):
        """Fraction (0..1) of the reachable free cells that were visited."""
        reachable = self.reachable_cells(environment, radius, start)
        if not reachable:
            return 0.0
        seen = sum(1 for cell in self.visits if cell in reachable)
        return seen / len(reachable)
