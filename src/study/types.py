"""Basic shared types and constants (GRAY).

A *cell* is one square of the warehouse floor, written ``(x, y)``. ``x`` grows to the right and
``y`` grows downward (like pixels on a screen). A robot occupies exactly one cell.
"""

import numpy as np

Cell = tuple[int, int]

# The four moves a robot can make in one time step, plus "wait" (stay put).
RIGHT: Cell = (1, 0)
LEFT: Cell = (-1, 0)
DOWN: Cell = (0, 1)
UP: Cell = (0, -1)
WAIT: Cell = (0, 0)
MOVES: tuple[Cell, ...] = (RIGHT, LEFT, DOWN, UP)
ALL_ACTIONS: tuple[Cell, ...] = (*MOVES, WAIT)

# Metrics report throughput over windows of this many steps.
SERIES_WINDOW = 50

# Random "streams". Each source of randomness gets its own stream id so that changing one
# (e.g. adding a disturbance) never changes the others (e.g. the goals).
STREAM_STARTS = 0
STREAM_GOALS = 1
STREAM_DISTURBANCE = 2
STREAM_PLANNER = 3


def step_cell(cell: Cell, move: Cell) -> Cell:
    """The cell you land in if you apply ``move`` to ``cell``."""
    return (cell[0] + move[0], cell[1] + move[1])


def is_wait_or_adjacent(a: Cell, b: Cell) -> bool:
    """True if going from ``a`` to ``b`` is a wait or a single 4-neighbor step."""
    return abs(a[0] - b[0]) + abs(a[1] - b[1]) <= 1


def make_rng(seed: int, stream: int, *extra: int) -> np.random.Generator:
    """A seeded random generator for one named stream (never use the global ``random``)."""
    return np.random.default_rng(np.random.SeedSequence([seed, stream, *extra]))
