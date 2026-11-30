"""PURPLE STUB: prioritized planning (milestone M2). Not built yet.

What it is (beginner terms): robots are put in a priority order. The first robot plans its
whole route alone. The second plans a route that avoids the cells the first has *reserved*
at specific times, and so on. A reservation is "cell (x, y) is mine at time t".

The idea in a few lines:
  1. Sort robots by priority (e.g. by robot id, or farthest-from-goal first).
  2. For each robot, search space-time (cell + time) for a path to its goal that avoids all
     reservations made by higher-priority robots.
  3. Reserve that path. Move to the next robot.
  4. Each ``step`` call hands out the next cell of the stored path; replan when a path runs out.

First version should: plan with a time-limited space-time A* search, keep stored paths, and
respect ``obs.blocked``. Known weakness: slow at scale and priority order matters.

Tests that will prove it works: zero collisions over many seeds, a single robot takes the
shortest path, two robots swapping sides in a corridor resolve without deadlock, and the
density sweep shows the throughput "knee".
"""

from collections.abc import Sequence

from study.grid import Grid
from study.interfaces import Observation
from study.types import Cell

_MSG = "Milestone M2: not implemented yet"


class PrioritizedPlanner:
    def reset(self, grid: Grid, starts: Sequence[Cell], seed: int) -> None:
        raise NotImplementedError(_MSG)

    def step(self, obs: Observation) -> list[Cell]:
        raise NotImplementedError(_MSG)
