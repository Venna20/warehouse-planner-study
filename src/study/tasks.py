"""Task source: the "errands" robots are given (GRAY).

Lifelong random-goal model: every robot always has exactly one goal. The moment it gets there,
one task counts as done and it is handed a new random goal. Because goals are random (not
assigned by a smart allocator), any difference between planners comes from the planner alone.

Fairness rule: each robot has its OWN random stream derived from (scenario seed, robot id),
so robot i's k-th goal is the same whichever planner is running and however fast it moves.
"""

from typing import Protocol

import numpy as np

from study.grid import Grid
from study.scenario import Scenario
from study.types import STREAM_GOALS, Cell, make_rng


class GoalDistribution(Protocol):
    """EXTENSION POINT: how a new goal is drawn. Only the uniform one exists so far.

    A later skewed / hot-spot distribution (orange: disturbance) plugs in here.
    """

    def sample(self, rng: np.random.Generator, grid: Grid, current: Cell) -> Cell: ...


class UniformGoals:
    """Every free cell except the current one is equally likely."""

    def sample(self, rng: np.random.Generator, grid: Grid, current: Cell) -> Cell:
        # Draw from n_free - 1 options, then skip over the current cell's slot.
        idx = int(rng.integers(grid.n_free - 1))
        if idx >= grid.index_of(current):
            idx += 1
        return grid.free_cells[idx]


class TaskSource:
    """Hands out goals, one independent random stream per robot."""

    def __init__(self, scenario: Scenario, distribution: GoalDistribution | None = None) -> None:
        self.grid = scenario.grid
        self.distribution = distribution or UniformGoals()
        self._rngs = [make_rng(scenario.seed, STREAM_GOALS, i) for i in range(scenario.n_robots)]

    def next_goal(self, robot_id: int, current: Cell) -> Cell:
        """The robot's next goal, given the cell it is standing on now."""
        return self.distribution.sample(self._rngs[robot_id], self.grid, current)

    def initial_goals(self, starts: list[Cell]) -> list[Cell]:
        return [self.next_goal(i, c) for i, c in enumerate(starts)]
