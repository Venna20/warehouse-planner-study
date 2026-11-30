"""PURPLE STUB: PIBT, Priority Inheritance with Backtracking (milestone M3). Not built yet.

What it is (beginner terms): a planner that thinks only one step ahead, but cleverly. Every
robot has a priority number. In each step, the highest-priority robot picks its best move.
If another robot is standing in the way, it is *asked to move out*, and it inherits the
asking robot's priority so nobody lower can interfere. If it cannot move anywhere, the
request backtracks and the first robot picks another option.

The idea in a few lines:
  1. Priorities: robots that have gone longest without reaching their goal rank higher.
  2. Process robots from highest to lowest priority; each tries neighbors nearest its goal.
  3. A blocker is recursively asked to move (priority inheritance), or the asker backtracks.
  4. The result is a conflict-free set of next cells for this one step. Very fast.

First version should: use ``study.pathing`` distance maps, respect ``obs.blocked`` and
``obs.stalled``, and return one next cell per robot each step.

Tests that will prove it works: zero collisions over many seeds, the same single-robot and
corridor tests as prioritized planning, and the same density sweep so both planners appear
on one chart. Known weakness: can livelock (robots move forever without finishing).
"""

from collections.abc import Sequence

from study.grid import Grid
from study.interfaces import Observation
from study.types import Cell

_MSG = "Milestone M3: not implemented yet"


class PIBTPlanner:
    def reset(self, grid: Grid, starts: Sequence[Cell], seed: int) -> None:
        raise NotImplementedError(_MSG)

    def step(self, obs: Observation) -> list[Cell]:
        raise NotImplementedError(_MSG)
