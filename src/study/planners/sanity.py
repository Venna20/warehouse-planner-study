"""Sanity helpers (GRAY). These are NOT the planners being studied.

They exist to prove the testbed works:
- ``StayPlanner`` is perfectly safe and perfectly useless: zero collisions, zero throughput.
- ``UnsafeShortestPathPlanner`` is the naive "each robot takes its own shortest route and
  ignores everyone else". It shows the collision checker catches problems and why a real
  planner is needed.
"""

from collections.abc import Sequence

from study.grid import Grid
from study.interfaces import Observation
from study.pathing import DistanceMapCache, shared_cache
from study.planners import register
from study.types import Cell


@register("stay")
class StayPlanner:
    """Everyone waits, always."""

    def reset(self, grid: Grid, starts: Sequence[Cell], seed: int) -> None:
        pass

    def step(self, obs: Observation) -> list[Cell]:
        return list(obs.positions)


@register("unsafe_shortest_path")
class UnsafeShortestPathPlanner:
    """Each robot steps to the neighbor closest to its goal, ignoring all other robots."""

    def __init__(self) -> None:
        self._cache: DistanceMapCache | None = None

    def reset(self, grid: Grid, starts: Sequence[Cell], seed: int) -> None:
        self._cache = shared_cache(grid)

    def step(self, obs: Observation) -> list[Cell]:
        assert self._cache is not None, "call reset() before step()"
        proposed: list[Cell] = []
        for pos, goal in zip(obs.positions, obs.goals, strict=True):
            dist = self._cache.get(goal, obs.blocked)
            here = dist.get(pos)
            best, best_d = pos, here
            if here is not None:
                for n in obs.grid.neighbors(pos):
                    d = dist.get(n)
                    if d is not None and d < best_d:
                        best, best_d = n, d
            proposed.append(best)
        return proposed
