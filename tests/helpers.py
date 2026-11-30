"""Test-only planners and disturbances (never used in experiments)."""

import time
from collections.abc import Sequence

import numpy as np

from study.grid import Grid
from study.interfaces import Effects, Observation
from study.pathing import bfs_distance_map
from study.scenario import Scenario
from study.types import Cell


class SleepPlanner:
    """Takes ``sleep_ms`` to answer, then proposes that everyone stays."""

    def __init__(self, sleep_ms: float) -> None:
        self.sleep_ms = sleep_ms

    def reset(self, grid: Grid, starts: Sequence[Cell], seed: int) -> None:
        pass

    def step(self, obs: Observation) -> list[Cell]:
        time.sleep(self.sleep_ms / 1000.0)
        return list(obs.positions)


class CrashPlanner:
    def reset(self, grid: Grid, starts: Sequence[Cell], seed: int) -> None:
        pass

    def step(self, obs: Observation) -> list[Cell]:
        raise RuntimeError("planner bug")


class SameCellPlanner:
    """Everyone heads for one target cell by shortest path, ignoring each other."""

    def __init__(self, target: Cell) -> None:
        self.target = target

    def reset(self, grid: Grid, starts: Sequence[Cell], seed: int) -> None:
        self.dist = bfs_distance_map(grid, self.target)

    def step(self, obs: Observation) -> list[Cell]:
        out: list[Cell] = []
        for pos in obs.positions:
            best = pos
            for n in obs.grid.neighbors(pos):
                if self.dist[n] < self.dist[best]:
                    best = n
            out.append(best)
        return out


class ScriptedPlanner:
    """Robot i always proposes ``targets[i]`` (even illegal ones, to test the checker)."""

    def __init__(self, targets: list[Cell]) -> None:
        self.targets = targets

    def reset(self, grid: Grid, starts: Sequence[Cell], seed: int) -> None:
        pass

    def step(self, obs: Observation) -> list[Cell]:
        return list(self.targets)


class FakeDisturbance:
    """Fixed stalled robots and blocked cells every step."""

    def __init__(
        self, stalled: frozenset[int] = frozenset(), blocked: frozenset[Cell] = frozenset()
    ) -> None:
        self._effects = Effects(blocked_cells=blocked, stalled_robots=stalled)

    def reset(self, scenario: Scenario) -> None:
        pass

    def effects(self, t: int, positions: Sequence[Cell], rng: np.random.Generator) -> Effects:
        return self._effects


class HalfSpeedPlanner:
    """Wraps another planner but only lets robots move on odd steps (a slower fleet)."""

    def __init__(self, inner) -> None:
        self.inner = inner

    def reset(self, grid: Grid, starts: Sequence[Cell], seed: int) -> None:
        self.inner.reset(grid, starts, seed)

    def step(self, obs: Observation) -> list[Cell]:
        proposed = self.inner.step(obs)
        return list(obs.positions) if obs.t % 2 == 0 else proposed
