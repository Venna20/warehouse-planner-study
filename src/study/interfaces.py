"""The contracts that purple (planner, replan rule) and orange (disturbance) parts must follow.

A *Protocol* is Python's way of saying "any class that has these methods will do". That is how
we swap planners in and out without touching the simulator.
"""

from collections.abc import Sequence
from dataclasses import dataclass, field
from typing import TYPE_CHECKING, Protocol

import numpy as np

from study.grid import Grid
from study.types import Cell

if TYPE_CHECKING:  # avoid a circular import at runtime
    from study.scenario import Scenario


@dataclass(frozen=True)
class Observation:
    """What the simulator tells a planner at the start of each time step.

    Lists are indexed by robot id (robot 0, robot 1, ...). A planner may read but should not
    modify them.
    """

    t: int  # current time step, starting at 0
    grid: Grid
    positions: list[Cell]  # where each robot is now
    goals: list[Cell]  # where each robot is trying to go
    blocked: frozenset[Cell] = frozenset()  # cells temporarily closed (spill, person...)
    stalled: frozenset[int] = frozenset()  # robots that cannot move this step (breakdown...)


class Planner(Protocol):
    """Decides, for ALL robots at once, where each goes next. One time step per call.

    The one-step interface suits PIBT (which thinks one step at a time) and still lets
    path-based planners (prioritized planning) store their longer paths internally.
    """

    def reset(self, grid: Grid, starts: Sequence[Cell], seed: int) -> None:
        """Called once before a run. Clear any stored state; ``seed`` is for planner randomness."""
        ...

    def step(self, obs: Observation) -> list[Cell]:
        """Return the next cell for every robot (same length and order as ``obs.positions``).

        Staying put is returned as the robot's own current cell.
        """
        ...


@dataclass(frozen=True)
class Effects:
    """What a disturbance does at one time step."""

    blocked_cells: frozenset[Cell] = field(default_factory=frozenset)
    stalled_robots: frozenset[int] = field(default_factory=frozenset)


class Disturbance(Protocol):
    """Orange part: something that goes wrong. Switched on/off and dialed up/down."""

    def reset(self, scenario: "Scenario") -> None: ...

    def effects(self, t: int, positions: Sequence[Cell], rng: np.random.Generator) -> Effects:
        """Effects for step ``t``. Use ``rng`` (seeded by the simulator) for all randomness."""
        ...


class _AllRobots:
    """Marker meaning "replan every robot"."""

    def __repr__(self) -> str:
        return "ALL"


ALL = _AllRobots()


class ReplanRule(Protocol):
    """DECLARED ONLY (milestone M6). Decides which robots should be replanned this step.

    Planners will accept one later. ``events`` will describe what changed (a blocked cell
    appeared, a robot stalled...). Returns a set of robot ids, or ``ALL``.
    """

    def should_replan(
        self, t: int, obs: Observation, events: Sequence[object]
    ) -> set[int] | _AllRobots: ...
