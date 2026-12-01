"""Real disturbances (ORANGE, milestone M5): things that go wrong in a warehouse.

Each one follows ``study.interfaces.Disturbance`` and is registered by name, so experiment
files can write ``"delay:p=0.05"``. All randomness comes from the ``rng`` the simulator passes
in (seeded), so a run is repeatable. Intensity 0 behaves exactly like "no disturbance".

- ``delay``     every step, each robot fails to move with probability ``p`` (slow wheels, a
                short hesitation).
- ``breakdown`` each step a healthy robot breaks with probability ``rate``; it stays stopped
                for ``duration`` steps (0 = forever). At most ``max_fraction`` of the fleet
                is broken at once.
- ``blocked``   with probability ``rate`` per step a random free cell (not under a robot)
                closes for ``duration`` steps (a spill, a person). At most ``max_blocked``
                cells are closed at once.
- ``hotspot``   goals are skewed: with probability ``q`` a new goal is one of ``n_hot``
                "station" cells along the bottom aisle instead of a uniform random cell.
                Robots pile up near the stations.
"""

from collections.abc import Sequence

import numpy as np

from study.disturbances import register_disturbance
from study.grid import Grid
from study.interfaces import Effects
from study.scenario import Scenario
from study.tasks import UniformGoals
from study.types import Cell


@register_disturbance("delay")
class Delay:
    def __init__(self, p: float = 0.05) -> None:
        if not 0 <= p <= 1:
            raise ValueError("p must be between 0 and 1")
        self.p = p
        self.n = 0

    def reset(self, scenario: Scenario) -> None:
        self.n = scenario.n_robots

    def effects(self, t: int, positions: Sequence[Cell], rng: np.random.Generator) -> Effects:
        hit = rng.random(self.n) < self.p
        return Effects(stalled_robots=frozenset(np.flatnonzero(hit).tolist()))


@register_disturbance("breakdown")
class Breakdown:
    def __init__(self, rate: float = 0.001, duration: int = 0, max_fraction: float = 0.2) -> None:
        if not 0 <= rate <= 1 or duration < 0 or not 0 <= max_fraction <= 1:
            raise ValueError("rate and max_fraction must be in [0, 1]; duration >= 0")
        self.rate, self.duration, self.max_fraction = rate, duration, max_fraction
        self.n = 0
        self._left: list[int] = []  # steps still broken; -1 = broken forever; 0 = healthy

    def reset(self, scenario: Scenario) -> None:
        self.n = scenario.n_robots
        self._left = [0] * self.n

    def effects(self, t: int, positions: Sequence[Cell], rng: np.random.Generator) -> Effects:
        draws = rng.random(self.n)
        cap = int(self.max_fraction * self.n)
        broken = sum(1 for v in self._left if v != 0)
        for i in range(self.n):
            if self._left[i] == 0 and draws[i] < self.rate and broken < cap:
                self._left[i] = self.duration if self.duration > 0 else -1
                broken += 1
        stalled = frozenset(i for i, v in enumerate(self._left) if v != 0)
        self._left = [v - 1 if v > 0 else v for v in self._left]  # count down finite breakdowns
        return Effects(stalled_robots=stalled)


@register_disturbance("blocked")
class BlockedCells:
    def __init__(self, rate: float = 0.05, duration: int = 60, max_blocked: int = 10) -> None:
        if not 0 <= rate <= 1 or duration < 1 or max_blocked < 0:
            raise ValueError("rate must be in [0, 1]; duration >= 1; max_blocked >= 0")
        self.rate, self.duration, self.max_blocked = rate, duration, max_blocked
        self._until: dict[Cell, int] = {}  # closed cell -> step at which it reopens
        self.grid: Grid | None = None

    def reset(self, scenario: Scenario) -> None:
        self.grid = scenario.grid
        self._until = {}

    def effects(self, t: int, positions: Sequence[Cell], rng: np.random.Generator) -> Effects:
        assert self.grid is not None, "call reset() first"
        self._until = {c: end for c, end in self._until.items() if end > t}
        opens = rng.random() < self.rate
        pick = int(rng.integers(self.grid.n_free))  # always draw, so streams do not shift
        if opens and len(self._until) < self.max_blocked:
            cell = self.grid.free_cells[pick]
            if cell not in set(positions):  # never close a cell a robot is standing on
                self._until[cell] = t + self.duration
        return Effects(blocked_cells=frozenset(self._until))


class HotspotGoals:
    """Goal distribution: with probability ``q`` a goal is one of the hot cells."""

    def __init__(self, hot_cells: list[Cell], q: float) -> None:
        self.hot_cells, self.q = hot_cells, q
        self._uniform = UniformGoals()

    def sample(self, rng: np.random.Generator, grid: Grid, current: Cell) -> Cell:
        goal = self._uniform.sample(rng, grid, current)  # same first draw as the plain model
        if self.q == 0:  # no skew: identical to the baseline goal stream
            return goal
        hot = rng.random() < self.q
        pick = rng.random()
        options = [c for c in self.hot_cells if c != current]
        if hot and options:
            return options[min(int(pick * len(options)), len(options) - 1)]
        return goal


@register_disturbance("hotspot")
class Hotspot:
    def __init__(self, q: float = 0.5, n_hot: int = 6) -> None:
        if not 0 <= q <= 1 or n_hot < 1:
            raise ValueError("q must be in [0, 1]; n_hot >= 1")
        self.q, self.n_hot = q, n_hot
        self.hot_cells: list[Cell] = []

    def reset(self, scenario: Scenario) -> None:
        """Station cells: evenly spaced free cells along the bottom row of the map."""
        grid = scenario.grid
        bottom = [c for c in grid.free_cells if c[1] == grid.height - 1]
        if not bottom:  # no free bottom row: fall back to evenly spaced free cells overall
            bottom = grid.free_cells
        k = min(self.n_hot, len(bottom))
        self.hot_cells = [bottom[int((j + 0.5) * len(bottom) / k)] for j in range(k)]

    def goal_distribution(self) -> HotspotGoals:
        return HotspotGoals(self.hot_cells, self.q)

    def effects(self, t: int, positions: Sequence[Cell], rng: np.random.Generator) -> Effects:
        return Effects()
