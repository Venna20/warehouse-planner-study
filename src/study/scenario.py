"""A scenario: everything that defines one problem instance except the planner (GRAY)."""

from dataclasses import dataclass

from study.grid import Grid
from study.types import STREAM_STARTS, Cell, make_rng


@dataclass
class Scenario:
    """Map + fleet size + seed + run length + failure-detection settings.

    ``fixed_starts`` is for tests: it pins the start cells instead of drawing them randomly.
    """

    grid: Grid
    n_robots: int
    seed: int
    n_steps: int
    warmup_steps: int = 0
    planner_time_limit_ms: float | None = None  # None = no limit
    deadlock_window: int = 50
    stall_window: int = 200
    fixed_starts: list[Cell] | None = None

    def __post_init__(self) -> None:
        if self.n_robots < 1:
            raise ValueError("n_robots must be at least 1")
        if self.n_robots > self.grid.n_free:
            raise ValueError(f"n_robots={self.n_robots} exceeds free cells ({self.grid.n_free})")
        if self.grid.n_free < 2:
            raise ValueError("need at least 2 free cells so goals can differ from the current cell")
        if not self.grid.is_connected():
            raise ValueError("grid must be connected so every goal is reachable")
        if self.n_steps < 1:
            raise ValueError("n_steps must be at least 1")
        if not 0 <= self.warmup_steps < self.n_steps:
            raise ValueError("warmup_steps must satisfy 0 <= warmup_steps < n_steps")
        if self.planner_time_limit_ms is not None and self.planner_time_limit_ms <= 0:
            raise ValueError("planner_time_limit_ms must be positive or None")
        if self.deadlock_window < 1 or self.stall_window < 1:
            raise ValueError("deadlock_window and stall_window must be at least 1")
        if self.fixed_starts is not None:
            starts = self.fixed_starts
            if len(starts) != self.n_robots or len(set(starts)) != len(starts):
                raise ValueError("fixed_starts must have n_robots distinct cells")
            if not all(self.grid.passable(c) for c in starts):
                raise ValueError("fixed_starts must all be free cells")

    def start_positions(self) -> list[Cell]:
        """Distinct random free cells, chosen using only the scenario seed."""
        if self.fixed_starts is not None:
            return list(self.fixed_starts)
        rng = make_rng(self.seed, STREAM_STARTS)
        picks = rng.choice(self.grid.n_free, size=self.n_robots, replace=False)
        return [self.grid.free_cells[int(i)] for i in picks]
