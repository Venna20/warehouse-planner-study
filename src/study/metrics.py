"""Metrics: turning a run into numbers (GRAY).

``MetricsAccumulator`` is fed one record per time step by the simulator and produces a
``Metrics`` summary at the end. ``RunResult`` bundles the metrics with optional history.
"""

import json
from dataclasses import dataclass, field

import numpy as np

from study.collisions import CollisionReport
from study.grid import Grid
from study.types import SERIES_WINDOW, Cell


@dataclass
class Metrics:
    tasks_completed_total: int
    tasks_completed_after_warmup: int
    throughput: float  # tasks per step, after warm-up (the main score)
    throughput_per_robot: float
    collisions: int
    illegal_moves: int
    timeouts: int
    planner_errors: int
    planning_ms_mean: float
    planning_ms_p95: float
    planning_ms_max: float
    deadlock_detected: bool
    deadlock_step: int | None
    stalled_throughput: bool
    throughput_series: list[float]  # tasks/step per window of SERIES_WINDOW steps (whole run)
    failed: bool
    failure_reasons: list[str]

    def to_row(self) -> dict[str, object]:
        """Flat dict for one CSV row (lists become text)."""
        row: dict[str, object] = dict(self.__dict__)
        row["throughput_series"] = json.dumps([round(v, 4) for v in self.throughput_series])
        row["failure_reasons"] = ";".join(self.failure_reasons)
        return row

    def summary(self) -> str:
        status = "FAILED (" + ", ".join(self.failure_reasons) + ")" if self.failed else "ok"
        deadlock = f"yes, step {self.deadlock_step}" if self.deadlock_detected else "no"
        return "\n".join(
            [
                f"status:        {status}",
                f"tasks done:    {self.tasks_completed_total} total, "
                f"{self.tasks_completed_after_warmup} after warm-up",
                f"throughput:    {self.throughput:.4f} tasks/step "
                f"({self.throughput_per_robot:.5f} per robot)",
                f"collisions:    {self.collisions}   illegal moves: {self.illegal_moves}",
                f"timeouts:      {self.timeouts}   planner errors: {self.planner_errors}",
                f"planning ms:   mean {self.planning_ms_mean:.3f}, p95 {self.planning_ms_p95:.3f}, "
                f"max {self.planning_ms_max:.3f}",
                f"deadlock:      {deadlock}   stalled throughput: {self.stalled_throughput}",
            ]
        )


@dataclass
class RunResult:
    metrics: Metrics
    grid: Grid
    n_robots: int
    seed: int
    final_positions: list[Cell]
    # (steps elapsed when the task finished, robot id), in order. Used by tests and analysis.
    completion_log: list[tuple[int, int]] = field(default_factory=list)
    # Only filled when the simulator is run with record_history=True (needed for GIFs).
    position_history: list[list[Cell]] | None = None  # frame 0 = start, then one per step
    goal_history: list[list[Cell]] | None = None


class MetricsAccumulator:
    """Collects per-step facts and computes ``Metrics`` at the end."""

    def __init__(
        self,
        n_robots: int,
        n_steps: int,
        warmup_steps: int,
        deadlock_window: int,
        stall_window: int,
    ) -> None:
        self.n_robots = n_robots
        self.n_steps = n_steps
        self.warmup_steps = warmup_steps
        self.deadlock_window = deadlock_window
        self.stall_window = stall_window
        self.tasks_total = 0
        self.tasks_after_warmup = 0
        self.collisions = 0
        self.illegal_moves = 0
        self.timeouts = 0
        self.planner_errors = 0
        self.planning_ms: list[float] = []
        self.tasks_per_step: list[int] = []
        self.deadlock_step: int | None = None
        self._idle_steps = 0  # consecutive steps with no movement and no task completed
        self._steps_since_task = 0
        self._stalled_throughput = False

    def record_step(
        self,
        t: int,
        completed: int,
        moved: int,
        planning_ms: float,
        report: CollisionReport,
        status: str = "ok",  # "ok" | "timeout" | "error"
        any_not_at_goal: bool = True,
    ) -> None:
        self.tasks_total += completed
        if t >= self.warmup_steps:
            self.tasks_after_warmup += completed
        self.tasks_per_step.append(completed)
        self.collisions += report.collisions
        self.illegal_moves += report.illegal_moves
        self.planning_ms.append(planning_ms)
        if status == "timeout":
            self.timeouts += 1
        elif status == "error":
            self.planner_errors += 1

        if moved == 0 and completed == 0 and any_not_at_goal:
            self._idle_steps += 1
            if self._idle_steps >= self.deadlock_window and self.deadlock_step is None:
                self.deadlock_step = t
        else:
            self._idle_steps = 0

        if completed > 0:
            self._steps_since_task = 0
        else:
            self._steps_since_task += 1
            if self._steps_since_task >= self.stall_window:
                self._stalled_throughput = True

    def finish(self) -> Metrics:
        measured_steps = self.n_steps - self.warmup_steps
        throughput = self.tasks_after_warmup / measured_steps
        ms = np.asarray(self.planning_ms) if self.planning_ms else np.zeros(1)

        series = [
            sum(self.tasks_per_step[i : i + SERIES_WINDOW])
            / len(self.tasks_per_step[i : i + SERIES_WINDOW])
            for i in range(0, len(self.tasks_per_step), SERIES_WINDOW)
        ]

        reasons: list[str] = []
        if self.collisions > 0:
            reasons.append("collisions")
        if self.illegal_moves > 0:
            reasons.append("illegal_moves")
        if self.deadlock_step is not None:
            reasons.append("deadlock")
        if self.timeouts > 0:
            reasons.append("timeouts")
        if self.planner_errors > 0:
            reasons.append("planner_errors")
        if self._stalled_throughput:
            reasons.append("stalled_throughput")

        return Metrics(
            tasks_completed_total=self.tasks_total,
            tasks_completed_after_warmup=self.tasks_after_warmup,
            throughput=throughput,
            throughput_per_robot=throughput / self.n_robots,
            collisions=self.collisions,
            illegal_moves=self.illegal_moves,
            timeouts=self.timeouts,
            planner_errors=self.planner_errors,
            planning_ms_mean=float(ms.mean()),
            planning_ms_p95=float(np.percentile(ms, 95)),
            planning_ms_max=float(ms.max()),
            deadlock_detected=self.deadlock_step is not None,
            deadlock_step=self.deadlock_step,
            stalled_throughput=self._stalled_throughput,
            throughput_series=series,
            failed=bool(reasons),
            failure_reasons=reasons,
        )
