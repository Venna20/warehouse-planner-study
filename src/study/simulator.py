"""The simulator: runs one planner on one scenario, step by step (GRAY).

Each time step:
 1. ask the disturbance what goes wrong (blocked cells, stalled robots);
 2. show the planner an Observation and time how long it takes to answer;
 3. if the planner crashes, answers badly or is too slow, everyone waits (and we count it);
 4. stalled robots are forced to stay;
 5. the collision checker cancels any illegal or conflicting moves;
 6. robots move; those standing on their goal complete a task and get a new goal;
 7. metrics (including deadlock detection) are updated.
"""

import time

from study.collisions import resolve_moves
from study.disturbances import NoDisturbance
from study.interfaces import Disturbance, Observation, Planner
from study.metrics import MetricsAccumulator, RunResult
from study.pathing import shared_cache
from study.scenario import Scenario
from study.tasks import TaskSource
from study.types import STREAM_DISTURBANCE, Cell, make_rng


class Simulator:
    def __init__(
        self,
        scenario: Scenario,
        planner: Planner,
        disturbance: Disturbance | None = None,
        record_history: bool = False,
    ) -> None:
        self.scenario = scenario
        self.planner = planner
        self.disturbance = disturbance if disturbance is not None else NoDisturbance()
        self.record_history = record_history

    def _ask_planner(self, obs: Observation) -> tuple[list[Cell], float, str]:
        """Call the planner. Returns (proposed cells, milliseconds taken, status)."""
        n = len(obs.positions)
        wait_everyone = list(obs.positions)
        start = time.perf_counter()
        try:
            raw = self.planner.step(obs)
            elapsed_ms = (time.perf_counter() - start) * 1000.0
        except Exception:
            return wait_everyone, (time.perf_counter() - start) * 1000.0, "error"

        limit = self.scenario.planner_time_limit_ms
        if limit is not None and elapsed_ms > limit:
            return wait_everyone, elapsed_ms, "timeout"
        try:
            proposed = [(int(c[0]), int(c[1])) for c in raw]
        except Exception:
            return wait_everyone, elapsed_ms, "error"
        if len(proposed) != n:
            return wait_everyone, elapsed_ms, "error"
        return proposed, elapsed_ms, "ok"

    def run(self) -> RunResult:
        sc = self.scenario
        positions = sc.start_positions()
        self.disturbance.reset(sc)
        # A disturbance may skew where goals appear (hot spots); it exposes goal_distribution().
        make_dist = getattr(self.disturbance, "goal_distribution", None)
        tasks = TaskSource(sc, make_dist() if callable(make_dist) else None)
        goals = tasks.initial_goals(positions)
        dist_rng = make_rng(sc.seed, STREAM_DISTURBANCE)

        self.planner.reset(sc.grid, list(positions), sc.seed)
        # Untimed preprocessing shared by every planner: distance maps for the first goals.
        shared_cache(sc.grid).warm(goals)

        acc = MetricsAccumulator(
            sc.n_robots, sc.n_steps, sc.warmup_steps, sc.deadlock_window, sc.stall_window
        )
        completion_log: list[tuple[int, int]] = []
        pos_hist = [list(positions)] if self.record_history else None
        goal_hist = [list(goals)] if self.record_history else None
        blocked_hist: list[frozenset[Cell]] | None = [frozenset()] if self.record_history else None
        stalled_hist: list[frozenset[int]] | None = [frozenset()] if self.record_history else None

        for t in range(sc.n_steps):
            effects = self.disturbance.effects(t, positions, dist_rng)
            obs = Observation(
                t=t,
                grid=sc.grid,
                positions=list(positions),
                goals=list(goals),
                blocked=effects.blocked_cells,
                stalled=effects.stalled_robots,
            )
            proposed, planning_ms, status = self._ask_planner(obs)

            for i in effects.stalled_robots:  # broken-down robots cannot move
                proposed[i] = positions[i]

            final, report = resolve_moves(positions, proposed, sc.grid, effects.blocked_cells)
            moved = sum(1 for a, b in zip(positions, final, strict=True) if a != b)
            positions = final

            done: list[int] = []
            for i in range(sc.n_robots):
                if positions[i] == goals[i]:
                    done.append(i)
                    completion_log.append((t + 1, i))
                    goals[i] = tasks.next_goal(i, positions[i])
            completed = len(done)

            acc.record_step(
                t=t,
                completed=completed,
                moved=moved,
                planning_ms=planning_ms,
                report=report,
                status=status,
                any_not_at_goal=any(p != g for p, g in zip(positions, goals, strict=True)),
                completed_robots=done,
            )
            if (
                pos_hist is not None
                and goal_hist is not None
                and blocked_hist is not None
                and stalled_hist is not None
            ):
                pos_hist.append(list(positions))
                goal_hist.append(list(goals))
                blocked_hist.append(effects.blocked_cells)
                stalled_hist.append(effects.stalled_robots)

        return RunResult(
            metrics=acc.finish(),
            grid=sc.grid,
            n_robots=sc.n_robots,
            seed=sc.seed,
            final_positions=list(positions),
            completion_log=completion_log,
            planner_stats=_planner_stats(self.planner),
            position_history=pos_hist,
            goal_history=goal_hist,
            blocked_history=blocked_hist,
            stalled_history=stalled_hist,
        )



def _planner_stats(planner: Planner) -> dict[str, float]:
    """The planner's own counters (replans, failures...), if it offers a ``stats()`` method."""
    stats = getattr(planner, "stats", None)
    return dict(stats()) if callable(stats) else {}
