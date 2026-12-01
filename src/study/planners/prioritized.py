"""Prioritized planning (PURPLE, milestone M2): first draft.

The idea, in plain words
------------------------
Robots are ranked. Rank 1 plans its route first. Rank 2 plans a route that avoids the cells
rank 1 has *reserved* at specific times. Rank 3 avoids both. And so on. Lower ranks give way.

A reservation is "cell (x, y) at time t belongs to robot A". Searching over cell AND time is
called space-time search. We use A* for it: a search that tries the most promising moves first,
guided by the BFS distance map ("how far is this cell from my goal?").

How it fits our one-step interface
----------------------------------
Each robot keeps a stored path for the next ``window`` steps. ``step`` just hands out the next
cell of that path. A robot only replans when its path is used up (it reached its goal or its
window ended), or when something broke the path (it was pushed off it, or a cell on it got
blocked). Robots that do not need to replan keep their reservations.

Choices that can be tuned later (see docs/DECISIONS.md)
-------------------------------------------------------
- ``window``: how many steps ahead we plan. Short = cheap but short-sighted.
- priority order (``_priority_order``): first draft is simply by robot id.

Known limits of this first draft
--------------------------------
- Not complete: if a robot finds no path, it is bumped to the front and the round is redone
  (``max_retries`` times). If that still fails it waits (``plan_failures``) and the collision
  checker settles any clash. We count both so we can see how often it happens.
- Ignores ``obs.stalled`` (disturbances come in M5).
"""

import heapq
from collections.abc import Sequence
from dataclasses import dataclass

from study.grid import Grid
from study.interfaces import Observation
from study.pathing import shared_cache
from study.planners import register
from study.types import Cell

_FAR = 10**9  # "very far / never" for distances and times


@dataclass
class _Plan:
    cells: list[Cell]  # cells[k] is where the robot should be at time t0 + k
    t0: int
    goal: Cell  # the goal this plan was made for


class _Reservations:
    """Who is where, when. Built fresh each time some robots need to replan."""

    def __init__(self) -> None:
        self.vertex: set[tuple[Cell, int]] = set()  # (cell, time) is taken
        self.edges: set[tuple[Cell, Cell, int]] = set()  # someone moves src->dst between t and t+1
        self.parked_from: dict[Cell, int] = {}  # from this time on, a robot sits in the cell

    def add_path(self, cells: Sequence[Cell], t0: int) -> None:
        for k, cell in enumerate(cells):
            self.vertex.add((cell, t0 + k))
            if k + 1 < len(cells) and cells[k + 1] != cell:
                self.edges.add((cell, cells[k + 1], t0 + k))
        # After its path ends the robot is assumed to stay put (it replans when it does move).
        last = cells[-1]
        self.parked_from[last] = min(self.parked_from.get(last, _FAR), t0 + len(cells) - 1)

    def can_move(self, src: Cell, dst: Cell, tau: int) -> bool:
        """May a robot go src -> dst between time tau and tau + 1?"""
        if (dst, tau + 1) in self.vertex:  # two robots would end in the same cell
            return False
        if self.parked_from.get(dst, _FAR) <= tau + 1:  # someone is sitting there
            return False
        return (dst, src, tau) not in self.edges  # would swap places with someone


@register("prioritized")
class PrioritizedPlanner:
    def __init__(self, window: int = 16, max_retries: int = 5) -> None:
        if window < 1 or max_retries < 0:
            raise ValueError("window must be >= 1 and max_retries >= 0")
        self.window = window
        self.max_retries = max_retries
        self.plans: list[_Plan | None] = []
        # Counters for analysis (not part of the scoring):
        self.replans = 0  # how many single-robot searches were run
        self.retries = 0  # rounds redone because a robot found no path (priority bump)
        self.plan_failures = 0  # searches that found no path at all

    def reset(self, grid: Grid, starts: Sequence[Cell], seed: int) -> None:
        self.grid = grid
        self._cache = shared_cache(grid)
        self.plans = [None] * len(starts)
        self.replans = 0
        self.retries = 0
        self.plan_failures = 0

    # ------------------------------------------------------------------ one time step

    def step(self, obs: Observation) -> list[Cell]:
        stale = [i for i in range(len(obs.positions)) if self._needs_replan(i, obs)]
        if stale:
            self._replan(stale, obs)
        out: list[Cell] = []
        for plan in self.plans:
            assert plan is not None
            out.append(plan.cells[obs.t - plan.t0 + 1])
        return out

    def _needs_replan(self, i: int, obs: Observation) -> bool:
        plan = self.plans[i]
        if plan is None:
            return True
        k = obs.t - plan.t0
        return (
            k >= len(plan.cells) - 1  # path used up: no next cell
            or plan.goal != obs.goals[i]  # got a new goal
            or plan.cells[k] != obs.positions[i]  # not where the plan said (pushed off the path)
            or any(c in obs.blocked for c in plan.cells[k + 1 :])  # a cell ahead got blocked
        )

    def _priority_order(self, robots: list[int], obs: Observation) -> list[int]:
        """Who plans first (and so gets the best routes). First draft: lowest id first."""
        return sorted(robots)

    def _base_reservations(self, stale: set[int], obs: Observation) -> _Reservations:
        """Reservations of robots that keep their old plan (they are not replanning)."""
        table = _Reservations()
        for j, plan in enumerate(self.plans):
            if j not in stale and plan is not None:
                table.add_path(plan.cells[obs.t - plan.t0 :], obs.t)
        return table

    def _replan(self, stale: list[int], obs: Observation) -> None:
        """Plan the stale robots one by one, in priority order.

        If a robot finds no path at all, bump it to the front and redo the round (up to
        ``max_retries`` times). After that it just waits and ``plan_failures`` goes up.
        """
        order = self._priority_order(stale, obs)
        for attempt in range(self.max_retries + 1):
            last_try = attempt == self.max_retries
            table = self._base_reservations(set(stale), obs)
            new_plans: dict[int, _Plan] = {}
            failed: int | None = None
            for i in order:
                start, goal = obs.positions[i], obs.goals[i]
                cells = self._search(start, goal, obs.t, table, obs.blocked)
                self.replans += 1
                if cells is None and not last_try:
                    failed = i
                    break
                if cells is None:
                    self.plan_failures += 1
                if cells is None or len(cells) < 2:
                    cells = [start, start]  # no path, or already on the goal: wait a step
                new_plans[i] = _Plan(cells, obs.t, goal)
                table.add_path(cells, obs.t)
            if failed is None:
                break
            self.retries += 1
            order = [failed] + [i for i in order if i != failed]
        for i, plan in new_plans.items():
            self.plans[i] = plan

    # ------------------------------------------------------------------ space-time A*

    def _search(
        self, start: Cell, goal: Cell, t: int, table: _Reservations, blocked: frozenset[Cell]
    ) -> list[Cell] | None:
        """Best path of at most ``window`` steps that respects every reservation.

        State = (cell, steps taken). Stop at the goal, or when the window is full (then the
        cheapest-looking state is the one closest to the goal). Returns the cells visited,
        starting with ``start``; None if every move is blocked.
        """
        dist = self._cache.get(goal, blocked)
        h0 = dist.get(start, _FAR)
        parent: dict[tuple[Cell, int], tuple[Cell, int] | None] = {(start, 0): None}
        heap = [(h0, h0, 0, start, 0)]  # (f = steps + distance left, h, tie-breaker, cell, steps)
        seq = 0
        while heap:
            _, _, _, cell, dt = heapq.heappop(heap)
            if cell == goal or dt == self.window:
                path = [cell]
                node = parent[(cell, dt)]
                while node is not None:
                    path.append(node[0])
                    node = parent[node]
                return path[::-1]
            for nxt in (cell, *self.grid.neighbors(cell)):
                key = (nxt, dt + 1)
                if key in parent or (nxt != cell and nxt in blocked):
                    continue
                if not table.can_move(cell, nxt, t + dt):
                    continue
                parent[key] = (cell, dt)
                h = dist.get(nxt, _FAR)
                seq += 1
                heapq.heappush(heap, (dt + 1 + h, h, seq, nxt, dt + 1))
        return None
