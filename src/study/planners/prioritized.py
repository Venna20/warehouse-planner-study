"""Prioritized planning (PURPLE, milestone M2).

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
window ended), or when something broke the path. Robots that do not need to replan keep their
reservations.

Knobs (all tunable, see docs/DECISIONS.md)
------------------------------------------
- ``window``      how many steps ahead we plan. Short = cheap but short-sighted.
- ``priority``    who plans first: ``id`` (lowest id), ``starved`` (waited longest since its last
                  goal), ``far`` (farthest from its goal), ``near`` (closest), ``random``.
- ``max_retries`` if a robot finds no path, bump it to the front and redo, this many times.
- ``hold``        after a stored path ends, how many more steps its last cell stays reserved
                  (the robot is assumed to wait there). ``None`` = forever, which is safest but
                  makes robots whose window ended mid-aisle block everyone else.
- ``rule``        replan rule when a robot stalls (see ``study.replan``): local_wait, affected,
                  all, periodic (with ``period``).
- ``scope``       ``stale`` (default): only robots whose path ran out replan; the rest keep their
                  committed paths. ``all``: whenever ANY robot needs a plan, everyone replans
                  together in priority order. Costs more compute but leaves no old committed
                  paths to box other robots in.
- ``shorten``     if no full-length path exists, retry with a half-length window, then a
                  quarter... down to one step (the robot replans soon anyway). Counted in
                  ``shortened``.
- ``budget_ms``   optional "anytime" limit: when the time for one step is used up, robots not yet
                  planned just wait (counted in ``budget_skips``).

Known limits
------------
Prioritized planning is incomplete: a robot can find no path at all (``plan_failures``). It then
waits and the collision checker settles any clash. We count these so we can see how often.
"""

import heapq
import time
from collections.abc import Sequence
from dataclasses import dataclass

from study.grid import Grid
from study.interfaces import ALL, Observation
from study.pathing import shared_cache
from study.planners import register
from study.replan import Event, make_rule
from study.types import STREAM_PLANNER, Cell, make_rng

_FAR = 10**9  # "very far / never" for distances and times
PRIORITY_RULES = ("id", "starved", "far", "near", "random")


@dataclass
class _Plan:
    cells: list[Cell]  # cells[k] is where the robot should be at time t0 + k
    t0: int
    goal: Cell  # the goal this plan was made for


class _Reservations:
    """Who is where, when. Built fresh each time some robots need to replan."""

    def __init__(self, hold: int | None = None) -> None:
        self.hold = hold
        self.vertex: set[tuple[Cell, int]] = set()  # (cell, time) is taken
        self.edges: set[tuple[Cell, Cell, int]] = set()  # someone moves src->dst between t and t+1
        self.parked_from: dict[Cell, int] = {}  # from this time on, a robot sits in the cell

    def add_path(self, cells: Sequence[Cell], t0: int) -> None:
        for k, cell in enumerate(cells):
            self.vertex.add((cell, t0 + k))
            if k + 1 < len(cells) and cells[k + 1] != cell:
                self.edges.add((cell, cells[k + 1], t0 + k))
        # After its path ends the robot is assumed to stay put (it replans when it does move).
        last, end = cells[-1], t0 + len(cells) - 1
        if self.hold is None:
            self.parked_from[last] = min(self.parked_from.get(last, _FAR), end)
        else:
            self.vertex.update((last, end + h) for h in range(1, self.hold + 1))

    def can_move(self, src: Cell, dst: Cell, tau: int) -> bool:
        """May a robot go src -> dst between time tau and tau + 1?"""
        if (dst, tau + 1) in self.vertex:  # two robots would end in the same cell
            return False
        if self.parked_from.get(dst, _FAR) <= tau + 1:  # someone is sitting there
            return False
        return (dst, src, tau) not in self.edges  # would swap places with someone


@register("prioritized")
class PrioritizedPlanner:
    def __init__(
        self,
        window: int = 16,
        max_retries: int = 5,
        priority: str = "id",
        rule: str = "affected",
        period: int = 10,
        budget_ms: float | None = None,
        hold: int | None = None,
        shorten: bool = True,
        scope: str = "stale",
    ) -> None:
        if window < 1 or max_retries < 0 or (hold is not None and hold < 0):
            raise ValueError("window must be >= 1, max_retries >= 0 and hold >= 0 (or None)")
        if priority not in PRIORITY_RULES:
            raise ValueError(f"priority must be one of {PRIORITY_RULES}")
        if scope not in ("stale", "all"):
            raise ValueError("scope must be 'stale' or 'all'")
        if budget_ms is not None and budget_ms <= 0:
            raise ValueError("budget_ms must be positive or None")
        self.window = window
        self.max_retries = max_retries
        self.priority = priority
        self.rule = make_rule(rule, period)
        self.budget_ms = budget_ms
        self.hold = hold
        self.shorten = shorten
        self.scope = scope
        self.plans: list[_Plan | None] = []
        self._zero_counters()

    def _zero_counters(self) -> None:
        self.replans = 0  # single-robot searches run
        self.shortened = 0  # searches that had to settle for a shorter window
        self.retries = 0  # rounds redone because a robot found no path (priority bump)
        self.plan_failures = 0  # searches that found no path even after retries
        self.budget_skips = 0  # robots left waiting because the step's time budget ran out
        self.forced_waits = 0  # robots told to wait a step (stalled, or about to hit a stalled one)
        self.replan_rounds = 0  # steps in which at least one robot was replanned

    def stats(self) -> dict[str, float]:
        return {
            "replans": self.replans,
            "shortened": self.shortened,
            "retries": self.retries,
            "plan_failures": self.plan_failures,
            "budget_skips": self.budget_skips,
            "forced_waits": self.forced_waits,
            "replan_rounds": self.replan_rounds,
        }

    def reset(self, grid: Grid, starts: Sequence[Cell], seed: int) -> None:
        self.grid = grid
        self._cache = shared_cache(grid)
        self.plans = [None] * len(starts)
        self._goal: list[Cell | None] = [None] * len(starts)
        self._goal_since = [0] * len(starts)  # step at which the current goal was given
        self._prev_blocked: frozenset[Cell] = frozenset()
        self._rng = make_rng(seed, STREAM_PLANNER)
        self._zero_counters()

    # ------------------------------------------------------------------ one time step

    def step(self, obs: Observation) -> list[Cell]:
        t0 = time.perf_counter()
        n = len(obs.positions)
        for i, goal in enumerate(obs.goals):
            if self._goal[i] != goal:
                self._goal[i], self._goal_since[i] = goal, obs.t

        stalled = obs.stalled
        mandatory = {i for i in range(n) if i not in stalled and self._needs_replan(i, obs)}
        events = self._events(obs, mandatory)
        extra = self.rule.should_replan(obs.t, obs, events)
        if extra is ALL:
            wanted = set(range(n)) - stalled
        else:
            assert isinstance(extra, set)
            wanted = mandatory | (extra - stalled)

        if self.scope == "all" and wanted:  # someone needs a plan: replan the whole fleet together
            wanted = set(range(n)) - stalled

        # Safety first: stalled robots wait; robots about to bump into one wait too unless the
        # rule chose to replan them.
        imminent = {e.robot for e in events if e.kind == "threatened" and e.imminent}
        waiters = set(stalled) | {r for r in imminent if r is not None and r not in wanted}
        for i in waiters:
            pos = obs.positions[i]
            self.plans[i] = _Plan([pos, pos], obs.t, obs.goals[i])
        self.forced_waits += len(waiters)

        if wanted:
            self.replan_rounds += 1
            self._replan(sorted(wanted), obs, t0)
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

    def _events(self, obs: Observation, mandatory: set[int]) -> list[Event]:
        """What changed this step, in the vocabulary of ``study.replan``."""
        events = [Event("stalled", i, obs.positions[i]) for i in sorted(obs.stalled)]
        events += [Event("blocked", None, c) for c in sorted(obs.blocked - self._prev_blocked)]
        self._prev_blocked = obs.blocked
        if obs.stalled:
            stalled_cells = {obs.positions[i] for i in obs.stalled}
            for j, plan in enumerate(self.plans):
                if plan is None or j in obs.stalled or j in mandatory:
                    continue
                k = obs.t - plan.t0
                for offset, cell in enumerate(plan.cells[k + 1 : k + 1 + self.window]):
                    if cell in stalled_cells:
                        events.append(Event("threatened", j, cell, imminent=offset == 0))
                        break
        return events

    # ------------------------------------------------------------------ ordering and planning

    def _priority_order(self, robots: list[int], obs: Observation) -> list[int]:
        """Who plans first (and so gets the best routes)."""
        if self.priority == "id":
            return sorted(robots)
        if self.priority == "starved":  # waited longest since its last goal goes first
            return sorted(robots, key=lambda i: (self._goal_since[i], i))
        if self.priority == "random":
            draws = self._rng.random(len(robots))
            return [r for _, r in sorted(zip(draws.tolist(), sorted(robots), strict=True))]

        def left(i: int) -> int:
            return self._cache.get(obs.goals[i], obs.blocked).get(obs.positions[i], _FAR)

        sign = -1 if self.priority == "far" else 1
        return sorted(robots, key=lambda i: (sign * left(i), i))

    def _base_reservations(self, stale: set[int], obs: Observation) -> _Reservations:
        """Reservations of robots that keep their plan (they are not replanning now)."""
        table = _Reservations(self.hold)
        for j, plan in enumerate(self.plans):
            if j not in stale and plan is not None:
                table.add_path(plan.cells[obs.t - plan.t0 :], obs.t)
        return table

    def _over_budget(self, started: float) -> bool:
        if self.budget_ms is None:
            return False
        return (time.perf_counter() - started) * 1000 > self.budget_ms

    def _replan(self, stale: list[int], obs: Observation, started: float) -> None:
        """Plan the stale robots one by one, in priority order.

        If a robot finds no path at all, bump it to the front and redo the round (up to
        ``max_retries`` times). After that it just waits and ``plan_failures`` goes up.
        """
        order = self._priority_order(stale, obs)
        stale_set = set(stale)
        new_plans: dict[int, _Plan] = {}
        for attempt in range(self.max_retries + 1):
            last_try = attempt == self.max_retries
            table = self._base_reservations(stale_set, obs)
            new_plans = {}
            failed: int | None = None
            for i in order:
                start, goal = obs.positions[i], obs.goals[i]
                cells: list[Cell] | None
                if self._over_budget(started):  # out of time: leave the rest waiting
                    self.budget_skips += 1
                    cells = [start, start]
                else:
                    cells = self._search_shortening(start, goal, obs.t, table, obs.blocked)
                    self.replans += 1
                    if cells is None and not last_try and not self._over_budget(started):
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

    def _can_hold(self, cell: Cell, time: int, table: _Reservations) -> bool:
        """Could a robot stand in ``cell`` from ``time`` for the next ``hold`` steps?

        Without this check a path can end in a cell another robot's committed path enters one
        step later, leaving the robot boxed in with no legal move.
        """
        if self.hold is None:  # "parked forever" reserves the cell itself, so it is safe
            return True
        return all((cell, time + h) not in table.vertex for h in range(1, self.hold + 1))

    def _search_shortening(
        self, start: Cell, goal: Cell, t: int, table: _Reservations, blocked: frozenset[Cell]
    ) -> list[Cell] | None:
        """Full window first; if that finds nothing, try half, quarter... down to one step."""
        window = self.window
        while True:
            cells = self._search(start, goal, t, table, blocked, window)
            if cells is not None or not self.shorten:
                return cells
            if window == 1:  # last resort: accept a path end where the robot cannot keep waiting
                return self._search(start, goal, t, table, blocked, 1, require_hold=False)
            window = max(1, window // 2)
            self.shortened += 1

    def _search(
        self,
        start: Cell,
        goal: Cell,
        t: int,
        table: _Reservations,
        blocked: frozenset[Cell],
        window: int,
        require_hold: bool = True,
    ) -> list[Cell] | None:
        """Best path of at most ``window`` steps (given) that respects every reservation.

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
            if (cell == goal or dt == window) and (
                not require_hold or self._can_hold(cell, t + dt, table)
            ):
                path = [cell]
                node = parent[(cell, dt)]
                while node is not None:
                    path.append(node[0])
                    node = parent[node]
                return path[::-1]
            if dt == window:  # a path end that cannot keep waiting is no good: drop it
                continue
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
