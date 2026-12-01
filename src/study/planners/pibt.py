"""PIBT: Priority Inheritance with Backtracking (PURPLE, milestone M3): first draft.

Source: Okumura, Machida, Defago, Tamura, "Priority Inheritance with Backtracking for
Iterative Multi-agent Path Finding" (IJCAI-19; journal version in Artificial Intelligence,
2022). This follows Algorithm 1 of the paper (read from its TeX source).

The idea, in plain words
------------------------
No routes are planned. Every step, each robot only picks its NEXT cell.
1. Every robot has a priority number. Robots are handled from highest to lowest.
2. A robot looks at its own cell and its free neighbors, closest to its goal first.
3. If the best cell is empty, it takes it.
4. If another robot is standing there, our robot asks it to move out (priority inheritance:
   the asked robot acts with the asker's priority for this request).
5. If the asked robot cannot move anywhere, it stays, the request fails (backtracking), and
   the asker tries its next best cell. If nothing works, the asker stays.

Priorities: +1 for every step a robot has not reached its goal. When it reaches a goal the
priority drops back to a small unique tie-breaker (epsilon, between 0 and 1). So the robot
that has waited longest wins.

What we changed from the paper (and why)
----------------------------------------
- In our simulator a robot gets its next goal the instant it arrives, so "reached its goal"
  is detected as "its goal changed since last step".
- The unique tie-breakers (epsilon) are a seeded random permutation by default (the paper
  leaves the base choice open). Knob ``tiebreak``: ``random`` | ``id`` | ``distance`` (robots
  farthest from their first goal get the highest epsilon, as in the paper's PIBT+).
- Knob ``stall_memory`` (default off): a robot that has been unable to move for this many steps in
  a row is treated as an obstacle in the distance maps, so robots route AROUND a broken-down
  robot instead of waiting behind it forever. Plain PIBT's greedy rule never takes a detour,
  because staying put looks closer to the goal than any detour.
- Knob ``ties``: among equally good cells the paper prefers cells with nobody in them
  (``empty_first``); ``random`` picks randomly instead.
- ``obs.blocked`` cells are never entered; ``obs.stalled`` robots are fixed in place first.
  The paper does not cover these (they are our disturbances).
- Python recursion: a long chain of "please move" requests recurses deeply, so we raise the
  recursion limit in proportion to the fleet size (3n + 1000).

Known properties (from the paper)
---------------------------------
- Fast: no search, only one step is decided at a time.
- Safe by design: no two robots pick the same cell, and a request never creates a swap.
- Every robot is guaranteed to reach its goal eventually ONLY on graphs where every pair of
  adjacent cells lies on a cycle (e.g. biconnected maps). Dead-end aisles break this, and our
  warehouse has them. So it can get stuck here; we measure how often.
"""

import sys
from collections.abc import Sequence
from dataclasses import dataclass

from study.grid import Grid
from study.interfaces import Observation
from study.pathing import shared_cache
from study.planners import register
from study.types import STREAM_PLANNER, Cell, make_rng

_FAR = 10**9


@dataclass
class _StepState:
    """Scratch space for deciding one time step."""

    obs: Observation
    blocked: frozenset[Cell]  # closed cells plus (optionally) cells of long-stalled robots
    occupant: dict[Cell, int]  # cell -> robot standing there now
    next_cell: list[Cell | None]  # decided next cell per robot (None = not decided yet)
    taken: dict[Cell, int]  # cell -> robot that will be there next step


TIEBREAKS = ("random", "id", "distance")
TIES = ("empty_first", "random")


@register("pibt")
class PIBTPlanner:
    def __init__(
        self, tiebreak: str = "random", ties: str = "empty_first", stall_memory: int | None = None
    ) -> None:
        if tiebreak not in TIEBREAKS or ties not in TIES:
            raise ValueError(f"tiebreak must be in {TIEBREAKS}; ties must be in {TIES}")
        if stall_memory is not None and stall_memory < 1:
            raise ValueError("stall_memory must be at least 1 (or None)")
        self.tiebreak = tiebreak
        self.ties = ties
        self.stall_memory = stall_memory
        self.priority: list[float] = []
        self._decisions = 0
        self._max_chain = 0

    def stats(self) -> dict[str, float]:
        # PIBT recomputes every robot's next move every step: "replans" = robot decisions.
        return {"replans": self._decisions, "max_chain": self._max_chain}

    def reset(self, grid: Grid, starts: Sequence[Cell], seed: int) -> None:
        n = len(starts)
        self.grid = grid
        self._cache = shared_cache(grid)
        self._rng = make_rng(seed, STREAM_PLANNER, 1)
        # Unique tie-breakers in [0, 1). Random: a seeded permutation of 0/n .. (n-1)/n.
        order = [int(k) for k in make_rng(seed, STREAM_PLANNER).permutation(n)]
        if self.tiebreak == "id":
            order = [n - 1 - i for i in range(n)]  # lowest id gets the highest epsilon
        self._epsilon = [k / n for k in order]
        self._epsilon_ready = self.tiebreak != "distance"  # "distance" needs the first goals
        self.priority = list(self._epsilon)
        self._last_goal: list[Cell | None] = [None] * n
        self._stall_streak = [0] * n  # consecutive steps each robot has been unable to move
        self._decisions = 0
        self._max_chain = 0
        self._depth = 0
        sys.setrecursionlimit(max(sys.getrecursionlimit(), 3 * n + 1000))

    def _epsilon_by_distance(self, obs: Observation) -> None:
        """PIBT+ start order: the robot farthest from its goal gets the highest epsilon."""
        n = len(obs.positions)
        far = [
            self._cache.get(g, obs.blocked).get(p, 0)
            for p, g in zip(obs.positions, obs.goals, strict=True)
        ]
        ranked = sorted(range(n), key=lambda i: (far[i], -i))  # nearest first ... farthest last
        for rank, i in enumerate(ranked):
            self._epsilon[i] = rank / n
        self.priority = list(self._epsilon)
        self._epsilon_ready = True

    # ------------------------------------------------------------------ one time step

    def step(self, obs: Observation) -> list[Cell]:
        n = len(obs.positions)
        if not self._epsilon_ready:
            self._epsilon_by_distance(obs)
        self._decisions += n
        self._update_priorities(obs)
        st = _StepState(
            obs=obs,
            blocked=self._effective_blocked(obs),
            occupant={p: i for i, p in enumerate(obs.positions)},
            next_cell=[None] * n,
            taken={},
        )
        for i in obs.stalled:  # a broken-down robot cannot move: its cell is simply taken
            st.next_cell[i] = obs.positions[i]
            st.taken[obs.positions[i]] = i

        for i in sorted(range(n), key=lambda r: -self.priority[r]):  # highest priority first
            if st.next_cell[i] is None:
                self._plan_robot(i, None, st)
        return [c if c is not None else obs.positions[i] for i, c in enumerate(st.next_cell)]

    def _effective_blocked(self, obs: Observation) -> frozenset[Cell]:
        """Closed cells, plus the cells of robots stalled for ``stall_memory`` steps in a row."""
        if self.stall_memory is None:
            return obs.blocked
        for i in range(len(obs.positions)):
            self._stall_streak[i] = self._stall_streak[i] + 1 if i in obs.stalled else 0
        stuck = {
            obs.positions[i] for i, k in enumerate(self._stall_streak) if k >= self.stall_memory
        }
        return obs.blocked | stuck if stuck else obs.blocked

    def _update_priorities(self, obs: Observation) -> None:
        for i, goal in enumerate(obs.goals):
            if self._last_goal[i] != goal:  # new goal = it just arrived (or the very first step)
                self.priority[i] = self._epsilon[i]
            else:
                self.priority[i] += 1  # still travelling: priority grows by one each step
            self._last_goal[i] = goal

    def _plan_robot(self, i: int, asker: int | None, st: _StepState) -> bool:
        """The paper's PIBT(a_i, a_j). True = robot ``i`` found a next cell ("valid")."""
        self._depth += 1
        self._max_chain = max(self._max_chain, self._depth)
        try:
            return self._try_cells(i, asker, st)
        finally:
            self._depth -= 1

    def _try_cells(self, i: int, asker: int | None, st: _StepState) -> bool:
        obs = st.obs
        here = obs.positions[i]
        dist = self._cache.get(obs.goals[i], st.blocked)
        candidates = [here, *(n for n in self.grid.neighbors(here) if n not in st.blocked)]
        # Closest to the goal first; among equals, prefer cells with nobody in them.
        if self.ties == "random":
            candidates.sort(key=lambda c: (dist.get(c, _FAR), self._rng.random()))
        else:
            candidates.sort(key=lambda c: (dist.get(c, _FAR), c in st.occupant))

        for cell in candidates:
            if cell in st.taken:  # someone already claimed it (vertex conflict)
                continue
            if asker is not None and obs.positions[asker] == cell:  # would swap with the asker
                continue
            st.next_cell[i] = cell
            st.taken[cell] = i
            blocker = st.occupant.get(cell)
            if blocker is not None and blocker != i and st.next_cell[blocker] is None:
                if not self._plan_robot(blocker, i, st):  # ask the blocker to move; it can't
                    continue  # (it stayed, so the cell is its) -> try our next best cell
            return True

        st.next_cell[i] = here  # nothing worked: stay put, tell the asker we failed
        st.taken[here] = i
        return False
