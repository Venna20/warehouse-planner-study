"""Shortest-distance maps (GRAY).

A *distance map* answers "how many steps from cell C to the goal?" for every cell C at once.
Planners use it to ask "which neighbor is closer to my goal?" without searching again.
"""

import weakref
from collections import OrderedDict, deque
from collections.abc import Iterable

from study.grid import Grid
from study.types import Cell

DistanceMap = dict[Cell, int]


def bfs_distance_map(grid: Grid, goal: Cell, blocked: frozenset[Cell] = frozenset()) -> DistanceMap:
    """Steps to ``goal`` from every reachable cell (breadth-first search outward from the goal).

    Cells in ``blocked`` are treated like walls. Unreachable cells are simply absent.
    """
    if not grid.passable(goal) or goal in blocked:
        return {}
    dist: DistanceMap = {goal: 0}
    queue = deque([goal])
    while queue:
        cell = queue.popleft()
        d = dist[cell] + 1
        for n in grid.neighbors(cell):
            if n not in dist and n not in blocked:
                dist[n] = d
                queue.append(n)
    return dist


class DistanceMapCache:
    """Remembers distance maps keyed on ``(goal, blocked)``; least recently used are dropped."""

    def __init__(self, grid: Grid, max_size: int = 8192) -> None:
        self.grid = grid
        self.max_size = max_size
        self._maps: OrderedDict[tuple[Cell, frozenset[Cell]], DistanceMap] = OrderedDict()
        self.hits = 0
        self.misses = 0

    def get(self, goal: Cell, blocked: frozenset[Cell] = frozenset()) -> DistanceMap:
        key = (goal, blocked)
        found = self._maps.get(key)
        if found is not None:
            self.hits += 1
            self._maps.move_to_end(key)
            return found
        self.misses += 1
        found = bfs_distance_map(self.grid, goal, blocked)
        self._maps[key] = found
        if len(self._maps) > self.max_size:
            self._maps.popitem(last=False)
        return found

    def warm(self, goals: "Iterable[Cell]") -> None:
        """Pre-compute maps for these goals (untimed preprocessing, like heuristic tables)."""
        for goal in goals:
            self.get(goal)


_shared: "weakref.WeakKeyDictionary[Grid, DistanceMapCache]" = weakref.WeakKeyDictionary()


def shared_cache(grid: Grid) -> DistanceMapCache:
    """The one cache for this grid, shared by the simulator and every planner."""
    cache = _shared.get(grid)
    if cache is None:
        cache = DistanceMapCache(grid)
        _shared[grid] = cache
    return cache
