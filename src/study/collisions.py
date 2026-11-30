"""The collision checker and resolver (GRAY). Every chart depends on this being right.

Given where robots are and where they ask to go, return where they actually end up, plus a
count of what went wrong. Counting rules are documented in docs/DECISIONS.md.

- illegal move: not a wait or a 4-neighbor step, out of bounds, into a wall, into a blocked cell.
- vertex conflict: two or more robots end in the same cell (including moving into a cell where
  another robot stays).
- swap conflict: two robots exchange cells.
- "following" (A moves into the cell B is leaving, B moves elsewhere) is allowed.
"""

from collections.abc import Sequence
from dataclasses import dataclass

from study.grid import Grid
from study.types import Cell, is_wait_or_adjacent


@dataclass(frozen=True)
class CollisionReport:
    collisions: int = 0  # vertex_conflicts + swap_conflicts (first detection round only)
    illegal_moves: int = 0
    vertex_conflicts: int = 0
    swap_conflicts: int = 0
    cancelled_moves: int = 0  # robots forced to stay (illegal or conflicting)


def is_legal_move(src: Cell, dst: Cell, grid: Grid, blocked: frozenset[Cell]) -> bool:
    """Can a robot go from ``src`` to ``dst`` in one step? (Waiting is always legal.)"""
    if dst == src:
        return True
    return is_wait_or_adjacent(src, dst) and grid.passable(dst) and dst not in blocked


def resolve_moves(
    positions: Sequence[Cell],
    proposed: Sequence[Cell],
    grid: Grid,
    blocked: frozenset[Cell] = frozenset(),
) -> tuple[list[Cell], CollisionReport]:
    """Return ``(final_positions, report)``.

    Robots involved in a conflict are made to stay, then everything is re-checked, because
    cancelling one move can create a new conflict (someone now moves into a staying robot).
    Every round cancels at least one moving robot, so the loop always ends.
    """
    n = len(positions)
    if len(proposed) != n:
        raise ValueError("positions and proposed must have the same length")
    at_cell = {p: i for i, p in enumerate(positions)}
    if len(at_cell) != n:
        raise ValueError("two robots start the step in the same cell")

    final = list(proposed)
    illegal = cancelled = 0
    for i in range(n):
        if not is_legal_move(positions[i], proposed[i], grid, blocked):
            illegal += 1
            cancelled += 1
            final[i] = positions[i]

    vertex = swap = 0
    first_round = True
    for _ in range(n + 1):  # a round that finds conflicts cancels >= 1 robot, so <= n rounds
        involved: set[int] = set()

        by_cell: dict[Cell, list[int]] = {}
        for i, cell in enumerate(final):
            by_cell.setdefault(cell, []).append(i)
        n_vertex = 0
        for group in by_cell.values():
            if len(group) > 1:
                n_vertex += 1
                involved.update(group)

        n_swap = 0
        for i in range(n):
            if final[i] == positions[i]:
                continue
            j = at_cell.get(final[i])  # robot currently standing where i wants to go
            if j is not None and j > i and final[j] == positions[i]:
                n_swap += 1
                involved.update((i, j))

        if not involved:
            break
        if first_round:
            vertex, swap = n_vertex, n_swap
            first_round = False
        for i in involved:
            if final[i] != positions[i]:
                final[i] = positions[i]
                cancelled += 1
    else:  # pragma: no cover - would mean the termination argument is wrong
        raise RuntimeError("collision resolution did not terminate")

    return final, CollisionReport(
        collisions=vertex + swap,
        illegal_moves=illegal,
        vertex_conflicts=vertex,
        swap_conflicts=swap,
        cancelled_moves=cancelled,
    )
