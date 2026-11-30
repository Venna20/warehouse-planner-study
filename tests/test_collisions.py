import numpy as np

from study.collisions import is_legal_move, resolve_moves
from study.grid import Grid
from study.maps import open_map, warehouse_map

G = Grid.from_ascii(
    [
        ".....",
        "..#..",
        ".....",
    ]
)


def test_no_conflict_everyone_moves():
    final, rep = resolve_moves([(0, 0), (4, 2)], [(1, 0), (3, 2)], G)
    assert final == [(1, 0), (3, 2)]
    assert (rep.collisions, rep.illegal_moves, rep.cancelled_moves) == (0, 0, 0)


def test_vertex_conflict_cancels_both_and_counts_once():
    final, rep = resolve_moves([(0, 0), (2, 0)], [(1, 0), (1, 0)], G)
    assert final == [(0, 0), (2, 0)]
    assert (rep.collisions, rep.vertex_conflicts, rep.swap_conflicts) == (1, 1, 0)


def test_three_robots_into_one_cell_is_one_event():
    final, rep = resolve_moves([(0, 0), (2, 0), (1, 2)], [(1, 0), (1, 0), (1, 0)], G)
    assert final == [(0, 0), (2, 0), (1, 2)]
    assert rep.collisions == 1


def test_swap_conflict():
    final, rep = resolve_moves([(0, 0), (1, 0)], [(1, 0), (0, 0)], G)
    assert final == [(0, 0), (1, 0)]
    assert (rep.collisions, rep.swap_conflicts, rep.vertex_conflicts) == (1, 1, 0)


def test_move_into_staying_robot():
    final, rep = resolve_moves([(0, 0), (1, 0)], [(1, 0), (1, 0)], G)
    assert final == [(0, 0), (1, 0)]
    assert (rep.collisions, rep.vertex_conflicts) == (1, 1)


def test_following_is_allowed():
    final, rep = resolve_moves([(0, 0), (1, 0)], [(1, 0), (2, 0)], G)
    assert final == [(1, 0), (2, 0)]
    assert rep.collisions == 0 and rep.cancelled_moves == 0


def test_long_train_following_is_allowed():
    pos = [(i, 0) for i in range(5)]
    final, rep = resolve_moves(pos, [(i + 1, 0) for i in range(4)] + [(4, 1)], G)
    assert final == [(i + 1, 0) for i in range(4)] + [(4, 1)]
    assert rep.collisions == 0


def test_rotation_cycle_is_allowed():
    g = open_map(2, 2)
    pos = [(0, 0), (1, 0), (1, 1), (0, 1)]
    final, rep = resolve_moves(pos, [(1, 0), (1, 1), (0, 1), (0, 0)], g)
    assert final == [(1, 0), (1, 1), (0, 1), (0, 0)] and rep.collisions == 0


def test_illegal_move_kinds():
    # wall, out of bounds, too far (jump of 2), diagonal
    pos = [(1, 1), (0, 0), (4, 2), (3, 0)]
    prop = [(2, 1), (-1, 0), (2, 2), (4, 1)]  # wall, out of bounds, 2-cell jump, diagonal
    final, rep = resolve_moves(pos, prop, G)
    assert final == pos
    assert rep.illegal_moves == 4 and rep.collisions == 0


def test_blocked_cell_cannot_be_entered_but_waiting_in_it_is_fine():
    blocked = frozenset({(1, 0)})
    final, rep = resolve_moves([(0, 0), (1, 1)], [(1, 0), (1, 1)], G, blocked)
    assert final == [(0, 0), (1, 1)] and rep.illegal_moves == 1
    # a robot already standing on a cell that became blocked may wait, and may leave
    final, rep = resolve_moves([(1, 0)], [(1, 0)], G, blocked)
    assert final == [(1, 0)] and rep.illegal_moves == 0
    final, rep = resolve_moves([(1, 0)], [(2, 0)], G, blocked)
    assert final == [(2, 0)] and rep.illegal_moves == 0


def test_cancellation_cascade_terminates_and_is_conflict_free():
    # 0 and 1 collide head-on at (2,0) -> cancelled; 2 follows into 1's cell => now blocked;
    # 3 follows 2 => blocked as well.
    g = open_map(6, 1)
    pos = [(0, 0), (3, 0), (4, 0), (5, 0)]
    prop = [(1, 0), (2, 0), (3, 0), (4, 0)]  # no conflict at all: a following train
    final, rep = resolve_moves(pos, prop, g)
    assert final == prop and rep.collisions == 0

    pos = [(1, 0), (3, 0), (4, 0), (5, 0)]
    prop = [(2, 0), (2, 0), (3, 0), (4, 0)]  # 0 and 1 both enter (2,0); 2 and 3 follow 1
    final, rep = resolve_moves(pos, prop, g)
    assert final == pos  # the whole chain stalls
    assert rep.collisions == 1  # the cascade is not counted as new collisions
    assert rep.cancelled_moves == 4


def test_property_final_positions_always_conflict_free():
    rng = np.random.default_rng(123)
    grids = [open_map(6, 6), warehouse_map(15, 9, block_w=3, block_h=2), G]
    for _ in range(600):
        grid = grids[int(rng.integers(len(grids)))]
        n = int(rng.integers(1, min(25, grid.n_free) + 1))
        idx = rng.choice(grid.n_free, size=n, replace=False)
        pos = [grid.free_cells[int(i)] for i in idx]
        blocked = frozenset(
            grid.free_cells[int(i)] for i in rng.choice(grid.n_free, size=3, replace=False)
        )
        prop = []
        for p in pos:
            r = rng.random()
            if r < 0.15:  # garbage target, possibly illegal
                gx = int(rng.integers(-1, grid.width + 1))
                gy = int(rng.integers(-1, grid.height + 1))
                prop.append((gx, gy))
            elif r < 0.25:
                prop.append(p)
            else:
                dx, dy = [(1, 0), (-1, 0), (0, 1), (0, -1)][int(rng.integers(4))]
                prop.append((p[0] + dx, p[1] + dy))
        final, rep = resolve_moves(pos, prop, grid, blocked)
        assert len(set(final)) == n  # nobody shares a cell
        assert all(grid.passable(c) for c in final)  # nobody in a wall
        for p, f in zip(pos, final, strict=True):
            assert is_legal_move(p, f, grid, frozenset()) or f == p
            assert f not in blocked or f == p  # only allowed to "be" in a blocked cell by waiting
        assert rep.collisions == rep.vertex_conflicts + rep.swap_conflicts
