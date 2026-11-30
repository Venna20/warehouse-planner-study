import pytest

from study.grid import Grid

ROWS = [
    "...#",
    ".#..",
    "....",
]


def test_from_ascii_parses_walls_and_size():
    g = Grid.from_ascii(ROWS)
    assert (g.width, g.height) == (4, 3)
    assert g.walls == frozenset({(3, 0), (1, 1)})
    assert g.n_free == 10
    assert g.to_ascii() == ROWS


def test_free_cells_sorted():
    g = Grid.from_ascii(ROWS)
    assert g.free_cells == sorted(g.free_cells)
    assert g.free_cells[0] == (0, 0)


def test_bounds_and_passable():
    g = Grid.from_ascii(ROWS)
    assert g.in_bounds((3, 2)) and not g.in_bounds((4, 0)) and not g.in_bounds((0, -1))
    assert g.passable((0, 0))
    assert not g.passable((1, 1))  # wall
    assert not g.passable((9, 9))  # out of bounds


def test_neighbors_exclude_walls_bounds_and_self():
    g = Grid.from_ascii(ROWS)
    assert set(g.neighbors((0, 0))) == {(1, 0), (0, 1)}
    assert set(g.neighbors((2, 1))) == {(2, 0), (3, 1), (2, 2)}  # (1,1) is a wall
    assert (2, 1) not in g.neighbors((2, 1))


def test_connectivity():
    assert Grid.from_ascii(ROWS).is_connected()
    split = Grid.from_ascii(["..#..", "..#.."])
    assert not split.is_connected()
    assert not Grid(2, 2, walls=[(0, 0), (1, 0), (0, 1), (1, 1)]).is_connected()  # empty


def test_bad_inputs():
    with pytest.raises(ValueError):
        Grid.from_ascii(["..", "."])
    with pytest.raises(ValueError):
        Grid.from_ascii(["..x"])
    with pytest.raises(ValueError):
        Grid(2, 2, walls=[(5, 5)])
    with pytest.raises(ValueError):
        Grid(0, 3)
