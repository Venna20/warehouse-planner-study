from pathlib import Path

import pytest

from study.maps import density_to_n_robots, load_movingai_map, open_map, warehouse_map

SAMPLE = Path(__file__).parent / "sample.map"


def test_open_map_has_no_walls():
    g = open_map(5, 4)
    assert g.n_free == 20 and not g.walls


def test_warehouse_small_hand_checked():
    # 7x5, blocks 3x1, aisle 1: interior x=1..5, y=1..3. One block row at y=1 (x=1..3),
    # next block would start at x=5 and need to end at x=7 > 6, so it does not fit.
    g = warehouse_map(7, 5, block_w=3, block_h=1, aisle_w=1)
    assert g.walls == frozenset({(1, 1), (2, 1), (3, 1), (1, 3), (2, 3), (3, 3)})
    assert g.is_connected()


def test_warehouse_default_is_connected_with_expected_free_cells():
    g = warehouse_map()
    assert (g.width, g.height) == (33, 21)
    assert g.is_connected()
    # 4 x 5 blocks of 7x3 = 420 wall cells out of 693.
    assert len(g.walls) == 4 * 5 * 7 * 3
    assert g.n_free == 33 * 21 - 420


def test_warehouse_border_aisle_is_free():
    g = warehouse_map()
    for x in range(g.width):
        assert g.passable((x, 0)) and g.passable((x, g.height - 1))
    for y in range(g.height):
        assert g.passable((0, y)) and g.passable((g.width - 1, y))


def test_warehouse_bad_parameters():
    with pytest.raises(ValueError):
        warehouse_map(10, 10, block_w=0)
    with pytest.raises(ValueError):
        warehouse_map(3, 3, aisle_w=0)


def test_movingai_parser():
    g = load_movingai_map(SAMPLE)
    assert (g.width, g.height) == (5, 4)
    # '@', 'O', 'T', 'W' are obstacles; '.', 'G', 'S' are free
    assert g.walls == frozenset({(4, 0), (1, 1), (2, 1), (4, 1), (4, 2), (2, 3)})
    assert g.passable((1, 0)) and g.passable((0, 2))  # 'G' and 'S'
    assert g.n_free == 20 - 6


def test_movingai_rejects_bad_files(tmp_path):
    bad = tmp_path / "bad.map"
    bad.write_text("type octile\nheight 2\nwidth 2\nmap\n..\n")  # one row missing
    with pytest.raises(ValueError):
        load_movingai_map(bad)
    bad.write_text("type octile\nheight 1\nwidth 2\nmap\n.?\n")
    with pytest.raises(ValueError):
        load_movingai_map(bad)
    bad.write_text("nothing useful\n")
    with pytest.raises(ValueError):
        load_movingai_map(bad)


def test_density_to_n_robots():
    g = open_map(10, 10)  # 100 free cells
    assert density_to_n_robots(g, 0.1) == 10
    assert density_to_n_robots(g, 0.126) == 13
    assert density_to_n_robots(g, 0.0) == 1  # at least 1
    assert density_to_n_robots(g, 5.0) == 100  # at most n_free
