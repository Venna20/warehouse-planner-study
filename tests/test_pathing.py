from study.grid import Grid
from study.pathing import DistanceMapCache, bfs_distance_map, shared_cache

G = Grid.from_ascii(
    [
        "....",
        ".##.",
        "....",
    ]
)


def test_distances_hand_checked():
    d = bfs_distance_map(G, (0, 0))
    assert d[(0, 0)] == 0
    assert d[(3, 0)] == 3
    assert d[(0, 2)] == 2
    assert d[(3, 2)] == 5  # must go around the wall either way
    assert len(d) == G.n_free


def test_unreachable_cells_absent():
    g = Grid.from_ascii(["..#.", "..#."])
    d = bfs_distance_map(g, (0, 0))
    assert (3, 0) not in d and (0, 1) in d


def test_blocked_cells_change_distances():
    free = bfs_distance_map(G, (0, 0))
    blocked = bfs_distance_map(G, (0, 0), frozenset({(0, 1)}))
    assert free[(0, 2)] == 2
    assert blocked[(0, 2)] == 8  # right, round the wall block, and back left
    assert (0, 1) not in blocked


def test_goal_that_is_wall_or_blocked_gives_empty_map():
    assert bfs_distance_map(G, (1, 1)) == {}
    assert bfs_distance_map(G, (0, 0), frozenset({(0, 0)})) == {}


def test_cache_hits_and_eviction():
    cache = DistanceMapCache(G, max_size=2)
    a = cache.get((0, 0))
    assert cache.get((0, 0)) is a and (cache.hits, cache.misses) == (1, 1)
    cache.get((3, 0))
    cache.get((0, 2))  # evicts (0, 0), the least recently used
    cache.get((0, 0))
    assert cache.misses == 4
    # blocked set is part of the key
    assert cache.get((0, 0), frozenset({(0, 1)})) is not cache.get((0, 0))


def test_shared_cache_is_one_per_grid():
    assert shared_cache(G) is shared_cache(G)
    other = Grid.from_ascii(["..", ".."])
    assert shared_cache(other) is not shared_cache(G)
