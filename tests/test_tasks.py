import pytest

from helpers import HalfSpeedPlanner
from study.maps import open_map, warehouse_map
from study.planners import get_planner
from study.scenario import Scenario
from study.simulator import Simulator
from study.tasks import TaskSource, UniformGoals


def make(seed=0, n=5, steps=100, grid=None):
    return Scenario(grid or warehouse_map(), n, seed, steps)


def draw(sc, k=20):
    src = TaskSource(sc)
    starts = sc.start_positions()
    out = [[g] for g in src.initial_goals(starts)]
    for i in range(sc.n_robots):
        cur = out[i][-1]
        for _ in range(k - 1):
            out[i].append(src.next_goal(i, cur))
            cur = out[i][-1]
    return out


def test_goals_are_free_and_differ_from_current():
    sc = make()
    src = TaskSource(sc)
    cur = sc.start_positions()[0]
    for _ in range(500):
        g = src.next_goal(0, cur)
        assert sc.grid.passable(g) and g != cur
        cur = g


def test_same_seed_same_goals_different_seed_different():
    assert draw(make(seed=3)) == draw(make(seed=3))
    assert draw(make(seed=3)) != draw(make(seed=4))


def test_robot_streams_are_independent_of_fleet_size():
    # Robot 0's goal stream must not change when more robots exist.
    small = TaskSource(make(n=2))
    big = TaskSource(make(n=9))
    start = make().start_positions()[0]
    assert small.next_goal(0, start) == big.next_goal(0, start)


def goal_sequences(result):
    """Distinct goals each robot was given, in order."""
    seen = {i: [g] for i, g in enumerate(result.goal_history[0])}
    for frame in result.goal_history[1:]:
        for i, g in enumerate(frame):
            if g != seen[i][-1]:
                seen[i].append(g)
    return seen


def test_goal_stream_identical_across_planners():
    """The k-th goal of robot i is the same whichever planner runs, however fast (fairness)."""
    grid = open_map(8, 8)
    N = 1  # one robot cannot jam, so fast vs slow differ only by speed
    runs = {}
    for label, planner in (
        ("fast", get_planner("unsafe_shortest_path")),
        ("slow", HalfSpeedPlanner(get_planner("unsafe_shortest_path"))),
        ("stay", get_planner("stay")),
    ):
        sc = Scenario(grid, N, seed=5, n_steps=250)
        runs[label] = goal_sequences(Simulator(sc, planner, record_history=True).run())

    pure = draw(Scenario(grid, N, seed=5, n_steps=250), k=80)
    for i in range(N):
        for label in ("fast", "slow", "stay"):
            seq = runs[label][i]
            assert seq == pure[i][: len(seq)], (label, i)
    assert len(runs["fast"][0]) > len(runs["slow"][0]) > 1  # the speeds really differ
    assert len(runs["stay"][0]) == 1


def test_uniform_goals_cover_all_other_cells():
    sc = Scenario(open_map(3, 3), 1, 0, 10)
    src = TaskSource(sc, UniformGoals())
    seen = {src.next_goal(0, (1, 1)) for _ in range(400)}
    assert seen == set(sc.grid.free_cells) - {(1, 1)}


def test_scenario_validation():
    g = open_map(3, 3)
    with pytest.raises(ValueError):
        Scenario(g, 10, 0, 10)  # more robots than cells
    with pytest.raises(ValueError):
        Scenario(g, 2, 0, 10, warmup_steps=10)
    with pytest.raises(ValueError):
        Scenario(g, 0, 0, 10)


def test_start_positions_distinct_free_and_seeded():
    sc = make(seed=1, n=50)
    a = sc.start_positions()
    assert len(set(a)) == 50 and all(sc.grid.passable(c) for c in a)
    assert a == make(seed=1, n=50).start_positions()
    assert a != make(seed=2, n=50).start_positions()
