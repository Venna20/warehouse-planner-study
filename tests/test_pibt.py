import pytest

from helpers import FakeDisturbance
from study.collisions import resolve_moves
from study.grid import Grid
from study.interfaces import Observation
from study.maps import open_map, warehouse_map
from study.pathing import bfs_distance_map
from study.planners import get_planner
from study.planners.pibt import PIBTPlanner
from study.scenario import Scenario
from study.simulator import Simulator
from study.tasks import TaskSource

WAREHOUSE = warehouse_map()


def drive(planner, grid, starts, goals, steps, seed=0, blocked=frozenset()):
    """Run the planner by hand with FIXED goals; every step must be collision-free."""
    planner.reset(grid, starts, seed)
    positions = list(starts)
    history = [list(positions)]
    for t in range(steps):
        obs = Observation(t, grid, list(positions), list(goals), blocked)
        positions, report = resolve_moves(positions, planner.step(obs), grid, blocked)
        assert report.collisions == 0 and report.illegal_moves == 0, f"step {t}: {report}"
        history.append(list(positions))
    return history


def test_single_robot_takes_a_shortest_path():
    for seed in range(5):
        sc = Scenario(WAREHOUSE, 1, seed=seed, n_steps=200)
        start = sc.start_positions()[0]
        goal = TaskSource(sc).initial_goals([start])[0]
        d = bfs_distance_map(WAREHOUSE, goal)[start]
        assert Simulator(sc, PIBTPlanner()).run().completion_log[0] == (d, 0)


@pytest.mark.parametrize("n_robots", [5, 27, 82, 150])
def test_collision_free_by_construction_at_any_density(n_robots):
    """PIBT never proposes a clash, even when the floor is crowded."""
    for seed in range(2):
        sc = Scenario(WAREHOUSE, n_robots, seed=seed, n_steps=200)
        result = Simulator(sc, get_planner("pibt"), record_history=True).run()
        m = result.metrics
        assert (m.collisions, m.illegal_moves, m.planner_errors) == (0, 0, 0), (n_robots, seed)
        assert m.tasks_completed_total > 0
        assert all(len(set(f)) == n_robots for f in result.position_history)


def test_completions_are_real():
    """Audit: every counted task is a robot standing on the goal it was given."""
    sc = Scenario(WAREHOUSE, 60, seed=3, n_steps=200)
    r = Simulator(sc, PIBTPlanner(), record_history=True).run()
    assert len(r.completion_log) > 0
    for t, robot in r.completion_log:
        assert r.position_history[t][robot] == r.goal_history[t - 1][robot]


def test_a_blocker_is_pushed_out_of_the_way():
    """The 'priority inheritance' moment: A asks B to move, so BOTH advance in one step."""
    grid = Grid.from_ascii(["....."])
    for seed in range(6):  # whichever robot has priority, both must move
        history = drive(PIBTPlanner(), grid, [(0, 0), (1, 0)], [(4, 0), (4, 0)], 1, seed)
        assert history[1] == [(1, 0), (2, 0)]


def test_priority_grows_while_travelling_and_resets_on_a_new_goal():
    grid = open_map(6, 1)
    planner = PIBTPlanner()
    planner.reset(grid, [(0, 0)], seed=0)
    pos = [(0, 0)]
    seen = []
    for t in range(3):
        planner.step(Observation(t, grid, pos, [(5, 0)]))
        seen.append(planner.priority[0])
    assert seen[1] == seen[0] + 1 and seen[2] == seen[1] + 1
    planner.step(Observation(3, grid, pos, [(2, 0)]))  # a new goal: it just arrived somewhere
    assert planner.priority[0] < 1


def test_priorities_are_unique_and_depend_on_seed():
    grid = open_map(5, 5)
    a, b = PIBTPlanner(), PIBTPlanner()
    starts = [(i, 0) for i in range(5)]
    a.reset(grid, starts, 1)
    b.reset(grid, starts, 2)
    assert len(set(a.priority)) == 5 and all(0 <= p < 1 for p in a.priority)
    assert a.priority != b.priority


def test_never_enters_blocked_cells_and_routes_around():
    grid = Grid.from_ascii(["....."] * 3)
    blocked = frozenset({(2, 1)})
    history = drive(PIBTPlanner(), grid, [(0, 1)], [(4, 1)], 8, blocked=blocked)
    assert history[-1] == [(4, 1)]
    assert all(frame[0] != (2, 1) for frame in history)


def test_stalled_robots_stay_and_nobody_collides():
    sc = Scenario(open_map(8, 8), 10, seed=0, n_steps=60)
    result = Simulator(
        sc, PIBTPlanner(), FakeDisturbance(stalled=frozenset({0, 3})), record_history=True
    ).run()
    h = result.position_history
    for i in (0, 3):
        assert all(frame[i] == h[0][i] for frame in h)
    assert result.metrics.collisions == 0 and result.metrics.illegal_moves == 0
    assert result.metrics.tasks_completed_total > 0


def test_known_limit_gets_stuck_in_a_dead_end_corridor():
    """The paper's guarantee needs a map where adjacent cells lie on a cycle. A dead-end
    corridor is not one. Robots needing to swap ends get stuck (never a collision)."""
    grid = Grid.from_ascii(["##.##", ".....", "##.##"])
    starts, goals = [(0, 1), (4, 1)], [(4, 1), (0, 1)]
    history = drive(PIBTPlanner(), grid, starts, goals, 30)
    assert history[-1] != goals
    assert history[-1] == history[-10]  # frozen: no progress


def test_deterministic():
    def go():
        sc = Scenario(WAREHOUSE, 40, seed=4, n_steps=150)
        r = Simulator(sc, PIBTPlanner()).run()
        return r.final_positions, r.completion_log

    assert go() == go()


def test_deep_request_chain_does_not_overflow_the_stack():
    """A full row of robots all pushing the same way is a long chain of 'please move'."""
    n = 1200
    grid = open_map(n + 1, 1)
    starts = [(i, 0) for i in range(n)]
    sc = Scenario(grid, n, seed=0, n_steps=2, fixed_starts=starts)
    result = Simulator(sc, PIBTPlanner()).run()
    assert result.metrics.planner_errors == 0


def test_stall_memory_routes_around_a_long_broken_robot():
    """Plain PIBT waits behind a broken robot forever (staying looks closer than a detour).
    With stall_memory the broken robot becomes an obstacle in the distance maps."""
    grid = Grid.from_ascii(["....."] * 3)
    starts, goals = [(2, 1), (0, 1)], [(2, 1), (4, 1)]  # robot 0 is broken down at (2, 1)

    def run(planner):
        planner.reset(grid, starts, 0)
        pos = list(starts)
        for t in range(25):
            obs = Observation(t, grid, list(pos), list(goals), stalled=frozenset({0}))
            proposed = planner.step(obs)
            proposed[0] = pos[0]
            pos, report = resolve_moves(pos, proposed, grid)
            assert report.collisions == 0
        return pos[1]

    assert run(PIBTPlanner()) != (4, 1)  # stuck behind it
    assert run(PIBTPlanner(stall_memory=3)) == (4, 1)  # went around


def test_stall_memory_ignores_short_delays_and_validates():
    from study.planners import get_planner

    planner = get_planner("pibt_robust")
    assert planner.stall_memory == 5 and planner.tiebreak == "distance"
    planner.reset(WAREHOUSE, [(1, 0), (2, 0)], 0)
    for t in range(4):  # stalled only 4 steps in a row: not yet an obstacle
        obs = Observation(t, WAREHOUSE, [(1, 0), (2, 0)], [(9, 0), (9, 0)], stalled=frozenset({0}))
        assert planner._effective_blocked(obs) == frozenset()
    obs = Observation(4, WAREHOUSE, [(1, 0), (2, 0)], [(9, 0), (9, 0)], stalled=frozenset({0}))
    assert planner._effective_blocked(obs) == frozenset({(1, 0)})
    obs = Observation(5, WAREHOUSE, [(1, 0), (2, 0)], [(9, 0), (9, 0)])  # recovered
    assert planner._effective_blocked(obs) == frozenset()
    with pytest.raises(ValueError):
        PIBTPlanner(stall_memory=0)
