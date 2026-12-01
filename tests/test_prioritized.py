import pytest

from study.collisions import resolve_moves
from study.grid import Grid
from study.interfaces import Observation
from study.maps import warehouse_map
from study.pathing import bfs_distance_map
from study.planners import get_planner
from study.planners.prioritized import PrioritizedPlanner
from study.scenario import Scenario
from study.simulator import Simulator
from study.tasks import TaskSource

WAREHOUSE = warehouse_map()


def drive(planner, grid, starts, goals, steps, blocked_at=None):
    """Run the planner by hand with FIXED goals. Returns the positions after each step."""
    planner.reset(grid, starts, 0)
    positions = list(starts)
    history = [list(positions)]
    for t in range(steps):
        blocked = blocked_at(t) if blocked_at else frozenset()
        obs = Observation(t, grid, list(positions), list(goals), blocked)
        proposed = planner.step(obs)
        positions, report = resolve_moves(positions, proposed, grid, blocked)
        assert report.collisions == 0 and report.illegal_moves == 0, f"step {t}: {report}"
        history.append(list(positions))
    return history


def test_single_robot_takes_a_shortest_path():
    for seed in range(5):
        sc = Scenario(WAREHOUSE, 1, seed=seed, n_steps=200)
        start = sc.start_positions()[0]
        goal = TaskSource(sc).initial_goals([start])[0]
        d = bfs_distance_map(WAREHOUSE, goal)[start]
        result = Simulator(sc, PrioritizedPlanner()).run()
        assert result.completion_log[0] == (d, 0)


def test_no_collisions_when_uncrowded():
    for seed in range(3):
        sc = Scenario(WAREHOUSE, 5, seed=seed, n_steps=300, warmup_steps=50)
        planner = PrioritizedPlanner()
        m = Simulator(sc, planner).run().metrics
        assert m.collisions == 0 and m.illegal_moves == 0 and not m.failed, seed
        assert planner.plan_failures == 0 and m.tasks_completed_total > 0


@pytest.mark.parametrize("n_robots", [14, 27, 55])
def test_never_illegal_and_never_overlaps_at_any_density(n_robots):
    """Even where the planner struggles, the robots stay physically legal and keep working."""
    sc = Scenario(WAREHOUSE, n_robots, seed=1, n_steps=200)
    result = Simulator(sc, PrioritizedPlanner(), record_history=True).run()
    assert result.metrics.illegal_moves == 0 and result.metrics.planner_errors == 0
    assert all(len(set(frame)) == n_robots for frame in result.position_history)
    assert result.metrics.tasks_completed_total > 0


@pytest.mark.parametrize("window", [4, 16, 40])
def test_any_reasonable_window_is_collision_free_at_low_density(window):
    sc = Scenario(WAREHOUSE, 5, seed=1, n_steps=200)
    m = Simulator(sc, PrioritizedPlanner(window=window)).run().metrics
    assert m.collisions == 0 and m.illegal_moves == 0 and m.tasks_completed_total > 0


def test_beats_the_unsafe_planner_when_crowded():
    sc = Scenario(WAREHOUSE, 27, seed=0, n_steps=300, warmup_steps=50)
    ours = Simulator(sc, get_planner("prioritized")).run().metrics
    naive = Simulator(sc, get_planner("unsafe_shortest_path")).run().metrics
    assert ours.throughput > naive.throughput
    assert ours.collisions < naive.collisions


BAY = ["##.##", ".....", "##.##"]  # a corridor with one side bay at (2, 0) / (2, 2)


def test_lower_priority_robot_dodges_into_a_bay():
    grid = Grid.from_ascii(BAY)
    starts, goals = [(0, 1), (3, 1)], [(4, 1), (0, 1)]
    history = drive(PrioritizedPlanner(), grid, starts, goals, steps=12)
    assert history[-1] == [(4, 1), (0, 1)]  # robot 1 stepped aside, then both arrived


def test_known_limit_no_priority_order_solves_swapping_ends():
    """Prioritized planning is incomplete: here no priority order works. We must see it
    counted as a failure while the robots still never overlap (the referee protects them).
    The robots may untangle later through cancelled moves and replanning; that is luck, not
    a guarantee."""
    grid = Grid.from_ascii(BAY)
    starts, goals = [(0, 1), (4, 1)], [(4, 1), (0, 1)]
    planner = PrioritizedPlanner()
    planner.reset(grid, starts, 0)
    positions = list(starts)
    for t in range(12):
        proposed = planner.step(Observation(t, grid, list(positions), goals))
        positions, _ = resolve_moves(positions, proposed, grid)
        assert len(set(positions)) == 2
    assert planner.plan_failures > 0


def test_routes_around_a_blocked_cell():
    grid = Grid.from_ascii(["....."] * 3)
    history = drive(
        PrioritizedPlanner(), grid, [(0, 1)], [(4, 1)], steps=6,
        blocked_at=lambda t: frozenset({(2, 1)}),
    )
    assert history[-1] == [(4, 1)]  # the detour costs exactly 6 steps
    assert all(frame[0] != (2, 1) for frame in history)


def test_replans_when_a_cell_ahead_becomes_blocked():
    grid = Grid.from_ascii(["....."] * 3)
    history = drive(
        PrioritizedPlanner(), grid, [(0, 1)], [(4, 1)], steps=8,
        blocked_at=lambda t: frozenset({(2, 1)}) if t >= 1 else frozenset(),
    )
    assert history[-1] == [(4, 1)]
    assert all(frame[0] != (2, 1) for frame in history)


def test_deterministic():
    def go():
        sc = Scenario(WAREHOUSE, 20, seed=4, n_steps=150)
        r = Simulator(sc, PrioritizedPlanner()).run()
        return r.final_positions, r.completion_log

    assert go() == go()


def test_counters_and_bad_window():
    planner = PrioritizedPlanner()
    Simulator(Scenario(WAREHOUSE, 10, seed=0, n_steps=50), planner).run()
    assert planner.replans > 0 and planner.plan_failures == 0
    with pytest.raises(ValueError):
        PrioritizedPlanner(window=0)
