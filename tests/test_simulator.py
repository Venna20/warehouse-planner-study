from helpers import (
    CrashPlanner,
    FakeDisturbance,
    SameCellPlanner,
    ScriptedPlanner,
    SleepPlanner,
)
from study.grid import Grid
from study.maps import open_map, warehouse_map
from study.pathing import bfs_distance_map
from study.planners import get_planner, list_planners
from study.scenario import Scenario
from study.simulator import Simulator
from study.tasks import TaskSource


def run(planner, scenario, disturbance=None, **kw):
    return Simulator(scenario, planner, disturbance, **kw).run()


def comparable(result):
    """Everything except wall-clock planning times, which legitimately vary."""
    row = result.metrics.to_row()
    for k in ("planning_ms_mean", "planning_ms_p95", "planning_ms_max"):
        row.pop(k)
    return row, result.final_positions, result.completion_log


def test_registry_lists_built_planners():
    assert list_planners() == ["pibt", "prioritized", "stay", "unsafe_shortest_path"]


def test_deterministic():
    def go():
        sc = Scenario(warehouse_map(), 30, seed=7, n_steps=150, warmup_steps=20)
        return run(get_planner("unsafe_shortest_path"), sc, record_history=True)

    a, b = go(), go()
    assert comparable(a) == comparable(b)
    assert a.position_history == b.position_history


def test_stay_planner_zero_throughput_zero_collisions():
    sc = Scenario(warehouse_map(), 20, seed=0, n_steps=100, warmup_steps=10)
    m = run(get_planner("stay"), sc).metrics
    assert m.tasks_completed_total == 0 and m.throughput == 0.0
    assert m.collisions == 0 and m.illegal_moves == 0


def test_single_robot_reaches_first_goal_in_bfs_distance():
    grid = warehouse_map()
    for seed in range(5):
        sc = Scenario(grid, 1, seed=seed, n_steps=200)
        start = sc.start_positions()[0]
        goal = TaskSource(sc).initial_goals([start])[0]
        d = bfs_distance_map(grid, goal)[start]
        result = run(get_planner("unsafe_shortest_path"), sc)
        first_step, robot = result.completion_log[0]
        assert robot == 0 and first_step == d
        assert result.metrics.collisions == 0 and result.metrics.illegal_moves == 0


def test_same_cell_planner_collides_but_never_overlaps():
    grid = open_map(7, 7)
    sc = Scenario(grid, 12, seed=1, n_steps=60)
    result = run(SameCellPlanner((3, 3)), sc, record_history=True)
    assert result.metrics.collisions > 0
    for frame in result.position_history:
        assert len(set(frame)) == len(frame)
        assert all(grid.passable(c) for c in frame)


def test_unsafe_planner_collides_at_density_but_stays_legal():
    grid = warehouse_map()
    sc = Scenario(grid, 80, seed=2, n_steps=200)
    result = run(get_planner("unsafe_shortest_path"), sc, record_history=True)
    assert result.metrics.collisions > 0 and result.metrics.failed
    assert all(len(set(f)) == len(f) for f in result.position_history)


def test_sleep_planner_over_budget_times_out_and_robots_wait():
    sc = Scenario(open_map(5, 5), 3, seed=0, n_steps=5, planner_time_limit_ms=5)
    result = run(SleepPlanner(20), sc, record_history=True)
    assert result.metrics.timeouts == 5 and result.metrics.planner_errors == 0
    assert "timeouts" in result.metrics.failure_reasons
    assert all(f == result.position_history[0] for f in result.position_history)


def test_timeout_discards_the_planners_moves():
    class SlowMover:
        def reset(self, grid, starts, seed):
            pass

        def step(self, obs):
            import time

            time.sleep(0.02)
            return [(x + 1, y) for x, y in obs.positions]  # would move right if accepted

    sc = Scenario(open_map(5, 5), 1, 0, 3, planner_time_limit_ms=5, fixed_starts=[(0, 0)])
    result = run(SlowMover(), sc)
    assert result.final_positions == [(0, 0)]


def test_no_time_limit_means_no_timeouts():
    sc = Scenario(open_map(5, 5), 2, seed=0, n_steps=3)
    assert run(SleepPlanner(10), sc).metrics.timeouts == 0


def test_crash_planner_is_counted_not_fatal():
    sc = Scenario(open_map(5, 5), 3, seed=0, n_steps=10)
    result = run(CrashPlanner(), sc)
    assert result.metrics.planner_errors == 10 and result.metrics.failed
    assert "planner_errors" in result.metrics.failure_reasons


def test_wrong_length_answer_is_a_planner_error():
    sc = Scenario(open_map(5, 5), 3, seed=0, n_steps=4)
    result = run(ScriptedPlanner([(0, 0)]), sc)
    assert result.metrics.planner_errors == 4


def test_warmup_steps_excluded_from_throughput():
    grid = open_map(8, 8)
    base = Scenario(grid, 1, seed=3, n_steps=100)
    full = run(get_planner("unsafe_shortest_path"), base).metrics
    first_done = run(get_planner("unsafe_shortest_path"), base).completion_log[0][0]
    # warm-up covering the first completion removes at least that task from throughput
    late = Scenario(grid, 1, seed=3, n_steps=100, warmup_steps=first_done + 1)
    m = run(get_planner("unsafe_shortest_path"), late).metrics
    assert m.tasks_completed_total == full.tasks_completed_total
    assert m.tasks_completed_after_warmup < m.tasks_completed_total
    assert m.throughput == m.tasks_completed_after_warmup / (100 - (first_done + 1))


def test_stalled_robots_do_not_move():
    grid = open_map(8, 8)
    sc = Scenario(grid, 4, seed=0, n_steps=30)
    result = run(
        get_planner("unsafe_shortest_path"), sc, FakeDisturbance(stalled=frozenset({1, 2})),
        record_history=True,
    )
    h = result.position_history
    for i in (1, 2):
        assert all(frame[i] == h[0][i] for frame in h)
    assert any(frame[0] != h[0][0] for frame in h)  # the others still move


def test_blocked_cells_cannot_be_entered():
    grid = Grid.from_ascii(["....."])  # a corridor; block the middle cell
    sc = Scenario(grid, 1, seed=0, n_steps=30, fixed_starts=[(0, 0)], deadlock_window=5)
    result = run(
        get_planner("unsafe_shortest_path"), sc, FakeDisturbance(blocked=frozenset({(2, 0)})),
        record_history=True,
    )
    assert all(frame[0][0] <= 1 for frame in result.position_history)


def test_head_on_corridor_never_overlaps():
    grid = Grid.from_ascii(["....."])
    sc = Scenario(grid, 2, seed=0, n_steps=20, fixed_starts=[(1, 0), (3, 0)])
    result = run(ScriptedPlanner([(3, 0), (1, 0)]), sc, record_history=True)  # illegal jumps
    assert result.metrics.illegal_moves == 40
    assert result.final_positions == [(1, 0), (3, 0)]
