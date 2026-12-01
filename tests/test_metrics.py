import json

import pytest

from helpers import ScriptedPlanner
from study.collisions import CollisionReport
from study.grid import Grid
from study.maps import open_map
from study.metrics import MetricsAccumulator
from study.planners import get_planner
from study.scenario import Scenario
from study.simulator import Simulator

CLEAN = CollisionReport()


def feed(acc, completed_at=(), steps=None, moved=1, **kw):
    steps = steps if steps is not None else acc.n_steps
    for t in range(steps):
        acc.record_step(t, 1 if t in completed_at else 0, moved, 1.0, CLEAN, **kw)


def test_throughput_formula_hand_built():
    # 2 robots, 10 steps, warm-up 4. Tasks done at steps 1, 3 (warm-up) and 4, 6, 9.
    acc = MetricsAccumulator(2, 10, 4, deadlock_window=50, stall_window=50)
    feed(acc, completed_at={1, 3, 4, 6, 9})
    m = acc.finish()
    assert m.tasks_completed_total == 5
    assert m.tasks_completed_after_warmup == 3
    assert m.throughput == pytest.approx(3 / 6)
    assert m.throughput_per_robot == pytest.approx(3 / 6 / 2)
    assert not m.failed and m.failure_reasons == []


def test_throughput_series_windows():
    acc = MetricsAccumulator(1, 120, 0, 500, 500)
    feed(acc, completed_at=set(range(0, 50, 5)))  # 10 tasks in first window only
    m = acc.finish()
    assert m.throughput_series == [pytest.approx(0.2), 0.0, 0.0]  # windows of 50, 50, 20


def test_planning_time_stats():
    acc = MetricsAccumulator(1, 100, 0, 500, 500)
    for t in range(100):
        acc.record_step(t, 0, 1, float(t + 1), CLEAN)
    m = acc.finish()
    assert m.planning_ms_mean == pytest.approx(50.5)
    assert m.planning_ms_max == 100.0
    assert 95 <= m.planning_ms_p95 <= 96


def test_deadlock_flag_fires_after_window_and_resets_on_progress():
    acc = MetricsAccumulator(2, 40, 0, deadlock_window=10, stall_window=500)
    for t in range(9):  # 9 idle steps: not yet
        acc.record_step(t, 0, 0, 0.0, CLEAN)
    acc.record_step(9, 0, 1, 0.0, CLEAN)  # someone moves: counter resets
    for t in range(10, 19):
        acc.record_step(t, 0, 0, 0.0, CLEAN)
    assert acc.deadlock_step is None
    acc.record_step(19, 0, 0, 0.0, CLEAN)  # 10th idle step in a row
    assert acc.deadlock_step == 19


def test_no_deadlock_when_everyone_is_at_goal():
    acc = MetricsAccumulator(1, 30, 0, 5, 500)
    feed(acc, moved=0, any_not_at_goal=False)
    assert acc.finish().deadlock_detected is False


def test_deadlock_on_constructed_corridor():
    # Two robots in a one-cell-wide corridor facing each other; both push forever.
    grid = Grid.from_ascii(["...."])
    sc = Scenario(grid, 2, seed=0, n_steps=80, fixed_starts=[(1, 0), (2, 0)], deadlock_window=30)
    result = Simulator(sc, ScriptedPlanner([(2, 0), (1, 0)])).run()
    m = result.metrics
    assert m.deadlock_detected and m.deadlock_step == 29
    assert m.collisions == 80  # a swap attempt every step
    assert "deadlock" in m.failure_reasons and "collisions" in m.failure_reasons


def test_no_deadlock_for_healthy_single_robot():
    sc = Scenario(open_map(6, 6), 1, seed=0, n_steps=200)
    m = Simulator(sc, get_planner("unsafe_shortest_path")).run().metrics
    assert not m.deadlock_detected and not m.stalled_throughput and not m.failed


def test_stalled_throughput_flag():
    acc = MetricsAccumulator(1, 100, 0, deadlock_window=500, stall_window=40)
    feed(acc, completed_at={0, 50}, moved=1)  # gap of 49 steps between tasks
    m = acc.finish()
    assert m.stalled_throughput and m.failure_reasons == ["stalled_throughput"]
    acc = MetricsAccumulator(1, 100, 0, deadlock_window=500, stall_window=60)
    feed(acc, completed_at={0, 50}, moved=1)
    assert not acc.finish().stalled_throughput


def test_failure_reasons_populated():
    acc = MetricsAccumulator(1, 10, 0, 500, 500)
    acc.record_step(0, 0, 1, 1.0, CollisionReport(collisions=2, vertex_conflicts=2), "ok")
    acc.record_step(1, 0, 1, 1.0, CollisionReport(illegal_moves=1), "ok")
    acc.record_step(2, 0, 1, 1.0, CLEAN, "timeout")
    acc.record_step(3, 0, 1, 1.0, CLEAN, "error")
    for t in range(4, 10):
        acc.record_step(t, 0, 1, 1.0, CLEAN)
    m = acc.finish()
    assert m.failed
    assert m.failure_reasons == ["collisions", "illegal_moves", "timeouts", "planner_errors"]
    assert (m.collisions, m.illegal_moves, m.timeouts, m.planner_errors) == (2, 1, 1, 1)


def test_to_row_and_summary():
    acc = MetricsAccumulator(1, 100, 10, 500, 500)
    feed(acc, completed_at={20, 60})
    m = acc.finish()
    row = m.to_row()
    assert row["throughput"] == pytest.approx(2 / 90)
    assert json.loads(row["throughput_series"]) == [round(v, 4) for v in m.throughput_series]
    assert row["failure_reasons"] == ""
    assert "throughput" in m.summary() and "ok" in m.summary()


def test_extra_diagnostics_hand_built():
    # 2 robots, 10 steps, warm-up 4. Robot 0 finishes at steps 5 and 8; robot 1 never.
    acc = MetricsAccumulator(2, 10, 4, deadlock_window=50, stall_window=50)
    for t in range(10):
        done = [0] if t in (5, 8) else []
        acc.record_step(t, len(done), 1, 1.0, CLEAN, completed_robots=done)
    m = acc.finish()
    assert m.idle_fraction == pytest.approx(0.5)  # 10 moves out of 2 robots x 10 steps
    assert m.mean_task_time == pytest.approx((6 + 3) / 2)  # 0->6 steps, then 6->9 steps
    assert m.tasks_per_robot_min == 0 and m.robots_starved == 1
    assert "starved" in m.summary()


def test_extra_diagnostics_absent_without_robot_detail():
    acc = MetricsAccumulator(1, 10, 0, 50, 50)
    feed(acc)
    m = acc.finish()
    assert m.idle_fraction is None and m.mean_task_time is None and m.robots_starved is None


def test_extra_diagnostics_in_a_real_run():
    sc = Scenario(open_map(8, 8), 6, seed=1, n_steps=150, warmup_steps=20)
    m = Simulator(sc, get_planner("pibt")).run().metrics
    assert 0 <= m.idle_fraction < 1 and m.mean_task_time > 0
    assert m.robots_starved == 0 and m.tasks_per_robot_min >= 1
    assert m.to_row()["idle_fraction"] == m.idle_fraction
