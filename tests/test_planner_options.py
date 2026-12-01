import pytest

from study.collisions import resolve_moves
from study.disturbances import get_disturbance
from study.grid import Grid
from study.interfaces import ALL, Observation
from study.maps import warehouse_map
from study.planners import get_planner
from study.planners.pibt import PIBTPlanner
from study.planners.prioritized import PrioritizedPlanner
from study.replan import Event, make_rule
from study.scenario import Scenario
from study.simulator import Simulator

WAREHOUSE = warehouse_map()


def run(spec, n=5, steps=150, seed=1, disturbance=None, **kw):
    sc = Scenario(WAREHOUSE, n, seed=seed, n_steps=steps, **kw)
    planner = get_planner(spec)
    d = get_disturbance(disturbance) if disturbance else None
    return planner, Simulator(sc, planner, d).run()


# ---------------------------------------------------------------- replan rules


def test_rule_factory_and_behaviour():
    obs = Observation(10, WAREHOUSE, [], [])
    events = [Event("stalled", 3), Event("threatened", 5, imminent=True), Event("blocked", None)]
    assert make_rule("local_wait").should_replan(10, obs, events) == set()
    assert make_rule("affected").should_replan(10, obs, events) == {5}
    assert make_rule("all").should_replan(10, obs, events) is ALL
    assert make_rule("all").should_replan(10, obs, []) == set()
    periodic = make_rule("periodic", period=5)
    assert periodic.should_replan(10, obs, []) is ALL
    assert periodic.should_replan(11, obs, events) == {5}
    with pytest.raises(ValueError):
        make_rule("nonsense")
    with pytest.raises(ValueError):
        make_rule("periodic", period=0)


def drive_with_stall(rule, steps=25):
    """Robot 1 must cross the map; robot 0 sits broken down in its way. Must stay collision-free."""
    grid = Grid.from_ascii(["......."] * 3)
    starts, goals = [(3, 1), (0, 1)], [(3, 1), (6, 1)]
    planner = PrioritizedPlanner(rule=rule)
    planner.reset(grid, starts, 0)
    pos = list(starts)
    for t in range(steps):
        obs = Observation(t, grid, list(pos), list(goals), stalled=frozenset({0}))
        proposed = planner.step(obs)
        proposed[0] = pos[0]  # the simulator forces stalled robots to stay
        pos, report = resolve_moves(pos, proposed, grid)
        assert report.collisions == 0 and report.illegal_moves == 0, (rule, t, report)
    return pos, planner


@pytest.mark.parametrize("rule", ["local_wait", "affected", "all", "periodic"])
def test_every_rule_routes_around_a_broken_down_robot(rule):
    pos, planner = drive_with_stall(rule)
    assert pos == [(3, 1), (6, 1)]  # robot 1 got around it, robot 0 never moved
    assert planner.forced_waits > 0


def test_heavier_rules_replan_more_under_delays():
    counts = {}
    for rule in ("local_wait", "affected", "all"):
        planner, result = run(
            f"prioritized:rule={rule}", n=20, steps=100, disturbance="delay:p=0.1"
        )
        assert result.metrics.illegal_moves == 0
        counts[rule] = planner.replans
    assert counts["all"] > counts["affected"] >= 0
    assert counts["all"] > counts["local_wait"]


def test_stats_reach_the_run_result():
    _, result = run("prioritized", n=10, steps=60)
    assert result.planner_stats["replans"] > 0
    assert {"retries", "plan_failures", "budget_skips", "forced_waits"} <= set(result.planner_stats)
    _, result = run("pibt", n=10, steps=60)
    assert result.planner_stats["replans"] == 10 * 60  # PIBT decides every robot every step
    assert result.planner_stats["max_chain"] >= 1
    _, result = run("stay", n=3, steps=10)
    assert result.planner_stats == {}


# ---------------------------------------------------------------- prioritized knobs


@pytest.mark.parametrize("priority", ["id", "starved", "far", "near", "random"])
def test_every_priority_rule_works_and_is_repeatable(priority):
    first = run(f"prioritized:priority={priority}")[1]
    again = run(f"prioritized:priority={priority}")[1]
    assert first.completion_log == again.completion_log
    assert first.metrics.tasks_completed_total > 0
    assert first.metrics.illegal_moves == 0 and first.metrics.collisions == 0


def test_priority_orders():
    planner = PrioritizedPlanner(priority="starved")
    planner.reset(WAREHOUSE, [(1, 0), (2, 0), (3, 0)], 0)
    planner._goal_since = [5, 2, 9]
    obs = Observation(10, WAREHOUSE, [(1, 0), (2, 0), (3, 0)], [(9, 0), (9, 0), (9, 0)])
    assert planner._priority_order([0, 1, 2], obs) == [1, 0, 2]  # waited longest first
    planner.priority = "far"
    assert planner._priority_order([0, 1, 2], obs) == [0, 1, 2]  # (1,0) is the farthest
    planner.priority = "near"
    assert planner._priority_order([0, 1, 2], obs) == [2, 1, 0]


def test_bad_options():
    for spec in (
        "prioritized:window=0",
        "prioritized:priority=best",
        "prioritized:rule=none",
        "prioritized:budget_ms=0",
        "pibt:tiebreak=x",
        "pibt:ties=x",
    ):
        with pytest.raises(ValueError):
            get_planner(spec)


def test_time_budget_leaves_robots_waiting_but_never_breaks_the_run():
    planner, result = run("prioritized:budget_ms=0.05", n=40, steps=60)
    assert planner.budget_skips > 0
    assert result.metrics.illegal_moves == 0 and result.metrics.planner_errors == 0
    unlimited, _ = run("prioritized", n=40, steps=60)
    assert unlimited.budget_skips == 0


# ---------------------------------------------------------------- PIBT knobs


@pytest.mark.parametrize("spec", ["pibt:tiebreak=id", "pibt:tiebreak=distance", "pibt:ties=random"])
def test_pibt_variants_stay_collision_free_and_repeatable(spec):
    _, a = run(spec, n=60, steps=120)
    _, b = run(spec, n=60, steps=120)
    assert a.completion_log == b.completion_log
    assert a.metrics.collisions == 0 and a.metrics.illegal_moves == 0
    assert a.metrics.tasks_completed_total > 0


def test_pibt_tiebreak_orders():
    obs = Observation(0, WAREHOUSE, [(1, 0), (5, 0), (3, 0)], [(2, 0), (30, 0), (9, 0)])
    by_id = PIBTPlanner(tiebreak="id")
    by_id.reset(WAREHOUSE, obs.positions, 0)
    assert by_id.priority[0] > by_id.priority[1] > by_id.priority[2]
    far = PIBTPlanner(tiebreak="distance")
    far.reset(WAREHOUSE, obs.positions, 0)
    far.step(obs)
    # robot 1 starts farthest from its goal, so it begins with the highest priority
    assert far._epsilon[1] > far._epsilon[2] > far._epsilon[0]


def test_tuned_aliases_expand_and_accept_overrides():
    from study.planners import list_aliases

    tuned = get_planner("prioritized_tuned")
    assert (tuned.scope, tuned.priority, tuned.max_retries) == ("all", "starved", 30)
    assert get_planner("prioritized_tuned:budget_ms=500").budget_ms == 500
    assert get_planner("prioritized_tuned:max_retries=1").max_retries == 1
    assert get_planner("pibt_tuned").tiebreak == "distance"
    assert set(list_aliases()) == {"prioritized_tuned", "pibt_tuned", "pibt_robust"}
    with pytest.raises(KeyError):
        get_planner("unknown_tuned")


def test_scope_all_replans_everyone_when_anyone_needs_a_plan():
    stale_planner, _ = run("prioritized", n=15, steps=60)
    all_planner, result = run("prioritized:scope=all", n=15, steps=60)
    assert all_planner.replans > stale_planner.replans
    assert result.metrics.illegal_moves == 0 and result.metrics.tasks_completed_total > 0
    with pytest.raises(ValueError):
        get_planner("prioritized:scope=some")


def test_hold_and_shorten_options():
    for spec in ("prioritized:hold=0", "prioritized:hold=2", "prioritized:shorten=False"):
        planner, result = run(spec, n=8, steps=80)
        assert result.metrics.illegal_moves == 0 and result.metrics.tasks_completed_total > 0
    with pytest.raises(ValueError):
        get_planner("prioritized:hold=-1")


def test_tuned_prioritized_is_collision_free_where_the_default_struggles():
    sc = Scenario(WAREHOUSE, 55, seed=7, n_steps=200, warmup_steps=30)
    tuned = Simulator(sc, get_planner("prioritized_tuned")).run().metrics
    assert tuned.collisions == 0 and not tuned.failed and tuned.tasks_completed_total > 0
