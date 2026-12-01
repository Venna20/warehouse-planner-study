import numpy as np
import pytest

from study.disturbances import get_disturbance, list_disturbances
from study.maps import open_map, warehouse_map
from study.planners import get_planner
from study.scenario import Scenario
from study.simulator import Simulator
from study.specs import parse_spec
from study.tasks import TaskSource
from study.types import STREAM_DISTURBANCE, make_rng

GRID = open_map(10, 10)


def scenario(n=20, steps=100, grid=GRID, seed=0):
    return Scenario(grid, n, seed, steps)


def effects_over(d, sc, steps=200):
    d.reset(sc)
    rng = make_rng(sc.seed, STREAM_DISTURBANCE)
    pos = sc.start_positions()
    return [d.effects(t, pos, rng) for t in range(steps)]


def test_specs_and_registry():
    assert parse_spec("delay:p=0.1,n=3") == ("delay", {"p": 0.1, "n": 3})
    assert parse_spec("prioritized:priority=starved") == ("prioritized", {"priority": "starved"})
    assert parse_spec("pibt") == ("pibt", {})
    with pytest.raises(ValueError):
        parse_spec("delay:oops")
    assert {"none", "delay", "breakdown", "blocked", "hotspot"} <= set(list_disturbances())
    with pytest.raises(KeyError):
        get_disturbance("earthquake")
    assert get_disturbance("delay:p=0.3").p == 0.3


def test_zero_intensity_changes_nothing():
    sc = scenario()
    for spec in ("delay:p=0", "breakdown:rate=0", "blocked:rate=0"):
        for e in effects_over(get_disturbance(spec), sc, 50):
            assert not e.stalled_robots and not e.blocked_cells


def test_zero_intensity_run_equals_no_disturbance_run():
    sc = scenario(15, 120, warehouse_map(), seed=2)
    base = Simulator(sc, get_planner("pibt")).run()
    for spec in ("delay:p=0", "breakdown:rate=0", "blocked:rate=0", "hotspot:q=0"):
        other = Simulator(sc, get_planner("pibt"), get_disturbance(spec)).run()
        assert other.completion_log == base.completion_log, spec


def test_delay_rate_matches_p_and_is_seeded():
    sc = scenario(50)
    eff = effects_over(get_disturbance("delay:p=0.2"), sc, 400)
    rate = np.mean([len(e.stalled_robots) / 50 for e in eff])
    assert 0.17 < rate < 0.23
    again = effects_over(get_disturbance("delay:p=0.2"), sc, 400)
    assert [e.stalled_robots for e in eff] == [e.stalled_robots for e in again]
    other = effects_over(get_disturbance("delay:p=0.2"), scenario(50, seed=9), 400)
    assert [e.stalled_robots for e in eff] != [e.stalled_robots for e in other]


def test_permanent_breakdowns_never_recover_and_respect_the_cap():
    sc = scenario(30)
    eff = effects_over(get_disturbance("breakdown:rate=0.05,duration=0,max_fraction=0.2"), sc, 300)
    for a, b in zip(eff, eff[1:], strict=False):
        assert a.stalled_robots <= b.stalled_robots  # once broken, always broken
    assert len(eff[-1].stalled_robots) == 6  # capped at 20 percent of 30 robots
    assert all(len(e.stalled_robots) <= 6 for e in eff)


def test_temporary_breakdowns_end_after_duration():
    sc = scenario(30)
    eff = effects_over(get_disturbance("breakdown:rate=0.02,duration=10"), sc, 300)
    runs: dict[int, int] = {}
    longest = 0
    for e in eff:
        for i in list(runs):
            if i not in e.stalled_robots:
                longest = max(longest, runs.pop(i))
        for i in e.stalled_robots:
            runs[i] = runs.get(i, 0) + 1
    assert any(len(e.stalled_robots) > 0 for e in eff)
    assert longest <= 10 * 3  # a robot can break again, but one spell is at most 10 steps long
    first = next(i for i, e in enumerate(eff) if e.stalled_robots)
    robot = next(iter(eff[first].stalled_robots))
    assert robot in eff[first + 9].stalled_robots or first + 9 >= len(eff)


def test_blocked_cells_expire_cap_and_avoid_robots():
    sc = scenario(20)
    d = get_disturbance("blocked:rate=1,duration=5,max_blocked=4")
    d.reset(sc)
    rng = make_rng(0, STREAM_DISTURBANCE)
    pos = sc.start_positions()
    seen = set()
    for t in range(100):
        e = d.effects(t, pos, rng)
        assert len(e.blocked_cells) <= 4
        assert not (e.blocked_cells & set(pos))  # never under a robot
        seen |= e.blocked_cells
    assert len(seen) > 4  # cells do reopen, so new ones get blocked over time
    d2 = get_disturbance("blocked:rate=1,duration=5,max_blocked=100")
    d2.reset(sc)
    first = d2.effects(0, pos, make_rng(1, STREAM_DISTURBANCE)).blocked_cells
    assert first <= set(sc.grid.free_cells)


def test_hotspot_skews_goals_but_keeps_streams_fair():
    sc = scenario(5, grid=warehouse_map(), seed=1)
    d = get_disturbance("hotspot:q=0.6,n_hot=4")
    d.reset(sc)
    assert 1 <= len(d.hot_cells) <= 4 and all(sc.grid.passable(c) for c in d.hot_cells)
    src = TaskSource(sc, d.goal_distribution())
    cur = sc.start_positions()[0]
    goals = []
    for _ in range(600):
        g = src.next_goal(0, cur)
        assert g != cur and sc.grid.passable(g)
        goals.append(g)
        cur = g
    share = np.mean([g in d.hot_cells for g in goals])
    assert 0.45 < share < 0.75
    uniform = TaskSource(sc)
    cur = sc.start_positions()[0]
    plain = []
    for _ in range(600):
        cur = uniform.next_goal(0, cur)
        plain.append(cur)
    assert np.mean([g in d.hot_cells for g in plain]) < 0.1


def test_hotspot_goal_sequence_is_planner_independent():
    sc = scenario(3, 150, warehouse_map(), seed=4)
    seqs = []
    for name in ("pibt", "stay"):
        hot = get_disturbance("hotspot:q=0.7")
        r = Simulator(sc, get_planner(name), hot, record_history=True).run()
        first = [f[0] for f in r.goal_history]
        seen = [first[0]]
        for g in first[1:]:
            if g != seen[-1]:
                seen.append(g)
        seqs.append(seen)
    assert seqs[0][: len(seqs[1])] == seqs[1]


@pytest.mark.parametrize(
    "spec", ["delay:p=0.2", "breakdown:rate=0.01,duration=20", "blocked:rate=0.3,duration=20"]
)
def test_history_records_what_the_disturbance_did(spec):
    sc = scenario(10, 80, warehouse_map(), seed=1)
    r = Simulator(sc, get_planner("pibt"), get_disturbance(spec), record_history=True).run()
    assert len(r.stalled_history) == len(r.blocked_history) == len(r.position_history) == 81
    assert any(r.stalled_history) or any(r.blocked_history)
    for t in range(1, 81):  # stalled robots really stayed, blocked cells were never entered
        for i in r.stalled_history[t]:
            assert r.position_history[t][i] == r.position_history[t - 1][i]
        now, before = r.position_history[t], r.position_history[t - 1]
        entered = {c for c, p in zip(now, before, strict=True) if c != p}
        assert not (entered & r.blocked_history[t])


def test_bad_parameters():
    for spec in ("delay:p=2", "breakdown:rate=-1", "blocked:duration=0", "hotspot:q=3"):
        with pytest.raises(ValueError):
            get_disturbance(spec)
