import pytest
from PIL import Image

from study.maps import warehouse_map
from study.planners import get_planner
from study.scenario import Scenario
from study.simulator import Simulator
from study.viz import save_gif


def test_gif_is_written_and_has_frames(tmp_path):
    sc = Scenario(warehouse_map(), 8, seed=0, n_steps=12)
    result = Simulator(sc, get_planner("unsafe_shortest_path"), record_history=True).run()
    out = tmp_path / "run.gif"
    save_gif(result, out, fps=5, every=2)
    assert out.stat().st_size > 0
    with Image.open(out) as img:
        assert img.format == "GIF" and img.n_frames == 7  # frames 0,2,...,12


def test_gif_needs_history(tmp_path):
    sc = Scenario(warehouse_map(), 2, seed=0, n_steps=3)
    result = Simulator(sc, get_planner("stay")).run()
    with pytest.raises(ValueError):
        save_gif(result, tmp_path / "x.gif")


def test_comparison_gif_has_panels_and_draws_disturbances(tmp_path):
    from study.disturbances import get_disturbance
    from study.viz import save_comparison_gif

    sc = Scenario(warehouse_map(), 10, seed=0, n_steps=8)
    runs = {
        name: Simulator(
            sc, get_planner(name), get_disturbance("blocked:rate=1,duration=5"), record_history=True
        ).run()
        for name in ("pibt", "prioritized")
    }
    out = tmp_path / "compare.gif"
    save_comparison_gif(runs, out, fps=5)
    with Image.open(out) as img:
        assert img.n_frames == 9
        single = tmp_path / "one.gif"
        save_comparison_gif({"a": runs["pibt"]}, single)
        with Image.open(single) as one:
            assert img.size[0] > one.size[0] * 1.5  # two panels are wider than one


def test_comparison_gif_rejects_mismatched_runs(tmp_path):
    from study.maps import open_map
    from study.viz import save_comparison_gif

    def go(grid, steps):
        sc = Scenario(grid, 3, 0, steps)
        return Simulator(sc, get_planner("stay"), record_history=True).run()

    a, b = go(warehouse_map(), 4), go(warehouse_map(), 6)
    with pytest.raises(ValueError):
        save_comparison_gif({"a": a, "b": b}, tmp_path / "x.gif")
    c = go(open_map(10, 10), 4)
    with pytest.raises(ValueError):
        save_comparison_gif({"a": a, "c": c}, tmp_path / "y.gif")
    with pytest.raises(ValueError):
        save_comparison_gif({}, tmp_path / "z.gif")
