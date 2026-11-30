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
